//! The journal: what was said, what the model that looks through a camera saw, and where the
//! robot stood meanwhile. A place of its own per entry is not needed: whatever happened, here or
//! in another of the robot's records, happened where the robot stood at that time.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, Weak};
use std::time::Duration;

use nervros_ros::RobotPort;
use rusqlite::{Row, params};
use serde_json::Value;
use tokio::sync::broadcast;
use tokio::task::JoinHandle;

use super::clock::Period;
use super::store::Store;
use crate::builtins::holds;
use crate::mission::check::{all_words, content_words};
use crate::profile::{Profile, TopicRef};
use crate::session::Event;

const SCHEMA: &str = "
    CREATE TABLE IF NOT EXISTS entries (
        id INTEGER PRIMARY KEY,
        at REAL NOT NULL,
        who TEXT NOT NULL,
        text TEXT NOT NULL
    );
    CREATE INDEX IF NOT EXISTS entries_by_time ON entries (at);
    CREATE TABLE IF NOT EXISTS stands (
        since REAL PRIMARY KEY,
        until REAL NOT NULL,
        x REAL NOT NULL,
        y REAL NOT NULL,
        room TEXT NOT NULL,
        name TEXT NOT NULL
    );
";

/// How often the robot's pose is read.
const LOOK_EVERY: Duration = Duration::from_secs(1);
/// A robot this far from where its stand began, m, stands somewhere else.
const STEP_M: f64 = 0.5;
/// How often a stand that goes on is written, s: what a crash can lose of it.
const WRITE_EVERY_S: f64 = 30.0;
/// How long the world model's rooms may take to answer.
const ROOMS_WAIT: Duration = Duration::from_millis(500);

/// Who an entry is from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Who {
    /// The person at the chat.
    Operator,
    /// The agent's own replies.
    Agent,
    /// What a model saw through the camera of this name.
    Camera(String),
}

impl Who {
    fn key(&self) -> String {
        match self {
            Self::Operator => "operator".to_owned(),
            Self::Agent => "agent".to_owned(),
            Self::Camera(name) => format!("camera {name}"),
        }
    }

    fn of(key: &str) -> Self {
        match key {
            "operator" => Self::Operator,
            "agent" => Self::Agent,
            other => Self::Camera(other.trim_start_matches("camera").trim_start().to_owned()),
        }
    }
}

/// One entry.
#[derive(Debug, Clone, PartialEq)]
pub struct Entry {
    /// Unix seconds.
    pub at_s: f64,
    /// Who said it, or which camera showed it.
    pub who: Who,
    /// The words.
    pub text: String,
}

/// Where the robot stood, from when to when.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Stand {
    /// Unix seconds.
    pub since_s: f64,
    /// Unix seconds.
    pub until_s: f64,
    /// In the map frame, m.
    pub x: f64,
    /// In the map frame, m.
    pub y: f64,
    /// The room's id in the world model then, or empty.
    pub room: String,
    /// What the room was called then, or empty.
    pub name: String,
}

/// The journal of one robot.
#[derive(Debug)]
pub struct Journal {
    store: Arc<Store>,
    /// Stands were forgotten: the one the robot stands at begins anew, or it would be written
    /// again as it began.
    begin_anew: AtomicBool,
}

impl Journal {
    /// The journal in the robot's memory `store`, its tables made when missing.
    ///
    /// # Errors
    ///
    /// The tables cannot be made.
    pub fn new(store: Arc<Store>) -> rusqlite::Result<Arc<Self>> {
        store.db().execute_batch(SCHEMA)?;
        Ok(Arc::new(Self {
            store,
            begin_anew: AtomicBool::new(false),
        }))
    }

    /// Writes an entry.
    ///
    /// # Errors
    ///
    /// The write failed.
    pub fn write(&self, entry: &Entry) -> rusqlite::Result<()> {
        self.store
            .db()
            .prepare_cached("INSERT INTO entries (at, who, text) VALUES (?1, ?2, ?3)")?
            .execute(params![entry.at_s, entry.who.key(), entry.text])?;
        Ok(())
    }

    /// The entries of a period, oldest first.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn entries(&self, period: Period) -> rusqlite::Result<Vec<Entry>> {
        let db = self.store.db();
        let mut all = db.prepare_cached(
            "SELECT at, who, text FROM entries WHERE at BETWEEN ?1 AND ?2 ORDER BY at, id",
        )?;
        all.query_map([period.from_s, period.to_s], |r| {
            Ok(Entry {
                at_s: r.get(0)?,
                who: Who::of(&r.get::<_, String>(1)?),
                text: r.get(2)?,
            })
        })?
        .collect()
    }

    /// When the operator last spoke, Unix seconds: what they ask now is no memory yet.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn last_spoken(&self) -> rusqlite::Result<Option<f64>> {
        self.store.db().query_row(
            "SELECT MAX(at) FROM entries WHERE who = ?1",
            [Who::Operator.key()],
            |r| r.get(0),
        )
    }

    /// Whether the operator, in the last `within_s`, spoke of what has these `names`, such as its id
    /// and its label: one of them, or half of its words or more, is theirs.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn operator_said(&self, names: &[String], within_s: f64) -> rusqlite::Result<bool> {
        let now_s = crate::now_s();
        let lately = self.entries(Period {
            from_s: now_s - within_s,
            to_s: now_s + 1.0,
        })?;
        // A question says nothing of what it asks.
        let said: std::collections::BTreeSet<String> = lately
            .iter()
            .filter(|e| e.who == Who::Operator && !e.text.trim_end().ends_with('?'))
            .flat_map(|e| all_words(&e.text))
            .collect();
        Ok(names.iter().any(|name| {
            // A can is called by a small word, and by no other.
            let words = Some(content_words(name)).filter(|w| !w.is_empty());
            let words = words.unwrap_or_else(|| all_words(name));
            let theirs = words.iter().filter(|w| said.contains(*w)).count();
            !words.is_empty() && theirs * 2 >= words.len()
        }))
    }

    /// Whether `text` is something the operator lately said to keep; `ends` tells that it ends by
    /// itself.
    ///
    /// # Errors
    ///
    /// The read failed. In it, why it is not to be kept.
    pub(crate) fn may_keep(&self, text: &str, ends: bool) -> rusqlite::Result<Result<(), String>> {
        let now_s = crate::now_s();
        let lately = self.entries(Period {
            from_s: now_s - super::SAID_S,
            to_s: now_s + 1.0,
        })?;
        Ok(super::meant::to_keep(&lately, text, ends))
    }

    /// Writes where the robot stands: one that began when `stand` did is brought up to date.
    ///
    /// # Errors
    ///
    /// The write failed.
    pub fn stood(&self, stand: &Stand) -> rusqlite::Result<()> {
        self.store
            .db()
            .prepare_cached("INSERT OR REPLACE INTO stands VALUES (?1, ?2, ?3, ?4, ?5, ?6)")?
            .execute(params![
                stand.since_s,
                stand.until_s,
                stand.x,
                stand.y,
                stand.room,
                stand.name
            ])?;
        Ok(())
    }

    /// Where the robot stood in a period, oldest first.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn stands(&self, period: Period) -> rusqlite::Result<Vec<Stand>> {
        let db = self.store.db();
        let mut all = db.prepare_cached(
            "SELECT * FROM stands WHERE since <= ?2 AND until >= ?1 ORDER BY since",
        )?;
        all.query_map([period.from_s, period.to_s], stand_of)?
            .collect()
    }

    /// Lets go of what is older than `before_s`.
    ///
    /// # Errors
    ///
    /// The write failed.
    pub fn prune(&self, before_s: f64) -> rusqlite::Result<()> {
        let db = self.store.db();
        db.execute("DELETE FROM entries WHERE at < ?1", [before_s])?;
        db.execute("DELETE FROM stands WHERE until < ?1", [before_s])?;
        Ok(())
    }

    /// Deletes the entries of a period that `gone` picks and gives back how many: the stands
    /// stay, as other records' places are read from them.
    ///
    /// # Errors
    ///
    /// The write failed.
    pub fn forget(&self, period: Period, gone: &dyn Fn(&Entry) -> bool) -> rusqlite::Result<usize> {
        let mut db = self.store.db();
        let tx = db.transaction()?;
        let ids: Vec<i64> = tx
            .prepare("SELECT id, at, who, text FROM entries WHERE at BETWEEN ?1 AND ?2")?
            .query_map([period.from_s, period.to_s], |r| {
                Ok((
                    r.get(0)?,
                    Entry {
                        at_s: r.get(1)?,
                        who: Who::of(&r.get::<_, String>(2)?),
                        text: r.get(3)?,
                    },
                ))
            })?
            .filter_map(|row| match row {
                Ok((id, entry)) => gone(&entry).then_some(Ok(id)),
                Err(e) => Some(Err(e)),
            })
            .collect::<rusqlite::Result<_>>()?;
        for id in &ids {
            tx.execute("DELETE FROM entries WHERE id = ?1", [id])?;
        }
        tx.commit()?;
        Ok(ids.len())
    }

    /// Deletes where the robot stood in a period; a stand that reaches out of it is cut there, for
    /// the rest of it says where everything else of that day was.
    ///
    /// # Errors
    ///
    /// The write failed.
    pub fn forget_stands(&self, period: Period) -> rusqlite::Result<()> {
        let ends = [period.from_s, period.to_s];
        let mut db = self.store.db();
        let tx = db.transaction()?;
        tx.execute(
            "INSERT OR REPLACE INTO stands SELECT ?2, until, x, y, room, name FROM stands
             WHERE since <= ?2 AND until > ?2 AND until >= ?1",
            ends,
        )?;
        tx.execute(
            "UPDATE stands SET until = ?1 WHERE since < ?1 AND until >= ?1",
            [period.from_s],
        )?;
        tx.execute("DELETE FROM stands WHERE since >= ?1 AND since < ?2", ends)?;
        tx.commit()?;
        self.begin_anew.store(true, Ordering::SeqCst);
        Ok(())
    }

    /// Writes what is said and seen in a session as it happens, until the session ends.
    #[must_use]
    pub fn follow(self: &Arc<Self>, events: broadcast::Receiver<Event>) -> JoinHandle<()> {
        tokio::spawn(follow(Arc::downgrade(self), events))
    }

    /// Writes where the robot stands as it goes, until the journal is gone.
    #[must_use]
    pub fn track(self: &Arc<Self>, robot: Arc<dyn RobotPort>, profile: &Profile) -> JoinHandle<()> {
        let frames = (
            profile.ros.map_frame.clone(),
            profile.ros.base_frame.clone(),
        );
        let rooms = profile.world.as_ref().and_then(|w| w.rooms.clone());
        tokio::spawn(track(Arc::downgrade(self), robot, frames, rooms))
    }
}

fn stand_of(r: &Row<'_>) -> rusqlite::Result<Stand> {
    Ok(Stand {
        since_s: r.get(0)?,
        until_s: r.get(1)?,
        x: r.get(2)?,
        y: r.get(3)?,
        room: r.get(4)?,
        name: r.get(5)?,
    })
}

/// Where the robot stood at `at_s`, of `stands` oldest first; none while it was off or lost.
#[must_use]
pub fn stand_at(stands: &[Stand], at_s: f64) -> Option<&Stand> {
    let next = stands.partition_point(|s| s.since_s <= at_s);
    // A stand is written up to a while behind the clock.
    stands[..next]
        .last()
        .filter(|s| at_s <= s.until_s + WRITE_EVERY_S)
}

/// Turns a session's events into entries: the operator's words and answers, the agent's replies,
/// and what a look saw.
#[derive(Default)]
struct Listener {
    /// The questions the operator was asked, by id, until they answer.
    asked: BTreeMap<u64, String>,
    /// What the looks under way are to find out, by call.
    looking: BTreeMap<u64, String>,
}

impl Listener {
    fn hear(&mut self, event: Event) -> Option<(Who, String)> {
        match event {
            Event::User { text, .. } | Event::Steer { text, .. } => Some((Who::Operator, text)),
            Event::Reply { text, .. } => Some((Who::Agent, text)),
            Event::Asked { id, question } => {
                self.asked.insert(id, question.text);
                None
            }
            Event::Answered { id, answer } => {
                let question = self.asked.remove(&id)?;
                Some((
                    Who::Operator,
                    crate::asks::in_answer(&question, answer?.trim()),
                ))
            }
            Event::ToolStarted {
                call, tool, args, ..
            } if tool == "look" => {
                let question = args["question"].as_str().unwrap_or_default();
                self.looking.insert(call, question.to_owned());
                None
            }
            Event::ToolFinished { call, data, .. } => {
                let question = self.looking.remove(&call)?;
                let answer = data["answer"].as_str().map(crate::tools::unfenced)?;
                let camera = data["camera"].as_str().unwrap_or_default().to_owned();
                let text = if question.is_empty() {
                    answer
                } else {
                    format!("{question} {answer}")
                };
                Some((Who::Camera(camera), text))
            }
            _ => None,
        }
        .filter(|(_, text)| !text.trim().is_empty())
    }
}

async fn follow(me: Weak<Journal>, mut events: broadcast::Receiver<Event>) {
    let mut listener = Listener::default();
    loop {
        let event = match events.recv().await {
            Ok(e) => e,
            Err(broadcast::error::RecvError::Lagged(missed)) => {
                tracing::warn!(missed, "the journal fell behind");
                continue;
            }
            Err(broadcast::error::RecvError::Closed) => return,
        };
        let Some((who, text)) = listener.hear(event) else {
            continue;
        };
        let Some(me) = me.upgrade() else { return };
        let entry = Entry {
            at_s: crate::now_s(),
            who,
            text,
        };
        keep(move || me.write(&entry)).await;
    }
}

/// Runs a write of the journal off the async threads; one that fails is said, never fatal.
async fn keep(write: impl FnOnce() -> rusqlite::Result<()> + Send + 'static) {
    // Said once a run of failures: a full disk fails every one.
    static FAILING: Mutex<bool> = Mutex::new(false);
    let done = tokio::task::spawn_blocking(write).await;
    let error = match done {
        Ok(Ok(())) => None,
        Ok(Err(e)) => Some(e.to_string()),
        Err(e) => Some(e.to_string()),
    };
    let mut failing = crate::lock(&FAILING);
    if let Some(error) = &error
        && !*failing
    {
        tracing::warn!(%error, "the journal was not written");
    }
    *failing = error.is_some();
}

async fn track(
    me: Weak<Journal>,
    robot: Arc<dyn RobotPort>,
    (map, base): (String, String),
    rooms: Option<TopicRef>,
) {
    let mut now_at: Option<Stand> = None;
    let mut written_s = 0.0;
    loop {
        tokio::time::sleep(LOOK_EVERY).await;
        let Some(me) = me.upgrade() else { return };
        let now_s = crate::now_s();
        let Ok(pose) = robot.transform(&map, &base) else {
            // Lost, or not up yet: the next stand begins once it is back.
            if let Some(ended) = now_at.take() {
                keep(move || me.stood(&ended)).await;
            }
            continue;
        };
        let [x, y, _] = pose.translation;
        if me.begin_anew.swap(false, Ordering::SeqCst) {
            now_at = None;
        }
        if let Some(stand) = &mut now_at
            && (x - stand.x).hypot(y - stand.y) < STEP_M
        {
            stand.until_s = now_s;
            if now_s - written_s >= WRITE_EVERY_S {
                written_s = now_s;
                // A room found or named since it came here is this stand's too.
                (stand.room, stand.name) = room_at(robot.as_ref(), rooms.as_ref(), (x, y)).await;
                let stand = stand.clone();
                keep(move || me.stood(&stand)).await;
            }
            continue;
        }
        let (room, name) = room_at(robot.as_ref(), rooms.as_ref(), (x, y)).await;
        let here = Stand {
            since_s: now_s,
            until_s: now_s,
            x,
            y,
            room,
            name,
        };
        let ended = now_at.replace(here.clone());
        written_s = now_s;
        keep(move || {
            if let Some(ended) = ended {
                me.stood(&ended)?;
            }
            me.stood(&here)
        })
        .await;
    }
}

/// The id and the name of the world model's room that holds a point; empty for none.
async fn room_at(
    robot: &dyn RobotPort,
    rooms: Option<&TopicRef>,
    (x, y): (f64, f64),
) -> (String, String) {
    let Some(topic) = rooms else {
        return (String::new(), String::new());
    };
    let Ok(msg) = robot
        .latest_shared(&topic.topic, &topic.msg_type, ROOMS_WAIT)
        .await
    else {
        return (String::new(), String::new());
    };
    msg["rooms"]
        .as_array()
        .into_iter()
        .flatten()
        .find(|r| holds(&r["outline"], x, y))
        .map(|r: &Value| {
            (
                crate::text(r, "id").to_owned(),
                crate::room_label(r).unwrap_or_default().to_owned(),
            )
        })
        .unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use nervros_ros::Transform;
    use nervros_ros::fake::FakeRobot;
    use serde_json::json;

    fn journal() -> Arc<Journal> {
        Journal::new(Store::in_memory().unwrap()).unwrap()
    }

    fn entry(at_s: f64, who: Who, text: &str) -> Entry {
        Entry {
            at_s,
            who,
            text: text.to_owned(),
        }
    }

    #[test]
    fn entries_come_back_by_time_with_who_they_are_from() {
        let journal = journal();
        let all = [
            entry(20.0, Who::Camera("chest".to_owned()), "a red mug"),
            entry(10.0, Who::Operator, "The plumber comes at four."),
            entry(30.0, Who::Agent, "Noted."),
        ];
        for e in &all {
            journal.write(e).unwrap();
        }
        let read = journal
            .entries(Period {
                from_s: 5.0,
                to_s: 25.0,
            })
            .unwrap();
        assert_eq!(read, [all[1].clone(), all[0].clone()]);
        let gone = journal
            .forget(Period::ALWAYS, &|e| matches!(e.who, Who::Camera(_)))
            .unwrap();
        assert_eq!(gone, 1);
        assert_eq!(journal.entries(Period::ALWAYS).unwrap().len(), 2);
    }

    #[test]
    fn a_time_has_the_place_the_robot_stood_at_and_none_while_it_was_off() {
        let journal = journal();
        for (since_s, until_s, name) in [(0.0, 100.0, "kitchen"), (100.0, 160.0, "office")] {
            journal
                .stood(&Stand {
                    since_s,
                    until_s,
                    name: name.to_owned(),
                    ..Stand::default()
                })
                .unwrap();
        }
        let stands = journal.stands(Period::ALWAYS).unwrap();
        let place = |at| stand_at(&stands, at).map(|s| s.name.as_str());
        assert_eq!(place(50.0), Some("kitchen"));
        assert_eq!(place(120.0), Some("office"));
        assert_eq!(place(180.0), Some("office"), "not written up to now yet");
        assert_eq!(place(1000.0), None);
        assert_eq!(place(-1.0), None);
    }

    #[test]
    fn a_stand_that_reaches_out_of_a_forgotten_time_is_cut_there() {
        let journal = journal();
        for (since_s, until_s, name) in [
            (0.0, 100.0, "kitchen"),
            (100.0, 160.0, "office"),
            (200.0, 900.0, "hallway"),
        ] {
            journal
                .stood(&Stand {
                    since_s,
                    until_s,
                    name: name.to_owned(),
                    ..Stand::default()
                })
                .unwrap();
        }
        for (from_s, to_s) in [(50.0, 120.0), (300.0, 400.0)] {
            journal.forget_stands(Period { from_s, to_s }).unwrap();
        }
        let stands = journal.stands(Period::ALWAYS).unwrap();
        let left: Vec<_> = stands
            .iter()
            .map(|s| (s.since_s, s.until_s, s.name.as_str()))
            .collect();
        assert_eq!(
            left,
            [
                (0.0, 50.0, "kitchen"),
                (120.0, 160.0, "office"),
                (200.0, 300.0, "hallway"),
                (400.0, 900.0, "hallway")
            ]
        );
    }

    #[test]
    fn a_session_is_heard_as_words_answers_and_what_a_look_saw() {
        let mut listener = Listener::default();
        let look = |question: &str| Event::ToolStarted {
            turn: 1,
            call: 7,
            tool: "look".to_owned(),
            args: json!({ "question": question }),
        };
        assert_eq!(listener.hear(look("Is there a mug?")), None);
        let seen = Event::ToolFinished {
            turn: 1,
            call: 7,
            tool: "look".to_owned(),
            status: crate::tools::Status::Succeeded,
            message: String::new(),
            data: Arc::new(json!({"camera": "chest", "answer": "<world>Yes, a red one.</world>"})),
            ms: 5,
        };
        assert_eq!(
            listener.hear(seen),
            Some((
                Who::Camera("chest".to_owned()),
                "Is there a mug? Yes, a red one.".to_owned()
            ))
        );
    }

    #[tokio::test(start_paused = true)]
    async fn the_robots_way_is_kept_as_stands_with_their_rooms() {
        let square = |id: &str, x0: f64| {
            let corner = |x: f64, y: f64| json!({"x": x, "y": y});
            json!({"id": id, "name": "", "type": id, "outline": {"points": [
                corner(x0, 0.0), corner(x0 + 4.0, 0.0), corner(x0 + 4.0, 4.0), corner(x0, 4.0)]}})
        };
        let rooms = json!({"rooms": [square("kitchen", 0.0), square("office", 4.0)]});
        let at = |x: f64| Transform {
            translation: [x, 1.0, 0.0],
            ..Transform::IDENTITY
        };
        let robot = Arc::new(FakeRobot::new().with_topic("/rooms", rooms).with_transform(
            "map",
            "base",
            at(1.0),
        ));
        let topic = TopicRef {
            topic: "/rooms".to_owned(),
            msg_type: "canopy_msgs/msg/RoomArray".to_owned(),
        };
        let journal = journal();
        let port: Arc<dyn RobotPort> = Arc::clone(&robot) as _;
        let task = tokio::spawn(track(
            Arc::downgrade(&journal),
            port,
            ("map".to_owned(), "base".to_owned()),
            Some(topic),
        ));
        let names = |journal: &Journal| -> Vec<String> {
            journal
                .stands(Period::ALWAYS)
                .unwrap()
                .into_iter()
                .map(|s| s.name)
                .collect()
        };
        tokio::time::sleep(Duration::from_secs(3)).await;
        assert_eq!(names(&journal), ["kitchen"]);
        robot.set_transform("map", "base", at(1.2));
        tokio::time::sleep(Duration::from_secs(3)).await;
        assert_eq!(names(&journal).len(), 1, "a shuffle is no new stand");
        robot.set_transform("map", "base", at(5.0));
        tokio::time::sleep(Duration::from_secs(3)).await;
        assert_eq!(names(&journal), ["kitchen", "office"]);
        task.abort();
    }
}
