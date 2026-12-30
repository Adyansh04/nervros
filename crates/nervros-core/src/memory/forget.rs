//! Forgetting: a time, a room's pictures or everything, deleted from every record the robot
//! keeps and from the world model's pictures. The operator is told what would go before they
//! approve it, and it cannot be undone.

use std::borrow::Cow;
use std::fmt::Write as _;
use std::path::Path;
use std::sync::{Arc, OnceLock};

use async_trait::async_trait;
use serde_json::{Value, json};

use super::clock::{self, Period};
use super::journal::{Entry, Stand, Who, stand_at};
use super::{Kept, Records};
use crate::boundary::Grid;
use crate::session::{Command, SessionHandle};
use crate::text;
use crate::tools::{Assessment, Risk, Tool, ToolOutcome, ToolSpec};
use crate::vision::Keyframe;

/// How far a camera shows a room it looks into from outside, m.
const SEEN_FROM_M: f64 = 8.0;

/// A room whose pictures go.
#[derive(Debug, Clone)]
pub struct Area {
    /// Its id in the world model.
    pub id: String,
    /// What it is called.
    pub name: String,
    /// Its corners in the map frame, m.
    pub outline: Vec<[f64; 2]>,
}

/// What to forget.
#[derive(Debug, Clone)]
pub struct Scope {
    /// Of when.
    pub period: Period,
    /// Only what the cameras saw of this room.
    pub room: Option<Area>,
    /// Only what the cameras saw: pictures, and what a model read in them. So it is for a room.
    pub seen_only: bool,
}

/// How much of each record that is.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Tally {
    /// What the operator and the agent said.
    pub words: usize,
    /// What a model saw through a camera.
    pub sights: usize,
    /// Missions.
    pub missions: usize,
    /// Incidents.
    pub incidents: usize,
    /// The operator's notes.
    pub notes: usize,
    /// The cameras' kept frames.
    pub pictures: usize,
    /// Of those, the ones no place is known of.
    pub unplaced: usize,
}

impl Tally {
    /// It in words: "12 things said, 3 missions and 214 pictures", or "nothing".
    #[must_use]
    pub fn said(&self) -> String {
        let parts: Vec<String> = [
            (self.words, "thing said", "things said"),
            (self.sights, "look", "looks"),
            (self.missions, "mission", "missions"),
            (self.incidents, "incident", "incidents"),
            (self.notes, "note", "notes"),
            (self.pictures, "picture", "pictures"),
        ]
        .into_iter()
        .filter(|(n, ..)| *n > 0)
        .map(|(n, one, more)| format!("{n} {}", if n == 1 { one } else { more }))
        .collect();
        let mut said = match parts.split_last() {
            None => "nothing".to_owned(),
            Some((last, [])) => last.clone(),
            Some((last, rest)) => format!("{} and {last}", rest.join(", ")),
        };
        if self.unplaced > 0 {
            let _ = write!(
                said,
                " ({} of them from where nobody knows, so they may show it)",
                self.unplaced
            );
        }
        said
    }
}

/// Which of the cameras' records go: those of the times they saw what is to be forgotten.
struct Sights {
    period: Period,
    /// The room, where the robot stood in that time and the map; none for any place.
    of: Option<(Area, Vec<Stand>, Option<Grid>)>,
}

impl Sights {
    fn new(scope: &Scope, kept: &Kept, map: Option<Grid>) -> rusqlite::Result<Self> {
        let of = match &scope.room {
            None => None,
            Some(area) => Some((area.clone(), kept.journal.stands(scope.period)?, map)),
        };
        Ok(Self {
            period: scope.period,
            of,
        })
    }

    /// Whether what a camera saw at `at_s` goes, looking along `facing` (rad, on the map) if that
    /// is known. What was seen from where nobody knows may show the room: it goes.
    fn verdict(&self, at_s: f64, facing: Option<f64>) -> Verdict {
        if !self.period.holds(at_s) {
            return Verdict::Stays;
        }
        let Some((area, stands, map)) = &self.of else {
            return Verdict::Goes;
        };
        let Some(at) = stand_at(stands, at_s) else {
            return Verdict::GoesUnplaced;
        };
        if at.room == area.id || in_view([at.x, at.y], facing, area, map.as_ref()) {
            Verdict::Goes
        } else {
            Verdict::Stays
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Verdict {
    Stays,
    Goes,
    /// It goes because nobody knows where the robot was.
    GoesUnplaced,
}

/// Whether a camera at `from` could have seen into the room: a free line to its floor on the map,
/// or, without a map, near enough to it.
fn in_view(from: [f64; 2], facing: Option<f64>, area: &Area, map: Option<&Grid>) -> bool {
    map.map_or_else(
        || {
            area.outline
                .iter()
                .any(|c| (c[0] - from[0]).hypot(c[1] - from[1]) <= SEEN_FROM_M)
        },
        |map| map.in_view(from, facing, &area.outline, SEEN_FROM_M),
    )
}

impl Records {
    /// The room called `place`, for [`Scope::room`].
    ///
    /// # Errors
    ///
    /// The world model knows no such room.
    pub async fn area(&self, place: &str) -> Result<Area, String> {
        let seen = self.world.now().await;
        let ids = super::recall::rooms_of(place, self, &seen)?;
        let rooms = seen.rooms["rooms"].as_array();
        let mut named = rooms
            .into_iter()
            .flatten()
            .filter(|r| ids.contains(text(r, "id")));
        let room = named.next().ok_or("the world model knows no such room")?;
        if named.next().is_some() {
            return Err(format!(
                "several rooms are called \"{place}\": say which by its id, of {}",
                ids.into_iter().collect::<Vec<_>>().join(", ")
            ));
        }
        let corner = |p: &Value| Some([p["x"].as_f64()?, p["y"].as_f64()?]);
        Ok(Area {
            id: text(room, "id").to_owned(),
            name: crate::room_label(room).unwrap_or(place).to_owned(),
            outline: room["outline"]["points"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(corner)
                .collect(),
        })
    }

    /// Counts what `scope` holds, and deletes it when told to; what could not be deleted is in
    /// the list that comes with it.
    async fn go_over(&self, scope: &Scope, delete: bool) -> Result<(Tally, Vec<String>), String> {
        let map = if scope.room.is_some() {
            self.world.map().await
        } else {
            None
        };
        let (kept, keyframes, logs) =
            (self.kept.clone(), self.keyframes.clone(), self.logs.clone());
        let mine = scope.clone();
        // Thousands of files and a database: off the async threads.
        let (mut tally, mut left) = crate::contain::blocking(move || {
            let sights = Sights::new(&mine, &kept, map).map_err(|e| e.to_string())?;
            let mut left = Vec::new();
            let mut tally = of_the_database(&mine, &kept, &sights, delete)
                .map_err(|e| format!("the memory: {e}"))?;
            if let Some(keyframes) = keyframes {
                let all = keyframes.between(None, 0, u64::MAX);
                let gone: Vec<Keyframe> = all
                    .into_iter()
                    .filter(|k| {
                        let facing = k.facing_deg.map(|deg| f64::from(deg).to_radians());
                        let verdict = sights.verdict(super::recall::seconds(k.at_ms), facing);
                        tally.unplaced += usize::from(verdict == Verdict::GoesUnplaced);
                        verdict != Verdict::Stays
                    })
                    .collect();
                tally.pictures = gone.len();
                if delete {
                    left.extend(keyframes.remove(&gone));
                }
            }
            if delete && let Some(dir) = logs {
                left.extend(of_the_logs(&dir, &mine, &sights));
            }
            Ok::<_, String>((tally, left))
        })
        .await??;
        if !scope.seen_only {
            tally.incidents = self.forget_incidents(scope.period, delete);
        }
        if delete {
            let room = scope.room.as_ref().map_or("", |r| r.id.as_str());
            match self.world.forget(scope.period, room).await {
                Ok(n) => {
                    tally.pictures += usize::try_from(n).unwrap_or(usize::MAX);
                }
                Err(e) if self.world.has(|w| w.forget_views.as_ref()) => {
                    left.push(format!("the world model's pictures: {e}"));
                }
                Err(_) => {}
            }
        }
        Ok((tally, left))
    }

    /// What `scope` holds, but for the world model's pictures, which only it can count.
    ///
    /// # Errors
    ///
    /// The memory cannot be read.
    pub async fn tally(&self, scope: &Scope) -> Result<Tally, String> {
        Ok(self.go_over(scope, false).await?.0)
    }

    /// Deletes what `scope` holds from every record; what went, and what could not be deleted and
    /// why.
    ///
    /// # Errors
    ///
    /// The memory cannot be read or written: nothing else was touched.
    pub async fn forget(&self, scope: &Scope) -> Result<(Tally, Vec<String>), String> {
        self.go_over(scope, true).await
    }
}

/// The journal, the ledger and the notes, in the robot's file.
fn of_the_database(
    scope: &Scope,
    kept: &Kept,
    sights: &Sights,
    delete: bool,
) -> rusqlite::Result<Tally> {
    let period = scope.period;
    let sight = |e: &Entry| matches!(e.who, Who::Camera(_));
    let goes = |e: &Entry| {
        if sight(e) {
            sights.verdict(e.at_s, None) != Verdict::Stays
        } else {
            !scope.seen_only
        }
    };
    let entries: Vec<Entry> = kept.journal.entries(period)?;
    let entries: Vec<Entry> = entries.into_iter().filter(|e| goes(e)).collect();
    let seen = entries.iter().filter(|e| sight(e)).count();
    let mut tally = Tally {
        words: entries.len() - seen,
        sights: seen,
        ..Tally::default()
    };
    if !scope.seen_only {
        tally.missions = kept
            .ledger
            .since(period.from_s)?
            .iter()
            .filter(|m| period.holds(m.started))
            .count();
        let all = kept.notebook.all();
        let notes = all.iter().filter(|n| period.holds(n.at));
        tally.notes = notes.clone().count();
        if delete {
            kept.ledger.forget(period)?;
            kept.notebook.forget_from(period)?;
            kept.journal.forget_stands(period)?;
        }
    }
    if delete {
        kept.journal.forget(period, &goes)?;
        if !kept.store.settle()? {
            tracing::info!("another program reads the memory: its log is emptied later");
        }
    }
    Ok(tally)
}

/// The sessions' logs, with the pictures beside them.
fn of_the_logs(dir: &Path, scope: &Scope, sights: &Sights) -> Option<String> {
    crate::log::forget(dir, scope.seen_only, &|at_s, seen| {
        if seen {
            sights.verdict(at_s, None) != Verdict::Stays
        } else {
            scope.period.holds(at_s)
        }
    })
    .err()
    .map(|e| format!("the sessions' logs: {e}"))
}

/// The `forget` tool.
pub(crate) struct ForgetTool {
    spec: ToolSpec,
    records: Arc<Records>,
    session: OnceLock<SessionHandle>,
}

impl ForgetTool {
    #[must_use]
    pub(crate) fn new(records: Arc<Records>) -> Arc<Self> {
        let mut spec = ToolSpec::new(
            "forget",
            "Deletes for good what the robot remembers, when the operator asks: all of a time \
             (`when`: what was said, missions, incidents, notes and pictures), only the pictures \
             of a time or a room (`place`, or `pictures` true), or `everything`. The operator \
             approves it after reading how much goes. One note goes with `memory` instead.",
            json!({"type": "object", "properties": {
                "when": {"type": "string", "description": "Such as \"yesterday afternoon\", \"today 14:00 to 16:00\" or \"last 2 h\": always, with a `place` too, when the operator named a time."},
                "place": {"type": "string", "description": "A room, by its id or name: its pictures go, and those that look into it."},
                "pictures": {"type": "boolean", "description": "Only pictures, and what was seen in them."},
                "everything": {"type": "boolean", "description": "All there is, of all time."}
            }, "additionalProperties": false}),
            Risk::WorldEdit,
        );
        spec.timeout = std::time::Duration::from_mins(2);
        Arc::new(Self {
            spec,
            records,
            session: OnceLock::new(),
        })
    }

    /// The session whose conversation goes too when the time it was held in is forgotten.
    pub(crate) fn attach(&self, session: SessionHandle) {
        let _ = self.session.set(session);
    }

    async fn scope(&self, args: &Value) -> Result<(Scope, String), String> {
        let given = |key: &str| Some(text(args, key).trim()).filter(|t| !t.is_empty());
        let everything = args["everything"].as_bool() == Some(true);
        let now_s = crate::now_s();
        let period = given("when")
            .map(|when| clock::period(when, now_s))
            .transpose()?;
        let room = match given("place") {
            Some(place) => Some(self.records.area(place).await?),
            None => None,
        };
        if period.is_none() && room.is_none() && !everything {
            return Err(
                "say what to forget: `when`, `place`, or `everything` true for all of it"
                    .to_owned(),
            );
        }
        if everything && (period.is_some() || room.is_some()) {
            return Err("`everything` goes with no `when` or `place`".to_owned());
        }
        let mut of = match &room {
            // With no time it is all of it, which an operator who named one must read here.
            Some(room) if period.is_none() => {
                format!("all that was ever seen of the {}", room.name)
            }
            Some(room) => format!("what was seen of the {}", room.name),
            None if args["pictures"].as_bool() == Some(true) => "every picture".to_owned(),
            None => "everything".to_owned(),
        };
        if let Some(p) = period {
            let _ = write!(
                of,
                " from {} to {}",
                clock::said(p.from_s, now_s),
                clock::said(p.to_s.min(now_s), now_s)
            );
        }
        let scope = Scope {
            period: period.unwrap_or(Period::ALWAYS),
            seen_only: room.is_some() || args["pictures"].as_bool() == Some(true),
            room,
        };
        Ok((scope, of))
    }
}

#[async_trait]
impl Tool for ForgetTool {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    /// It cannot be undone.
    fn always_asks(&self, _args: &Value) -> bool {
        true
    }

    async fn assess(&self, args: &Value) -> Option<Result<Assessment, ToolOutcome>> {
        let counted = async {
            let (scope, of) = self.scope(args).await?;
            let tally = self.records.tally(&scope).await?;
            let world = if self.records.world.has(|w| w.forget_views.as_ref()) {
                ", and the world model's pictures"
            } else {
                ""
            };
            Ok::<_, String>(format!("deletes for good {of}: {}{world}", tally.said()))
        };
        Some(
            counted
                .await
                .map(|reason| Assessment {
                    risk: Risk::WorldEdit,
                    resources: Vec::new(),
                    reason,
                    args: None,
                })
                .map_err(ToolOutcome::failed),
        )
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        let done = async {
            let (scope, of) = self.scope(&args).await?;
            let done = self.records.forget(&scope).await?;
            Ok::<_, String>((scope, of, done))
        };
        let (scope, of, (tally, left)) = match done.await {
            Ok(done) => done,
            Err(e) => return ToolOutcome::failed(e),
        };
        let mut out = ToolOutcome::ok(json!({"forgot": of, "deleted": tally.said()}));
        if !left.is_empty() {
            out.data["still_there"] = json!(left);
            out.message = format!("not all of it: {}", left.join("; "));
        }
        // This conversation holds what was said in it: it goes too, once this answer is given.
        if !scope.seen_only
            && scope.period.holds(crate::now_s() - 1.0)
            && let Some(session) = self.session.get()
        {
            session.send(Command::StartAfresh);
        }
        out
    }
}
