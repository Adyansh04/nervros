//! The mission ledger: every mission the agent ran, step by step, in the robot's memory.
//!
//! The plan card's track records, `recall`, replay, plan templates and the skill-gap log read and
//! write it. Its calls block for a few milliseconds; async callers run them on the blocking pool.

use std::sync::{Arc, MutexGuard};

use rusqlite::{Connection, OptionalExtension as _, Row, params};
use serde::Serialize;
use serde_json::Value;

use super::plan::StepArg;
use crate::memory::{Period, Store};

/// How many of a step's latest runs its track record counts.
const TRACK_RUNS: u32 = 20;
/// How long missions and gaps are kept: a robot that runs for years would read ever more of them.
const KEEP_S: f64 = 180.0 * 24.0 * 3600.0;
/// A gap noted again within this long is the same request asked again, not a new one.
const GAP_REPEAT_S: f64 = 3600.0;

const SCHEMA: &str = "
    CREATE TABLE IF NOT EXISTS missions (
        id TEXT PRIMARY KEY,
        hash TEXT NOT NULL,
        intent TEXT NOT NULL,
        request TEXT NOT NULL,
        started REAL NOT NULL,
        ended REAL NOT NULL,
        outcome TEXT NOT NULL,
        failed_step TEXT NOT NULL,
        reason TEXT NOT NULL,
        plan TEXT NOT NULL DEFAULT '',
        fault TEXT NOT NULL DEFAULT ''
    );
    CREATE INDEX IF NOT EXISTS missions_by_time ON missions (started);
    CREATE TABLE IF NOT EXISTS steps (
        mission TEXT NOT NULL REFERENCES missions (id) ON DELETE CASCADE,
        id TEXT NOT NULL,
        skill TEXT NOT NULL,
        target TEXT NOT NULL,
        args TEXT NOT NULL,
        seconds REAL,
        outcome TEXT NOT NULL,
        reason TEXT NOT NULL,
        PRIMARY KEY (mission, id)
    );
    CREATE INDEX IF NOT EXISTS steps_by_skill ON steps (skill, target);
    CREATE TABLE IF NOT EXISTS templates (
        name TEXT PRIMARY KEY,
        intent TEXT NOT NULL,
        steps TEXT NOT NULL,
        saved REAL NOT NULL,
        runs INTEGER NOT NULL DEFAULT 0
    );
    CREATE TABLE IF NOT EXISTS gaps (
        at REAL NOT NULL,
        request TEXT NOT NULL,
        reason TEXT NOT NULL,
        nearest TEXT NOT NULL
    );
";

/// One mission as it ended.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct MissionRecord {
    /// The mission id.
    pub id: String,
    /// The plan's hash.
    pub hash: String,
    /// What the plan was for.
    pub intent: String,
    /// What the operator said that led to it.
    pub request: String,
    /// Unix seconds.
    pub started: f64,
    /// Unix seconds.
    pub ended: f64,
    /// `success`, `failure`, `canceled`, `timeout`, `rejected` or `error`; `running` until it
    /// ends.
    pub outcome: String,
    /// The step it failed at, if it did.
    pub failed_step: String,
    /// Why, in the executor's words.
    pub reason: String,
    /// In order.
    pub steps: Vec<StepRecord>,
    /// The plan's steps, as `run_mission` takes them, to run it again; null in a ledger from
    /// before they were kept.
    pub plan: Value,
    /// What made the run no test of the plan, as [`Fault::as_str`](super::Fault::as_str); empty
    /// for none.
    pub fault: String,
}

/// One step of a mission as it ended.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct StepRecord {
    /// `s1`, `s2`, ...
    pub id: String,
    /// The skill as planned.
    pub skill: String,
    /// What it acted on or went to, from its arguments: the key of its track record.
    pub target: String,
    /// Its arguments, as a JSON object.
    pub args: Value,
    /// How long it ran, when it ran.
    pub seconds: Option<f64>,
    /// `success`, `failure`, `stopped` when a stop cut it short, or `skipped` when the mission
    /// never got to it.
    pub outcome: String,
    /// Why it failed.
    pub reason: String,
}

/// How a step has gone before, from its latest runs.
#[derive(Debug, Clone, PartialEq, Serialize, serde::Deserialize)]
pub struct Track {
    /// Runs counted.
    pub runs: u32,
    /// Of them, successes.
    pub succeeded: u32,
    /// The median time of the successes.
    pub typical_s: Option<f64>,
    /// Why it failed most recently, if it did.
    pub last_failure: Option<String>,
}

impl Track {
    /// A record as the operator reads it: "3 of 4", or "no runs" without one.
    #[must_use]
    pub fn said(track: Option<&Self>) -> String {
        track.map_or_else(
            || "no runs".to_owned(),
            |t| format!("{} of {}", t.succeeded, t.runs),
        )
    }
}

/// A plan the operator saved by name, to run again.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Template {
    /// Its name, such as "evening check".
    pub name: String,
    /// What it is for.
    pub intent: String,
    /// The plan's steps, as `run_mission` takes them.
    pub steps: Value,
    /// How often it has been used.
    pub runs: u32,
}

/// A request the robot's skills could not do.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Gap {
    /// Unix seconds.
    pub at: f64,
    /// What was asked.
    pub request: String,
    /// What is missing.
    pub reason: String,
    /// The skills that came closest.
    pub nearest: String,
}

/// The ledger of one robot.
pub struct Ledger {
    store: Arc<Store>,
}

impl std::fmt::Debug for Ledger {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Ledger").finish_non_exhaustive()
    }
}

/// What a step acts on or goes to, for its track record: `PickObject` on `mug_4` is one record,
/// whichever mission it was part of.
#[must_use]
pub fn target_of(args: &[StepArg]) -> String {
    // An output taken from an earlier step is known only as it runs; what it is called is not.
    [
        "place",
        "object_id",
        "container_id",
        "target",
        "direction",
        "phrase",
    ]
    .iter()
    .filter_map(|key| super::plan::arg(args, key))
    .find(|value| super::plan::reference(value).is_none())
    .unwrap_or_default()
    .to_owned()
}

impl Ledger {
    /// The ledger in the robot's memory `store`, its tables made when missing.
    ///
    /// # Errors
    ///
    /// The tables cannot be made.
    pub fn new(store: Arc<Store>) -> rusqlite::Result<Arc<Self>> {
        make_tables(&store.db())?;
        let ledger = Arc::new(Self { store });
        ledger.prune(crate::now_s() - KEEP_S)?;
        Ok(ledger)
    }

    /// A ledger kept in memory and gone when dropped: tests, and a robot with no state folder.
    ///
    /// # Errors
    ///
    /// SQLite could not start.
    pub fn in_memory() -> rusqlite::Result<Arc<Self>> {
        Self::new(Store::in_memory()?)
    }

    /// Lets go of the missions and gaps older than `before_s`.
    fn prune(&self, before_s: f64) -> rusqlite::Result<()> {
        let db = self.db();
        db.execute("DELETE FROM missions WHERE started < ?1", [before_s])?;
        db.execute("DELETE FROM gaps WHERE at < ?1", [before_s])?;
        Ok(())
    }

    /// Deletes the missions that started in `period`, and the requests noted in it that no skill
    /// could do.
    ///
    /// # Errors
    ///
    /// The write failed.
    pub fn forget(&self, period: Period) -> rusqlite::Result<()> {
        let db = self.db();
        let times = [period.from_s, period.to_s];
        db.execute(
            "DELETE FROM missions WHERE started BETWEEN ?1 AND ?2",
            times,
        )?;
        db.execute("DELETE FROM gaps WHERE at BETWEEN ?1 AND ?2", times)?;
        Ok(())
    }

    fn db(&self) -> MutexGuard<'_, Connection> {
        self.store.db()
    }

    /// Records a mission and its steps, replacing any record with its id: at its launch, as
    /// `running` with no steps, then as it ended.
    ///
    /// # Errors
    ///
    /// The write failed.
    pub fn record(&self, m: &MissionRecord) -> rusqlite::Result<()> {
        let mut db = self.db();
        let tx = db.transaction()?;
        tx.execute(
            "INSERT OR REPLACE INTO missions (id, hash, intent, request, started, ended, outcome,
                 failed_step, reason, plan, fault)
             VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11)",
            params![
                m.id,
                m.hash,
                m.intent,
                m.request,
                m.started,
                m.ended,
                m.outcome,
                m.failed_step,
                m.reason,
                m.plan.to_string(),
                m.fault
            ],
        )?;
        {
            let mut step = tx.prepare_cached(
                "INSERT OR REPLACE INTO steps (mission, id, skill, target, args, seconds, outcome,
                     reason)
                 VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8)",
            )?;
            for s in &m.steps {
                step.execute(params![
                    m.id,
                    s.id,
                    s.skill,
                    s.target,
                    s.args.to_string(),
                    s.seconds,
                    s.outcome,
                    s.reason
                ])?;
            }
        }
        tx.commit()
    }

    /// How `skill` on `target` has gone in its latest runs; none before its first. A run that
    /// ended in a fault, or still runs, is no test of the step.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn track(&self, skill: &str, target: &str) -> rusqlite::Result<Option<Track>> {
        self.track_since(skill, target, 0.0)
    }

    /// As [`Self::track`], of the runs of missions that started at `since_s` or later: how a step
    /// has gone since a fix.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn track_since(
        &self,
        skill: &str,
        target: &str,
        since_s: f64,
    ) -> rusqlite::Result<Option<Track>> {
        self.tally(skill, Some(target), since_s)
    }

    /// The runs of `skill` that count, on `target` or, with none, on whatever it acted on.
    fn tally(
        &self,
        skill: &str,
        target: Option<&str>,
        since_s: f64,
    ) -> rusqlite::Result<Option<Track>> {
        let db = self.db();
        let mut runs = db.prepare_cached(
            "SELECT steps.outcome, steps.seconds, steps.reason FROM steps
             JOIN missions ON missions.id = steps.mission
             WHERE steps.skill = ?1 AND (?5 OR steps.target = ?2)
               AND steps.outcome IN ('success', 'failure')
               AND missions.fault = '' AND missions.outcome <> 'running'
               AND missions.started >= ?4
             ORDER BY missions.started DESC LIMIT ?3",
        )?;
        let mut track = Track {
            runs: 0,
            succeeded: 0,
            typical_s: None,
            last_failure: None,
        };
        let mut times = Vec::new();
        let rows = runs.query_map(
            params![
                skill,
                target.unwrap_or_default(),
                TRACK_RUNS,
                since_s,
                target.is_none()
            ],
            |r| {
                Ok((
                    r.get::<_, String>(0)?,
                    r.get::<_, Option<f64>>(1)?,
                    r.get::<_, String>(2)?,
                ))
            },
        )?;
        for row in rows {
            let (outcome, seconds, reason) = row?;
            track.runs += 1;
            if outcome == "success" {
                track.succeeded += 1;
                times.extend(seconds);
            } else if track.last_failure.is_none() {
                track.last_failure = Some(reason);
            }
        }
        if track.runs == 0 {
            return Ok(None);
        }
        times.sort_by(f64::total_cmp);
        track.typical_s = times.get(times.len() / 2).copied();
        Ok(Some(track))
    }

    /// How `skill` went in its latest runs of missions that started at `since_s` or later, on
    /// whatever it acted on: runs and successes, counted as [`Self::track`] counts them.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn skill_runs(&self, skill: &str, since_s: f64) -> rusqlite::Result<(u32, u32)> {
        Ok(self
            .tally(skill, None, since_s)?
            .map_or((0, 0), |t| (t.runs, t.succeeded)))
    }

    /// Marks the missions still kept as running, other than `still`, as cut short when NervROS
    /// stopped; the ones marked.
    ///
    /// # Errors
    ///
    /// The read or the write failed.
    pub fn interrupted(&self, still: Option<&str>) -> rusqlite::Result<Vec<MissionRecord>> {
        let mut db = self.db();
        let tx = db.transaction()?;
        let marked: Vec<MissionRecord> = tx
            .prepare("SELECT * FROM missions WHERE outcome = 'running' AND id <> ?1")?
            .query_map([still.unwrap_or_default()], mission_of)?
            .collect::<rusqlite::Result<_>>()?;
        tx.execute(
            "UPDATE missions SET outcome = 'canceled', fault = ?2,
                 reason = 'NervROS stopped while it ran'
             WHERE outcome = 'running' AND id <> ?1",
            params![
                still.unwrap_or_default(),
                super::Fault::Interrupted.as_str()
            ],
        )?;
        tx.commit()?;
        Ok(marked)
    }

    /// The missions that started at `since_s` or later, oldest first, with their steps.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn since(&self, since_s: f64) -> rusqlite::Result<Vec<MissionRecord>> {
        let db = self.db();
        let mut found: Vec<MissionRecord> = db
            .prepare_cached("SELECT * FROM missions WHERE started >= ?1 ORDER BY started")?
            .query_map([since_s], mission_of)?
            .collect::<rusqlite::Result<_>>()?;
        for m in &mut found {
            m.steps = steps_of(&db, &m.id)?;
        }
        Ok(found)
    }

    /// The latest missions, newest first, with their steps.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn recent(&self, limit: usize) -> rusqlite::Result<Vec<MissionRecord>> {
        let db = self.db();
        let mut missions =
            db.prepare_cached("SELECT * FROM missions ORDER BY started DESC LIMIT ?1")?;
        let mut out: Vec<MissionRecord> = missions
            .query_map([i64::try_from(limit).unwrap_or(i64::MAX)], mission_of)?
            .collect::<rusqlite::Result<_>>()?;
        for m in &mut out {
            m.steps = steps_of(&db, &m.id)?;
        }
        Ok(out)
    }

    /// The missions whose ids start with `id`, newest first: one when it says enough.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn mission(&self, id: &str) -> rusqlite::Result<Vec<MissionRecord>> {
        let db = self.db();
        // The prefix is text, not a pattern: `%` and `_` in it match only themselves.
        let prefix = id
            .replace('\\', "\\\\")
            .replace('%', "\\%")
            .replace('_', "\\_");
        let mut found: Vec<MissionRecord> = db
            .prepare(
                "SELECT * FROM missions WHERE id LIKE ?1 || '%' ESCAPE '\\' \
                 ORDER BY started DESC LIMIT 10",
            )?
            .query_map([prefix], mission_of)?
            .collect::<rusqlite::Result<_>>()?;
        for m in &mut found {
            m.steps = steps_of(&db, &m.id)?;
        }
        Ok(found)
    }

    /// Saves a plan under `name`, replacing one of that name.
    ///
    /// # Errors
    ///
    /// The write failed.
    pub fn save_template(&self, name: &str, intent: &str, steps: &Value) -> rusqlite::Result<()> {
        self.db().execute(
            "INSERT OR REPLACE INTO templates VALUES (?1, ?2, ?3, ?4, 0)",
            params![name, intent, steps.to_string(), crate::now_s()],
        )?;
        Ok(())
    }

    /// The saved plans, most used first.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn templates(&self) -> rusqlite::Result<Vec<Template>> {
        let db = self.db();
        let mut all = db.prepare_cached(
            "SELECT name, intent, steps, runs FROM templates ORDER BY runs DESC, name",
        )?;
        all.query_map([], template_of)?.collect()
    }

    /// The saved plan called `name`, counted as used.
    ///
    /// # Errors
    ///
    /// The read or the count failed.
    pub fn use_template(&self, name: &str) -> rusqlite::Result<Option<Template>> {
        let db = self.db();
        let found = db
            .query_row(
                "SELECT name, intent, steps, runs FROM templates WHERE name = ?1",
                [name],
                template_of,
            )
            .optional()?;
        if found.is_some() {
            db.execute(
                "UPDATE templates SET runs = runs + 1 WHERE name = ?1",
                [name],
            )?;
        }
        Ok(found)
    }

    /// Forgets the saved plan called `name`; whether there was one.
    ///
    /// # Errors
    ///
    /// The write failed.
    pub fn forget_template(&self, name: &str) -> rusqlite::Result<bool> {
        Ok(self
            .db()
            .execute("DELETE FROM templates WHERE name = ?1", [name])?
            > 0)
    }

    /// Notes a request the skills could not do, once within [`GAP_REPEAT_S`].
    ///
    /// # Errors
    ///
    /// The write failed.
    pub fn note_gap(&self, request: &str, reason: &str, nearest: &str) -> rusqlite::Result<()> {
        self.db().execute(
            "INSERT INTO gaps SELECT ?1, ?2, ?3, ?4 WHERE NOT EXISTS (
                 SELECT 1 FROM gaps WHERE request = ?2 AND reason = ?3 AND at > ?1 - ?5)",
            params![crate::now_s(), request, reason, nearest, GAP_REPEAT_S],
        )?;
        Ok(())
    }

    /// The latest gaps, newest first.
    ///
    /// # Errors
    ///
    /// The read failed.
    pub fn gaps(&self, limit: usize) -> rusqlite::Result<Vec<Gap>> {
        let db = self.db();
        let mut latest = db.prepare_cached("SELECT * FROM gaps ORDER BY at DESC LIMIT ?1")?;
        latest
            .query_map([i64::try_from(limit).unwrap_or(i64::MAX)], |r| {
                Ok(Gap {
                    at: r.get(0)?,
                    request: r.get(1)?,
                    reason: r.get(2)?,
                    nearest: r.get(3)?,
                })
            })?
            .collect()
    }
}

/// Makes the ledger's tables, and brings one from before some of its columns up to date.
fn make_tables(db: &Connection) -> rusqlite::Result<()> {
    db.execute_batch(SCHEMA)?;
    let kept_plans: bool = db.query_row(
        "SELECT COUNT(*) > 0 FROM pragma_table_info('missions') WHERE name = 'plan'",
        [],
        |r| r.get(0),
    )?;
    if !kept_plans {
        db.execute_batch("ALTER TABLE missions ADD COLUMN plan TEXT NOT NULL DEFAULT ''")?;
    }
    let kept_faults: bool = db.query_row(
        "SELECT COUNT(*) > 0 FROM pragma_table_info('missions') WHERE name = 'fault'",
        [],
        |r| r.get(0),
    )?;
    if !kept_faults {
        // The step a stop cut short was kept as failed, and counted against its skill.
        // One transaction: a ledger with the column but the old steps would never be fixed.
        db.execute_batch(
            "BEGIN;
             ALTER TABLE missions ADD COLUMN fault TEXT NOT NULL DEFAULT '';
             UPDATE steps SET outcome = 'stopped'
             WHERE outcome = 'failure' AND EXISTS (
                 SELECT 1 FROM missions WHERE missions.id = steps.mission
                   AND missions.outcome = 'canceled' AND missions.failed_step = steps.id);
             COMMIT;",
        )?;
    }
    Ok(())
}

fn steps_of(db: &Connection, mission: &str) -> rusqlite::Result<Vec<StepRecord>> {
    let mut steps = db.prepare_cached(
        "SELECT id, skill, target, args, seconds, outcome, reason FROM steps
         WHERE mission = ?1 ORDER BY CAST(SUBSTR(id, 2) AS INTEGER)",
    )?;
    steps.query_map([mission], step_of)?.collect()
}

fn mission_of(r: &Row<'_>) -> rusqlite::Result<MissionRecord> {
    let plan: String = r.get(9)?;
    Ok(MissionRecord {
        id: r.get(0)?,
        hash: r.get(1)?,
        intent: r.get(2)?,
        request: r.get(3)?,
        started: r.get(4)?,
        ended: r.get(5)?,
        outcome: r.get(6)?,
        failed_step: r.get(7)?,
        reason: r.get(8)?,
        steps: Vec::new(),
        plan: serde_json::from_str(&plan).unwrap_or(Value::Null),
        fault: r.get(10)?,
    })
}

fn step_of(r: &Row<'_>) -> rusqlite::Result<StepRecord> {
    let args: String = r.get(3)?;
    Ok(StepRecord {
        id: r.get(0)?,
        skill: r.get(1)?,
        target: r.get(2)?,
        args: serde_json::from_str(&args).unwrap_or(Value::Null),
        seconds: r.get(4)?,
        outcome: r.get(5)?,
        reason: r.get(6)?,
    })
}

fn template_of(r: &Row<'_>) -> rusqlite::Result<Template> {
    let steps: String = r.get(2)?;
    Ok(Template {
        name: r.get(0)?,
        intent: r.get(1)?,
        steps: serde_json::from_str(&steps).unwrap_or(Value::Null),
        runs: r.get(3)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn mission(id: &str, started: f64, pick: (&str, f64, &str)) -> MissionRecord {
        let (outcome, seconds, reason) = pick;
        MissionRecord {
            id: id.to_owned(),
            hash: "h".to_owned(),
            intent: "bring the mug".to_owned(),
            request: "bring me the mug".to_owned(),
            started,
            ended: started + 60.0,
            outcome: outcome.to_owned(),
            failed_step: if outcome == "success" {
                String::new()
            } else {
                "s2".to_owned()
            },
            reason: reason.to_owned(),
            steps: vec![
                StepRecord {
                    id: "s1".to_owned(),
                    skill: "GoToPlace".to_owned(),
                    target: "dining_table_side".to_owned(),
                    args: json!({"place": "dining_table_side"}),
                    seconds: Some(20.0),
                    outcome: "success".to_owned(),
                    reason: String::new(),
                },
                StepRecord {
                    id: "s2".to_owned(),
                    skill: "PickObject".to_owned(),
                    target: "mug_4".to_owned(),
                    args: json!({"object_id": "mug_4"}),
                    seconds: Some(seconds),
                    outcome: outcome.to_owned(),
                    reason: reason.to_owned(),
                },
            ],
            plan: json!([
                {"skill": "GoToPlace", "args": {"place": "dining_table_side"}},
                {"id": "pick", "skill": "PickObject", "args": {"object_id": "mug_4"}, "retries": 1}
            ]),
            fault: String::new(),
        }
    }

    #[test]
    fn a_track_record_counts_the_latest_runs_and_names_the_last_failure() {
        let ledger = Ledger::in_memory().unwrap();
        assert_eq!(ledger.track("PickObject", "mug_4").unwrap(), None);
        ledger
            .record(&mission("m1", 100.0, ("success", 40.0, "")))
            .unwrap();
        ledger
            .record(&mission(
                "m2",
                200.0,
                ("failure", 25.0, "nothing called mug_4 on /objects"),
            ))
            .unwrap();
        ledger
            .record(&mission("m3", 300.0, ("success", 50.0, "")))
            .unwrap();

        let track = ledger.track("PickObject", "mug_4").unwrap().unwrap();

        assert_eq!((track.runs, track.succeeded), (3, 2));
        assert_eq!(track.typical_s, Some(50.0), "the upper median of 40 and 50");
        assert_eq!(
            track.last_failure.as_deref(),
            Some("nothing called mug_4 on /objects")
        );
        assert_eq!(
            ledger
                .track("GoToPlace", "dining_table_side")
                .unwrap()
                .unwrap()
                .runs,
            3
        );
    }

    #[test]
    fn runs_that_were_no_test_of_a_step_are_left_out() {
        let ledger = Ledger::in_memory().unwrap();
        ledger
            .record(&mission("m1", 100.0, ("success", 40.0, "")))
            .unwrap();
        let mut stopped = mission("m2", 200.0, ("stopped", 5.0, "stopped: user"));
        stopped.outcome = "canceled".to_owned();
        ledger.record(&stopped).unwrap();
        let mut fell = mission("m3", 300.0, ("failure", 25.0, "fallen"));
        fell.fault = "robot".to_owned();
        ledger.record(&fell).unwrap();
        let mut running = mission("m4", 400.0, ("failure", 5.0, "slipped"));
        running.outcome = "running".to_owned();
        ledger.record(&running).unwrap();
        ledger
            .record(&mission("m5", 500.0, ("failure", 25.0, "slipped")))
            .unwrap();

        assert_eq!(ledger.skill_runs("PickObject", 0.0).unwrap(), (2, 1));
        assert_eq!(
            ledger.skill_runs("PickObject", 400.0).unwrap(),
            (1, 0),
            "taught again at 400 s: only its own runs"
        );
        let walks = ledger.track("GoToPlace", "dining_table_side").unwrap();
        assert_eq!(
            walks.unwrap().runs,
            3,
            "the stopped mission walked before its stop"
        );
    }

    #[test]
    fn missions_left_running_are_marked_interrupted_but_the_one_still_running() {
        let ledger = Ledger::in_memory().unwrap();
        for id in ["m1", "m2"] {
            let mut m = mission(id, 100.0, ("success", 40.0, ""));
            m.outcome = "running".to_owned();
            m.steps.clear();
            ledger.record(&m).unwrap();
        }

        let marked = ledger.interrupted(Some("m2")).unwrap();

        assert_eq!(marked.len(), 1);
        assert_eq!(marked[0].id, "m1");
        let m1 = &ledger.mission("m1").unwrap()[0];
        assert_eq!(
            (m1.outcome.as_str(), m1.fault.as_str()),
            ("canceled", "interrupted")
        );
        assert_eq!(ledger.mission("m2").unwrap()[0].outcome, "running");
    }

    #[test]
    fn missions_read_back_newest_first_with_their_steps_in_order() {
        let ledger = Ledger::in_memory().unwrap();
        ledger
            .record(&mission("0190a", 100.0, ("success", 40.0, "")))
            .unwrap();
        ledger
            .record(&mission("0190b", 200.0, ("failure", 25.0, "slipped")))
            .unwrap();

        let recent = ledger.recent(10).unwrap();
        assert_eq!(
            recent.iter().map(|m| m.id.as_str()).collect::<Vec<_>>(),
            ["0190b", "0190a"]
        );
        assert_eq!(recent[0].steps.len(), 2);
        assert_eq!(recent[0].steps[1].args, json!({"object_id": "mug_4"}));
        assert_eq!(
            recent[0].plan[1]["id"], "pick",
            "the plan whole, its ids too"
        );
        let started = ledger.mission("0190a").unwrap()[0].started;
        assert!((started - 100.0).abs() < 1e-9);
        assert!(ledger.mission("zzz").unwrap().is_empty());
        assert_eq!(
            ledger.mission("0190").unwrap().len(),
            2,
            "both, not the newest alone"
        );
        assert!(
            ledger.mission("%").unwrap().is_empty(),
            "text, not a pattern"
        );
    }

    #[test]
    fn an_older_ledger_gains_plans_and_faults_and_stops_blaming_stopped_steps() {
        let db = Connection::open_in_memory().unwrap();
        let lately = crate::now_s() - 60.0;
        db.execute_batch(&format!(
            "CREATE TABLE missions (id TEXT PRIMARY KEY, hash TEXT NOT NULL, intent TEXT NOT NULL,
                 request TEXT NOT NULL, started REAL NOT NULL, ended REAL NOT NULL,
                 outcome TEXT NOT NULL, failed_step TEXT NOT NULL, reason TEXT NOT NULL);
             CREATE TABLE steps (mission TEXT NOT NULL, id TEXT NOT NULL, skill TEXT NOT NULL,
                 target TEXT NOT NULL, args TEXT NOT NULL, seconds REAL, outcome TEXT NOT NULL,
                 reason TEXT NOT NULL, PRIMARY KEY (mission, id));
             INSERT INTO missions VALUES ('0190a', 'h', 'walk', 'walk', {lately}, {lately}, 'success', '', '');
             INSERT INTO missions VALUES ('c', 'h', 'pick', 'pick', {lately}, {lately}, 'canceled', 's1', '');
             INSERT INTO missions VALUES ('f', 'h', 'pick', 'pick', {lately}, {lately}, 'failure', 's1', '');
             INSERT INTO steps VALUES ('c', 's1', 'PickObject', 'mug', '{{}}', NULL, 'failure', '');
             INSERT INTO steps VALUES ('f', 's1', 'PickObject', 'mug', '{{}}', NULL, 'failure', '');",
        ))
        .unwrap();

        let ledger = Ledger::new(Store::with(db).unwrap()).unwrap();
        ledger
            .record(&mission("0190b", 100.0, ("success", 40.0, "")))
            .unwrap();

        assert_eq!(ledger.mission("0190a").unwrap()[0].plan, Value::Null);
        assert!(ledger.mission("0190b").unwrap()[0].plan.is_array());
        assert_eq!(ledger.mission("c").unwrap()[0].steps[0].outcome, "stopped");
        assert_eq!(ledger.mission("f").unwrap()[0].steps[0].outcome, "failure");
    }

    #[test]
    fn templates_save_count_their_uses_and_can_be_forgotten() {
        let ledger = Ledger::in_memory().unwrap();
        let steps =
            json!([{"skill": "GoToPlace", "args": [{"name": "place", "value": "kitchen"}]}]);
        ledger
            .save_template("evening check", "walk the rooms", &steps)
            .unwrap();

        let used = ledger.use_template("evening check").unwrap().unwrap();
        assert_eq!(used.steps, steps);
        assert_eq!(ledger.templates().unwrap()[0].runs, 1);
        assert!(ledger.forget_template("evening check").unwrap());
        assert!(!ledger.forget_template("evening check").unwrap());
    }

    #[test]
    fn gaps_are_kept_newest_first() {
        let ledger = Ledger::in_memory().unwrap();
        ledger
            .note_gap(
                "put the mug on the sofa",
                "PlaceInto takes only tray_1",
                "PlaceInto",
            )
            .unwrap();
        assert_eq!(ledger.gaps(5).unwrap()[0].nearest, "PlaceInto");
        ledger
            .note_gap(
                "put the mug on the sofa",
                "PlaceInto takes only tray_1",
                "PlaceInto",
            )
            .unwrap();
        assert_eq!(ledger.gaps(5).unwrap().len(), 1, "asked again, noted once");
    }

    #[test]
    fn missions_older_than_the_keep_time_go_at_the_next_open() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("ledger.db");
        let ledger = Ledger::new(Store::open(&path, None).unwrap()).unwrap();
        let now = crate::now_s();
        for (id, started) in [("old", now - KEEP_S - 60.0), ("new", now)] {
            ledger
                .record(&MissionRecord {
                    id: id.to_owned(),
                    started,
                    ended: started,
                    outcome: "success".to_owned(),
                    ..MissionRecord::default()
                })
                .unwrap();
        }
        drop(ledger);
        let ledger = Ledger::new(Store::open(&path, None).unwrap()).unwrap();
        let kept: Vec<String> = ledger
            .recent(10)
            .unwrap()
            .into_iter()
            .map(|m| m.id)
            .collect();
        assert_eq!(kept, ["new"]);
    }

    #[test]
    fn the_target_is_the_first_argument_that_names_a_place_or_thing() {
        let arg = |name: &str, value: &str| StepArg {
            name: name.to_owned(),
            value: value.to_owned(),
        };
        assert_eq!(
            target_of(&[arg("arm", "left"), arg("object_id", "mug_4")]),
            "mug_4"
        );
        assert_eq!(target_of(&[arg("degrees", "90")]), "");
    }
}
