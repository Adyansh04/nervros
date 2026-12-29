//! What trials said of the things the robot keeps: whether a taught skill, a program or a note
//! helps with tasks it was not made from. One that shows no gain is offered for removal, with the
//! numbers; the operator removes it.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use rusqlite::params;
use serde::{Deserialize, Serialize};

use super::store::Store;

const SCHEMA: &str = "
    CREATE TABLE IF NOT EXISTS worth (
        kind TEXT NOT NULL,
        name TEXT NOT NULL,
        said TEXT NOT NULL,
        PRIMARY KEY (kind, name)
    );
";

/// How long what was read is good for: `nervros-cli worth` writes the file beside an open window,
/// which asks every frame.
const FRESH: Duration = Duration::from_secs(5);

/// What kind of thing was tried.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    /// A skill the agent taught the robot, by its name in the catalog.
    Skill,
    /// A program kept by name.
    Program,
    /// A note, by its number.
    Note,
}

impl Kind {
    /// The word for it.
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Skill => "skill",
            Self::Program => "program",
            Self::Note => "note",
        }
    }
}

/// What the trials showed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Gain {
    /// More tasks are done with it, by more than chance gives.
    Helps,
    /// Fewer are.
    Harms,
    /// Neither shows.
    NotShown,
}

/// The tasks on one side of a trial: with the thing, or without it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Side {
    /// How many were done.
    pub done: u32,
    /// How many were tried.
    pub tried: u32,
    /// Their mean time, seconds.
    pub seconds: f64,
}

/// One thing's latest trial.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Worth {
    /// What it is.
    pub kind: Kind,
    /// Its name; a note's number.
    pub name: String,
    /// When it was tried, Unix seconds.
    pub at: f64,
    /// The model that was asked.
    pub model: String,
    /// The suite the tasks are from.
    pub suite: String,
    /// How they went with it.
    pub with: Side,
    /// How they went without it.
    pub without: Side,
    /// What that shows.
    pub gain: Gain,
}

impl Worth {
    /// The verdict and its numbers, as the operator reads them.
    #[must_use]
    pub fn said(&self) -> String {
        let verdict = match self.gain {
            Gain::Helps => "helps",
            Gain::Harms => "does harm",
            Gain::NotShown => "no gain shown",
        };
        let (with, without) = (self.with, self.without);
        format!(
            "{verdict}: {} of {} tasks done with it, {} of {} without ({:.0} s a task against {:.0} s)",
            with.done, with.tried, without.done, without.tried, with.seconds, without.seconds
        )
    }
}

/// The trials of one robot's things, the latest of each.
#[derive(Debug)]
pub struct Trials {
    store: Arc<Store>,
    /// As the file had them, and when.
    known: Mutex<(Instant, Vec<Worth>)>,
}

impl Trials {
    /// The trials in the robot's memory `store`.
    ///
    /// # Errors
    ///
    /// The table cannot be made or read.
    pub fn new(store: Arc<Store>) -> rusqlite::Result<Arc<Self>> {
        store.db().execute_batch(SCHEMA)?;
        let known = Mutex::new((Instant::now(), read(&store)?));
        Ok(Arc::new(Self { store, known }))
    }

    /// The trial of the `kind` called `name`, if it was tried since `made_s`, when it was made or
    /// last changed: one from before says nothing about it as it is.
    #[must_use]
    pub fn of(&self, kind: Kind, name: &str, made_s: f64) -> Option<Worth> {
        let mut known = crate::lock(&self.known);
        if known.0.elapsed() > FRESH {
            // One that cannot be read now is read the next time; what was known still holds.
            let trials = read(&self.store).unwrap_or_else(|_| std::mem::take(&mut known.1));
            *known = (Instant::now(), trials);
        }
        known
            .1
            .iter()
            .find(|w| w.kind == kind && w.name == name && w.at >= made_s)
            .cloned()
    }

    /// The same as words behind the thing, for the model; empty for one never tried.
    #[must_use]
    pub fn told(&self, kind: Kind, name: &str, made_s: f64) -> String {
        self.of(kind, name, made_s)
            .map_or_else(String::new, |w| format!(" [tried: {}]", w.said()))
    }

    /// Keeps a trial in place of the one before it.
    ///
    /// # Errors
    ///
    /// The file cannot be written.
    pub fn keep(&self, worth: &Worth) -> Result<(), String> {
        let said = serde_json::to_string(worth).map_err(|e| e.to_string())?;
        self.store
            .db()
            .execute(
                "INSERT OR REPLACE INTO worth (kind, name, said) VALUES (?1, ?2, ?3)",
                params![worth.kind.word(), worth.name, said],
            )
            .map_err(|e| e.to_string())?;
        let read = read(&self.store).map_err(|e| e.to_string())?;
        *crate::lock(&self.known) = (Instant::now(), read);
        Ok(())
    }
}

fn read(store: &Store) -> rusqlite::Result<Vec<Worth>> {
    let db = store.db();
    let mut rows = db.prepare_cached("SELECT said FROM worth ORDER BY kind, name")?;
    let read = rows
        .query_map([], |row| row.get::<_, String>(0))?
        // A row a newer NervROS wrote says nothing this one can show.
        .filter_map(|said| serde_json::from_str(&said.ok()?).ok())
        .collect();
    Ok(read)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tried(name: &str, at: f64, gain: Gain) -> Worth {
        let side = |done, seconds| Side {
            done,
            tried: 15,
            seconds,
        };
        Worth {
            kind: Kind::Skill,
            name: name.to_owned(),
            at,
            model: "m".to_owned(),
            suite: "s".to_owned(),
            with: side(14, 31.2),
            without: side(9, 74.0),
            gain,
        }
    }

    #[test]
    fn the_latest_trial_of_a_thing_is_kept_and_read_back() {
        let store = Store::in_memory().unwrap();
        let trials = Trials::new(Arc::clone(&store)).unwrap();
        assert_eq!(trials.of(Kind::Skill, "PointAt", 0.0), None);
        trials.keep(&tried("PointAt", 5.0, Gain::NotShown)).unwrap();
        trials.keep(&tried("PointAt", 6.0, Gain::Helps)).unwrap();
        trials.keep(&tried("Wave", 5.0, Gain::Harms)).unwrap();

        let again = Trials::new(store).unwrap();
        assert_eq!(
            again.of(Kind::Skill, "PointAt", 5.5).unwrap().said(),
            "helps: 14 of 15 tasks done with it, 9 of 15 without (31 s a task against 74 s)"
        );
        assert_eq!(again.of(Kind::Note, "PointAt", 0.0), None);
        assert!(again.of(Kind::Skill, "Wave", 5.0).is_some());
    }

    #[test]
    fn a_trial_says_nothing_of_what_was_changed_since() {
        let trials = Trials::new(Store::in_memory().unwrap()).unwrap();
        trials.keep(&tried("PointAt", 5.0, Gain::NotShown)).unwrap();
        assert_eq!(trials.of(Kind::Skill, "PointAt", 5.1), None);
    }
}
