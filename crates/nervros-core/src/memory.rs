//! What the robot remembers: one memory per robot, kept on this computer across sessions.
//!
//! Each fact has one owner and is kept once: missions in the ledger, incidents in their file,
//! where things were and what was seen of them in the world model, the rest here: what was said,
//! what a camera's model saw, where the robot stood and what the operator had it keep. `recall`
//! joins them all by time, place and thing. `forget` deletes a time from what was said, run, noted
//! and photographed, and a place from the pictures; what the operator set up to last, as rules,
//! saved plans and zones, goes only by its own tool, and so does where the world model has things.

use std::path::{Path, PathBuf};
use std::sync::Arc;

pub mod clock;
mod forget;
pub mod journal;
mod meant;
mod notes;
pub mod past;
mod recall;
pub mod store;
#[cfg(test)]
mod tests;
mod views;
mod world;
pub mod worth;

pub use clock::Period;
pub(crate) use forget::ForgetTool;
pub use forget::{Area, Scope, Tally};
pub use journal::Journal;
pub(crate) use notes::MemoryTool;
pub use notes::{Note, Notebook, Notes};
pub use past::Past;
pub(crate) use recall::Recall;
pub use store::Store;
pub(crate) use views::tools as world_tools;
pub use world::WorldMemory;

use crate::mission::ledger::Ledger;
use crate::mission::rules::Rules;
use crate::vision::Keyframes;

/// How long what is said and where the robot stood are kept, s, as missions are.
const KEEP_S: f64 = 180.0 * 24.0 * 3600.0;
/// How far back the operator's words count as what they say now, s: a conversation carried on.
const SAID_S: f64 = 24.0 * 3600.0;

/// The records in the robot's own file, each over the same [`Store`].
#[derive(Debug, Clone)]
pub struct Kept {
    /// The file.
    pub store: Arc<Store>,
    /// What was said and seen, and where the robot stood.
    pub journal: Arc<Journal>,
    /// What the operator had the agent keep.
    pub notebook: Arc<Notebook>,
    /// The missions.
    pub ledger: Arc<Ledger>,
    /// The operator's standing rules.
    pub rules: Arc<Rules>,
    /// What trials said of the skills, programs and notes kept.
    pub trials: Arc<worth::Trials>,
    /// Why the robot's own memory did not open, when this one stands in for it: the operator's rules
    /// and notes are not in it.
    pub instead: Option<String>,
}

impl Kept {
    /// Opens the memory at `path`, taking over what an earlier NervROS kept apart: its mission
    /// ledger at `ledger` and its notes at `notes`.
    ///
    /// # Errors
    ///
    /// The file cannot be opened or its tables made.
    pub fn open(path: &Path, ledger: &Path, notes: &Path) -> rusqlite::Result<Self> {
        Self::over(Store::open(path, Some(ledger))?, Some(notes))
    }

    /// A memory that is gone when dropped: for a robot with no state folder, and for tests.
    ///
    /// # Errors
    ///
    /// SQLite could not start.
    pub fn in_memory() -> rusqlite::Result<Self> {
        Self::over(Store::in_memory()?, None)
    }

    fn over(store: Arc<Store>, notes: Option<&Path>) -> rusqlite::Result<Self> {
        let journal = Journal::new(Arc::clone(&store))?;
        journal.prune(crate::now_s() - KEEP_S)?;
        let trials = worth::Trials::new(Arc::clone(&store))?;
        Ok(Self {
            notebook: Notebook::new(Arc::clone(&store), Arc::clone(&trials), notes)?,
            ledger: Ledger::new(Arc::clone(&store))?,
            rules: Rules::new(Arc::clone(&store))?,
            trials,
            journal,
            store,
            instead: None,
        })
    }

    /// Since when anything is kept, Unix seconds; none for an empty memory.
    fn since(&self) -> rusqlite::Result<Option<f64>> {
        self.store.db().query_row(
            "SELECT MIN(at) FROM (SELECT MIN(at) AS at FROM entries
                 UNION ALL SELECT MIN(since) FROM stands
                 UNION ALL SELECT MIN(started) FROM missions
                 UNION ALL SELECT MIN(at) FROM notes)",
            [],
            |r| r.get(0),
        )
    }
}

/// Every record of the robot, its own and the others', for what reads or deletes across them.
#[derive(Debug)]
pub struct Records {
    /// Its own file's.
    pub kept: Kept,
    /// The world model's.
    pub world: WorldMemory,
    /// The named places, to say a room by.
    pub places: Arc<crate::places::Places>,
    /// What went wrong.
    pub incidents: Arc<crate::incident::Store>,
    /// The cameras' kept frames.
    pub keyframes: Option<Arc<Keyframes>>,
    /// The folder of the sessions' logs.
    pub logs: Option<PathBuf>,
    /// The robot, by its profile's name: the logs' folder holds those of others too.
    pub robot: String,
}

impl Records {
    /// Runs a read of the robot's file off the async threads.
    async fn read<T: Send + 'static>(
        &self,
        read: impl FnOnce(&Kept) -> rusqlite::Result<T> + Send + 'static,
    ) -> Result<T, String> {
        let kept = self.kept.clone();
        crate::contain::blocking(move || read(&kept))
            .await?
            .map_err(|e| e.to_string())
    }

    /// Whether the operator lately spoke of what `text` says: half its words or more are theirs.
    /// What a camera read, or the model made up, is not.
    async fn operator_said(&self, text: &str) -> Result<bool, String> {
        let journal = Arc::clone(&self.kept.journal);
        let text = text.to_owned();
        crate::contain::blocking(move || journal.operator_said(&text, SAID_S))
            .await?
            .map_err(|e| e.to_string())
    }
}
