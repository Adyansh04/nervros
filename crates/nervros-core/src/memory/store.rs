//! The robot's memory on disk: one SQLite file per robot, which its owners share, each with tables
//! of its own: the mission ledger, the journal and what the operator had kept. Calls block for a
//! few milliseconds; async callers run them on the blocking pool.

use std::path::Path;
use std::sync::{Arc, Mutex, MutexGuard};

use rusqlite::Connection;

/// Deleted rows are overwritten, not only unlinked: what the operator had forgotten is not to be
/// read back out of the file.
const SETTINGS: &str = "
    PRAGMA journal_mode = WAL;
    PRAGMA synchronous = NORMAL;
    PRAGMA foreign_keys = ON;
    PRAGMA secure_delete = ON;
";

/// The file, opened once and shared.
pub struct Store {
    db: Mutex<Connection>,
}

impl std::fmt::Debug for Store {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Store").finish_non_exhaustive()
    }
}

impl Store {
    /// Opens the memory at `path`, creating it and its folder when missing. A mission ledger at
    /// `ledger`, where one was kept by itself, becomes the memory when there is none yet.
    ///
    /// # Errors
    ///
    /// The file cannot be opened.
    pub fn open(path: &Path, ledger: Option<&Path>) -> rusqlite::Result<Arc<Self>> {
        if let Some(dir) = path.parent() {
            // A failure here shows as the open's own error.
            let _ = std::fs::create_dir_all(dir);
        }
        if let Some(old) = ledger.filter(|old| old.exists() && !path.exists())
            && let Err(e) = move_beside(old, path)
        {
            tracing::warn!(error = %e, file = %old.display(), "the mission ledger stays where it was");
            return Self::with(Connection::open(old)?);
        }
        if let Err(e) = keep_private(path) {
            tracing::warn!(error = %e, file = %path.display(), "others may read the robot's memory");
        }
        Self::with(Connection::open(path)?)
    }

    /// A memory kept in RAM and gone when dropped: tests, and a robot with no state folder.
    ///
    /// # Errors
    ///
    /// SQLite could not start.
    pub fn in_memory() -> rusqlite::Result<Arc<Self>> {
        Self::with(Connection::open_in_memory()?)
    }

    pub(crate) fn with(db: Connection) -> rusqlite::Result<Arc<Self>> {
        db.execute_batch(SETTINGS)?;
        Ok(Arc::new(Self { db: Mutex::new(db) }))
    }

    /// The connection, for one owner at a time.
    pub(crate) fn db(&self) -> MutexGuard<'_, Connection> {
        crate::lock(&self.db)
    }

    /// Folds SQLite's log into the file and empties it, so that what was deleted is in neither;
    /// `false` while another program still reads the file.
    ///
    /// # Errors
    ///
    /// The file cannot be written.
    pub fn settle(&self) -> rusqlite::Result<bool> {
        self.db()
            .query_row("PRAGMA wal_checkpoint(TRUNCATE)", [], |r| {
                Ok(r.get::<_, i64>(0)? == 0)
            })
    }
}

/// Makes the file at `path`, creating it when missing, one that only its owner reads: it holds what
/// was said and where the robot was. SQLite gives what it writes beside it the same mode.
fn keep_private(path: &Path) -> std::io::Result<()> {
    let mut open = std::fs::OpenOptions::new();
    open.create(true).append(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::{OpenOptionsExt as _, PermissionsExt as _};
        let file = open.mode(0o600).open(path)?;
        file.set_permissions(std::fs::Permissions::from_mode(0o600))
    }
    #[cfg(not(unix))]
    open.open(path).map(|_| ())
}

/// Moves the database `from`, with what SQLite last wrote beside it, to `to`.
fn move_beside(from: &Path, to: &Path) -> std::io::Result<()> {
    let named = |p: &Path, ending: &str| {
        let mut name = p.as_os_str().to_owned();
        name.push(ending);
        std::path::PathBuf::from(name)
    };
    // The log first: a database without it would open short of its last rows.
    for ending in ["-wal", "-shm"] {
        let beside = named(from, ending);
        if beside.exists() {
            std::fs::rename(beside, named(to, ending))?;
        }
    }
    std::fs::rename(from, to)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_mission_ledger_of_before_becomes_the_memory_with_all_it_held() {
        let dir = tempfile::tempdir().unwrap();
        let old = dir.path().join("missions").join("r.sqlite3");
        let new = dir.path().join("memory").join("r.sqlite3");
        std::fs::create_dir_all(old.parent().unwrap()).unwrap();
        let before = Connection::open(&old).unwrap();
        before
            .execute_batch(
                "PRAGMA journal_mode = WAL; CREATE TABLE t (x); INSERT INTO t VALUES (7);",
            )
            .unwrap();
        // As a crash leaves it: the rows only in the log beside the file.
        std::mem::forget(before);

        let store = Store::open(&new, Some(&old)).unwrap();
        let x: i64 = store
            .db()
            .query_row("SELECT x FROM t", [], |r| r.get(0))
            .unwrap();
        assert_eq!(x, 7);
        assert!(!old.exists(), "moved, not copied");
        drop(store);
        std::fs::write(&old, b"another").unwrap();
        let again = Store::open(&new, Some(&old)).unwrap();
        assert!(
            again
                .db()
                .query_row("SELECT x FROM t", [], |r| r.get::<_, i64>(0))
                .is_ok()
        );
        assert!(old.exists(), "a memory of its own is never replaced");
    }

    #[test]
    #[cfg(unix)]
    fn only_its_owner_reads_the_memory() {
        use std::os::unix::fs::PermissionsExt as _;
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("r.sqlite3");
        // One of an earlier version, which everybody could read.
        std::fs::write(&path, b"").unwrap();
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o644)).unwrap();
        let store = Store::open(&path, None).unwrap();
        store.db().execute_batch("CREATE TABLE t (x)").unwrap();
        for file in std::fs::read_dir(dir.path()).unwrap() {
            let file = file.unwrap();
            let mode = file.metadata().unwrap().permissions().mode() & 0o777;
            assert_eq!(mode, 0o600, "{}", file.path().display());
        }
    }

    #[test]
    fn what_was_deleted_is_not_in_the_file_any_more() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("r.sqlite3");
        let store = Store::open(&path, None).unwrap();
        store
            .db()
            .execute_batch("CREATE TABLE said (text); INSERT INTO said VALUES ('the safe is behind the painting');")
            .unwrap();
        assert!(store.settle().unwrap());
        let holds = || {
            ["r.sqlite3", "r.sqlite3-wal"].iter().any(|f| {
                std::fs::read(dir.path().join(f))
                    .is_ok_and(|b| b.windows(8).any(|w| w == b"painting"))
            })
        };
        assert!(holds());
        store.db().execute_batch("DELETE FROM said").unwrap();
        assert!(store.settle().unwrap());
        assert!(!holds());
    }
}
