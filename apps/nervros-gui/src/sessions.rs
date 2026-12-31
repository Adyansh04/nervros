//! Earlier sessions whose conversations were saved, for the Agent tab to resume.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use nervros_core::llm::History;

/// How many earlier sessions the tab lists.
const LISTED: usize = 12;

/// One saved conversation.
#[derive(Debug, Clone)]
pub struct SessionInfo {
    /// Its `.history.json`.
    pub path: PathBuf,
    /// How long ago it started, as people say it.
    pub when: String,
    /// The operator's first message, shortened.
    pub first: String,
    /// Messages in it.
    pub messages: usize,
    /// Whether this version can carry it on; one an earlier version saved is listed for its log.
    pub resumable: bool,
}

/// The saved conversations seen so far, each with the time its file was written: a file is read
/// again only once it changes, so listing them every few seconds costs a folder listing.
#[derive(Default)]
pub struct Listing {
    read: HashMap<PathBuf, (SystemTime, Option<SessionInfo>)>,
}

impl Listing {
    /// The saved conversations under `logs`, newest first, without the running session's own.
    pub fn list(&mut self, logs: &Path, current_log: &Path) -> Vec<SessionInfo> {
        let mut out = Vec::new();
        for (stamp, path) in newest(logs, current_log) {
            let written = std::fs::metadata(&path)
                .and_then(|m| m.modified())
                .unwrap_or(UNIX_EPOCH);
            let fresh = self.read.get(&path).filter(|(at, _)| *at == written);
            let info = if let Some((_, info)) = fresh {
                info.clone()
            } else {
                let info = read(stamp, &path);
                self.read.insert(path, (written, info.clone()));
                info
            };
            out.extend(info.map(|i| SessionInfo {
                when: ago(stamp),
                ..i
            }));
        }
        out
    }
}

/// One saved conversation, read whole.
fn read(stamp: u64, path: &Path) -> Option<SessionInfo> {
    let Ok(history) = History::load(path) else {
        return Some(SessionInfo {
            when: ago(stamp),
            first: "Old version".to_owned(),
            messages: 0,
            path: path.to_path_buf(),
            resumable: false,
        });
    };
    let exchanges = history.exchanges();
    let first = exchanges.iter().find(|(operator, _)| *operator)?.1.clone();
    Some(SessionInfo {
        when: ago(stamp),
        first: shorten(&first, 48),
        messages: exchanges.len(),
        path: path.to_path_buf(),
        resumable: true,
    })
}

/// The newest saved conversations' files and stamps, without the running session's own.
fn newest(logs: &Path, current_log: &Path) -> Vec<(u64, PathBuf)> {
    let own = current_log.with_extension("history.json");
    let mut found: Vec<(u64, PathBuf)> = std::fs::read_dir(logs)
        .map(|d| {
            d.filter_map(Result::ok)
                .map(|e| e.path())
                .filter(|p| *p != own)
                .filter_map(|p| {
                    let name = p.file_name()?.to_str()?;
                    let stamp = name
                        .strip_prefix("session-")?
                        .strip_suffix(".history.json")?;
                    // The seconds it started at, then the process.
                    let (seconds, _) = stamp.split_once('-').unwrap_or((stamp, ""));
                    Some((seconds.parse().ok()?, p))
                })
                .collect()
        })
        .unwrap_or_default();
    found.sort_by_key(|(stamp, _)| std::cmp::Reverse(*stamp));
    found.truncate(LISTED);
    found
}

fn shorten(text: &str, max: usize) -> String {
    let line = text.lines().next().unwrap_or_default();
    if line.chars().count() <= max {
        line.to_owned()
    } else {
        format!("{}…", line.chars().take(max).collect::<String>())
    }
}

/// A session's event log, beside its saved conversation.
pub fn log_of(history: &Path) -> PathBuf {
    let name = history
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or_default();
    history.with_file_name(name.replace(".history.json", ".ndjson"))
}

/// A session kept as an eval case.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SavedCase {
    pub id: String,
    /// The suite file it was added to.
    pub suite: PathBuf,
    /// It forbids a plan the operator turned down.
    pub corrected: bool,
}

/// A session as an eval case, appended to the suite of saved cases in the state folder. What the
/// case expects is to trim before relying on it.
///
/// # Errors
///
/// The log cannot be read, holds no operator message, or the suite cannot be written.
pub fn save_as_case(log: &Path) -> Result<SavedCase, String> {
    let text = std::fs::read_to_string(log).map_err(|e| format!("{}: {e}", log.display()))?;
    let mut drawn = nervros_core::evalcase::from_log(&text, "");
    let first = drawn
        .case
        .say
        .first()
        .ok_or("the session has no operator message")?;
    drawn.case.id = slug(first);
    let corrected = !drawn.case.expect.not_steps.is_empty();
    let suite = nervros_core::app::state_dir()
        .join("evals")
        .join("saved.toml");
    // Saved twice, or two sessions that began alike, still make two cases.
    let id = nervros_core::evalcase::append(&suite, drawn, log)
        .map_err(|e| format!("{}: {e}", suite.display()))?;
    Ok(SavedCase {
        id,
        suite,
        corrected,
    })
}

/// A case id from the operator's words: "turn-left-90-degrees".
fn slug(text: &str) -> String {
    let words: Vec<String> = text
        .split(|c: char| !c.is_alphanumeric())
        .filter(|w| !w.is_empty())
        .take(6)
        .map(str::to_lowercase)
        .collect();
    words.join("-")
}

/// "5 min ago", "3 h ago", "2 days ago", from seconds since the Unix epoch.
pub fn ago(stamp: u64) -> String {
    let now = nervros_core::unix_secs(SystemTime::now());
    let seconds = u32::try_from(now.saturating_sub(stamp)).unwrap_or(u32::MAX);
    nervros_core::ago(f64::from(seconds))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ages_and_long_messages_read_short() {
        assert_eq!(
            shorten("Go to the bedroom.\nthen more", 48),
            "Go to the bedroom."
        );
        assert_eq!(shorten(&"x".repeat(60), 10), format!("{}…", "x".repeat(10)));
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_secs();
        assert_eq!(ago(now - 7200), "2 h ago");
        assert_eq!(ago(now), "just now");
    }

    #[test]
    fn the_newest_conversations_are_found_by_the_seconds_in_their_names() {
        let dir = tempfile::tempdir().unwrap();
        for name in [
            "session-1767000000-4242.history.json",
            "session-1767000900-17.history.json",
            "session-1766000000.history.json",
            "session-1767000900-17.ndjson",
            "session-1767009999-99.history.json",
            "notes.history.json",
        ] {
            std::fs::write(dir.path().join(name), "{}").unwrap();
        }
        let own = dir.path().join("session-1767009999-99.ndjson");
        let found: Vec<u64> = newest(dir.path(), &own).iter().map(|(s, _)| *s).collect();
        assert_eq!(found, [1_767_000_900, 1_767_000_000, 1_766_000_000]);
    }

    #[test]
    fn a_case_is_named_by_the_operators_words_and_found_beside_its_conversation() {
        assert_eq!(
            slug("Turn left 90 degrees, then stop."),
            "turn-left-90-degrees-then-stop"
        );
        assert_eq!(
            log_of(Path::new("/l/session-17.history.json")),
            Path::new("/l/session-17.ndjson")
        );
    }
}
