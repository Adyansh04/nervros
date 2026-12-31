//! The session log: every event as one JSON line, images as files beside it.
//!
//! `<dir>/<session>.ndjson` holds `{seq, ts, event}` lines; a snapshot's JPEG goes to
//! `<dir>/<session>/<snapshot>.jpg`. Nothing in the log carries a key: providers are named by id.

use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

use serde_json::json;
use tokio::sync::broadcast;
use tokio::task::JoinHandle;

use crate::session::Event;

/// Held for each write of a log: one that is gone over to forget is read and written back whole.
static WRITING: Mutex<()> = Mutex::new(());

/// Writes the log of `session` with `robot` until the event stream closes. Errors are logged, never
/// fatal.
///
/// # Errors
///
/// The log directory or file cannot be created.
pub fn spawn(
    dir: &Path,
    (session, robot): (&str, &str),
    mut events: broadcast::Receiver<Event>,
) -> std::io::Result<(PathBuf, JoinHandle<()>)> {
    let blobs = dir.join(session);
    std::fs::create_dir_all(&blobs)?;
    let path = dir.join(format!("{session}.ndjson"));
    let mut file = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&path)?;
    // Whose it is: the robots of this computer share the folder.
    writeln!(
        file,
        "{}",
        json!({"seq": 0, "ts": crate::now_s(), "robot": robot})
    )?;
    let handle = tokio::spawn(async move {
        let mut seq = 0u64;
        loop {
            let event = match events.recv().await {
                Ok(e) => e,
                // Said in the file too, with `seq` moved on as far: a gap is seen, not hidden.
                Err(broadcast::error::RecvError::Lagged(n)) => {
                    tracing::warn!(missed = n, "the log fell behind");
                    seq += n;
                    let line = json!({"seq": seq, "ts": crate::now_s(), "lagged": n});
                    if let Err(e) = writeln!(file, "{line}") {
                        tracing::warn!(error = %e, "could not write the log");
                    }
                    continue;
                }
                Err(broadcast::error::RecvError::Closed) => break,
            };
            // The reply arrives whole after its pieces.
            if matches!(event, Event::ReplyDelta { .. }) {
                continue;
            }
            seq += 1;
            if let Event::Snapshot { id, jpeg, .. } = &event
                && let Err(e) = std::fs::write(blobs.join(format!("{id}.jpg")), jpeg.as_slice())
            {
                tracing::warn!(error = %e, "could not write a snapshot");
            }
            let ts = crate::now_s();
            let line = json!({"seq": seq, "ts": ts, "event": event});
            let _writing = crate::lock(&WRITING);
            if let Err(e) = writeln!(file, "{line}") {
                tracing::warn!(error = %e, "could not write the log");
            }
        }
    });
    Ok((path, handle))
}

/// Deletes from `robot`'s logs in `dir` the events whose time `gone` picks, told whether they are what
/// a camera showed (a picture, by when it was taken, or a look's result) or anything else; the
/// pictures go with them, and the conversation they were part of. With `seen_only`, only what a
/// camera showed goes, and the conversations it was shown in.
///
/// # Errors
///
/// A log could not be read or written; the others were still gone over.
pub(crate) fn forget(
    (dir, robot): (&Path, &str),
    seen_only: bool,
    gone: &dyn Fn(f64, bool) -> bool,
) -> std::io::Result<()> {
    let logs = match std::fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(()),
        Err(e) => return Err(e),
    };
    let mut failed = None;
    for log in logs.filter_map(Result::ok).map(|e| e.path()) {
        if log.extension().is_some_and(|e| e == "ndjson")
            && let Err(e) = forget_in((&log, robot), seen_only, gone)
        {
            failed = Some(e);
        }
    }
    failed.map_or(Ok(()), Err)
}

fn forget_in(
    (log, robot): (&Path, &str),
    seen_only: bool,
    gone: &dyn Fn(f64, bool) -> bool,
) -> std::io::Result<()> {
    let _writing = crate::lock(&WRITING);
    let text = std::fs::read_to_string(log)?;
    let first = text.lines().next().unwrap_or_default();
    let first: serde_json::Value = serde_json::from_str(first).unwrap_or_default();
    if first["robot"]
        .as_str()
        .is_some_and(|theirs| theirs != robot)
    {
        return Ok(());
    }
    let mut kept = String::with_capacity(text.len());
    let (mut pictures, mut said) = (Vec::new(), false);
    for line in text.lines() {
        let read: serde_json::Value = serde_json::from_str(line).unwrap_or_default();
        if read["robot"].is_string() {
            kept.push_str(line);
            kept.push('\n');
            continue;
        }
        let event = &read["event"];
        let seen = is_sight(event);
        // A line cut short by a crash has no time: it goes with any of the others'. A picture
        // shown again is as old as when it was taken.
        let taken_s = event["stamp_s"].as_f64().filter(|s| *s > 0.0);
        let at_s = taken_s.or_else(|| read["ts"].as_f64());
        let goes = (seen || !seen_only) && at_s.is_none_or(|at_s| gone(at_s, seen));
        if goes {
            said |= at_s.is_some();
            if event["kind"] == "snapshot" {
                pictures.push(event["id"].as_str().unwrap_or_default().to_owned());
            }
        } else {
            kept.push_str(line);
            kept.push('\n');
        }
    }
    if kept.len() == text.len() {
        return Ok(());
    }
    let blobs = log.with_extension("");
    for id in pictures {
        // One already gone is what is wanted.
        let _ = std::fs::remove_file(blobs.join(format!("{id}.jpg")));
    }
    if said {
        // Its messages have no times: what was said and shown then cannot be told from the rest.
        let _ = std::fs::remove_file(log.with_extension("history.json"));
    }
    // In place: the session that writes this log goes on at the file's end.
    std::fs::write(log, kept)
}

/// Whether an event is what a camera showed.
fn is_sight(event: &serde_json::Value) -> bool {
    const LOOKS: [&str; 8] = [
        "look",
        "point",
        "segment",
        "when",
        "recall",
        "search_views",
        "changes",
        "inspect_object",
    ];
    match event["kind"].as_str() {
        Some("snapshot") => true,
        Some("tool_started" | "tool_finished") => {
            LOOKS.contains(&event["tool"].as_str().unwrap_or_default())
        }
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_time_goes_from_the_logs_with_its_pictures_and_its_conversation() {
        let dir = tempfile::tempdir().unwrap();
        let session = |name: &str, times: [f64; 3]| {
            let log = dir.path().join(format!("{name}.ndjson"));
            std::fs::create_dir_all(dir.path().join(name)).unwrap();
            std::fs::write(dir.path().join(name).join("s1.jpg"), b"jpeg").unwrap();
            std::fs::write(dir.path().join(format!("{name}.history.json")), b"{}").unwrap();
            let [user, look, picture] = times;
            let lines = [
                json!({"seq": 1, "ts": user, "event": {"kind": "user", "text": "the safe"}}),
                json!({"seq": 2, "ts": look, "event": {"kind": "tool_finished", "tool": "look"}}),
                json!({"seq": 3, "ts": picture, "event": {"kind": "snapshot", "id": "s1"}}),
            ];
            let text: Vec<String> = lines.iter().map(ToString::to_string).collect();
            std::fs::write(&log, text.join("\n") + "\n").unwrap();
            log
        };
        let early = session("session-1", [10.0, 11.0, 12.0]);
        let late = session("session-2", [100.0, 101.0, 102.0]);
        let lines = |log: &Path| std::fs::read_to_string(log).unwrap().lines().count();
        let there = |path: &str| dir.path().join(path).exists();

        let theirs = dir.path().join("session-3.ndjson");
        std::fs::write(
            &theirs,
            "{\"robot\": \"other\"}\n{\"ts\": 10.0, \"event\": {}}\n",
        )
        .unwrap();
        let logs = (dir.path(), "g1");
        forget(logs, true, &|at, _| at > 50.0).unwrap();
        assert_eq!((lines(&early), lines(&late)), (3, 1), "only what was seen");
        assert!(there("session-1/s1.jpg") && !there("session-2/s1.jpg"));
        assert!(!there("session-2.history.json"), "it was shown there");

        forget(logs, false, &|at, _| at < 50.0).unwrap();
        assert_eq!(lines(&theirs), 2, "another robot's");
        assert_eq!((lines(&early), lines(&late)), (0, 1));
        assert!(!there("session-1/s1.jpg") && !there("session-1.history.json"));
        assert!(forget((&dir.path().join("none"), "g1"), false, &|_, _| true).is_ok());
    }

    #[test]
    fn a_kept_picture_shown_again_goes_by_when_it_was_taken() {
        let dir = tempfile::tempdir().unwrap();
        let log = dir.path().join("session-1.ndjson");
        let folder = dir.path().join("session-1");
        std::fs::create_dir_all(&folder).unwrap();
        for id in ["s1", "s2"] {
            std::fs::write(folder.join(format!("{id}.jpg")), b"jpeg").unwrap();
        }
        // Both shown today, the first of them taken yesterday.
        let shown = |seq: u32, id: &str, taken_s: f64| {
            json!({"seq": seq, "ts": 1000.0 + f64::from(seq),
                   "event": {"kind": "snapshot", "id": id, "stamp_s": taken_s}})
        };
        let lines = [shown(1, "s1", 100.0), shown(2, "s2", 1001.5)];
        std::fs::write(&log, format!("{}\n{}\n", lines[0], lines[1])).unwrap();
        forget((dir.path(), "g1"), true, &|at, _| at < 500.0).unwrap();
        assert!(!folder.join("s1.jpg").exists() && folder.join("s2.jpg").exists());
    }
}
