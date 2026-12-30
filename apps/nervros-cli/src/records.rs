//! What the agent has done, read back: a session log replayed, the missions and skill gaps the
//! ledger keeps, and a session turned into an eval case; and a time of it forgotten.

use std::fmt::Write as _;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use anyhow::{Context as _, Result, bail};
use nervros_core::memory::{Kept, Period, Records, Scope, WorldMemory, clock};
use nervros_core::mission::ledger::Ledger;
use nervros_core::profile::Profile;
use serde_json::Value;

/// A session log by path, or `last` for the newest under the state folder.
fn session_log(which: &str) -> Result<PathBuf> {
    if which != "last" {
        return Ok(PathBuf::from(which));
    }
    let logs = nervros_core::app::state_dir().join("logs");
    std::fs::read_dir(&logs)
        .with_context(|| format!("reading {}", logs.display()))?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "ndjson"))
        .max_by_key(|p| p.metadata().and_then(|m| m.modified()).ok())
        .context("no session log yet")
}

/// Prints a session log as it happened, each line with its time into the session.
pub fn replay(which: &str) -> Result<()> {
    let path = session_log(which)?;
    let text =
        std::fs::read_to_string(&path).with_context(|| format!("reading {}", path.display()))?;
    // Times count from the first line that has one; a line without is shown as such.
    let mut start = None;
    for line in text
        .lines()
        .filter_map(|l| serde_json::from_str::<Value>(l).ok())
    {
        let at = line["ts"].as_f64().map(|ts| ts - *start.get_or_insert(ts));
        if let Some(text) = describe(&line["event"]) {
            match at {
                Some(at) => println!("{at:7.1}s  {text}"),
                None => println!("{:>8}  {text}", "?"),
            }
        }
    }
    Ok(())
}

/// Logged or kept text on one terminal line.
fn flat(text: &str) -> String {
    crate::printable(text, " ")
}

/// One logged event as a line, or nothing for the ones not worth a line.
fn describe(e: &Value) -> Option<String> {
    let s = |k: &str| flat(e[k].as_str().unwrap_or_default());
    Some(match e["kind"].as_str().unwrap_or_default() {
        "user" => format!("you> {}", s("text")),
        "steer" => format!("you, while it worked> {}", s("text")),
        "reply" => format!("robot> {}", s("text")),
        "report" => format!("report> {}", s("text")),
        "tool_started" => format!("  > {} {}", s("tool"), e["args"]),
        "tool_finished" => format!("  < {} {} {}", s("tool"), s("status"), s("message")),
        "approval_requested" => format!("  ? approve {}: {}", s("tool"), s("reason")),
        "approval_resolved" => {
            let said = match e["not_approved"].as_str() {
                None if e["approved"].as_bool() == Some(true) => "approved",
                Some("changed") => "changed in words",
                Some("unanswered") => "nobody answered",
                Some("disarmed") => "disarmed",
                _ => "denied",
            };
            format!("  ? {said}")
        }
        "asked" => {
            let choices = e["choices"].as_array().map_or(&[][..], Vec::as_slice);
            let choices: Vec<String> = choices
                .iter()
                .filter_map(|c| c["label"].as_str().map(flat))
                .collect();
            let choices = if choices.is_empty() {
                String::new()
            } else {
                format!(" ({})", choices.join(" / "))
            };
            format!("  ? {}{choices}", s("text"))
        }
        "answered" if e["answer"].is_null() => "  nobody answered".to_owned(),
        "answered" => format!("  answered: {}", s("answer")),
        "started_afresh" => "  [forgotten, with the conversation up to here]".to_owned(),
        "mission_planned" => {
            let steps: Vec<String> = e["steps"]
                .as_array()
                .map_or(&[][..], Vec::as_slice)
                .iter()
                .filter_map(|st| st["summary"].as_str().map(flat))
                .collect();
            format!("  plan: {}", steps.join(" -> "))
        }
        "mission_progress" if s("node").is_empty() => format!("  [{} {}]", s("step"), s("status")),
        "step_judged" => {
            let what = match e["work"].as_str() {
                Some("done") => "checked",
                Some("notdone") => "did not do its work",
                _ => "could not be checked",
            };
            format!("  [{} {what}: {}]", s("step"), s("detail"))
        }
        "mission_finished" => {
            let mut line = format!("  [mission {}]", s("outcome"));
            if !s("failed_step").is_empty() {
                let _ = write!(line, " at {}: {}", s("failed_step"), s("reason"));
            }
            line
        }
        "model_call" => {
            let n = |k: &str| e[k].as_u64().unwrap_or_default();
            format!(
                "  . {} {} ms: {} in ({} cached), {} out",
                s("model"),
                n("ms"),
                n("input_tokens"),
                n("cached_tokens"),
                n("output_tokens")
            )
        }
        "notice" => format!("  ! {}", s("text")),
        "error" => format!("  error: {}", s("text")),
        // What the live printer shows, so a replay leaves out no stop or arming.
        "halted" => format!("  [halted: {}]", s("reason")),
        "stopped" if e["ok"].as_bool() == Some(true) => {
            format!("  [the robot stopped: {}]", s("detail"))
        }
        "stopped" => format!("  ! the robot did not confirm the stop: {}", s("detail")),
        "armed" => format!(
            "  [{}]",
            if e["armed"].as_bool() == Some(true) {
                "armed"
            } else {
                "observe only"
            }
        ),
        "approval_edited" => format!("  ? edited: {}", s("reason")),
        "edit_rejected" => format!("  ? edit rejected: {}", s("message")),
        "compacted" => format!(
            "  [condensed from {} to {} tokens]",
            e["before"].as_u64().unwrap_or_default(),
            e["after"].as_u64().unwrap_or_default()
        ),
        _ => return None,
    })
}

/// The robot's memory.
fn open_memory(profile: &Profile) -> Result<Kept> {
    let state = nervros_core::app::state_dir();
    nervros_core::app::open_memory(profile, &state).with_context(|| {
        let path = nervros_core::app::memory_file(profile, &state);
        format!("opening {}", path.display())
    })
}

/// The robot's mission ledger.
fn open_ledger(profile: &Path) -> Result<Arc<Ledger>> {
    Ok(open_memory(&crate::load(profile)?)?.ledger)
}

/// The latest missions, or one in full by its id.
pub fn missions(profile: &Path, id: Option<&str>, limit: usize) -> Result<()> {
    let ledger = open_ledger(profile)?;
    let now = nervros_core::now_s();
    let list = match id {
        Some(id) => ledger.mission(id)?,
        None => ledger.recent(limit)?,
    };
    for m in &list {
        // A faulted run says nothing about its plan; it is told apart from the plan's failures.
        let fault = if m.fault.is_empty() {
            String::new()
        } else {
            format!(", fault: {}", flat(&m.fault))
        };
        // One still running, or one an earlier NervROS left running, has no end to measure.
        let lasted = if m.ended > m.started {
            format!(", {:.0} s", m.ended - m.started)
        } else {
            String::new()
        };
        println!(
            "{} {} ago: {} ({}{fault}{lasted})",
            // A version 7 id begins with its millisecond: this much tells missions apart.
            &m.id[..m.id.len().min(13)],
            nervros_core::how_long(now - m.started),
            flat(&m.intent),
            m.outcome,
        );
        if !m.request.is_empty() {
            println!("    asked: {}", flat(&m.request));
        }
        if id.is_some() || m.outcome != "success" {
            for st in &m.steps {
                let time = st
                    .seconds
                    .map_or_else(String::new, |s| format!(" {s:.0} s"));
                let why = if st.reason.is_empty() {
                    String::new()
                } else {
                    format!(": {}", flat(&st.reason))
                };
                println!(
                    "    {} {} {} {}{time}{why}",
                    flat(&st.id),
                    flat(&st.skill),
                    flat(&st.target),
                    st.outcome
                );
            }
        }
    }
    if list.is_empty() {
        println!("no missions");
    }
    Ok(())
}

/// The requests no skill could do, newest first.
pub fn gaps(profile: &Path, limit: usize) -> Result<()> {
    let ledger = open_ledger(profile)?;
    let now = nervros_core::now_s();
    let gaps = ledger.gaps(limit)?;
    if gaps.is_empty() {
        println!("no skill gaps: every request so far had a skill for it");
    }
    for g in gaps {
        let nearest = if g.nearest.is_empty() {
            String::new()
        } else {
            format!(" (nearest: {})", flat(&g.nearest))
        };
        println!(
            "{} ago: \"{}\": {}{nearest}",
            nervros_core::how_long(now - g.at),
            flat(&g.request),
            flat(&g.reason)
        );
    }
    Ok(())
}

/// The proposed fixes, each accepted one with its step's record before and since; with
/// `dismiss`, that one turned down first.
pub fn inbox(profile_path: &Path, dismiss: Option<u32>) -> Result<()> {
    let profile = crate::load(profile_path)?;
    let file = nervros_core::app::inbox_file(&profile, &nervros_core::app::state_dir());
    if let Some(id) = dismiss {
        nervros_core::mission::inbox::dismiss_in(&file, id).map_err(anyhow::Error::msg)?;
        println!("dismissed {id}");
    }
    let proposals = nervros_core::mission::inbox::Inbox::read(&file);
    let ledger = open_ledger(profile_path)?;
    for p in &proposals {
        println!("{} [{:?}]", flat(&p.line()), p.state);
        if let Some(at) = p.accepted_at {
            #[expect(clippy::cast_precision_loss, reason = "seconds since 1970")]
            let since = ledger.track_since(&p.skill, &p.target, at as f64)?;
            let said = nervros_core::mission::ledger::Track::said;
            println!(
                "    before: {}; since: {}",
                said(p.before.as_ref()),
                said(since.as_ref())
            );
        }
    }
    if proposals.is_empty() {
        println!("no proposals");
    }
    Ok(())
}

/// What the robot did over the last `hours`, from its ledger, incidents and goals.
pub fn digest(profile: &Path, hours: f64) -> Result<()> {
    if !(hours.is_finite() && hours > 0.0) {
        bail!("--hours is more than 0");
    }
    let since = nervros_core::now_s() - hours * 3600.0;
    let missions = open_ledger(profile)?.since(since)?;
    let profile = crate::load(profile)?;
    let state = nervros_core::app::state_dir();
    let (file, _) = nervros_core::app::incident_files(&profile, &state);
    let incidents: Vec<_> = nervros_core::incident::read(&file)
        .into_iter()
        .filter(|i| i.opened_s >= since)
        .collect();
    let goals = nervros_core::mission::goals::Goals::new(Some(nervros_core::app::goals_file(
        &profile, &state,
    )))
    .all();
    println!(
        "{}",
        nervros_core::mission::digest::compose(&nervros_core::mission::digest::Period {
            hours,
            missions: &missions,
            world: &[],
            incidents: &incidents,
            goals: &goals,
        })
    );
    Ok(())
}

/// The robot's incidents, newest first, or one in full by its id.
pub fn incidents(profile: &Path, id: Option<&str>, limit: usize) -> Result<()> {
    let profile = crate::load(profile)?;
    let (file, _) = nervros_core::app::incident_files(&profile, &nervros_core::app::state_dir());
    let all = nervros_core::incident::read(&file);
    let now = nervros_core::now_s();
    if let Some(id) = id {
        let Some(incident) = all.iter().find(|i| i.id.eq_ignore_ascii_case(id)) else {
            bail!("no incident {id} in {}", file.display());
        };
        print!("{}", crate::printable(&incident.text(now), "\n"));
        return Ok(());
    }
    if all.is_empty() {
        println!("no incidents kept yet ({})", file.display());
    }
    for i in all.iter().rev().take(limit) {
        println!(
            "{} {} ago: {}",
            i.id,
            nervros_core::how_long(now - i.opened_s),
            flat(&i.headline())
        );
    }
    Ok(())
}

/// What `forget` is told.
#[derive(Debug, clap::Args)]
pub struct ForgetArgs {
    /// Of when, such as "yesterday afternoon", "today 14:00 to 16:00" or "last 2 h".
    #[arg(long)]
    when: Option<String>,
    /// Only what the cameras saw of this room, by its id or name; needs the robot.
    #[arg(long)]
    place: Option<String>,
    /// Only pictures, and what was seen in them.
    #[arg(long)]
    pictures: bool,
    /// All there is, of all time.
    #[arg(long, conflicts_with_all = ["when", "place"])]
    everything: bool,
    /// Delete without asking.
    #[arg(long)]
    yes: bool,
}

/// Deletes what the robot remembers of a time or a room, or all of it, after saying how much that
/// is. The world model deletes its pictures when it runs.
pub async fn forget(profile_path: &Path, args: ForgetArgs) -> Result<()> {
    if args.when.is_none() && args.place.is_none() && !args.everything && !args.pictures {
        bail!("say what to forget: --when, --place, --pictures or --everything");
    }
    let profile = crate::load(profile_path)?;
    // A session that runs holds the conversation, the notes and the incidents, and writes them again.
    let _robot =
        nervros_core::app::take_robot(&nervros_core::app::state_dir(), &profile.robot.name)
            .context("forget in its window or chat, or close that first")?;
    let now = nervros_core::now_s();
    let period = match &args.when {
        Some(when) => clock::period(when, now).map_err(anyhow::Error::msg)?,
        None => Period::ALWAYS,
    };
    let records = records(&profile).await?;
    let room = match &args.place {
        Some(place) => Some(records.area(place).await.map_err(anyhow::Error::msg)?),
        None => None,
    };
    let scope = Scope {
        period,
        seen_only: args.pictures || room.is_some(),
        room,
    };
    let there = records.tally(&scope).await.map_err(anyhow::Error::msg)?;
    let of = match args.when {
        Some(_) => format!(
            " from {} to {}",
            clock::said(period.from_s, now),
            clock::said(period.to_s.min(now), now)
        ),
        None => String::new(),
    };
    println!("this deletes {}{of} for good", there.said());
    if !args.yes {
        print!("type \"forget\" to go on: ");
        std::io::stdout().flush()?;
        let mut answer = String::new();
        std::io::stdin().read_line(&mut answer)?;
        if answer.trim() != "forget" {
            println!("nothing was deleted");
            return Ok(());
        }
    }
    let (gone, left) = records.forget(&scope).await.map_err(anyhow::Error::msg)?;
    println!("deleted {}", gone.said());
    if !left.is_empty() {
        bail!("not all of it: {}", left.join("; "));
    }
    Ok(())
}

/// Every record of the robot, the world model's when it can be reached.
async fn records(profile: &Profile) -> Result<Records> {
    let state = nervros_core::app::state_dir();
    let (incidents, _) = nervros_core::app::incident_files(profile, &state);
    #[cfg(feature = "ros")]
    let robot = Some(crate::live(profile).await?);
    #[cfg(not(feature = "ros"))]
    let robot = None;
    let keyframes = nervros_core::app::keyframes_dir(profile, &state);
    Ok(Records {
        kept: open_memory(profile)?,
        world: WorldMemory::new(robot, profile.world.clone()),
        places: nervros_core::places::Places::new(
            profile,
            nervros_core::app::places_file(profile, &state),
        ),
        incidents: Arc::new(nervros_core::incident::Store::open(Some(incidents))),
        keyframes: Some(nervros_core::vision::Keyframes::kept_in(keyframes)),
        logs: Some(state.join("logs")),
        robot: profile.robot.name.clone(),
    })
}

/// A session as an eval case: printed, or appended to a suite file.
pub fn case(which: &str, id: &str, append: Option<&Path>) -> Result<()> {
    let path = session_log(which)?;
    let log =
        std::fs::read_to_string(&path).with_context(|| format!("reading {}", path.display()))?;
    let drawn = nervros_core::evalcase::from_log(&log, id);
    if drawn.case.say.is_empty() {
        bail!("{} has no operator messages", path.display());
    }
    match append {
        Some(suite) => {
            let why = crate::printable(&drawn.why, " ");
            let id = nervros_core::evalcase::append(suite, drawn, &path)
                .with_context(|| format!("appending to {}", suite.display()))?;
            println!("appended case {id} to {} ({why})", suite.display());
        }
        None => print!(
            "# {}\n{}",
            crate::printable(&drawn.why, " "),
            nervros_core::evalcase::to_toml(&drawn.case)?
        ),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    #[test]
    fn a_replay_tells_what_was_asked_answered_and_checked() {
        let line = |event: Value| describe(&event).unwrap();
        let asked = json!({"kind": "asked", "id": 1, "text": "How far?",
                           "choices": [{"label": "0.5 m"}, {"label": "1 m"}]});
        assert_eq!(line(asked), "  ? How far? (0.5 m / 1 m)");
        let answer = |answer: Value| line(json!({"kind": "answered", "id": 1, "answer": answer}));
        assert_eq!(answer(json!("1 m")), "  answered: 1 m");
        assert_eq!(answer(Value::Null), "  nobody answered");
        let resolved = |why: &str| {
            line(
                json!({"kind": "approval_resolved", "id": 1, "approved": false,
                        "not_approved": why}),
            )
        };
        assert_eq!(resolved("changed"), "  ? changed in words");
        assert_eq!(resolved("unanswered"), "  ? nobody answered");
        let judged = json!({"kind": "step_judged", "id": "m", "step": "s2", "work": "notdone",
                            "detail": "the left hand holds nothing"});
        assert_eq!(
            line(judged),
            "  [s2 did not do its work: the left hand holds nothing]"
        );
        assert_eq!(describe(&Value::Null), None, "a log's first line");
    }
}
