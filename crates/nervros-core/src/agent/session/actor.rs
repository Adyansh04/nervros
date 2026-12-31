//! The loop that owns the conversation and serves every command at once.

use std::sync::Arc;
use std::sync::atomic::Ordering;

use serde_json::{Value, json};
use tokio::sync::mpsc;
use tokio::task::JoinHandle;
use tracing::Instrument as _;

use super::approval::{Answer, typed};
use super::calls::Caller;
use super::config::PULSE_PERIOD;
use super::event::{Command, Event, is_stop_word};
use super::turn::{Origin, TurnFlags, limited, run_turn, turn_span};
use super::window::{COMPACT_ROOM, Condense, compact, room_for};
use super::{Shared, save};
use crate::llm::{AgentSource, History};
use crate::lock;
use crate::tools::{Registry, Status};

/// How long a stop of the robot may go unanswered before the operator is told it may still move.
const STOP_WAIT: std::time::Duration = std::time::Duration::from_secs(20);
/// Mission reports kept while a turn runs; older ones give way.
const MAX_QUEUED_REPORTS: usize = 16;
/// Notes kept for the operator's next message; older ones give way.
const MAX_NOTES: usize = 8;

#[expect(
    clippy::too_many_lines,
    reason = "one arm per command, each a few lines"
)]
pub(super) async fn actor(
    mut rx: mpsc::UnboundedReceiver<Command>,
    shared: Arc<Shared>,
    source: Arc<dyn AgentSource>,
    registry: Arc<Registry>,
) {
    let mut history = shared.config.resume.clone().unwrap_or_default();
    let mut turns = 0u64;
    let mut pulse = tokio::time::interval(PULSE_PERIOD);
    pulse.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
    let mut running: Option<(u64, JoinHandle<Option<History>>)> = None;
    // Calls the operator made from the window, which a stop of the robot ends too.
    let mut operator_runs: Vec<JoinHandle<()>> = Vec::new();
    let mut reports: Vec<String> = Vec::new();
    let mut dropped_reports = 0_usize;
    // Nobody asked for a report's reply, so a message sent during one waits for it, not refused.
    let (mut answering_report, mut queued) = (false, None::<String>);
    // The conversation is dropped once the reply under way is given.
    let mut afresh = false;
    let start = |turn: u64, origin: Origin, history: &History| {
        let span = turn_span(turn, &origin);
        let task = run_turn(
            turn,
            origin,
            history.clone(),
            Arc::clone(&shared),
            Arc::clone(&source),
            Arc::clone(&registry),
        );
        // Ended by itself, the turn's own history says what happened; cut off, `working` does.
        let ran = Arc::clone(&shared);
        let task = async move {
            let out = task.await;
            lock(&ran.working).take();
            out
        };
        let task = limited(turn, Arc::clone(&shared), task).instrument(span);
        (turn, tokio::spawn(task))
    };
    loop {
        let finished = async {
            match running.as_mut() {
                Some((_, handle)) => handle.await,
                None => std::future::pending().await,
            }
        };
        tokio::select! {
            biased;
            _ = pulse.tick(), if shared.config.pulse.is_some() => {
                if let Some(p) = &shared.config.pulse {
                    p.pulse();
                }
            }
            cmd = rx.recv() => {
                let Some(cmd) = cmd else { break };
                // "Stop" in a card's line answers nothing: it stops the robot wherever it is typed.
                let cmd = match cmd {
                    Command::Answer { text, .. } | Command::Change { text, .. }
                        if is_stop_word(&text) => Command::StopMission,
                    cmd => cmd,
                };
                let typed_now = matches!(cmd, Command::User(_));
                let cmd = match cmd {
                    Command::Begin(text) => Command::User(text),
                    cmd => cmd,
                };
                match cmd {
                    Command::User(text) => {
                        // The operator speaking is a new say on what they want.
                        shared.denials.store(0, Ordering::SeqCst);
                        lock(&shared.denied).clear();
                        // What waits on the operator takes what they type: the newest question,
                        // else the newest request.
                        let asks = shared.config.asks.as_ref().filter(|_| typed_now);
                        if let Some(said) = asks.and_then(|a| a.answer(None, &text)) {
                            lock(&shared.steer_heard).push(said);
                            continue;
                        }
                        if let Some(id) = shared.newest_request().filter(|_| typed_now) {
                            let answer = typed(&text);
                            let changes = matches!(answer, Answer::Change(_));
                            if let Some((turn, _)) = running.as_ref().filter(|_| changes) {
                                lock(&shared.steer_heard).push(text.clone());
                                shared.emit(Event::Steer { turn: *turn, text: text.clone() });
                            }
                            // A card a click raised has no turn to change it in: the words begin one.
                            let begins = changes && running.is_none();
                            shared.answer(id, if begins { Answer::Deny } else { answer });
                            if !begins {
                                continue;
                            }
                        }
                        if let Some((turn, _)) = &running {
                            if answering_report {
                                if queued.is_none() {
                                    queued = Some(text);
                                    shared.emit(Event::Notice { text: "queued until the reply to the report ends".into() });
                                } else {
                                    shared.emit(Event::Notice { text: "one message is queued already; wait or stop it".into() });
                                }
                            } else {
                                // Steering: the model reads it with its next tool result.
                                lock(&shared.steer).push(text.clone());
                                shared.emit(Event::Steer { turn: *turn, text });
                            }
                            continue;
                        }
                        turns += 1;
                        running = Some(start(turns, Origin::User(text), &history));
                        answering_report = false;
                    }
                    // Taken as the operator's words above.
                    Command::Begin(_) => {}
                    Command::Note(text) => {
                        // The newest few: they wait for the operator's next message.
                        let mut notes = lock(&shared.notes);
                        if notes.len() >= MAX_NOTES {
                            notes.remove(0);
                        }
                        notes.push(text);
                    }
                    Command::Resync => shared.emit(Event::Open {
                        approvals: lock(&shared.approvals).keys().copied().collect(),
                        questions: shared.config.asks.as_ref().map(|a| a.open()).unwrap_or_default(),
                        turn: running.is_some(),
                    }),
                    Command::Report(text) => {
                        // A turn that runs long while schedules keep reporting would otherwise
                        // gather reports without end; the newest say where things stand.
                        if reports.len() >= MAX_QUEUED_REPORTS {
                            reports.remove(0);
                            dropped_reports += 1;
                        }
                        reports.push(text);
                        if running.is_none() {
                            turns += 1;
                            running = Some(start(turns, Origin::Report(take_reports(&mut reports, &mut dropped_reports)), &history));
                            answering_report = true;
                        }
                    }
                    Command::StopGeneration | Command::StopMission => {
                        let mission = cmd == Command::StopMission;
                        if queued.take().is_some() {
                            shared.emit(Event::Notice { text: "the queued message was dropped".into() });
                        }
                        if let Some((turn, handle)) = running.take() {
                            handle.abort();
                            cut_off(&shared, &mut history);
                            shared.emit(Event::TurnFinished { turn });
                            // What was forgotten in the turn goes, also when its reply is cut off.
                            if std::mem::take(&mut afresh) {
                                drop_conversation(&shared, &mut history);
                            }
                        }
                        if mission {
                            operator_runs.drain(..).for_each(|h| h.abort());
                        }
                        halt(&shared, mission);
                        // Esc stops the reply to say something else: what was said meanwhile goes
                        // now. A stop of the robot drops it.
                        let said = std::mem::take(&mut *lock(&shared.steer));
                        if !said.is_empty() && mission {
                            shared.emit(Event::Notice {
                                text: format!(
                                    "the stop dropped what you said meanwhile (\"{}\"); say it \
                                     again if it still holds",
                                    said.join(" ")
                                ),
                            });
                        } else if !said.is_empty() {
                            turns += 1;
                            running = Some(start(turns, Origin::User(said.join(" ")), &history));
                            answering_report = false;
                        }
                    }
                    Command::Compact | Command::CompactUpTo { .. } => {
                        if running.is_some() {
                            shared.emit(Event::Notice { text: "still working on the last message; compact after it".into() });
                            continue;
                        }
                        let how = match cmd {
                            Command::CompactUpTo { keep } => Condense::UpTo(keep),
                            _ => Condense::Now,
                        };
                        turns += 1;
                        running = Some((turns, compaction(turns, &shared, &source, &registry, history.clone(), how)));
                        answering_report = false;
                    }
                    Command::Restore(earlier) => {
                        if running.is_some() {
                            shared.emit(Event::Notice { text: "still working on the last message; resume after it".into() });
                            continue;
                        }
                        shared.emit(Event::Restored { exchanges: earlier.exchanges() });
                        history = earlier;
                        // Whose reasoning it holds is not kept: the next model starts without it.
                        *lock(&shared.answered_by) = None;
                    }
                    Command::StartAfresh if running.is_some() => afresh = true,
                    Command::StartAfresh => drop_conversation(&shared, &mut history),
                    Command::Approve(id) => shared.answer(id, Answer::Approve),
                    Command::AllowForSession(id) => shared.answer(id, Answer::AllowForSession),
                    Command::Deny(id) => shared.answer(id, Answer::Deny),
                    Command::Edit { id, args } => shared.answer(id, Answer::Edit(args)),
                    Command::Change { id, text } => {
                        if let Some((turn, _)) = &running {
                            lock(&shared.steer_heard).push(text.clone());
                            shared.emit(Event::Steer { turn: *turn, text: text.clone() });
                            shared.answer(id, Answer::Change(text));
                        } else {
                            shared.answer(id, Answer::Deny);
                            turns += 1;
                            running = Some(start(turns, Origin::User(text), &history));
                            answering_report = false;
                        }
                    }
                    Command::Answer { id, text } => {
                        let asks = shared.config.asks.as_ref();
                        if let Some(said) = asks.and_then(|a| a.answer(Some(id), &text)) {
                            lock(&shared.steer_heard).push(said);
                        }
                    }
                    Command::TurnDown(id) => {
                        if let Some(asks) = &shared.config.asks {
                            asks.turn_down(id);
                        }
                    }
                    Command::Run { tool, args } => match registry.get(&tool).cloned() {
                        Some(tool) => {
                            let shared = Arc::clone(&shared);
                            operator_runs.retain(|h| !h.is_finished());
                            operator_runs.push(tokio::spawn(async move {
                                let flags = TurnFlags::default();
                                shared.invoke(&tool, 0, args, &flags, Caller::Operator).await;
                            }));
                        }
                        None => shared.emit(Event::Notice { text: format!("there is no tool {tool}") }),
                    },
                    Command::Arm | Command::Disarm => {
                        let armed = cmd == Command::Arm;
                        shared.guard.set_armed(armed);
                        if !armed {
                            shared.deny_acts();
                        }
                        shared.emit(Event::Armed { armed });
                    }
                }
            }
            done = finished => {
                if let Some((turn, _)) = running.take() {
                    if let Ok(Some(updated)) = done {
                        history = updated;
                        save(&shared, &history);
                    } else {
                        cut_off(&shared, &mut history);
                    }
                    shared.emit(Event::TurnFinished { turn });
                    if std::mem::take(&mut afresh) {
                        drop_conversation(&shared, &mut history);
                    }
                }
                // What the operator said that no tool result carried goes in a turn of its own.
                let unread = std::mem::take(&mut *lock(&shared.steer));
                if let Some(text) = queued.take().or_else(|| (!unread.is_empty()).then(|| unread.join(" "))) {
                    turns += 1;
                    running = Some(start(turns, Origin::User(text), &history));
                    answering_report = false;
                } else if !reports.is_empty() {
                    turns += 1;
                    running = Some(start(turns, Origin::Report(take_reports(&mut reports, &mut dropped_reports)), &history));
                    answering_report = true;
                }
            }
        }
    }
}

/// Ends the conversation so far: the model reads none of it again, and its file is emptied.
fn drop_conversation(shared: &Shared, history: &mut History) {
    *history = History::default();
    save(shared, history);
    *lock(&shared.answered_by) = None;
    shared.emit(Event::StartedAfresh);
}

/// Condenses the conversation as a turn of its own, so a stop is never held up by a summary.
fn compaction(
    turn: u64,
    shared: &Arc<Shared>,
    source: &Arc<dyn AgentSource>,
    registry: &Arc<Registry>,
    mut history: History,
    how: Condense,
) -> JoinHandle<Option<History>> {
    let (shared, source, registry) = (Arc::clone(shared), Arc::clone(source), Arc::clone(registry));
    tokio::spawn(async move {
        shared.emit(Event::TurnStarted { turn });
        let room = room_for(&shared, &source, &registry).unwrap_or(COMPACT_ROOM);
        compact(&shared, &source, &mut history, room, how).await;
        Some(history)
    })
}

/// Denies what waits for approval and, for a stop of the robot, calls its stop too.
fn halt(shared: &Arc<Shared>, robot: bool) {
    let pending: Vec<u64> = lock(&shared.approvals).keys().copied().collect();
    for id in pending {
        shared.answer(id, Answer::Deny);
    }
    if let Some(asks) = &shared.config.asks {
        asks.drop_all();
    }
    let stop = shared.stop.as_ref().filter(|_| robot);
    if robot {
        shared.guard.note_stop();
    }
    // Sent before anything else, and answered within STOP_WAIT whatever the robot does.
    if let Some(stop) = stop.cloned() {
        let shared = Arc::clone(shared);
        tokio::spawn(async move {
            let (ok, detail) =
                match tokio::time::timeout(STOP_WAIT, stop.call(json!({"reason": "operator"})))
                    .await
                {
                    Ok(out) if out.status == Status::Succeeded => (true, stopped_state(&out.data)),
                    Ok(out) => (false, out.message),
                    Err(_) => (
                        false,
                        format!(
                            "the stop got no answer in {} s: the robot may still be moving",
                            STOP_WAIT.as_secs()
                        ),
                    ),
                };
            shared.emit(Event::Stopped { ok, detail });
        });
    }
    // Turned down, so not left for the next session to ask again; off the actor, as a slow disk
    // must not hold up the next command. Detached: the write ends on its own.
    let waited = !std::mem::take(&mut *lock(&shared.waiting)).is_empty();
    if waited {
        let shared = Arc::clone(shared);
        tokio::task::spawn_blocking(move || shared.write_waiting());
    }
    // The robot's own answer comes as `Stopped`; until then it is only asked.
    let reason = if stop.is_some() {
        "the operator stopped the reply and asked the robot to stop"
    } else {
        "the operator stopped the reply"
    };
    shared.emit(Event::Halted {
        reason: reason.into(),
    });
}

/// The robot's own words for its state after a stop, or why nothing was running: the stop
/// tool's answer is for the model, the operator reads a line.
fn stopped_state(data: &Value) -> String {
    ["state", "note"]
        .iter()
        .find_map(|key| data[key].as_str())
        .map_or_else(|| data.to_string(), str::to_owned)
}

/// Keeps what a turn cut off before its end had been asked and had done.
fn cut_off(shared: &Shared, history: &mut History) {
    if let Some((request, flags)) = lock(&shared.working).take() {
        let done = lock(&flags.done).clone();
        history.cut_off(&request, &done);
        save(shared, history);
    }
}

/// The queued reports as one message, saying how many gave way to newer ones.
fn take_reports(reports: &mut Vec<String>, dropped: &mut usize) -> String {
    let mut text = reports.split_off(0).join("\n\n");
    if *dropped > 0 {
        text = format!(
            "({} older reports were dropped while the agent was busy.)\n\n{text}",
            std::mem::take(dropped)
        );
    }
    text
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    #[test]
    fn a_stop_reads_as_the_robot_words_it() {
        let state = json!({"stopped": true, "state": "holding posture; hands empty"});
        assert_eq!(super::stopped_state(&state), "holding posture; hands empty");
        let idle = json!({"stopped": true, "note": "nothing was running"});
        assert_eq!(super::stopped_state(&idle), "nothing was running");
        assert_eq!(
            super::stopped_state(&json!({"stopped": true})),
            r#"{"stopped":true}"#
        );
    }
}
