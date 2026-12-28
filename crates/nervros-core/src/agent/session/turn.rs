//! One turn: its tools, its time limit, and trying the routine role's models in order.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::json;

use super::Shared;
use super::calls::Caller;
use super::event::Event;
use super::window::{condense_after_overflow, fit_window, report_context};
use crate::contain::contained;
use crate::llm::{AgentSource, History, LoopTool, ToolReply};
use crate::providers::Role;
use crate::providers::router::Need;
use crate::tools::{Registry, Status};
use crate::{llm, lock};

/// Each model call's cost, to the log and to `used`, the context gauge's count; `answered` notes
/// that a call came back.
fn costs(
    shared: &Arc<Shared>,
    turn: u64,
    model: &str,
    used: &Arc<AtomicU64>,
    answered: &Arc<AtomicBool>,
) -> llm::OnCall {
    let (shared, model) = (Arc::clone(shared), model.to_owned());
    let (used, answered) = (Arc::clone(used), Arc::clone(answered));
    Arc::new(move |cost: llm::CallCost| {
        answered.store(true, Ordering::Relaxed);
        if cost.input_tokens > 0 {
            used.store(cost.input_tokens, Ordering::Relaxed);
        }
        shared.emit(Event::ModelCall {
            turn,
            model: model.clone(),
            input_tokens: cost.input_tokens,
            cached_tokens: cost.cached_tokens,
            output_tokens: cost.output_tokens,
            ms: cost.ms,
        });
    })
}

/// Passes a streamed reply's pieces to the UI; `answered` notes that the reply began.
fn deltas(shared: &Arc<Shared>, turn: u64, answered: &Arc<AtomicBool>) -> llm::OnDelta {
    let (shared, answered) = (Arc::clone(shared), Arc::clone(answered));
    Arc::new(move |text: &str| {
        answered.store(true, Ordering::Relaxed);
        shared.emit(Event::ReplyDelta {
            turn,
            text: text.to_owned(),
        });
    })
}

/// A turn's span, named and shaped as OpenTelemetry's `GenAI` conventions name an agent's run, so
/// rig records the turn's token use on it and nests its model and tool calls inside.
pub(super) fn turn_span(turn: u64, origin: &Origin) -> tracing::Span {
    let empty = tracing::field::Empty;
    tracing::info_span!(
        "invoke_agent",
        otel.name = "invoke_agent nervros",
        gen_ai.operation.name = "invoke_agent",
        gen_ai.agent.name = "nervros",
        nervros.turn = turn,
        nervros.origin = match origin {
            Origin::User(_) => "operator",
            Origin::Report(_) => "report",
        },
        gen_ai.prompt = empty,
        gen_ai.completion = empty,
        gen_ai.usage.input_tokens = empty,
        gen_ai.usage.output_tokens = empty,
        gen_ai.usage.cache_read.input_tokens = empty,
        gen_ai.usage.cache_creation.input_tokens = empty,
        gen_ai.usage.tool_use_prompt_tokens = empty,
        gen_ai.usage.reasoning_tokens = empty,
    )
}

/// Runs a turn under its time limit. A turn over it ends with an error, as a stopped one does;
/// the operator's time on approvals and a wait for a model's limit are added back, and it never
/// runs out while an approval is open.
pub(super) async fn limited(
    turn: u64,
    shared: Arc<Shared>,
    task: impl Future<Output = Option<History>>,
) -> Option<History> {
    tokio::pin!(task);
    shared.waited_ms.store(0, Ordering::Relaxed);
    let started = Instant::now();
    let limit = shared.config.turn_time;
    let mut deadline = started + limit;
    loop {
        tokio::select! {
            out = &mut task => return out,
            () = tokio::time::sleep_until(deadline.into()) => {
                let asks = shared.config.asks.as_ref();
                if !lock(&shared.approvals).is_empty() || asks.is_some_and(|a| a.waiting()) {
                    deadline = Instant::now() + Duration::from_secs(1);
                    continue;
                }
                let waited = asks.map_or(0, |a| a.take_waited());
                shared.waited_ms.fetch_add(waited, Ordering::Relaxed);
                let credited = started + limit + Duration::from_millis(shared.waited_ms.load(Ordering::Relaxed));
                if credited > Instant::now() {
                    deadline = credited;
                    continue;
                }
                shared.emit(Event::Error {
                    turn,
                    text: format!("the turn took longer than {} s and was stopped", limit.as_secs()),
                });
                return None;
            }
        }
    }
}

/// Why no model answered a turn that none failed: each passed over, as for a spent budget, the
/// privacy mode or a model resting.
fn no_model(source: &dyn AgentSource, need: Need) -> String {
    let why = source.passed_over(Role::Routine, need);
    if why.is_empty() {
        "no model is available".to_owned()
    } else {
        format!("no model is available: {}", why.join("; "))
    }
}

/// Who started a turn.
pub(super) enum Origin {
    User(String),
    Report(String),
}

/// What the tools of one turn have done so far.
#[derive(Debug, Default)]
pub(super) struct TurnFlags {
    /// An act ran, so the turn is not retried on another model.
    pub(super) acted: AtomicBool,
    /// What each act did, for the history when the reply after it is lost.
    pub(super) done: Mutex<Vec<String>>,
    /// Something started that reports back later, so no more tools can be called.
    pub(super) started: Arc<AtomicBool>,
    /// The model under way sees an image in a tool's result.
    pub(super) sees: AtomicBool,
    /// The calls running now are the turn's last: the model must answer after them.
    pub(super) last_calls: Arc<AtomicBool>,
}

/// This turn's tools, each call going through the guard and recorded in `flags`.
fn loop_tools(
    registry: &Registry,
    shared: &Arc<Shared>,
    turn: u64,
    flags: &Arc<TurnFlags>,
) -> Vec<LoopTool> {
    registry
        .iter()
        .map(|tool| {
            let (tool, shared, flags) = (Arc::clone(tool), Arc::clone(shared), Arc::clone(flags));
            let spec = tool.spec().into_owned();
            LoopTool {
                name: spec.name,
                description: spec.description,
                parameters: spec.parameters,
                invoke: Arc::new(move |args| {
                    let (tool, shared, flags) =
                        (Arc::clone(&tool), Arc::clone(&shared), Arc::clone(&flags));
                    Box::pin(async move {
                        let call = shared.invoke(&tool, turn, args, &flags, Caller::Model);
                        contained(call).await.unwrap_or_else(|why| crashed(&why))
                    })
                }),
            }
        })
        .collect()
}

/// What the model reads of a call that crashed.
fn crashed(why: &str) -> ToolReply {
    tracing::error!(why, "a tool crashed");
    json!({
        "status": Status::Failed.as_str(),
        "message": format!(
            "the tool crashed ({why}), so what it did is not known: check before trying it again"
        ),
    })
    .into()
}

/// Logs the turn's start and what started it, and gives the text the model gets.
fn announce(shared: &Shared, turn: u64, origin: Origin) -> String {
    shared.emit(Event::TurnStarted { turn });
    match origin {
        Origin::User(text) => {
            shared.emit(Event::User {
                turn,
                text: text.clone(),
            });
            let notes = std::mem::take(&mut *lock(&shared.notes));
            if notes.is_empty() {
                text
            } else {
                // Fenced as the robot's: a note can quote what a node logged.
                format!(
                    "{text}\n\n<robot-notes>Noticed by the robot since: {}.</robot-notes>",
                    crate::tools::fence_text(&notes.join("; "), "robot-notes")
                )
            }
        }
        Origin::Report(text) => {
            shared.emit(Event::Report {
                turn,
                text: text.clone(),
            });
            format!("{}\n{text}", llm::REPORT_MARK)
        }
    }
}

/// One model's go at the turn, asked again a little later when busy, and again for longer when no
/// model is left after it: its result, the history it leaves and the tokens it used.
async fn ask(
    (model, last): (&str, bool),
    (shared, source, flags): (&Arc<Shared>, &Arc<dyn AgentSource>, &Arc<TurnFlags>),
    (turn, text, tools): (u64, &str, &[LoopTool]),
    history: &History,
) -> (Result<String, llm::LlmError>, History, u64) {
    // The reasoning in the history is the last turn's model's, and only it takes it back, or
    // another of its provider's that sorts out for itself what it can read.
    let theirs = lock(&shared.answered_by).as_deref().is_none_or(|last| {
        last != model && !(source.binds_reasoning(last) && source.binds_reasoning(model))
    });
    let mut tries = 0;
    let mut updated = history.clone();
    if theirs {
        updated.drop_reasoning();
    }
    let sees = source.sees_results(model);
    flags.sees.store(sees, Ordering::SeqCst);
    if !sees {
        updated.drop_images();
    }
    // A try only appends: the next one starts from the same messages without copying them again.
    let start = updated.len();
    loop {
        updated.truncate(start);
        let used = Arc::new(AtomicU64::new(0));
        let answered = Arc::new(AtomicBool::new(false));
        let setup = llm::TurnSetup {
            preamble: &shared.config.preamble,
            max_turns: shared.config.max_model_calls,
            tools,
            started: Arc::clone(&flags.started),
            last_calls: Arc::clone(&flags.last_calls),
            window: source.context(model),
            on_call: Some(costs(shared, turn, model, &used, &answered)),
            delta: Some(deltas(shared, turn, &answered)),
        };
        let result = llm::chat(model, Arc::clone(source), setup, &mut updated, text).await;
        // A busy provider often answers a moment later: again, waiting longer each time, while
        // nothing came back or was done that a try would repeat.
        let busy = matches!(&result, Err(e) if e.setback() == Some(llm::Setback::Busy));
        let allowed = if last { llm::BUSY_BACKOFF.len() } else { 1 };
        if busy
            && tries < allowed
            && let Some(wait) = llm::BUSY_BACKOFF.get(tries)
            && !answered.load(Ordering::Relaxed)
            && !flags.acted.load(Ordering::SeqCst)
        {
            // The first quick try goes unsaid; a longer wait is the operator's to know of.
            if tries > 0 {
                shared.emit(Event::Notice {
                    text: format!("{model} is busy; asking again in {} s", wait.as_secs()),
                });
            }
            tries += 1;
            tokio::time::sleep(*wait).await;
            continue;
        }
        return (result, updated, used.load(Ordering::Relaxed));
    }
}

/// After a model failed before the robot acted: the next one starts from the turn's start, so
/// what the operator said that this one read is said again; and, with a model after it, the
/// operator hears of the change (with none, the turn's own error says it once).
fn fall_back(shared: &Shared, e: &impl std::fmt::Display, more: bool) {
    let heard = std::mem::take(&mut *lock(&shared.steer_heard));
    if !heard.is_empty() {
        let mut steer = lock(&shared.steer);
        let newer = std::mem::replace(&mut *steer, heard);
        steer.extend(newer);
    }
    if more {
        shared.emit(Event::Notice {
            text: format!("{e}; trying the next model"),
        });
    }
}

/// Waits for the first model that its per-minute limit or a 429 holds back, when that lifts within
/// [`llm::MINUTE_WAIT`], and gives the models to try again.
async fn wait_for_a_model(
    shared: &Shared,
    source: &Arc<dyn AgentSource>,
    need: Need,
    tools: &[LoopTool],
    history: &mut History,
) -> Option<Vec<String>> {
    let wait = source
        .ready_in(Role::Routine, need)
        .filter(|w| *w <= llm::MINUTE_WAIT)?;
    shared.emit(Event::Notice {
        text: format!(
            "every model is at its limit for now; waiting {} s for the first to free up",
            wait.as_secs().max(1)
        ),
    });
    // Not the turn's own time, as the operator's on approvals is not.
    shared.waited_ms.fetch_add(
        u64::try_from(wait.as_millis()).unwrap_or(u64::MAX),
        Ordering::Relaxed,
    );
    tokio::time::sleep(wait).await;
    let candidates = source.candidates(Role::Routine, need);
    fit_window(shared, source, &candidates, tools, history).await;
    Some(candidates)
}

pub(super) async fn run_turn(
    turn: u64,
    origin: Origin,
    history: History,
    shared: Arc<Shared>,
    source: Arc<dyn AgentSource>,
    registry: Arc<Registry>,
) -> Option<History> {
    shared.guard.begin_turn();
    *lock(&shared.repeated) = (String::new(), 0);
    let text = announce(&shared, turn, origin);
    let flags = Arc::new(TurnFlags::default());
    *lock(&shared.working) = Some((text.clone(), Arc::clone(&flags)));
    for tool in registry.iter() {
        tool.ready().await;
    }
    let tools = loop_tools(&registry, &shared, turn, &flags);
    let need = Need {
        tools: !tools.is_empty(),
        ..Need::default()
    };
    let mut candidates = source.candidates(Role::Routine, need).into_iter();
    let mut history = history;
    fit_window(
        &shared,
        &source,
        candidates.as_slice(),
        &tools,
        &mut history,
    )
    .await;
    let mut failures = Vec::new();
    let mut waited = false;
    // A model whose window the request outgrew is asked once more, the conversation condensed.
    let (mut again, mut condensed) = (None, false);
    loop {
        let Some(model) = again.take().or_else(|| candidates.next()) else {
            // Free tiers count requests a minute, and a burst of calls can spend every model's:
            // once a turn, waiting for the first to free up beats failing it.
            if waited {
                break;
            }
            waited = true;
            let Some(again) = wait_for_a_model(&shared, &source, need, &tools, &mut history).await
            else {
                break;
            };
            candidates = again.into_iter();
            failures.clear();
            continue;
        };
        let window = source.context(&model);
        let last = candidates.as_slice().is_empty();
        lock(&shared.steer_heard).clear();
        let said = history.with_notes(&text, &shared.config.notes);
        let (result, updated, used) = ask(
            (&model, last),
            (&shared, &source, &flags),
            (turn, &said, &tools),
            &history,
        )
        .await;
        match result {
            Ok(reply) => {
                *lock(&shared.answered_by) = Some(model.clone());
                shared.emit(Event::Reply {
                    turn,
                    text: reply,
                    model,
                });
                if let Some(window) = window {
                    report_context(&shared, &tools, &updated, used, window);
                }
                return Some(updated);
            }
            Err(e) => {
                if let Some(setback) = e.setback() {
                    source.set_back(&model, setback);
                }
                if !flags.acted.load(Ordering::SeqCst) {
                    if e.overflowed() && !condensed {
                        condensed = true;
                        condense_after_overflow(&shared, &source, &tools, window, &mut history, &e)
                            .await;
                        again = Some(model);
                        continue;
                    }
                    fall_back(&shared, &e, !candidates.as_slice().is_empty());
                    failures.push(e.to_string());
                    continue;
                }
                // What the robot was asked to do goes on, and its report will follow; only the
                // reply is lost. The history keeps the request and the act, or the next turn
                // would not know of either and might ask for it again.
                shared.emit(Event::Notice {
                    text: format!("{e}; the robot already acted, so the turn is not retried"),
                });
                history.lost_reply(&text, &lock(&flags.done));
                return Some(history);
            }
        }
    }
    let text = if failures.is_empty() {
        no_model(source.as_ref(), need)
    } else {
        failures.join("; ")
    };
    shared.emit(Event::Error { turn, text });
    None
}
