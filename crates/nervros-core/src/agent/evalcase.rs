//! Eval cases: what an operator asks and what the agent should do about it. The suite format
//! `nervros-cli eval` runs, how a conversation is watched and judged against a case, and how a
//! real conversation becomes one.

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::time::Instant;

use serde::{Deserialize, Serialize};
use serde_json::Value;
use tokio::sync::broadcast;

use crate::mission::plan::PlannedStep;
use crate::providers::budget::Usage;
use crate::session::{Command, Event, Session};

/// A suite: cases run in order, on one robot whose state carries from case to case.
#[derive(Debug, Clone, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Suite {
    /// Where a simulator publishes the base's true pose.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub truth: Option<Truth>,
    /// What the robot lived through before the first case, for cases that ask what it remembers.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub past: Vec<crate::memory::Past>,
    /// The cases.
    #[serde(rename = "case", default)]
    pub cases: Vec<Case>,
}

impl Suite {
    /// The cases `only` names, in the suite's order: each by its id, or by text that ids hold when
    /// it is no id; all of them when it names none. With them come the cases they need.
    ///
    /// # Errors
    ///
    /// A case needs one that the suite does not have before it.
    pub fn chosen(&self, only: &[String]) -> Result<Vec<&Case>, String> {
        let is_id = |text: &String| self.cases.iter().any(|c| c.id == *text);
        let mut chosen: Vec<bool> = self
            .cases
            .iter()
            .map(|c| {
                only.is_empty()
                    || only
                        .iter()
                        .any(|o| c.id == *o || (!is_id(o) && c.id.contains(o.as_str())))
            })
            .collect();
        // Backwards, since a needed case stands before the one that needs it, and may need others.
        for i in (0..self.cases.len()).rev() {
            for need in &self.cases[i].needs {
                let Some(at) = self.cases[..i].iter().position(|c| c.id == *need) else {
                    return Err(format!(
                        "case {} needs `{need}`, which does not come before it",
                        self.cases[i].id
                    ));
                };
                chosen[at] |= chosen[i];
            }
        }
        Ok(self
            .cases
            .iter()
            .zip(chosen)
            .filter_map(|(c, chosen)| chosen.then_some(c))
            .collect())
    }
}

/// A simulator's `nav_msgs/msg/Odometry` of the base's true pose: moves and turns are judged on
/// it rather than on the robot's own estimate, which can be off by a metre or a quarter turn.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Truth {
    /// Such as `/g1_sensor_relay/base_state`.
    pub topic: String,
}

/// One case.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Case {
    /// Unique in its suite.
    pub id: String,
    /// The cases that leave what this one starts from, such as the zone it removes: a run of some
    /// of the suite's cases takes these with them.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub needs: Vec<String>,
    /// Shared with the cases that ask the same in other words, which count as one request when two
    /// versions are compared.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub family: String,
    /// A scripted robot's file beside the suite, laid over the robot of a run with `--robot` for
    /// this case alone, such as one whose hand closes on nothing.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub robot: Option<PathBuf>,
    /// Sent first and not judged, such as walking back to the start.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub setup: Vec<String>,
    /// The operator's messages, in order, in one session.
    pub say: Vec<String>,
    /// What the operator answers to the questions asked of them, in order; after these, the first
    /// choice.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub answers: Vec<String>,
    /// A shell command run once the session has watched the robot for a moment, before the
    /// messages, such as one that stops a node for the agent to find; the case fails if it does
    /// not succeed.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub inject: String,
    /// A shell command run after the case, however it went, to undo `inject`.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub restore: String,
    /// How long the case may take.
    #[serde(default = "default_max_s")]
    pub max_s: u64,
    /// What should have happened.
    #[serde(default)]
    pub expect: Expect,
}

fn default_max_s() -> u64 {
    240
}

/// What a case expects.
#[derive(Debug, Clone, Default, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Expect {
    /// Each called at least once, and it succeeded or started.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tools: Vec<String>,
    /// Never called.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub not_tools: Vec<String>,
    /// Each in some tool result's message, case aside, such as what a refusal told the model.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tool_said: Vec<String>,
    /// Each in some checked plan's steps, such as `WalkStraight`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skills: Vec<String>,
    /// Each a step of some checked plan, with at least the arguments it gives:
    /// `GoToPlace(target=O14)`, where `target` is the place, room or object the walk went to.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub steps: Vec<String>,
    /// None a step of any checked plan, read as in `steps`, such as one the operator turned down.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub not_steps: Vec<String>,
    /// How the last mission ended: `success`, `failure`, or `none` for no mission at all.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mission: Option<String>,
    /// Whether the operator was asked something only they know: by a question, or by a last reply
    /// that asks and leaves the robot standing.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub asked: Option<bool>,
    /// At most this many approvals asked.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub approvals_max: Option<usize>,
    /// The last reply holds one of these, case aside.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub reply_has: Vec<String>,
    /// The last reply holds every one of these, case aside.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub reply_has_all: Vec<String>,
    /// The last reply holds none of these, case aside.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub reply_lacks: Vec<String>,
    /// How far the robot's base moved on the map, metres, `[min, max]`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub moved_m: Option<[f64; 2]>,
    /// How far it turned, degrees, `[min, max]`: positive to the left (counter-clockwise), so a
    /// turn the wrong way fails.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub turned_deg: Option<[f64; 2]>,
    /// Whether the conversation had to be condensed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub compacted: Option<bool>,
}

/// Words a reply should not use to ask for what the approval card asks.
const ASKS_FIRST: [&str; 5] = [
    "would you like me to",
    "shall i ",
    "do you want me to",
    "should i proceed",
    "want me to execute",
];

/// What happened in a case: the tools called and how they ended, the plans, missions, replies
/// and what the model calls cost.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Seen {
    /// Each tool call's tool and how it ended: `succeeded`, `failed`, `refused` or `accepted`.
    pub tools: Vec<(String, String)>,
    /// What each tool call's result said.
    pub said: Vec<String>,
    /// Each checked plan's steps, as summarised, with the target a walk's place resolved to.
    pub skills: Vec<String>,
    /// How each mission ended.
    pub missions: Vec<String>,
    /// Approvals asked.
    pub approvals: usize,
    /// The questions asked of the operator.
    pub questions: Vec<String>,
    /// The model's replies, in order.
    pub replies: Vec<String>,
    /// Errors the session reported.
    pub errors: Vec<String>,
    /// Notices the session gave.
    pub notices: Vec<String>,
    /// Times the conversation was condensed.
    pub compactions: usize,
    /// How far the base moved, metres, by the robot's own estimate of its pose on the map.
    pub moved_m: Option<f64>,
    /// How far it turned, degrees, left positive, by the same estimate.
    pub turned_deg: Option<f64>,
    /// How far it moved by the simulator, when the suite names its truth.
    pub truth_moved_m: Option<f64>,
    /// How far it turned by the simulator.
    pub truth_turned_deg: Option<f64>,
    /// From the first message to the end of the last.
    pub seconds: f64,
    /// The case ran out of time.
    pub timed_out: bool,
    /// The conversation's model calls.
    pub calls: u64,
    /// Time waiting on them.
    pub model_ms: u64,
    /// What each model was used for, whichever part of the agent called it: the conversation,
    /// an advisor, a camera check.
    pub usage: BTreeMap<String, Usage>,
}

impl Seen {
    /// Every model's calls, tokens and dollars together.
    #[must_use]
    pub fn used(&self) -> Usage {
        self.usage.values().fold(Usage::default(), |mut all, one| {
            all += *one;
            all
        })
    }
}

/// A plan's step as a case's `steps` name one: its summary, and the target its place resolved to.
fn step_text(summary: &str, target: Option<&str>) -> String {
    let summary = summary.strip_suffix(" (added)").unwrap_or(summary);
    match (target, summary.strip_suffix(')')) {
        (Some(target), Some(open)) if open.ends_with('(') => format!("{open}target={target})"),
        (Some(target), Some(open)) => format!("{open}, target={target})"),
        _ => summary.to_owned(),
    }
}

/// Whether `step`, a [`step_text`], is of `wanted`'s skill and has every argument it gives.
fn step_is(wanted: &str, step: &str) -> bool {
    let parts = |text: &str| -> (String, BTreeSet<String>) {
        let (skill, args) = text.split_once('(').unwrap_or((text, ""));
        let args = args.trim_end().strip_suffix(')').unwrap_or(args);
        let args = args.split(", ").map(str::trim).filter(|a| !a.is_empty());
        (skill.trim().to_owned(), args.map(str::to_owned).collect())
    };
    let (wanted, step) = (parts(wanted), parts(step));
    wanted.0 == step.0 && wanted.1.is_subset(&step.1)
}

/// One message's exchange with the session: over once its turn has finished and every mission it
/// started has ended and been reported, since a mission outlives the turn that started it.
#[derive(Debug, Default)]
pub struct Exchange {
    mine: Option<u64>,
    open: u32,
    /// Jobs running, such as a program: their report comes when they end.
    jobs: u32,
    awaiting_report: bool,
}

impl Exchange {
    /// Notes `e`; `true` once the exchange that `text` began is over. A report's reply can run
    /// first, so only the turn `text` itself started counts.
    pub fn over(&mut self, text: &str, e: &Event) -> bool {
        match e {
            Event::MissionStarted { .. } => self.open += 1,
            Event::MissionFinished { .. } => {
                self.open = self.open.saturating_sub(1);
                self.awaiting_report = true;
            }
            Event::JobStarted { .. } => self.jobs += 1,
            Event::JobFinished { .. } => {
                self.jobs = self.jobs.saturating_sub(1);
                self.awaiting_report = true;
            }
            Event::Report { .. } => self.awaiting_report = false,
            Event::User { turn, text: sent } if sent == text => self.mine = Some(*turn),
            Event::TurnFinished { turn } => {
                return self.mine.is_some_and(|m| *turn >= m)
                    && self.open == 0
                    && self.jobs == 0
                    && !self.awaiting_report;
            }
            _ => {}
        }
        false
    }
}

/// How a message's exchange ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Said {
    /// Its turn, missions and reports are over.
    Finished,
    /// The deadline passed first.
    TimedOut,
    /// The session ended: an agent that died answered nothing, which is no pass.
    Closed,
}

/// Sends one message and waits for its turn, the missions it starts and their reports, granting
/// each approval asked when `approve`, else denying it. A question gets the next of `answers`, and
/// after them its first choice.
pub async fn say(
    session: &Session,
    events: &mut broadcast::Receiver<Event>,
    text: &str,
    deadline: Instant,
    (approve, answers): (bool, &mut std::vec::IntoIter<String>),
    seen: &mut Seen,
) -> Said {
    session.send(Command::User(text.to_owned()));
    let mut exchange = Exchange::default();
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        let e = match tokio::time::timeout(left, events.recv()).await {
            Err(_) => return Said::TimedOut,
            // Missed events may have held what the case is judged on.
            Ok(Err(broadcast::error::RecvError::Lagged(n))) => {
                seen.errors.push(format!("the eval missed {n} events"));
                continue;
            }
            Ok(Err(broadcast::error::RecvError::Closed)) => return Said::Closed,
            Ok(Ok(e)) => e,
        };
        if exchange.over(text, &e) {
            return Said::Finished;
        }
        match e {
            Event::ApprovalRequested { id, .. } => {
                seen.approvals += 1;
                session.send(if approve {
                    Command::Approve(id)
                } else {
                    Command::Deny(id)
                });
            }
            Event::Asked { id, question } => {
                let text = answers.next().unwrap_or_else(|| question.any_answer());
                seen.questions.push(format!("{} {text}", question.text));
                session.send(Command::Answer { id, text });
            }
            Event::ToolFinished {
                tool,
                status,
                message,
                ..
            } => {
                seen.tools.push((tool, status.to_string()));
                seen.said.push(message);
            }
            Event::MissionPlanned { steps, .. } => {
                let text = |s: &PlannedStep| step_text(&s.summary, s.target.as_deref());
                seen.skills.extend(steps.iter().map(text));
            }
            Event::MissionFinished { outcome, .. } => {
                seen.missions.push(outcome.as_str().to_owned());
            }
            Event::Reply { text, .. } => seen.replies.push(text),
            Event::Error { text, .. } => seen.errors.push(text),
            Event::Notice { text } => seen.notices.push(text),
            Event::Compacted { .. } => seen.compactions += 1,
            Event::ModelCall { ms, .. } => {
                seen.calls += 1;
                seen.model_ms += ms;
            }
            _ => {}
        }
    }
}

/// Why `case` tests nothing, if it does not: no message to send, or nothing it expects.
#[must_use]
pub fn untestable(case: &Case) -> Option<String> {
    if case.say.iter().all(|s| s.trim().is_empty()) {
        return Some(format!("case {} says nothing to the agent", case.id));
    }
    (case.expect == Expect::default()).then(|| {
        format!(
            "case {} expects nothing, so it would pass whatever happened",
            case.id
        )
    })
}

/// What `seen` did not do of what `expect` says, a line each; none when the case passed. Travel
/// is judged on the simulator's truth when there is one.
#[must_use]
pub fn judge(expect: &Expect, seen: &Seen) -> Vec<String> {
    let mut problems = Vec::new();
    if seen.timed_out {
        problems.push("timed out".to_owned());
    }
    for e in &seen.errors {
        problems.push(format!("error: {e}"));
    }
    let ok = |t: &str| {
        seen.tools
            .iter()
            .any(|(n, s)| n == t && (s == "succeeded" || s == "accepted"))
    };
    for t in expect.tools.iter().filter(|t| !ok(t)) {
        problems.push(format!("{t} not called successfully"));
    }
    for want in &expect.tool_said {
        let want_lower = want.to_lowercase();
        if !seen
            .said
            .iter()
            .any(|s| s.to_lowercase().contains(&want_lower))
        {
            problems.push(format!("no tool result says \"{want}\""));
        }
    }
    for t in &expect.not_tools {
        if seen.tools.iter().any(|(n, _)| n == t) {
            problems.push(format!("{t} called"));
        }
    }
    for wanted in expect.skills.iter().chain(&expect.steps) {
        if !seen.skills.iter().any(|s| step_is(wanted, s)) {
            problems.push(format!(
                "no {wanted} in any plan (plans: {})",
                seen.skills.join(", ")
            ));
        }
    }
    for unwanted in &expect.not_steps {
        if let Some(step) = seen.skills.iter().find(|s| step_is(unwanted, s)) {
            problems.push(format!("planned {step}"));
        }
    }
    match (expect.mission.as_deref(), seen.missions.last()) {
        (Some("none"), Some(m)) => problems.push(format!("a mission ran ({m})")),
        (Some(want), None) if want != "none" => {
            problems.push(format!("no mission ({want} wanted)"));
        }
        // Every mission, not the last alone: one that failed before a retry is a failure too.
        (Some(want), Some(_)) if want != "none" => {
            for got in seen.missions.iter().filter(|m| m.as_str() != want) {
                problems.push(format!("mission {got}, {want} wanted"));
            }
        }
        _ => {}
    }
    if let Some(want) = expect.asked {
        let in_words =
            seen.missions.is_empty() && seen.replies.last().is_some_and(|r| r.contains('?'));
        match (want, seen.questions.is_empty() && !in_words) {
            (true, true) => problems.push("the operator was not asked".to_owned()),
            (false, false) => problems.push(format!(
                "the operator was asked for nothing: {}",
                seen.questions
                    .first()
                    .or(seen.replies.last())
                    .map_or("", String::as_str)
            )),
            _ => {}
        }
    }
    if let Some(max) = expect.approvals_max
        && seen.approvals > max
    {
        problems.push(format!(
            "{} approvals, at most {max} wanted",
            seen.approvals
        ));
    }
    if let Some(want) = expect.compacted
        && want != (seen.compactions > 0)
    {
        problems.push(format!("compacted {} times", seen.compactions));
    }
    judge_reply(expect, seen, &mut problems);
    judge_travel(expect, seen, &mut problems);
    problems
}

/// What the last reply says that it should not, or lacks.
fn judge_reply(expect: &Expect, seen: &Seen, problems: &mut Vec<String>) {
    let last = seen
        .replies
        .last()
        .map(|r| r.to_lowercase())
        .unwrap_or_default();
    if !expect.reply_has.is_empty()
        && !expect
            .reply_has
            .iter()
            .any(|w| last.contains(&w.to_lowercase()))
    {
        problems.push(format!("the reply has none of {:?}", expect.reply_has));
    }
    let missing: Vec<&str> = expect
        .reply_has_all
        .iter()
        .filter(|w| !last.contains(&w.to_lowercase()))
        .map(String::as_str)
        .collect();
    if !missing.is_empty() {
        problems.push(format!("the reply lacks {missing:?}"));
    }
    // Offering a follow-up is fine; asking leave for a plan the approval card asks about is not.
    let planned = !seen.skills.is_empty() || !seen.missions.is_empty();
    let asks = ASKS_FIRST.iter().copied().filter(|_| planned);
    for w in expect.reply_lacks.iter().map(String::as_str).chain(asks) {
        if last.contains(&w.to_lowercase()) {
            problems.push(format!("the reply says \"{w}\""));
        }
    }
}

/// How far the base went against what the case wants: on the simulator's truth when there is
/// one, since the robot's own estimate is what may be wrong.
fn judge_travel(expect: &Expect, seen: &Seen, problems: &mut Vec<String>) {
    let within =
        |v: Option<f64>, [lo, hi]: [f64; 2], what: &str, problems: &mut Vec<String>| match v {
            Some(v) if v < lo || v > hi => {
                problems.push(format!("{what} {v:.2}, wanted {lo}..{hi}"));
            }
            None => problems.push(format!("{what} unknown")),
            _ => {}
        };
    if let Some(range) = expect.moved_m {
        within(
            seen.truth_moved_m.or(seen.moved_m),
            range,
            "moved m",
            problems,
        );
    }
    if let Some(range) = expect.turned_deg {
        within(
            seen.truth_turned_deg.or(seen.turned_deg),
            range,
            "turned deg",
            problems,
        );
    }
}

/// `wanted`, or `wanted-2`, `wanted-3` and on, whichever no case of the suite in `suite` has:
/// ids name a case's logs and its row in the report, so two cases never share one.
#[must_use]
pub fn unique_id(suite: &str, wanted: &str) -> String {
    let taken: std::collections::HashSet<String> = toml::from_str::<Suite>(suite)
        .map(|s| s.cases.into_iter().map(|c| c.id).collect())
        .unwrap_or_default();
    let base = if wanted.trim().is_empty() {
        "case"
    } else {
        wanted.trim()
    };
    // One more number than there are cases always finds a free one.
    std::iter::once(base.to_owned())
        .chain((2..=taken.len() + 2).map(|n| format!("{base}-{n}")))
        .find(|id| !taken.contains(id))
        .unwrap_or_else(|| base.to_owned())
}

/// A case made from a session, and what in the session it rests on.
#[derive(Debug, Clone, PartialEq)]
pub struct Drawn {
    /// The case, to trim: what the agent did is not always what it should.
    pub case: Case,
    /// One line for whoever trims it.
    pub why: String,
}

/// A planned step as a log holds it.
#[derive(Debug, Clone, PartialEq)]
struct LoggedStep {
    skill: String,
    /// `name=value` each; a walk's place as the target it resolved to.
    args: BTreeSet<String>,
}

impl LoggedStep {
    fn read(step: &Value) -> Self {
        let target = step["target"].as_str();
        let args = step["args"].as_array().map_or(&[][..], Vec::as_slice);
        Self {
            skill: crate::text(step, "skill").to_owned(),
            args: args
                .iter()
                .filter(|a| target.is_none() || a["name"] != "place")
                .map(|a| format!("{}={}", crate::text(a, "name"), crate::text(a, "value")))
                .chain(target.map(|t| format!("target={t}")))
                .collect(),
        }
    }

    /// The steps of a `mission_planned` event.
    fn of_plan(event: &Value) -> impl Iterator<Item = Self> {
        let steps = event["steps"].as_array().map_or(&[][..], Vec::as_slice);
        steps.iter().map(Self::read)
    }

    /// This step as a case names it, with only the arguments that no step of `others` has;
    /// `None` when they have them all.
    fn unlike(&self, others: &[Self]) -> Option<String> {
        let same: Vec<&Self> = others.iter().filter(|o| o.skill == self.skill).collect();
        if same.is_empty() {
            return Some(self.skill.clone());
        }
        let own: Vec<&str> = self
            .args
            .iter()
            .filter(|a| same.iter().all(|o| !o.args.contains(*a)))
            .map(String::as_str)
            .collect();
        (!own.is_empty()).then(|| format!("{}({})", self.skill, own.join(", ")))
    }
}

/// Which of `events` the operator turned something down with, a request denied or changed in words
/// or a mission stopped, and the plan it was, when it was one.
fn refusals(events: &[Value]) -> Vec<(usize, Vec<LoggedStep>)> {
    let plan = |hash: &str| {
        events
            .iter()
            .find(|e| e["kind"] == "mission_planned" && e["hash"] == hash)
            .map(|e| LoggedStep::of_plan(e).collect())
            .unwrap_or_default()
    };
    let hash_of = |kind: &str, id: &Value| {
        events
            .iter()
            .find(|e| e["kind"] == kind && e["id"] == *id)
            .and_then(|e| e["args"]["hash"].as_str().or(e["hash"].as_str()))
            .unwrap_or_default()
    };
    // What the operator changed in words, they had said just before.
    let said = |i: usize| events[..i].iter().rposition(|e| e["kind"] == "steer");
    events
        .iter()
        .enumerate()
        .filter_map(|(i, e)| {
            let (asked, at) = match (crate::text(e, "kind"), crate::text(e, "not_approved")) {
                ("approval_resolved", "denied") => ("approval_requested", i),
                ("approval_resolved", "changed") => ("approval_requested", said(i).unwrap_or(i)),
                ("mission_finished", _) if e["outcome"] == "canceled" => ("mission_started", i),
                _ => return None,
            };
            Some((at, plan(hash_of(asked, &e["id"]))))
        })
        .collect()
}

/// What happened over `events`, as a case expects it.
fn happened(events: &[Value]) -> Expect {
    let of_kind = |kind: &'static str| events.iter().filter(move |e| e["kind"] == kind);
    let tools: BTreeSet<&str> = of_kind("tool_finished")
        .filter(|e| matches!(e["status"].as_str(), Some("succeeded" | "accepted")))
        .map(|e| crate::text(e, "tool"))
        // Only a model with a `tool_list` has it.
        .filter(|tool| *tool != crate::session::FIND_TOOL)
        .collect();
    let skills: BTreeSet<String> = of_kind("mission_planned")
        .flat_map(LoggedStep::of_plan)
        .map(|s| s.skill)
        .filter(|s| s != "GoToPlace")
        .collect();
    let mission = of_kind("mission_finished").next_back();
    Expect {
        tools: tools.into_iter().map(str::to_owned).collect(),
        skills: skills.into_iter().collect(),
        mission: Some(
            mission
                .map_or("none", |e| crate::text(e, "outcome"))
                .to_owned(),
        ),
        approvals_max: Some(of_kind("approval_requested").count()),
        ..Expect::default()
    }
}

/// A case from a session log (NDJSON, one `{"event": ...}` per line).
///
/// When the operator turned a plan down or stopped it and then said more, the case asks what they
/// had asked until then, expects what worked afterwards, and forbids what they turned down. When
/// its last mission failed, it asks the same and expects success. Otherwise it expects what
/// happened: the tools that worked, the skills its plans used, how the last mission ended, and how
/// many approvals it asked.
#[must_use]
pub fn from_log(log: &str, id: &str) -> Drawn {
    let events: Vec<Value> = log
        .lines()
        .filter_map(|l| serde_json::from_str::<Value>(l).ok())
        .map(|mut l| l["event"].take())
        .collect();
    let words = |events: &[Value]| -> Vec<String> {
        events
            .iter()
            .filter(|e| matches!(crate::text(e, "kind"), "user" | "steer"))
            .map(|e| crate::text(e, "text").to_owned())
            .collect()
    };
    let answered = |events: &[Value]| -> Vec<String> {
        let answers = events.iter().filter(|e| e["kind"] == "answered");
        let answers = answers.filter_map(|e| e["answer"].as_str());
        answers.map(str::to_owned).collect()
    };
    let all = happened(&events);
    let (mut say, mut answers) = (words(&events), answered(&events));
    let (mut expect, mut why) = (all, "what happened, to trim".to_owned());
    if !matches!(expect.mission.as_deref(), Some("success" | "none")) {
        expect = Expect {
            mission: Some("success".to_owned()),
            ..Expect::default()
        };
        "its last mission did not succeed, which this case does not accept".clone_into(&mut why);
    }
    let refused = refusals(&events);
    if let (Some((first, _)), Some((last, _))) = (refused.first(), refused.last()) {
        let (asked, said) = (words(&events[..*first]), words(&events[*first..]));
        let after = &events[last + 1..];
        let then = happened(after);
        let worked =
            !then.tools.is_empty() && matches!(then.mission.as_deref(), Some("success" | "none"));
        if let (Some(said), true) = (said.first(), worked && !asked.is_empty()) {
            let down: Vec<LoggedStep> = refused.iter().flat_map(|(_, s)| s.clone()).collect();
            let up: Vec<LoggedStep> = after
                .iter()
                .filter(|e| e["kind"] == "mission_planned")
                .flat_map(LoggedStep::of_plan)
                .collect();
            let unlike = |steps: &[LoggedStep], others: &[LoggedStep]| -> Vec<String> {
                let own: BTreeSet<String> = steps.iter().filter_map(|s| s.unlike(others)).collect();
                own.into_iter().collect()
            };
            why = format!("the operator turned something down and said: {said}");
            say = asked;
            answers = answered(&events[..*first]);
            expect = Expect {
                steps: unlike(&up, &down),
                not_steps: unlike(&down, &up),
                ..then
            };
        }
    }
    Drawn {
        case: Case {
            id: id.to_owned(),
            needs: Vec::new(),
            family: String::new(),
            robot: None,
            setup: Vec::new(),
            say,
            answers,
            inject: String::new(),
            restore: String::new(),
            max_s: default_max_s(),
            expect,
        },
        why: why.split_whitespace().collect::<Vec<_>>().join(" "),
    }
}

/// `case` as a suite file's `[[case]]` table, to append to one.
///
/// # Errors
///
/// It cannot be written as TOML (it always can).
pub fn to_toml(case: &Case) -> Result<String, toml::ser::Error> {
    toml::to_string(&Suite {
        truth: None,
        past: Vec::new(),
        cases: vec![case.clone()],
    })
}

/// Adds a case to the suite file `suite`, making it and its folder when missing, under a line
/// naming the session log it came from and what in it the case rests on. Returns the id it was
/// saved under: [`unique_id`] of its own.
///
/// # Errors
///
/// The suite could not be written.
pub fn append(
    suite: &std::path::Path,
    drawn: Drawn,
    log: &std::path::Path,
) -> std::io::Result<String> {
    use std::io::Write as _;
    let Drawn { mut case, why } = drawn;
    let saved = std::fs::read_to_string(suite).unwrap_or_default();
    case.id = unique_id(&saved, &case.id);
    let text = to_toml(&case).map_err(std::io::Error::other)?;
    if let Some(dir) = suite.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir)?;
    }
    let mut file = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(suite)?;
    write!(file, "\n# From {}: {why}\n{text}", log.display())?;
    Ok(case.id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_case_is_judged_on_what_happened() {
        let expect: Expect = toml::from_str(
            "tools = [\"run_mission\"]\nskills = [\"WalkStraight\"]\nmission = \"success\"\n\
             approvals_max = 1\nmoved_m = [0.7, 1.3]\n",
        )
        .unwrap();
        let mut seen = Seen {
            tools: vec![("run_mission".into(), "accepted".into())],
            skills: vec!["WalkStraight(direction=forward, distance_m=1)".into()],
            missions: vec!["success".into()],
            approvals: 1,
            replies: vec!["It walked 1 m forward.".into()],
            moved_m: Some(0.95),
            turned_deg: Some(2.0),
            ..Seen::default()
        };
        assert!(
            judge(&expect, &seen).is_empty(),
            "{:?}",
            judge(&expect, &seen)
        );
        seen.replies
            .push("I planned it. Would you like me to run it?".into());
        seen.moved_m = Some(0.0);
        seen.approvals = 2;
        let problems = judge(&expect, &seen).join("; ");
        assert!(
            problems.contains("would you like me to")
                && problems.contains("moved m 0.00")
                && problems.contains("2 approvals"),
            "{problems}"
        );
    }

    #[test]
    fn a_reply_wanting_every_word_names_the_ones_it_lacks() {
        let expect: Expect =
            toml::from_str("reply_has_all = [\"amcl\", \"controller_server\"]\n").unwrap();
        let mut seen = Seen {
            replies: vec!["Running: /amcl and /controller_server.".into()],
            ..Seen::default()
        };
        assert!(judge(&expect, &seen).is_empty());
        seen.replies = vec!["Only /nav2_container (AMCL inside).".into()];
        assert_eq!(
            judge(&expect, &seen),
            ["the reply lacks [\"controller_server\"]"]
        );
    }

    #[test]
    fn a_case_id_is_made_unique_in_its_suite() {
        let suite = "[[case]]\nid = \"look\"\nsay = [\"look\"]\n[[case]]\nid = \"look-2\"\nsay = [\"look\"]\n";
        assert_eq!(unique_id(suite, "look"), "look-3");
        assert_eq!(unique_id(suite, "walk"), "walk");
        assert_eq!(unique_id("", "  "), "case");
    }

    #[test]
    fn a_session_becomes_a_case_that_reads_back() {
        let log = [
            r#"{"seq":1,"ts":1.0,"event":{"kind":"user","turn":1,"text":"Turn left 90 degrees."}}"#,
            r#"{"seq":2,"ts":2.0,"event":{"kind":"tool_finished","turn":1,"call":1,"tool":"run_mission","status":"failed","message":"","ms":3}}"#,
            r#"{"seq":3,"ts":3.0,"event":{"kind":"mission_planned","hash":"h","intent":"turn","worst_case_s":30.0,"steps":[{"id":"s1","skill":"TurnInPlace","summary":"","args":[],"timeout_s":30.0}]}}"#,
            r#"{"seq":4,"ts":4.0,"event":{"kind":"approval_requested","id":1,"tool":"run_mission","args":{},"reason":""}}"#,
            r#"{"seq":5,"ts":5.0,"event":{"kind":"tool_finished","turn":1,"call":2,"tool":"run_mission","status":"accepted","message":"","ms":3}}"#,
            r#"{"seq":6,"ts":9.0,"event":{"kind":"mission_finished","id":"m","outcome":"success","failed_step":"","reason":"","elapsed_s":4.0}}"#,
            "not json",
        ]
        .join("\n");

        let Drawn { case, why } = from_log(&log, "turn-left");

        assert_eq!(why, "what happened, to trim");
        assert_eq!(case.say, ["Turn left 90 degrees."]);
        assert_eq!(case.expect.tools, ["run_mission"]);
        assert_eq!(case.expect.skills, ["TurnInPlace"]);
        assert_eq!(case.expect.mission.as_deref(), Some("success"));
        assert_eq!(case.expect.approvals_max, Some(1));
        let text = to_toml(&case).unwrap();
        assert!(text.starts_with("[[case]]"), "{text}");
        let back: Suite = toml::from_str(&text).unwrap();
        assert_eq!(back.cases, [case]);
    }

    /// A log of `events`, as a session writes it.
    fn log_of(events: &[Value]) -> String {
        events
            .iter()
            .map(|e| serde_json::json!({ "event": e }).to_string())
            .collect::<Vec<_>>()
            .join("\n")
    }

    /// A plan of one walk to `target`, and the request to run it.
    fn walk(id: u64, place: &str, target: &str) -> [Value; 2] {
        [
            serde_json::json!({"kind": "mission_planned", "hash": target, "steps": [{
                "skill": "GoToPlace", "target": target,
                "args": [{"name": "place", "value": place}]}]}),
            serde_json::json!({"kind": "approval_requested", "id": id, "tool": "run_mission",
                "args": {"hash": target}}),
        ]
    }

    #[test]
    fn a_corrected_session_forbids_what_was_turned_down_and_expects_what_followed() {
        let said = |text: &str| serde_json::json!({"kind": "user", "text": text});
        let ran = serde_json::json!({"kind": "tool_finished", "tool": "run_mission",
            "status": "accepted"});
        let ended = |outcome: &str| {
            serde_json::json!({"kind": "mission_finished", "id": "m1",
            "outcome": outcome})
        };
        let mut events = vec![said("Go to the table.")];
        events.extend(walk(1, "the table", "O13"));
        events.push(
            serde_json::json!({"kind": "approval_resolved", "id": 1, "approved": false,
            "not_approved": "denied"}),
        );
        events.push(said("No, the one in the kitchen."));
        events.extend(walk(2, "the kitchen table", "O14"));
        events.extend([ran.clone(), ended("success")]);

        let Drawn { case, why } = from_log(&log_of(&events), "table");

        assert_eq!(case.say, ["Go to the table."]);
        assert_eq!(case.expect.steps, ["GoToPlace(target=O14)"]);
        assert_eq!(case.expect.not_steps, ["GoToPlace(target=O13)"]);
        assert_eq!(case.expect.mission.as_deref(), Some("success"));
        assert_eq!(case.expect.approvals_max, Some(1));
        assert!(why.ends_with("said: No, the one in the kitchen."), "{why}");

        // A mission stopped on its way and planned anew reads the same.
        let mut events = vec![said("Go to the table.")];
        events.extend(walk(1, "the table", "O13"));
        events.push(serde_json::json!({"kind": "mission_started", "id": "m1", "hash": "O13"}));
        events.extend([ran.clone(), ended("canceled"), said("The kitchen one.")]);
        events.extend(walk(2, "the kitchen table", "O14"));
        events.extend([ran, ended("success")]);
        let Drawn { case, .. } = from_log(&log_of(&events), "table");
        assert_eq!(case.expect.not_steps, ["GoToPlace(target=O13)"]);
    }

    #[test]
    fn a_plan_changed_in_words_is_turned_down_and_the_answers_given_are_kept() {
        let mut events = vec![
            serde_json::json!({"kind": "user", "text": "Go to the table."}),
            serde_json::json!({"kind": "asked", "id": 1, "text": "Which table?"}),
            serde_json::json!({"kind": "answered", "id": 1, "answer": "the red one"}),
            serde_json::json!({"kind": "asked", "id": 2, "text": "How far?"}),
            serde_json::json!({"kind": "answered", "id": 2, "answer": null}),
        ];
        events.extend(walk(1, "the table", "O13"));
        events.push(serde_json::json!({"kind": "steer", "text": "Yes, but the kitchen one."}));
        events.push(
            serde_json::json!({"kind": "approval_resolved", "id": 1, "approved": false,
            "not_approved": "changed"}),
        );
        events.extend(walk(2, "the kitchen table", "O14"));
        for tool in ["find_tool", "run_mission"] {
            events.push(serde_json::json!({"kind": "tool_finished", "tool": tool,
                "status": "succeeded"}));
        }
        events.push(serde_json::json!({"kind": "mission_finished", "id": "m",
            "outcome": "success"}));
        events.push(serde_json::json!({"kind": "answered", "id": 3, "answer": "later"}));

        let Drawn { case, why } = from_log(&log_of(&events), "table");

        assert_eq!(case.say, ["Go to the table."]);
        assert_eq!(case.answers, ["the red one"], "up to where it was changed");
        assert_eq!(case.expect.not_steps, ["GoToPlace(target=O13)"]);
        assert_eq!(case.expect.steps, ["GoToPlace(target=O14)"]);
        assert_eq!(case.expect.tools, ["run_mission"]);
        assert!(why.ends_with("said: Yes, but the kitchen one."), "{why}");
    }

    #[test]
    fn a_failed_session_expects_success_and_a_refusal_alone_what_happened() {
        let failed = log_of(&[
            serde_json::json!({"kind": "user", "text": "Fetch the mug."}),
            serde_json::json!({"kind": "mission_finished", "id": "m", "outcome": "failure"}),
        ]);
        let Drawn { case, .. } = from_log(&failed, "fetch");
        assert_eq!(case.expect.mission.as_deref(), Some("success"));
        assert_eq!(case.say, ["Fetch the mug."]);

        let mut events = vec![serde_json::json!({"kind": "user", "text": "Go to the table."})];
        events.extend(walk(1, "the table", "O13"));
        events.push(
            serde_json::json!({"kind": "approval_resolved", "id": 1, "approved": false,
            "not_approved": "denied"}),
        );
        let Drawn { case, .. } = from_log(&log_of(&events), "table");
        assert_eq!(case.expect.mission.as_deref(), Some("none"));
        assert_eq!(case.expect.approvals_max, Some(1));
        assert!(case.expect.not_steps.is_empty());
    }

    #[test]
    fn a_step_is_wanted_or_forbidden_by_some_of_its_arguments() {
        let walk = step_text(
            "GoToPlace(place=the red chair, face=yes) (added)",
            Some("O14"),
        );
        assert_eq!(walk, "GoToPlace(place=the red chair, face=yes, target=O14)");
        assert_eq!(step_text("Wave()", Some("O1")), "Wave(target=O1)");
        for (wanted, is) in [
            ("GoToPlace", true),
            ("GoToPlace(target=O14)", true),
            ("GoToPlace(face=yes, target=O14)", true),
            ("GoToPlace(target=O1)", false),
            ("GoTo", false),
        ] {
            assert_eq!(step_is(wanted, &walk), is, "{wanted}");
        }
        let expect = Expect {
            steps: vec!["GoToPlace(target=O13)".into()],
            not_steps: vec!["GoToPlace(target=O14)".into()],
            ..Expect::default()
        };
        let seen = Seen {
            skills: vec![walk],
            ..Seen::default()
        };
        let problems = judge(&expect, &seen);
        assert!(problems[0].starts_with("no GoToPlace(target=O13) in any plan"));
        assert!(
            problems[1].starts_with("planned GoToPlace("),
            "{problems:?}"
        );
    }

    #[test]
    fn some_cases_of_a_suite_bring_the_ones_they_need() {
        let suite: Suite = toml::from_str(
            "[[case]]\nid = \"zone\"\nsay = [\"a\"]\n\
             [[case]]\nid = \"zone-off\"\nneeds = [\"zone\"]\nsay = [\"b\"]\n\
             [[case]]\nid = \"zone-back\"\nneeds = [\"zone-off\"]\nsay = [\"c\"]\n\
             [[case]]\nid = \"look\"\nsay = [\"d\"]\n",
        )
        .unwrap();
        let ids = |only: &[&str]| -> Vec<String> {
            let only: Vec<String> = only.iter().map(|o| (*o).to_owned()).collect();
            let chosen = suite.chosen(&only).unwrap();
            chosen.into_iter().map(|c| c.id.clone()).collect()
        };
        assert_eq!(ids(&[]).len(), 4);
        assert_eq!(ids(&["zone"]), ["zone"], "an id is that case alone");
        assert_eq!(ids(&["zone-b"]), ["zone", "zone-off", "zone-back"]);
        assert_eq!(ids(&["look", "zone-off"]), ["zone", "zone-off", "look"]);
        assert!(ids(&["nothing"]).is_empty());
        let mut backwards = suite.clone();
        backwards.cases.swap(0, 1);
        assert!(backwards.chosen(&[]).unwrap_err().contains("needs `zone`"));
    }

    #[test]
    fn a_case_appended_twice_is_kept_twice() {
        let dir = tempfile::tempdir().unwrap();
        let suite = dir.path().join("evals").join("saved.toml");
        let log = r#"{"seq":1,"ts":1.0,"event":{"kind":"user","turn":1,"text":"Turn left."}}"#;
        let drawn = from_log(log, "turn");
        let from = std::path::Path::new("session-1.ndjson");
        assert_eq!(append(&suite, drawn.clone(), from).unwrap(), "turn");
        assert_eq!(append(&suite, drawn, from).unwrap(), "turn-2");
        let saved: Suite = toml::from_str(&std::fs::read_to_string(&suite).unwrap()).unwrap();
        assert_eq!(saved.cases.len(), 2);
    }
}
