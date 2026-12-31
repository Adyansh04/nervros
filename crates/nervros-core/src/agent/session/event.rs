//! The session's protocol: the commands it takes and the events it reports.

use std::sync::Arc;

use serde::Serialize;
use serde_json::Value;

use crate::llm::History;
use crate::mission::plan::PlannedStep;
use crate::mission::sanity::Concern;
use crate::tools::Status;

/// What a UI or the CLI asks the session to do.
#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    /// A message the operator typed or spoke: it answers what waits for them, if anything does.
    User(String),
    /// What a button of a front end, or the harness, says for the operator, such as Explore: a
    /// request of its own, whatever waits.
    Begin(String),
    /// Stop the model's reply; the robot is not touched.
    StopGeneration,
    /// Say again what is open, for a window that fell behind on events: answered with
    /// [`Event::Open`].
    Resync,
    /// Stop the reply and every motion, through the robot's `StopAll`.
    StopMission,
    /// Approve a pending request.
    Approve(u64),
    /// Approve a pending request, and let its tool run without asking for the rest of the
    /// session, unless it moves the robot or the profile's rules ask for it.
    AllowForSession(u64),
    /// Refuse a pending request.
    Deny(u64),
    /// Check changed arguments for a pending request, such as an edited plan; it then waits on
    /// those, or keeps the old ones when they fail their checks.
    Edit {
        /// The request.
        id: u64,
        /// What to check instead.
        args: Value,
    },
    /// Answer a pending request in words instead of a yes or a no, such as "with the left hand":
    /// nothing runs, and the model changes what it asked for.
    Change {
        /// The request.
        id: u64,
        /// What the operator said.
        text: String,
    },
    /// Answer a question the operator was asked.
    Answer {
        /// The question.
        id: u64,
        /// The answer: a choice's label, or words of their own.
        text: String,
    },
    /// Leave a question unanswered, as a front end nobody sits at does: it does not wait for its
    /// time to run out.
    TurnDown(u64),
    /// Call a tool for the operator, such as a plan made by a click on the map: checked and
    /// approved as a call of the model's is, outside any turn. The model hears of it only
    /// through what the tool reports, such as a mission's end.
    Run {
        /// The tool.
        tool: String,
        /// Its arguments.
        args: Value,
    },
    /// Enable act-lane tools.
    Arm,
    /// Disable act-lane tools.
    Disarm,
    /// Something the robot reports, such as a finished mission; the model answers it in a turn
    /// of its own, after any running turn.
    Report(String),
    /// Something the robot noticed on its own, such as an incident it opened: no turn of its
    /// own, the model reads it with the operator's next message.
    Note(String),
    /// Condense the conversation now, as it is condensed when it grows past half the model's
    /// window.
    Compact,
    /// Condense the conversation up to one of the operator's messages: everything before their
    /// last `keep` messages is summarised, and those stay as they are.
    CompactUpTo {
        /// The operator's newest messages to keep.
        keep: usize,
    },
    /// Carry on an earlier conversation instead of this one.
    Restore(History),
    /// Start a new conversation once the reply under way is given, and keep nothing of this one:
    /// what was said in it is to be forgotten.
    StartAfresh,
}

/// Why a request asked of the operator did not run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum NotApproved {
    /// The operator said no.
    Denied,
    /// Disarming turned it down while it waited.
    Disarmed,
    /// Nobody answered before it ran out.
    Unanswered,
    /// The operator said what to change instead.
    Changed,
}

/// What the session reports.
#[derive(Debug, Clone, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Event {
    /// A turn began.
    TurnStarted {
        /// Turn number.
        turn: u64,
    },
    /// A message the operator sent while a turn ran: the model reads it with its next tool
    /// result, or in a turn of its own when the turn ends first.
    Steer {
        /// The running turn.
        turn: u64,
        /// The text.
        text: String,
    },
    /// The operator's message that started a turn.
    User {
        /// Turn number.
        turn: u64,
        /// The text.
        text: String,
    },
    /// A robot report that started a turn.
    Report {
        /// Turn number.
        turn: u64,
        /// The text.
        text: String,
    },
    /// The model's reply.
    Reply {
        /// Turn number.
        turn: u64,
        /// The text.
        text: String,
        /// Which model answered.
        model: String,
    },
    /// A tool call began.
    ToolStarted {
        /// Turn number.
        turn: u64,
        /// Call number.
        call: u64,
        /// Tool name.
        tool: String,
        /// Arguments as the model sent them.
        args: Value,
    },
    /// A tool call ended.
    ToolFinished {
        /// Turn number.
        turn: u64,
        /// Call number.
        call: u64,
        /// Tool name.
        tool: String,
        /// How it ended.
        status: Status,
        /// The outcome's message.
        message: String,
        /// What the model read of it; not logged.
        #[serde(skip)]
        data: Arc<Value>,
        /// Duration in milliseconds.
        ms: u64,
    },
    /// A marked image to show.
    Snapshot {
        /// The snapshot id marks refer to.
        id: String,
        /// JPEG bytes; the log stores them as a file.
        #[serde(skip)]
        jpeg: Arc<Vec<u8>>,
        /// Width.
        width: u32,
        /// Height.
        height: u32,
        /// What each numbered mark on it is, mark 1 first.
        #[serde(skip_serializing_if = "Vec::is_empty")]
        marks: Vec<String>,
        /// When the frame was taken, seconds since 1970: a `when` answer's is long past.
        stamp_s: f64,
    },
    /// A line a stack draws in the 3D view, such as the path an arm's hand would take; it
    /// replaces the layer's last, and no points clear it.
    Drawn {
        /// Which drawing it replaces, such as `arm_preview`.
        layer: String,
        /// The frame its points are in.
        frame: String,
        /// The points, in order, metres.
        points: Vec<[f64; 3]>,
        /// What it is, written at its end.
        label: String,
    },
    /// A number in a topic's messages to draw over time, in the viewer's Plots tab.
    Plot {
        /// The series' name.
        name: String,
        /// The topic.
        topic: String,
        /// Its message type.
        msg_type: String,
        /// A dotted path to the number in each message.
        field: String,
        /// How long to draw it, in seconds.
        for_s: u64,
    },
    /// A piece of the reply as the model writes it; the `Reply` that follows replaces them.
    ReplyDelta {
        /// Turn number.
        turn: u64,
        /// The new text.
        text: String,
    },
    /// A model call ended: what it cost, for the log and the evals.
    ModelCall {
        /// Turn number.
        turn: u64,
        /// The model id from `models.toml`.
        model: String,
        /// Prompt tokens, as the provider counted them.
        input_tokens: u64,
        /// Of those, read from the provider's prompt cache.
        cached_tokens: u64,
        /// Reply tokens.
        output_tokens: u64,
        /// From the request to the whole reply.
        ms: u64,
    },
    /// How full the model's context was on the turn's latest request.
    Context {
        /// Tokens the request took, as the provider counted them, or as estimated.
        used: u64,
        /// The model's window.
        window: u64,
    },
    /// What is open now, for a window that fell behind on events: the approvals and questions still
    /// waiting and whether a turn runs.
    Open {
        /// The approvals waiting for an answer.
        approvals: Vec<u64>,
        /// The questions waiting for one, oldest first.
        questions: Vec<(u64, crate::asks::Question)>,
        /// Whether a turn runs.
        turn: bool,
    },
    /// An earlier conversation was taken up: its exchanges, oldest first, the operator's marked.
    Restored {
        /// Each message's text, and whether the operator wrote it.
        exchanges: Vec<(bool, String)>,
    },
    /// The conversation so far was dropped, as what was said in it is forgotten: a new one starts.
    StartedAfresh,
    /// The conversation was condensed to stay inside the model's context.
    Compacted {
        /// Its estimated size before, in tokens.
        before: u64,
        /// And after.
        after: u64,
        /// A model summarised the older part, rather than its old results only being cut.
        summarised: bool,
        /// The operator asked for it; otherwise the model's window was filling.
        asked: bool,
    },
    /// The operator must approve a call.
    ApprovalRequested {
        /// Answer with `Approve(id)`, `Deny(id)` or `Edit`.
        id: u64,
        /// The tool.
        tool: String,
        /// Its arguments.
        args: Value,
        /// Why approval is needed.
        reason: String,
        /// Whether `AllowForSession` would spare asking again: never for what moves the robot.
        can_allow: bool,
        /// Whether it is asked every time, whatever the autonomy, as a keep-out zone's removal:
        /// never answered for the operator.
        always_asks: bool,
    },
    /// An edit to a pending approval passed its checks: it waits on these arguments now.
    ApprovalEdited {
        /// The request.
        id: u64,
        /// What it runs with if approved.
        args: Value,
        /// What it does now.
        reason: String,
    },
    /// An edit to a pending approval failed its checks; it still waits on what it had.
    EditRejected {
        /// The request.
        id: u64,
        /// What is wrong with the edit.
        message: String,
    },
    /// An approval was answered or expired.
    ApprovalResolved {
        /// The request.
        id: u64,
        /// Whether it may run.
        approved: bool,
        /// Why not, when it may not.
        #[serde(skip_serializing_if = "Option::is_none")]
        not_approved: Option<NotApproved>,
    },
    /// The operator is asked something only they know.
    Asked {
        /// Answer with [`Command::Answer`], or by typing.
        id: u64,
        /// The question and its choices.
        #[serde(flatten)]
        question: crate::asks::Question,
    },
    /// A question was answered, or nobody did in time.
    Answered {
        /// The question.
        id: u64,
        /// The operator's answer; `None` without one.
        answer: Option<String>,
    },
    /// Arming changed.
    Armed {
        /// The new state.
        armed: bool,
    },
    /// Work was stopped.
    Halted {
        /// Why and what was stopped.
        reason: String,
    },
    /// What the robot answered a stop of the robot from the operator.
    Stopped {
        /// Whether it confirmed the stop.
        ok: bool,
        /// Its state after the stop, or why the stop failed.
        detail: String,
    },
    /// Something the operator should know.
    Notice {
        /// The text.
        text: String,
    },
    /// A turn failed.
    Error {
        /// Turn number.
        turn: u64,
        /// What went wrong.
        text: String,
    },
    /// A turn ended.
    TurnFinished {
        /// Turn number.
        turn: u64,
    },
    /// A plan passed its checks and can be run by its hash.
    MissionPlanned {
        /// SHA-256 of the tree.
        hash: String,
        /// What the operator asked for.
        intent: String,
        /// The steps.
        steps: Vec<PlannedStep>,
        /// The longest it can take.
        worst_case_s: f64,
        /// Ways it may not do what the operator asked.
        #[serde(skip_serializing_if = "Vec::is_empty")]
        concerns: Vec<Concern>,
        /// Planned by a job, whose own card and report follow it.
        #[serde(skip_serializing_if = "std::ops::Not::not")]
        by_job: bool,
    },
    /// Where a checked plan would take the robot, for the viewer; follows its `MissionPlanned`.
    MissionPreview {
        /// The plan's hash.
        hash: String,
        /// Each step's predicted end and path.
        steps: Vec<crate::mission::preview::PreviewStep>,
    },
    /// The executor started a mission.
    MissionStarted {
        /// Mission id.
        id: String,
        /// The plan's hash.
        hash: String,
    },
    /// A step, or a node inside it, changed state.
    MissionProgress {
        /// Mission id.
        id: String,
        /// `s1`, `s2`, ...
        step: String,
        /// The node inside the step, or empty for the step itself.
        node: String,
        /// The node's path in the tree, `/` between the subtrees it is in.
        #[serde(skip_serializing_if = "String::is_empty")]
        path: String,
        /// `running`, `success`, `failure` or `skipped`.
        status: String,
        /// Since the mission started.
        elapsed_s: f64,
    },
    /// A step that reported success was judged by what it should have left behind.
    StepJudged {
        /// Mission id.
        id: String,
        /// `s1`, `s2`, ...
        step: String,
        /// Whether it did its work, and what was found.
        #[serde(flatten)]
        judged: crate::mission::check::Judged,
    },
    /// A mission was paused, or went on again.
    MissionPaused {
        /// Mission id.
        id: String,
        /// Paused now, or waiting to pause once a pick or a place ends; false once resumed.
        paused: bool,
    },
    /// A mission ended.
    MissionFinished {
        /// Mission id.
        id: String,
        /// How it ended.
        outcome: crate::mission::Outcome,
        /// The step that failed, or empty.
        failed_step: String,
        /// The skill's own text.
        reason: String,
        /// What was measured over the step that failed, a line per fact.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        measured: Vec<String>,
        /// How long it ran.
        elapsed_s: f64,
        /// What its steps handed on, by key (`s2_object_id`), when the executor says.
        #[serde(skip_serializing_if = "serde_json::Map::is_empty")]
        outputs: serde_json::Map<String, Value>,
        /// Run by a job: a failed step is the job's to weigh, such as a look that saw nothing.
        #[serde(skip_serializing_if = "std::ops::Not::not")]
        by_job: bool,
        /// What made the run no test of its plan, when something did.
        #[serde(skip_serializing_if = "Option::is_none")]
        fault: Option<crate::mission::Fault>,
    },
    /// A job the operator approved started, such as a robot program or a search.
    JobStarted {
        /// The job as it started.
        job: crate::job::JobInfo,
    },
    /// One line of what a job does.
    JobLog {
        /// The job's id.
        id: String,
        /// What it did.
        line: String,
    },
    /// A job ended.
    JobFinished {
        /// The job as it ended.
        job: crate::job::JobInfo,
    },
    /// Something went wrong and was investigated: the likely causes, what was ruled out, and
    /// the minutes before it.
    Incident {
        /// The incident as it was kept.
        incident: crate::incident::Incident,
    },
    /// A step of an object's review, its verdict, or its end.
    Review {
        /// What happened.
        event: Box<crate::review::store::ReviewEvent>,
    },
    /// An `[[alert]]`'s conditions met by an element, the first time.
    Alert {
        /// What was raised.
        alert: Box<crate::alerts::Alert>,
    },
}

impl From<&crate::tools::ImageArtifact> for Event {
    fn from(image: &crate::tools::ImageArtifact) -> Self {
        Self::Snapshot {
            id: image.snapshot.clone(),
            jpeg: Arc::clone(&image.jpeg),
            width: image.width,
            height: image.height,
            marks: image.marks.clone(),
            stamp_s: image.stamp_s,
        }
    }
}

/// Whether the operator's message is a plain order to pause the running mission (`Some(true)`)
/// or to carry on with it (`Some(false)`), which never waits on a model: "pause", "wait", "hold
/// on"; "resume", "continue", "carry on", "go on". Only while a mission runs: otherwise these are
/// words for the model, but for those [`only_pause_word`] knows.
#[must_use]
pub fn pause_word(text: &str) -> Option<bool> {
    match ordered(text).as_str() {
        "pause" | "/pause" | "wait" | "hold on" | "pause the mission" => Some(true),
        "resume" | "/resume" | "continue" | "carry on" | "go on" | "resume the mission" => {
            Some(false)
        }
        _ => None,
    }
}

/// Whether the words are a pause or a resume and could be nothing else, as "pause" or "resume
/// the mission" are: the executor answers them even with no mission running, where a model said
/// "the robot is paused". "Wait" and "go on" stay the model's then.
#[must_use]
pub fn only_pause_word(text: &str) -> bool {
    matches!(
        ordered(text).as_str(),
        "pause" | "/pause" | "pause the mission" | "resume" | "/resume" | "resume the mission"
    )
}

/// The words of an order, as the matchers compare them: lowercase, "please" and a closing "!"
/// or "." dropped.
fn ordered(text: &str) -> String {
    let text = text
        .trim()
        .trim_end_matches(['!', '.'])
        .trim()
        .to_lowercase();
    text.strip_prefix("please ").unwrap_or(&text).to_owned()
}

/// Whether the operator's message is a plain order to stop, which takes the stop path and never
/// waits on a model: "stop", "Stop!", "halt", "freeze", "abort", "cancel", "emergency stop",
/// "stop everything", each with "please" or "now" around it.
#[must_use]
pub fn is_stop_word(text: &str) -> bool {
    let text: String = text
        .to_lowercase()
        .chars()
        .map(|c| if matches!(c, '!' | '.' | ',') { ' ' } else { c })
        .collect();
    let mut words: Vec<&str> = text.split_whitespace().collect();
    // "please" and "now" around a stop add nothing to it.
    if words.first() == Some(&"please") {
        words.remove(0);
    }
    while matches!(words.last(), Some(&("please" | "now"))) {
        words.pop();
    }
    matches!(
        words.join(" ").as_str(),
        "stop"
            | "/stop"
            | "halt"
            | "freeze"
            | "abort"
            | "cancel"
            | "stop it"
            | "stop moving"
            | "stop the robot"
            | "stop everything"
            | "stop all"
            | "emergency stop"
            | "e-stop"
            | "estop"
    )
}
