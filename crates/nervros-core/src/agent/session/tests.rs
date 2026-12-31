use std::borrow::Cow;
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use async_trait::async_trait;
use rig::test_utils::{MockCompletionModel, MockTurn};
use serde_json::{Value, json};
use tokio::sync::broadcast;

use super::approval::{Unanswered, take_unanswered};
use super::config::SessionConfig;
use super::event::{Command, Event, NotApproved, is_stop_word, only_pause_word, pause_word};
use super::*;
use crate::guard::{Guard, Policy};
use crate::llm::{AgentBuilder, AgentSource, History, LlmError, ModelSettings};
use crate::lock;
use crate::providers::Role;
use crate::providers::router::Need;
use crate::tools::{Assessment, Registry, Risk, Status, Tool, ToolOutcome, ToolSpec};

/// A model every role asks, answering from its script; it streams, holds to a quota and notes
/// each time it is set aside, as a test sets it.
struct Scripted {
    model: MockCompletionModel,
    streams: bool,
    /// How many models a turn may fall back through.
    models: usize,
    /// Requests the quota grants; no limit when `None`.
    allowed: Option<usize>,
    /// Requests granted so far.
    taken: std::sync::atomic::AtomicUsize,
    /// Requests refused first, as a spent per-minute limit refuses them.
    minute_refusals: std::sync::atomic::AtomicUsize,
    /// When the router would say a per-minute limit lifts.
    ready_after: Option<Duration>,
    /// How long it was set aside, each time.
    parked: Mutex<Vec<Duration>>,
    /// Sees images in tool results.
    sees: bool,
    /// Its own tools and advice.
    settings: ModelSettings,
}

impl Scripted {
    fn new(model: MockCompletionModel) -> Self {
        Self {
            model,
            streams: false,
            models: 1,
            allowed: None,
            taken: std::sync::atomic::AtomicUsize::new(0),
            minute_refusals: std::sync::atomic::AtomicUsize::new(0),
            ready_after: None,
            parked: Mutex::default(),
            sees: false,
            settings: ModelSettings::default(),
        }
    }
}

impl AgentSource for Scripted {
    fn candidates(&self, _role: Role, _need: Need) -> Vec<String> {
        vec!["mock".into(); self.models]
    }
    fn builder(&self, _id: &str) -> Result<AgentBuilder, LlmError> {
        Ok(AgentBuilder::new(self.model.clone()))
    }
    fn take_request(&self, _id: &str) -> Result<(), String> {
        if self
            .minute_refusals
            .fetch_update(Ordering::SeqCst, Ordering::SeqCst, |n| n.checked_sub(1))
            .is_ok()
        {
            return Err("its per-minute limit is used up".to_owned());
        }
        let allowed = self.allowed.unwrap_or(usize::MAX);
        self.taken
            .fetch_update(Ordering::SeqCst, Ordering::SeqCst, |n| {
                (n < allowed).then_some(n + 1)
            })
            .map(|_| ())
            .map_err(|_| "its daily limit is used up".to_owned())
    }
    fn park(&self, _id: &str, for_how_long: Duration) {
        lock(&self.parked).push(for_how_long);
    }
    fn streams(&self, _id: &str) -> bool {
        self.streams
    }
    fn ready_in(&self, _role: Role, _need: Need) -> Option<Duration> {
        self.ready_after
    }
    fn sees_results(&self, _id: &str) -> bool {
        self.sees
    }
    fn settings(&self, _id: &str) -> ModelSettings {
        self.settings.clone()
    }
}

fn metered(allowed: usize) -> Arc<Scripted> {
    Arc::new(Scripted {
        allowed: Some(allowed),
        ..Scripted::new(MockCompletionModel::from_turns([
            MockTurn::tool_call("c1", "find_objects", json!({"query": "cup"})),
            MockTurn::text("The cup is in the kitchen."),
        ]))
    })
}

async fn ask_where_the_cup_is(source: &Arc<Scripted>) -> Vec<Event> {
    let session = Session::start(
        Arc::clone(source) as Arc<dyn AgentSource>,
        registry(Risk::Observe),
        Arc::new(Guard::new(Policy::default())),
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("Where is the cup?".into()));
    collect_until_finished(&mut rx, |_| None, &session).await
}

#[tokio::test]
async fn a_request_too_long_for_the_window_is_condensed_and_asked_again_once() {
    let too_long = "This model's maximum context length is 32768 tokens.";
    let source = Arc::new(Scripted::new(MockCompletionModel::from_turns([
        MockTurn::error(too_long),
        MockTurn::text("The cup is in the kitchen."),
    ])));
    let events = ask_where_the_cup_is(&source).await;
    let at = |what: fn(&Event) -> bool| events.iter().position(what);
    let (Some(notice), Some(compacted), Some(reply)) = (
        at(|e| matches!(e, Event::Notice { text } if text.contains("condensing"))),
        at(|e| matches!(e, Event::Compacted { .. })),
        at(|e| matches!(e, Event::Reply { .. })),
    ) else {
        panic!("{events:?}");
    };
    assert!(notice < compacted && compacted < reply, "{events:?}");

    let twice = Arc::new(Scripted::new(MockCompletionModel::from_turns([
        MockTurn::error(too_long),
        MockTurn::error(too_long),
    ])));
    let events = ask_where_the_cup_is(&twice).await;
    let condensed = events
        .iter()
        .filter(|e| matches!(e, Event::Notice { text } if text.contains("condensing")))
        .count();
    assert_eq!(condensed, 1, "{events:?}");
    assert!(
        events.iter().any(|e| matches!(e, Event::Error { .. })),
        "{events:?}"
    );
}

#[tokio::test]
async fn a_turn_waits_once_for_a_per_minute_limit_to_lift() {
    let waiting = |refusals: usize| {
        Arc::new(Scripted {
            minute_refusals: std::sync::atomic::AtomicUsize::new(refusals),
            ready_after: Some(Duration::from_millis(20)),
            ..Scripted::new(MockCompletionModel::from_turns([MockTurn::text(
                "The cup is in the kitchen.",
            )]))
        })
    };
    let waits = |events: &[Event]| {
        events
            .iter()
            .filter(|e| matches!(e, Event::Notice { text } if text.contains("waiting")))
            .count()
    };
    let events = ask_where_the_cup_is(&waiting(1)).await;
    assert_eq!(waits(&events), 1, "{events:?}");
    assert!(
        events.iter().any(|e| matches!(e, Event::Reply { .. })),
        "{events:?}"
    );

    let events = ask_where_the_cup_is(&waiting(2)).await;
    assert_eq!(waits(&events), 1, "only once a turn: {events:?}");
    assert!(
        events.iter().any(|e| matches!(e, Event::Error { .. })),
        "{events:?}"
    );
}

#[tokio::test]
async fn every_request_of_a_turn_counts_against_the_quota() {
    let source = metered(10);
    let events = ask_where_the_cup_is(&source).await;
    assert!(events.iter().any(|e| matches!(e, Event::Reply { .. })));
    assert_eq!(
        source.taken.load(Ordering::SeqCst),
        2,
        "the tool call and the reply are two requests"
    );
    let costed = events
        .iter()
        .filter(|e| matches!(e, Event::ModelCall { model, turn: 1, .. } if model == "mock"))
        .count();
    assert_eq!(costed, 2, "each request's cost is logged: {events:?}");
}

#[tokio::test]
async fn only_a_real_429_sets_the_model_aside_streamed_or_not() {
    use rig::test_utils::MockStreamEvent;
    let replies = MockCompletionModel::from_turns([
        MockTurn::provider_response_error(
            reqwest::StatusCode::BAD_REQUEST,
            r#"{"error": {"message": "you asked for 14290 tokens of 8192"}}"#,
            "req-429",
        ),
        MockTurn::provider_response_error(reqwest::StatusCode::TOO_MANY_REQUESTS, "{}", "req-2"),
    ]);
    // A streamed failure that only mentions 429 is no rate limit either.
    let streamed = MockCompletionModel::from_stream_turns([
        vec![MockStreamEvent::error(
            "status 400: asked for 14290 tokens (request id 4291)",
        )],
        vec![MockStreamEvent::error("status 400: no")],
    ]);
    for (model, streams, parks) in [(replies, false, 1), (streamed, true, 0)] {
        let source = Arc::new(Scripted {
            streams,
            ..Scripted::new(model)
        });
        let session = Session::start(
            Arc::clone(&source) as Arc<dyn AgentSource>,
            registry(Risk::Observe),
            Arc::new(Guard::new(Policy::default())),
            None,
            SessionConfig::default(),
        );
        let mut rx = session.subscribe();
        for text in ["hello", "again"] {
            session.send(Command::User(text.into()));
            collect_until_finished(&mut rx, |_| None, &session).await;
        }
        let parked = lock(&source.parked).clone();
        assert_eq!(parked.len(), parks, "streams: {streams}");
        assert!(parked.iter().all(|d| *d == Duration::from_mins(1)));
    }
}

#[tokio::test]
async fn a_busy_model_is_asked_once_more_before_the_next() {
    let model = MockCompletionModel::from_turns([
        MockTurn::provider_response_error(
            reqwest::StatusCode::SERVICE_UNAVAILABLE,
            "{}",
            "req-503",
        ),
        MockTurn::text("The cup is in the kitchen."),
    ]);
    let source = Arc::new(Scripted::new(model));
    let session = Session::start(
        Arc::clone(&source) as Arc<dyn AgentSource>,
        registry(Risk::Observe),
        Arc::new(Guard::new(Policy::default())),
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("Where is the cup?".into()));
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::Reply { text, .. } if text.contains("kitchen"))),
        "{events:?}"
    );
    assert!(
        !events.iter().any(|e| matches!(e, Event::Notice { .. })),
        "{events:?}"
    );
    assert!(lock(&source.parked).is_empty());
}

#[tokio::test]
async fn the_model_that_reasoned_gets_its_reasoning_back() {
    use rig::message::{AssistantContent, Message};
    let model = MockCompletionModel::from_turns([
        MockTurn::from_contents([
            AssistantContent::reasoning("hm"),
            AssistantContent::text("first"),
        ]),
        MockTurn::text("second"),
    ]);
    let source = Arc::new(Scripted::new(model.clone()));
    let session = Session::start(
        Arc::clone(&source) as Arc<dyn AgentSource>,
        registry(Risk::Observe),
        Arc::new(Guard::new(Policy::default())),
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    for text in ["one", "two"] {
        session.send(Command::User(text.into()));
        collect_until_finished(&mut rx, |_| None, &session).await;
    }
    let requests = model.requests();
    let reasoned = requests[1].chat_history.iter().any(|m| {
        matches!(m.as_ref(), Message::Assistant(turn)
            if turn.content.iter().any(|c| matches!(c, AssistantContent::Reasoning(_))))
    });
    assert!(reasoned, "{:?}", requests[1].chat_history);
}

#[tokio::test]
async fn a_spent_quota_ends_the_turn() {
    let source = metered(1);
    let events = ask_where_the_cup_is(&source).await;
    assert!(!events.iter().any(|e| matches!(e, Event::Reply { .. })));
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::Error { text, .. } if text.contains("daily limit"))),
        "{events:?}"
    );
    assert_eq!(source.taken.load(Ordering::SeqCst), 1);
}

#[tokio::test]
async fn a_synchronous_act_leaves_the_tools_offered_to_check_its_effect() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({})),
        MockTurn::text("Done."),
    ]);
    let guard = Arc::new(Guard::new(Policy::default()));
    guard.set_armed(true);
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        registry(Risk::Motion),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("reset it".into()));
    let approve = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => Some(Command::Approve(*id)),
        _ => None,
    };
    collect_until_finished(&mut rx, approve, &session).await;
    let offered: Vec<usize> = model.requests().iter().map(|r| r.tools.len()).collect();
    assert_eq!(offered, [1, 1]);
}

#[tokio::test]
async fn once_a_mission_has_started_the_model_can_only_answer() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({})),
        MockTurn::text("Started."),
    ]);
    let guard = Arc::new(Guard::new(Policy::default()));
    guard.set_armed(true);
    let mut r = Registry::default();
    let spec = ToolSpec::new(
        "find_objects",
        "Starts.",
        json!({"type": "object"}),
        Risk::Motion,
    );
    r.add(Arc::new(Starter(spec))).unwrap();
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        Arc::new(r),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let approve = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => Some(Command::Approve(*id)),
        _ => None,
    };
    let events = collect_until_finished(&mut rx, approve, &session).await;
    assert!(events.iter().any(|e| matches!(e, Event::Reply { .. })));
    let requests = model.requests();
    assert_eq!(requests[1].tools, requests[0].tools, "listed as before");
    assert_eq!(
        requests[1].tool_choice,
        Some(rig::message::ToolChoice::None)
    );
    let read = format!("{:?}", requests[1].chat_history);
    assert!(
        read.contains("tell the operator what you started"),
        "{read}"
    );
}

/// A camera that hands its frame over to look at.
struct Camera(ToolSpec);

#[async_trait]
impl Tool for Camera {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.0)
    }
    async fn call(&self, _args: Value) -> ToolOutcome {
        ToolOutcome {
            sight: Some(crate::tools::Sight {
                image: crate::llm::ImageInput {
                    bytes: vec![0xFF, 0xD8],
                    format: crate::llm::ImageFormat::Jpeg,
                },
                ask: Some("What is on the table?".to_owned()),
            }),
            ..ToolOutcome::ok(json!({"snapshot": "s1"}))
        }
    }
}

/// A vision model that says what it was asked.
#[derive(Debug)]
struct Repeats;

#[async_trait]
impl crate::look::Eyes for Repeats {
    async fn see(
        &self,
        prompt: &str,
        _image: crate::llm::ImageInput,
    ) -> Result<(String, String), String> {
        Ok((format!("asked: {prompt}"), "eyes".to_owned()))
    }
}

#[tokio::test]
async fn a_model_sees_a_frame_itself_or_reads_what_a_vision_model_saw() {
    for sees in [true, false] {
        let model = MockCompletionModel::from_turns([
            MockTurn::tool_call("c1", "look", json!({})),
            MockTurn::text("A mug."),
            MockTurn::text("Still a mug."),
        ]);
        let spec = ToolSpec::new("look", "Looks.", json!({"type": "object"}), Risk::Observe);
        let session = Session::start(
            Arc::new(Scripted {
                sees,
                ..Scripted::new(model.clone())
            }),
            one_tool(Arc::new(Camera(spec))),
            Arc::new(Guard::new(Policy::default())),
            None,
            SessionConfig {
                eyes: Some(Arc::new(Repeats)),
                ..SessionConfig::default()
            },
        );
        let mut rx = session.subscribe();
        for text in ["look", "and now?"] {
            session.send(Command::User(text.to_owned()));
            collect_until_finished(&mut rx, |_| None, &session).await;
        }
        for request in &model.requests()[1..] {
            let read = format!("{:?}", request.chat_history);
            assert_eq!(read.contains("Image("), sees, "{read}");
            assert_eq!(read.contains("asked: What is on the table?"), !sees);
            assert_eq!(read.contains("look at it yourself"), sees);
        }
    }
}

/// A stack whose state is another each time it is asked.
#[derive(Debug, Default)]
struct Restless(std::sync::atomic::AtomicUsize);

impl crate::memory::Notes for Restless {
    fn about(&self) -> &'static str {
        "stacks"
    }
    fn is_operators_wish(&self) -> bool {
        false
    }
    fn text(&self) -> String {
        format!("Nav2: {} m to go", self.0.load(Ordering::SeqCst))
    }
}

#[tokio::test]
async fn every_request_of_a_conversation_begins_as_the_one_before_it() {
    // A turn that runs out of steps, one that does not, and one that calls nothing.
    let find = |n: usize| MockTurn::tool_call(format!("c{n}"), "find_objects", json!({"n": n}));
    let model = MockCompletionModel::from_turns([
        find(1),
        find(2),
        MockTurn::text("I found some."),
        find(3),
        MockTurn::text("I found the rest."),
        MockTurn::text("You are welcome."),
    ]);
    let note = Arc::new(Restless::default());
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        registry(Risk::Observe),
        Arc::new(Guard::new(Policy::default())),
        None,
        SessionConfig {
            preamble: "You are a robot.".to_owned(),
            max_model_calls: 3,
            notes: vec![Arc::clone(&note) as Arc<dyn crate::memory::Notes>],
            ..SessionConfig::default()
        },
    );
    let mut rx = session.subscribe();
    for (n, text) in ["find all", "and the rest", "thanks"].iter().enumerate() {
        note.0.store(n, Ordering::SeqCst);
        session.send(Command::User((*text).to_owned()));
        collect_until_finished(&mut rx, |_| None, &session).await;
    }
    let requests = model.requests();
    assert_eq!(requests.len(), 6);
    for pair in requests.windows(2) {
        let (before, after) = (&pair[0], &pair[1]);
        assert!(after.chat_history.starts_with(&before.chat_history));
        assert_eq!(after.tools, before.tools);
    }
    let last = format!("{:?}", requests[5].chat_history);
    for told in ["0 m to go", "1 m to go", "2 m to go"] {
        assert_eq!(last.matches(told).count(), 1, "{last}");
    }
}

#[tokio::test]
async fn an_invented_tool_name_gets_the_real_ones_back() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "default_api", json!({})),
        MockTurn::text("The cup is in the kitchen."),
    ]);
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        registry(Risk::Observe),
        Arc::new(Guard::new(Policy::default())),
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("Where is the cup?".into()));
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::Reply { text, .. } if text.contains("kitchen"))),
        "{events:?}"
    );
    let feedback = format!("{:?}", model.requests()[1].chat_history);
    assert!(feedback.contains("find_objects"), "{feedback}");
}

struct Echo(ToolSpec);

#[async_trait]
impl Tool for Echo {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.0)
    }
    async fn call(&self, args: Value) -> ToolOutcome {
        ToolOutcome::ok(json!({"echo": args}))
    }
}

/// Starts something in the background, as `run_mission` does.
struct Starter(ToolSpec);

#[async_trait]
impl Tool for Starter {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.0)
    }
    async fn call(&self, _args: Value) -> ToolOutcome {
        ToolOutcome {
            status: Status::Accepted,
            ..ToolOutcome::ok(json!({"mission_id": "m1"}))
        }
    }
}

fn registry(risk: Risk) -> Arc<Registry> {
    let mut r = Registry::default();
    let spec = ToolSpec::new(
        "find_objects",
        "Finds things.",
        json!({"type": "object"}),
        risk,
    );
    r.add(Arc::new(Echo(spec))).unwrap();
    Arc::new(r)
}

async fn collect_until_finished(
    rx: &mut broadcast::Receiver<Event>,
    on: impl Fn(&Event) -> Option<Command>,
    session: &Session,
) -> Vec<Event> {
    let mut out = Vec::new();
    loop {
        let e = tokio::time::timeout(Duration::from_secs(5), rx.recv())
            .await
            .unwrap()
            .unwrap();
        if let Some(cmd) = on(&e) {
            session.send(cmd);
        }
        let done = matches!(e, Event::TurnFinished { .. });
        out.push(e);
        if done {
            return out;
        }
    }
}

#[tokio::test]
async fn a_turn_calls_a_tool_and_replies() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({"query": "cup"})),
        MockTurn::text("The cup is in the kitchen."),
    ]);
    let guard = Arc::new(Guard::new(Policy::default()));
    let session = Session::start(
        Arc::new(Scripted::new(model)),
        registry(Risk::Observe),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("Where is the cup?".into()));
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    assert!(events.iter().any(|e| matches!(e, Event::ToolFinished { tool, status: Status::Succeeded, .. } if tool == "find_objects")));
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::Reply { text, .. } if text.contains("kitchen")))
    );
}

#[tokio::test]
async fn a_model_with_a_short_tool_list_finds_the_others_and_calls_them() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call(
            "c1",
            "find_tool",
            json!({"need": "write a topic to a file"}),
        ),
        MockTurn::tool_call(
            "c2",
            "use_tool",
            json!({"tool": "bag", "args": {"topics": ["/odom"]}}),
        ),
        MockTurn::text("Recorded."),
    ]);
    let mut registry = Registry::default();
    for (name, about) in [
        ("find_objects", "Finds things."),
        ("bag", "Records topics to a file."),
        ("tf", "Where one frame is in another."),
    ] {
        let spec = ToolSpec::new(name, about, json!({"type": "object"}), Risk::Observe);
        registry.add(Arc::new(Echo(spec))).unwrap();
    }
    let source = Scripted {
        settings: ModelSettings {
            tool_list: vec!["find_*".to_owned()],
            tool_search: true,
            advice: "Answer in one line.".to_owned(),
        },
        ..Scripted::new(model.clone())
    };
    let session = Session::start(
        Arc::new(source),
        Arc::new(registry),
        Arc::new(Guard::new(Policy::default())),
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("Record a bag of two topics to a file".into()));
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    let called: Vec<(&str, &Value)> = events
        .iter()
        .filter_map(|e| match e {
            Event::ToolStarted { tool, args, .. } => Some((tool.as_str(), args)),
            _ => None,
        })
        .collect();
    let search = json!({"need": "write a topic to a file"});
    let record = json!({"topics": ["/odom"]});
    assert_eq!(called, [("find_tool", &search), ("bag", &record)]);
    let requests = model.requests();
    let given: Vec<&str> = requests[0].tools.iter().map(|t| t.name.as_str()).collect();
    assert_eq!(given, ["find_objects", "find_tool", "use_tool"]);
    let asked = format!("{:?}", requests[0]);
    assert!(asked.contains("Answer in one line."), "{asked}");
    assert!(
        asked.contains("Of your other tools these may fit"),
        "{asked}"
    );
    let found = format!("{:?}", requests[1].chat_history);
    assert!(found.contains("Records topics to a file."), "{found}");
}

#[tokio::test]
async fn a_streamed_reply_arrives_in_pieces_then_whole() {
    use rig::test_utils::MockStreamEvent;
    let model = MockCompletionModel::from_stream_turns([vec![
        MockStreamEvent::text("The cup "),
        MockStreamEvent::text("is in the kitchen."),
        MockStreamEvent::final_response_with_default_usage(),
    ]]);
    let guard = Arc::new(Guard::new(Policy::default()));
    let session = Session::start(
        Arc::new(Scripted {
            streams: true,
            ..Scripted::new(model)
        }),
        registry(Risk::Observe),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("Where is the cup?".into()));
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    let pieces: Vec<&str> = events
        .iter()
        .filter_map(|e| match e {
            Event::ReplyDelta { text, .. } => Some(text.as_str()),
            _ => None,
        })
        .collect();
    assert_eq!(pieces, ["The cup ", "is in the kitchen."]);
    assert!(
        events.iter().any(
            |e| matches!(e, Event::Reply { text, .. } if text == "The cup is in the kitchen.")
        )
    );
}

#[tokio::test]
async fn the_operator_compacts_and_resumes_a_conversation() {
    let model = MockCompletionModel::from_turns([MockTurn::text("They asked for ten things.")]);
    let config = SessionConfig {
        resume: Some(History::sample(10, 3000)),
        ..SessionConfig::default()
    };
    let guard = Arc::new(Guard::new(Policy::default()));
    let session = Session::start(
        Arc::new(Scripted::new(model)),
        registry(Risk::Observe),
        guard,
        None,
        config,
    );
    let mut rx = session.subscribe();
    session.send(Command::Compact);
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    assert!(
        events.iter().any(
            |e| matches!(e, Event::Compacted { summarised: true, before, after, asked: true } if after < before)
        ),
        "{events:?}"
    );
    session.send(Command::CompactUpTo { keep: 1 });
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    assert!(
        events.iter().any(|e| matches!(
            e,
            Event::Compacted {
                summarised: false,
                ..
            }
        )),
        "a second summary needs a model turn the script lacks, so it only cuts: {events:?}"
    );
    session.send(Command::Restore(History::sample(2, 10)));
    let restored = tokio::time::timeout(Duration::from_secs(5), rx.recv())
        .await
        .unwrap()
        .unwrap();
    assert!(matches!(restored, Event::Restored { exchanges } if exchanges.len() == 4));
}

#[tokio::test]
async fn a_conversation_that_is_forgotten_goes_once_the_reply_under_way_is_given() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("history.json");
    let model = MockCompletionModel::from_turns([MockTurn::text("It is gone.")]);
    let session = Session::start(
        Arc::new(Scripted::new(model)),
        registry(Risk::Observe),
        Arc::new(Guard::new(Policy::default())),
        None,
        SessionConfig {
            history_file: Some(file.clone()),
            resume: Some(History::sample(2, 10)),
            ..SessionConfig::default()
        },
    );
    let mut rx = session.subscribe();
    session.send(Command::User("Forget all of today.".into()));
    session.send(Command::StartAfresh);
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    assert!(events.iter().any(|e| matches!(e, Event::Reply { .. })));
    let next = tokio::time::timeout(Duration::from_secs(5), rx.recv()).await;
    assert!(matches!(next, Ok(Ok(Event::StartedAfresh))), "{next:?}");
    let emptied = async {
        while std::fs::read_to_string(&file).map_or(true, |text| text.contains("Forget")) {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    };
    let waited = tokio::time::timeout(Duration::from_secs(5), emptied).await;
    assert!(waited.is_ok(), "the file still holds it");
}

struct Slow(ToolSpec, Duration);

#[async_trait]
impl Tool for Slow {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.0)
    }
    async fn call(&self, _args: Value) -> ToolOutcome {
        tokio::time::sleep(self.1).await;
        ToolOutcome::ok(json!({}))
    }
}

#[tokio::test]
async fn a_message_sent_while_a_report_is_answered_runs_after_it() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({})),
        MockTurn::text("noted"),
        MockTurn::text("hello"),
    ]);
    let mut r = Registry::default();
    let spec = ToolSpec::new(
        "find_objects",
        "Slow.",
        json!({"type": "object"}),
        Risk::Observe,
    );
    r.add(Arc::new(Slow(spec, Duration::from_millis(300))))
        .unwrap();
    let guard = Arc::new(Guard::new(Policy::default()));
    let session = Session::start(
        Arc::new(Scripted::new(model)),
        Arc::new(r),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::Report("the camera slowed".into()));
    let mut events = Vec::new();
    let mut finished = 0;
    while finished < 2 {
        let e = tokio::time::timeout(Duration::from_secs(5), rx.recv())
            .await
            .unwrap()
            .unwrap();
        if matches!(e, Event::ToolStarted { .. }) {
            session.send(Command::User("hi".into()));
        }
        finished += usize::from(matches!(e, Event::TurnFinished { .. }));
        events.push(e);
    }
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::Notice { text } if text.starts_with("queued")))
    );
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::User { turn: 2, text } if text == "hi"))
    );
    assert!(
        matches!(events.iter().rev().nth(1), Some(Event::Reply { text, .. }) if text == "hello")
    );
}

#[tokio::test]
async fn a_turn_over_its_time_limit_is_stopped() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({})),
        MockTurn::text("done"),
    ]);
    let mut r = Registry::default();
    let spec = ToolSpec::new(
        "find_objects",
        "Slow.",
        json!({"type": "object"}),
        Risk::Observe,
    );
    r.add(Arc::new(Slow(spec, Duration::from_secs(5)))).unwrap();
    let config = SessionConfig {
        turn_time: Duration::from_millis(200),
        ..SessionConfig::default()
    };
    let guard = Arc::new(Guard::new(Policy::default()));
    let session = Session::start(
        Arc::new(Scripted::new(model)),
        Arc::new(r),
        guard,
        None,
        config,
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::Error { text, .. } if text.contains("longer than")))
    );
    assert!(!events.iter().any(|e| matches!(e, Event::Reply { .. })));
}

/// Two calls of the one tool in one turn, the second with other arguments.
fn twice() -> MockCompletionModel {
    MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({"n": 1})),
        MockTurn::tool_call("c2", "find_objects", json!({"n": 2})),
        MockTurn::text("done"),
    ])
}

#[tokio::test]
async fn a_tool_allowed_for_the_session_stops_asking_unless_it_moves_the_robot() {
    for (risk, asked) in [(Risk::WorldEdit, 1), (Risk::Motion, 2)] {
        let guard = Arc::new(Guard::new(Policy::default()));
        guard.set_armed(true);
        let session = Session::start(
            Arc::new(Scripted::new(twice())),
            registry(risk),
            guard,
            None,
            SessionConfig::default(),
        );
        let mut rx = session.subscribe();
        session.send(Command::User("go".into()));
        // A request that cannot be allowed for the session waits for a plain yes after it.
        let last = std::cell::Cell::new(0);
        let allow = |e: &Event| match e {
            Event::ApprovalRequested { id, .. } => {
                last.set(*id);
                Some(Command::AllowForSession(*id))
            }
            Event::Notice { text } if text.contains("asked every time") => {
                Some(Command::Approve(last.get()))
            }
            _ => None,
        };
        let events = collect_until_finished(&mut rx, allow, &session).await;
        let n = events
            .iter()
            .filter(|e| matches!(e, Event::ApprovalRequested { .. }))
            .count();
        assert_eq!(n, asked, "{risk:?}: {events:?}");
        let ran = events
            .iter()
            .filter(|e| {
                matches!(
                    e,
                    Event::ToolFinished {
                        status: Status::Succeeded,
                        ..
                    }
                )
            })
            .count();
        assert_eq!(ran, 2, "{risk:?}");
    }
}

/// Asks every time, as removing a keep-out zone does.
struct AlwaysAsks(ToolSpec);

#[async_trait]
impl Tool for AlwaysAsks {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.0)
    }
    fn always_asks(&self, _args: &Value) -> bool {
        true
    }
    async fn call(&self, _args: Value) -> ToolOutcome {
        ToolOutcome::ok(json!({}))
    }
}

#[tokio::test]
async fn a_call_that_always_asks_is_asked_every_time_even_when_autonomous() {
    let guard = Arc::new(Guard::new(Policy {
        autonomy: crate::guard::Autonomy::Autonomous,
        ..Policy::default()
    }));
    let spec = ToolSpec::new(
        "find_objects",
        "Finds things.",
        json!({"type": "object"}),
        Risk::Annotate,
    );
    let session = Session::start(
        Arc::new(Scripted::new(twice())),
        one_tool(Arc::new(AlwaysAsks(spec))),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let last = std::cell::Cell::new(0);
    let allow = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => {
            last.set(*id);
            Some(Command::AllowForSession(*id))
        }
        Event::Notice { text } if text.contains("asked every time") => {
            Some(Command::Approve(last.get()))
        }
        _ => None,
    };
    let events = collect_until_finished(&mut rx, allow, &session).await;
    let offered: Vec<bool> = events
        .iter()
        .filter_map(|e| match e {
            Event::ApprovalRequested { can_allow, .. } => Some(*can_allow),
            _ => None,
        })
        .collect();
    assert_eq!(offered, [false, false], "{events:?}");
}

#[tokio::test]
async fn a_request_left_waiting_is_kept_for_the_next_session_and_dropped_once_answered() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("pending.json");
    let guard = Arc::new(Guard::new(Policy::default()));
    guard.set_armed(true);
    let config = SessionConfig {
        pending_file: Some(file.clone()),
        ..SessionConfig::default()
    };
    let session = Session::start(
        Arc::new(Scripted::new(twice())),
        registry(Risk::WorldEdit),
        guard,
        None,
        config,
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let id = loop {
        if let Event::ApprovalRequested { id, .. } = rx.recv().await.unwrap() {
            break id;
        }
    };
    let kept: Vec<Unanswered> = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
    assert_eq!(kept.len(), 1);
    assert_eq!(
        (kept[0].tool.as_str(), &kept[0].args),
        ("find_objects", &json!({"n": 1}))
    );
    session.send(Command::Deny(id));
    let deny = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => Some(Command::Deny(*id)),
        _ => None,
    };
    collect_until_finished(&mut rx, deny, &session).await;
    assert!(!file.exists(), "answered, nothing waits");

    std::fs::write(&file, serde_json::to_vec(&kept).unwrap()).unwrap();
    assert_eq!(take_unanswered(&file), kept);
    assert!(take_unanswered(&file).is_empty(), "offered once");
}

#[tokio::test]
async fn act_tools_are_refused_while_disarmed_and_run_after_approval() {
    let script = || {
        MockCompletionModel::from_turns([
            MockTurn::tool_call("c1", "find_objects", json!({})),
            MockTurn::text("done"),
        ])
    };
    let guard = Arc::new(Guard::new(Policy::default()));
    let session = Session::start(
        Arc::new(Scripted::new(script())),
        registry(Risk::Motion),
        Arc::clone(&guard),
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    assert!(events.iter().any(|e| matches!(
        e,
        Event::ToolFinished {
            status: Status::Refused,
            ..
        }
    )));

    guard.set_armed(true);
    let session = Session::start(
        Arc::new(Scripted::new(script())),
        registry(Risk::Motion),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let approve = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => Some(Command::Approve(*id)),
        _ => None,
    };
    let events = collect_until_finished(&mut rx, approve, &session).await;
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::ApprovalResolved { approved: true, .. }))
    );
    assert!(events.iter().any(|e| matches!(
        e,
        Event::ToolFinished {
            status: Status::Succeeded,
            ..
        }
    )));
}

#[tokio::test]
async fn stop_ends_the_turn_and_denies_pending_approvals() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({})),
        MockTurn::text("done"),
    ]);
    let guard = Arc::new(Guard::new(Policy {
        start_armed: true,
        ..Policy::default()
    }));
    let session = Session::start(
        Arc::new(Scripted::new(model)),
        registry(Risk::Motion),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let stop =
        |e: &Event| matches!(e, Event::ApprovalRequested { .. }).then_some(Command::StopMission);
    let events = collect_until_finished(&mut rx, stop, &session).await;
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::TurnFinished { .. }))
    );
    let halted = tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            if let Ok(Event::Halted { .. }) = rx.recv().await {
                return;
            }
        }
    });
    assert!(halted.await.is_ok() || events.iter().any(|e| matches!(e, Event::Halted { .. })));
}

/// Events after the ones already read, until `done` holds for one or a second passes.
async fn more_until(
    rx: &mut broadcast::Receiver<Event>,
    done: impl Fn(&[Event]) -> bool,
) -> Vec<Event> {
    let mut out = Vec::new();
    let _ = tokio::time::timeout(Duration::from_secs(1), async {
        while let Ok(e) = rx.recv().await {
            out.push(e);
            if done(&out) {
                return;
            }
        }
    })
    .await;
    out
}

#[test]
fn a_plain_order_to_stop_is_known_and_a_sentence_about_stopping_is_not() {
    for word in [
        "stop",
        "STOP",
        "Stop!",
        "halt.",
        " freeze ",
        "please stop",
        "stop the robot!",
        "emergency stop",
        "Abort!",
        "stop, now",
        "stop please",
        "E-stop",
        "stop everything",
    ] {
        assert!(is_stop_word(word), "{word}");
    }
    for text in ["stop at the kitchen", "don't stop", "bus stop", "stopwatch"] {
        assert!(!is_stop_word(text), "{text}");
    }
}

#[test]
fn plain_words_pause_and_resume_and_sentences_go_to_the_model() {
    for word in ["pause", "Wait!", " hold on ", "please pause", "/pause"] {
        assert_eq!(pause_word(word), Some(true), "{word}");
    }
    for word in ["resume", "Continue.", "carry on", "go on!", "/resume"] {
        assert_eq!(pause_word(word), Some(false), "{word}");
    }
    for text in [
        "wait for me at the door",
        "continue to the kitchen",
        "pause music",
        "go",
    ] {
        assert_eq!(pause_word(text), None, "{text}");
    }
    // Only these mean a mission whatever runs; "wait" and "go on" may be talk.
    for word in ["Pause.", "please resume", "pause the mission"] {
        assert!(only_pause_word(word), "{word}");
    }
    for word in ["wait", "go on", "continue", "hold on"] {
        assert!(!only_pause_word(word), "{word}");
    }
}

#[tokio::test]
async fn a_stop_closes_what_it_cut_short_and_forgets_the_request() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({})),
        MockTurn::text("done"),
    ]);
    let guard = Arc::new(Guard::new(Policy {
        start_armed: true,
        ..Policy::default()
    }));
    let dir = tempfile::tempdir().unwrap();
    let pending = dir.path().join("pending.json");
    let session = Session::start(
        Arc::new(Scripted::new(model)),
        registry(Risk::Motion),
        guard,
        None,
        SessionConfig {
            pending_file: Some(pending.clone()),
            ..SessionConfig::default()
        },
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let stop =
        |e: &Event| matches!(e, Event::ApprovalRequested { .. }).then_some(Command::StopMission);
    let mut events = collect_until_finished(&mut rx, stop, &session).await;
    let closed = |events: &[Event]| {
        events.iter().any(|e| {
            matches!(
                e,
                Event::ApprovalResolved {
                    approved: false,
                    ..
                }
            )
        }) && events.iter().any(|e| {
            matches!(
                e,
                Event::ToolFinished {
                    status: Status::Stopped,
                    ..
                }
            )
        })
    };
    if !closed(&events) {
        events.extend(more_until(&mut rx, closed).await);
    }
    assert!(closed(&events), "{events:?}");
    // The file is updated off the actor, just behind the events.
    let gone = async {
        while pending.exists() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    };
    assert!(
        tokio::time::timeout(Duration::from_secs(5), gone)
            .await
            .is_ok(),
        "a stopped request is not asked again"
    );
}

#[tokio::test]
async fn disarming_turns_down_a_waiting_approval_however_it_is_answered() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({})),
        MockTurn::text("not moving"),
    ]);
    let guard = Arc::new(Guard::new(Policy {
        start_armed: true,
        ..Policy::default()
    }));
    let session = Session::start(
        Arc::new(Scripted::new(model)),
        registry(Risk::Motion),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let mut events = Vec::new();
    loop {
        let e = tokio::time::timeout(Duration::from_secs(5), rx.recv())
            .await
            .unwrap()
            .unwrap();
        if let Event::ApprovalRequested { id, .. } = &e {
            // Off, then approved: the approval comes too late to move anything.
            session.send(Command::Disarm);
            session.send(Command::Approve(*id));
        }
        let done = matches!(e, Event::TurnFinished { .. });
        events.push(e);
        if done {
            break;
        }
    }
    let status = events.iter().find_map(|e| match e {
        Event::ToolFinished { status, .. } => Some(*status),
        _ => None,
    });
    assert_eq!(status, Some(Status::Refused), "{events:?}");
}

#[tokio::test]
async fn the_model_can_always_stop_the_robot() {
    let stop_spec = ToolSpec::new("stop", "Stops.", json!({"type": "object"}), Risk::Observe);
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({})),
        MockTurn::tool_call("c2", "stop", json!({"reason": null})),
        MockTurn::tool_call("c3", "stop", json!({"reason": null})),
        MockTurn::text("stopped"),
    ]);
    let guard = Arc::new(Guard::new(Policy {
        budgets: crate::guard::Budgets {
            tool_calls: 1,
            repeat_break: 2,
            ..crate::guard::Budgets::default()
        },
        ..Policy::default()
    }));
    let stop: Arc<dyn Tool> = Arc::new(Echo(stop_spec));
    let mut r = Registry::default();
    r.add(Arc::new(Echo(ToolSpec::new(
        "find_objects",
        "Finds things.",
        json!({"type": "object"}),
        Risk::Observe,
    ))))
    .unwrap();
    r.add(Arc::clone(&stop)).unwrap();
    let session = Session::start(
        Arc::new(Scripted::new(model)),
        Arc::new(r),
        Arc::clone(&guard),
        Some(stop),
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("look, then stop".into()));
    let events = collect_until_finished(&mut rx, |_| None, &session).await;
    let stops: Vec<Status> = events
        .iter()
        .filter_map(|e| match e {
            Event::ToolFinished { tool, status, .. } if tool == "stop" => Some(*status),
            _ => None,
        })
        .collect();
    assert_eq!(
        stops,
        [Status::Succeeded, Status::Succeeded],
        "past the budget, twice the same"
    );
    assert_eq!(guard.stops(), 2);
}

#[tokio::test]
async fn a_reply_lost_after_acting_keeps_the_request_in_the_history() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "run_mission", json!({})),
        MockTurn::error("the provider is down"),
        MockTurn::text("It is still running."),
    ]);
    let spec = ToolSpec::new(
        "run_mission",
        "Runs.",
        json!({"type": "object"}),
        Risk::Motion,
    );
    let guard = Arc::new(Guard::new(Policy {
        start_armed: true,
        autonomy: crate::guard::Autonomy::Autonomous,
        ..Policy::default()
    }));
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        one_tool(Arc::new(Starter(spec))),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("bring me the cup".into()));
    collect_until_finished(&mut rx, |_| None, &session).await;
    session.send(Command::User("is it done?".into()));
    collect_until_finished(&mut rx, |_| None, &session).await;
    let seen = format!("{:?}", model.requests().last().unwrap().chat_history);
    assert!(seen.contains("bring me the cup"), "{seen}");
    assert!(seen.contains("run_mission accepted"), "{seen}");
}

/// Checks an edit as `run_mission` checks an edited plan: `{"ok": true}` passes as a new hash.
struct Editable(ToolSpec);

#[async_trait]
impl Tool for Editable {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.0)
    }
    async fn assess_operator(&self, edited: Value) -> Option<Result<Assessment, ToolOutcome>> {
        if edited["slow"] == true {
            tokio::time::sleep(Duration::from_millis(200)).await;
        }
        Some(if edited["ok"] == true {
            Ok(Assessment {
                risk: Risk::Motion,
                resources: Vec::new(),
                reason: "runs the edited plan".into(),
                args: Some(json!({"hash": "edited"})),
            })
        } else {
            Err(ToolOutcome::failed("s1: no such place"))
        })
    }
    async fn call(&self, args: Value) -> ToolOutcome {
        ToolOutcome::ok(json!({"ran": args}))
    }
}

#[tokio::test]
async fn an_edit_that_fails_its_checks_keeps_the_request_and_one_that_passes_replaces_it() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "run_mission", json!({"hash": "planned"})),
        MockTurn::text("Done."),
    ]);
    let guard = Arc::new(Guard::new(Policy::default()));
    guard.set_armed(true);
    let mut r = Registry::default();
    let spec = ToolSpec::new(
        "run_mission",
        "Runs.",
        json!({"type": "object"}),
        Risk::Motion,
    );
    r.add(Arc::new(Editable(spec))).unwrap();
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        Arc::new(r),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let operator = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => Some(Command::Edit {
            id: *id,
            args: json!({"ok": false}),
        }),
        Event::EditRejected { id, .. } => Some(Command::Edit {
            id: *id,
            args: json!({"ok": true}),
        }),
        Event::ApprovalEdited { id, .. } => Some(Command::Approve(*id)),
        _ => None,
    };
    let events = collect_until_finished(&mut rx, operator, &session).await;
    assert!(
        events.iter().any(
            |e| matches!(e, Event::EditRejected { message, .. } if message == "s1: no such place")
        ),
        "{events:?}"
    );
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::ApprovalEdited { args, .. } if args["hash"] == "edited")),
        "{events:?}"
    );
    let resolved: Vec<bool> = events
        .iter()
        .filter_map(|e| match e {
            Event::ApprovalResolved { approved, .. } => Some(*approved),
            _ => None,
        })
        .collect();
    assert_eq!(resolved, [true], "one request, answered once");
    let ran = format!("{:?}", model.requests()[1].chat_history);
    assert!(ran.contains("edited"), "it ran with the edit: {ran}");
}

#[tokio::test]
async fn an_approval_sent_while_an_edit_is_checked_does_not_approve_the_edit() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "run_mission", json!({"hash": "planned"})),
        MockTurn::text("Not run."),
    ]);
    let guard = Arc::new(Guard::new(Policy::default()));
    guard.set_armed(true);
    let mut r = Registry::default();
    let spec = ToolSpec::new(
        "run_mission",
        "Runs.",
        json!({"type": "object"}),
        Risk::Motion,
    );
    r.add(Arc::new(Editable(spec))).unwrap();
    let session = Session::start(
        Arc::new(Scripted::new(model)),
        Arc::new(r),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let mut resolved = Vec::new();
    loop {
        let e = tokio::time::timeout(Duration::from_secs(5), rx.recv())
            .await
            .unwrap()
            .unwrap();
        match e {
            Event::ApprovalRequested { id, .. } => {
                let args = json!({"ok": true, "slow": true});
                session.send(Command::Edit { id, args });
                session.send(Command::Approve(id));
            }
            // Not approved after the edit: nothing may run.
            Event::ApprovalEdited { id, .. } => session.send(Command::Deny(id)),
            Event::ApprovalResolved { approved, .. } => resolved.push(approved),
            Event::TurnFinished { .. } => break,
            _ => {}
        }
    }
    assert_eq!(resolved, [false]);
}

#[tokio::test]
async fn the_operator_runs_a_tool_checked_as_their_own_and_approves_it() {
    let guard = Arc::new(Guard::new(Policy::default()));
    let mut r = Registry::default();
    let spec = ToolSpec::new(
        "run_mission",
        "Runs.",
        json!({"type": "object"}),
        Risk::Motion,
    );
    r.add(Arc::new(Editable(spec))).unwrap();
    let session = Session::start(
        Arc::new(Scripted::new(MockCompletionModel::from_turns([]))),
        Arc::new(r),
        Arc::clone(&guard),
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    let run = || Command::Run {
        tool: "run_mission".into(),
        args: json!({"ok": true}),
    };
    let mut next = async || {
        tokio::time::timeout(Duration::from_secs(5), rx.recv())
            .await
            .unwrap()
            .unwrap()
    };

    session.send(run());
    let refused = loop {
        if let Event::ToolFinished {
            status, message, ..
        } = next().await
        {
            break (status, message);
        }
    };
    assert_eq!(refused.0, Status::Refused);
    assert!(refused.1.contains("arm it"), "{}", refused.1);

    guard.set_armed(true);
    session.send(run());
    loop {
        match next().await {
            Event::ToolStarted { args, .. } => {
                assert_eq!(args["hash"], "edited", "run as checked");
            }
            Event::ApprovalRequested { id, .. } => session.send(Command::Approve(id)),
            Event::ToolFinished { status, .. } => {
                assert_eq!(status, Status::Succeeded);
                break;
            }
            _ => {}
        }
    }
}

/// Fails the same way every time, whatever it is asked.
struct Broken(ToolSpec);

#[async_trait]
impl Tool for Broken {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.0)
    }
    async fn call(&self, _args: Value) -> ToolOutcome {
        ToolOutcome::failed("the camera is not publishing")
    }
}

/// A tool that crashes.
struct Crashing(ToolSpec);

#[async_trait]
impl Tool for Crashing {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.0)
    }
    async fn call(&self, _args: Value) -> ToolOutcome {
        tokio::task::yield_now().await;
        panic!("index 3 of 2")
    }
}

#[tokio::test]
async fn a_tool_that_crashes_fails_its_call_and_counts_as_having_acted() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "drive", json!({})),
        MockTurn::error("the provider went away"),
    ]);
    let spec = ToolSpec::new("drive", "Drives.", json!({"type": "object"}), Risk::Motion);
    let guard = Arc::new(Guard::new(Policy::default()));
    guard.set_armed(true);
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        one_tool(Arc::new(Crashing(spec))),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("drive".into()));
    let approve = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => Some(Command::Approve(*id)),
        _ => None,
    };
    let events = collect_until_finished(&mut rx, approve, &session).await;
    assert!(events.iter().any(|e| matches!(
        e,
        Event::ToolFinished { status: Status::Failed, message, .. } if message == "it crashed"
    )));
    let read = format!("{:?}", model.requests()[1].chat_history);
    assert!(read.contains("the tool crashed (index 3 of 2)"), "{read}");
    // The model's reply is lost after it, and no other model is asked to drive again.
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::Notice { text } if text.contains("already acted")))
    );
}

fn one_tool(tool: Arc<dyn Tool>) -> Arc<Registry> {
    let mut r = Registry::default();
    r.add(tool).unwrap();
    Arc::new(r)
}

#[tokio::test]
async fn after_three_denials_in_a_row_the_model_is_told_to_stop_asking() {
    let calls: Vec<MockTurn> = (1..=4)
        .map(|n| MockTurn::tool_call(format!("c{n}"), "find_objects", json!({"n": n})))
        .chain([MockTurn::text("I will ask what you want.")])
        .collect();
    let model = MockCompletionModel::from_turns(calls);
    let guard = Arc::new(Guard::new(Policy::default()));
    guard.set_armed(true);
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        registry(Risk::Motion),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let deny = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => Some(Command::Deny(*id)),
        _ => None,
    };
    let events = collect_until_finished(&mut rx, deny, &session).await;
    let asked = events
        .iter()
        .filter(|e| matches!(e, Event::ApprovalRequested { .. }))
        .count();
    assert_eq!(asked, 3, "the fourth is not asked");
    let seen = format!("{:?}", model.requests().last().unwrap().chat_history);
    assert!(seen.contains("3 times in a row"), "{seen}");
    assert!(seen.contains("turned down the last 3 requests"), "{seen}");
}

#[tokio::test]
async fn a_request_turned_down_is_not_asked_again_unchanged() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({"n": 1})),
        MockTurn::tool_call("c2", "find_objects", json!({"n": 1})),
        MockTurn::text("I will ask what you want."),
    ]);
    let guard = Arc::new(Guard::new(Policy::default()));
    guard.set_armed(true);
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        registry(Risk::Motion),
        guard,
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("go".into()));
    let deny = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => Some(Command::Deny(*id)),
        _ => None,
    };
    let events = collect_until_finished(&mut rx, deny, &session).await;
    let asked = events
        .iter()
        .filter(|e| matches!(e, Event::ApprovalRequested { .. }))
        .count();
    assert_eq!(asked, 1, "the same request is not asked twice");
    let seen = format!("{:?}", model.requests().last().unwrap().chat_history);
    assert!(seen.contains("turned down this same request"), "{seen}");
}

#[tokio::test]
async fn the_same_failure_three_times_in_a_row_is_called_stuck() {
    let calls: Vec<MockTurn> = (1..=3)
        .map(|n| MockTurn::tool_call(format!("c{n}"), "look", json!({"n": n})))
        .chain([MockTurn::text("The camera is stuck.")])
        .collect();
    let model = MockCompletionModel::from_turns(calls);
    let spec = ToolSpec::new("look", "Looks.", json!({"type": "object"}), Risk::Observe);
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        one_tool(Arc::new(Broken(spec))),
        Arc::new(Guard::new(Policy::default())),
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("look".into()));
    collect_until_finished(&mut rx, |_| None, &session).await;
    let requests = model.requests();
    let second = format!("{:?}", requests[2].chat_history);
    assert!(!second.contains("came back the same"), "twice is not stuck");
    let third = format!("{:?}", requests[3].chat_history);
    assert!(
        third.contains("came back the same 3 times in a row"),
        "{third}"
    );
}

#[tokio::test]
async fn a_message_sent_mid_turn_reaches_the_model_with_its_next_tool_result() {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "look", json!({})),
        MockTurn::text("Looking at the kitchen too."),
    ]);
    let spec = ToolSpec::new("look", "Looks.", json!({"type": "object"}), Risk::Observe);
    let slow = Slow(spec, Duration::from_millis(300));
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        one_tool(Arc::new(slow)),
        Arc::new(Guard::new(Policy::default())),
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("look around".into()));
    let mut steered = false;
    loop {
        let e = tokio::time::timeout(Duration::from_secs(5), rx.recv())
            .await
            .unwrap()
            .unwrap();
        match e {
            Event::ToolStarted { .. } => session.send(Command::User("and the kitchen".into())),
            Event::Steer { text, .. } => steered = text == "and the kitchen",
            Event::TurnFinished { .. } => break,
            _ => {}
        }
    }
    assert!(steered, "shown as said during the turn");
    let read = format!("{:?}", model.requests()[1].chat_history);
    assert!(
        read.contains("said while you worked: \\\"and the kitchen\\\""),
        "{read}"
    );
    assert_eq!(model.requests().len(), 2, "no turn of its own: it was read");
}

#[tokio::test]
async fn a_profile_rule_refuses_one_value_and_asks_before_another() {
    let policy: crate::guard::Policy = toml::from_str(
        r#"
        [[rule]]
        tool = "find_objects"
        arg = "query"
        matches = "*knife*"
        then = "deny"
        reason = "do not look for knives"
        [[rule]]
        tool = "find_objects"
        arg = "query"
        matches = "*bedroom*"
        then = "ask"
        reason = "the bedroom is private"
        "#,
    )
    .unwrap();
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({"query": "the knife"})),
        MockTurn::tool_call("c2", "find_objects", json!({"query": "the bedroom lamp"})),
        MockTurn::text("Done."),
    ]);
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        registry(Risk::Observe),
        Arc::new(Guard::new(policy)),
        None,
        SessionConfig::default(),
    );
    let mut rx = session.subscribe();
    session.send(Command::User("find things".into()));
    let approve = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => Some(Command::Approve(*id)),
        _ => None,
    };
    let events = collect_until_finished(&mut rx, approve, &session).await;
    let finished: Vec<(Status, &str)> = events
        .iter()
        .filter_map(|e| match e {
            Event::ToolFinished {
                status, message, ..
            } => Some((*status, message.as_str())),
            _ => None,
        })
        .collect();
    assert_eq!(finished[0], (Status::Refused, "do not look for knives"));
    assert_eq!(finished[1].0, Status::Succeeded, "asked, then run");
    assert!(events.iter().any(
        |e| matches!(e, Event::ApprovalRequested { reason, .. } if reason == "the bedroom is private")
    ));
}

/// Two calls of a tool that moves the robot, then a reply, with the robot armed.
fn moves_twice() -> (MockCompletionModel, Session) {
    let model = MockCompletionModel::from_turns([
        MockTurn::tool_call("c1", "find_objects", json!({"query": "right"})),
        MockTurn::tool_call("c2", "find_objects", json!({"query": "left"})),
        MockTurn::text("Done."),
    ]);
    let guard = Arc::new(Guard::new(Policy::default()));
    guard.set_armed(true);
    let session = Session::start(
        Arc::new(Scripted::new(model.clone())),
        registry(Risk::Motion),
        guard,
        None,
        SessionConfig::default(),
    );
    (model, session)
}

#[tokio::test]
async fn words_typed_at_a_request_change_it_and_a_yes_approves_it() {
    let (model, session) = moves_twice();
    let mut rx = session.subscribe();
    session.send(Command::User("Pick it up".into()));
    let asked = std::sync::atomic::AtomicUsize::new(0);
    let operator = |e: &Event| match e {
        Event::ApprovalRequested { .. } => {
            let said = ["With the left hand, please", "Yes!"][asked.fetch_add(1, Ordering::SeqCst)];
            Some(Command::User(said.into()))
        }
        _ => None,
    };
    let events = collect_until_finished(&mut rx, operator, &session).await;
    let resolved: Vec<(bool, Option<NotApproved>)> = events
        .iter()
        .filter_map(|e| match e {
            Event::ApprovalResolved {
                approved,
                not_approved,
                ..
            } => Some((*approved, *not_approved)),
            _ => None,
        })
        .collect();
    assert_eq!(
        resolved,
        [(false, Some(NotApproved::Changed)), (true, None)]
    );
    let told = format!("{:?}", model.requests()[1].chat_history);
    assert!(
        told.contains("With the left hand, please") && told.contains("Nothing ran"),
        "{told}"
    );
    assert!(
        events
            .iter()
            .any(|e| matches!(e, Event::Steer { text, .. } if text.contains("left hand"))),
        "the words stay in the conversation: {events:?}"
    );
}

/// A session whose model asks which mug, the red or the blue, then goes on with `then`.
fn asks_which_mug(then: Vec<MockTurn>) -> (MockCompletionModel, Session) {
    let asks = Arc::new(crate::asks::Asks::new(Duration::from_secs(5)));
    let question =
        json!({"question": "Which mug?", "choices": [{"label": "red"}, {"label": "blue"}]});
    let turns = std::iter::once(MockTurn::tool_call("c1", "ask", question)).chain(then);
    let model = MockCompletionModel::from_turns(turns.collect::<Vec<_>>());
    let mut tools = Registry::default();
    tools
        .add(Arc::new(crate::asks::AskTool::new(Arc::clone(&asks))))
        .unwrap();
    let source = Scripted {
        models: 2,
        ..Scripted::new(model.clone())
    };
    let session = Session::start(
        Arc::new(source),
        Arc::new(tools),
        Arc::new(Guard::new(Policy::default())),
        None,
        SessionConfig {
            asks: Some(Arc::clone(&asks)),
            ..SessionConfig::default()
        },
    );
    asks.attach(session.handle());
    (model, session)
}

/// The answers the questions in `events` got.
fn answers(events: &[Event]) -> Vec<Option<&str>> {
    events
        .iter()
        .filter_map(|e| match e {
            Event::Answered { answer, .. } => Some(answer.as_deref()),
            _ => None,
        })
        .collect()
}

#[tokio::test]
async fn what_is_typed_while_a_question_waits_answers_it() {
    let (model, session) = asks_which_mug(vec![MockTurn::text("The blue one it is.")]);
    let mut rx = session.subscribe();
    session.send(Command::User("Take the mug".into()));
    let operator = |e: &Event| matches!(e, Event::Asked { .. }).then(|| Command::User("2".into()));
    let events = collect_until_finished(&mut rx, operator, &session).await;
    assert_eq!(answers(&events), [Some("blue")]);
    let told = format!("{:?}", model.requests()[1].chat_history);
    assert!(told.contains("blue"), "{told}");
}

#[tokio::test]
async fn what_a_button_says_answers_no_question() {
    let (_, session) = asks_which_mug(vec![MockTurn::text("The blue one it is.")]);
    let mut rx = session.subscribe();
    session.send(Command::User("Take the mug".into()));
    let operator = |e: &Event| match e {
        Event::Asked { .. } => Some(Command::Begin("Explore the building".into())),
        // It is heard, and the question still waits.
        Event::Steer { text, .. } if text.contains("Explore") => Some(Command::User("2".into())),
        _ => None,
    };
    let events = collect_until_finished(&mut rx, operator, &session).await;
    assert_eq!(answers(&events), [Some("blue")]);
}

#[tokio::test]
async fn a_stop_typed_into_a_question_or_a_request_stops_the_robot() {
    let (_, session) = asks_which_mug(vec![MockTurn::text("Halt it is.")]);
    let mut rx = session.subscribe();
    session.send(Command::User("Take the mug".into()));
    let operator = |e: &Event| match e {
        Event::Asked { id, .. } => Some(Command::Answer {
            id: *id,
            text: "Stop!".into(),
        }),
        _ => None,
    };
    let mut events = collect_until_finished(&mut rx, operator, &session).await;
    let halted = |all: &[Event]| all.iter().any(|e| matches!(e, Event::Halted { .. }));
    // The question closes once its asker, whose call was cut off, is gone.
    events.extend(more_until(&mut rx, |all| !answers(all).is_empty()).await);
    assert!(halted(&events), "{events:?}");
    assert_eq!(answers(&events), [None], "it is no answer");

    let (_, session) = moves_twice();
    let mut rx = session.subscribe();
    session.send(Command::User("Pick it up".into()));
    let operator = |e: &Event| match e {
        Event::ApprovalRequested { id, .. } => Some(Command::Change {
            id: *id,
            text: "stop".into(),
        }),
        _ => None,
    };
    let mut events = collect_until_finished(&mut rx, operator, &session).await;
    events.extend(more_until(&mut rx, halted).await);
    assert!(halted(&events), "{events:?}");
}

#[tokio::test]
async fn an_answer_is_told_to_the_model_that_takes_over() {
    let (model, session) = asks_which_mug(vec![
        MockTurn::error("the model broke"),
        MockTurn::text("I will look."),
        MockTurn::text("The blue one, then."),
    ]);
    let mut rx = session.subscribe();
    session.send(Command::User("Take the mug".into()));
    let operator = |e: &Event| matches!(e, Event::Asked { .. }).then(|| Command::User("2".into()));
    collect_until_finished(&mut rx, operator, &session).await;
    // No tool result carried it, so it comes as a message of its own.
    collect_until_finished(&mut rx, |_| None, &session).await;
    let requests = model.requests();
    let told = format!("{:?}", requests.last().unwrap().chat_history);
    assert!(told.contains("blue (asked: Which mug?)"), "{told}");
}

#[tokio::test]
async fn words_typed_at_a_card_no_turn_waits_for_answer_it_too() {
    for (typed, approved) in [("Yes", true), ("Use the left hand", false)] {
        let guard = Arc::new(Guard::new(Policy::default()));
        guard.set_armed(true);
        let spec = ToolSpec::new(
            "run_mission",
            "Runs.",
            json!({"type": "object"}),
            Risk::Motion,
        );
        let model = MockCompletionModel::from_turns([MockTurn::text("With the left hand, then.")]);
        let session = Session::start(
            Arc::new(Scripted::new(model.clone())),
            one_tool(Arc::new(Editable(spec))),
            guard,
            None,
            SessionConfig::default(),
        );
        let mut rx = session.subscribe();
        session.send(Command::Run {
            tool: "run_mission".into(),
            args: json!({"ok": true}),
        });
        let mut said = false;
        let answered = loop {
            let next = tokio::time::timeout(Duration::from_secs(5), rx.recv());
            match next.await.unwrap().unwrap() {
                Event::ApprovalRequested { .. } => session.send(Command::User(typed.into())),
                Event::ApprovalResolved { approved, .. } => break approved,
                Event::User { .. } => said = true,
                _ => {}
            }
        };
        assert_eq!(answered, approved, "{typed}");
        let turn = |all: &[Event]| all.iter().any(|e| matches!(e, Event::TurnFinished { .. }));
        let events = more_until(&mut rx, turn).await;
        said |= events.iter().any(|e| matches!(e, Event::User { .. }));
        assert_eq!(said, !approved, "words of their own begin a turn: {typed}");
        assert_eq!(model.requests().len(), usize::from(!approved));
    }
}
