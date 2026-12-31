use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::sync::Arc;
use std::time::Duration;

use egui_kittest::SnapshotOptions;
use egui_kittest::kittest::Queryable as _;
use nervros_core::mission::Outcome;
use nervros_core::mission::check::{Judged, Work};
use nervros_core::mission::plan::{PlannedStep, StepArg};
use nervros_core::mission::preview::PreviewStep;
use nervros_core::mission::sanity::Concern;
use nervros_core::session::{Command, Event, NotApproved, Unanswered};
use nervros_core::tools::Status;
use rerun::external::egui;
use rerun::external::egui::{Frame, Margin};

use super::approval::time_left;
use super::report::report_text;
use super::*;
use crate::plan_edit;
use crate::testkit::compare;
use crate::theme;

#[test]
fn arguments_read_as_words_and_hold_all_they_say() {
    let said = |value| super::view::in_words(&value);
    assert_eq!(said(serde_json::json!(["R2", "R6"])), "R2, R6");
    assert_eq!(
        said(serde_json::json!([[1.5, 2], [3, 4]])),
        "(1.5, 2), (3, 4)"
    );
    let rule = serde_json::json!({"what": {"does": "pick"}});
    assert_eq!(said(rule), "what: (does: pick)");
    let edits = serde_json::json!([{"room_name": "study"}, {"label": null}]);
    assert_eq!(said(edits), "room name: study\nlabel: null");
}

pub(crate) fn sample() -> Chat {
    let mut chat = Chat::default();
    chat.push_user("What do you see right now?".to_owned(), true);
    chat.apply(&Event::TurnStarted { turn: 1 });
    chat.apply(&Event::ToolStarted {
        turn: 1,
        call: 1,
        tool: "look".to_owned(),
        args: serde_json::json!({}),
    });
    chat.apply(&Event::ToolFinished {
        turn: 1,
        call: 1,
        tool: "look".to_owned(),
        status: Status::Succeeded,
        message: "2 marks: 1 shelf, 2 cardboard box".to_owned(),
        data: Arc::default(),
        ms: 427,
    });
    chat.apply(&Event::Reply {
        turn: 1,
        text: "I see a **shelf** (mark 1) and a **cardboard box** (mark 2).".to_owned(),
        model: "qwen3.5-9b-local".to_owned(),
    });
    chat.apply(&Event::ApprovalRequested {
        id: 7,
        tool: "navigate".to_owned(),
        args: serde_json::json!({"place": "kitchen"}),
        reason: "moves the base".to_owned(),
        can_allow: false,
        always_asks: false,
    });
    chat.apply(&Event::TurnFinished { turn: 1 });
    chat
}

#[test]
fn events_fold_into_items() {
    let chat = sample();
    assert_eq!(chat.items.len(), 4);
    assert!(
        matches!(&chat.items[1], Item::Tool(t) if t.status == Some(Status::Succeeded) && t.ms == 427)
    );
    assert_eq!(chat.pending().count(), 1);
    assert_eq!(chat.model.as_deref(), Some("qwen3.5-9b-local"));
    assert!(chat.turn.is_none());
}

#[test]
fn a_long_wait_counts_in_minutes_and_the_last_ninety_seconds_in_seconds() {
    assert_eq!(time_left(Duration::from_mins(10)), "10 min left");
    assert_eq!(time_left(Duration::from_secs(91)), "2 min left");
    assert_eq!(time_left(Duration::from_millis(59_200)), "60 s left");
    assert_eq!(time_left(Duration::ZERO), "0 s left");
}

#[test]
fn a_resolved_approval_is_no_longer_pending() {
    let mut chat = sample();
    chat.apply(&Event::ApprovalResolved {
        id: 7,
        approved: false,
        not_approved: Some(NotApproved::Denied),
    });
    assert_eq!(chat.pending().count(), 0);
}

#[test]
fn a_report_shows_what_happened_with_short_ids() {
    let text = "Mission 01a0f95c-2c09-7662-b4ee-222fda068459 (turn left) ended: failure after \
                2 s. Failed at s1.\nFind out why and say it in one sentence.";
    assert_eq!(
        report_text(text),
        "Mission 01a0f95c (turn left) ended: failure after 2 s. Failed at s1."
    );
    assert_eq!(
        report_text("Camera check: the camera agrees: <world>the mug is in the tray</world>."),
        "Camera check: the camera agrees: the mug is in the tray."
    );
    assert_eq!(
        report_text(r#"The program j2 (count) finished: <world>{"office":1,"study":2}</world>"#),
        "The program j2 (count) finished: office 1 · study 2"
    );
    let mut chat = Chat::default();
    chat.apply(&Event::Notice {
        text: "Mission 01a14977-1908-7c14-8a60-c1da02d23783 (walk to the office) was cut short \
               when NervROS stopped"
            .to_owned(),
    });
    assert!(
        matches!(&chat.items[..], [Item::Notice(n)]
            if n == "Mission 01a14977 (walk to the office) was cut short when NervROS stopped"),
        "a notice's ids read as a report's"
    );
}

#[test]
fn condensing_up_to_a_message_keeps_the_ones_after_it() {
    let mut chat = Chat::default();
    for (turn, text) in [(1, "Where is the mug?"), (2, "Bring it here.")] {
        chat.apply(&Event::User {
            turn,
            text: text.to_owned(),
        });
    }
    let sent = Rc::new(RefCell::new(Vec::new()));
    let seen = Rc::clone(&sent);
    let mut harness = crate::testkit::harness(egui::vec2(440.0, 400.0), move |ui| {
        let mut actions = Vec::new();
        chat.show(ui, Duration::from_mins(10), &mut actions);
        seen.borrow_mut().extend(actions);
    });
    harness.run();
    harness.get_by_label("Where is the mug?").click_secondary();
    harness.run();
    harness.get_by_label("Condense up to here").click();
    harness.run();
    assert!(
        sent.borrow()
            .iter()
            .any(|a| matches!(a, Action::Send(Command::CompactUpTo { keep: 1 }))),
        "{:?}",
        sent.borrow().len()
    );
}

#[test]
fn the_approval_cards_buttons_answer_their_own_request() {
    for (button, wanted) in [("Approve", Command::Approve(7)), ("Deny", Command::Deny(7))] {
        let mut chat = sample();
        // Answered by the click alone: the card stays until the session says so.
        chat.reopen(&[7], &[], false);
        let sent = Rc::new(RefCell::new(Vec::new()));
        let seen = Rc::clone(&sent);
        let mut harness = crate::testkit::harness(egui::vec2(440.0, 600.0), move |ui| {
            let mut actions = Vec::new();
            chat.show(ui, Duration::from_mins(10), &mut actions);
            seen.borrow_mut().extend(actions);
        });
        harness.run();
        harness.get_by_label(button).click();
        harness.run();
        assert!(
            sent.borrow()
                .iter()
                .any(|a| matches!(a, Action::Send(c) if *c == wanted)),
            "{button}"
        );
    }
}

#[test]
fn a_request_the_session_no_longer_has_is_not_left_answerable() {
    let mut chat = sample();
    assert_eq!(chat.pending().count(), 1);
    chat.reopen(&[], &[], false);
    assert_eq!(chat.pending().count(), 0, "its request is gone");
}

fn asked(id: u64, text: &str) -> (u64, nervros_core::asks::Question) {
    let question = nervros_core::asks::Question {
        text: text.to_owned(),
        choices: Vec::new(),
        why: nervros_core::asks::Why::Model,
    };
    (id, question)
}

#[test]
fn a_question_the_window_missed_is_shown_and_one_that_waits_no_more_is_closed() {
    let mut chat = Chat::default();
    let (id, question) = asked(1, "Which mug?");
    chat.apply(&Event::Asked { id, question });
    chat.reopen(&[], &[asked(2, "How far?")], true);
    chat.reopen(&[], &[asked(2, "How far?")], true);
    let shown: Vec<_> = chat
        .items
        .iter()
        .filter_map(|i| match i {
            Item::Ask(a) => Some((a.id, a.answer.is_none())),
            _ => None,
        })
        .collect();
    assert_eq!(shown, [(1, false), (2, true)]);
}

/// A plan of no steps, by its hash, and the mission that runs it once it has started.
fn planned(chat: &mut Chat, hash: &str, by_job: bool, mission: Option<&str>) {
    chat.apply(&Event::MissionPlanned {
        hash: hash.to_owned(),
        intent: format!("plan {hash}"),
        steps: Vec::new(),
        worst_case_s: 60.0,
        concerns: Vec::new(),
        by_job,
    });
    if let Some(id) = mission {
        chat.apply(&Event::MissionStarted {
            id: id.to_owned(),
            hash: hash.to_owned(),
        });
    }
}

#[test]
fn forgetting_keeps_the_cards_of_what_runs_or_waits_for_the_operator() {
    let mut chat = sample();
    planned(&mut chat, "a1", false, Some("m1"));
    let (id, question) = asked(3, "Which mug?");
    chat.apply(&Event::Asked { id, question });
    chat.apply(&Event::StartedAfresh);
    let kinds: Vec<_> = chat
        .items
        .iter()
        .map(|i| match i {
            Item::Notice(_) => "notice",
            Item::Approval(_) => "approval",
            Item::Plan(_) => "plan",
            Item::Ask(_) => "question",
            _ => "other",
        })
        .collect();
    assert_eq!(kinds, ["notice", "approval", "plan", "question"]);
    assert!(chat.latest_plan().is_some_and(PlanCard::running));
    // Its end still finds the card.
    chat.apply(&Event::MissionPaused {
        id: "m1".to_owned(),
        paused: true,
    });
    assert!(chat.latest_plan().is_some_and(PlanCard::paused));
}

#[test]
fn forgetting_drops_an_ended_job_mission_and_keeps_a_running_one() {
    for (mission, kept) in [(Some("m1"), true), (None, false)] {
        let mut chat = sample();
        planned(&mut chat, "j1", true, mission);
        chat.apply(&Event::StartedAfresh);
        assert_eq!(chat.latest_plan().is_some(), kept);
        planned(&mut chat, "b2", false, Some("m2"));
        let newest = chat.latest_plan().map(|p| p.hash.as_str());
        assert_eq!(newest, Some("b2"), "the newer of two that run");
    }
}

/// A harness drawing `chat` on the panel background, cropped to what it draws.
fn render(chat: Chat, name: &str) {
    render_with(chat, name, |_| {});
}

/// As [`render`], with `setup` run on the context first, such as to open an editor.
fn render_with(chat: Chat, name: &str, setup: impl FnOnce(&egui::Context)) {
    let mut harness = crate::testkit::harness(egui::vec2(440.0, 800.0), move |ui| {
        Frame::new()
            .fill(theme::pan())
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                // Long, so the countdown reads the same however slowly the test runs.
                chat.show(ui, Duration::from_mins(10), &mut Vec::new());
            });
    });
    setup(&harness.ctx);
    harness.run();
    harness.fit_contents();
    compare(&mut harness, name, &SnapshotOptions::new());
}

/// A plan for "turn left, then walk half a metre" that turns right and walks a metre.
fn doubtful_plan() -> Chat {
    let mut chat = Chat::default();
    chat.apply(&Event::User {
        turn: 1,
        text: "Turn left 90 degrees, then walk forward half a metre".to_owned(),
    });
    let step = |id: &str, skill: &str, args: &[(&str, &str)]| {
        let args: Vec<StepArg> = args
            .iter()
            .map(|(n, v)| StepArg {
                name: (*n).to_owned(),
                value: (*v).to_owned(),
            })
            .collect();
        let shown: Vec<String> = args
            .iter()
            .map(|a| format!("{}={}", a.name, a.value))
            .collect();
        PlannedStep {
            id: id.to_owned(),
            skill: skill.to_owned(),
            summary: format!("{skill}({})", shown.join(", ")),
            args,
            timeout_s: 30.0,
            ..PlannedStep::default()
        }
    };
    let concern = |step: &str, message: &str, fix: Option<(&str, &str)>| Concern {
        step: step.to_owned(),
        message: message.to_owned(),
        fix: fix.map(|(name, value)| StepArg {
            name: name.to_owned(),
            value: value.to_owned(),
        }),
    };
    chat.apply(&Event::MissionPlanned {
        hash: "5be0c1d9f2a4".to_owned(),
        intent: "turn left and walk half a metre".to_owned(),
        steps: vec![
            step("s1", "TurnInPlace", &[("degrees", "-90")]),
            step(
                "s2",
                "WalkStraight",
                &[("direction", "forward"), ("distance_m", "1.0")],
            ),
        ],
        worst_case_s: 60.0,
        concerns: vec![
            concern(
                "s1",
                "the operator said turn left, but degrees=-90 turns the other way \
                 (positive degrees turn left)",
                Some(("degrees", "90")),
            ),
            concern(
                "s2",
                "the operator asked for 0.5 m, but the moves add up to 1 m",
                Some(("distance_m", "0.5")),
            ),
            concern("", "the walk may end close to the table", None),
        ],
        by_job: false,
    });
    chat.apply(&Event::ApprovalRequested {
        id: 9,
        tool: "run_mission".to_owned(),
        args: serde_json::json!({"hash": "5be0c1d9f2a4"}),
        reason: "runs it".to_owned(),
        can_allow: false,
        always_asks: false,
    });
    chat
}

#[test]
fn snapshot_plan_concerns() {
    render(doubtful_plan(), "chat_plan_concerns");
}

#[test]
fn snapshot_plan_edit() {
    let mut chat = doubtful_plan();
    chat.edit_sent(9);
    chat.apply(&Event::EditRejected {
        id: 9,
        message: "s2: distance_m must be from 0.1 to 2.0".to_owned(),
    });
    let Some(Item::Plan(p)) = chat.items.get(1).cloned() else {
        panic!("the plan comes second");
    };
    render_with(chat, "chat_plan_edit", move |ctx| {
        let key = egui::Id::new(("plan_edit", 9_u64, p.hash.as_str()));
        ctx.data_mut(|d| d.insert_temp(key, plan_edit::editable(&p.steps)));
    });
}

#[test]
fn snapshot_tree_tab() {
    let mut chat = doubtful_plan();
    chat.apply(&Event::MissionStarted {
        id: "m2".to_owned(),
        hash: "5be0c1d9f2a4".to_owned(),
    });
    for (step, node, path, status, at) in [
        ("s1", "", "s1_TurnInPlace::2", "running", 0.0),
        ("s1", "Turn", "s1_TurnInPlace::2/Turn", "running", 0.1),
        ("s1", "Turn", "s1_TurnInPlace::2/Turn", "success", 4.2),
        ("s1", "", "s1_TurnInPlace::2", "success", 4.3),
        ("s2", "", "s2_WalkStraight::5", "running", 4.4),
        (
            "s2",
            "Sequence",
            "s2_WalkStraight::5/Sequence::6",
            "running",
            4.4,
        ),
        (
            "s2",
            "CheckClear",
            "s2_WalkStraight::5/Sequence::6/CheckClear",
            "success",
            4.9,
        ),
        (
            "s2",
            "Walk",
            "s2_WalkStraight::5/Sequence::6/Walk",
            "running",
            5.0,
        ),
    ] {
        chat.apply(&Event::MissionProgress {
            id: "m2".to_owned(),
            step: step.to_owned(),
            node: node.to_owned(),
            path: path.to_owned(),
            status: status.to_owned(),
            elapsed_s: at,
        });
    }
    let mut plan = chat.latest_plan().cloned().unwrap();
    // A start still to come reads as 0 s: the clock would differ on every run.
    plan.started = Some(std::time::Instant::now() + std::time::Duration::from_hours(1));
    let mut harness = crate::testkit::harness(egui::vec2(440.0, 600.0), move |ui| {
        Frame::new()
            .fill(theme::pan())
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                super::tree_tab(ui, Some(&plan), true, &mut Vec::new());
            });
    });
    harness.run_steps(3);
    harness.fit_contents();
    compare(&mut harness, "tree_tab", &SnapshotOptions::new());
}

#[test]
fn an_edit_that_changes_nothing_keeps_one_card() {
    let mut chat = doubtful_plan();
    let cards = |chat: &Chat| {
        chat.items
            .iter()
            .filter(|i| matches!(i, Item::Plan(_)))
            .count()
    };
    let before = cards(&chat);
    chat.edit_sent(9);
    chat.apply(&Event::MissionPlanned {
        hash: "5be0c1d9f2a4".to_owned(),
        intent: "turn left and walk half a metre".to_owned(),
        steps: Vec::new(),
        worst_case_s: 60.0,
        concerns: Vec::new(),
        by_job: false,
    });
    chat.apply(&Event::ApprovalEdited {
        id: 9,
        args: serde_json::json!({"hash": "5be0c1d9f2a4"}),
        reason: "runs it".to_owned(),
    });
    assert_eq!(cards(&chat), before);
    assert!(chat.latest_plan().is_some_and(|p| !p.replaced));
}

#[test]
fn a_passed_edit_moves_the_approval_below_its_new_plan() {
    let mut chat = doubtful_plan();
    chat.edit_sent(9);
    assert!(matches!(chat.items.last(), Some(Item::Approval(a)) if a.checking));
    chat.apply(&Event::MissionPlanned {
        hash: "e7f3aa01c2d4".to_owned(),
        intent: "turn left and walk half a metre".to_owned(),
        steps: Vec::new(),
        worst_case_s: 60.0,
        concerns: Vec::new(),
        by_job: false,
    });
    chat.apply(&Event::ApprovalEdited {
        id: 9,
        args: serde_json::json!({"hash": "e7f3aa01c2d4"}),
        reason: "runs the edited plan".to_owned(),
    });
    let Some(Item::Approval(a)) = chat.items.last() else {
        panic!("the approval comes last");
    };
    assert!(!a.checking);
    assert_eq!(
        chat.plan_for(a).map(|p| p.hash.as_str()),
        Some("e7f3aa01c2d4")
    );
    assert!(matches!(&chat.items[1], Item::Plan(p) if p.replaced));
}

#[test]
fn a_jobs_missions_show_on_its_card_not_as_plans() {
    let mut chat = Chat::default();
    chat.apply(&Event::MissionPlanned {
        hash: "a1".to_owned(),
        intent: "look for keys at R2 (job j1)".to_owned(),
        steps: Vec::new(),
        worst_case_s: 60.0,
        concerns: Vec::new(),
        by_job: true,
    });
    assert!(chat.items.is_empty());
    assert_eq!(
        chat.latest_plan().map(|p| p.intent.as_str()),
        Some("look for keys at R2 (job j1)"),
        "the Mission tab still shows it"
    );
}

#[test]
fn snapshot_chat() {
    render(sample(), "chat");
}

#[test]
fn snapshot_unanswered_and_allow() {
    let mut chat = Chat::default();
    chat.items.push(Item::Unanswered(
        Unanswered {
            tool: "run_mission".to_owned(),
            args: serde_json::json!({"intent": "bring the red mug to the sofa", "steps": []}),
            reason: "runs \"bring the red mug to the sofa\": 4 steps, at most 6 min".to_owned(),
        },
        Cell::new(false),
    ));
    chat.apply(&Event::ApprovalRequested {
        id: 3,
        tool: "set_parameter".to_owned(),
        args: serde_json::json!({"node": "/controller_server", "name": "max_vel_x", "value": 0.3}),
        reason: "`set_parameter` acts on the robot".to_owned(),
        can_allow: true,
        always_asks: false,
    });
    render(chat, "chat_unanswered");
}

#[test]
fn snapshot_draft_and_compaction() {
    let mut chat = Chat::default();
    chat.apply(&Event::Compacted {
        before: 9800,
        after: 2100,
        summarised: true,
        asked: true,
    });
    chat.apply(&Event::User {
        turn: 3,
        text: "Where is the mug?".to_owned(),
    });
    for piece in ["The small white mug ", "is on the dining table, "] {
        chat.apply(&Event::ReplyDelta {
            turn: 3,
            text: piece.to_owned(),
        });
    }
    render(chat, "chat_draft");
}

#[test]
fn snapshot_jobs() {
    use nervros_core::job::{Envelope, JobInfo, JobKind, JobState};
    let job = |id: &str, kind, name: &str, state, summary: &str| JobInfo {
        id: id.to_owned(),
        kind,
        name: name.to_owned(),
        envelope: Envelope::new([], 10),
        allows: "may move the base (GoToPlace) and look (FindInView), for at most 10 min"
            .to_owned(),
        started_s: 0.0,
        state,
        summary: summary.to_owned(),
    };
    let mut chat = Chat::default();
    chat.push_user("Find my keys.".to_owned(), true);
    chat.apply(&Event::JobStarted {
        job: job("j1", JobKind::Search, "my keys", JobState::Running, ""),
    });
    for line in [
        "1. O12: keys were seen there 3 min ago",
        "running GoToPlace",
        "could not get to O12: the goal was aborted",
        "2. R4: such things are often in the hallway; the camera has seen 40% of it",
    ] {
        chat.apply(&Event::JobLog {
            id: "j1".to_owned(),
            line: line.to_owned(),
        });
    }
    chat.push_user("Count the chairs in every room.".to_owned(), true);
    let counted = job(
        "j2",
        JobKind::Program,
        "count chairs per room",
        JobState::Running,
        "",
    );
    chat.apply(&Event::JobStarted {
        job: counted.clone(),
    });
    chat.apply(&Event::JobFinished {
        job: JobInfo {
            state: JobState::Done,
            summary: r#"{"bedroom":2,"kitchen":4,"living room":3,"office":1}"#.to_owned(),
            ..counted
        },
    });
    chat.apply(&Event::JobStarted {
        job: job(
            "j4",
            JobKind::Program,
            "Walk to the office and the bedroom to find the trays",
            JobState::Running,
            "",
        ),
    });
    chat.apply(&Event::JobStarted {
        job: job(
            "j3",
            JobKind::Program,
            "walk and look",
            JobState::Running,
            "",
        ),
    });
    chat.apply(&Event::JobFinished {
        job: job(
            "j3",
            JobKind::Program,
            "walk and look",
            JobState::Failed,
            "it failed: Function not found: lenght (line 3, position 12)",
        ),
    });
    render(chat, "chat_jobs");
}

#[test]
fn snapshot_empty_state() {
    render(Chat::default(), "chat_empty");
}

#[test]
fn a_plan_its_call_refused_says_it_did_not_run() {
    let mut chat = Chat::default();
    chat.apply(&Event::ToolStarted {
        turn: 1,
        call: 1,
        tool: "schedule".to_owned(),
        args: serde_json::json!({}),
    });
    chat.apply(&Event::MissionPlanned {
        hash: "a1b2c3d4e5f6".to_owned(),
        intent: "turn left three times".to_owned(),
        steps: Vec::new(),
        worst_case_s: 30.0,
        concerns: Vec::new(),
        by_job: false,
    });
    chat.apply(&Event::ToolFinished {
        turn: 1,
        call: 1,
        tool: "schedule".to_owned(),
        status: Status::Failed,
        message: "the operator asked for 3 times in all".to_owned(),
        data: Arc::default(),
        ms: 5,
    });
    assert_eq!(
        chat.latest_plan().and_then(|p| p.not_run.as_deref()),
        Some("the operator asked for 3 times in all")
    );
}

#[test]
fn a_denied_plan_says_it_did_not_run() {
    let mut chat = doubtful_plan();
    chat.apply(&Event::ApprovalResolved {
        id: 9,
        approved: false,
        not_approved: Some(NotApproved::Denied),
    });
    assert_eq!(
        chat.latest_plan().and_then(|p| p.not_run.as_deref()),
        Some("not approved")
    );
}

#[test]
fn a_message_said_while_working_shows_once_when_it_starts_a_turn() {
    let mut chat = Chat::default();
    chat.apply(&Event::User {
        turn: 1,
        text: "Pause.".to_owned(),
    });
    chat.apply(&Event::Steer {
        turn: 1,
        text: "Resume.".to_owned(),
    });
    chat.apply(&Event::Reply {
        turn: 1,
        text: "Understood.".to_owned(),
        model: "m".to_owned(),
    });
    // Unread by turn 1, it starts turn 2.
    chat.apply(&Event::User {
        turn: 2,
        text: "Resume.".to_owned(),
    });
    let said: Vec<_> = chat
        .items
        .iter()
        .filter_map(|i| match i {
            Item::User { text, .. } => Some(text.as_str()),
            _ => None,
        })
        .collect();
    assert_eq!(said, ["Pause.", "Resume."]);
}

#[test]
fn a_scene_checks_doubt_reads_without_its_fences() {
    let mut chat = Chat::default();
    chat.apply(&Event::MissionPlanned {
        hash: "5be0c1d9f2a4".to_owned(),
        intent: "look for the tray".to_owned(),
        steps: vec![PlannedStep {
            id: "s1".to_owned(),
            skill: "FindInView".to_owned(),
            summary: "FindInView(phrase=tray)".to_owned(),
            ..PlannedStep::default()
        }],
        worst_case_s: 30.0,
        concerns: vec![Concern {
            step: "s1".to_owned(),
            message: nervros_core::tools::from_world("no tray is in view from here"),
            fix: None,
        }],
        by_job: false,
    });
    let mut harness = crate::testkit::harness(egui::vec2(440.0, 800.0), move |ui| {
        chat.show(ui, Duration::from_mins(10), &mut Vec::new());
    });
    harness.run();
    assert!(
        harness
            .query_by_value("no tray is in view from here")
            .is_some()
    );
}

#[test]
fn a_patrol_card_says_patrol() {
    use nervros_core::job::{Envelope, JobInfo, JobKind, JobState};
    let mut chat = Chat::default();
    chat.apply(&Event::JobStarted {
        job: JobInfo {
            id: "j1".to_owned(),
            kind: JobKind::Patrol,
            name: "living_room, bedroom".to_owned(),
            envelope: Envelope::new([], 30),
            allows: String::new(),
            started_s: 0.0,
            state: JobState::Running,
            summary: String::new(),
        },
    });
    let mut harness = crate::testkit::harness(egui::vec2(440.0, 800.0), move |ui| {
        chat.show(ui, Duration::from_mins(10), &mut Vec::new());
    });
    harness.run();
    assert!(
        harness
            .query_by_label("Patrol: living_room, bedroom")
            .is_some()
    );
    assert!(harness.query_by_label("Search").is_none());
}

#[test]
fn arming_first_keeps_the_suggestions() {
    let mut chat = Chat::default();
    chat.apply(&Event::Armed { armed: true });
    let mut harness = crate::testkit::harness(egui::vec2(440.0, 800.0), move |ui| {
        chat.show(ui, Duration::from_mins(10), &mut Vec::new());
    });
    harness.run();
    assert!(harness.query_by_label("What do you see?").is_some());
}

#[test]
fn snapshot_mission() {
    let mut chat = Chat::default();
    chat.apply(&Event::User {
        turn: 1,
        text: "Put the red mug in the basket".to_owned(),
    });
    let step = |id: &str, summary: &str| PlannedStep {
        id: id.to_owned(),
        skill: summary.split('(').next().unwrap_or_default().to_owned(),
        summary: summary.to_owned(),
        timeout_s: 300.0,
        ..PlannedStep::default()
    };
    chat.apply(&Event::MissionPlanned {
        hash: "a91f3c2e77d04b1e".to_owned(),
        intent: "put the red mug in the basket".to_owned(),
        steps: vec![
            step("s1", "GoToPlace(place=kitchen)"),
            step("s2", "PickObject(object_id=O17, phrase=red mug, arm=right)"),
            step(
                "s3",
                "PlaceInto(container_id=O31, phrase=basket, arm=right)",
            ),
        ],
        worst_case_s: 1140.0,
        concerns: Vec::new(),
        by_job: false,
    });
    chat.apply(&Event::ApprovalRequested {
        id: 3,
        tool: "run_mission".to_owned(),
        args: serde_json::json!({"hash": "a91f3c2e"}),
        reason: "`run_mission` acts on the robot".to_owned(),
        can_allow: false,
        always_asks: false,
    });
    chat.apply(&Event::ApprovalResolved {
        id: 3,
        approved: true,
        not_approved: None,
    });
    chat.apply(&Event::MissionStarted {
        id: "m1".to_owned(),
        hash: "a91f3c2e77d04b1e".to_owned(),
    });
    for (step, node, status) in [
        ("s1", "", "running"),
        ("s1", "", "success"),
        ("s2", "", "running"),
        ("s2", "Pick", "running"),
        ("s2", "", "failure"),
    ] {
        chat.apply(&Event::MissionProgress {
            id: "m1".to_owned(),
            step: step.to_owned(),
            node: node.to_owned(),
            path: String::new(),
            status: status.to_owned(),
            elapsed_s: 0.0,
        });
    }
    chat.apply(&Event::StepJudged {
        id: "m1".to_owned(),
        step: "s1".to_owned(),
        judged: Judged {
            work: Work::Done,
            detail: "0.12 m from O17's edge".to_owned(),
            unseen: false,
        },
    });
    chat.apply(&Event::MissionFinished {
        id: "m1".to_owned(),
        outcome: Outcome::Failure,
        failed_step: "s2".to_owned(),
        reason: "the grasp slipped".to_owned(),
        measured: [
            "right hand closed by: 0.02 rad before, 1.18 at its farthest (closed on nothing), 0.03 \
             after (open)",
            "right hand: held nothing before, holds nothing now",
            "red mug O17: at (1.24, 0.80, 0.75) before, there still (last seen 2 s ago in the \
             kitchen, on table O4)",
            "the same step again: may help once, O17 is still where it was",
        ]
        .map(str::to_owned)
        .to_vec(),
        elapsed_s: 94.0,
        outputs: serde_json::Map::new(),
        by_job: false,
        fault: None,
    });
    chat.apply(&Event::Report {
        turn: 2,
        text: "Mission m1 ended: failure after 94 s. Failed at s2: the grasp slipped.".to_owned(),
    });
    render(chat, "chat_mission");
}

#[test]
fn snapshot_questions_with_pictures_amounts_and_an_answer() {
    use nervros_core::asks::{Choice, Question, Why};
    let mut mug = std::io::Cursor::new(Vec::new());
    image::RgbImage::from_pixel(120, 90, image::Rgb([176, 58, 46]))
        .write_to(&mut mug, image::ImageFormat::Jpeg)
        .unwrap();
    let choice = |label: &str, object: &str| Choice {
        label: label.to_owned(),
        object: object.to_owned(),
        picture: (!object.is_empty()).then(|| Arc::new(mug.get_ref().clone())),
    };
    let ask = |id, text: &str, choices: Vec<Choice>, why| Event::Asked {
        id,
        question: Question {
            text: text.to_owned(),
            choices,
            why,
        },
    };
    let mut chat = Chat::default();
    let far = ["0.5 m", "1 m", "2 m"]
        .map(|label| choice(label, ""))
        .to_vec();
    chat.apply(&ask(
        1,
        "How far? (walk straight forward)",
        far.clone(),
        Why::NotSaid,
    ));
    chat.apply(&Event::Answered {
        id: 1,
        answer: Some("1 m".to_owned()),
    });
    let mugs = vec![
        choice("red mug on the dining table in the kitchen (R1)", "O17"),
        choice("red mug on the desk in the office (R2)", "O31"),
    ];
    chat.apply(&ask(2, "Which red mug do you mean?", mugs, Why::SeveralFit));
    chat.apply(&ask(
        3,
        "How far? (walk straight backward)",
        far,
        Why::NotSaid,
    ));
    let ways = [
        "Keep the rule: bring it to another room",
        "Remove the bedroom rule for this mug and then bring it to the bedroom as you asked",
        "Only this once",
    ];
    chat.apply(&ask(
        4,
        "You asked never to carry the red mug into the bedroom. How to go on?",
        ways.map(|label| choice(label, "")).to_vec(),
        Why::Model,
    ));
    render(chat, "chat_questions");
}

#[test]
fn snapshot_plan_with_records_and_a_preview_warning() {
    use nervros_core::mission::ledger::Track;
    use nervros_core::mission::{HandReach, Reached};
    let mut chat = Chat::default();
    chat.apply(&Event::User {
        turn: 1,
        text: "Bring the small white mug to the tray".to_owned(),
    });
    let step = |id: &str, summary: &str, track: Option<Track>| PlannedStep {
        id: id.to_owned(),
        skill: summary.split('(').next().unwrap_or_default().to_owned(),
        summary: summary.to_owned(),
        timeout_s: 300.0,
        track,
        ..PlannedStep::default()
    };
    let track = |succeeded, runs, typical_s, last: Option<&str>| Track {
        runs,
        succeeded,
        typical_s,
        last_failure: last.map(str::to_owned),
    };
    chat.apply(&Event::MissionPlanned {
        hash: "7c01d2aa9e3b".to_owned(),
        intent: "bring the mug to the tray".to_owned(),
        steps: vec![
            step(
                "s1",
                "GoToPlace(place=dining_table_side)",
                Some(track(8, 8, Some(21.0), None)),
            ),
            PlannedStep {
                reach: Some(HandReach {
                    how: Reached::Well,
                    said: "the left hand gets to mug mug_4 from where s1 ends".to_owned(),
                }),
                ..step(
                    "s2",
                    "PickObject(object_id=mug_4, arm=left)",
                    Some(track(
                        1,
                        3,
                        Some(44.0),
                        Some("nothing called mug_4 on /objects"),
                    )),
                )
            },
            step("s3", "GoToPlace(place=office_desk_tray)", None),
            PlannedStep {
                reach: Some(HandReach {
                    how: Reached::Barely,
                    said:
                        "the left hand only just gets to tray O261 from where s3 ends: it stands \
                           0.31 m in from the edge of the desk on that side"
                            .to_owned(),
                }),
                ..step("s4", "PlaceInto(container_id=tray_1, arm=left)", None)
            },
        ],
        worst_case_s: 1500.0,
        concerns: Vec::new(),
        by_job: false,
    });
    let preview = |id: &str, note: &str| PreviewStep {
        joints: std::collections::BTreeMap::new(),
        id: id.to_owned(),
        goal: None,
        path: Vec::new(),
        note: note.to_owned(),
    };
    chat.apply(&Event::MissionPreview {
        hash: "7c01d2aa9e3b".to_owned(),
        steps: vec![
            preview("s1", "goes there along Nav2's path"),
            preview("s2", "closes in on what it sees; ends within reach of it"),
            preview("s3", "no path: the goal is inside an obstacle"),
        ],
    });
    chat.apply(&Event::ApprovalRequested {
        id: 4,
        tool: "run_mission".to_owned(),
        args: serde_json::json!({"hash": "7c01d2aa9e3b"}),
        reason: "`run_mission` acts on the robot".to_owned(),
        can_allow: false,
        always_asks: false,
    });
    render(chat, "chat_plan_records");
}

#[test]
fn snapshot_plan_with_native_steps() {
    let mut chat = Chat::default();
    chat.apply(&Event::User {
        turn: 1,
        text: "Walk through the hallway to the kitchen, pick up the mug and lift it a little"
            .to_owned(),
    });
    let step = |id: &str, summary: &str, native: &str| PlannedStep {
        id: id.to_owned(),
        skill: summary.split('(').next().unwrap_or_default().to_owned(),
        summary: summary.to_owned(),
        timeout_s: 240.0,
        native: native.to_owned(),
        ..PlannedStep::default()
    };
    chat.apply(&Event::MissionPlanned {
        hash: "5e2b90c1d4a7".to_owned(),
        intent: "walk to the kitchen, pick up the mug and lift it".to_owned(),
        steps: vec![
            step("s1", "WalkRoute(places=hallway, kitchen)", "Nav2"),
            step("s2", "PickObject(object_id=O17, arm=right)", ""),
            step(
                "s3",
                "HandLine(arm=right_arm, direction=up, distance_m=0.1)",
                "MoveIt",
            ),
            step("s4", "Wait(seconds=10)", "Nav2"),
        ],
        worst_case_s: 1380.0,
        concerns: Vec::new(),
        by_job: false,
    });
    chat.apply(&Event::ApprovalRequested {
        id: 5,
        tool: "run_mission".to_owned(),
        args: serde_json::json!({"hash": "5e2b90c1d4a7"}),
        reason: "`run_mission` acts on the robot".to_owned(),
        can_allow: false,
        always_asks: false,
    });
    render(chat, "chat_plan_native");
}

#[test]
fn snapshot_error_and_image() {
    let mut chat = Chat::default();
    chat.apply(&Event::User {
        turn: 2,
        text: "Look again".to_owned(),
    });
    let mut jpeg = Vec::new();
    let img = image::RgbImage::from_pixel(96, 54, image::Rgb([60, 90, 140]));
    image::codecs::jpeg::JpegEncoder::new(&mut jpeg)
        .encode_image(&img)
        .unwrap();
    chat.apply(&Event::Snapshot {
        id: "S3".to_owned(),
        jpeg: Arc::new(jpeg),
        width: 96,
        height: 54,
        marks: vec!["red mug".to_owned(), "fruit bowl".to_owned()],
        stamp_s: 0.0,
    });
    chat.apply(&Event::Notice {
        text: "The robot is running mission m7, at s2_GoToPlace, started before this session. \
               It carries on unwatched until it ends; Stop ends it now."
            .to_owned(),
    });
    chat.apply(&Event::Error {
        turn: 2,
        text: "every model failed: qwen3.5-9b-local: connection refused, and \
               qwen3.8-27b-or: the free tier's daily quota is spent"
            .to_owned(),
    });
    render(chat, "chat_error_image");
}

#[test]
#[expect(
    clippy::too_many_lines,
    reason = "a review's events in order, then the frame"
)]
fn snapshot_review() {
    use nervros_core::review::rules::{ImageSet, Pass};
    use nervros_core::review::store::{ReviewEvent, StepState};
    let review = |event: ReviewEvent| Event::Review {
        event: Box::new(event),
    };
    let step = |object: &str, n, pass, band: Option<&str>, set, state, lines: &[&str]| {
        review(ReviewEvent::Step {
            object: object.to_owned(),
            n,
            pass,
            band: band.map(str::to_owned),
            set,
            model: Some("gemini-3.5-flash-lite".to_owned()),
            images: Vec::new(),
            state,
            lines: lines.iter().map(|l| (*l).to_owned()).collect(),
        })
    };
    let mut chat = Chat::default();
    let run = std::path::PathBuf::from("/no/such/run");
    for object in ["L2", "L5"] {
        chat.apply(&review(ReviewEvent::Started {
            object: object.to_owned(),
            run: run.clone(),
        }));
    }
    for event in [
        step(
            "L2",
            1,
            Pass::Overview,
            None,
            ImageSet::A,
            StepState::Done,
            &["type: stehleiter"],
        ),
        step(
            "L2",
            2,
            Pass::Screening,
            Some("bottom"),
            ImageSet::A,
            StepState::Done,
            &["feet: defect (high) the left rear foot has no cap and no pad"],
        ),
        step(
            "L2",
            3,
            Pass::Screening,
            Some("bottom"),
            ImageSet::B,
            StepState::Done,
            &["feet: defect (high) one rear foot is missing"],
        ),
        step(
            "L5",
            1,
            Pass::Overview,
            None,
            ImageSet::A,
            StepState::Running,
            &[],
        ),
    ] {
        chat.apply(&event);
    }
    let criterion = |item: &str, state: &str, reason: &str| {
        serde_json::json!({"item": item, "state": state, "confidence": 1.0, "evidence": [],
                           "models": [], "reason": reason})
    };
    let outcome = serde_json::from_value(serde_json::json!({
        "verdict": "FAIL", "final": "FAIL", "decided_by": null, "agreed_type": "stehleiter",
        "criteria": [criterion("feet", "DEFECT", "the left rear foot has no cap and no pad")],
        "label_present": criterion("label_present", "OK", "apriltag 8 read"),
        "label_in_date": criterion("label_in_date", "OK", "due 2026-11-30"),
        "reasons": ["Feet: the left rear foot has no cap and no pad"],
        "unmet": [],
    }))
    .unwrap();
    chat.apply(&review(ReviewEvent::Verdict {
        object: "L2".to_owned(),
        outcome: Box::new(outcome),
    }));
    chat.apply(&review(ReviewEvent::Finished {
        object: "L2".to_owned(),
        calls: 3,
        usd: 0.0,
        seconds: 74.0,
    }));
    assert_eq!(
        chat.items
            .iter()
            .filter(|i| matches!(i, Item::Review(_)))
            .count(),
        2,
        "one card per object"
    );
    // The running card's spinner repaints every frame: a fixed number of frames, not `run`.
    let mut harness = crate::testkit::harness(egui::vec2(440.0, 800.0), move |ui| {
        Frame::new()
            .fill(theme::pan())
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                chat.show(ui, Duration::from_mins(10), &mut Vec::new());
            });
    });
    harness.run_steps(4);
    harness.fit_contents();
    compare(&mut harness, "chat_review", &SnapshotOptions::new());
}
