use std::path::Path;
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use async_trait::async_trait;
use nervros_ros::fake::{FakeRobot, ScriptedRun};
use nervros_ros::{GoalResult, GoalStatus, RobotPort};
use serde_json::{Value, json};

use super::execution::step_of;
use super::ledger::{Ledger, MissionRecord, StepRecord};
use super::plan::{Author as By, PlannedStep};
use super::sanity::Critic;
use super::{advice, history, *};
use crate::guard::{Decision, Guard, Policy};
use crate::lock;
use crate::mission::catalog::tests::CATALOG;
use crate::places::Places;
use crate::profile::Profile;
use crate::session::{Command, Event, SessionHandle};
use crate::tools::{Risk, Status, ToolOutcome, ToolSpec};

fn profile() -> Profile {
    profile_with("")
}

/// The test profile with `mission` lines added to its `[mission]` section.
fn profile_with(mission: &str) -> Profile {
    let text = r#"
        [robot]
        name = "t"
        [world]
        objects = { topic = "/objects", type = "canopy_msgs/msg/WorldObjectArray" }
        history = "/x/history"
        [mission]
        execute = "/x/execute"
        validate = "/x/validate"
        catalog = "/x/catalog"
        stop = "/x/stop"
        state = "/x/state"
        max_replans = 1
        checks = { turn = { skill = "TurnInPlace", degrees = "degrees" }, arm = "arm" }
        MISSION_EXTRA
        [[place]]
        name = "dock"
        pose = { x = 1.0, y = 2.0 }
        [models]
        file = "m.toml"
    "#;
    Profile::from_toml(
        &text.replace("MISSION_EXTRA", mission),
        Path::new("nervros.toml"),
    )
    .unwrap()
}

fn robot(run: ScriptedRun) -> FakeRobot {
    let run = Arc::new(Mutex::new(Some(run)));
    FakeRobot::new()
        .with_service("/x/catalog", |_| Ok(json!({"catalog_json": CATALOG})))
        .with_service("/x/validate", |req| {
            let xml = req["tree_xml"].as_str().unwrap_or_default();
            Ok(json!({"ok": !xml.contains("Parallel"), "diagnostics_json": "[]", "worst_case_duration_s": 0.0}))
        })
        .with_action("/x/execute", move |_| lock(&run).take().unwrap_or_default())
        .with_topic(
            "/objects",
            json!({"objects": [
                {"id": "O17", "label": "red mug", "state": 0,
                 "pose": {"position": {"x": 1.0, "y": 2.0}}, "size": {"x": 0.1, "y": 0.1}},
                {"id": "O18", "label": "blue cup", "state": 0,
                 "pose": {"position": {"x": 1.1, "y": 2.0}}, "size": {"x": 0.1, "y": 0.1}}]}),
        )
        .with_topic("/x/state", json!({"holding_left": "", "holding_right": "O17"}))
        .with_transform(
            "map",
            "base_footprint",
            nervros_ros::Transform {
                translation: [1.1, 2.0, 0.0],
                ..nervros_ros::Transform::IDENTITY
            },
        )
}

fn steps() -> Value {
    json!({"intent": "fetch the mug", "goal": ["at(dock)", "holding(right, O17)"], "steps": [
        {"skill": "GoToPlace", "args": [{"name": "place", "value": "dock"}]},
        {"skill": "PickObject", "args": {"object_id": "O18", "phrase": "blue cup", "arm": "left"}}
    ]})
}

/// Waits up to five seconds for `ready`.
async fn eventually(mut ready: impl FnMut() -> bool) {
    let wait = async {
        while !ready() {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    };
    tokio::time::timeout(Duration::from_secs(5), wait)
        .await
        .expect("it never happened");
}

/// The world model stamps with the robot's clock, which a simulator starts at zero.
#[tokio::test]
async fn under_simulated_time_what_changed_is_as_old_as_the_simulator_says() {
    let simulated_s = 500.0;
    let asked = Arc::new(Mutex::new(Vec::new()));
    let since = Arc::clone(&asked);
    let robot = robot(ScriptedRun::default())
        .with_clock_behind(crate::now_s() - simulated_s)
        .with_service("/x/history", move |request| {
            lock(&since).push(request["since"]["sec"].as_f64().unwrap_or(-1.0));
            Ok(
                json!({"events": [{"id": "O18", "label": "blue cup", "kind": "moved",
                "stamp": {"sec": 380, "nanosec": 0}, "room_id": "", "other_id": "", "detail": ""}]}),
            )
        });
    let missions =
        Missions::new(&profile(), Places::new(&profile(), None), Arc::new(robot)).unwrap();
    let told = missions.object_story("blue cup").await;
    assert_eq!(told.len(), 1);
    assert!(told[0].contains("2 min ago"), "{told:?}");
    let now_s = missions.observe().await.now_s;
    assert!((now_s - simulated_s).abs() < 5.0, "{now_s}");
    let changed = missions.changes_since(simulated_s - 300.0).await.unwrap();
    assert!(changed[0].contains("2 min ago"), "{changed:?}");
    assert_eq!(*lock(&asked), [0.0, 200.0]);
}

#[tokio::test]
async fn a_mission_is_kept_recalled_saved_by_name_and_run_again_and_gaps_are_logged() {
    let run = || ScriptedRun {
        result: Ok(GoalResult {
            status: GoalStatus::Succeeded,
            result: json!({"outcome": 0, "failed_step_id": "", "failure_reason": ""}),
        }),
        step: Duration::from_millis(300),
        ..ScriptedRun::default()
    };
    let robot: Arc<dyn RobotPort> = Arc::new(robot(run()));
    let ledger = Ledger::in_memory().unwrap();
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .with_ledger(Arc::clone(&ledger));
    let (tx, _commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events.clone()));
    let _ = events.send(Event::User {
        turn: 1,
        text: "fetch me the mug from the dock".to_owned(),
    });
    eventually(|| missions.request().contains("mug")).await;

    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    assert_eq!(
        missions.run(&json!({"hash": hash})).await.status,
        Status::Accepted
    );
    // Said while it runs: the mission is still kept under what started it.
    let _ = events.send(Event::User {
        turn: 2,
        text: "is it done yet?".to_owned(),
    });
    eventually(|| missions.request().contains("done yet")).await;
    let ended = || {
        ledger
            .recent(1)
            .is_ok_and(|r| r.first().is_some_and(|m| m.outcome != "running"))
    };
    eventually(ended).await;
    let kept = &ledger.recent(1).unwrap()[0];
    assert_eq!(
        (kept.outcome.as_str(), kept.request.as_str()),
        ("success", "fetch me the mug from the dock")
    );

    let [plans, gap] = history::tools(&missions);
    let proven = plans
        .call(json!({"action": "find", "request": "bring the mug"}))
        .await;
    assert!(
        proven.data["worked"][0]
            .as_str()
            .unwrap()
            .contains("GoToPlace(place=dock)"),
        "{}",
        proven.data
    );

    let saved = plans
        .call(json!({"action": "save", "name": "mug run", "hash": hash}))
        .await;
    assert_eq!(saved.status, Status::Succeeded, "{}", saved.message);
    let again = missions
        .plan(json!({"template": "mug run"}), By::Model)
        .await;
    assert_eq!(again.status, Status::Succeeded, "{}", again.message);
    assert_eq!(
        again.data["hash"],
        json!(hash),
        "the same plan, checked again"
    );

    gap.call(json!({"missing": "no skill puts a mug on a sofa", "nearest": "PlaceInto"}))
        .await;
    eventually(|| ledger.gaps(1).is_ok_and(|g| !g.is_empty())).await;
    assert_eq!(ledger.gaps(1).unwrap()[0].nearest, "PlaceInto");
}

/// Which taught skills the robot was told to forget after `PickObject`, taught and kept, failed again
/// and again, by an agent that may teach or one that may not.
async fn forgotten_after_failures(may_teach: bool) -> Vec<Value> {
    let taught = CATALOG.replacen(
        r#""name": "PickObject","#,
        r#""name": "PickObject", "learned": "kept","#,
        1,
    );
    assert_ne!(taught, CATALOG);
    let fake = Arc::new(
        robot(ended(1, "s2", "no way there"))
            .with_service("/x/catalog", move |_| Ok(json!({"catalog_json": taught})))
            .with_service("/x/define", |_| Ok(json!({"ok": true})))
            .with_service("/x/forget", |_| Ok(json!({"ok": true}))),
    );
    let profile = profile_with("define_skill = \"/x/define\"\nforget_skill = \"/x/forget\"");
    let ledger = Ledger::in_memory().unwrap();
    let now = crate::now_s();
    for run in 0..4u8 {
        let ago = 600.0 - 60.0 * f64::from(run);
        let failed = MissionRecord {
            id: format!("m{run}"),
            started: now - ago,
            ended: now - ago + 10.0,
            outcome: "failure".to_owned(),
            failed_step: "s1".to_owned(),
            steps: vec![StepRecord {
                id: "s1".to_owned(),
                skill: "PickObject".to_owned(),
                outcome: "failure".to_owned(),
                ..StepRecord::default()
            }],
            ..MissionRecord::default()
        };
        ledger.record(&failed).unwrap();
    }
    let port: Arc<dyn RobotPort> = Arc::clone(&fake) as Arc<dyn RobotPort>;
    let missions = Missions::new(&profile, Places::new(&profile, None), port)
        .unwrap()
        .with_ledger(Arc::clone(&ledger));
    if !may_teach {
        missions.leave_taught_alone();
    }
    let hash = missions.plan(steps(), By::Model).await.data["hash"].clone();
    let started = missions.run(&json!({"hash": hash})).await;
    assert_eq!(started.status, Status::Accepted, "{}", started.message);
    let over = || {
        let last = ledger.recent(1).unwrap_or_default();
        last.first()
            .is_some_and(|m| !m.hash.is_empty() && m.outcome == "failure")
    };
    eventually(over).await;
    // The skills are settled right after the mission is written down.
    tokio::time::sleep(Duration::from_millis(200)).await;
    let calls = fake.calls();
    let forgotten = calls.into_iter().filter(|(name, _)| name == "/x/forget");
    forgotten
        .map(|(_, request)| request["name"].clone())
        .collect()
}

#[tokio::test]
async fn a_taught_skill_that_keeps_failing_is_forgotten_but_never_in_a_trial() {
    assert_eq!(forgotten_after_failures(true).await, [json!("PickObject")]);
    assert!(forgotten_after_failures(false).await.is_empty());
}

#[tokio::test]
async fn the_robots_own_missions_say_where_it_took_a_thing() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let ledger = Ledger::in_memory().unwrap();
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .with_ledger(Arc::clone(&ledger));
    let step = |id: &str, skill: &str, args: Value| StepRecord {
        id: id.to_owned(),
        skill: skill.to_owned(),
        args,
        outcome: "success".to_owned(),
        ..StepRecord::default()
    };
    let now = crate::now_s();
    let kept = |id: &str, outcome: &str, ago: f64| MissionRecord {
        id: id.to_owned(),
        intent: "bring the mug to the tray".to_owned(),
        started: now - ago,
        ended: now - ago + 60.0,
        outcome: outcome.to_owned(),
        steps: vec![
            step("s1", "GoToPlace", json!({"place": "table"})),
            step("s2", "PickObject", json!({"object_id": "mug_4"})),
            step("s3", "PlaceInto", json!({"container_id": "tray_1"})),
        ],
        ..MissionRecord::default()
    };
    ledger.record(&kept("m1", "success", 600.0)).unwrap();
    ledger.record(&kept("m2", "failure", 60.0)).unwrap();
    assert_eq!(
        history::moves_of(&missions, "MUG_4").await,
        [
            "10 min ago: bring the mug to the tray (success): PickObject(object_id=mug_4), \
          PlaceInto(container_id=tray_1)"
        ]
    );
    assert!(history::moves_of(&missions, "mug_5").await.is_empty());
}

fn ended(outcome: u64, step: &str, reason: &str) -> ScriptedRun {
    ScriptedRun {
        result: Ok(GoalResult {
            status: GoalStatus::Succeeded,
            result: json!({"outcome": outcome, "failed_step_id": step, "failure_reason": reason}),
        }),
        ..ScriptedRun::default()
    }
}

async fn report_from(commands: &mut tokio::sync::mpsc::UnboundedReceiver<Command>) -> String {
    match tokio::time::timeout(Duration::from_mins(1), commands.recv()).await {
        Ok(Some(Command::Report(text))) => text,
        other => panic!("no report: {other:?}"),
    }
}

#[tokio::test]
async fn a_plan_made_before_the_robot_changed_its_skills_does_not_run() {
    let fetches = Arc::new(std::sync::atomic::AtomicU32::new(0));
    let n = Arc::clone(&fetches);
    let changed = CATALOG.replace("a1b2c3d4e5f6", "f6e5d4c3b2a1");
    let fake = robot(ended(0, "", "")).with_service("/x/catalog", move |_| {
        let first = n.fetch_add(1, Ordering::SeqCst) == 0;
        Ok(json!({"catalog_json": if first { CATALOG } else { changed.as_str() }}))
    });
    let robot: Arc<dyn RobotPort> = Arc::new(fake);
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    let refused = missions.run(&json!({"hash": hash})).await;
    assert_eq!(refused.status, Status::Failed, "{}", refused.message);
    assert!(
        refused.message.contains("skills changed"),
        "{}",
        refused.message
    );
}

#[tokio::test]
async fn a_restarted_executor_has_its_catalog_read_again() {
    let fetches = Arc::new(std::sync::atomic::AtomicU32::new(0));
    let n = Arc::clone(&fetches);
    let fake = Arc::new(
        robot(ended(0, "", ""))
            .with_topic("/x/state", json!({"boot_id": "a"}))
            .with_service("/x/catalog", move |_| {
                n.fetch_add(1, Ordering::SeqCst);
                Ok(json!({"catalog_json": CATALOG}))
            }),
    );
    let robot: Arc<dyn RobotPort> = Arc::clone(&fake) as Arc<dyn RobotPort>;
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    missions.catalog().await.unwrap();
    missions.catalog().await.unwrap();
    assert_eq!(
        fetches.load(Ordering::SeqCst),
        1,
        "kept while the executor runs"
    );
    fake.set_topic("/x/state", json!({"boot_id": "b"}));
    missions.catalog().await.unwrap();
    assert_eq!(
        fetches.load(Ordering::SeqCst),
        2,
        "read again after a restart"
    );
}

#[tokio::test]
async fn two_launches_at_once_start_one_mission() {
    let robot: Arc<dyn RobotPort> =
        Arc::new(robot(ended(0, "", "")).with_latency(Duration::from_millis(200)));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    let args = json!({"hash": hash});
    let (a, b) = tokio::join!(missions.run(&args), missions.run(&args));
    let started = [a.status, b.status]
        .iter()
        .filter(|s| **s == Status::Accepted)
        .count();
    assert_eq!(started, 1, "{} / {}", a.message, b.message);
}

#[tokio::test]
async fn a_mission_and_another_act_never_overlap() {
    let slow = ScriptedRun {
        step: Duration::from_millis(300),
        ..ended(0, "", "")
    };
    let robot: Arc<dyn RobotPort> = Arc::new(robot(slow));
    let guard = Arc::new(crate::guard::Guard::new(crate::guard::Policy::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .with_guard(Arc::clone(&guard));
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    let held = guard.lock(&[crate::tools::Resource::Base]).unwrap();
    let busy = missions.run(&json!({"hash": hash})).await;
    assert_eq!(
        busy.status,
        Status::Failed,
        "an act holds the base: {}",
        busy.message
    );
    assert!(!missions.busy(), "the slot is free again");
    drop(held);
    assert_eq!(
        missions.run(&json!({"hash": hash})).await.status,
        Status::Accepted
    );
    assert!(
        guard.lock(&[crate::tools::Resource::RightArm]).is_err(),
        "the mission holds it"
    );
    eventually(|| !missions.busy()).await;
    assert!(
        guard.lock(&crate::tools::Resource::ALL).is_ok(),
        "released at its end"
    );
}

#[tokio::test(start_paused = true)]
async fn a_mission_the_executor_no_longer_runs_is_given_up() {
    let forever = ScriptedRun {
        step: Duration::from_hours(1),
        ..ended(0, "", "")
    };
    let robot: Arc<dyn RobotPort> = Arc::new(
        robot(forever).with_topic("/x/state", json!({"mission_id": "", "holding_right": ""})),
    );
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    assert_eq!(
        missions.run(&json!({"hash": hash})).await.status,
        Status::Accepted
    );
    let text = report_from(&mut commands).await;
    assert!(text.contains("ended: error"), "{text}");
    assert!(!missions.busy(), "the slot is free for the next mission");
}

#[tokio::test]
async fn a_stopped_mission_is_reported_as_stopped_and_an_operator_may_run_it_again() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ended(2, "s1", "stopped: operator")));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    assert_eq!(
        missions.run(&json!({"hash": hash})).await.status,
        Status::Accepted
    );
    let text = report_from(&mut commands).await;
    assert!(text.contains("It was stopped during s1"), "{text}");
    assert!(!text.contains("Find out why"), "{text}");
    assert_eq!(lock(&missions.run_failures).len(), 0, "not a failure");
    let model = missions.run(&json!({"hash": hash})).await;
    assert_eq!(
        model.status,
        Status::Refused,
        "the model does not repeat it on its own"
    );
    let operator = missions.run(&json!({"hash": hash, "by": "operator"})).await;
    assert_eq!(operator.status, Status::Accepted, "{}", operator.message);
}

#[tokio::test]
async fn a_run_by_a_hash_that_cannot_run_is_refused_before_anyone_is_asked() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let [run] = missions.tools();
    for args in [json!({}), json!({"hash": "0123456789abcdef"})] {
        assert!(
            matches!(run.assess(&args).await, Some(Err(out)) if out.status == Status::Refused),
            "{args}"
        );
    }
}

#[tokio::test]
async fn a_plan_runs_and_reports_with_goal_checks() {
    let run = ScriptedRun {
        feedback: vec![json!({"elapsed_s": 1.0, "events": [
            {"name": "s1_GoToPlace", "path": "Mission/s1_GoToPlace", "status": 1},
            {"name": "NavigateToPose", "path": "s1_GoToPlace/NavigateToPose", "status": 1},
            {"name": "s1_GoToPlace", "path": "s1_GoToPlace", "status": 2},
            {"name": "s1_GoToPlace", "path": "s1_GoToPlace", "status": 0},
            {"name": "s2_PickObject", "path": "Mission/s2_PickObject", "status": 1},
            {"name": "s2_PickObject", "path": "Mission/s2_PickObject", "status": 3}]})],
        result: Ok(GoalResult {
            status: GoalStatus::Succeeded,
            result: json!({"outcome": 0, "failed_step_id": "", "failure_reason": "",
                           "outputs_json": r#"{"s1_target_id": "O17", "s2_object_id": "mug_4"}"#}),
        }),
        ..ScriptedRun::default()
    };
    let robot: Arc<dyn RobotPort> = Arc::new(robot(run));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, mut rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));

    let planned = missions.plan(steps(), By::Model).await;
    assert_eq!(planned.status, Status::Succeeded, "{}", planned.message);
    let hash = planned.data["hash"].as_str().unwrap().to_owned();
    let started = missions.run(&json!({"hash": &hash[..10]})).await;
    assert_eq!(started.status, Status::Accepted, "{}", started.message);

    let report = tokio::time::timeout(Duration::from_secs(5), commands.recv())
        .await
        .unwrap()
        .unwrap();
    let Command::Report(text) = report else {
        panic!("not a report")
    };
    assert!(text.contains("ended: success"), "{text}");
    assert!(
        text.contains("went on past steps that failed: s2 PickObject"),
        "an optional step's failure is said: {text}"
    );
    assert!(
        text.contains("Its steps found: s1_target_id = <world>O17</world>."),
        "and what it wrote before it failed is no find: {text}"
    );
    // The checks come from the steps, not the model's goal list: the pick moves the base, so
    // no at(dock), and the fake's hands never change.
    assert!(
        text.contains("holding(right, O17) holds")
            && text.contains("holding(left, O18) DOES NOT hold")
            && !text.contains("at(dock)"),
        "{text}"
    );
    // Unchanged, the same plan is not run again on the model's own.
    let again = missions.run(&json!({"hash": hash})).await;
    assert_eq!(again.status, Status::Refused);
    assert!(
        again.message.contains("just ran and succeeded"),
        "{}",
        again.message
    );
    let mut seen = Vec::new();
    while let Ok(e) = rx.try_recv() {
        seen.push(e);
    }
    assert!(seen.iter().any(|e| matches!(e, Event::MissionProgress { step, node, .. } if step == "s1" && node == "NavigateToPose")));
    let last = seen.iter().rev().find_map(|e| match e {
        Event::MissionProgress {
            step, node, status, ..
        } if node.is_empty() && step == "s1" => Some(status.as_str()),
        _ => None,
    });
    assert_eq!(last, Some("success"), "the reset to idle is not reported");
    assert!(seen.iter().any(|e| matches!(
        e,
        Event::MissionFinished {
            outcome: Outcome::Success,
            ..
        }
    )));
}

/// One feedback message with an event for each of `events`: a node's name and status.
fn transitions(events: &[(&str, u8)]) -> Value {
    let events: Vec<Value> = events
        .iter()
        .map(|(name, status)| json!({"name": name, "path": name, "status": status}))
        .collect();
    json!({"elapsed_s": 1.0, "events": events, "outputs_json": "{}"})
}

/// Plans [`steps`] and, once `then` has changed the robot, runs them on its executor, which waits
/// at checkpoints: the report, the verdicts told on the way, and the missions.
async fn judged(
    robot: FakeRobot,
    then: impl FnOnce(&FakeRobot),
) -> (String, Vec<(String, check::Work, String)>, Arc<Missions>) {
    let profile = profile_with("checkpoint = \"/x/checkpoint\"");
    let robot = Arc::new(robot.with_checkpoints("/x/checkpoint"));
    let port = Arc::clone(&robot) as Arc<dyn RobotPort>;
    let missions = Missions::new(&profile, Places::new(&profile, None), port).unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, mut rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let planned = missions.plan(steps(), By::Model).await;
    assert_eq!(planned.status, Status::Succeeded, "{}", planned.message);
    then(&robot);
    let started = missions.run(&json!({"hash": planned.data["hash"]})).await;
    assert_eq!(started.status, Status::Accepted, "{}", started.message);
    let report = report_from(&mut commands).await;
    let mut verdicts = Vec::new();
    while let Ok(event) = rx.try_recv() {
        if let Event::StepJudged { step, judged, .. } = event {
            verdicts.push((step, judged.work, judged.detail));
        }
    }
    (report, verdicts, missions)
}

/// The executor's word on [`steps`], both of which it calls a success, with their checkpoints.
fn both_succeed() -> ScriptedRun {
    ScriptedRun {
        feedback: vec![
            transitions(&[("s1_GoToPlace", 1)]),
            transitions(&[("s1_GoToPlace", 2), ("check_s1", 1)]),
            transitions(&[("check_s1", 2), ("s2_PickObject", 1)]),
            transitions(&[("s2_PickObject", 2), ("check_s2", 1)]),
        ],
        result: Ok(GoalResult {
            status: GoalStatus::Succeeded,
            result: json!({"outcome": 0, "failed_step_id": "", "failure_reason": ""}),
        }),
        ..ScriptedRun::default()
    }
}

#[tokio::test]
async fn a_step_whose_work_does_not_hold_ends_the_mission_though_its_skill_succeeded() {
    let (report, verdicts, missions) = judged(robot(both_succeed()), |_| {}).await;
    let [(first, done, _), (second, not_done, why)] = verdicts.as_slice() else {
        panic!("{verdicts:?}")
    };
    assert_eq!((first.as_str(), *done), ("s1", check::Work::Done));
    assert_eq!((second.as_str(), *not_done), ("s2", check::Work::NotDone));
    assert!(why.contains("left hand holds nothing"), "{why}");
    assert!(
        report.contains("Failed at s2 PickObject")
            && report.contains("it reported success, but the left hand holds nothing"),
        "{report}"
    );
    assert_eq!(lock(&missions.run_failures).len(), 1);
}

#[tokio::test]
async fn work_nobody_can_check_goes_on_and_is_never_called_done() {
    let (report, verdicts, _) = judged(robot(both_succeed()), |robot| {
        let state = json!({"holding_left": "", "holding_right": "O17",
                           "message": "left hand unknown"});
        robot.set_topic("/x/state", state);
    })
    .await;
    assert_eq!(verdicts[1].1, check::Work::Unknown, "{verdicts:?}");
    assert!(
        report.contains("ended: success") && report.contains("Nobody could check the work of s2"),
        "{report}"
    );
}

/// The report of [`steps`] whose pick fails with `code`, on a robot that measures its left hand;
/// `meanwhile` changes the robot as the pick runs.
async fn failed_pick(code: &str, meanwhile: impl FnOnce(&FakeRobot)) -> (String, Vec<String>) {
    let run = ScriptedRun {
        feedback: vec![
            transitions(&[("s1_GoToPlace", 1)]),
            transitions(&[("s1_GoToPlace", 2), ("s2_PickObject", 1)]),
            transitions(&[("s2_PickObject", 3)]),
        ],
        result: Ok(GoalResult {
            status: GoalStatus::Aborted,
            result: json!({"outcome": 1, "failed_step_id": "s2", "failure_code": code,
                           "failure_reason": "closed on nothing"}),
        }),
        // Longer than two readings of the hand.
        step: Duration::from_millis(500),
        ..ScriptedRun::default()
    };
    let hand = |closed: f64| json!({"name": ["left_index"], "position": [closed]});
    let profile = profile_with(
        r#"
        [[mission.signal]]
        name = "left hand closed by"
        topic = "/joint_states"
        type = "sensor_msgs/msg/JointState"
        fields = ["position[left_index]"]
        unit = "rad"
        about = "left"
        means = [{ from = 1.1, says = "closed on nothing" }]
        "#,
    );
    let robot = Arc::new(robot(run).with_topic("/joint_states", hand(0.1)));
    let port = Arc::clone(&robot) as Arc<dyn RobotPort>;
    let missions = Missions::new(&profile, Places::new(&profile, None), port).unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, mut rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let planned = missions.plan(steps(), By::Model).await;
    let started = missions.run(&json!({"hash": planned.data["hash"]})).await;
    assert_eq!(started.status, Status::Accepted, "{}", started.message);
    // The pick begins at 1 s, with a reading of the hand no older than another robot's would be:
    // it closes, and opens again before the pick ends.
    tokio::time::sleep(Duration::from_millis(850)).await;
    robot.set_topic("/joint_states", hand(0.1));
    tokio::time::sleep(Duration::from_millis(300)).await;
    robot.set_topic("/joint_states", hand(1.2));
    meanwhile(&robot);
    tokio::time::sleep(Duration::from_millis(250)).await;
    robot.set_topic("/joint_states", hand(0.1));
    let report = report_from(&mut commands).await;
    let mut measured = Vec::new();
    while let Ok(event) = rx.try_recv() {
        if let Event::MissionFinished { measured: m, .. } = event {
            measured = m;
        }
    }
    (report, measured)
}

#[tokio::test]
async fn a_failed_step_is_reported_with_what_was_measured_over_it() {
    let (report, measured) = failed_pick("", |_| {}).await;
    assert_eq!(
        measured,
        [
            "left hand closed by: 0.10 rad before, 1.20 at its farthest (closed on nothing), 0.10 \
             after",
            "left hand: held nothing before, holds nothing now",
            "right hand: held O17 before, holds O17 now",
            "blue cup O18: at (1.10, 2.00, 0.00) before, there still (last seen)",
            "the robot: 0.0 m from O18",
            "the same step again: may help once, O18 is still where it was",
        ]
    );
    assert!(
        report.contains("\nMeasured over s2:\n- left hand closed by: 0.10 rad before"),
        "{report}"
    );
}

#[tokio::test]
async fn whether_the_same_step_again_may_help_goes_by_what_was_measured() {
    let (_, unreachable) = failed_pick("moveit:-31", |_| {}).await;
    assert_eq!(unreachable[0], "error code: moveit:-31");
    let last = unreachable.last().unwrap();
    assert!(
        last.contains("again: no, the arm cannot reach it"),
        "{last}"
    );
    let (_, moved) = failed_pick("", |robot| {
        let objects = json!({"objects": [{"id": "O18", "label": "blue cup", "state": 0,
            "pose": {"position": {"x": 3.1, "y": 2.0}}, "size": {"x": 0.1, "y": 0.1}}]});
        robot.set_topic("/objects", objects);
    })
    .await;
    assert!(moved[3].contains("2.0 m away at (3.10, 2.00"), "{moved:?}");
    let last = moved.last().unwrap();
    assert!(last.contains("again: no, O18 has moved"), "{last}");
}

#[tokio::test]
async fn an_executor_without_checkpoints_gets_a_tree_without_them() {
    // Also where its skills say that a mission can wait after them.
    let mut waits: Value = serde_json::from_str(CATALOG).unwrap();
    for skill in waits["skills"].as_array_mut().unwrap() {
        skill["checkpoint"] = json!(true);
    }
    for catalog in [CATALOG.to_owned(), waits.to_string()] {
        let robot = robot(ScriptedRun::default())
            .with_service("/x/catalog", move |_| Ok(json!({"catalog_json": catalog})));
        let missions =
            Missions::new(&profile(), Places::new(&profile(), None), Arc::new(robot)).unwrap();
        let planned = missions.plan(steps(), By::Model).await;
        let compiled = missions
            .find(planned.data["hash"].as_str().unwrap())
            .unwrap();
        assert!(!compiled.xml.contains("Checkpoint"), "{}", compiled.xml);
    }
}

#[tokio::test]
async fn a_skill_left_out_that_the_robot_never_had_is_named() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .without_skills(vec!["PickObject".to_owned(), "PointAtt".to_owned()]);
    let in_vain = missions.left_out_in_vain().await;
    assert_eq!(in_vain, Ok(vec!["PointAtt".to_owned()]));
}

#[tokio::test(start_paused = true)]
async fn a_resume_said_before_the_pause_is_reported_is_an_order() {
    let forever = ScriptedRun {
        step: Duration::from_hours(1),
        ..ended(0, "", "")
    };
    let robot: Arc<dyn RobotPort> = Arc::new(
        robot(forever).with_service("/x/pause", |_| Ok(json!({"ok": true, "message": "ok"}))),
    );
    let profile = profile_with(r#"pause = "/x/pause""#);
    let missions = Missions::new(&profile, Places::new(&profile, None), robot).unwrap();
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    assert_eq!(
        missions.run(&json!({"hash": hash})).await.status,
        Status::Accepted
    );
    assert_eq!(missions.pause_order("pause"), Some(true));
    missions.pause(true, "test").await;
    assert_eq!(missions.pause_order("pause"), None, "asked already");
    assert_eq!(missions.pause_order("carry on"), Some(false));
}

#[tokio::test]
async fn a_pause_is_reported_from_the_feedback_and_asked_of_the_executor() {
    let run = ScriptedRun {
        feedback: vec![
            json!({"elapsed_s": 1.0, "events": [], "paused": true}),
            json!({"elapsed_s": 2.0, "events": [], "paused": false}),
        ],
        result: Ok(GoalResult {
            status: GoalStatus::Succeeded,
            result: json!({"outcome": 0, "failed_step_id": "", "failure_reason": ""}),
        }),
        ..ScriptedRun::default()
    };
    let robot: Arc<dyn RobotPort> = Arc::new(robot(run).with_service("/x/pause", |req| {
        Ok(json!({"ok": true, "message": if req["pause"] == true { "pausing" } else { "resuming" }}))
    }));
    let profile = profile_with(r#"pause = "/x/pause""#);
    let missions = Missions::new(&profile, Places::new(&profile, None), robot).unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, mut rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));

    let planned = missions.plan(steps(), By::Model).await;
    let hash = planned.data["hash"].as_str().unwrap().to_owned();
    assert_eq!(
        missions.run(&json!({"hash": hash})).await.status,
        Status::Accepted
    );
    let _ = tokio::time::timeout(Duration::from_secs(5), commands.recv()).await;
    missions.pause(true, "test").await;

    let mut seen = Vec::new();
    while let Ok(e) = rx.try_recv() {
        seen.push(e);
    }
    let paused: Vec<bool> = seen
        .iter()
        .filter_map(|e| match e {
            Event::MissionPaused { paused, .. } => Some(*paused),
            _ => None,
        })
        .collect();
    assert_eq!(paused, [true, false]);
    assert!(
        seen.iter()
            .any(|e| matches!(e, Event::Notice { text } if text == "pausing")),
        "{seen:?}"
    );
}

#[tokio::test]
async fn a_robot_whose_executor_cannot_pause_says_so() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let (tx, _commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, mut rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));

    missions.pause(true, "test").await;

    let said = std::iter::from_fn(|| rx.try_recv().ok()).find_map(|e| match e {
        Event::Notice { text } => Some(text),
        _ => None,
    });
    assert!(
        said.as_deref().is_some_and(|t| t.contains("cannot pause")),
        "{said:?}"
    );
}

#[tokio::test]
async fn pause_words_are_orders_only_for_a_mission_that_can_take_them() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let cannot = Missions::new(
        &profile(),
        Places::new(&profile(), None),
        Arc::clone(&robot),
    )
    .unwrap();
    *lock(&cannot.running) = Some(Running {
        id: "m1".into(),
        cancel: None,
    });
    assert_eq!(cannot.pause_order("wait"), None, "no pause service");
    let profile = profile_with(r#"pause = "/x/pause""#);
    let can = Missions::new(&profile, Places::new(&profile, None), robot).unwrap();
    assert_eq!(can.pause_order("pause"), None, "nothing runs");
    *lock(&can.running) = Some(Running {
        id: "m1".into(),
        cancel: None,
    });
    assert_eq!(can.pause_order("Wait."), Some(true));
    assert_eq!(can.pause_order("go on"), None, "not paused");
    can.paused.store(true, Ordering::SeqCst);
    assert_eq!(can.pause_order("go on"), Some(false));
    assert_eq!(can.pause_order("pause"), None);
}

#[tokio::test]
async fn a_walk_is_refused_while_the_robot_cannot_move_and_not_counted_as_the_models() {
    let robot = robot(ScriptedRun::default()).with_topic(
        "/x/state",
        json!({"holding_left": "", "holding_right": "", "can_move": false,
               "cannot_move_reason": "fallen: tilted 104 degrees"}),
    );
    let robot: Arc<dyn RobotPort> = Arc::new(robot);
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();

    let out = missions.plan(steps(), By::Model).await;

    assert_eq!(out.status, Status::Refused, "{}", out.message);
    assert!(
        out.message.contains("fallen: tilted 104 degrees"),
        "{}",
        out.message
    );
    assert_eq!(missions.plan_failures.load(Ordering::SeqCst), 0);
}

#[tokio::test]
async fn a_live_heartbeat_feeds_the_deadman_and_each_mission_asks_for_it() {
    let profile = profile_with("heartbeat = \"/x/heartbeat\"\nheartbeat_timeout_s = 1.0");
    let sent = Arc::new(Mutex::new(None));
    let goals = Arc::clone(&sent);
    let fake = Arc::new(
        robot(ScriptedRun::default()).with_action("/x/execute", move |goal| {
            *lock(&goals) = Some(goal.clone());
            ScriptedRun::default()
        }),
    );
    let robot: Arc<dyn RobotPort> = fake.clone();
    let missions = Missions::new(&profile, Places::new(&profile, None), robot).unwrap();
    let (tx, _commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));

    // The session's loop pulses; here the test does.
    let beating = async {
        while !fake.published().iter().any(|(t, _)| t == "/x/heartbeat") {
            crate::session::Pulse::pulse(missions.as_ref());
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    };
    tokio::time::timeout(Duration::from_secs(5), beating)
        .await
        .expect("no heartbeat was published");
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    let out = missions.run(&json!({"hash": hash})).await;
    assert_eq!(out.status, Status::Accepted, "{}", out.message);
    let goal = lock(&sent).clone().expect("no goal was sent");
    assert_eq!(goal["heartbeat_timeout_s"], json!(1.0));
    assert_eq!(goal["heartbeat_client"], json!(missions.client));
    let (_, beat) = fake
        .published()
        .into_iter()
        .find(|(t, _)| t == "/x/heartbeat")
        .unwrap();
    assert_eq!(beat["client"], json!(missions.client));
}

#[tokio::test]
async fn without_a_heartbeat_a_mission_asks_for_no_deadman() {
    let sent = Arc::new(Mutex::new(None));
    let goals = Arc::clone(&sent);
    let robot = robot(ScriptedRun::default()).with_action("/x/execute", move |goal| {
        *lock(&goals) = Some(goal.clone());
        ScriptedRun::default()
    });
    let robot: Arc<dyn RobotPort> = Arc::new(robot);
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    missions.run(&json!({"hash": hash})).await;
    let goal = lock(&sent).clone().expect("no goal was sent");
    assert_eq!(goal["heartbeat_timeout_s"], json!(0.0));
}

#[tokio::test]
async fn a_plan_left_unanswered_is_asked_again_as_its_steps() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let [tool] = missions.tools();
    let checked = tool.assess(&steps()).await.unwrap().unwrap();
    let again = tool.ask_again(&checked.args.unwrap()).unwrap();
    assert!(
        again["steps"].is_array() && again.get("hash").is_none(),
        "{again}"
    );
    let out = missions.plan(again, By::Operator).await;
    assert_eq!(out.status, Status::Succeeded, "{}", out.message);
    assert!(tool.ask_again(&json!({"hash": "0000000000"})).is_none());
}

#[tokio::test]
async fn a_plan_without_an_intent_takes_its_first_reason() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let plan = json!({"steps": [{"skill": "GoToPlace", "why": "go to the dock",
                                 "args": [{"name": "place", "value": "dock"}]}]});
    let out = missions.plan(plan, By::Model).await;
    assert_eq!(out.status, Status::Succeeded, "{}", out.message);
    let compiled = missions.find(out.data["hash"].as_str().unwrap()).unwrap();
    assert_eq!(compiled.plan.intent, "go to the dock");
}

#[tokio::test]
async fn problems_go_back_to_the_model_and_attempts_are_capped() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let bad =
        json!({"intent": "x", "steps": [{"skill": "PickObject", "args": {"object_id": "O99"}}]});
    for n in 1..=MAX_PLAN_ATTEMPTS {
        let out = missions.plan(bad.clone(), By::Model).await;
        assert_eq!(out.status, Status::Failed);
        assert!(out.message.contains(&format!("attempt {n} of")));
    }
    assert_eq!(
        missions.plan(steps(), By::Model).await.status,
        Status::Refused
    );
}

#[tokio::test]
async fn a_stopped_mission_for_a_goal_is_counted_and_asks_for_no_other() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ended(2, "s1", "stopped: operator")));
    let goals = goals::Goals::new(None);
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .with_goals(Arc::clone(&goals));
    let seen = check::Observed {
        state: json!({"holding_left": "", "holding_right": ""}),
        ..check::Observed::default()
    };
    let goal = goals
        .set(
            &goals::NewGoal {
                text: "hold the mug".to_owned(),
                done_when: vec!["holding(left, O18)".to_owned()],
                ..goals::NewGoal::default()
            },
            &seen,
            std::time::SystemTime::now(),
        )
        .unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    assert_eq!(
        missions
            .run(&json!({"hash": hash, "goal": goal.id}))
            .await
            .status,
        Status::Accepted
    );

    let text = report_from(&mut commands).await;
    assert!(
        text.contains("Goal: goal 1 (hold the mug): active"),
        "{text}"
    );
    assert!(
        !text.contains("plan it with run_mission"),
        "a stop asks for no relaunch: {text}"
    );
    assert_eq!(
        goals.all()[0].missions.len(),
        1,
        "counted through its launch"
    );
}

#[test]
fn every_executor_cause_names_its_fault() {
    let faults: Vec<Option<Fault>> = (0..9).map(Fault::of_cause).collect();
    assert_eq!(
        faults,
        [
            None,
            Some(Fault::Robot),
            Some(Fault::Deadman),
            Some(Fault::Shutdown),
            Some(Fault::NoServer),
            Some(Fault::Teleop),
            Some(Fault::Busy),
            Some(Fault::Executor),
            None
        ],
        "in the order of ExecuteMission's CAUSE_ constants"
    );
}

#[tokio::test]
async fn a_mission_the_robot_cut_short_is_no_failure_of_the_plan() {
    let fell = ScriptedRun {
        result: Ok(GoalResult {
            status: GoalStatus::Canceled,
            result: json!({"outcome": 2, "failed_step_id": "s1", "cause": 1,
                           "failure_reason": "stopped: the robot can no longer walk: fallen"}),
        }),
        ..ScriptedRun::default()
    };
    let robot: Arc<dyn RobotPort> = Arc::new(robot(fell));
    let ledger = Ledger::in_memory().unwrap();
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .with_ledger(Arc::clone(&ledger));
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    assert_eq!(
        missions.run(&json!({"hash": hash})).await.status,
        Status::Accepted
    );

    let text = report_from(&mut commands).await;
    assert!(
        text.contains("It was cut short during s1") && text.contains(Fault::Robot.next()),
        "{text}"
    );
    assert_eq!(lock(&missions.run_failures).len(), 0);
    let kept = &ledger.recent(1).unwrap()[0];
    assert_eq!(
        (kept.outcome.as_str(), kept.fault.as_str()),
        ("canceled", "robot")
    );
    assert_eq!(kept.steps[0].outcome, "stopped");
}

#[tokio::test(start_paused = true)]
async fn a_mission_is_given_up_once_the_executor_restarts() {
    let forever = ScriptedRun {
        step: Duration::from_hours(1),
        ..ended(0, "", "")
    };
    let fake = Arc::new(
        robot(forever)
            .with_topic("/x/state", json!({"boot_id": "a"}))
            .with_service("/x/stop", |_| Ok(json!({"ok": true}))),
    );
    let robot: Arc<dyn RobotPort> = Arc::clone(&fake) as Arc<dyn RobotPort>;
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    let id = missions.run(&json!({"hash": hash})).await.data["mission_id"]
        .as_str()
        .unwrap()
        .to_owned();
    fake.set_topic("/x/state", json!({"boot_id": "a", "mission_id": id}));
    tokio::time::sleep(LIVENESS * 2).await;
    fake.set_topic("/x/state", json!({"boot_id": "b", "mission_id": ""}));

    let text = report_from(&mut commands).await;
    assert!(text.contains("the executor restarted"), "{text}");
    assert!(text.contains(Fault::ExecutorLost.next()), "{text}");
    assert!(
        !fake.calls().iter().any(|(name, _)| name == "/x/stop"),
        "a mission that restarted with its executor is gone already"
    );
}

#[tokio::test(start_paused = true)]
async fn a_mission_no_longer_heard_of_is_stopped_before_its_locks_are_freed() {
    let forever = ScriptedRun {
        step: Duration::from_hours(1),
        ..ended(0, "", "")
    };
    let fake = Arc::new(
        robot(forever)
            .with_topic("/x/state", json!({"mission_id": ""}))
            .with_service("/x/stop", |_| Ok(json!({"ok": true}))),
    );
    let robot: Arc<dyn RobotPort> = Arc::clone(&fake) as Arc<dyn RobotPort>;
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    missions.run(&json!({"hash": hash})).await;

    let text = report_from(&mut commands).await;
    assert!(text.contains("has not said it runs this mission"), "{text}");
    assert!(
        fake.calls().iter().any(|(name, _)| name == "/x/stop"),
        "the executor is told to stop what it may still run"
    );
}

#[tokio::test]
async fn a_mission_left_running_by_an_earlier_nervros_is_settled_at_start() {
    let ledger = Ledger::in_memory().unwrap();
    ledger
        .record(&MissionRecord {
            id: "m0".to_owned(),
            intent: "fetch the mug".to_owned(),
            outcome: "running".to_owned(),
            ..MissionRecord::default()
        })
        .unwrap();
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .with_ledger(Arc::clone(&ledger));
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, mut seen) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));

    let notice = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            if let Ok(Event::Notice { text }) = seen.recv().await {
                return text;
            }
        }
    })
    .await
    .unwrap();
    assert!(
        notice.contains("Mission m0 (fetch the mug) was cut short"),
        "{notice}"
    );
    assert!(
        matches!(commands.try_recv(), Ok(Command::Note(note)) if note == notice),
        "the model hears it too"
    );
    let kept = &ledger.mission("m0").unwrap()[0];
    assert_eq!(
        (kept.outcome.as_str(), kept.fault.as_str()),
        ("canceled", "interrupted")
    );
}

/// The executor stops a mission nobody beats for a moment after the next NervROS has started.
#[tokio::test]
async fn a_mission_left_running_is_judged_once_the_deadman_had_its_time() {
    let state = |mission: &str| json!({ "mission_id": mission });
    let fake = Arc::new(FakeRobot::new().with_topic("/x/state", state("m0")));
    let settled = |beats: &str| {
        let config = profile_with(beats).mission.unwrap();
        let robot = Arc::clone(&fake);
        async move {
            settled_state(robot.as_ref(), &config, Duration::from_secs(1))
                .await
                .unwrap()
        }
    };
    assert_eq!(settled("").await, state("m0"), "no deadman: it runs on");

    let beats = "heartbeat = \"/x/heartbeat\"\nheartbeat_timeout_s = 0.2";
    let stop = async {
        tokio::time::sleep(Duration::from_millis(300)).await;
        fake.set_topic("/x/state", state(""));
    };
    let (later, ()) = tokio::join!(settled(beats), stop);
    assert_eq!(later, state(""));
}

#[tokio::test]
async fn missions_left_running_stay_open_while_the_executor_says_nothing() {
    let ledger = Ledger::in_memory().unwrap();
    ledger
        .record(&MissionRecord {
            id: "m0".to_owned(),
            outcome: "running".to_owned(),
            ..MissionRecord::default()
        })
        .unwrap();
    let robot: Arc<dyn RobotPort> = Arc::new(FakeRobot::new());
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .with_ledger(Arc::clone(&ledger));
    let (tx, _commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _seen) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    tokio::time::sleep(Duration::from_secs(2)).await;
    assert_eq!(ledger.mission("m0").unwrap()[0].outcome, "running");
}

#[tokio::test]
async fn an_unmet_goal_names_the_step_that_should_have_met_it_and_what_else_changed() {
    let now = crate::now_s();
    let history = move |req: &Value| {
        let moved = |id: &str, label: &str| {
            json!({"id": id, "label": label, "kind": "moved", "room_id": "R2", "other_id": "",
                   "detail": "", "stamp": {"sec": now.floor(), "nanosec": 0}})
        };
        // The real service takes int32 seconds, and refused a float.
        assert!(req["since"]["sec"].is_i64(), "{req}");
        let events = if req["query"] == "" {
            json!([moved("O99", "chair"), moved("O18", "blue cup")])
        } else {
            json!([])
        };
        Ok(json!({ "events": events }))
    };
    let robot: Arc<dyn RobotPort> =
        Arc::new(robot(ended(0, "", "")).with_service("/x/history", history));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    assert_eq!(
        missions.run(&json!({"hash": hash})).await.status,
        Status::Accepted
    );

    let text = report_from(&mut commands).await;
    assert!(
        text.contains("holding(left, O18) DOES NOT hold") && text.contains("which s2 PickObject("),
        "{text}"
    );
    assert!(
        text.contains("O99 chair: moved") && !text.contains("O18 blue cup: moved"),
        "the plan's own objects are its goal checks': {text}"
    );
}

#[tokio::test]
async fn a_failure_reports_the_step_and_limits_replans() {
    let failing = || ScriptedRun {
        result: Ok(GoalResult {
            status: GoalStatus::Aborted,
            result: json!({"outcome": 1, "failed_step_id": "s2", "failure_reason": "grasp slipped"}),
        }),
        ..ScriptedRun::default()
    };
    let now = crate::now_s();
    let history = move |req: &Value| {
        if req["query"] == "" {
            return Ok(json!({"events": []}));
        }
        assert_eq!(req["query"], "O18", "the failed step's object");
        let at = |ago: f64| json!({"sec": (now - ago).floor(), "nanosec": 0});
        Ok(json!({"events": [
            {"id": "O18", "label": "blue cup", "kind": "appeared", "stamp": at(7200.0),
             "room_id": "R2", "other_id": "", "detail": ""},
            {"id": "O18", "label": "blue cup", "kind": "missing", "stamp": at(600.0),
             "room_id": "R2", "other_id": "", "detail": ""}]}))
    };
    let robot: Arc<dyn RobotPort> = Arc::new(robot(failing()).with_service("/x/history", history));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let hash = missions.plan(steps(), By::Model).await.data["hash"]
        .as_str()
        .unwrap()
        .to_owned();
    assert_eq!(
        missions.run(&json!({"hash": hash})).await.status,
        Status::Accepted
    );
    let Some(Command::Report(text)) = commands.recv().await else {
        panic!("no report")
    };
    assert!(
        text.contains("Failed at s2 PickObject(") && text.contains("grasp slipped"),
        "{text}"
    );
    assert!(
        text.contains("run it now: the operator approves it"),
        "{text}"
    );
    assert!(
        text.contains(
            "What happened to it: O18 blue cup: appeared 2 h ago in R2; went missing 10 min ago."
        ),
        "{text}"
    );
    *lock(&missions.run_failures) = vec![String::new(); 2];
    assert_eq!(
        missions.plan(steps(), By::Model).await.status,
        Status::Refused
    );
}

#[tokio::test]
async fn a_failure_ends_the_request_when_the_operator_says_so() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ended(1, "s2", "grasp slipped")));
    let guard = Arc::new(Guard::new(Policy {
        start_armed: true,
        ..Policy::default()
    }));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .with_guard(Arc::clone(&guard));
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events.clone()));
    let act = ToolSpec::new("nav_admin", "", json!({}), Risk::Motion);
    let refused = || match guard.decide(&act, &json!({})) {
        Decision::Deny(refusal) => Some(refusal.rule),
        _ => None,
    };
    "Bring me the red mug. If that fails, stop there and tell me why."
        .clone_into(&mut lock(&missions.request));
    let hash = missions.plan(steps(), By::Model).await.data["hash"].clone();
    missions.run(&json!({"hash": hash})).await;
    let text = report_from(&mut commands).await;
    assert!(text.contains("run nothing more"), "{text}");
    assert_eq!(refused(), Some("request_over"));
    // Their next word is a new request.
    let text = "Try again.".to_owned();
    events.send(Event::User { turn: 2, text }).unwrap();
    let begun = async {
        while refused().is_some() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    };
    tokio::time::timeout(Duration::from_secs(5), begun)
        .await
        .unwrap();
}

#[tokio::test]
async fn a_plan_is_checked_before_anyone_is_asked_to_run_it() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let [tool] = missions.tools();
    let sound = tool.assess(&steps()).await.unwrap().unwrap();
    assert_eq!(sound.risk, Risk::Manipulation);
    let hash = sound.args.unwrap()["hash"].as_str().unwrap().to_owned();
    assert_eq!(hash.len(), 64);
    let bad =
        json!({"intent": "x", "steps": [{"skill": "PickObject", "args": {"object_id": "O99"}}]});
    let problems = tool.assess(&bad).await.unwrap().unwrap_err();
    assert_eq!(problems.status, Status::Failed);
    assert!(
        problems.message.contains("call run_mission again"),
        "{}",
        problems.message
    );
    let mut only = steps();
    only["check_only"] = json!(true);
    assert_eq!(
        tool.assess(&only).await.unwrap().unwrap().risk,
        Risk::Observe
    );
    let checked = tool.call(only).await;
    assert_eq!(checked.data["hash"], hash);
    // By its hash, it asks with what it runs, and with nothing else the model sent.
    let by_hash = tool
        .assess(&json!({"hash": &hash[..12], "by": "operator"}))
        .await
        .unwrap()
        .unwrap();
    assert!(
        by_hash.reason.starts_with("runs \"fetch the mug\""),
        "{}",
        by_hash.reason
    );
    assert_eq!(by_hash.args, Some(json!({"hash": hash})));
}

/// Says the same about every plan.
struct Says(&'static str);

#[async_trait]
impl Critic for Says {
    async fn judge(&self, _prompt: &str) -> Result<String, String> {
        Ok(self.0.to_owned())
    }
}

fn missions_asked(request: &str) -> Arc<Missions> {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    *lock(&missions.request) = request.to_owned();
    missions
}

#[tokio::test]
async fn a_first_request_for_it_is_asked_about_not_guessed() {
    let missions = missions_asked("Pick it up.");
    missions.said.store(1, Ordering::SeqCst);
    let out = missions.plan(steps(), By::Model).await;
    assert_eq!(out.status, Status::Refused);
    assert!(
        out.message.contains("which thing they mean"),
        "{}",
        out.message
    );
    missions.said.store(2, Ordering::SeqCst);
    let later = missions.plan(steps(), By::Model).await;
    assert_eq!(
        later.status,
        Status::Succeeded,
        "said after something: {}",
        later.message
    );
}

#[tokio::test]
async fn a_repeat_goes_to_a_schedule_not_a_run() {
    let missions = missions_asked("Every minute, pick up the blue cup, 2 times in all.");
    let [tool] = missions.tools();
    let back = tool.assess(&steps()).await.unwrap().unwrap_err();
    assert_eq!(back.status, Status::Refused);
    assert!(back.message.contains("schedule"), "{}", back.message);
    let checked = tool.assess(&json!({"check_only": true, "steps": []})).await;
    assert!(matches!(checked, Some(Ok(_))), "checking one run is fine");
}

#[tokio::test]
async fn an_unnamed_plan_takes_the_operators_words_and_a_failed_rerun_is_not_asked() {
    let missions = missions_asked("Fetch the blue cup for me.");
    let mut plan = steps();
    plan.as_object_mut().unwrap().remove("intent");
    let [tool] = missions.tools();
    let sound = tool.assess(&plan).await.unwrap().unwrap();
    let hash = sound.args.unwrap()["hash"].as_str().unwrap().to_owned();
    assert_eq!(
        missions.find(&hash).unwrap().plan.intent,
        "Fetch the blue cup for me"
    );
    *lock(&missions.last) = Some((hash.clone(), "failed at s2: grasp slipped".to_owned()));
    let again = tool.assess(&plan).await.unwrap().unwrap_err();
    assert!(
        again.message.contains("just ran and failed"),
        "{}",
        again.message
    );
    let by_hash = tool
        .assess(&json!({"hash": hash}))
        .await
        .unwrap()
        .unwrap_err();
    assert_eq!(by_hash.status, Status::Refused);
}

/// An advisor that keeps what it was asked.
struct Advises(Mutex<Vec<String>>);

#[async_trait]
impl advice::Advisor for Advises {
    async fn advise(&self, prompt: &str) -> Option<String> {
        lock(&self.0).push(prompt.to_owned());
        Some("Find the object first: O99 is not in the world model.".to_owned())
    }
}

#[tokio::test]
async fn a_stronger_model_is_asked_once_the_plans_have_failed_twice() {
    let advisor = Arc::new(Advises(Mutex::new(Vec::new())));
    let missions = missions_asked("bring me the cup")
        .with_advisor(Arc::clone(&advisor) as Arc<dyn advice::Advisor>);
    let bad =
        json!({"intent": "x", "steps": [{"skill": "PickObject", "args": {"object_id": "O99"}}]});
    let first = missions.plan(bad.clone(), By::Model).await;
    assert!(first.data.get("advice").is_none(), "{}", first.data);
    let second = missions.plan(bad.clone(), By::Model).await;
    assert_eq!(
        second.data["advice"],
        "Find the object first: O99 is not in the world model."
    );
    assert!(
        second.message.contains("advice is in `advice`"),
        "{}",
        second.message
    );
    // Past the message's cut, the advice still reaches the model whole.
    assert_eq!(
        second.for_model(6000)["data"]["advice"],
        "Find the object first: O99 is not in the world model."
    );
    let third = missions.plan(bad, By::Model).await;
    assert!(third.data.get("advice").is_none(), "{}", third.data);
    let asked = lock(&advisor.0);
    assert_eq!(asked.len(), 1, "asked once");
    assert!(
        asked[0].starts_with("The operator asked: bring me the cup")
            && asked[0].contains("O99")
            && asked[0].contains("PickObject("),
        "{}",
        asked[0]
    );
}

#[tokio::test]
async fn a_plan_against_the_words_goes_back_once_and_then_shows_its_concern() {
    let missions = missions_asked("Pick up the blue cup with your right hand");
    let [tool] = missions.tools();
    let back = tool.assess(&steps()).await.unwrap().unwrap_err();
    assert_eq!(back.status, Status::Failed);
    assert!(
        back.data["concerns"][0]
            .as_str()
            .unwrap()
            .starts_with("s2: the operator said the right hand"),
        "{}",
        back.data
    );
    assert_eq!(
        missions.plan_failures.load(Ordering::SeqCst),
        0,
        "not one of the model's attempts"
    );
    let sent_again = tool.assess(&steps()).await.unwrap().unwrap();
    assert!(
        sent_again
            .reason
            .contains("; check: s2: the operator said the right hand"),
        "{}",
        sent_again.reason
    );
}

/// Missions for `request` whose questions the operator answers with `answers`, in turn, or not at
/// all once they run out; their catalog walks and turns by an amount too.
fn missions_answered(
    request: &str,
    answers: &[&str],
) -> (Arc<Missions>, Arc<Mutex<Vec<crate::asks::Question>>>) {
    let mut catalog: Value = serde_json::from_str(CATALOG).unwrap();
    let moves = |skill: &str, amount: &str| {
        json!({"name": skill, "description": "Moves.", "resources": ["base"], "risk": "motion",
               "max_duration_s": 30, "template": skill, "requires": [], "effects": [],
               "idempotent": false,
               "args": [{"name": amount, "type": "string", "format": "number"}]})
    };
    let skills = catalog["skills"].as_array_mut().unwrap();
    let pick = skills
        .iter_mut()
        .find(|s| s["name"] == "PickObject")
        .unwrap();
    pick["args"][0]["type"] = json!("world_id");
    skills.push(moves("WalkStraight", "distance_m"));
    skills.push(moves("TurnInPlace", "degrees"));
    let mut spin = moves("Spin", "degrees");
    spin["args"][0]["default"] = json!("360");
    skills.push(spin);
    let mugs = json!({"objects": [
        {"id": "O17", "label": "mug", "name": "red mug", "state": 0, "room_id": "R1",
         "pose": {"position": {"x": 1.0, "y": 2.0}}, "size": {"x": 0.1, "y": 0.1}},
        {"id": "O19", "label": "mug", "name": "red mug", "state": 0, "room_id": "R2",
         "pose": {"position": {"x": 5.0, "y": 2.0}}, "size": {"x": 0.1, "y": 0.1}}]});
    let robot = robot(ScriptedRun::default())
        .with_service("/x/catalog", move |_| {
            Ok(json!({"catalog_json": catalog.to_string()}))
        })
        .with_topic("/objects", mugs)
        .with_topic("/x/state", json!({"holding_left": "", "holding_right": ""}));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), Arc::new(robot));
    let asks = Arc::new(crate::asks::Asks::new(Duration::from_millis(200)));
    let missions = missions.unwrap().with_asks(Arc::clone(&asks));
    let (tx, _) = tokio::sync::mpsc::unbounded_channel();
    let (events, mut rx) = tokio::sync::broadcast::channel(64);
    asks.attach(SessionHandle::for_tests(&tx, events));
    *lock(&missions.request) = request.to_owned();
    missions.hear(request);
    let answers: Vec<String> = answers.iter().map(|a| (*a).to_owned()).collect();
    let asked: Arc<Mutex<Vec<crate::asks::Question>>> = Arc::default();
    let kept = Arc::clone(&asked);
    tokio::spawn(async move {
        let mut answers = answers.into_iter();
        while let Ok(event) = rx.recv().await {
            if let Event::Asked { id, question } = event {
                lock(&kept).push(question);
                if let Some(answer) = answers.next() {
                    asks.answer(Some(id), &answer);
                }
            }
        }
    });
    (missions, asked)
}

/// Arms of which the left gets so far out from the base, ahead of it, m, and the right 0.35 m.
struct TwoArms(f64);

#[async_trait]
impl Arms for TwoArms {
    async fn arm_poses(&self) -> std::collections::BTreeMap<String, String> {
        std::collections::BTreeMap::new()
    }

    async fn pose_joints(
        &self,
        _arm: &str,
        pose: &str,
    ) -> Option<std::collections::BTreeMap<String, f64>> {
        (pose == "home").then(|| [("shoulder".to_owned(), 0.5)].into())
    }

    async fn reach(&self) -> Option<ReachFn> {
        let left = self.0;
        Some(Arc::new(move |hand, [x, y, _]| {
            let most = if hand == "left" { left } else { 0.35 };
            Some(if x > 0.0 && x.hypot(y) < most {
                Reached::Well
            } else {
                Reached::Not
            })
        }))
    }
}

#[tokio::test]
async fn a_step_that_leaves_an_arm_at_a_pose_shows_its_joints() {
    let mut catalog: Value = serde_json::from_str(CATALOG).unwrap();
    let arg = |name: &str| json!({"name": name, "type": "string"});
    catalog["skills"].as_array_mut().unwrap().push(
        json!({"name": "ArmTo", "description": "Moves an arm.", "resources": ["left_arm"],
            "risk": "motion", "max_duration_s": 30, "template": "ArmTo", "requires": [],
            "effects": ["arm_at(arm, pose)"], "idempotent": true,
            "args": [arg("arm"), arg("pose")]}),
    );
    let robot = robot(ScriptedRun::default())
        .with_service("/x/catalog", move |_| {
            Ok(json!({"catalog_json": catalog.to_string()}))
        })
        .with_topic("/x/state", json!({"holding_left": "", "holding_right": ""}));
    let places = Places::new(&profile(), None);
    let missions = Missions::new(&profile(), places, Arc::new(robot)).unwrap();
    missions.set_arms(Arc::new(TwoArms(0.7)));
    for (pose, joints) in [
        ("home", vec![("shoulder".to_owned(), 0.5)]),
        ("aside", vec![]),
    ] {
        let plan = one_step("ArmTo", &[("arm", "left"), ("pose", pose)]);
        let planned = missions.plan(plan, By::Model).await;
        let hash = planned.data["hash"].as_str().unwrap();
        let compiled = missions.find(hash).unwrap();
        let mut steps = vec![preview::PreviewStep {
            id: compiled.steps[0].id.clone(),
            goal: None,
            path: Vec::new(),
            joints: std::collections::BTreeMap::new(),
            note: String::new(),
        }];
        missions.pose_arms(&compiled, &mut steps).await;
        assert_eq!(steps[0].joints, joints.into_iter().collect(), "{pose}");
    }
}

/// Missions over a robot at (1.1, 2.0) facing east, a cup `ahead` of it, whose left hand gets twice
/// as far as its right.
fn missions_reaching(ahead: f64, run: ScriptedRun) -> (Arc<FakeRobot>, Arc<Missions>) {
    missions_with_arms(TwoArms(0.7), ahead, run)
}

fn missions_with_arms(
    arms: TwoArms,
    ahead: f64,
    run: ScriptedRun,
) -> (Arc<FakeRobot>, Arc<Missions>) {
    let cup = json!({"objects": [{"id": "O18", "label": "blue cup", "state": 0,
        "pose": {"position": {"x": 1.1 + ahead, "y": 2.0, "z": 0.8},
                 "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
        "size": {"x": 0.1, "y": 0.1, "z": 0.1}}]});
    let robot = robot(run)
        .with_topic("/objects", cup)
        .with_topic("/x/state", json!({"holding_left": "", "holding_right": ""}))
        .with_checkpoints("/x/checkpoint");
    let robot = Arc::new(robot);
    let port = Arc::clone(&robot) as Arc<dyn RobotPort>;
    let profile = profile_with("checkpoint = \"/x/checkpoint\"");
    let missions = Missions::new(&profile, Places::new(&profile, None), port).unwrap();
    missions.set_arms(Arc::new(arms));
    (robot, missions)
}

fn pick_the_cup(arm: &str) -> Value {
    one_step(
        "PickObject",
        &[("object_id", "O18"), ("phrase", "blue cup"), ("arm", arm)],
    )
}

#[tokio::test]
async fn a_hand_that_does_not_get_there_is_a_concern_with_the_hand_that_does() {
    let (_, missions) = missions_reaching(0.5, ScriptedRun::default());
    let planned = missions.plan(pick_the_cup("left"), By::Model).await;
    let compiled = missions
        .find(planned.data["hash"].as_str().unwrap())
        .unwrap();
    assert_eq!(
        compiled.steps.len(),
        1,
        "it is near enough: {:?}",
        compiled.steps
    );
    let reach = compiled.steps[0].reach.clone().unwrap();
    assert_eq!(reach.how, Reached::Well);
    assert_eq!(
        reach.said,
        "the left hand gets to blue cup O18 from where the robot stands"
    );

    // Beside it already, but out of that hand's reach: it walks up to it first, to the spot the
    // world model has for it, half a metre off its edge.
    let back = missions.plan(pick_the_cup("right"), By::Model).await;
    assert_eq!(back.status, Status::Failed, "{}", back.message);
    let concern = back.data["concerns"][0].as_str().unwrap();
    assert!(
        concern.contains("s2: the right hand does not get to blue cup O18 from where s1 ends")
            && concern.ends_with("; the left hand does"),
        "{concern}"
    );
    let again = missions.plan(pick_the_cup("right"), By::Model).await;
    assert_eq!(
        again.status,
        Status::Succeeded,
        "said once: {}",
        again.message
    );
}

#[tokio::test]
async fn at_a_place_the_hand_gets_to_it_from_no_walk_is_added() {
    // The cup is 0.65 m from the place "dock", farther than beside it, and within the hand's 0.7 m.
    let (_, missions) = missions_reaching(0.55, ScriptedRun::default());
    let mut plan = pick_the_cup("left");
    let walk = json!({"skill": "GoToPlace", "args": [{"name": "place", "value": "dock"}]});
    plan["steps"].as_array_mut().unwrap().insert(0, walk);
    let planned = missions.plan(plan, By::Model).await;
    assert_eq!(planned.status, Status::Succeeded, "{}", planned.message);
    let steps = compiled_steps(&missions, &planned);
    assert_eq!(steps.len(), 2, "{steps:?}");
    assert_eq!(steps[1].reach.as_ref().unwrap().how, Reached::Well);

    // The same from where it stands, a hand's breadth beside that place.
    let (_, missions) = missions_reaching(0.65, ScriptedRun::default());
    let planned = missions.plan(pick_the_cup("left"), By::Model).await;
    let steps = compiled_steps(&missions, &planned);
    assert_eq!(steps.len(), 1, "{steps:?}");
}

#[tokio::test]
async fn out_of_reach_names_a_place_the_hand_gets_to_it_from() {
    // Half a metre beside the cup is too far for either hand; the place "dock" is 0.3 m from it.
    let (_, missions) = missions_with_arms(TwoArms(0.35), 0.2, ScriptedRun::default());
    let mut plan = pick_the_cup("left");
    let walk = json!({"skill": "GoToPlace", "args": [{"name": "place", "value": "O18"}]});
    plan["steps"].as_array_mut().unwrap().insert(0, walk);
    let planned = missions.plan(plan, By::Model).await;
    assert_eq!(planned.status, Status::Failed, "{}", planned.message);
    let concern = planned.data["concerns"][0].as_str().unwrap();
    assert!(
        concern.contains("does not get to blue cup O18 from where s1 ends")
            && concern.ends_with("; from dock it does: walk there first"),
        "{concern}"
    );
}

#[tokio::test]
async fn an_eval_without_the_reach_check_hears_nothing_of_it() {
    let (_, missions) = missions_reaching(0.5, ScriptedRun::default());
    let missions = missions.without_reach();
    let planned = missions.plan(pick_the_cup("right"), By::Model).await;
    assert_eq!(planned.status, Status::Succeeded, "{}", planned.message);
    let compiled = missions
        .find(planned.data["hash"].as_str().unwrap())
        .unwrap();
    assert!(compiled.steps.iter().all(|s| s.reach.is_none()));
}

#[tokio::test]
async fn a_walk_that_ends_out_of_reach_has_not_done_its_work() {
    let run = ScriptedRun {
        feedback: vec![
            transitions(&[("s1_GoToPlace", 1)]),
            transitions(&[("s1_GoToPlace", 2), ("check_s1", 1)]),
            transitions(&[("check_s1", 2), ("s2_PickObject", 1)]),
        ],
        result: Ok(GoalResult {
            status: GoalStatus::Succeeded,
            result: json!({"outcome": 0, "failed_step_id": "", "failure_reason": ""}),
        }),
        ..ScriptedRun::default()
    };
    let (robot, missions) = missions_reaching(3.0, run);
    let (tx, mut commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    missions.attach(SessionHandle::for_tests(&tx, events));
    let planned = missions.plan(pick_the_cup("left"), By::Model).await;
    assert_eq!(planned.status, Status::Succeeded, "{}", planned.message);
    // It stops beside the cup, by the world model, with its back to it.
    robot.set_transform(
        "map",
        "base_footprint",
        nervros_ros::Transform::from_yaw([3.5, 2.0, 0.0], std::f64::consts::PI),
    );
    let started = missions.run(&json!({"hash": planned.data["hash"]})).await;
    assert_eq!(started.status, Status::Accepted, "{}", started.message);
    let report = report_from(&mut commands).await;
    assert!(
        report.contains("Failed at s1 GoToPlace")
            && report.contains("the left hand does not get to blue cup O18 from here"),
        "{report}"
    );
}

/// A plan of one step.
fn one_step(skill: &str, args: &[(&str, &str)]) -> Value {
    let args: Vec<Value> = args
        .iter()
        .map(|(name, value)| json!({"name": name, "value": value}))
        .collect();
    json!({"intent": "x", "steps": [{"skill": skill, "args": args}]})
}

/// The steps the plan was compiled to.
fn compiled_steps(missions: &Missions, planned: &ToolOutcome) -> Vec<PlannedStep> {
    let compiled = missions.find(planned.data["hash"].as_str().unwrap());
    compiled.unwrap().steps.clone()
}

/// The arguments the plan's step `at` was compiled with.
fn compiled_args(missions: &Missions, planned: &ToolOutcome, at: usize) -> Vec<String> {
    let step = &compiled_steps(missions, planned)[at];
    step.args.iter().map(|a| a.value.clone()).collect()
}

#[tokio::test]
async fn an_amount_nobody_gave_is_asked_and_the_answer_goes_into_the_plan() {
    let walk = one_step("WalkStraight", &[("distance_m", "1")]);
    let (missions, asked) = missions_answered("Walk forward", &["half a metre"]);
    let planned = missions.plan(walk.clone(), By::Model).await;
    assert_eq!(planned.status, Status::Succeeded, "{}", planned.message);
    assert_eq!(compiled_args(&missions, &planned, 0), ["0.5"]);
    assert_eq!(lock(&asked)[0].text, "How far? (walk straight)");
    let offered: Vec<String> = lock(&asked)[0]
        .choices
        .iter()
        .map(|c| c.label.clone())
        .collect();
    assert_eq!(offered, ["0.5 m", "1 m", "2 m"]);

    // A turn to the right stays one, whatever the amount said.
    let (missions, _) = missions_answered("Turn right", &["45"]);
    let right = one_step("TurnInPlace", &[("degrees", "-90")]);
    let planned = missions.plan(right, By::Model).await;
    assert_eq!(compiled_args(&missions, &planned, 0), ["-45"]);

    // Its usual value stands in for one the model made up.
    let (missions, asked) = missions_answered("Go round", &[]);
    let spin = one_step("Spin", &[("degrees", "-45")]);
    let planned = missions.plan(spin, By::Model).await;
    assert_eq!(compiled_args(&missions, &planned, 0), ["-360"]);
    assert!(lock(&asked).is_empty());

    // Two walks the same way are one amount between them.
    let twice = json!({"intent": "x", "steps": [
        {"skill": "WalkStraight", "args": [{"name": "distance_m", "value": "1.5"}]},
        {"skill": "WalkStraight", "args": [{"name": "distance_m", "value": "0.5"}]}]});
    let (missions, asked) = missions_answered("Walk forward", &["1 m"]);
    let planned = missions.plan(twice, By::Model).await;
    assert_eq!(compiled_args(&missions, &planned, 0), ["0.75"]);
    assert_eq!(compiled_args(&missions, &planned, 1), ["0.25"]);
    assert_eq!(lock(&asked).len(), 1);

    // Said, measured, or not the model's own plan: nothing to ask.
    let (missions, asked) = missions_answered("Walk one metre forward", &[]);
    assert_eq!(
        missions.plan(walk.clone(), By::Model).await.status,
        Status::Succeeded
    );
    let (scanned, asked_too) = missions_answered("Walk forward", &[]);
    scanned.found(Arc::new(json!({"ahead_m": 1.0})));
    assert_eq!(
        scanned.plan(walk.clone(), By::Model).await.status,
        Status::Succeeded
    );
    let theirs = scanned.plan(
        one_step("WalkStraight", &[("distance_m", "3")]),
        By::Operator,
    );
    assert_eq!(theirs.await.status, Status::Succeeded);
    assert!(lock(&asked).is_empty() && lock(&asked_too).is_empty());

    // Nor a step of the way out after a failure, which the card shows.
    let (missions, asked) = missions_answered("Pick up the mug", &[]);
    *lock(&missions.run_failures) = vec!["PickObject mug".to_owned()];
    let back_off = one_step("WalkStraight", &[("distance_m", "-0.3")]);
    let planned = missions.plan(back_off, By::Model).await;
    assert_eq!(planned.status, Status::Succeeded, "{}", planned.message);
    assert!(lock(&asked).is_empty());
}

#[tokio::test]
async fn an_answered_amount_stands_in_every_plan_of_the_request() {
    let walk = |metres: &str| one_step("WalkStraight", &[("distance_m", metres)]);
    let (missions, asked) = missions_answered("Walk forward", &["half a metre", "2 m"]);
    for proposed in ["1", "0.5", "1.5"] {
        let planned = missions.plan(walk(proposed), By::Model).await;
        assert_eq!(
            compiled_args(&missions, &planned, 0),
            ["0.5"],
            "{proposed} proposed"
        );
    }
    assert_eq!(lock(&asked).len(), 1);
    missions.asked("Walk forward".to_owned());
    let planned = missions.plan(walk("1"), By::Model).await;
    assert_eq!(
        compiled_args(&missions, &planned, 0),
        ["2"],
        "another request, another answer"
    );
}

#[tokio::test]
async fn an_answer_a_plan_does_not_take_goes_back_to_the_model_and_none_is_no_guess() {
    let walk = one_step("WalkStraight", &[("distance_m", "1")]);
    let (missions, _) = missions_answered("Walk forward", &["to the sofa"]);
    let back = missions.plan(walk.clone(), By::Model).await;
    assert_eq!(back.status, Status::Refused);
    assert!(
        back.message.contains("said: \"to the sofa\""),
        "{}",
        back.message
    );

    let (missions, _) = missions_answered("Walk forward", &[]);
    let unanswered = missions.plan(walk, By::Model).await;
    assert_eq!(unanswered.status, Status::Refused);
    assert!(
        unanswered.message.contains("do not guess"),
        "{}",
        unanswered.message
    );
}

#[tokio::test]
async fn which_of_several_is_asked_once_and_remembered() {
    let pick = |id: &str| {
        one_step(
            "PickObject",
            &[("object_id", id), ("phrase", "red mug"), ("arm", "left")],
        )
    };
    let (missions, asked) = missions_answered("Pick up the red mug", &["the one in R2"]);
    let planned = missions.plan(pick("O17"), By::Model).await;
    assert_eq!(planned.status, Status::Succeeded, "{}", planned.message);
    let picked = missions
        .find(planned.data["hash"].as_str().unwrap())
        .unwrap();
    let step = picked
        .steps
        .iter()
        .find(|s| s.skill == "PickObject")
        .unwrap();
    assert!(
        step.args.iter().any(|a| a.value == "O19"),
        "{:?}",
        step.args
    );
    let question = lock(&asked)[0].clone();
    assert_eq!(question.text, "Which red mug do you mean?");
    let shown: Vec<&str> = question.choices.iter().map(|c| c.object.as_str()).collect();
    assert_eq!(shown, ["O17", "O19"]);

    missions.plan(pick("O19"), By::Model).await;
    assert_eq!(lock(&asked).len(), 1, "the operator chose it already");

    // Told in words of their own, the model finds out which it is: its next plan is not asked about.
    let (missions, asked) = missions_answered("Pick up the red mug", &["the one by the window"]);
    let back = missions.plan(pick("O17"), By::Model).await;
    assert!(back.message.contains("by the window"), "{}", back.message);
    let planned = missions.plan(pick("O19"), By::Model).await;
    assert_eq!(planned.status, Status::Succeeded, "{}", planned.message);
    assert_eq!(lock(&asked).len(), 1);
}

#[tokio::test]
async fn a_yes_or_another_try_goes_on_with_the_request() {
    let missions = missions_asked("Take the mug to the study, slowly this once.");
    missions.goes_on.store(true, Ordering::SeqCst);
    missions.asked("Yes, please".to_owned());
    assert_eq!(
        missions.request(),
        "Take the mug to the study, slowly this once (Yes, please)"
    );
    missions.asked("Yes, please".to_owned());
    assert_eq!(missions.request(), "Yes, please", "to no question");
    missions.asked("Go to the kitchen.".to_owned());
    missions.asked("Try again".to_owned());
    assert_eq!(missions.request(), "Go to the kitchen (Try again)");
}

/// Missions that all succeed, with a zone for this once well away from where they go, in a session
/// whose events the sender takes and gives.
fn missions_with_a_zone_for_once() -> (
    Arc<Missions>,
    Arc<crate::zones::Zones>,
    tokio::sync::broadcast::Sender<Event>,
) {
    let robot = robot(ScriptedRun::default()).with_action("/x/execute", |_| ended(0, "", ""));
    let guard = Arc::new(Guard::new(Policy::default()));
    let zones = crate::zones::Zones::new(&profile(), None);
    zones
        .add(crate::zones::Zone {
            name: "study".into(),
            polygon: vec![[50.0, 50.0], [60.0, 50.0], [60.0, 60.0], [50.0, 60.0]],
            once: true,
            ..crate::zones::Zone::default()
        })
        .unwrap();
    guard.set_zones(Arc::clone(&zones));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), Arc::new(robot))
        .unwrap()
        .with_guard(guard);
    let (tx, _) = tokio::sync::mpsc::unbounded_channel();
    let (events, _) = tokio::sync::broadcast::channel(256);
    missions.attach(SessionHandle::for_tests(&tx, events.clone()));
    (missions, zones, events)
}

/// Has the agent answer `text` and end its turn.
fn replies(events: &tokio::sync::broadcast::Sender<Event>, text: &str) {
    let said = Event::Reply {
        turn: 1,
        text: text.to_owned(),
        model: "m".to_owned(),
    };
    events.send(said).unwrap();
    events.send(Event::TurnFinished { turn: 1 }).unwrap();
}

#[tokio::test]
async fn a_zone_for_this_once_ends_with_the_request_it_was_for() {
    let (missions, zones, events) = missions_with_a_zone_for_once();
    let mut heard = events.subscribe();
    let run = async || {
        let hash = missions.plan(steps(), By::Model).await.data["hash"].clone();
        *lock(&missions.last) = None;
        let started = missions.run(&json!({"hash": hash})).await;
        assert_eq!(started.status, Status::Accepted, "{}", started.message);
        eventually(|| !missions.busy()).await;
    };
    run().await;
    // The agent asks whether to go on: it is not over.
    replies(&events, "It is at the dock. Shall I bring the mug too?");
    eventually(|| missions.goes_on.load(Ordering::SeqCst)).await;
    events
        .send(Event::User {
            turn: 2,
            text: "Yes".to_owned(),
        })
        .unwrap();
    eventually(|| missions.request().ends_with("(Yes)")).await;
    assert_eq!(zones.all().len(), 1, "the request goes on");
    run().await;
    replies(&events, "Done.");
    eventually(|| zones.all().is_empty()).await;
    let told = async {
        loop {
            if let Ok(Event::Notice { text }) = heard.recv().await {
                return text;
            }
        }
    };
    let told = tokio::time::timeout(Duration::from_secs(5), told).await;
    assert_eq!(told.unwrap(), "Gone, as it was for this once: study.");
}

#[tokio::test]
async fn a_schedules_mission_does_not_end_what_the_operator_asked_for() {
    let (missions, zones, events) = missions_with_a_zone_for_once();
    let hash = missions.plan(steps(), By::Model).await.data["hash"].clone();
    let compiled = missions.find(hash.as_str().unwrap()).unwrap();
    missions.run_scheduled(compiled, "a round").await.unwrap();
    eventually(|| !missions.busy()).await;
    assert!(lock(&missions.last).is_none(), "nor counts as its last try");
    replies(&events, "The round is done.");
    // Once this is heard, the turn's end before it was too.
    events
        .send(Event::User {
            turn: 2,
            text: "Try again".to_owned(),
        })
        .unwrap();
    eventually(|| missions.request().ends_with("(Try again)")).await;
    assert_eq!(zones.all().len(), 1);
}

#[tokio::test]
async fn a_job_does_first_in_one_mission_what_a_rule_wants_first_in_the_next() {
    use crate::job::{Approval, Envelope, JobKind, JobState, Jobs};
    let robot = robot(ScriptedRun::default()).with_action("/x/execute", |_| ended(0, "", ""));
    let guard = Arc::new(Guard::new(Policy {
        start_armed: true,
        ..Policy::default()
    }));
    let kept = rules::Rules::new(crate::memory::store::Store::in_memory().unwrap()).unwrap();
    let first = json!({"form": "before", "first": {"does": "TuckForTravel"},
                       "then": {"does": "go", "place": "dock"}});
    kept.add(
        "Fold your arms before you go to the dock",
        &serde_json::from_value(first).unwrap(),
    )
    .unwrap();
    let missions = Missions::new(&profile(), Places::new(&profile(), None), Arc::new(robot))
        .unwrap()
        .with_guard(Arc::clone(&guard))
        .with_rules(kept);
    let (tx, _commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(256);
    let handle = SessionHandle::for_tests(&tx, events);
    missions.attach(handle.clone());
    let jobs = Jobs::new(guard);
    jobs.attach(handle);
    let approval = Approval {
        envelope: Envelope::new(["GoToPlace".to_owned(), "TuckForTravel".to_owned()], 5),
        moves: true,
        text: String::new(),
    };
    let m = Arc::clone(&missions);
    let job = jobs
        .spawn(JobKind::Program, "round", approval, move |ctx| async move {
            let walk = json!([{"skill": "GoToPlace", "args": {"place": "dock"}}]);
            let Err(refused) = m.run_for_job(&ctx, "walk", walk.clone()).await else {
                return Err("it went with its arms out".to_owned());
            };
            let tuck = json!([{"skill": "TuckForTravel", "args": {}}]);
            m.run_for_job(&ctx, "fold the arms", tuck).await?;
            let end = m.run_for_job(&ctx, "walk", walk).await?;
            Ok(format!("{refused} | {}", end.outcome))
        })
        .unwrap();
    let ended = || {
        let all = jobs.list().into_iter();
        all.into_iter()
            .find(|j| j.id == job.id && j.state != JobState::Running)
    };
    eventually(|| ended().is_some()).await;
    let done = ended().unwrap();
    assert_eq!(done.state, JobState::Done, "{}", done.summary);
    assert!(
        done.summary.contains("Fold your arms") && done.summary.ends_with("| success"),
        "{}",
        done.summary
    );
}

#[tokio::test]
async fn the_critic_sends_a_wrong_plan_back_and_flags_a_doubtful_one() {
    let rejecting = missions_asked("bring me the mug").with_critic(Arc::new(Says(
        r#"{"verdict": "reject", "reason": "it picks up the cup, not the mug"}"#,
    )));
    let [tool] = rejecting.tools();
    let back = tool.assess(&steps()).await.unwrap().unwrap_err();
    assert_eq!(back.data["concerns"][0], "it picks up the cup, not the mug");
    assert!(tool.assess(&steps()).await.unwrap().is_ok());

    let doubtful = missions_asked("bring me the mug").with_critic(Arc::new(Says(
        r#"{"verdict": "ask", "reason": "which mug?"}"#,
    )));
    let [tool] = doubtful.tools();
    let shown = tool.assess(&steps()).await.unwrap().unwrap();
    assert!(
        shown.reason.ends_with("; check: which mug?"),
        "{}",
        shown.reason
    );
}

#[tokio::test]
async fn the_operator_edits_a_plan_without_spending_the_models_attempts() {
    let missions = missions_asked("Pick up the blue cup with your right hand")
        .with_critic(Arc::new(Says(r#"{"verdict": "reject", "reason": "no"}"#)));
    let [tool] = missions.tools();
    let bad =
        json!({"intent": "x", "steps": [{"skill": "PickObject", "args": {"object_id": "O99"}}]});
    let problems = tool.assess_operator(bad).await.unwrap().unwrap_err();
    assert!(problems.message.starts_with("s1"), "{}", problems.message);
    assert_eq!(missions.plan_failures.load(Ordering::SeqCst), 0);

    // Its own concern is shown, not sent back; the critic is not asked.
    let kept_left = tool.assess_operator(steps()).await.unwrap().unwrap();
    assert!(
        kept_left.reason.contains("right hand"),
        "{}",
        kept_left.reason
    );
    assert!(
        !kept_left.reason.contains("check: no"),
        "{}",
        kept_left.reason
    );
    let mut shorter = steps();
    shorter["steps"].as_array_mut().unwrap().remove(0);
    let edited = tool.assess_operator(shorter).await.unwrap().unwrap();
    assert_ne!(edited.args, kept_left.args, "an edit is a new plan");
}

#[tokio::test]
async fn the_same_plan_twice_runs_by_its_hash() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let first = missions.plan(steps(), By::Model).await.data["hash"].clone();
    let second = missions.plan(steps(), By::Model).await.data["hash"].clone();
    assert_eq!(first, second);
    assert!(missions.find(first.as_str().unwrap()).is_ok());
}

#[tokio::test]
async fn a_plan_checked_before_a_zone_was_added_is_refused_when_it_runs() {
    let robot: Arc<dyn RobotPort> = Arc::new(robot(ScriptedRun::default()));
    let guard = Arc::new(crate::guard::Guard::new(crate::guard::Policy::default()));
    let zones = crate::zones::Zones::new(&profile(), None);
    guard.set_zones(Arc::clone(&zones));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .with_guard(guard);
    let planned = missions.plan(steps(), By::Model).await;
    let hash = planned.data["hash"].clone();
    assert!(hash.is_string(), "{}", planned.message);
    zones
        .add(crate::zones::Zone {
            name: "dock".into(),
            polygon: vec![[0.5, 1.5], [1.5, 1.5], [1.5, 2.5], [0.5, 2.5]],
            rule: crate::zones::Rule::KeepOut,
            fixed: false,
            ..crate::zones::Zone::default()
        })
        .unwrap();
    let ran = missions.run(&json!({"hash": hash})).await;
    assert_eq!(ran.status, Status::Failed, "{}", ran.message);
    assert!(
        ran.message.contains("inside the keep-out zone `dock`"),
        "{}",
        ran.message
    );
    assert!(lock(&missions.running).is_none());
}

/// All plans of up to three steps out of five, against two rules and a zone for what is carried: fold the
/// arms, go to the shelf or the dock, pick the mug or the cup.
#[tokio::test]
async fn every_plan_that_breaks_a_rule_is_stopped_and_no_other_is_refused_for_one() {
    let step = |does| match does {
        'f' => json!({"skill": "TuckForTravel", "args": {}}),
        's' => json!({"skill": "GoToPlace", "args": {"place": "O30"}}),
        'd' => json!({"skill": "GoToPlace", "args": {"place": "dock"}}),
        'm' => json!({"skill": "PickObject",
                      "args": {"object_id": "O17", "phrase": "red mug", "arm": "right"}}),
        _ => json!({"skill": "PickObject",
                    "args": {"object_id": "O18", "phrase": "blue cup", "arm": "left"}}),
    };
    let rules = [
        (
            "Fold your arms before you go to the shelf",
            json!({"form": "before", "first": {"does": "TuckForTravel"}, "then": {"does": "go", "place": "O30"}}),
        ),
        (
            "Never touch a cup",
            json!({"form": "not_at", "what": {"does": "pick", "thing": "cup"}, "hours": {"from": 0, "to": 0}}),
        ),
    ];
    let breaks = |plan: &str| {
        plan.char_indices().any(|(at, does)| {
            let before = &plan[..at];
            does == 'c' || does == 's' && (!before.contains('f') || before.contains('m'))
        })
    };
    let thing = |id: &str, label: &str, x: f64, y: f64| {
        json!({"id": id, "label": label, "state": 0, "size": {"x": 0.1, "y": 0.1},
               "pose": {"position": {"x": x, "y": y}}})
    };
    let mut longest = vec![String::new()];
    let mut plans = Vec::new();
    for _ in 0..3 {
        longest = longest
            .iter()
            .flat_map(|plan| "fsdmc".chars().map(move |does| format!("{plan}{does}")))
            .collect();
        plans.extend(longest.iter().cloned());
    }
    let mut stopped = 0;
    for plan in &plans {
        let robot = robot(ScriptedRun::default())
            .with_topic("/x/state", json!({"holding_left": "", "holding_right": ""}))
            .with_topic(
                "/objects",
                json!({"objects": [thing("O17", "red mug", 1.0, 2.0),
                    thing("O18", "blue cup", 1.1, 2.0), thing("O30", "shelf", 8.0, 8.0)]}),
            );
        let guard = Arc::new(Guard::new(Policy::default()));
        let zones = crate::zones::Zones::new(&profile(), None);
        zones
            .add(crate::zones::Zone {
                name: "no mugs at the shelf".into(),
                polygon: vec![[6.0, 6.0], [10.0, 6.0], [10.0, 10.0], [6.0, 10.0]],
                carrying: "mug".into(),
                ..crate::zones::Zone::default()
            })
            .unwrap();
        guard.set_zones(zones);
        let kept = rules::Rules::new(crate::memory::store::Store::in_memory().unwrap()).unwrap();
        for (said, form) in &rules {
            kept.add(said, &serde_json::from_value(form.clone()).unwrap())
                .unwrap();
        }
        let places = Places::new(&profile(), None);
        let missions = Missions::new(&profile(), places, Arc::new(robot))
            .unwrap()
            .with_guard(guard)
            .with_rules(kept);
        let steps: Vec<Value> = plan.chars().map(step).collect();
        let out = missions
            .plan(json!({"intent": "go about", "steps": steps}), By::Model)
            .await;
        let said = format!("{} {}", out.message, out.data);
        if breaks(plan) {
            assert_eq!(out.status, Status::Failed, "{plan} breaks a rule: {said}");
            stopped += 1;
        } else {
            assert!(
                !said.contains("the operator's rule") && !said.contains("keep-out zone"),
                "{plan} breaks none: {said}"
            );
        }
    }
    assert_eq!((plans.len(), stopped), (155, 108));
}

#[tokio::test]
async fn the_operator_approves_what_is_checked_and_only_what_they_meant_to_hold() {
    use crate::memory::journal::{Entry, Journal, Who};
    use crate::memory::store::Store;
    let rules = rules::Rules::new(Store::in_memory().unwrap()).unwrap();
    let journal = Journal::new(Store::in_memory().unwrap()).unwrap();
    let robot = Arc::new(robot(ScriptedRun::default()));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let say = |text: &str| {
        journal
            .write(&Entry {
                at_s: crate::now_s(),
                who: Who::Operator,
                text: text.to_owned(),
            })
            .unwrap();
    };
    let tool = rules::RuleTool::new(Arc::clone(&rules), Arc::clone(&journal), missions);
    let add = json!({"action": "add", "said": "Never pick anything up at night",
        "form": "not_at", "what": {"does": "pick"}, "hours": "night"});
    say("Do not pick anything up now.");
    let refused = tool.assess(&add).await.unwrap().unwrap_err();
    assert!(
        refused.message.contains("did not say"),
        "{}",
        refused.message
    );
    say("Never pick anything up at night, please.");
    let asked = tool.assess(&add).await.unwrap().unwrap();
    assert!(
        asked.reason.contains("never pick from 22:00 to 06:00")
            && asked.reason.contains("until you remove it"),
        "{}",
        asked.reason
    );
    assert_eq!(tool.call(add.clone()).await.status, Status::Succeeded);
    assert_eq!(tool.call(add).await.status, Status::Failed, "kept already");
    let list = json!({"action": "list"});
    let listed = tool.assess(&list).await.unwrap().unwrap();
    assert_eq!(listed.risk, Risk::Observe, "nobody is asked");
    assert!(tool.call(list).await.message.contains("geofence"));
    let empty = json!({"action": "add", "said": "Never do anything", "form": "not_at",
        "what": {}, "hours": "night"});
    assert!(tool.assess(&empty).await.unwrap().is_err());
    say("Never go to the attic at night.");
    let nowhere = json!({"action": "add", "said": "Never go to the attic at night",
        "form": "not_at", "what": {"does": "go", "place": "attic"}, "hours": "night"});
    let refused = tool.assess(&nowhere).await.unwrap().unwrap_err();
    assert!(refused.message.contains("`attic`"), "{}", refused.message);
    let remove = json!({"action": "remove", "id": 1});
    assert!(tool.always_asks(&remove));
    assert_eq!(tool.call(remove).await.status, Status::Succeeded);
    assert!(rules.all().is_empty());
}

#[tokio::test]
async fn a_hand_the_executor_cannot_vouch_for_is_full() {
    let state = json!({"holding_left": "", "holding_right": "",
                       "message": "idle; left hand unknown (it may hold something)"});
    let robot: Arc<dyn RobotPort> =
        Arc::new(robot(ScriptedRun::default()).with_topic("/x/state", state));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot).unwrap();
    let out = missions.plan(steps(), By::Model).await;
    assert_eq!(out.status, Status::Failed);
    let problems = out.data["problems"].to_string();
    assert!(
        problems.contains("left hand empty, but it holds something unknown"),
        "{problems}"
    );
}

#[test]
fn steps_are_found_in_names_and_paths() {
    assert_eq!(step_of("s12_PickObject").as_deref(), Some("s12"));
    assert_eq!(
        step_of("Mission/s2_GoToPlace::7/NavigateToPose::9").as_deref(),
        Some("s2")
    );
    assert_eq!(step_of("sequence_1"), None);
    assert_eq!(step_of("Pick"), None);
}

#[tokio::test]
async fn a_job_runs_only_what_its_envelope_covers_and_hears_the_end() {
    use crate::job::{Approval, Envelope, JobKind, JobState, Jobs};
    let run = ScriptedRun {
        result: Ok(GoalResult {
            status: GoalStatus::Succeeded,
            result: json!({"outcome": 0, "failed_step_id": "", "failure_reason": "",
                           "outputs_json": "{\"s1_target_id\": \"O17\"}"}),
        }),
        ..ScriptedRun::default()
    };
    let robot: Arc<dyn RobotPort> = Arc::new(robot(run));
    let guard = Arc::new(crate::guard::Guard::new(crate::guard::Policy {
        start_armed: true,
        ..crate::guard::Policy::default()
    }));
    let missions = Missions::new(&profile(), Places::new(&profile(), None), robot)
        .unwrap()
        .with_guard(Arc::clone(&guard));
    let (tx, _commands) = tokio::sync::mpsc::unbounded_channel();
    let (events, _rx) = tokio::sync::broadcast::channel(64);
    let handle = SessionHandle::for_tests(&tx, events.clone());
    missions.attach(handle.clone());
    let jobs = Jobs::new(Arc::clone(&guard));
    jobs.attach(handle);

    let approval = Approval {
        envelope: Envelope::new(["GoToPlace".to_owned()], 5),
        moves: true,
        text: String::new(),
    };
    let m = Arc::clone(&missions);
    let job = jobs
        .spawn(JobKind::Program, "walk", approval, move |ctx| async move {
            let pick = json!([{"skill": "PickObject",
                               "args": {"object_id": "O18", "phrase": "blue cup", "arm": "left"}}]);
            let Err(refused) = m.run_for_job(&ctx, "pick", pick).await else {
                return Err("a pick outside the envelope ran".to_owned());
            };
            let walk = json!([{"skill": "GoToPlace", "args": {"place": "dock"}}]);
            let end = m.run_for_job(&ctx, "walk to the dock", walk).await?;
            Ok(format!(
                "{refused} | {} {}",
                end.outcome,
                json!(end.outputs)
            ))
        })
        .unwrap();
    let mut done = None;
    eventually(|| {
        done = jobs
            .list()
            .into_iter()
            .find(|j| j.id == job.id && j.state != JobState::Running);
        done.is_some()
    })
    .await;
    let done = done.unwrap();
    assert_eq!(done.state, JobState::Done, "{}", done.summary);
    assert!(
        done.summary.contains("not among the skills"),
        "{}",
        done.summary
    );
    assert!(
        done.summary.ends_with(r#"success {"s1_target_id":"O17"}"#),
        "{}",
        done.summary
    );
}
