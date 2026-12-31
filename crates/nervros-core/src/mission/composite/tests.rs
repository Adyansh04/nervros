use super::*;
use nervros_ros::fake::FakeRobot;
use std::sync::atomic::{AtomicU32, Ordering};

/// A native that counts its runs, fails the first `fails` of them, and waits `secs` (or for the
/// stop).
struct Counting {
    name: &'static str,
    runs: AtomicU32,
    fails: u32,
    secs: f64,
}

#[async_trait]
impl NativeSkill for Counting {
    fn skill(&self) -> Value {
        json!({
            "name": self.name, "description": "a test motion",
            "args": [{"name": "how", "type": "string"}],
            "outputs": [{"name": "said", "type": "string"}],
            "resources": ["base"], "max_duration_s": f64::max(30.0, self.secs + 1.0),
            "template": self.name,
        })
    }

    async fn preview(&self, args: &BTreeMap<String, String>) -> Option<Value> {
        let note = format!("{} {}", self.name, args.get("how")?);
        Some(json!({"goal": {"header": {"frame_id": ""}}, "path": {"poses": []}, "note": note}))
    }

    async fn run(
        &self,
        args: &BTreeMap<String, String>,
        ctl: &Control,
    ) -> Result<BTreeMap<String, String>, crate::integrations::Failed> {
        let n = self.runs.fetch_add(1, Ordering::SeqCst);
        tokio::select! {
            () = tokio::time::sleep(Duration::from_secs_f64(self.secs)) => {}
            () = ctl.until_stopped() => return Err("stopped".into()),
        }
        if n < self.fails {
            return Err(format!("failed run {n}").into());
        }
        Ok(BTreeMap::from([(
            "said".to_owned(),
            format!("{} done", args["how"]),
        )]))
    }
}

fn native(name: &'static str, fails: u32, secs: f64) -> Arc<Counting> {
    Arc::new(Counting {
        name,
        runs: AtomicU32::new(0),
        fails,
        secs,
    })
}

fn composite(natives: Vec<Arc<dyn NativeSkill>>) -> Composite {
    Composite::new(
        Arc::new(FakeRobot::new().with_topic("/x/robot_state", free_state())),
        None,
        natives,
    )
}

#[tokio::test]
async fn it_passes_on_the_clock_and_the_raw_messages_of_the_robot_it_wraps() {
    use futures::StreamExt as _;
    let robot = FakeRobot::new()
        .with_clock_behind(5000.0)
        .with_raw("/scan", vec![vec![1, 2, 3]]);
    let c = Composite::new(Arc::new(robot), None, Vec::new());
    let behind = nervros_ros::now_s() - c.ros_now_s();
    assert!((behind - 5000.0).abs() < 1.0, "{behind} s behind");
    let mut raw = c.raw("/scan", "sensor_msgs/msg/LaserScan").await.unwrap();
    assert_eq!(raw.next().await, Some(vec![1, 2, 3]));
}

const TREE: &str = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <Timeout msec="5000"><SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/></Timeout>
      <ForceSuccess><RetryUntilSuccessful num_attempts="2"><Timeout msec="5000"><SubTree ID="Look" name="s2_Look" how="{s1_said}"/></Timeout></RetryUntilSuccessful></ForceSuccess>
    </Sequence>
  </BehaviorTree>
</root>"#;

#[test]
fn a_tree_nervros_wrote_reads_as_its_steps_and_their_wrappers() {
    let steps = parse(TREE).unwrap();
    assert_eq!(steps.len(), 2);
    assert_eq!(steps[0].template, "Walk");
    assert_eq!(steps[0].name, "s1_Walk");
    assert_eq!(steps[0].timeout, Some(Duration::from_secs(5)));
    assert_eq!(steps[1].attempts, 2);
    assert!(steps[1].forced);
    assert!(
        steps[0].xml.starts_with("<Timeout msec=\"5000\">"),
        "{}",
        steps[0].xml
    );
    assert_eq!(steps[1].args["how"], "{s1_said}");
}

/// A mission of one native step with a checkpoint after it, and a retry.
const CHECKED: &str = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <RetryUntilSuccessful num_attempts="2"><Sequence name="checked_s1"><Timeout msec="5000"><SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/></Timeout><Checkpoint name="check_s1" step="s1"/></Sequence></RetryUntilSuccessful>
    </Sequence>
  </BehaviorTree>
</root>"#;

#[tokio::test]
async fn a_native_step_that_did_not_do_its_work_runs_again_and_then_fails() {
    let walk = native("Walk", 0, 0.0);
    let c = composite(vec![Arc::clone(&walk) as Arc<dyn NativeSkill>]);
    assert!(parse(CHECKED).unwrap()[0].checked);
    let goal = json!({"mission_id": "m1", "tree_xml": CHECKED, "tree_sha256": sha(CHECKED)});
    let mut mission = c
        .send_goal(EXECUTE, EXECUTE_TYPE, goal, Duration::from_secs(5))
        .await
        .unwrap();
    let answer = |verdict: u8| {
        let request = json!({"mission_id": "m1", "step_id": "s1", "verdict": verdict,
                             "reason": "it stands 2 m short"});
        c.call(CHECKPOINT, "", request, Duration::from_secs(1))
    };
    let mut asked = 0;
    while let Some(feedback) = mission.feedback.recv().await {
        let event = &feedback["events"][0];
        if event["name"] == "check_s1" && event["status"] == 1 {
            asked += 1;
            assert_eq!(feedback["outputs_json"], r#"{"s1_said":"slowly done"}"#);
            assert_eq!(answer(1).await.unwrap()["ok"], true);
        }
    }
    let ended = mission.result.await.unwrap().unwrap().result;
    assert_eq!((asked, walk.runs.load(Ordering::SeqCst)), (2, 2));
    assert_eq!(ended["outcome"], json!(OUTCOME_FAILURE));
    assert_eq!(ended["failed_step_id"], "s1");
    assert_eq!(ended["failure_reason"], "it stands 2 m short");
    assert_eq!(
        answer(0).await.unwrap()["ok"],
        false,
        "nobody waits any more"
    );
}

#[test]
fn what_a_step_handed_on_fills_the_later_ones_and_unknown_keys_go_as_literals() {
    let outputs: Map<String, Value> = [("s1_id".to_owned(), json!("O17"))].into_iter().collect();
    assert_eq!(
        fill(r#"<SubTree ID="P" object_id="{s1_id}"/>"#, &outputs),
        r#"<SubTree ID="P" object_id="O17"/>"#
    );
    let inside = BTreeSet::from(["s2"]);
    assert_eq!(
        unbind(
            r#"<SubTree ID="P" object_id="{s1_id}" got="{s2_got}" x="1"/>"#,
            &inside
        ),
        r#"<SubTree ID="P" object_id="s1_id" got="{s2_got}" x="1"/>"#
    );
}

/// The executor's `RobotState` when nothing runs, which a mission with native steps waits for.
fn free_state() -> Value {
    json!({"mission_id": "", "teleop": false, "can_move": true, "paused": false})
}

/// The `[mission]` config of an executor under `/x`.
fn real_config() -> MissionConfig {
    serde_json::from_value(json!({
        "execute": "/x/execute_mission", "validate": "/x/validate_mission",
        "catalog": "/x/get_catalog", "stop": "/x/stop_all", "state": "/x/robot_state",
        "pause": "/x/pause_mission",
    }))
    .unwrap()
}

fn pick_and_place_catalog() -> Value {
    json!({"catalog_json": json!({"catalog_version": "v1", "skills": [
        {"name": "Pick", "template": "Pick", "max_duration_s": 30.0, "args": [{"name": "item"}],
         "outputs": [{"name": "got"}]},
        {"name": "Place", "template": "Place", "max_duration_s": 30.0, "args": [{"name": "item"}]},
    ]}).to_string()})
}

#[tokio::test]
async fn a_stretch_is_checked_with_its_own_hand_ons_and_earlier_ones_as_literals() {
    let checked = Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
    let seen = Arc::clone(&checked);
    let robot = FakeRobot::new()
        .with_topic("/x/robot_state", free_state())
        .with_service("/x/get_catalog", |_| Ok(pick_and_place_catalog()))
        .with_service("/x/validate_mission", move |r| {
            seen.lock()
                .unwrap()
                .push(r["tree_xml"].as_str().unwrap_or_default().to_owned());
            Ok(json!({"ok": true, "diagnostics_json": "[]", "worst_case_duration_s": 1.0}))
        });
    let c = Composite::new(
        Arc::new(robot),
        Some(real_config()),
        vec![native("Walk", 0, 0.01)],
    );
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/>
      <SubTree ID="Pick" name="s2_Pick" item="{s1_said}" got="{s2_got}"/>
      <SubTree ID="Place" name="s3_Place" item="{s2_got}"/>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let reply = c
        .call(VALIDATE, "", json!({"tree_xml": tree}), CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(reply["ok"], true, "{reply}");
    let sent = checked.lock().unwrap().clone();
    assert_eq!(sent.len(), 1);
    assert!(sent[0].contains(r#"item="s1_said""#), "{}", sent[0]);
    assert!(
        sent[0].contains(r#"got="{s2_got}""#),
        "the output port went: {}",
        sent[0]
    );
    assert!(sent[0].contains(r#"item="{s2_got}""#), "{}", sent[0]);
}

#[tokio::test]
async fn without_the_executors_catalog_no_step_runs_as_a_native() {
    let walk = native("Walk", 0, 0.01);
    let c = Composite::new(
        Arc::new(FakeRobot::new().with_topic("/x/robot_state", free_state())),
        Some(real_config()),
        vec![walk.clone()],
    );
    let reply = c
        .call(VALIDATE, "", json!({"tree_xml": TREE}), CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(reply["ok"], false, "{reply}");
    assert!(
        reply["diagnostics_json"]
            .as_str()
            .unwrap()
            .contains("catalog could not be read"),
        "{reply}"
    );
    let sent = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m7", "tree_xml": TREE}),
            CALL_WAIT,
        )
        .await;
    assert!(sent.is_err());
    assert_eq!(walk.runs.load(Ordering::SeqCst), 0);
}

async fn run(c: &Composite, tree: &str) -> (Value, Vec<Value>) {
    let goal = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m1", "tree_xml": tree}),
            CALL_WAIT,
        )
        .await
        .unwrap();
    let Goal {
        mut feedback,
        mut result,
        ..
    } = goal;
    let mut events = Vec::new();
    // Read as it comes: a long mission's feedback fills its channel.
    let result = loop {
        tokio::select! {
            r = &mut result => break r.unwrap().unwrap().result,
            Some(fb) = feedback.recv() => {
                events.extend(fb["events"].as_array().cloned().unwrap_or_default());
            }
        }
    };
    while let Ok(fb) = feedback.try_recv() {
        events.extend(fb["events"].as_array().cloned().unwrap_or_default());
    }
    (result, events)
}

#[tokio::test]
async fn natives_run_in_order_retry_and_hand_on_without_an_executor() {
    let walk = native("Walk", 0, 0.01);
    let look = native("Look", 1, 0.01);
    let c = composite(vec![walk.clone(), look.clone()]);
    let (result, events) = run(&c, TREE).await;
    assert_eq!(result["outcome"], 0, "{result}");
    assert_eq!(look.runs.load(Ordering::SeqCst), 2, "retried once");
    let handed: Value = serde_json::from_str(result["outputs_json"].as_str().unwrap()).unwrap();
    assert_eq!(handed["s1_said"], "slowly done");
    let statuses: Vec<(String, u64)> = events
        .iter()
        .map(|e| {
            (
                e["name"].as_str().unwrap().to_owned(),
                e["status"].as_u64().unwrap(),
            )
        })
        .collect();
    assert_eq!(statuses[0], ("s1_Walk".to_owned(), 1));
    assert!(
        statuses.contains(&("s2_Look".to_owned(), 3)),
        "the failed try shows"
    );
    assert_eq!(statuses.last().unwrap(), &("s2_Look".to_owned(), 2));
}

#[tokio::test]
async fn a_stop_ends_a_native_step_as_cancelled_and_the_state_names_the_mission() {
    let c = Arc::new(composite(vec![
        native("Walk", 0, 30.0),
        native("Look", 0, 0.01),
    ]));
    let goal = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m2", "tree_xml": TREE}),
            CALL_WAIT,
        )
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(50)).await;
    let state = c
        .latest_fresh(STATE, "", CALL_WAIT, CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(state["mission_id"], "m2");
    assert_eq!(state["mission_step"], "s1_Walk");
    assert_eq!(state["can_move"], true);
    let stopped = c
        .call(STOP, "", json!({"reason": "test"}), CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(stopped["ok"], true);
    let result = goal.result.await.unwrap().unwrap().result;
    assert_eq!(result["outcome"], u64::from(OUTCOME_CANCELED), "{result}");
    assert_eq!(result["failed_step_id"], "s1");
    let idle = c
        .latest_fresh(STATE, "", CALL_WAIT, CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(idle["mission_id"], "");
}

#[test]
fn the_executors_feedback_carries_what_was_handed_on_before_its_stretch() {
    let Value::Object(before) = json!({"s1_target_id": "O17"}) else {
        unreachable!()
    };
    let fb = json!({"elapsed_s": 2.0, "outputs_json": r#"{"s2_object_id": "mug_4"}"#});
    let passed = passed_on(fb, 10.0, &before);
    assert_eq!(passed["elapsed_s"], 12.0);
    let all: Value = serde_json::from_str(passed["outputs_json"].as_str().unwrap()).unwrap();
    assert_eq!(all, json!({"s1_target_id": "O17", "s2_object_id": "mug_4"}));
    let first = json!({"elapsed_s": 1.0});
    assert_eq!(passed_on(first.clone(), 0.0, &Map::new()), first);
}

#[tokio::test]
async fn a_skill_that_needs_no_checkpoint_gets_none() {
    let skill = |name: &str, checkpoint: Value| json!({"name": name, "template": name, "max_duration_s": 30.0, "checkpoint": checkpoint});
    let catalog = json!({"catalog_version": "v1", "skills": [
        skill("Pick", Value::Null), skill("Wave", json!(false))]});
    let robot = FakeRobot::new().with_service("/x/get_catalog", move |_| {
        Ok(json!({"catalog_json": catalog.to_string()}))
    });
    let real = MissionConfig {
        checkpoint: Some("/x/checkpoint".to_owned()),
        ..real_config()
    };
    let c = Composite::new(Arc::new(robot), Some(real), Vec::new());
    let reply = c.call(CATALOG, "", json!({}), CALL_WAIT).await.unwrap();
    let served: Value = serde_json::from_str(reply["catalog_json"].as_str().unwrap()).unwrap();
    assert_eq!(served["skills"][0]["checkpoint"], true);
    assert_eq!(served["skills"][1]["checkpoint"], false);
}

#[tokio::test]
async fn the_catalog_holds_the_natives_and_a_step_missing_an_argument_is_refused() {
    let c = composite(vec![native("Walk", 0, 0.01)]);
    let reply = c.call(CATALOG, "", json!({}), CALL_WAIT).await.unwrap();
    let catalog =
        crate::mission::catalog::Catalog::parse(reply["catalog_json"].as_str().unwrap()).unwrap();
    assert!(catalog.skill("Walk").is_some());
    let bad = TREE.replace(r#" how="slowly""#, "");
    let checked = c
        .call(VALIDATE, "", json!({"tree_xml": bad}), CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(checked["ok"], false);
    assert!(
        checked["diagnostics_json"]
            .as_str()
            .unwrap()
            .contains("needs `how`"),
        "{checked}"
    );
}

#[test]
fn arguments_are_checked_as_the_catalog_writes_them() {
    let degrees = json!({"name": "degrees", "format": "number", "min": -180, "max": 180});
    assert_eq!(arg_problem(&degrees, "90"), None);
    assert_eq!(arg_problem(&degrees, "{s1_turn}"), None);
    assert!(
        arg_problem(&degrees, "270")
            .unwrap()
            .contains("from -180 to 180")
    );
    assert!(arg_problem(&degrees, "left").unwrap().contains("a number"));
    let way = json!({"name": "direction", "enum": ["forward", "backward"]});
    assert!(
        arg_problem(&way, "sideways")
            .unwrap()
            .contains("forward, backward")
    );
    let station = json!({"name": "station", "format": "station"});
    assert_eq!(arg_problem(&station, "1;2;0.5"), None);
    assert!(arg_problem(&station, "1;2").is_some());
    assert!(arg_problem(&station, "1;x;2").is_some());
}

#[tokio::test]
async fn native_steps_preview_themselves_under_their_step_ids() {
    let c = composite(vec![native("Walk", 0, 0.01), native("Look", 0, 0.01)]);
    let reply = c
        .call(PREVIEW, "", json!({"tree_xml": TREE}), CALL_WAIT)
        .await
        .unwrap();
    let steps = crate::mission::preview::parse(&reply).unwrap();
    let seen: Vec<(&str, &str)> = steps
        .iter()
        .map(|s| (s.id.as_str(), s.note.as_str()))
        .collect();
    // The second step's `how` is what the first hands on, known only as it runs: shown as is.
    assert_eq!(seen, [("s1", "Walk slowly"), ("s2", "Look {s1_said}")]);
}

#[tokio::test]
async fn a_mixed_plan_sends_its_executor_stretch_with_what_the_natives_handed_on() {
    use nervros_ros::fake::ScriptedRun;
    use nervros_ros::{GoalResult, GoalStatus};
    let sent = Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
    let seen = Arc::clone(&sent);
    let catalog = json!({"catalog_version": "v1", "skills": [{"name": "Pick", "template": "Pick",
        "max_duration_s": 30.0, "args": [{"name": "item"}], "outputs": [{"name": "got"}]}]});
    let robot = FakeRobot::new()
        .with_topic("/x/robot_state", free_state())
        .with_service("/x/get_catalog", move |_| {
            Ok(json!({"catalog_json": catalog.to_string()}))
        })
        .with_action("/x/execute_mission", move |goal| {
            let tree = goal["tree_xml"].as_str().unwrap_or_default().to_owned();
            seen.lock().unwrap().push(tree);
            ScriptedRun {
                result: Ok(GoalResult {
                    status: GoalStatus::Succeeded,
                    result: json!({"outcome": 0, "outputs_json": "{\"s2_got\": \"O17\"}"}),
                }),
                ..ScriptedRun::default()
            }
        });
    let real = real_config();
    let c = Composite::new(Arc::new(robot), Some(real), vec![native("Walk", 0, 0.01)]);
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/>
      <SubTree ID="Pick" name="s2_Pick" item="{s1_said}" got="{s2_got}"/>
      <SubTree ID="Walk" name="s3_Walk" how="{s2_got}" said="{s3_said}"/>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let (result, _) = run(&c, tree).await;
    assert_eq!(result["outcome"], 0, "{result}");
    let sent = sent.lock().unwrap().clone();
    assert_eq!(sent.len(), 1, "one stretch went to the executor");
    assert!(sent[0].contains(r#"item="slowly done""#), "{}", sent[0]);
    assert!(sent[0].contains(r#"got="{s2_got}""#), "{}", sent[0]);
    assert!(!sent[0].contains("s1_Walk"), "{}", sent[0]);
    let handed: Value = serde_json::from_str(result["outputs_json"].as_str().unwrap()).unwrap();
    assert_eq!(handed["s3_said"], "O17 done");
}

/// A composite over an executor whose missions end with `result`, recording each tree it is sent.
fn with_executor(
    result: Value,
    natives: Vec<Arc<dyn NativeSkill>>,
) -> (Composite, Arc<std::sync::Mutex<Vec<String>>>) {
    use nervros_ros::fake::ScriptedRun;
    use nervros_ros::{GoalResult, GoalStatus};
    let sent = Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
    let seen = Arc::clone(&sent);
    let catalog = json!({"catalog_version": "v1", "skills": [{"name": "Pick", "template": "Pick",
        "max_duration_s": 30.0, "args": [{"name": "item"}]}]});
    let robot = FakeRobot::new()
        .with_topic("/x/robot_state", free_state())
        .with_service("/x/get_catalog", move |_| {
            Ok(json!({"catalog_json": catalog.to_string()}))
        })
        .with_action("/x/execute_mission", move |goal| {
            let tree = goal["tree_xml"].as_str().unwrap_or_default().to_owned();
            seen.lock().unwrap().push(tree);
            ScriptedRun {
                result: Ok(GoalResult {
                    status: GoalStatus::Succeeded,
                    result: result.clone(),
                }),
                ..ScriptedRun::default()
            }
        });
    let real = real_config();
    (Composite::new(Arc::new(robot), Some(real), natives), sent)
}

#[tokio::test]
async fn a_native_walk_borrows_the_base_from_the_executor_and_gives_it_back() {
    let lends = Arc::new(std::sync::Mutex::new(Vec::<Value>::new()));
    let (asked, kept) = (
        Arc::clone(&lends),
        Arc::new(std::sync::atomic::AtomicBool::new(false)),
    );
    let refuse = Arc::clone(&kept);
    let catalog = json!({"catalog_version": "v1", "skills": []});
    let robot = FakeRobot::new()
        .with_topic("/x/robot_state", free_state())
        .with_service("/x/get_catalog", move |_| {
            Ok(json!({"catalog_json": catalog.to_string()}))
        })
        .with_service("/x/lend", move |r| {
            asked.lock().unwrap().push(r.clone());
            let granted = !(r["lend"] == true && refuse.load(Ordering::SeqCst));
            Ok(json!({"granted": granted, "reason": "the robot can no longer walk"}))
        });
    let mut real = real_config();
    real.lend = Some("/x/lend".to_owned());
    let walk = native("Walk", 0, 0.01);
    let c = Composite::new(Arc::new(robot), Some(real), vec![walk.clone()]);
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let (result, _) = run(&c, tree).await;
    assert_eq!(result["outcome"], 0, "{result}");
    let asked: Vec<(Value, Value)> = lends
        .lock()
        .unwrap()
        .iter()
        .map(|r| (r["lend"].clone(), r["resources"].clone()))
        .collect();
    assert_eq!(
        asked,
        [
            (json!(true), json!(["base"])),
            (json!(false), json!(["base"]))
        ],
        "borrowed for the walk, and back before the mission goes on"
    );
    kept.store(true, Ordering::SeqCst);
    let (result, _) = run(&c, tree).await;
    assert_eq!(result["outcome"], OUTCOME_FAILURE, "{result}");
    assert!(
        result["failure_reason"]
            .as_str()
            .unwrap()
            .contains("kept the base"),
        "{result}"
    );
    assert_eq!(
        walk.runs.load(Ordering::SeqCst),
        1,
        "no walk without the base"
    );
}

/// The composite over an executor that lends the base for `lends` requests and then no more, with
/// a walk of 65 s; and the requests it had.
fn lending(lends: usize) -> (Composite, Arc<std::sync::Mutex<Vec<bool>>>) {
    let asked = Arc::new(std::sync::Mutex::new(Vec::new()));
    let heard = Arc::clone(&asked);
    let catalog = json!({"catalog_version": "v1", "skills": []});
    let robot = FakeRobot::new()
        .with_topic("/x/robot_state", free_state())
        .with_service("/x/get_catalog", move |_| {
            Ok(json!({"catalog_json": catalog.to_string()}))
        })
        .with_service("/x/lend", move |r| {
            let mut heard = heard.lock().unwrap();
            heard.push(r["lend"] == true);
            Ok(json!({"granted": heard.len() <= lends, "reason": "the robot has fallen"}))
        });
    let mut real = real_config();
    real.lend = Some("/x/lend".to_owned());
    let walk = native("Walk", 0, 65.0);
    (
        Composite::new(Arc::new(robot), Some(real), vec![walk]),
        asked,
    )
}

const LONG_WALK: &str = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/>
    </Sequence>
  </BehaviorTree>
</root>"#;

#[tokio::test(start_paused = true)]
async fn a_long_native_walk_keeps_the_base_lent() {
    let (c, asked) = lending(usize::MAX);
    let (result, _) = run(&c, LONG_WALK).await;
    assert_eq!(result["outcome"], 0, "{result}");
    tokio::time::sleep(Duration::from_secs(1)).await;
    assert_eq!(*asked.lock().unwrap(), [true, true, true, false]);
}

#[tokio::test(start_paused = true)]
async fn a_base_the_executor_takes_back_ends_the_walk() {
    let (c, asked) = lending(1);
    let (result, _) = run(&c, LONG_WALK).await;
    assert_eq!(result["outcome"], OUTCOME_CANCELED, "{result}");
    let why = result["failure_reason"].as_str().unwrap();
    assert!(
        why.contains("took the base back: the robot has fallen"),
        "{why}"
    );
    tokio::time::sleep(Duration::from_secs(1)).await;
    assert_eq!(*asked.lock().unwrap(), [true, true, false]);
}

/// A walk that never arrives, whose server takes 200 ms to let go of its goal.
struct Endless {
    robot: Arc<FakeRobot>,
    goals: Arc<Goals>,
}

/// Keeps a goal open for a while after it was dropped, as a slow cancel does.
struct LetsGoLate(Option<crate::integrations::Tracked>);

impl Drop for LetsGoLate {
    fn drop(&mut self) {
        let open = self.0.take();
        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(200)).await;
            drop(open);
        });
    }
}

#[async_trait]
impl NativeSkill for Endless {
    fn skill(&self) -> Value {
        json!({"name": "Walk", "description": "never arrives", "args": [{"name": "how"}],
               "resources": ["base"], "max_duration_s": 0.2, "template": "Walk"})
    }

    async fn run(
        &self,
        _args: &BTreeMap<String, String>,
        _ctl: &Control,
    ) -> Result<BTreeMap<String, String>, crate::integrations::Failed> {
        let goal = self.robot.send_goal("/walk", "t", json!({}), CALL_WAIT);
        let goal = goal.await.unwrap();
        let _open = LetsGoLate(Some(self.goals.track("/walk", &goal)));
        std::future::pending().await
    }
}

#[tokio::test]
async fn a_walk_that_ran_out_of_time_keeps_the_base_until_its_goal_has_ended() {
    let goals = Arc::new(Goals::default());
    let still_open = Arc::new(std::sync::Mutex::new(Vec::new()));
    let (asked, open) = (Arc::clone(&still_open), Arc::clone(&goals));
    let catalog = json!({"catalog_version": "v1", "skills": []});
    let robot = FakeRobot::new()
        .with_topic("/x/robot_state", free_state())
        .with_service("/x/get_catalog", move |_| {
            Ok(json!({"catalog_json": catalog.to_string()}))
        })
        .with_action("/walk", |_| nervros_ros::fake::ScriptedRun {
            step: Duration::from_hours(1),
            ..nervros_ros::fake::ScriptedRun::default()
        })
        .with_service("/x/lend", move |r| {
            if r["lend"] == false {
                asked.lock().unwrap().push(open.open().len());
            }
            Ok(json!({"granted": true}))
        });
    let robot = Arc::new(robot);
    let real = MissionConfig {
        lend: Some("/x/lend".to_owned()),
        ..real_config()
    };
    let walk = Arc::new(Endless {
        robot: Arc::clone(&robot),
        goals: Arc::clone(&goals),
    });
    let c = Composite::new(robot, Some(real), vec![walk]).with_goals(goals);
    let tree = LONG_WALK.replace(r#" said="{s1_said}""#, "");
    let (result, _) = run(&c, &tree).await;
    assert_eq!(result["outcome"], OUTCOME_TIMEOUT, "{result}");
    assert_eq!(
        *still_open.lock().unwrap(),
        [0],
        "given back after the goal"
    );
}

#[tokio::test]
async fn a_plan_runs_only_on_the_catalog_it_was_approved_against() {
    let walk = native("Walk", 0, 0.01);
    let (c, sent) = with_executor(json!({"outcome": 0, "outputs_json": "{}"}), vec![walk]);
    let merged = c.call(CATALOG, "", json!({}), CALL_WAIT).await.unwrap();
    let approved = merged["catalog_version"].as_str().unwrap().to_owned();
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Pick" name="s1_Pick" item="cup"/>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let stale = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m8", "tree_xml": tree, "catalog_version": "older"}),
            CALL_WAIT,
        )
        .await;
    assert!(
        stale.is_err_and(|e| e.to_string().contains("skills changed")),
        "a plan approved against other skills does not run"
    );
    assert!(sent.lock().unwrap().is_empty());
    let goal = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m9", "tree_xml": tree, "catalog_version": approved}),
            CALL_WAIT,
        )
        .await
        .unwrap();
    let _ = goal.result.await;
    assert_eq!(sent.lock().unwrap().len(), 1, "the executor got it");
}

#[tokio::test]
async fn a_failed_executor_stretch_ends_the_mission_there() {
    let walk = native("Walk", 0, 0.01);
    let failed = json!({"outcome": OUTCOME_FAILURE, "failed_node": "s2_Pick",
        "failed_step_id": "s2", "failure_reason": "the grasp slipped", "outputs_json": "{}"});
    let (c, sent) = with_executor(failed, vec![walk.clone()]);
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/>
      <SubTree ID="Pick" name="s2_Pick" item="{s1_said}"/>
      <SubTree ID="Walk" name="s3_Walk" how="again" said="{s3_said}"/>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let (result, _) = run(&c, tree).await;
    assert_eq!(result["outcome"], OUTCOME_FAILURE, "{result}");
    assert_eq!(result["failure_reason"], "the grasp slipped");
    assert_eq!(sent.lock().unwrap().len(), 1);
    assert_eq!(walk.runs.load(Ordering::SeqCst), 1, "s3 never ran");
}

#[tokio::test]
async fn a_stretch_the_executor_did_not_take_is_no_failure_of_the_plan() {
    let robot = FakeRobot::new()
        .with_topic("/x/robot_state", free_state())
        .with_service("/x/get_catalog", |_| {
            Ok(
                json!({"catalog_json": json!({"catalog_version": "v1", "skills": [
                {"name": "Pick", "template": "Pick", "max_duration_s": 30.0,
                 "args": [{"name": "item"}]}]}).to_string()}),
            )
        });
    let c = Composite::new(
        Arc::new(robot),
        Some(real_config()),
        vec![native("Walk", 0, 0.01)],
    );
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/>
      <SubTree ID="Pick" name="s2_Pick" item="{s1_said}"/>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let goal = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m1", "tree_xml": tree}),
            CALL_WAIT,
        )
        .await
        .unwrap();
    let ended = goal.result.await.unwrap();
    assert!(
        matches!(&ended, Err(RosError::Rejected(why)) if why.contains("did not take its steps")),
        "{ended:?}"
    );
}

#[tokio::test(start_paused = true)]
async fn a_native_step_stops_when_the_executor_hands_the_base_to_teleop() {
    let fake = Arc::new(
        FakeRobot::new()
            .with_topic("/x/robot_state", free_state())
            .with_service("/x/get_catalog", |_| {
                Ok(
                    json!({"catalog_json": json!({"catalog_version": "v1", "skills": []})
                    .to_string()}),
                )
            }),
    );
    let c = Composite::new(
        Arc::clone(&fake) as Arc<dyn RobotPort>,
        Some(real_config()),
        vec![native("Walk", 0, 30.0)],
    );
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let goal = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m1", "tree_xml": tree}),
            CALL_WAIT,
        )
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(1500)).await;
    let mut teleop = free_state();
    teleop["teleop"] = json!(true);
    fake.set_topic("/x/robot_state", teleop);
    let ended = goal.result.await.unwrap().unwrap().result;
    assert_eq!(ended["outcome"], OUTCOME_CANCELED, "{ended}");
    assert!(
        ended["failure_reason"]
            .as_str()
            .is_some_and(|r| r.contains("driven by hand")),
        "{ended}"
    );
}

#[tokio::test]
async fn a_native_step_is_paused_and_resumed_through_the_composite() {
    let c = Arc::new(composite(vec![
        native("Walk", 0, 0.5),
        native("Look", 0, 0.01),
    ]));
    let _goal = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m3", "tree_xml": TREE}),
            CALL_WAIT,
        )
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(50)).await;
    let paused = c
        .call(PAUSE, "", json!({"pause": true}), CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(paused["ok"], true, "{paused}");
    let state = c
        .latest_fresh(STATE, "", CALL_WAIT, CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(state["paused"], true);
    let resumed = c
        .call(PAUSE, "", json!({"pause": false}), CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(resumed["message"], "resumed");
    let state = c
        .latest_fresh(STATE, "", CALL_WAIT, CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(state["paused"], false);
}

#[tokio::test]
async fn a_failed_native_step_ends_a_mixed_mission_before_its_executor_stretch() {
    let walk = native("Walk", 9, 0.01);
    let (c, sent) = with_executor(json!({"outcome": 0, "outputs_json": "{}"}), vec![walk]);
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/>
      <SubTree ID="Pick" name="s2_Pick" item="{s1_said}"/>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let (result, _) = run(&c, tree).await;
    assert_eq!(result["outcome"], OUTCOME_FAILURE, "{result}");
    assert_eq!(result["failed_step_id"], "s1");
    assert!(
        sent.lock().unwrap().is_empty(),
        "the executor's stretch never went out"
    );
}

#[tokio::test]
async fn pause_and_stop_in_an_executor_stretch_go_to_the_executor() {
    use nervros_ros::fake::ScriptedRun;
    use nervros_ros::{GoalResult, GoalStatus};
    let asked = Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
    let (pause_log, stop_log) = (Arc::clone(&asked), Arc::clone(&asked));
    let catalog = json!({"catalog_version": "v1", "skills": [{"name": "Pick", "template": "Pick",
        "max_duration_s": 30.0, "args": [{"name": "item"}]}]});
    let robot = FakeRobot::new()
        .with_topic("/x/robot_state", free_state())
        .with_service("/x/get_catalog", move |_| {
            Ok(json!({"catalog_json": catalog.to_string()}))
        })
        .with_service("/x/pause_mission", move |r| {
            pause_log
                .lock()
                .unwrap()
                .push(format!("pause {}", r["pause"]));
            Ok(json!({"ok": true, "message": "paused"}))
        })
        .with_service("/x/stop_all", move |_| {
            stop_log.lock().unwrap().push("stop".to_owned());
            Ok(json!({"ok": true, "message": "stopped", "state_after": "stopped"}))
        })
        // The executor's stretch runs a while; the stop cancels it, with no result of its own.
        .with_action("/x/execute_mission", |_| ScriptedRun {
            feedback: vec![json!({}); 10],
            step: Duration::from_millis(30),
            result: Ok(GoalResult {
                status: GoalStatus::Succeeded,
                result: json!({"outcome": OUTCOME_SUCCESS, "outputs_json": "{}"}),
            }),
            ..ScriptedRun::default()
        });
    let real = real_config();
    let walk = native("Walk", 0, 0.01);
    let c = Composite::new(Arc::new(robot), Some(real), vec![walk.clone()]);
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Pick" name="s1_Pick" item="mug"/>
      <SubTree ID="Walk" name="s2_Walk" how="away" said="{s2_said}"/>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let goal = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m4", "tree_xml": tree}),
            CALL_WAIT,
        )
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(60)).await;
    let paused = c
        .call(PAUSE, "", json!({"pause": true}), CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(paused["ok"], true, "{paused}");
    c.call(STOP, "", json!({"reason": "test"}), CALL_WAIT)
        .await
        .unwrap();
    let result = goal.result.await.unwrap().unwrap().result;
    assert_eq!(result["outcome"], u64::from(OUTCOME_CANCELED), "{result}");
    assert_eq!(result["failure_reason"], "stopped: test");
    assert_eq!(*asked.lock().unwrap(), ["pause true", "stop"]);
    assert_eq!(
        walk.runs.load(Ordering::SeqCst),
        0,
        "the native step after the stop never ran"
    );
}

#[tokio::test]
async fn a_mission_of_executor_skills_alone_is_paused_by_the_executor() {
    let asked = Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
    let log = Arc::clone(&asked);
    let robot = FakeRobot::new()
        .with_topic("/x/robot_state", free_state())
        .with_service("/x/pause_mission", move |r| {
            log.lock().unwrap().push(format!("pause {}", r["pause"]));
            Ok(json!({"ok": true, "message": "paused"}))
        });
    let real = real_config();
    // The executor runs such a mission without the composite, so nothing runs here.
    let c = Composite::new(Arc::new(robot), Some(real), Vec::new());
    let paused = c
        .call(PAUSE, "", json!({"pause": true}), CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(paused["ok"], true, "{paused}");
    assert_eq!(*asked.lock().unwrap(), ["pause true"]);
    let none = composite(Vec::new())
        .call(PAUSE, "", json!({"pause": true}), CALL_WAIT)
        .await
        .unwrap();
    assert_eq!(none["message"], "no mission is running", "{none}");
}

#[tokio::test]
async fn a_stop_while_the_executor_takes_its_stretch_cancels_the_stretch() {
    use nervros_ros::fake::ScriptedRun;
    use nervros_ros::{GoalResult, GoalStatus};
    let robot = FakeRobot::new()
        .with_topic("/x/robot_state", free_state())
        .with_latency(Duration::from_millis(200))
        .with_service("/x/get_catalog", |_| Ok(pick_and_place_catalog()))
        .with_service("/x/stop_all", |_| {
            Ok(json!({"ok": true, "message": "stopped", "state_after": "stopped"}))
        })
        // Two seconds of work, unless cancelled.
        .with_action("/x/execute_mission", |_| ScriptedRun {
            feedback: vec![json!({}); 20],
            step: Duration::from_millis(100),
            result: Ok(GoalResult {
                status: GoalStatus::Succeeded,
                result: json!({"outcome": OUTCOME_SUCCESS, "outputs_json": "{}"}),
            }),
            ..ScriptedRun::default()
        });
    let c = Composite::new(
        Arc::new(robot),
        Some(real_config()),
        vec![native("Walk", 0, 0.01)],
    );
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <SubTree ID="Pick" name="s1_Pick" item="mug"/>
      <SubTree ID="Walk" name="s2_Walk" how="away" said="{s2_said}"/>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let goal = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m5", "tree_xml": tree}),
            CALL_WAIT,
        )
        .await
        .unwrap();
    // The stretch's goal is still on its way to the executor.
    tokio::time::sleep(Duration::from_millis(50)).await;
    let stopped = Instant::now();
    c.call(STOP, "", json!({"reason": "test"}), CALL_WAIT)
        .await
        .unwrap();
    let result = goal.result.await.unwrap().unwrap().result;
    assert_eq!(result["outcome"], u64::from(OUTCOME_CANCELED), "{result}");
    assert!(
        stopped.elapsed() < Duration::from_secs(1),
        "the stretch ran on for {:?}",
        stopped.elapsed()
    );
}

#[tokio::test]
async fn a_pause_does_not_count_against_a_native_steps_time() {
    let c = Arc::new(composite(vec![native("Walk", 0, 0.4)]));
    let tree = r#"<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">
    <Sequence name="mission">
      <Timeout msec="300"><SubTree ID="Walk" name="s1_Walk" how="slowly" said="{s1_said}"/></Timeout>
    </Sequence>
  </BehaviorTree>
</root>"#;
    let goal = c
        .send_goal(
            EXECUTE,
            EXECUTE_TYPE,
            json!({"mission_id": "m6", "tree_xml": tree}),
            CALL_WAIT,
        )
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(50)).await;
    c.call(PAUSE, "", json!({"pause": true}), CALL_WAIT)
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(300)).await;
    c.call(PAUSE, "", json!({"pause": false}), CALL_WAIT)
        .await
        .unwrap();
    let result = goal.result.await.unwrap().unwrap().result;
    assert_eq!(result["outcome"], u64::from(OUTCOME_SUCCESS), "{result}");
}
