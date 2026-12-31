//! The composite executor: the robot's own executor, when it has one, together with the motions
//! NervROS's integrations run themselves, behind the executor contract.
//!
//! [`super::Missions`] talks to it as to any executor. A tree of the executor's skills alone goes to
//! the executor unchanged. A tree with native steps runs here, step by step: each run of executor
//! steps goes to the executor as a mission of its own, with the step elements copied as they are,
//! so their names, and the step ids the feedback carries, stay the plan's; native steps run in this
//! process, inside their `Timeout`, `RetryUntilSuccessful` and `ForceSuccess`. What a step hands on
//! goes into the arguments of the steps after it before they are sent.

use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::fmt::Write as _;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use async_trait::async_trait;
use futures::FutureExt as _;
use futures::future::BoxFuture;
use futures::stream::BoxStream;
use nervros_ros::{
    CancelFn, Frame, Goal, GoalResult, GoalStatus, Graph, GraphDetail, NodeEntities, Publisher,
    RobotPort, RosError, TfLink, TopicEndpoints, Transform,
};
use serde_json::{Map, Value, json};
use sha2::{Digest, Sha256};
use tokio::sync::{mpsc, oneshot, watch};

use crate::builtins::triple;
use crate::integrations::{Control, Failed, Goals, NativeSkill};
use crate::profile::{MissionConfig, PlanChecks, TurnSkill, WalkSkill};

/// The composite's own services, in place of the executor's.
pub(crate) const EXECUTE: &str = "/nervros/composite/execute_mission";
const VALIDATE: &str = "/nervros/composite/validate_mission";
const CATALOG: &str = "/nervros/composite/get_catalog";
const STOP: &str = "/nervros/composite/stop_all";
const PAUSE: &str = "/nervros/composite/pause_mission";
const STATE: &str = "/nervros/composite/robot_state";
const PREVIEW: &str = "/nervros/composite/preview_mission";
const CHECKPOINT: &str = "/nervros/composite/checkpoint";
const EXECUTE_TYPE: &str = "nervros_interfaces/action/ExecuteMission";
const STATE_TYPE: &str = "nervros_interfaces/msg/RobotState";
const CALL_WAIT: Duration = Duration::from_secs(10);
const LEND_TYPE: &str = "nervros_interfaces/srv/LendResources";
/// Where the merged catalog says which version of the executor's own it was made from.
const EXECUTOR_VERSION: &str = "executor_catalog_version";
/// The longest a native step may stay paused before its mission ends, as the executor's own
/// `max_pause_s` ends one of its missions.
const MAX_PAUSE: Duration = Duration::from_mins(10);
/// Lent for the step's runs and this much more, for a pause the deadline moves on by.
const LEND_MARGIN_S: f64 = 60.0;
/// How often a lent base is asked for again while its step runs: an executor may lend it for less
/// time than was asked for.
const LEND_AGAIN: Duration = Duration::from_secs(30);
/// The longest a checkpoint after a native step waits for its answer, as the executor's
/// `checkpoint_wait_s`: without one nobody could tell, and the mission goes on.
const CHECKPOINT_WAIT: Duration = Duration::from_secs(10);
/// How often a native step's progress goes out while it runs.
const TICK: Duration = Duration::from_secs(1);
/// `NodeEvent` statuses.
const RUNNING: u8 = 1;
const SUCCESS: u8 = 2;
const FAILURE: u8 = 3;
/// `ExecuteMission` outcomes.
const OUTCOME_SUCCESS: u8 = 0;
const OUTCOME_FAILURE: u8 = 1;
const OUTCOME_CANCELED: u8 = 2;
const OUTCOME_TIMEOUT: u8 = 3;
const OUTCOME_REJECTED: u8 = 4;

/// The `[mission]` config [`super::Missions`] uses with the composite: its own services in place of
/// the executor's, the rest as the robot's executor has it; checks of the natives' turn and walk
/// when the robot gives none.
pub(crate) fn config(real: Option<&MissionConfig>) -> MissionConfig {
    let checks = real.map_or_else(
        || PlanChecks {
            turn: Some(TurnSkill {
                skill: "TurnInPlace".to_owned(),
                degrees: "degrees".to_owned(),
                positive_left: true,
            }),
            walk: Some(WalkSkill {
                skill: "WalkStraight".to_owned(),
                metres: "distance_m".to_owned(),
                direction: "direction".to_owned(),
                max_m: 2.0,
            }),
            arm: None,
        },
        |r| r.checks.clone(),
    );
    MissionConfig {
        execute: EXECUTE.to_owned(),
        validate: VALIDATE.to_owned(),
        catalog: CATALOG.to_owned(),
        stop: STOP.to_owned(),
        pause: Some(PAUSE.to_owned()),
        checkpoint: Some(CHECKPOINT.to_owned()),
        // Native steps preview themselves, with or without the executor's preview.
        preview: Some(PREVIEW.to_owned()),
        define_skill: real.and_then(|r| r.define_skill.clone()),
        forget_skill: real.and_then(|r| r.forget_skill.clone()),
        state: STATE.to_owned(),
        hands: real.map(|r| r.hands.clone()).unwrap_or_default(),
        max_replans: real.map_or(2, |r| r.max_replans),
        heartbeat: real.and_then(|r| r.heartbeat.clone()),
        heartbeat_timeout_s: real.map_or(2.0, |r| r.heartbeat_timeout_s),
        teleop: real.and_then(|r| r.teleop.clone()),
        teleop_cmd: real.and_then(|r| r.teleop_cmd.clone()),
        teleop_speed: real.map_or([0.5, 0.3, 0.8], |r| r.teleop_speed),
        lend: real.and_then(|r| r.lend.clone()),
        signals: real.map(|r| r.signals.clone()).unwrap_or_default(),
        checks,
    }
}

/// One step of a mission tree.
#[derive(Debug, Clone, PartialEq)]
struct TreeStep {
    /// The step's element, wrappers and all, as written.
    xml: String,
    /// The macro or native skill it runs.
    template: String,
    /// `sN_Skill`.
    name: String,
    /// Its attributes but `ID` and `name`.
    args: BTreeMap<String, String>,
    timeout: Option<Duration>,
    attempts: u32,
    forced: bool,
    /// The mission waits after it for its work to be judged.
    checked: bool,
}

/// The steps of a tree NervROS wrote.
fn parse(tree: &str) -> Result<Vec<TreeStep>, String> {
    let doc = roxmltree::Document::parse(tree)
        .map_err(|e| format!("the mission tree is not XML: {e}"))?;
    let sequence = doc
        .descendants()
        .find(|n| n.has_tag_name("Sequence") && n.attribute("name") == Some("mission"))
        .ok_or("the mission tree has no mission sequence")?;
    let mut steps = Vec::new();
    for child in sequence.children().filter(roxmltree::Node::is_element) {
        let (mut timeout, mut attempts, mut forced, mut checked) = (None, 1, false, false);
        let mut node = child;
        loop {
            match node.tag_name().name() {
                "Timeout" => {
                    timeout = node
                        .attribute("msec")
                        .and_then(|m| m.parse().ok())
                        .map(Duration::from_millis);
                }
                "RetryUntilSuccessful" => {
                    attempts = node
                        .attribute("num_attempts")
                        .and_then(|a| a.parse().ok())
                        .unwrap_or(1);
                }
                "ForceSuccess" => forced = true,
                // The step itself, then its checkpoint.
                "Sequence" => checked = node.children().any(|c| c.has_tag_name("Checkpoint")),
                "SubTree" => break,
                other => return Err(format!("a mission step may not be a `{other}`")),
            }
            node = node
                .children()
                .find(roxmltree::Node::is_element)
                .ok_or("a mission step wraps nothing")?;
        }
        let args = node
            .attributes()
            .filter(|a| a.name() != "ID" && a.name() != "name")
            .map(|a| (a.name().to_owned(), a.value().to_owned()))
            .collect();
        steps.push(TreeStep {
            xml: tree[child.range()].to_owned(),
            template: node.attribute("ID").unwrap_or_default().to_owned(),
            name: node.attribute("name").unwrap_or_default().to_owned(),
            args,
            timeout,
            attempts,
            forced,
            checked,
        });
    }
    Ok(steps)
}

/// A tree of these step elements, as NervROS writes one.
fn tree_of(steps: &[String]) -> String {
    let mut body = String::new();
    for s in steps {
        let _ = writeln!(body, "      {s}");
    }
    format!(
        "<root BTCPP_format=\"4\" main_tree_to_execute=\"Mission\">\n  \
         <BehaviorTree ID=\"Mission\">\n    <Sequence name=\"mission\">\n{body}    </Sequence>\n  \
         </BehaviorTree>\n</root>\n"
    )
}

fn sha(text: &str) -> String {
    format!("{:x}", Sha256::digest(text.as_bytes()))
}

/// `{key}` in a step's element, filled with what an earlier step handed on under `key`.
fn fill(xml: &str, outputs: &Map<String, Value>) -> String {
    let mut out = xml.to_owned();
    for (key, value) in outputs {
        let text = value
            .as_str()
            .map_or_else(|| value.to_string(), str::to_owned);
        out = out.replace(
            &format!("=\"{{{key}}}\""),
            &format!("=\"{}\"", super::plan::xml_attr(&text)),
        );
    }
    out
}

/// What is wrong with `value` for the catalog argument `arg`, as an executor would check it; a
/// key an earlier step hands on is checked when it is filled in.
fn arg_problem(arg: &Value, value: &str) -> Option<String> {
    let value = value.trim();
    if value.starts_with('{') && value.ends_with('}') {
        return None;
    }
    let choices: Vec<&str> = arg["enum"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
        .collect();
    if !choices.is_empty() && !choices.contains(&value) {
        return Some(format!("must be one of {}", choices.join(", ")));
    }
    let number = |v: &str| v.parse::<f64>().ok().filter(|n| n.is_finite());
    match arg["format"].as_str().unwrap_or_default() {
        "number" => {
            let Some(n) = number(value) else {
                return Some("must be a number".to_owned());
            };
            let (min, max) = (arg["min"].as_f64(), arg["max"].as_f64());
            (min.is_some_and(|m| n < m) || max.is_some_and(|m| n > m)).then(|| {
                format!(
                    "must be from {} to {}",
                    min.unwrap_or(f64::MIN),
                    max.unwrap_or(f64::MAX)
                )
            })
        }
        "station" => triple(value)
            .is_none()
            .then(|| "must be x;y;yaw".to_owned()),
        _ => None,
    }
}

/// The mission the composite runs.
struct Running {
    id: String,
    /// The step running here, empty while the executor runs one.
    step: String,
    stop: watch::Sender<bool>,
    /// Why it was stopped, as the stop said.
    stopped_for: String,
    paused: watch::Sender<bool>,
    /// The executor's goal while it runs a stretch of the mission.
    executor: Option<CancelFn>,
    /// The step whose checkpoint waits here, and who waits for its verdict and reason.
    asked: Option<(String, oneshot::Sender<(u64, String)>)>,
}

/// The composite executor; see the module.
pub(crate) struct Composite {
    inner: Arc<dyn RobotPort>,
    real: Option<MissionConfig>,
    natives: BTreeMap<String, Arc<dyn NativeSkill>>,
    /// The goals the natives have open.
    goals: Arc<Goals>,
    running: Arc<Mutex<Option<Running>>>,
    boot: String,
}

impl Composite {
    /// Over the robot's port and its executor, if any; `natives` the integrations' motions,
    /// the ones the executor has under the same name left out when the catalog is merged.
    pub(crate) fn new(
        inner: Arc<dyn RobotPort>,
        real: Option<MissionConfig>,
        natives: Vec<Arc<dyn NativeSkill>>,
    ) -> Self {
        let natives = natives
            .into_iter()
            .filter_map(|n| Some((n.skill()["name"].as_str()?.to_owned(), n)))
            .collect();
        Self {
            inner,
            real,
            natives,
            goals: Arc::default(),
            running: Arc::default(),
            boot: uuid::Uuid::new_v4().to_string(),
        }
    }

    /// With `goals`, where the natives keep the goals they have open.
    pub(crate) fn with_goals(mut self, goals: Arc<Goals>) -> Self {
        self.goals = goals;
        self
    }

    /// The executor's catalog and the natives it does not have, as `GetCatalog` answers.
    async fn catalog(&self) -> Result<Value, RosError> {
        let mut reply = match &self.real {
            Some(real) => {
                self.inner
                    .call(
                        &real.catalog,
                        "nervros_interfaces/srv/GetCatalog",
                        json!({}),
                        CALL_WAIT,
                    )
                    .await?
            }
            None => {
                json!({"catalog_json": "{\"catalog_version\": \"\", \"skills\": []}", "tree_nodes_model_xml": "", "bt_cpp_version": ""})
            }
        };
        let mut catalog: Value =
            serde_json::from_str(reply["catalog_json"].as_str().unwrap_or("{}")).map_err(|e| {
                RosError::Conversion {
                    name: CATALOG.to_owned(),
                    message: e.to_string(),
                }
            })?;
        let has: BTreeSet<String> = catalog["skills"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|s| s["name"].as_str().map(str::to_owned))
            .collect();
        let mut added = Vec::new();
        if let Some(skills) = catalog["skills"].as_array_mut() {
            let answers = self.real.as_ref().is_some_and(|r| r.checkpoint.is_some());
            for skill in skills.iter_mut() {
                // One the executor says needs none gets none.
                let wanted = skill["checkpoint"].as_bool().unwrap_or(true);
                skill["checkpoint"] = json!(answers && wanted);
            }
            for (name, native) in &self.natives {
                if !has.contains(name) {
                    let mut skill = native.skill();
                    skill["checkpoint"] = json!(true);
                    skills.push(skill);
                    added.push(name.clone());
                }
            }
        }
        let own = catalog["catalog_version"]
            .as_str()
            .unwrap_or_default()
            .to_owned();
        let version = sha(&format!("{own}{}", added.join(",")));
        catalog["catalog_version"] = json!(version[..12]);
        reply["catalog_json"] = json!(catalog.to_string());
        reply["catalog_version"] = json!(version[..12]);
        reply[EXECUTOR_VERSION] = json!(own);
        Ok(reply)
    }

    async fn catalog_of_executor(&self) -> Result<BTreeSet<String>, RosError> {
        let Some(real) = &self.real else {
            return Ok(BTreeSet::new());
        };
        let reply = self
            .inner
            .call(
                &real.catalog,
                "nervros_interfaces/srv/GetCatalog",
                json!({}),
                CALL_WAIT,
            )
            .await?;
        let catalog: Value = serde_json::from_str(
            reply["catalog_json"].as_str().unwrap_or_default(),
        )
        .map_err(|e| RosError::Conversion {
            name: real.catalog.clone(),
            message: format!("the catalog is not JSON: {e}"),
        })?;
        Ok(catalog["skills"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|s| s["name"].as_str().map(str::to_owned))
            .collect())
    }

    /// Which steps run here. Without the executor's catalog nothing can tell, since a native
    /// skill of the same name as the executor's must not stand in for it.
    async fn natives_in(
        &self,
        steps: &[TreeStep],
    ) -> Result<Vec<Option<Arc<dyn NativeSkill>>>, RosError> {
        let executor = self.catalog_of_executor().await?;
        Ok(steps
            .iter()
            .map(|s| {
                (!executor.contains(&s.template))
                    .then(|| self.natives.get(&s.template).cloned())
                    .flatten()
            })
            .collect())
    }

    async fn validate(&self, request: &Value) -> Result<Value, RosError> {
        let tree = request["tree_xml"].as_str().unwrap_or_default();
        let steps = match parse(tree) {
            Ok(s) => s,
            Err(why) => {
                return Ok(
                    json!({"ok": false, "diagnostics_json": diagnostics(&why), "tree_sha256": sha(tree), "worst_case_duration_s": 0.0}),
                );
            }
        };
        let natives = match self.natives_in(&steps).await {
            Ok(n) => n,
            Err(e) => {
                return Ok(
                    json!({"ok": false, "diagnostics_json": diagnostics(&format!("the executor's catalog could not be read: {e}")), "tree_sha256": sha(tree), "worst_case_duration_s": 0.0}),
                );
            }
        };
        if natives.iter().all(Option::is_none) {
            return match &self.real {
                Some(real) => {
                    self.inner
                        .call(
                            &real.validate,
                            "nervros_interfaces/srv/ValidateMission",
                            request.clone(),
                            CALL_WAIT,
                        )
                        .await
                }
                None => Ok(
                    json!({"ok": false, "diagnostics_json": diagnostics("this robot has no executor for these skills"), "tree_sha256": sha(tree), "worst_case_duration_s": 0.0}),
                ),
            };
        }
        let mut problems = Vec::new();
        let mut worst = 0.0;
        let mut run: Vec<&TreeStep> = Vec::new();
        for (step, native) in steps.iter().zip(&natives) {
            match native {
                Some(native) => {
                    if !run.is_empty() {
                        worst += self.validate_stretch(&run, &mut problems).await;
                        run.clear();
                    }
                    let skill = native.skill();
                    let limit = skill["max_duration_s"].as_f64().unwrap_or(60.0);
                    let wait = if step.checked {
                        CHECKPOINT_WAIT.as_secs_f64()
                    } else {
                        0.0
                    };
                    let each = step.timeout.map_or(limit, |t| t.as_secs_f64().min(limit)) + wait;
                    worst += each * f64::from(step.attempts.max(1));
                    for arg in skill["args"].as_array().into_iter().flatten() {
                        let name = arg["name"].as_str().unwrap_or_default();
                        let why = match step.args.get(name) {
                            None => Some(format!("{} needs `{name}`", step.template)),
                            Some(v) => arg_problem(arg, v)
                                .map(|w| format!("{}: `{name}` {w}", step.template)),
                        };
                        if let Some(message) = why {
                            problems.push(json!({"code": "BAD_ARG", "line": 0, "node": step.name, "message": message}));
                        }
                    }
                    if let Some(why) = native.check(&step.args).await {
                        problems.push(json!({"code": "BAD_ARG", "line": 0, "node": step.name,
                            "message": format!("{}: {why}", step.template)}));
                    }
                    let topics = self.inner.graph().await.map(|g| g.topics);
                    for action in native.needs() {
                        if topics
                            .as_ref()
                            .is_ok_and(|t| !crate::integrations::has_action(t, &action))
                        {
                            problems.push(json!({"code": "UNAVAILABLE", "line": 0, "node": step.name, "message": format!("{} needs {action}, which is not running", step.template)}));
                        }
                    }
                }
                None => run.push(step),
            }
        }
        if !run.is_empty() {
            worst += self.validate_stretch(&run, &mut problems).await;
        }
        Ok(json!({
            "ok": problems.is_empty(),
            "diagnostics_json": Value::Array(problems).to_string(),
            "tree_sha256": sha(tree),
            "worst_case_duration_s": worst,
        }))
    }

    /// Validates a stretch of executor steps with the executor; its worst case. A reference to
    /// what a step outside the stretch hands on is checked as a literal.
    async fn validate_stretch(&self, steps: &[&TreeStep], problems: &mut Vec<Value>) -> f64 {
        let Some(real) = &self.real else {
            problems.push(json!({"code": "UNKNOWN_MACRO", "line": 0, "node": "", "message": "this robot has no executor for these skills"}));
            return 0.0;
        };
        let literal = unbound(steps.iter().copied());
        let reply = self
            .inner
            .call(
                &real.validate,
                "nervros_interfaces/srv/ValidateMission",
                json!({"tree_xml": tree_of(&literal)}),
                CALL_WAIT,
            )
            .await;
        match reply {
            Ok(r) => {
                if r["ok"].as_bool() != Some(true) {
                    let found: Vec<Value> =
                        serde_json::from_str(r["diagnostics_json"].as_str().unwrap_or("[]"))
                            .unwrap_or_default();
                    problems.extend(found);
                }
                r["worst_case_duration_s"].as_f64().unwrap_or(0.0)
            }
            Err(e) => {
                problems.push(json!({"code": "LOAD_ERROR", "line": 0, "node": "", "message": format!("the executor did not check its steps: {e}")}));
                0.0
            }
        }
    }

    /// Where the plan would take the robot: the executor's preview of the steps before the first
    /// native one, which it chains from where the robot stands, and each native step's own.
    async fn preview(
        &self,
        request: &Value,
        service_type: &str,
        timeout: Duration,
    ) -> Result<Value, RosError> {
        let tree = request["tree_xml"].as_str().unwrap_or_default();
        let steps = parse(tree).map_err(RosError::Rejected)?;
        let natives = self.natives_in(&steps).await?;
        let real = self.real.as_ref().and_then(|r| r.preview.clone());
        if natives.iter().all(Option::is_none) {
            return match real {
                Some(real) => {
                    self.inner
                        .call(&real, service_type, request.clone(), timeout)
                        .await
                }
                None => Err(RosError::Unavailable(PREVIEW.to_owned())),
            };
        }
        let mut out = Vec::new();
        let lead = natives.iter().take_while(|n| n.is_none()).count();
        if let (true, Some(real)) = (lead > 0, &real) {
            let ahead = json!({"tree_xml": tree_of(&unbound(steps[..lead].iter()))});
            if let Ok(r) = self.inner.call(real, service_type, ahead, timeout).await
                && r["ok"].as_bool() == Some(true)
            {
                out.extend(r["steps"].as_array().cloned().unwrap_or_default());
            }
        }
        for (step, native) in steps.iter().zip(&natives) {
            let Some(native) = native else {
                continue;
            };
            if let Some(mut seen) = native.preview(&step.args).await {
                let id = step_id(&step.name);
                seen["step_id"] = json!(id);
                seen["name"] = json!(step.name);
                out.push(seen);
            }
        }
        Ok(json!({"ok": true, "message": "", "steps": out}))
    }

    async fn stop(&self, request: &Value) -> Result<Value, RosError> {
        if let Some(r) = crate::lock(&self.running).as_mut() {
            request["reason"]
                .as_str()
                .unwrap_or("stop")
                .clone_into(&mut r.stopped_for);
            r.stop.send_replace(true);
        }
        match &self.real {
            Some(real) => {
                self.inner
                    .call(
                        &real.stop,
                        "nervros_interfaces/srv/StopAll",
                        request.clone(),
                        CALL_WAIT,
                    )
                    .await
            }
            None => Ok(json!({"ok": true, "message": "stopped", "state_after": "stopped"})),
        }
    }

    /// The verdict on a step: for a checkpoint that waits here, or for the executor's.
    async fn answer(&self, request: &Value) -> Result<Value, RosError> {
        let step = request["step_id"].as_str().unwrap_or_default();
        let waiting = crate::lock(&self.running)
            .as_mut()
            .and_then(|r| r.asked.take_if(|(asked, _)| asked == step));
        if let Some((_, waiting)) = waiting {
            let verdict = request["verdict"].as_u64().unwrap_or(2);
            let reason = request["reason"].as_str().unwrap_or_default().to_owned();
            let ok = waiting.send((verdict, reason)).is_ok();
            return Ok(json!({"ok": ok, "message": ""}));
        }
        match self.real.as_ref().and_then(|r| r.checkpoint.as_ref()) {
            Some(service) => {
                self.inner
                    .call(
                        service,
                        super::checkpoint::CHECKPOINT,
                        request.clone(),
                        CALL_WAIT,
                    )
                    .await
            }
            None => Ok(json!({"ok": false, "message": format!("no checkpoint waits for {step}")})),
        }
    }

    async fn pause(&self, request: &Value) -> Result<Value, RosError> {
        let on = request["pause"].as_bool().unwrap_or(false);
        // A step NervROS runs pauses here. The executor pauses its own stretch, and a mission of
        // its skills alone, which goes to it straight and leaves nothing running here.
        // Recorded here in every case: the next stretch or native step must hold or go as the
        // operator last asked, whichever ran when they asked.
        let here = crate::lock(&self.running).as_ref().map(|r| {
            r.paused.send_replace(on);
            r.executor.is_none()
        });
        if here == Some(true) {
            return Ok(json!({"ok": true, "message": if on { "paused" } else { "resumed" }}));
        }
        match self.real.as_ref().and_then(|r| r.pause.clone()) {
            Some(service) => {
                self.inner
                    .call(
                        &service,
                        "nervros_interfaces/srv/PauseMission",
                        request.clone(),
                        CALL_WAIT,
                    )
                    .await
            }
            None if here.is_none() => Ok(json!({"ok": false, "message": "no mission is running"})),
            None => Ok(json!({"ok": false, "message": "the executor cannot pause"})),
        }
    }

    /// The executor's state, with the mission the composite runs; one made here when there is no
    /// executor.
    async fn state(&self, wait: Duration, max_age: Duration) -> Result<Value, RosError> {
        let real = match &self.real {
            Some(real) => match self
                .inner
                .latest_fresh(&real.state, STATE_TYPE, wait, max_age)
                .await
            {
                Ok(state) => Some(state),
                // While a mission runs here, its own record says so: a native step that still
                // moves must not be declared lost because the executor's state went stale.
                Err(e) if crate::lock(&self.running).is_some() => {
                    tracing::warn!(error = %e, "the executor's state is stale; answering from the mission running here");
                    None
                }
                Err(e) => return Err(e),
            },
            None => None,
        };
        let mut state = real.unwrap_or_else(|| {
            json!({
                "boot_id": self.boot, "mission_id": "", "mission_step": "", "resources_held": [],
                "holding_left": "", "holding_right": "", "stopped": false, "message": "",
                "can_move": true, "cannot_move_reason": "", "tilt_deg": Value::Null,
                "teleop": false, "paused": false,
            })
        });
        if let Some(r) = crate::lock(&self.running).as_ref() {
            state["mission_id"] = json!(r.id);
            if !r.step.is_empty() {
                state["mission_step"] = json!(r.step);
                state["paused"] = json!(*r.paused.borrow());
            }
        }
        Ok(state)
    }

    /// `goal` with the executor's own catalog version in place of the merged one it was approved
    /// against, once that is still the catalog's: a skill taught again since would run a body
    /// nobody approved.
    async fn approved(&self, mut goal: Value) -> Result<Value, RosError> {
        let Some(wanted) = goal["catalog_version"]
            .as_str()
            .filter(|v| !v.is_empty())
            .map(str::to_owned)
        else {
            return Ok(goal);
        };
        let now = self.catalog().await?;
        if now["catalog_version"].as_str() != Some(wanted.as_str()) {
            return Err(RosError::Rejected(
                "the robot's skills changed since this plan was approved: plan it again".to_owned(),
            ));
        }
        goal["catalog_version"] = now[EXECUTOR_VERSION].clone();
        Ok(goal)
    }

    async fn execute(&self, goal: Value, timeout: Duration) -> Result<Goal, RosError> {
        let goal = self.approved(goal).await?;
        let tree = goal["tree_xml"].as_str().unwrap_or_default();
        let steps = parse(tree).map_err(RosError::Rejected)?;
        let natives = self.natives_in(&steps).await?;
        if natives.iter().all(Option::is_none) {
            let Some(real) = &self.real else {
                return Err(RosError::Unavailable(
                    "an executor for these skills".to_owned(),
                ));
            };
            return self
                .inner
                .send_goal(&real.execute, EXECUTE_TYPE, goal, timeout)
                .await;
        }
        if let Some(real) = &self.real {
            // The executor turns away a mission while it runs another, is driven by hand, or the
            // robot cannot move; a native step would not ask it, and would drive beside them.
            let state = self
                .inner
                .latest_fresh(&real.state, STATE_TYPE, CALL_WAIT, Duration::from_secs(3))
                .await
                .map_err(|e| {
                    RosError::Rejected(format!(
                        "the executor's state cannot be read ({e}), so whether the robot is free \
                         is unknown"
                    ))
                })?;
            if let Some(why) = executor_busy(&state) {
                return Err(RosError::Rejected(why));
            }
        }
        let id = goal["mission_id"].as_str().unwrap_or_default().to_owned();
        let (stop, stop_rx) = watch::channel(false);
        let (paused, paused_rx) = watch::channel(false);
        {
            let mut running = crate::lock(&self.running);
            if running.is_some() {
                return Err(RosError::Rejected("another mission is running".to_owned()));
            }
            *running = Some(Running {
                id: id.clone(),
                step: String::new(),
                stop: stop.clone(),
                stopped_for: String::new(),
                paused,
                executor: None,
                asked: None,
            });
        }
        let (feedback_tx, feedback_rx) = mpsc::channel(64);
        let (result_tx, result_rx) = oneshot::channel();
        let run = Run {
            inner: Arc::clone(&self.inner),
            real: self.real.clone(),
            running: Arc::clone(&self.running),
            goals: Arc::clone(&self.goals),
            feedback: feedback_tx,
            ctl: Control {
                stop: stop_rx,
                paused: paused_rx,
            },
            goal,
            started: Instant::now(),
        };
        let plan: Vec<(TreeStep, Option<Arc<dyn NativeSkill>>)> =
            steps.into_iter().zip(natives).collect();
        let running = Arc::clone(&self.running);
        tokio::spawn(async move {
            let result = run.all(plan).await;
            *crate::lock(&running) = None;
            let _ = result_tx.send(result.map(|result| {
                let status = match result["outcome"].as_u64() {
                    Some(0) => GoalStatus::Succeeded,
                    Some(2) => GoalStatus::Canceled,
                    _ => GoalStatus::Aborted,
                };
                GoalResult { status, result }
            }));
        });
        let cancel_stop = stop;
        let cancel: CancelFn = Arc::new(move || {
            cancel_stop.send_replace(true);
            Box::pin(async { Ok(()) })
        });
        Ok(Goal::new(
            uuid::Uuid::new_v4(),
            feedback_rx,
            result_rx,
            cancel,
        ))
    }
}

/// `e`, once the stretch that ended with it is cancelled: with no result, it may still run.
async fn cancel_lost(cancel: &CancelFn, e: RosError) -> RosError {
    if !matches!(tokio::time::timeout(CALL_WAIT, cancel()).await, Ok(Ok(()))) {
        tracing::warn!(error = %e, "the executor's stretch with no result was not cancelled");
    }
    e
}

/// The stretch's elements, each `{key}` a step outside it hands on made a literal: the executor
/// checks only a reference to a step in the same mission, and an output port must stay one.
fn unbound<'a>(stretch: impl Iterator<Item = &'a TreeStep> + Clone) -> Vec<String> {
    let inside: BTreeSet<&str> = stretch.clone().map(|s| step_id(&s.name)).collect();
    stretch.map(|s| unbind(&s.xml, &inside)).collect()
}

/// `sN` of `sN_Skill`, or of a key `sN_port` that step hands on.
fn step_id(name: &str) -> &str {
    name.split('_').next().unwrap_or_default()
}

/// `xml` with each `{key}` of a step not `inside` as a literal, which the executor checks as any.
fn unbind(xml: &str, inside: &BTreeSet<&str>) -> String {
    let mut out = String::with_capacity(xml.len());
    let mut rest = xml;
    while let Some(at) = rest.find("=\"{") {
        let (head, tail) = rest.split_at(at + 3);
        let Some(end) = tail.find("}\"") else {
            out.push_str(head);
            rest = tail;
            continue;
        };
        let key = &tail[..end];
        if inside.contains(step_id(key)) {
            out.push_str(head);
            out.push_str(&tail[..=end]);
        } else {
            out.push_str(&head[..head.len() - 1]);
            out.push_str(key);
        }
        rest = &tail[end + 1..];
    }
    out.push_str(rest);
    out
}

/// The executor's feedback on its stretch as the whole mission's, which began `offset` s before it
/// and has handed on `outputs` so far.
fn passed_on(mut fb: Value, offset: f64, outputs: &Map<String, Value>) -> Value {
    fb["elapsed_s"] = json!(offset + fb["elapsed_s"].as_f64().unwrap_or(0.0));
    if !outputs.is_empty() {
        let own = fb["outputs_json"].as_str().unwrap_or("{}");
        let mut all = outputs.clone();
        if let Ok(Value::Object(own)) = serde_json::from_str(own) {
            all.extend(own);
        }
        fb["outputs_json"] = json!(Value::Object(all).to_string());
    }
    fb
}

fn diagnostics(message: &str) -> String {
    json!([{"code": "BAD_STRUCTURE", "line": 0, "node": "", "message": message}]).to_string()
}

/// The base a native walk borrowed.
struct LentBase {
    robot: Arc<dyn RobotPort>,
    service: String,
    /// The requests that keep it and give it back; the second is null once it was sent.
    again: Value,
    back: Value,
    goals: Arc<Goals>,
    /// The goals that were open before the walk sent any.
    others: HashSet<uuid::Uuid>,
}

impl LentBase {
    /// Gives it back once no goal of the walk drives it any more, and ends with the answer: one
    /// that ran out of time moves the robot until its server has taken the cancel.
    fn give_back(&mut self) -> impl Future<Output = ()> + Send + use<> {
        let (robot, goals) = (Arc::clone(&self.robot), Arc::clone(&self.goals));
        let (service, back) = (self.service.clone(), self.back.take());
        let others = std::mem::take(&mut self.others);
        async move {
            goals.settled(&others).await;
            if let Err(e) = robot.call(&service, LEND_TYPE, back, CALL_WAIT).await {
                tracing::warn!(error = %e, "the base was not given back");
            }
        }
    }
}

/// Asks an executor to lend or take back what `request` names: why it did not, none when it did.
async fn lend(
    robot: &dyn RobotPort,
    service: &str,
    request: Value,
) -> Result<Option<String>, RosError> {
    let answer = robot.call(service, LEND_TYPE, request, CALL_WAIT).await?;
    let granted = answer["granted"].as_bool() == Some(true);
    let why = answer["reason"].as_str().unwrap_or("no reason given");
    Ok((!granted).then(|| why.to_owned()))
}

impl Drop for LentBase {
    fn drop(&mut self) {
        // A walk that panicked has not given it back.
        if !self.back.is_null() {
            tokio::spawn(self.give_back());
        }
    }
}

/// A native step as it runs.
struct Motion<'m> {
    native: &'m Arc<dyn NativeSkill>,
    /// Its arguments, what earlier steps handed on filled in.
    args: BTreeMap<String, String>,
    /// The key each of its outputs is handed on under.
    keys: BTreeMap<String, String>,
}

/// One mission the composite runs.
struct Run {
    inner: Arc<dyn RobotPort>,
    real: Option<MissionConfig>,
    running: Arc<Mutex<Option<Running>>>,
    goals: Arc<Goals>,
    feedback: mpsc::Sender<Value>,
    ctl: Control,
    goal: Value,
    started: Instant,
}

impl Run {
    fn elapsed(&self) -> f64 {
        self.started.elapsed().as_secs_f64()
    }

    async fn event(&self, step: &str, prev: u8, status: u8) {
        self.feedback(step, prev, status, &Map::new()).await;
    }

    /// One transition, with what the steps have handed on so far.
    async fn feedback(&self, step: &str, prev: u8, status: u8, outputs: &Map<String, Value>) {
        let _ = self
            .feedback
            .send(json!({
                "outputs_json": Value::Object(outputs.clone()).to_string(),
                "elapsed_s": self.elapsed(),
                "running_nodes": if status == RUNNING { vec![step.to_owned()] } else { Vec::new() },
                "events": [{"name": step, "path": step, "prev_status": prev, "status": status}],
                "paused": *self.ctl.paused.borrow(),
            }))
            .await;
    }

    fn result(
        &self,
        outcome: u8,
        step: &str,
        failed: impl Into<Failed>,
        outputs: &Map<String, Value>,
    ) -> Value {
        let failed = failed.into();
        json!({
            "outcome": outcome,
            "failed_node": step,
            "failed_step_id": step_id(step),
            "failure_reason": failed.why,
            "failure_code": failed.code,
            "diagnostics_json": "[]",
            "cause": 0,
            "elapsed_s": self.elapsed(),
            "outputs_json": Value::Object(outputs.clone()).to_string(),
        })
    }

    /// Runs the plan stretch by stretch; the result in `ExecuteMission`'s shape, or an error when
    /// the executor did not take a stretch or gave no result for it.
    async fn all(
        &self,
        plan: Vec<(TreeStep, Option<Arc<dyn NativeSkill>>)>,
    ) -> Result<Value, RosError> {
        let mut outputs = Map::new();
        let mut stretch: Vec<TreeStep> = Vec::new();
        for (step, native) in plan {
            let Some(native) = native else {
                stretch.push(step);
                continue;
            };
            if !stretch.is_empty()
                && let Some(failed) = self
                    .executor(&std::mem::take(&mut stretch), &mut outputs)
                    .await?
            {
                return Ok(failed);
            }
            if let Some(failed) = self.native(&step, &native, &mut outputs).await {
                return Ok(failed);
            }
        }
        if !stretch.is_empty()
            && let Some(failed) = self.executor(&stretch, &mut outputs).await?
        {
            return Ok(failed);
        }
        Ok(self.result(OUTCOME_SUCCESS, "", "", &outputs))
    }

    /// Waits while the operator holds the mission paused: a pause taken while a step ran here
    /// holds the next stretch too, which goes to the executor only once resumed or stopped.
    async fn wait_out_pause(&self) {
        let (mut paused, mut stopping) = (self.ctl.paused.clone(), self.ctl.stop.clone());
        while *paused.borrow() && !self.ctl.stopped() {
            tokio::select! {
                changed = paused.changed() => if changed.is_err() { break },
                changed = stopping.changed() => if changed.is_err() { break },
            }
        }
    }

    /// Hands the executor a pause that came while its stretch was being sent, which stayed here.
    async fn forward_pause(&self, real: &MissionConfig) {
        if *self.ctl.paused.borrow()
            && let Some(service) = &real.pause
            && let Err(e) = self
                .inner
                .call(
                    service,
                    "nervros_interfaces/srv/PauseMission",
                    json!({"pause": true}),
                    CALL_WAIT,
                )
                .await
        {
            tracing::warn!(error = %e, "the executor was not told of a pause that came as it started");
        }
    }

    /// A stretch of executor steps as a mission of their own; its result when it did not succeed,
    /// or an error when the executor did not take it or gave no result for it.
    async fn executor(
        &self,
        steps: &[TreeStep],
        outputs: &mut Map<String, Value>,
    ) -> Result<Option<Value>, RosError> {
        let Some(real) = &self.real else {
            return Ok(Some(self.result(
                OUTCOME_REJECTED,
                "",
                "this robot has no executor",
                outputs,
            )));
        };
        self.wait_out_pause().await;
        if self.ctl.stopped() {
            return Ok(Some(self.result(
                OUTCOME_CANCELED,
                "",
                "stopped: before the executor's steps",
                outputs,
            )));
        }
        let elements: Vec<String> = steps.iter().map(|s| fill(&s.xml, outputs)).collect();
        let tree = tree_of(&elements);
        let mut goal = self.goal.clone();
        goal["tree_xml"] = json!(tree);
        goal["tree_sha256"] = json!(sha(&tree));
        goal["max_duration_s"] = json!(0.0);
        let sent = self
            .inner
            .send_goal(&real.execute, EXECUTE_TYPE, goal, CALL_WAIT)
            .await;
        // Not the plan's failure: nothing of the stretch ran.
        let goal = sent
            .map_err(|e| RosError::Rejected(format!("the executor did not take its steps: {e}")))?;
        if let Some(r) = crate::lock(&self.running).as_mut() {
            r.executor = Some(goal.canceller());
            r.step.clear();
        }
        self.forward_pause(real).await;
        let offset = self.elapsed();
        let cancel = goal.canceller();
        let Goal {
            mut feedback,
            result,
            ..
        } = goal;
        tokio::pin!(result);
        let mut stop = self.ctl.stop.clone();
        let mut cancelled = false;
        let done = loop {
            tokio::select! {
                Some(fb) = feedback.recv() => {
                    let _ = self.feedback.send(passed_on(fb, offset, outputs)).await;
                }
                r = &mut result => break r,
                // At once for a stop that came while the goal was being sent.
                true = crate::integrations::turns(&mut stop, true), if !cancelled => {
                    cancelled = true;
                    // Bounded: a cancel nobody answers must not hold the loop that reads the result.
                    let _ = tokio::time::timeout(CALL_WAIT, cancel()).await;
                }
            }
        };
        while let Ok(Some(fb)) =
            tokio::time::timeout(Duration::from_millis(50), feedback.recv()).await
        {
            let _ = self.feedback.send(passed_on(fb, offset, outputs)).await;
        }
        if let Some(r) = crate::lock(&self.running).as_mut() {
            r.executor = None;
        }
        let done = match done {
            Ok(Ok(done)) => done,
            Ok(Err(e)) => return Err(cancel_lost(&cancel, e).await),
            Err(_) => {
                let e = RosError::Middleware("the executor dropped the mission".to_owned());
                return Err(cancel_lost(&cancel, e).await);
            }
        };
        let ended = match self.ended(done, &steps[0].name, outputs) {
            Ok(ended) => ended,
            Err(mission) => return Ok(Some(mission)),
        };
        if let Ok(Value::Object(handed)) =
            serde_json::from_str(ended["outputs_json"].as_str().unwrap_or("{}"))
        {
            outputs.extend(handed);
        }
        if ended["outcome"].as_u64() == Some(u64::from(OUTCOME_SUCCESS)) {
            return Ok(None);
        }
        let mut failed = ended;
        failed["elapsed_s"] = json!(self.elapsed());
        failed["outputs_json"] = json!(Value::Object(outputs.clone()).to_string());
        Ok(Some(failed))
    }

    /// The executor's result for its stretch, or the mission's when it gave none: a goal cancelled
    /// under a stop can come back without the executor's own result.
    fn ended(
        &self,
        done: GoalResult,
        first: &str,
        outputs: &Map<String, Value>,
    ) -> Result<Value, Value> {
        if done.status == GoalStatus::Canceled && done.result["outcome"].is_null() {
            let why = crate::lock(&self.running)
                .as_ref()
                .map_or_else(String::new, |r| r.stopped_for.clone());
            return Err(self.result(OUTCOME_CANCELED, first, format!("stopped: {why}"), outputs));
        }
        Ok(done.result)
    }

    /// A native step, with its wrappers; its result when the mission ends on it.
    async fn native(
        &self,
        step: &TreeStep,
        native: &Arc<dyn NativeSkill>,
        outputs: &mut Map<String, Value>,
    ) -> Option<Value> {
        let skill = native.skill();
        let output_names: BTreeSet<String> = skill["outputs"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|o| o["name"].as_str().map(str::to_owned))
            .collect();
        let mut args = BTreeMap::new();
        let mut keys = BTreeMap::new();
        for (name, value) in &step.args {
            if output_names.contains(name) {
                keys.insert(name.clone(), value.trim_matches(['{', '}']).to_owned());
                continue;
            }
            let value = match value.strip_prefix('{').and_then(|v| v.strip_suffix('}')) {
                Some(key) => match outputs.get(key) {
                    Some(v) => v.as_str().map_or_else(|| v.to_string(), str::to_owned),
                    None => {
                        return Some(self.result(
                            OUTCOME_FAILURE,
                            &step.name,
                            format!("`{name}` takes what no earlier step handed on ({key})"),
                            outputs,
                        ));
                    }
                },
                None => value.clone(),
            };
            args.insert(name.clone(), value);
        }
        if let Some(r) = crate::lock(&self.running).as_mut() {
            r.step.clone_from(&step.name);
        }
        let limit = Duration::from_secs_f64(skill["max_duration_s"].as_f64().unwrap_or(60.0));
        let timeout = step.timeout.map_or(limit, |t| t.min(limit));
        let base = match self.lend_base(&skill, timeout * step.attempts.max(1)).await {
            Ok(lent) => lent,
            Err(why) => return Some(self.result(OUTCOME_FAILURE, &step.name, why, outputs)),
        };
        let motion = Motion { native, args, keys };
        let ended = self
            .tries(step, &motion, timeout, base.as_ref(), outputs)
            .await;
        if let Some(mut base) = base {
            // Detached, since the executor takes it back by itself once NervROS's heartbeat or the
            // lend's limit runs out; but its next steps have to find it free. A stop waits for
            // nothing.
            let back = tokio::spawn(base.give_back());
            if !self.ctl.stopped() {
                let _ = tokio::time::timeout(CALL_WAIT, back).await;
            }
        }
        ended
    }

    /// The runs of a native step, each within `timeout`, until one succeeds: the mission's result
    /// when it ends on the step. What it hands on goes into `outputs`.
    async fn tries(
        &self,
        step: &TreeStep,
        motion: &Motion<'_>,
        timeout: Duration,
        base: Option<&LentBase>,
        outputs: &mut Map<String, Value>,
    ) -> Option<Value> {
        let mut last = Failed::default();
        let mut timed_out = false;
        for attempt in 0..step.attempts.max(1) {
            if self.ctl.stopped() {
                break;
            }
            self.event(&step.name, 0, RUNNING).await;
            let ran = self.attempt(step, motion, timeout, base).await;
            timed_out = ran.is_err();
            match ran {
                Ok(Ok(handed)) => {
                    for (port, value) in handed {
                        if let Some(key) = motion.keys.get(&port) {
                            outputs.insert(key.clone(), json!(value));
                        }
                    }
                    self.event(&step.name, RUNNING, SUCCESS).await;
                    match self.judged(step, outputs).await {
                        Ok(()) => return None,
                        Err(why) => last = why.into(),
                    }
                    continue;
                }
                Ok(Err(why)) => last = why,
                Err(()) => last = format!("it ran past its {:.0} s", timeout.as_secs_f64()).into(),
            }
            self.event(&step.name, RUNNING, FAILURE).await;
            tracing::info!(step = %step.name, attempt, why = %last.why, "a native step failed");
        }
        if self.ctl.stopped() {
            // As an executor words it: "stopped:" and what the stop said.
            let why = crate::lock(&self.running)
                .as_ref()
                .map_or_else(String::new, |r| r.stopped_for.clone());
            let why = format!("stopped: {}", if why.is_empty() { last.why } else { why });
            return Some(self.result(OUTCOME_CANCELED, &step.name, why, outputs));
        }
        if step.forced {
            return None;
        }
        let outcome = if timed_out {
            OUTCOME_TIMEOUT
        } else {
            OUTCOME_FAILURE
        };
        Some(self.result(outcome, &step.name, last, outputs))
    }

    /// Waits at the checkpoint after a step, if it has one: why it did not do its work, when it
    /// did not. Nobody's word, or none in time, lets the mission go on.
    async fn judged(&self, step: &TreeStep, outputs: &Map<String, Value>) -> Result<(), String> {
        if !step.checked {
            return Ok(());
        }
        let id = step_id(&step.name);
        let (answer, answered) = oneshot::channel();
        if let Some(r) = crate::lock(&self.running).as_mut() {
            r.asked = Some((id.to_owned(), answer));
        }
        let name = format!("{}{id}", super::plan::CHECKPOINT_NAME);
        self.feedback(&name, 0, RUNNING, outputs).await;
        let mut halted = self.ctl.stop.clone();
        let verdict = tokio::select! {
            answer = answered => answer.ok(),
            () = tokio::time::sleep(CHECKPOINT_WAIT) => None,
            true = crate::integrations::turns(&mut halted, true) => None,
        };
        if let Some(r) = crate::lock(&self.running).as_mut() {
            r.asked = None;
        }
        if let Some((1, why)) = verdict {
            self.event(&name, RUNNING, FAILURE).await;
            return Err(why);
        }
        self.event(&name, RUNNING, SUCCESS).await;
        Ok(())
    }

    /// The base, borrowed from the executor for a native step that moves it, when the executor
    /// lends: it then refuses teleop and a mission of its own, and ends the lend once the robot
    /// can no longer walk.
    async fn lend_base(&self, skill: &Value, runs: Duration) -> Result<Option<LentBase>, String> {
        let walks = skill["resources"]
            .as_array()
            .is_some_and(|r| r.iter().any(|x| x == "base"));
        let Some(service) = self.real.as_ref().and_then(|r| r.lend.clone()) else {
            return Ok(None);
        };
        if !walks {
            return Ok(None);
        }
        let ask = |lend: bool| {
            json!({"client": crate::mission::client_id(), "resources": ["base"], "lend": lend,
                   "max_s": runs.as_secs_f64() + LEND_MARGIN_S})
        };
        let refused = lend(self.inner.as_ref(), &service, ask(true))
            .await
            .map_err(|e| format!("the executor did not lend the base: {e}"))?;
        if let Some(why) = refused {
            return Err(format!("the executor kept the base: {why}"));
        }
        Ok(Some(LentBase {
            robot: Arc::clone(&self.inner),
            service,
            again: ask(true),
            back: ask(false),
            goals: Arc::clone(&self.goals),
            others: self.goals.ids(),
        }))
    }

    /// Asks for a lent base once more; an executor that will not lend it any longer ends the
    /// mission, since something else may move the robot then.
    async fn keep(&self, base: &LentBase) {
        match lend(base.robot.as_ref(), &base.service, base.again.clone()).await {
            Ok(None) => {}
            Ok(Some(why)) => {
                self.stop_for(format!("the executor took the base back: {why}"));
            }
            // Its silence is judged by its state and NervROS's heartbeat, not by one lost answer.
            Err(e) => tracing::warn!(error = %e, "the base was not asked for again"),
        }
    }

    /// One run of a native step within `timeout`, which a pause does not count against: the
    /// deadline moves on by it. `Err` when it ran out. A lent `base` is kept lent meanwhile.
    async fn attempt(
        &self,
        step: &TreeStep,
        motion: &Motion<'_>,
        timeout: Duration,
        base: Option<&LentBase>,
    ) -> Result<Result<BTreeMap<String, String>, Failed>, ()> {
        let run = motion.native.run(&motion.args, &self.ctl);
        tokio::pin!(run);
        let deadline = tokio::time::sleep(timeout);
        tokio::pin!(deadline);
        let mut paused = self.ctl.paused.clone();
        let mut paused_at: Option<tokio::time::Instant> = None;
        let mut tick = tokio::time::interval(TICK);
        tick.tick().await;
        let mut again = tokio::time::interval(LEND_AGAIN);
        again.tick().await;
        // Asked beside the step: a service that does not answer must not keep it from a pause.
        let mut asking: Option<BoxFuture<'_, ()>> = None;
        loop {
            let too_long = paused_at.map_or_else(tokio::time::Instant::now, |at| at + MAX_PAUSE);
            tokio::select! {
                r = &mut run => return Ok(r),
                () = &mut deadline, if paused_at.is_none() => return Err(()),
                // As the executor ends a mission paused too long: a forgotten pause would hold
                // every resource and refuse every other plan.
                () = tokio::time::sleep_until(too_long), if paused_at.is_some() => {
                    let why = format!("paused longer than {} s", MAX_PAUSE.as_secs());
                    self.stop_for(why.clone());
                    return Ok(Err(why.into()));
                }
                true = crate::integrations::turns(&mut paused, paused_at.is_none()) => {
                    match paused_at.take() {
                        Some(at) => {
                            let moved = deadline.deadline() + at.elapsed();
                            deadline.as_mut().reset(moved);
                        }
                        None => paused_at = Some(tokio::time::Instant::now()),
                    }
                }
                _ = tick.tick() => {
                    self.still(&step.name).await;
                    self.stop_unless_free().await;
                }
                _ = again.tick(), if asking.is_none() => {
                    asking = base.map(|base| self.keep(base).boxed());
                }
                () = async {
                    match asking.as_mut() {
                        Some(asked) => asked.await,
                        None => std::future::pending().await,
                    }
                } => asking = None,
            }
        }
    }

    /// Stops the mission once the executor says nothing else may move the robot: a step run here
    /// is no mission of the executor's, so its teleop refusal and fall checks do not cover it.
    async fn stop_unless_free(&self) {
        let Some(real) = &self.real else {
            return;
        };
        let Ok(mut state) = self
            .inner
            .latest_fresh(&real.state, STATE_TYPE, TICK, Duration::from_secs(3))
            .await
        else {
            return;
        };
        // A state sent before this mission's own stretch ended can still name it.
        if state["mission_id"] == self.goal["mission_id"] {
            state["mission_id"] = json!("");
        }
        if let Some(why) = executor_busy(&state) {
            self.stop_for(why);
        }
    }

    /// Stops the mission here, for `why`, unless it is stopped already.
    fn stop_for(&self, why: String) {
        if let Some(r) = crate::lock(&self.running).as_mut()
            && !*r.stop.borrow()
        {
            r.stopped_for = why;
            r.stop.send_replace(true);
        }
    }

    /// Says a step still runs, so the window's timer and the pause state stay current.
    async fn still(&self, step: &str) {
        let _ = self
            .feedback
            .send(json!({
                "elapsed_s": self.elapsed(),
                "running_nodes": [step],
                "events": [],
                "paused": *self.ctl.paused.borrow(),
            }))
            .await;
    }
}

#[async_trait]
impl RobotPort for Composite {
    async fn call(
        &self,
        service: &str,
        service_type: &str,
        request: Value,
        timeout: Duration,
    ) -> Result<Value, RosError> {
        match service {
            CATALOG => self.catalog().await,
            VALIDATE => self.validate(&request).await,
            STOP => self.stop(&request).await,
            PAUSE => self.pause(&request).await,
            CHECKPOINT => self.answer(&request).await,
            PREVIEW => self.preview(&request, service_type, timeout).await,
            _ => {
                self.inner
                    .call(service, service_type, request, timeout)
                    .await
            }
        }
    }

    async fn send_goal(
        &self,
        action: &str,
        action_type: &str,
        goal: Value,
        timeout: Duration,
    ) -> Result<Goal, RosError> {
        if action == EXECUTE {
            return self.execute(goal, timeout).await;
        }
        self.inner
            .send_goal(action, action_type, goal, timeout)
            .await
    }

    async fn latest(&self, topic: &str, msg_type: &str, wait: Duration) -> Result<Value, RosError> {
        if topic == STATE {
            return self.state(wait, Duration::from_hours(1)).await;
        }
        self.inner.latest(topic, msg_type, wait).await
    }

    async fn latest_shared(
        &self,
        topic: &str,
        msg_type: &str,
        wait: Duration,
    ) -> Result<Arc<Value>, RosError> {
        if topic == STATE {
            return self
                .state(wait, Duration::from_hours(1))
                .await
                .map(Arc::new);
        }
        self.inner.latest_shared(topic, msg_type, wait).await
    }

    async fn latest_fresh(
        &self,
        topic: &str,
        msg_type: &str,
        wait: Duration,
        max_age: Duration,
    ) -> Result<Value, RosError> {
        if topic == STATE {
            return self.state(wait, max_age).await;
        }
        self.inner
            .latest_fresh(topic, msg_type, wait, max_age)
            .await
    }

    async fn latest_fresh_shared(
        &self,
        topic: &str,
        msg_type: &str,
        wait: Duration,
        max_age: Duration,
    ) -> Result<Arc<Value>, RosError> {
        if topic == STATE {
            return self.state(wait, max_age).await.map(Arc::new);
        }
        self.inner
            .latest_fresh_shared(topic, msg_type, wait, max_age)
            .await
    }

    fn frames(&self, topic: &str) -> Result<watch::Receiver<Option<Arc<Frame>>>, RosError> {
        self.inner.frames(topic)
    }

    fn transform(&self, target: &str, source: &str) -> Result<Transform, RosError> {
        self.inner.transform(target, source)
    }

    fn ros_now_s(&self) -> f64 {
        self.inner.ros_now_s()
    }

    async fn graph(&self) -> Result<Graph, RosError> {
        self.inner.graph().await
    }

    async fn service_available(&self, service: &str, service_type: &str, wait: Duration) -> bool {
        match service {
            CATALOG | VALIDATE | STOP | PAUSE => true,
            _ => {
                self.inner
                    .service_available(service, service_type, wait)
                    .await
            }
        }
    }

    async fn graph_detail(&self) -> Result<GraphDetail, RosError> {
        self.inner.graph_detail().await
    }

    async fn endpoints(&self, topic: &str) -> Result<TopicEndpoints, RosError> {
        self.inner.endpoints(topic).await
    }

    async fn node_entities(&self, node: &str) -> Result<NodeEntities, RosError> {
        self.inner.node_entities(node).await
    }

    async fn arrivals(
        &self,
        topic: &str,
        msg_type: &str,
    ) -> Result<BoxStream<'static, usize>, RosError> {
        self.inner.arrivals(topic, msg_type).await
    }

    async fn raw(
        &self,
        topic: &str,
        msg_type: &str,
    ) -> Result<BoxStream<'static, Vec<u8>>, RosError> {
        self.inner.raw(topic, msg_type).await
    }

    async fn messages(
        &self,
        topic: &str,
        msg_type: &str,
    ) -> Result<BoxStream<'static, Result<Value, RosError>>, RosError> {
        self.inner.messages(topic, msg_type).await
    }

    async fn publish(
        &self,
        topic: &str,
        msg_type: &str,
        message: Value,
        count: usize,
        period: Duration,
    ) -> Result<usize, RosError> {
        self.inner
            .publish(topic, msg_type, message, count, period)
            .await
    }

    async fn publisher(&self, topic: &str, msg_type: &str) -> Result<Publisher, RosError> {
        self.inner.publisher(topic, msg_type).await
    }

    async fn latched_publisher(&self, topic: &str, msg_type: &str) -> Result<Publisher, RosError> {
        self.inner.latched_publisher(topic, msg_type).await
    }

    fn tf_links(&self) -> Vec<TfLink> {
        self.inner.tf_links()
    }
}

/// Why the executor's `RobotState` says nothing else may move the robot now: a mission of its own,
/// teleop, or a robot that cannot move.
fn executor_busy(state: &Value) -> Option<String> {
    let mission = state["mission_id"].as_str().unwrap_or_default();
    if !mission.is_empty() {
        return Some(format!("the executor runs mission {mission}"));
    }
    if state["teleop"].as_bool().unwrap_or(false) {
        return Some("the base is being driven by hand".to_owned());
    }
    if !state["can_move"].as_bool().unwrap_or(true) {
        let why = state["cannot_move_reason"].as_str().unwrap_or_default();
        return Some(format!("the robot cannot move: {why}"));
    }
    None
}

#[cfg(test)]
mod tests;
