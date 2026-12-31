//! Integrations: what NervROS knows of a ROS stack the robot runs, such as Nav2 or MoveIt.
//!
//! Each is switched on by its profile section. It finds its stack on the graph and says what is
//! missing, adds the tools its stack can serve, tells the model its state as it changes, and cancels
//! what it sent when the robot is stopped. Nothing outside this module names a stack.

pub mod moveit;
pub mod nav2;
pub(crate) mod spots;

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use async_trait::async_trait;
use nervros_ros::{RobotPort, RosError, Transform};
use serde_json::{Value, json};

use crate::doctor::Check;
use crate::places::Places;
use crate::profile::Profile;
use crate::tools::Tool;
use crate::zones::Zones;

pub(crate) use spots::{Spot, locate, stand_at};

/// How long a parameter or a world-model read may take.
const READ_WAIT: Duration = Duration::from_secs(3);

/// A ROS stack NervROS works with.
#[async_trait]
pub trait Integration: Send + Sync + std::fmt::Debug {
    /// Its name, as its profile section has it: `nav2`.
    fn id(&self) -> &'static str;

    /// The tools it adds.
    fn tools(&self) -> Vec<Arc<dyn Tool>>;

    /// What it last saw of its stack, for the window: a headline such as "Nav2: up", then details;
    /// empty when it has nothing to say.
    fn status(&self) -> Vec<String>;

    /// What of its status holds until it changes. The conversation keeps what it is told, where
    /// what moves this moment would soon be wrong: a tool reads that when it matters.
    fn lasting(&self) -> Vec<String> {
        self.status()
    }

    /// Cancels every goal it sent that still runs.
    ///
    /// Returns what may still be moving, in words: a cancel that failed or was not answered.
    async fn stop(&self) -> Vec<String>;

    /// Where it reports what it draws; once the session has started.
    fn attach(&self, _session: &crate::session::SessionHandle) {}

    /// The motions it runs itself as mission steps.
    fn natives(&self) -> Vec<Arc<dyn NativeSkill>> {
        Vec::new()
    }

    /// The named pose each arm group of its stack is at, for goal checks.
    async fn arm_poses(&self) -> std::collections::BTreeMap<String, String> {
        std::collections::BTreeMap::new()
    }

    /// The joints an arm of its stack has at a named pose, rad or m, for a plan's preview.
    async fn pose_joints(
        &self,
        _arm: &str,
        _pose: &str,
    ) -> Option<std::collections::BTreeMap<String, f64>> {
        None
    }

    /// How well each hand of its stack gets to a point, for the plan check.
    async fn reach(&self) -> Option<crate::mission::ReachFn> {
        None
    }
}

/// A motion a stack runs itself as a mission step: its catalog entry, and how it runs. A skill of
/// the same name in the robot's executor is used instead.
#[async_trait]
pub trait NativeSkill: Send + Sync {
    /// Its catalog entry, as an executor's `GetCatalog` writes one (name, description, args,
    /// outputs, resources, `max_duration_s`, template).
    fn skill(&self) -> Value;

    /// The actions it sends goals to, which must be on the graph for a plan with it to pass.
    fn needs(&self) -> Vec<String> {
        Vec::new()
    }

    /// What makes these arguments wrong now, before the operator is asked to approve them, such as
    /// opening a hand that holds something.
    async fn check(&self, _args: &std::collections::BTreeMap<String, String>) -> Option<String> {
        None
    }

    /// Where it would take the base, for the approval card, as a `StepPreview` without its ids;
    /// none when that is not known before it runs.
    async fn preview(&self, _args: &std::collections::BTreeMap<String, String>) -> Option<Value> {
        None
    }

    /// Runs it with its arguments by name; what it hands on by output name, or why it failed.
    /// It ends early when `ctl` says stop, and holds the robot still while `ctl` says paused.
    async fn run(
        &self,
        args: &std::collections::BTreeMap<String, String>,
        ctl: &Control,
    ) -> Result<std::collections::BTreeMap<String, String>, Failed>;
}

/// Why a native step failed.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Failed {
    /// In words.
    pub why: String,
    /// The stack's error code, as `ExecuteMission`'s `failure_code` has it: `nav2:208`,
    /// `moveit:-31`; empty for none.
    pub code: String,
}

impl From<String> for Failed {
    fn from(why: String) -> Self {
        Self {
            why,
            code: String::new(),
        }
    }
}

impl From<&str> for Failed {
    fn from(why: &str) -> Self {
        why.to_owned().into()
    }
}

/// Whether the same motion again may help after it failed with `code`, a `failure_code`, and why;
/// none for a code that does not say.
pub(crate) fn another_try(code: &str) -> Option<(bool, &'static str)> {
    let (stack, number) = code.split_once(':')?;
    match stack {
        "nav2" => nav2::another_try(number.parse().ok()?),
        "moveit" => moveit::another_try(number.parse().ok()?),
        _ => None,
    }
}

/// What a running native step listens to.
#[derive(Debug, Clone)]
pub struct Control {
    /// Turns true when the mission is stopped or cancelled.
    pub stop: tokio::sync::watch::Receiver<bool>,
    /// True while the mission is paused.
    pub paused: tokio::sync::watch::Receiver<bool>,
}

impl Control {
    /// Whether the mission was stopped.
    #[must_use]
    pub fn stopped(&self) -> bool {
        *self.stop.borrow()
    }

    /// Waits until the mission is stopped.
    pub async fn until_stopped(&self) {
        let mut stop = self.stop.clone();
        let _ = stop.wait_for(|s| *s).await;
    }
}

/// The goals the stacks' own motions have open: Stop cancels them all, and a watchdog on the robot
/// is told of them so it can cancel them if NervROS goes silent.
#[derive(Default)]
pub struct Goals {
    open: Mutex<std::collections::BTreeMap<uuid::Uuid, (String, nervros_ros::CancelFn)>>,
    changed: Arc<tokio::sync::Notify>,
    /// When the session's loop last beat, ms since the epoch; 0 before it ever has.
    beat: std::sync::atomic::AtomicU64,
}

/// How long the session's loop may go without a beat before the open goals are no longer sent:
/// a wedged agent then goes quiet to the watchdog, which cancels what it left moving. Well above
/// the loop's 200 ms beat, so a slow moment is not taken for a wedged agent.
const BEAT_STALE_MS: u64 = 5000;

fn now_ms() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
}

impl crate::session::Pulse for Goals {
    fn pulse(&self) {
        self.beat
            .store(now_ms(), std::sync::atomic::Ordering::Relaxed);
    }
}

/// How often the open goals are sent again while any is open.
const OPEN_GOALS_EVERY: Duration = Duration::from_millis(500);

impl std::fmt::Debug for Goals {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let open: Vec<String> = crate::lock(&self.open)
            .values()
            .map(|(a, _)| a.clone())
            .collect();
        f.debug_struct("Goals")
            .field("open", &open)
            .finish_non_exhaustive()
    }
}

impl Goals {
    /// Goals sent to a watchdog on `topic`, if any: at each change, and again and again while any
    /// is open, so their silence says NervROS has gone.
    pub(crate) fn published(robot: Arc<dyn RobotPort>, topic: Option<String>) -> Arc<Self> {
        let goals = Arc::new(Self::default());
        let Some(topic) = topic else {
            return goals;
        };
        let (weak, changed) = (Arc::downgrade(&goals), Arc::clone(&goals.changed));
        // Detached: it holds the goals weakly and ends once they are dropped.
        tokio::spawn(async move {
            let types = (topic.as_str(), "nervros_interfaces/msg/OpenGoals");
            let alive = || weak.strong_count() > 0;
            let Some(publisher) = latched_retrying(robot.as_ref(), types, alive).await else {
                return;
            };
            while let Some(goals) = weak.upgrade() {
                let open = goals.open();
                // Sent only while the session's loop beats, or before it ever has.
                let beat = goals.beat.load(std::sync::atomic::Ordering::Relaxed);
                let alive = beat == 0 || now_ms().saturating_sub(beat) < BEAT_STALE_MS;
                drop(goals);
                if alive {
                    publisher.send(open_goals(&open, robot.ros_now_s()));
                }
                if open.is_empty() {
                    changed.notified().await;
                } else {
                    let _ = tokio::time::timeout(OPEN_GOALS_EVERY, changed.notified()).await;
                }
            }
        });
        goals
    }

    /// Keeps `goal` of `action` until the returned guard drops.
    pub fn track(self: &Arc<Self>, action: &str, goal: &nervros_ros::Goal) -> Tracked {
        crate::lock(&self.open).insert(goal.id, (action.to_owned(), goal.canceller()));
        self.changed.notify_one();
        Tracked {
            goals: Arc::clone(self),
            id: goal.id,
        }
    }

    /// The open goals: action and id.
    #[must_use]
    pub fn open(&self) -> Vec<(String, uuid::Uuid)> {
        crate::lock(&self.open)
            .iter()
            .map(|(id, (action, _))| (action.clone(), *id))
            .collect()
    }

    /// The ids of the open goals.
    pub(crate) fn ids(&self) -> HashSet<uuid::Uuid> {
        crate::lock(&self.open).keys().copied().collect()
    }

    /// Waits until each goal open now but `others` has ended or its cancel was answered, at most
    /// as long as cancels are retried.
    pub(crate) async fn settled(&self, others: &HashSet<uuid::Uuid>) {
        let left: Vec<uuid::Uuid> = self.ids().difference(others).copied().collect();
        let settling = async {
            while left
                .iter()
                .any(|id| crate::lock(&self.open).contains_key(id))
            {
                tokio::time::sleep(SETTLED_EVERY).await;
            }
        };
        let _ = tokio::time::timeout(CANCEL_RETRY * 2 * CANCEL_TRIES, settling).await;
    }

    /// Cancels every open goal; returns the ones whose cancel failed, as "action: why".
    pub async fn cancel_all(&self) -> Vec<String> {
        let cancels: Vec<(String, nervros_ros::CancelFn)> = crate::lock(&self.open)
            .values()
            .map(|(action, c)| (action.clone(), Arc::clone(c)))
            .collect();
        let answers = futures::future::join_all(cancels.iter().map(|(_, c)| c())).await;
        cancels
            .iter()
            .zip(answers)
            .filter_map(|((action, _), answer)| answer.err().map(|e| format!("{action}: {e}")))
            .collect()
    }
}

/// A goal [`Goals`] keeps while it runs.
#[derive(Debug)]
pub struct Tracked {
    goals: Arc<Goals>,
    id: uuid::Uuid,
}

impl Drop for Tracked {
    fn drop(&mut self) {
        crate::lock(&self.goals.open).remove(&self.id);
        self.goals.changed.notify_one();
    }
}

/// The longest pause between two tries at a latched publisher.
const LATCHED_RETRY_MAX: Duration = Duration::from_secs(30);

/// A latched publisher on `topic`, asked for again after a growing pause while `alive` holds: one
/// failure must not leave a watchdog or a costmap filter without news for the whole session. A
/// port that keeps no latched publishers is not asked again.
pub(crate) async fn latched_retrying(
    robot: &dyn RobotPort,
    (topic, msg_type): (&str, &str),
    alive: impl Fn() -> bool,
) -> Option<nervros_ros::Publisher> {
    let mut wait = Duration::from_secs(1);
    loop {
        match robot.latched_publisher(topic, msg_type).await {
            Ok(publisher) => return Some(publisher),
            Err(RosError::Unsupported(_)) => return None,
            Err(e) => {
                tracing::warn!(%topic, error = %e, retry_s = wait.as_secs(), "a latched publisher failed; trying again");
                tokio::time::sleep(wait).await;
                wait = (wait * 2).min(LATCHED_RETRY_MAX);
                if !alive() {
                    return None;
                }
            }
        }
    }
}

/// An `OpenGoals` message of `open`, at `now_s` on the robot's clock.
fn open_goals(open: &[(String, uuid::Uuid)], now_s: f64) -> Value {
    json!({
        "stamp": nervros_ros::stamp(now_s),
        "client": crate::mission::client_id(),
        "actions": open.iter().map(|(a, _)| a).collect::<Vec<_>>(),
        "goal_ids": open.iter().map(|(_, id)| json!({"uuid": id.as_bytes()})).collect::<Vec<_>>(),
    })
}

/// How long a paused goal's result is waited for, to tell a goal that ended from one cut short.
const PAUSE_SETTLE: Duration = Duration::from_millis(500);

/// How often, and how far apart, a goal's cancel is retried before it is given up for gone.
const CANCEL_TRIES: u32 = 10;
const CANCEL_RETRY: Duration = Duration::from_secs(1);
/// How often it is looked whether goals have settled.
const SETTLED_EVERY: Duration = Duration::from_millis(20);

/// Cancels a goal, retrying, and keeps it among the open goals until a cancel is answered: a stop
/// and the watchdog must still see a goal whose cancel failed.
fn settle(cancel: nervros_ros::CancelFn, open: Tracked, action: String) {
    // Detached on purpose: it outlives the step it ends.
    tokio::spawn(async move {
        for _ in 0..CANCEL_TRIES {
            match cancel().await {
                Ok(()) => {
                    drop(open);
                    return;
                }
                Err(e) => {
                    tracing::warn!(%action, error = %e, "a goal's cancel failed; trying again");
                    tokio::time::sleep(CANCEL_RETRY).await;
                }
            }
        }
        tracing::error!(%action, "a goal could not be cancelled; it is taken as gone with its server");
        drop(open);
    });
}

/// A goal kept among the open goals until it is known to have ended. Dropped before its end (its
/// step ran out of time, or its result was lost), it is cancelled and settled.
struct Unfinished(Option<(nervros_ros::CancelFn, Tracked, String)>);

impl Unfinished {
    /// The goal ended on its own, so it leaves the open goals.
    fn ended(&mut self) {
        self.0 = None;
    }

    /// Cancels it now. When the cancel fails, the goal stays open while the cancel is retried.
    async fn cancel(&mut self) -> Result<(), RosError> {
        let Some((cancel, open, action)) = self.0.take() else {
            return Ok(());
        };
        let answer = cancel().await;
        if answer.is_err() {
            settle(cancel, open, action);
        }
        answer
    }
}

impl Drop for Unfinished {
    fn drop(&mut self) {
        if let Some((cancel, open, action)) = self.0.take() {
            settle(cancel, open, action);
        }
    }
}

/// A goal its server took: kept among the open goals and cancelled when dropped, until it is known
/// to have ended.
struct Underway {
    open: Unfinished,
    feedback: tokio::sync::mpsc::Receiver<Value>,
    result: tokio::sync::oneshot::Receiver<Result<nervros_ros::GoalResult, RosError>>,
}

impl Underway {
    async fn send(
        robot: &dyn RobotPort,
        goals: &Arc<Goals>,
        (action, action_type): (&str, &str),
        goal: Value,
    ) -> Result<Self, String> {
        let sent = robot
            .send_goal(action, action_type, goal, SEND_WAIT)
            .await
            .map_err(|e| format!("{action} did not take the goal: {e}"))?;
        let open = Unfinished(Some((
            sent.canceller(),
            goals.track(action, &sent),
            action.to_owned(),
        )));
        let nervros_ros::Goal {
            feedback, result, ..
        } = sent;
        Ok(Self {
            open,
            feedback,
            result,
        })
    }
}

/// Makes the goal that does the rest of a paused one, from it and its last feedback.
pub(crate) type Again<'a> = &'a (dyn Fn(&Value, &Value) -> Value + Sync);

/// How long an action server may take to accept a goal.
const SEND_WAIT: Duration = Duration::from_secs(5);

/// Runs one goal of `action` to its end and gives its result, kept in `goals` while it runs and
/// cancelled when `ctl` says stop. Paused, the goal is cancelled and, once resumed, `again` makes
/// the goal that does the rest from it and the last feedback; without `again` it runs on through a
/// pause, as an arm move finishes first.
///
/// # Errors
///
/// The server refused the goal or went away, or the mission was stopped.
pub(crate) async fn run_goal(
    robot: &dyn RobotPort,
    goals: &Arc<Goals>,
    (action, action_type): (&str, &str),
    mut goal: Value,
    ctl: &Control,
    again: Option<Again<'_>>,
) -> Result<nervros_ros::GoalResult, String> {
    let (mut stop, mut paused) = (ctl.stop.clone(), ctl.paused.clone());
    loop {
        if *paused.borrow() {
            tokio::select! {
                true = turns(&mut paused, false) => {}
                () = ctl.until_stopped() => {}
            }
        }
        if ctl.stopped() {
            return Err("stopped".to_owned());
        }
        let Underway {
            open: mut unfinished,
            mut feedback,
            result,
        } = Underway::send(robot, goals, (action, action_type), goal.clone()).await?;
        tokio::pin!(result);
        let mut last = Value::Null;
        let ended = loop {
            tokio::select! {
                // A goal that ended as a pause came is done: its result is read first, and a stop
                // or a pause before the feedback, which can keep coming.
                biased;
                r = &mut result => break Some(r),
                true = turns(&mut stop, true) => {
                    return Err(match unfinished.cancel().await {
                        Ok(()) => "stopped".to_owned(),
                        Err(e) => format!(
                            "stopped, but the cancel of {action} was not confirmed ({e}); it is retried"
                        ),
                    });
                }
                true = turns(&mut paused, true), if again.is_some() => {
                    if let Err(e) = unfinished.cancel().await {
                        return Err(format!(
                            "{action} could not be paused: its cancel was not confirmed ({e})"
                        ));
                    }
                    // One that reached its end before the cancel is not run again on resume.
                    if let Ok(r) = tokio::time::timeout(PAUSE_SETTLE, &mut result).await
                        && matches!(&r, Ok(Ok(g)) if g.status == nervros_ros::GoalStatus::Succeeded)
                    {
                        break Some(r);
                    }
                    // The resumed goal is made from the last progress there is.
                    while let Ok(fb) = feedback.try_recv() {
                        last = fb;
                    }
                    break None;
                }
                Some(fb) = feedback.recv() => last = fb,
            }
        };
        match (ended, again) {
            (Some(Ok(r)), _) => {
                unfinished.ended();
                return r.map_err(|e| format!("{action}: {e}"));
            }
            // Its state is unknown, so the drop below cancels it and keeps it open till answered.
            (Some(Err(_)), _) => return Err(format!("{action} went away")),
            (None, Some(again)) => goal = again(&goal, &last),
            (None, None) => {}
        }
    }
}

/// Waits until `flag` is `to`; false when its sender has gone.
pub(crate) async fn turns(flag: &mut tokio::sync::watch::Receiver<bool>, to: bool) -> bool {
    flag.wait_for(|v| *v == to).await.is_ok()
}

/// What the integrations start from.
pub(crate) struct Parts<'a> {
    pub(crate) profile: &'a Profile,
    pub(crate) robot: &'a Arc<dyn RobotPort>,
    pub(crate) zones: &'a Arc<Zones>,
    pub(crate) places: &'a Arc<Places>,
    /// The quota ledger, beside which the robot's files are kept.
    pub(crate) ledger: &'a std::path::Path,
    /// The models, for the review.
    pub(crate) llm: &'a Arc<crate::llm::Llm>,
    /// The installed interfaces, whose fields differ between ROS 2 distributions.
    pub(crate) schemas: &'a Arc<dyn crate::tools::SchemaSource>,
}

impl Parts<'_> {
    /// Where an integration keeps what it must remember across sessions, such as the shapes it
    /// gave the collision monitor.
    pub(crate) fn file(&self, kind: &str) -> Option<std::path::PathBuf> {
        crate::app::robot_file(self.profile, self.ledger, kind)
    }
}

/// The integrations the profile switches on.
#[derive(Debug, Default)]
pub struct Integrations {
    all: Vec<Arc<dyn Integration>>,
    /// Every goal NervROS's motions and tools have out, which a stop cancels.
    goals: Arc<Goals>,
}

impl Integrations {
    /// Starts the integrations the profile's sections name. Must run inside a tokio runtime.
    pub(crate) fn start(parts: &Parts<'_>) -> Arc<Self> {
        let open = parts.profile.ros.open_goals.clone();
        let goals = Goals::published(Arc::clone(parts.robot), open);
        let mut all: Vec<Arc<dyn Integration>> = Vec::new();
        if let Some(config) = &parts.profile.nav2 {
            all.push(nav2::Nav2::start(config, parts, &goals));
        }
        if let Some(config) = &parts.profile.moveit {
            all.push(moveit::MoveIt::start(config, parts, &goals));
        }
        if !parts.profile.alerts.is_empty() {
            all.push(crate::alerts::Alerts::start(
                &parts.profile.alerts,
                Arc::clone(parts.robot),
            ));
        }
        if let Some(config) = &parts.profile.review {
            all.push(crate::review::live::Review::start(
                config,
                parts.profile.dir(),
                Arc::clone(parts.llm),
                Arc::clone(parts.robot),
                &parts.profile.ros.map_frame,
            ));
        }
        Arc::new(Self { all, goals })
    }

    /// The goals NervROS has out, for a tool that sends goals of its own.
    #[must_use]
    pub fn goals(&self) -> Arc<Goals> {
        Arc::clone(&self.goals)
    }

    /// Each, in a fixed order.
    pub fn iter(&self) -> impl Iterator<Item = &Arc<dyn Integration>> {
        self.all.iter()
    }

    /// Every tool they add.
    #[must_use]
    pub fn tools(&self) -> Vec<Arc<dyn Tool>> {
        self.all.iter().flat_map(|i| i.tools()).collect()
    }

    /// The motions they run themselves, by name; the first of a name wins.
    #[must_use]
    pub fn natives(&self) -> Vec<Arc<dyn NativeSkill>> {
        let mut seen = std::collections::BTreeSet::new();
        self.all
            .iter()
            .flat_map(|i| i.natives())
            .filter(|n| seen.insert(n.skill()["name"].as_str().unwrap_or_default().to_owned()))
            .collect()
    }

    /// Gives each the session to report to.
    pub fn attach(&self, session: &crate::session::SessionHandle) {
        for i in &self.all {
            i.attach(session);
        }
    }

    /// Cancels what each sent; they stop together.
    /// Stops what every integration sent, and every goal a tool sent; returns what may still be
    /// moving, in words.
    pub async fn stop(&self) -> Vec<String> {
        let mut moving: Vec<String> = futures::future::join_all(self.all.iter().map(|i| i.stop()))
            .await
            .into_iter()
            .flatten()
            .collect();
        moving.extend(self.goals.cancel_all().await);
        moving.sort();
        moving.dedup();
        moving
    }
}

#[async_trait]
impl crate::mission::Arms for Integrations {
    async fn arm_poses(&self) -> std::collections::BTreeMap<String, String> {
        let all = futures::future::join_all(self.all.iter().map(|i| i.arm_poses())).await;
        all.into_iter().flatten().collect()
    }

    async fn pose_joints(
        &self,
        arm: &str,
        pose: &str,
    ) -> Option<std::collections::BTreeMap<String, f64>> {
        for stack in &self.all {
            if let Some(joints) = stack.pose_joints(arm, pose).await {
                return Some(joints);
            }
        }
        None
    }

    async fn reach(&self) -> Option<crate::mission::ReachFn> {
        for stack in &self.all {
            if let Some(reach) = stack.reach().await {
                return Some(reach);
            }
        }
        None
    }
}

impl crate::memory::Notes for Integrations {
    fn about(&self) -> &'static str {
        "stacks"
    }

    fn is_operators_wish(&self) -> bool {
        false
    }

    fn text(&self) -> String {
        let lines: Vec<String> = self
            .all
            .iter()
            .map(|i| i.lasting().join("; "))
            .filter(|s| !s.is_empty())
            .collect();
        if lines.is_empty() {
            return String::new();
        }
        format!("The robot's stacks now:\n- {}", lines.join("\n- "))
    }
}

/// The procedures (`SKILL.md` text) the profile's stacks bring for their faults.
#[must_use]
pub fn procedures(profile: &Profile) -> Vec<&'static str> {
    let mut out = Vec::new();
    if profile.nav2.is_some() {
        out.extend(nav2::PROCEDURES);
    }
    if profile.moveit.is_some() {
        out.extend(moveit::PROCEDURES);
    }
    out
}

/// What the profile's integrations find of their stacks on the graph, for the doctor.
pub async fn discover(profile: &Profile, robot: &dyn RobotPort) -> Vec<Check> {
    let mut out = Vec::new();
    if let Some(config) = &profile.nav2 {
        out.extend(nav2::discover(config, robot).await);
    }
    if let Some(config) = &profile.moveit {
        out.extend(moveit::discover(config, robot).await);
    }
    out
}

/// A call that reads a stack's state: the service, its type and the request.
pub(crate) type Asked = (String, &'static str, Value);

/// What the profile's stacks answer where its tools read their state, by service: a recording of the
/// robot without it has them down.
pub async fn states(profile: &Profile, robot: &dyn RobotPort) -> Vec<(String, Value)> {
    let nav2 = profile.nav2.iter().map(nav2::asked);
    let moveit = profile.moveit.iter().flat_map(moveit::asked);
    let mut out = Vec::new();
    for (service, ty, request) in nav2.chain(moveit) {
        if let Ok(answer) = robot.call(&service, ty, request, READ_WAIT).await {
            out.push((service, answer));
        }
    }
    out
}

/// The frame the profile's `MoveIt` plans in, if it has one and says so.
pub async fn planning_frame(profile: &Profile, robot: &dyn RobotPort) -> Option<String> {
    moveit::planning_frame(profile.moveit.as_ref()?, robot).await
}

/// `name` under `namespace` when it is relative, as a node in that namespace resolves it.
pub(crate) fn resolve(namespace: &str, name: &str) -> String {
    if name.starts_with('/') {
        return name.to_owned();
    }
    let ns = namespace.trim_end_matches('/');
    if ns.is_empty() {
        format!("/{name}")
    } else if ns.starts_with('/') {
        format!("{ns}/{name}")
    } else {
        format!("/{ns}/{name}")
    }
}

/// A node's parameters by name, each as plain JSON with its type id; one the node does not have is
/// null with type 0.
///
/// # Errors
///
/// The node did not answer.
pub(crate) async fn get_params(
    robot: &dyn RobotPort,
    node: &str,
    names: &[String],
) -> Result<Vec<(Value, u64)>, String> {
    // rclcpp warns for each undeclared name it is asked for: only the declared ones are asked,
    // the rest come back unset.
    let declared = declared(robot, node).await?;
    let asked: Vec<String> = names
        .iter()
        .filter(|n| declared.contains(*n))
        .cloned()
        .collect();
    let found: HashMap<String, (Value, u64)> = asked
        .iter()
        .cloned()
        .zip(get_each(robot, node, &asked).await?)
        .collect();
    Ok(names
        .iter()
        .map(|n| found.get(n).cloned().unwrap_or((Value::Null, 0)))
        .collect())
}

/// The values of `names`, all of which `node` declares, each with its type id: in one read, or one
/// by one when a name declared without a value spoils it, as rclcpp then answers none.
///
/// # Errors
///
/// The node did not answer.
pub async fn get_each(
    robot: &dyn RobotPort,
    node: &str,
    names: &[String],
) -> Result<Vec<(Value, u64)>, String> {
    if names.is_empty() {
        return Ok(Vec::new());
    }
    let values = get_values(robot, node, names).await?;
    if values.len() == names.len() {
        return Ok(values.iter().map(typed).collect());
    }
    let mut out = Vec::with_capacity(names.len());
    for name in names {
        let one = get_values(robot, node, std::slice::from_ref(name)).await?;
        out.push(one.first().map_or((Value::Null, 0), typed));
    }
    Ok(out)
}

/// Every parameter `node` declares.
async fn declared(robot: &dyn RobotPort, node: &str) -> Result<HashSet<String>, String> {
    let out = robot
        .call(
            &format!("{node}/list_parameters"),
            "rcl_interfaces/srv/ListParameters",
            json!({"prefixes": [], "depth": 0}),
            READ_WAIT,
        )
        .await
        .map_err(|e| format!("{node} did not list its parameters: {e}"))?;
    Ok(out["result"]["names"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|n| n.as_str().map(str::to_owned))
        .collect())
}

async fn get_values(
    robot: &dyn RobotPort,
    node: &str,
    names: &[String],
) -> Result<Vec<Value>, String> {
    let out = robot
        .call(
            &format!("{node}/get_parameters"),
            "rcl_interfaces/srv/GetParameters",
            json!({"names": names}),
            READ_WAIT,
        )
        .await
        .map_err(|e| format!("{node} did not give its parameters: {e}"))?;
    Ok(out["values"].as_array().cloned().unwrap_or_default())
}

/// A `ParameterValue` as plain JSON, with its type id.
fn typed(v: &Value) -> (Value, u64) {
    (
        crate::ros_tools::params::param_value(v),
        v["type"].as_u64().unwrap_or(0),
    )
}

/// Sets one of a node's parameters to `value`, a `rcl_interfaces/msg/ParameterValue` as JSON.
///
/// # Errors
///
/// The node did not answer or refused, in its words.
pub(crate) async fn set_param(
    robot: &dyn RobotPort,
    node: &str,
    name: &str,
    value: Value,
) -> Result<(), String> {
    let out = robot
        .call(
            &format!("{node}/set_parameters"),
            "rcl_interfaces/srv/SetParameters",
            json!({"parameters": [{"name": name, "value": value}]}),
            READ_WAIT,
        )
        .await
        .map_err(|e| format!("{node} did not answer: {e}"))?;
    let result = &out["results"][0];
    if result["successful"].as_bool() == Some(true) {
        Ok(())
    } else {
        Err(format!(
            "{node} refused {name}: {}",
            result["reason"].as_str().unwrap_or("no reason given")
        ))
    }
}

/// A pose in the map frame for a goal: `geometry_msgs/msg/PoseStamped` as JSON.
pub(crate) fn stamped(frame: &str, x: f64, y: f64, yaw: f64) -> Value {
    json!({
        "header": {"frame_id": frame},
        "pose": Transform::from_yaw([x, y, 0.0], yaw).to_pose(),
    })
}

/// Whether the graph's topics show the action `name`: its feedback topic is there.
pub(crate) fn has_action(topics: &nervros_ros::NamesAndTypes, name: &str) -> bool {
    let feedback = format!("{name}/_action/feedback");
    topics.iter().any(|(t, _)| *t == feedback)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory::Notes as _;

    #[tokio::test]
    async fn the_stacks_say_how_they_stand_and_one_that_is_down_is_left_out() {
        let profile: Profile = toml::from_str(
            "[robot]\nname = \"x\"\n[models]\nfile = \"m.toml\"\n[nav2]\n[moveit]\n",
        )
        .unwrap();
        let robot = nervros_ros::fake::FakeRobot::new()
            .with_service("/lifecycle_manager_navigation/is_active", |_| {
                Ok(json!({"success": true}))
            })
            .with_service("/get_planning_scene", |request| {
                assert_eq!(request["components"]["components"], 28);
                Ok(json!({"scene": {"name": "home"}}))
            });
        let states = states(&profile, &robot).await;
        let names: Vec<&str> = states.iter().map(|(service, _)| service.as_str()).collect();
        assert_eq!(
            names,
            [
                "/lifecycle_manager_navigation/is_active",
                "/get_planning_scene"
            ]
        );
        assert_eq!(states[1].1["scene"]["name"], "home");
    }

    #[derive(Debug)]
    struct Says(&'static str);

    #[async_trait]
    impl Integration for Says {
        fn id(&self) -> &'static str {
            "says"
        }
        fn tools(&self) -> Vec<Arc<dyn Tool>> {
            Vec::new()
        }
        fn status(&self) -> Vec<String> {
            vec![self.0.to_owned()]
        }
        async fn stop(&self) -> Vec<String> {
            Vec::new()
        }
    }

    /// A goal that runs until it is cancelled, and the controls a mission gives it.
    fn endless() -> (
        Arc<nervros_ros::fake::FakeRobot>,
        tokio::sync::watch::Sender<bool>,
        tokio::sync::watch::Sender<bool>,
        Control,
    ) {
        let robot = Arc::new(
            nervros_ros::fake::FakeRobot::new().with_action("/move", |_| {
                nervros_ros::fake::ScriptedRun {
                    feedback: vec![json!({"left": 1.0}); 2000],
                    step: std::time::Duration::from_millis(20),
                    ..nervros_ros::fake::ScriptedRun::default()
                }
            }),
        );
        let (stop, stop_rx) = tokio::sync::watch::channel(false);
        let (pause, pause_rx) = tokio::sync::watch::channel(false);
        let ctl = Control {
            stop: stop_rx,
            paused: pause_rx,
        };
        (robot, stop, pause, ctl)
    }

    async fn settle() {
        tokio::time::sleep(std::time::Duration::from_millis(150)).await;
    }

    #[tokio::test]
    async fn a_stop_cancels_the_goal_it_finds_running() {
        let (robot, stop, _pause, ctl) = endless();
        let goals = Arc::new(Goals::default());
        let port = Arc::clone(&robot) as Arc<dyn RobotPort>;
        let tracked = Arc::clone(&goals);
        let run = tokio::spawn(async move {
            run_goal(
                port.as_ref(),
                &tracked,
                ("/move", "x/action/Move"),
                json!({}),
                &ctl,
                None,
            )
            .await
        });
        settle().await;
        assert_eq!(goals.open().len(), 1, "tracked while it runs");
        stop.send(true).unwrap();
        assert_eq!(run.await.unwrap().unwrap_err(), "stopped");
        assert_eq!(robot.cancels(), 1);
        assert!(goals.open().is_empty());
    }

    #[tokio::test]
    async fn a_pause_cancels_the_goal_and_a_resume_sends_it_again() {
        let (robot, stop, pause, ctl) = endless();
        let goals = Arc::new(Goals::default());
        let port = Arc::clone(&robot) as Arc<dyn RobotPort>;
        let run = tokio::spawn({
            let goals = Arc::clone(&goals);
            async move {
                let again: Again<'_> = &|goal: &Value, _last: &Value| goal.clone();
                run_goal(
                    port.as_ref(),
                    &goals,
                    ("/move", "x/action/Move"),
                    json!({}),
                    &ctl,
                    Some(again),
                )
                .await
            }
        });
        settle().await;
        pause.send(true).unwrap();
        settle().await;
        assert_eq!(robot.cancels(), 1, "paused: its goal cancelled");
        assert_eq!(robot.calls().len(), 1, "and none sent while paused");
        pause.send(false).unwrap();
        settle().await;
        assert_eq!(robot.calls().len(), 2, "resumed: sent again");
        stop.send(true).unwrap();
        assert_eq!(run.await.unwrap().unwrap_err(), "stopped");
        assert_eq!(robot.cancels(), 2);
    }

    #[tokio::test]
    async fn cancel_all_cancels_every_goal_out() {
        let (robot, _stop, _pause, ctl) = endless();
        let goals = Arc::new(Goals::default());
        let port = Arc::clone(&robot) as Arc<dyn RobotPort>;
        let tracked = Arc::clone(&goals);
        let run = tokio::spawn(async move {
            run_goal(
                port.as_ref(),
                &tracked,
                ("/move", "x/action/Move"),
                json!({}),
                &ctl,
                None,
            )
            .await
        });
        settle().await;
        assert!(
            goals.cancel_all().await.is_empty(),
            "every cancel confirmed"
        );
        assert_eq!(robot.cancels(), 1);
        let ended = run.await.unwrap().unwrap();
        assert_eq!(ended.status, nervros_ros::GoalStatus::Canceled);
    }

    #[test]
    fn the_stacks_procedures_read_as_skills() {
        for text in [
            include_str!("integrations/nav2/procedures/robot-held-back.md"),
            include_str!("integrations/nav2/procedures/no-path-there.md"),
            include_str!("integrations/moveit/procedures/arm-cannot-reach.md"),
        ] {
            let skill = crate::skills::parse(text).unwrap();
            assert!(skill.body.contains("1. Call"), "{}", skill.name);
        }
    }

    #[tokio::test]
    async fn a_watchdog_hears_of_open_goals_until_they_close() {
        let robot = Arc::new(nervros_ros::fake::FakeRobot::new());
        let goals = Goals::published(robot.clone(), Some("/open_goals".to_owned()));
        let (_feed, feedback) = tokio::sync::mpsc::channel(1);
        let (_end, result) = tokio::sync::oneshot::channel();
        let cancel: nervros_ros::CancelFn = Arc::new(|| Box::pin(async { Ok(()) }));
        let goal = nervros_ros::Goal::new(uuid::Uuid::new_v4(), feedback, result, cancel);
        let last = || {
            robot
                .published()
                .into_iter()
                .rev()
                .find(|(t, _)| t == "/open_goals")
                .map(|(_, m)| m)
        };
        let kept = goals.track("/navigate_through_poses", &goal);
        tokio::time::sleep(Duration::from_millis(50)).await;
        let open = last().unwrap();
        assert_eq!(open["actions"], json!(["/navigate_through_poses"]));
        assert_eq!(open["goal_ids"][0]["uuid"], json!(goal.id.as_bytes()));
        drop(kept);
        tokio::time::sleep(Duration::from_millis(50)).await;
        assert_eq!(last().unwrap()["actions"], json!([]));
    }

    #[tokio::test]
    async fn parameters_are_read_one_by_one_when_one_has_no_value() {
        // As rclcpp does: no values at all when any name asked for has none.
        let robot = nervros_ros::fake::FakeRobot::new()
            .with_service("/n/list_parameters", |_| {
                Ok(json!({"result": {"names": ["a", "b", "empty"], "prefixes": []}}))
            })
            .with_service("/n/get_parameters", |req| {
                let names = req["names"].as_array().cloned().unwrap_or_default();
                if names.iter().any(|n| n == "empty") {
                    return Ok(json!({"values": []}));
                }
                let values: Vec<Value> = names
                    .iter()
                    .map(|n| json!({"type": 4, "string_value": n}))
                    .collect();
                Ok(json!({"values": values}))
            });
        let names = ["a", "empty", "nope", "b"].map(str::to_owned);
        let got = get_params(&robot, "/n", &names).await.unwrap();
        let unset = (Value::Null, 0);
        assert_eq!(
            got,
            vec![(json!("a"), 4), unset.clone(), unset, (json!("b"), 4)]
        );
        let asked = robot
            .calls()
            .iter()
            .any(|(_, r)| r.to_string().contains("nope"));
        assert!(!asked, "rclcpp warns of a name it does not know");
    }

    #[tokio::test]
    async fn a_node_that_lists_no_parameters_is_not_asked_for_their_values() {
        let robot = nervros_ros::fake::FakeRobot::new()
            .with_service("/n/get_parameters", |_| Ok(json!({"values": []})));
        let why = get_params(&robot, "/n", &["a".to_owned()])
            .await
            .unwrap_err();
        assert!(why.contains("/n did not list its parameters"), "{why}");
        assert!(robot.calls().is_empty());
    }

    #[test]
    fn a_name_is_taken_under_the_namespace_unless_it_is_absolute() {
        assert_eq!(resolve("", "navigate_to_pose"), "/navigate_to_pose");
        assert_eq!(
            resolve("/robot1", "navigate_to_pose"),
            "/robot1/navigate_to_pose"
        );
        assert_eq!(resolve("robot1/", "spin"), "/robot1/spin");
        assert_eq!(resolve("/robot1", "/move_group"), "/move_group");
    }

    #[test]
    fn each_turn_hears_only_the_stacks_with_something_to_say() {
        let quiet = Integrations::default();
        assert_eq!(quiet.text(), "");
        let some = Integrations {
            all: vec![Arc::new(Says("Nav2: idle")), Arc::new(Says(""))],
            ..Integrations::default()
        };
        assert_eq!(some.text(), "The robot's stacks now:\n- Nav2: idle");
    }
}
