//! Missions: the only way the agent moves the robot.
//!
//! The model calls `plan_mission` with a plan; it compiles against the robot's skill catalog and
//! world model, and the executor's `ValidateMission` checks the tree again. Nothing moves, and
//! the model gets the tree's hash back. `run_mission` with that hash is the act: the guard asks
//! the operator, then the tree goes to the executor's `ExecuteMission`. The call returns once the
//! executor accepts; the mission runs in the background, its progress goes out as session events,
//! and when it ends the model gets a report with the outcome and the goal checks.

pub mod advice;
pub(crate) mod amounts;
pub mod camera;
pub mod catalog;
pub mod check;
mod checkpoint;
pub(crate) mod composite;
mod corrections;
pub mod digest;
pub mod goals;
pub mod hands;
pub mod history;
pub mod inbox;
pub mod learn;
pub mod ledger;
pub mod plan;
pub mod preview;
pub mod rules;
pub mod sanity;
pub(crate) mod schedule;

use std::collections::VecDeque;
use std::fmt::Write as _;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use nervros_ros::{Publisher, RobotPort};
use serde::Serialize;
use serde_json::{Value, json};

use self::catalog::Catalog;
use self::ledger::Ledger;
use self::plan::{Compiled, PlannedStep};
use self::sanity::Critic;
use crate::lock;
use crate::memory::WorldMemory;
use crate::memory::worth::{Kind, Trials};
use crate::profile::{MissionConfig, Profile};
use crate::session::{Event, SessionHandle};
use crate::tools::Tool;

mod awaited;
mod execution;
mod fence;
mod measured;
mod planning;
mod questions;
mod reach;
mod report;
mod stance;
#[cfg(test)]
mod tests;
mod tool;

pub use awaited::{MissionEnd, NotRun};
pub(crate) use execution::settled_state;
pub(crate) use reach::thing_at;
pub use reach::{HandReach, ReachFn};
use tool::RunMission;

const SERVICE_TIMEOUT: Duration = Duration::from_secs(10);
/// A route preview's wait: above the executor's own budget for one (`preview_total_s`, 12 s).
const PREVIEW_TIMEOUT: Duration = Duration::from_secs(15);
const WORLD_WAIT: Duration = Duration::from_secs(2);
/// Plans kept for `run_mission`, newest last.
const KEPT_PLANS: usize = 8;
/// Failed `plan_mission` calls before the model must ask the operator instead. Small local models
/// need about three to fix a plan from its problem list.
const MAX_PLAN_ATTEMPTS: u32 = 4;
/// How long the critic may think before a plan goes on without its opinion.
const CRITIC_TIMEOUT: Duration = Duration::from_secs(30);
/// A hash may be shortened to this many characters when it stays unique.
const MIN_HASH_PREFIX: usize = 8;
/// How long a failed catalog fetch stands before a turn asks again.
const CATALOG_RETRY: Duration = Duration::from_secs(30);
/// How often the executor is checked on while a mission runs.
const LIVENESS: Duration = Duration::from_secs(5);
/// Checks in a row without the executor saying it runs the mission before it is given up as
/// lost: a crashed executor sends no result, and its mission would hold the slot for good.
const LOST_AFTER: u32 = 6;
const EXECUTE: &str = "nervros_interfaces/action/ExecuteMission";
pub(crate) const STATE: &str = "nervros_interfaces/msg/RobotState";
const HEARTBEAT: &str = "nervros_interfaces/msg/Heartbeat";
const STATUSES: [&str; 5] = ["idle", "running", "success", "failure", "skipped"];

/// The executor sends its state at least once a second: an older one says how things were, not
/// how they are.
pub const STATE_FRESH: Duration = Duration::from_secs(3);

/// How a mission ended, in the order of the executor's `outcome` codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Outcome {
    /// Every step succeeded.
    Success,
    /// A step failed.
    Failure,
    /// A stop ended it: the operator's, the deadman's or the robot's own.
    Canceled,
    /// It ran past its time limit.
    Timeout,
    /// The executor refused the plan.
    Rejected,
    /// The executor or the link to it failed.
    Error,
}

impl Outcome {
    const BY_CODE: [Self; 6] = [
        Self::Success,
        Self::Failure,
        Self::Canceled,
        Self::Timeout,
        Self::Rejected,
        Self::Error,
    ];

    /// Its name, as the model, the log and the ledger read it.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Success => "success",
            Self::Failure => "failure",
            Self::Canceled => "canceled",
            Self::Timeout => "timeout",
            Self::Rejected => "rejected",
            Self::Error => "error",
        }
    }
}

impl std::fmt::Display for Outcome {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Why a run says nothing about its plan or its skills: the robot, the executor or NervROS ended
/// it. It keeps its outcome, but track records, taught skills and the request's replans leave it
/// out, and its report asks what the fault needs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Fault {
    /// The robot could not move: refused at the start, or it stopped being able to walk.
    Robot,
    /// NervROS's heartbeat stopped reaching the executor.
    Deadman,
    /// The executor shut down.
    Shutdown,
    /// A skill's server was not up.
    NoServer,
    /// The base was being driven by hand.
    Teleop,
    /// Another mission was running on the executor.
    Busy,
    /// The executor ended it for a reason of its own: its tree threw, or a pause ran too long.
    Executor,
    /// No result came: the executor went quiet or restarted.
    ExecutorLost,
    /// NervROS stopped while it ran.
    Interrupted,
}

impl Fault {
    /// In the order of the executor's `cause` codes, after `CAUSE_NONE`.
    const BY_CAUSE: [Self; 7] = [
        Self::Robot,
        Self::Deadman,
        Self::Shutdown,
        Self::NoServer,
        Self::Teleop,
        Self::Busy,
        Self::Executor,
    ];

    /// The fault an executor's `cause` names; none for `CAUSE_NONE` or a code it does not know.
    #[must_use]
    pub fn of_cause(cause: u64) -> Option<Self> {
        let index = usize::try_from(cause.checked_sub(1)?).ok()?;
        Self::BY_CAUSE.get(index).copied()
    }

    /// Its name, as the ledger keeps it.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Robot => "robot",
            Self::Deadman => "deadman",
            Self::Shutdown => "shutdown",
            Self::NoServer => "no_server",
            Self::Teleop => "teleop",
            Self::Busy => "busy",
            Self::Executor => "executor",
            Self::ExecutorLost => "executor_lost",
            Self::Interrupted => "interrupted",
        }
    }

    /// What the model is told to do about it, after the report says what happened.
    #[must_use]
    pub fn next(self) -> &'static str {
        match self {
            Self::Robot => {
                "The robot could not move, which says nothing about the plan. Do not retry: tell \
                 the operator why, and wait until they say it can move again."
            }
            Self::Deadman => {
                "The executor stopped it because NervROS's heartbeat stopped reaching it. Tell the \
                 operator; run it again only if they ask."
            }
            Self::Shutdown => {
                "The executor shut down. Do not retry until the operator says it is back."
            }
            Self::NoServer => {
                "A skill's server was not running, so the robot's stack may not be fully up. Do \
                 not retry: ask the operator to check it."
            }
            Self::Teleop => {
                "Someone was driving the base by hand. Do not retry until the operator ends teleop."
            }
            Self::Busy => {
                "Another mission was running on the robot. Do not retry until the operator says \
                 it is free."
            }
            Self::Executor => {
                "The executor ended it for a reason of its own, which says nothing about the plan. \
                 Tell the operator what it said; run it again only if they ask."
            }
            Self::ExecutorLost => {
                "The link to the executor was lost, so how the mission ended is unknown. Do not \
                 retry: ask the operator to check the robot and its executor."
            }
            Self::Interrupted => {
                "NervROS stopped while it ran. Tell the operator where things stand; run it \
                 again only if they ask."
            }
        }
    }
}

/// The mission in flight.
struct Running {
    id: String,
    /// Its goal's cancel, once the executor took it.
    cancel: Option<nervros_ros::CancelFn>,
}

/// The mission slot, from the moment a launch claims it until the executor takes the goal. Dropped
/// any earlier, by a failure or a stop, it frees the slot again.
struct Claim<'a> {
    missions: &'a Missions,
    id: String,
    kept: bool,
}

impl Drop for Claim<'_> {
    fn drop(&mut self) {
        if !self.kept {
            self.missions.release(&self.id);
        }
    }
}

/// Plans, the running mission and the counters that stop endless retries.
pub struct Missions {
    robot: Arc<dyn RobotPort>,
    /// What the world model remembers of its objects.
    world: WorldMemory,
    /// The profile's places and the remembered ones.
    places: Arc<crate::places::Places>,
    profile: Profile,
    config: MissionConfig,
    catalog: Mutex<Option<Arc<Catalog>>>,
    /// The executor run the catalog came from.
    catalog_boot: Mutex<Option<String>>,
    /// When fetching the catalog last failed: a robot without an executor is not asked again
    /// before every turn.
    catalog_failed: Mutex<Option<Instant>>,
    planned: Mutex<VecDeque<Compiled>>,
    running: Mutex<Option<Running>>,
    /// Told whenever the slot is freed.
    freed: tokio::sync::Notify,
    plan_failures: AtomicU32,
    /// How each failed mission of the operator's latest request failed.
    run_failures: Mutex<Vec<String>>,
    /// The operator's messages in this session.
    said: AtomicU32,
    /// The plan that ran last in this request, and how it ended: run again unchanged on the
    /// model's own, it repeats a done task or fails the same way.
    last: Mutex<Option<(String, String)>>,
    session: OnceLock<SessionHandle>,
    /// Where the session's pulse goes: the executor's deadman, fed while the loop that serves
    /// Stop runs.
    heartbeat: Mutex<Option<Publisher>>,
    /// Who this agent is in its heartbeats, so the executor counts only its own.
    client: String,
    /// Where finished missions are kept, for track records, recall and replay.
    ledger: OnceLock<Arc<Ledger>>,
    /// What the operator said last: the request a mission is for.
    request: Mutex<String>,
    /// Failed steps are reported without what was measured over them.
    unmeasured: AtomicBool,
    /// Nothing is said of how well the hands get to what a plan is about.
    unreached: AtomicBool,
    /// Skills kept from the planner, for an eval to say what they are worth.
    left_out: Mutex<Vec<String>>,
    /// The robot's taught skills stay as they are, however missions with them end.
    taught_stay: AtomicBool,
    /// All they said in this session, the newest part of it.
    heard: Mutex<String>,
    /// Whether a mission of the request has succeeded since the model's last turn ended.
    succeeded: AtomicBool,
    /// Whether the operator's next words go on with the request: the agent's last ones asked them
    /// something, or the harness says them for them.
    goes_on: AtomicBool,
    /// What tools found for the request, the newest of it.
    results: Mutex<Vec<Arc<Value>>>,
    /// The amounts of the request's plans that the operator was asked for.
    settled: Mutex<Vec<questions::Settled>>,
    /// What they were asked to choose between, by what they call it, and answered in words of
    /// their own.
    told: Mutex<std::collections::BTreeSet<String>>,
    /// The steps the last few jobs have done, by the job.
    done: Mutex<Vec<(String, Vec<PlannedStep>)>>,
    /// The objects that need no asking about: those the operator chose, and those missions of this
    /// session dealt with.
    meant: Mutex<std::collections::BTreeSet<String>>,
    /// Where the operator is asked what only they know.
    asks: OnceLock<Arc<crate::asks::Asks>>,
    /// A second opinion on the model's plans, when a model has the role.
    critic: OnceLock<Arc<dyn Critic>>,
    /// A stronger model to ask when the model's plans keep failing, when one has the role.
    advisor: OnceLock<Arc<dyn advice::Advisor>>,
    /// The camera's view of a mission's end, when the robot has a camera and a vision model.
    vision: OnceLock<camera::Vision>,
    /// Where the arms are among their named poses, when the robot has an arm stack.
    arms: OnceLock<Arc<dyn Arms>>,
    /// Whose resource locks a running mission holds, so no other act overlaps it.
    guard: OnceLock<Arc<crate::guard::Guard>>,
    /// Whether a plan for this request already went back for not matching the operator's words:
    /// once is a hint, twice would argue with a model that may be right.
    questioned: AtomicBool,
    /// Whether the running mission is paused, as its feedback last said.
    paused: AtomicBool,
    /// Whether the executor took a pause it has not reported yet: a pick finishes before it
    /// pauses, and a resume said meanwhile is still an order.
    pause_asked: AtomicBool,
    /// The skills taught in this session that wait for a mission to keep them.
    drafts: learn::Drafts,
    /// The operator's goals, judged after every mission.
    goals: OnceLock<Arc<goals::Goals>>,
    /// The operator's standing rules, which every plan keeps to.
    rules: OnceLock<Arc<rules::Rules>>,
    /// What trials showed of the taught skills and the programs.
    trials: OnceLock<Arc<Trials>>,
    /// The plans the operator is asked to approve, and the one they had changed.
    turned: Mutex<corrections::Turned>,
    /// Fixes proposed after a step failed again, when a model drafts them.
    inbox: OnceLock<Arc<inbox::Inbox>>,
}

/// What the robot's arms are at and get to, for the checks before and after a mission.
#[async_trait::async_trait]
pub trait Arms: Send + Sync {
    /// The named pose each arm group is at; an arm between poses is left out.
    async fn arm_poses(&self) -> std::collections::BTreeMap<String, String>;

    /// The joints an arm has at one of its named poses, rad or m; none when nobody knows it.
    async fn pose_joints(
        &self,
        arm: &str,
        pose: &str,
    ) -> Option<std::collections::BTreeMap<String, f64>>;

    /// How well each hand gets to a point, the robot standing as it does now; none when nothing
    /// models its arms.
    async fn reach(&self) -> Option<ReachFn>;
}

/// How well a hand gets to a place.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Reached {
    /// With the arm well within its limits.
    Well,
    /// With the arm near its limits: a little farther and it does not.
    Barely,
    /// Not at all.
    Not,
}

/// Who this agent is to the robot, in its heartbeat and when it borrows the arms.
pub(crate) fn client_id() -> String {
    format!("nervros {}", std::process::id())
}

impl crate::session::Pulse for Missions {
    fn pulse(&self) {
        if let Some(publisher) = lock(&self.heartbeat).as_ref() {
            publisher.send(json!({
                "stamp": nervros_ros::stamp(self.robot.ros_now_s()),
                "client": self.client,
            }));
        }
    }
}

impl std::fmt::Debug for Missions {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Missions")
            .field("executor", &self.config.execute)
            .finish_non_exhaustive()
    }
}

impl Missions {
    /// The robot's hands.
    pub(crate) fn hands(&self) -> &hands::Hands {
        &self.config.hands
    }

    /// For a profile with a `[mission]` section.
    #[must_use]
    pub fn new(
        profile: &Profile,
        places: Arc<crate::places::Places>,
        robot: Arc<dyn RobotPort>,
    ) -> Option<Arc<Self>> {
        Some(Self::with_config(
            profile,
            profile.mission.clone()?,
            places,
            robot,
        ))
    }

    /// The executor's names: the composite executor's when the robot's stacks run motions.
    #[must_use]
    pub fn config(&self) -> &MissionConfig {
        &self.config
    }

    /// Over the executor `config` names, reached through `robot`: the composite executor when the
    /// robot's stacks run motions of their own.
    #[must_use]
    pub fn with_config(
        profile: &Profile,
        config: MissionConfig,
        places: Arc<crate::places::Places>,
        robot: Arc<dyn RobotPort>,
    ) -> Arc<Self> {
        Arc::new(Self {
            world: WorldMemory::new(Some(Arc::clone(&robot)), profile.world.clone()),
            robot,
            places,
            profile: profile.clone(),
            config,
            catalog: Mutex::default(),
            catalog_boot: Mutex::default(),
            catalog_failed: Mutex::default(),
            planned: Mutex::default(),
            running: Mutex::default(),
            freed: tokio::sync::Notify::new(),
            plan_failures: AtomicU32::new(0),
            run_failures: Mutex::default(),
            said: AtomicU32::new(0),
            last: Mutex::default(),
            session: OnceLock::new(),
            heartbeat: Mutex::default(),
            client: client_id(),
            ledger: OnceLock::new(),
            request: Mutex::default(),
            unmeasured: AtomicBool::new(false),
            unreached: AtomicBool::new(false),
            left_out: Mutex::default(),
            taught_stay: AtomicBool::new(false),
            heard: Mutex::default(),
            succeeded: AtomicBool::new(false),
            goes_on: AtomicBool::new(false),
            results: Mutex::default(),
            settled: Mutex::default(),
            told: Mutex::default(),
            done: Mutex::default(),
            meant: Mutex::default(),
            asks: OnceLock::new(),
            critic: OnceLock::new(),
            advisor: OnceLock::new(),
            vision: OnceLock::new(),
            arms: OnceLock::new(),
            guard: OnceLock::new(),
            questioned: AtomicBool::new(false),
            paused: AtomicBool::new(false),
            pause_asked: AtomicBool::new(false),
            drafts: learn::Drafts::default(),
            goals: OnceLock::new(),
            rules: OnceLock::new(),
            trials: OnceLock::new(),
            turned: Mutex::default(),
            inbox: OnceLock::new(),
        })
    }

    /// Holds every plan to `rules` from now on.
    #[must_use]
    pub fn with_rules(self: Arc<Self>, rules: Arc<rules::Rules>) -> Arc<Self> {
        // Set once, at start-up.
        let _ = self.rules.set(rules);
        self
    }

    /// Tells of the taught skills and the programs what `trials` showed.
    #[must_use]
    pub fn with_trials(self: Arc<Self>, trials: Arc<Trials>) -> Arc<Self> {
        // Set once, at start-up.
        let _ = self.trials.set(trials);
        self
    }

    /// What trials showed of the `kind` called `name`, made at `made_s`, as words behind it.
    pub(crate) fn tried(&self, kind: Kind, name: &str, made_s: f64) -> String {
        self.trials
            .get()
            .map_or_else(String::new, |t| t.told(kind, name, made_s))
    }

    /// Keeps finished missions in `ledger` from now on.
    #[must_use]
    pub fn with_ledger(self: Arc<Self>, ledger: Arc<Ledger>) -> Arc<Self> {
        // Set once, at start-up.
        let _ = self.ledger.set(ledger);
        self
    }

    /// Reports a failed step without what was measured over it, for an eval to say what that is
    /// worth.
    #[must_use]
    pub fn without_measurements(self: Arc<Self>) -> Arc<Self> {
        self.unmeasured.store(true, Ordering::Relaxed);
        self
    }

    /// Judges no plan by how well the hands get to its things, for an eval to say what that is worth.
    #[must_use]
    pub fn without_reach(self: Arc<Self>) -> Arc<Self> {
        self.unreached.store(true, Ordering::Relaxed);
        self
    }

    /// Plans as if the robot had none of the skills called `names`, for an eval to say what they are
    /// worth.
    #[must_use]
    pub fn without_skills(self: Arc<Self>, names: Vec<String>) -> Arc<Self> {
        *crate::lock(&self.left_out) = names;
        self
    }

    /// Keeps and forgets no taught skill, whatever becomes of the missions that use it: for an
    /// agent that may not teach the robot, such as one that only tries what it was taught.
    pub fn leave_taught_alone(&self) {
        self.taught_stay.store(true, Ordering::Relaxed);
    }

    /// Asks `critic` about each plan the model makes, before the operator sees it.
    #[must_use]
    pub fn with_critic(self: Arc<Self>, critic: Arc<dyn Critic>) -> Arc<Self> {
        // Set once, at start-up.
        let _ = self.critic.set(critic);
        self
    }

    /// Asks `advisor` how to fix a request's plans once they have failed twice.
    #[must_use]
    pub fn with_advisor(self: Arc<Self>, advisor: Arc<dyn advice::Advisor>) -> Arc<Self> {
        // Set once, at start-up.
        let _ = self.advisor.set(advisor);
        self
    }

    /// Holds `guard`'s locks on the whole robot while a mission runs: an act tool waits for the
    /// mission's end, and a mission for the act's.
    #[must_use]
    pub fn with_guard(self: Arc<Self>, guard: Arc<crate::guard::Guard>) -> Arc<Self> {
        // Set once, at start-up.
        let _ = self.guard.set(guard);
        self
    }

    /// Judges `goals` after every mission and at start, and counts the missions run for one.
    #[must_use]
    pub fn with_goals(self: Arc<Self>, goals: Arc<goals::Goals>) -> Arc<Self> {
        // Set once, at start-up.
        let _ = self.goals.set(goals);
        self
    }

    /// Checks where the arms ended against their named poses, and what they get to before a plan runs.
    pub fn set_arms(&self, arms: Arc<dyn Arms>) {
        // Set once, at start-up.
        let _ = self.arms.set(arms);
    }

    /// Checks each successful mission's goals through the camera too.
    #[must_use]
    pub fn with_vision(self: Arc<Self>, vision: camera::Vision) -> Arc<Self> {
        // Set once, at start-up.
        let _ = self.vision.set(vision);
        self
    }

    /// The robot the missions run on.
    pub(crate) fn robot(&self) -> &Arc<dyn RobotPort> {
        &self.robot
    }

    /// What the world model remembers of its objects.
    pub(crate) fn world_memory(&self) -> &WorldMemory {
        &self.world
    }

    /// The keep-out zone a point of the map is in, if any.
    pub(crate) fn keep_out_at(&self, x: f64, y: f64) -> Option<crate::zones::Zone> {
        self.guard.get()?.zones()?.at(x, y)
    }

    /// Where the world model publishes its objects.
    pub(crate) fn objects_topic(&self) -> Option<crate::profile::TopicRef> {
        self.profile.world.as_ref()?.objects.clone()
    }

    /// Topics the profile keeps from being read, for the triggers that watch topics.
    pub(crate) fn read_deny(&self) -> &[String] {
        self.profile
            .ros_tools
            .as_ref()
            .map_or(&[], |c| c.read_deny.as_slice())
    }

    /// The profile's turn on the spot, for a look around: none when it names none.
    #[must_use]
    pub fn turn_skill(&self) -> Option<&crate::profile::TurnSkill> {
        self.config.checks.turn.as_ref()
    }

    /// Where finished missions are kept, if anywhere.
    #[must_use]
    pub fn ledger(&self) -> Option<&Arc<Ledger>> {
        self.ledger.get()
    }

    /// Proposes fixes into `inbox` after a step fails again. Set once the agent's tools are
    /// known, as a fix calls one of them.
    pub fn use_inbox(&self, inbox: Arc<inbox::Inbox>) {
        // Set once, at start-up.
        let _ = self.inbox.set(inbox);
    }

    /// The operator's goals, when they are kept.
    #[must_use]
    pub fn goals(&self) -> Option<&Arc<goals::Goals>> {
        self.goals.get()
    }

    /// `run_mission`, the one tool: it checks a plan, and runs it once the operator approves.
    #[must_use]
    pub fn tools(self: &Arc<Self>) -> [Arc<dyn Tool>; 1] {
        [Arc::new(RunMission(Arc::clone(self)))]
    }

    /// Connects to the session so missions can report; also loads the catalog, so the first
    /// turn's plan tool already lists the skills.
    pub fn attach(self: &Arc<Self>, session: SessionHandle) {
        let mut events = session.subscribe();
        if self.session.set(session).is_err() {
            return;
        }
        // What an earlier NervROS left is settled beside the loop below, which must hear the
        // operator's first words before the model plans for them.
        let settle = Arc::clone(self);
        tokio::spawn(async move {
            settle.settle_interrupted().await;
            settle.settle_goals_at_start().await;
        });
        // Held weakly, so that the missions end with the session.
        let me = Arc::downgrade(self);
        let first = Arc::clone(self);
        tokio::spawn(async move {
            first.start_heartbeat().await;
            if let Err(e) = first.catalog().await {
                tracing::info!(error = %e, "no mission catalog yet");
            }
            drop(first);
            // A message of the operator's resets the retry limits.
            loop {
                let event = events.recv().await;
                let Some(me) = me.upgrade() else { return };
                if let Ok(event) = &event {
                    lock(&me.turned).hear(event);
                }
                match event {
                    // Said while the agent works, or in answer to a question, it adds to the
                    // request rather than replacing it.
                    Ok(Event::Answered {
                        answer: Some(text), ..
                    }) => me.asked_more(&text),
                    Ok(Event::Steer { text, .. }) => {
                        // Another amount than the one they answered with.
                        if amounts::any(&text) {
                            lock(&me.settled).clear();
                        }
                        me.asked_more(&text);
                    }
                    Ok(Event::User { text, .. }) => me.asked(text),
                    Ok(Event::Reply { text, .. }) => {
                        let asks = text.trim_end().ends_with('?');
                        me.goes_on.store(asks, Ordering::SeqCst);
                    }
                    // The model has answered the report of the request's last mission, and sent no
                    // other: what was only for this request is over.
                    Ok(Event::TurnFinished { .. }) => {
                        if me.succeeded.swap(false, Ordering::SeqCst)
                            && !me.goes_on.load(Ordering::SeqCst)
                            && !me.busy()
                        {
                            me.end_once();
                        }
                    }
                    // Its own answers repeat a plan's amounts, given or not.
                    Ok(Event::ToolFinished { tool, data, .. }) if tool != tool::NAME => {
                        me.found(data);
                    }
                    Ok(Event::Restored { exchanges }) => {
                        let theirs = exchanges.iter().filter(|(operator, _)| *operator);
                        theirs.for_each(|(_, text)| me.hear(text));
                    }
                    Ok(Event::StartedAfresh) => {
                        lock(&me.heard).clear();
                        lock(&me.request).clear();
                    }
                    Ok(_) | Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => return,
                }
            }
        });
    }

    /// Takes a new message of the operator's: a new request, or their word on the one there is.
    fn asked(&self, text: String) {
        // The agent asked them something, or they want another try: "yes", "try again".
        let answers = self.goes_on.swap(false, Ordering::SeqCst);
        let goes_on = answers || sanity::another_try(&text);
        if goes_on && (sanity::another_try(&text) || sanity::yes_or_no(&text)) {
            self.asked_more(&text);
        } else {
            self.hear(&text);
            if let Some(guard) = self.guard.get() {
                guard.begin_request();
            }
            *lock(&self.request) = text;
            self.said.fetch_add(1, Ordering::SeqCst);
            lock(&self.settled).clear();
            lock(&self.told).clear();
        }
        if !goes_on && !self.busy() {
            self.end_once();
        }
        self.plan_failures.store(0, Ordering::SeqCst);
        lock(&self.run_failures).clear();
        self.questioned.store(false, Ordering::SeqCst);
        lock(&self.results).clear();
        *lock(&self.last) = None;
    }

    /// Adds `text` to the request: said while the agent works on it, or in answer to a question.
    fn asked_more(&self, text: &str) {
        self.hear(text);
        if let Some(guard) = self.guard.get() {
            guard.begin_request();
        }
        let mut request = lock(&self.request);
        let said = request.trim_end_matches([' ', '.', '!']).len();
        request.truncate(said);
        let _ = write!(request, " ({text})");
        self.said.fetch_add(1, Ordering::SeqCst);
    }

    /// Keeps a publisher for the heartbeat, if the profile names where; the session's pulse
    /// sends the beats.
    async fn start_heartbeat(&self) {
        let Some(topic) = &self.config.heartbeat else {
            return;
        };
        match self.robot.publisher(topic, HEARTBEAT).await {
            Ok(publisher) => {
                *lock(&self.heartbeat) = Some(publisher);
            }
            Err(e) => self.emit(Event::Notice {
                text: format!(
                    "no heartbeat on {topic} ({e}): a mission will not stop by itself if NervROS stops"
                ),
            }),
        }
    }

    /// Reports into the session, once one is attached.
    fn emit(&self, event: Event) {
        if let Some(s) = self.session.get() {
            s.emit(event);
        }
    }

    /// Ends the zones that were only for what the robot was asked for, and says so.
    fn end_once(&self) {
        let Some(zones) = self.guard.get().and_then(|g| g.zones()) else {
            return;
        };
        let (zones, session) = (Arc::clone(zones), self.session.get().cloned());
        // It writes the zones' file; nothing waits for it but the notice.
        tokio::task::spawn_blocking(move || {
            let ended = zones.end_once();
            if let Some(session) = session.filter(|_| !ended.is_empty()) {
                session.emit(Event::Notice {
                    text: format!("Gone, as it was for this once: {}.", ended.join(", ")),
                });
            }
        });
    }

    /// Whether a mission is running now.
    #[must_use]
    pub fn busy(&self) -> bool {
        lock(&self.running).is_some()
    }

    /// How many seconds the executor lets a mission run once this agent's heartbeat stops, or
    /// `None` when nothing beats and a mission runs on alone.
    #[must_use]
    pub fn deadman_s(&self) -> Option<f64> {
        lock(&self.heartbeat)
            .is_some()
            .then_some(self.config.heartbeat_timeout_s)
    }

    /// The pause, or with false the resume, `text` orders when it applies now: the executor can
    /// pause, a mission runs, and it is not so already. Otherwise the words are the model's.
    #[must_use]
    pub fn pause_order(&self, text: &str) -> Option<bool> {
        let on = crate::session::pause_word(text)?;
        let paused = self.paused.load(Ordering::SeqCst) || self.pause_asked.load(Ordering::SeqCst);
        (self.config.pause.is_some() && self.busy() && on != paused).then_some(on)
    }

    /// Pauses the running mission, or with `on` false lets it go on, through the executor's
    /// `PauseMission`; what the executor answered goes to the session as a notice.
    pub async fn pause(&self, on: bool, reason: &str) {
        let text = match &self.config.pause {
            None => "this robot's executor cannot pause a mission; stop it instead".to_owned(),
            Some(service) => match self
                .robot
                .call(
                    service,
                    "nervros_interfaces/srv/PauseMission",
                    json!({"pause": on, "reason": reason}),
                    SERVICE_TIMEOUT,
                )
                .await
            {
                Ok(r) => {
                    if r["ok"].as_bool() == Some(true) {
                        self.pause_asked.store(on, Ordering::SeqCst);
                    }
                    r["message"].as_str().unwrap_or_default().to_owned()
                }
                Err(e) => format!(
                    "the robot did not answer the {}: {e}",
                    if on { "pause" } else { "resume" }
                ),
            },
        };
        self.emit(Event::Notice { text });
    }

    /// What the operator said last.
    pub(crate) fn request(&self) -> String {
        lock(&self.request).clone()
    }

    /// The catalog as last read, for what draws it without waiting on the robot.
    #[must_use]
    pub fn cached_catalog(&self) -> Option<Arc<Catalog>> {
        lock(&self.catalog).clone()
    }

    /// Reads the catalog again now: a skill was taught, kept or forgotten, and the next plan and
    /// the window's list of taught skills both need it as it is. With a `new_body`, a plan that
    /// failed before may work now though it reads the same, as it names the skill, not its body;
    /// keeping or forgetting one changes no body, so the guard against rerunning it stands.
    pub(crate) async fn reload_catalog(&self, new_body: bool) {
        *lock(&self.catalog) = None;
        if new_body {
            *lock(&self.last) = None;
        }
        let _ = self.catalog().await;
    }

    /// Whether mission `id` holds the mission slot.
    fn runs(&self, id: &str) -> bool {
        lock(&self.running).as_ref().is_some_and(|r| r.id == id)
    }

    /// The cancel of mission `id`'s goal, while it runs.
    fn canceller(&self, id: &str) -> Option<nervros_ros::CancelFn> {
        lock(&self.running)
            .as_ref()
            .filter(|r| r.id == id)
            .and_then(|r| r.cancel.clone())
    }

    /// Frees the mission slot, if mission `id` still holds it.
    fn release(&self, id: &str) {
        let mut running = lock(&self.running);
        if running.as_ref().is_some_and(|r| r.id == id) {
            *running = None;
            self.freed.notify_waiters();
        }
    }

    /// Returns once no mission holds the slot.
    pub(crate) async fn idle(&self) {
        loop {
            let freed = self.freed.notified();
            tokio::pin!(freed);
            // Listening before the look, so a release between the two is not missed.
            freed.as_mut().enable();
            if !self.busy() {
                return;
            }
            freed.await;
        }
    }
}
