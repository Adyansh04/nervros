//! What NervROS last saw of Nav2: whether it is up, how sure it is of where the robot is, what it
//! is doing, and what slows it down.

use std::collections::VecDeque;
use std::fmt::Write as _;
use std::sync::{Arc, Mutex, Weak};
use std::time::Duration;

use futures::StreamExt as _;
use nervros_ros::RobotPort;
use serde::Serialize;
use serde_json::{Value, json};

use super::Nav2Config;
use crate::integrations::has_action;
use crate::tools::{Risk, Tool, ToolOutcome, ToolSpec};
use crate::zones::Zones;

/// How often the watcher looks.
const PERIOD: Duration = Duration::from_secs(3);
/// How long one read may wait.
const READ_WAIT: Duration = Duration::from_millis(400);
/// Feedback older than this is from a walk that ended.
const FEEDBACK_FRESH: Duration = Duration::from_secs(3);
/// How often the graph is read again for the actions Nav2 serves.
const GRAPH_EVERY: u32 = 10;
/// How long a failed or ended subscription to the tree's log waits before it is made again.
const RESUBSCRIBE: Duration = Duration::from_secs(5);
/// Failures of its behaviour tree kept to say why a walk recovered.
const KEPT_FAILURES: usize = 8;
/// Said while the collision monitor's node is not on the graph.
const NO_MONITOR: &str = "collision monitor not running";
/// Nav2's actions that move the base, by the name each runs under.
pub(super) const MOVING: [&str; 13] = [
    "navigate_to_pose",
    "navigate_through_poses",
    "follow_waypoints",
    "follow_gps_waypoints",
    "follow_path",
    "follow_object",
    "compute_and_track_route",
    "spin",
    "drive_on_heading",
    "backup",
    "assisted_teleop",
    "dock_robot",
    "undock_robot",
];

/// A walk's progress, from its feedback.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub(super) struct Walk {
    /// Metres still to go.
    pub(super) remaining_m: f64,
    /// Nav2's estimate of the time it still takes, s.
    pub(super) eta_s: f64,
    /// How often it recovered (cleared costmaps, spun, waited) on the way.
    pub(super) recoveries: u64,
}

/// What NervROS last saw of Nav2.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub(super) struct Seen {
    /// Whether the navigation lifecycle manager says its nodes are active; none when it did not
    /// answer.
    pub(super) active: Option<bool>,
    /// How sure localization is: the position's spread (one standard deviation), m.
    pub(super) spread_m: Option<f64>,
    /// The actions moving the base now.
    pub(super) running: Vec<String>,
    /// The walk under way, from its feedback.
    pub(super) walk: Option<Walk>,
    /// What the collision monitor does now and for which polygon, while it does anything.
    pub(super) monitor: Option<(String, String)>,
    /// Whether the collision monitor's node is on the graph; none when the graph was not read.
    pub(super) monitor_up: Option<bool>,
    /// The speed limit Nav2's controller is under, as said; none when there is none.
    pub(super) limit: Option<String>,
    /// Whether it was ever heard from.
    pub(super) heard: bool,
    /// What failed in its behaviour tree lately: when, and which node. For `nav_status` alone.
    pub(super) failures: Vec<(f64, String)>,
}

impl Seen {
    /// Whether the base is being moved by Nav2.
    pub(super) fn moving(&self) -> bool {
        !self.running.is_empty()
    }

    /// Whether it runs.
    fn headline(&self) -> &'static str {
        match self.active {
            _ if !self.heard => "Nav2: not heard from",
            Some(true) => "Nav2: up",
            Some(false) => "Nav2: its nodes are not active",
            None => "Nav2",
        }
    }

    /// What holds until it changes: whether Nav2 runs, and that nothing watches the base's way.
    pub(super) fn lasting(&self) -> Vec<String> {
        let unwatched = self.heard && self.monitor_up == Some(false);
        [Some(self.headline()), unwatched.then_some(NO_MONITOR)]
            .into_iter()
            .flatten()
            .map(str::to_owned)
            .collect()
    }

    /// What it does and how it stands, a headline first.
    pub(super) fn parts(&self) -> Vec<String> {
        let mut parts = vec![self.headline().to_owned()];
        if !self.heard {
            return parts;
        }
        if let Some(s) = self.spread_m {
            parts.push(if s < 0.01 {
                "localized to within a centimetre".to_owned()
            } else {
                format!("localized to ±{s:.2} m")
            });
        }
        if self.running.is_empty() {
            parts.push("idle".to_owned());
        } else {
            let mut doing = format!("moving the base ({})", self.running.join(", "));
            if let Some(w) = &self.walk {
                let _ = write!(
                    doing,
                    ": {:.1} m to go, about {:.0} s",
                    w.remaining_m, w.eta_s
                );
                if w.recoveries > 0 {
                    let _ = write!(doing, ", {}", crate::counted(w.recoveries, "recovery"));
                }
            }
            parts.push(doing);
        }
        if self.monitor_up == Some(false) {
            parts.push(NO_MONITOR.to_owned());
        } else if let Some((action, polygon)) = &self.monitor {
            parts.push(format!("collision monitor {action} ({polygon})"));
        }
        if let Some(limit) = &self.limit {
            parts.push(format!("speed limit {limit}"));
        }
        parts
    }

    /// The same, for `nav_status`.
    pub(super) fn json(&self) -> Value {
        json!({
            "active": self.active,
            "localization_spread_m": self.spread_m.map(|s| (s * 1000.0).round() / 1000.0),
            "moving": self.running,
            "walk": self.walk,
            "collision_monitor": match (&self.monitor, self.monitor_up) {
                (_, Some(false)) => json!("not running: nothing watches the base's way for obstacles"),
                (Some((a, p)), _) => json!({"doing": a, "polygon": p}),
                (None, _) => json!("quiet: nothing is inside its polygons, or it does not say"),
            },
            "speed_limit": self.limit,
            "recent_failures": self.failures.iter().map(|(at, node)| json!({
                "node": node,
                "seconds_ago": (crate::now_s() - at).round(),
            })).collect::<Vec<_>>(),
        })
    }
}

/// Keeps [`Seen`] fresh in the background while the session lives.
#[derive(Debug)]
pub(super) struct Watcher {
    seen: Mutex<Option<Seen>>,
    config: Nav2Config,
    /// The collision monitor's state topic, when it publishes one.
    state_topic: Mutex<Option<String>>,
    /// See [`Seen::monitor_up`].
    monitor_up: Mutex<Option<bool>>,
    /// See [`Seen::failures`].
    failures: Arc<Mutex<VecDeque<(f64, String)>>>,
    /// The moving actions Nav2 served when the graph last answered: a read that fails says
    /// nothing of them, and an empty list would read as idle.
    served: Mutex<Vec<String>>,
    /// Whether anything publishes the localizer's pose: a dead one's last spread is not now's.
    pose_up: Mutex<Option<bool>>,
}

/// Keeps what fails in Nav2's behaviour tree, for as long as anyone holds `kept`.
async fn keep_failures(
    topic: String,
    robot: Arc<dyn RobotPort>,
    kept: Weak<Mutex<VecDeque<(f64, String)>>>,
) {
    // A subscription that fails or ends, as when Nav2 restarts, is made again.
    while kept.strong_count() > 0 {
        if let Ok(mut logs) = robot
            .messages(&topic, "nav2_msgs/msg/BehaviorTreeLog")
            .await
        {
            while let Some(Ok(log)) = logs.next().await {
                let Some(kept) = kept.upgrade() else { return };
                let mut kept = crate::lock(&kept);
                // When it was heard: a tree's stamps may be sim time, or missing.
                let now = crate::now_s();
                kept.extend(failed_nodes(&log).into_iter().map(|node| (now, node)));
                while kept.len() > KEPT_FAILURES {
                    kept.pop_front();
                }
            }
        }
        tokio::time::sleep(RESUBSCRIBE).await;
    }
}

/// The nodes of a log that were at work and failed. A condition failing from idle is the tree
/// asking a question, not something going wrong.
fn failed_nodes(log: &Value) -> Vec<String> {
    log["event_log"]
        .as_array()
        .map_or(&[][..], Vec::as_slice)
        .iter()
        .filter(|e| e["previous_status"] == "RUNNING" && e["current_status"] == "FAILURE")
        .filter_map(|e| e["node_name"].as_str().map(str::to_owned))
        .collect()
}

impl Watcher {
    /// Starts watching.
    pub(super) fn start(config: &Nav2Config, robot: Arc<dyn RobotPort>) -> Arc<Self> {
        let watcher = Arc::new(Self {
            seen: Mutex::new(None),
            config: config.clone(),
            state_topic: Mutex::new(None),
            monitor_up: Mutex::new(None),
            failures: Arc::default(),
            served: Mutex::default(),
            pose_up: Mutex::new(None),
        });
        // Both detached: each holds what it fills weakly and ends once that is dropped.
        tokio::spawn(keep_failures(
            config.name("behavior_tree_log"),
            Arc::clone(&robot),
            Arc::downgrade(&watcher.failures),
        ));
        let weak = Arc::downgrade(&watcher);
        tokio::spawn(async move {
            let mut served: Vec<String> = Vec::new();
            let mut looks = 0_u32;
            loop {
                let Some(watcher) = weak.upgrade() else {
                    return;
                };
                if looks.is_multiple_of(GRAPH_EVERY) {
                    served = watcher.served(robot.as_ref()).await;
                }
                looks = looks.wrapping_add(1);
                let seen = watcher.look(robot.as_ref(), &served).await;
                // As a session starts, the two may not have found each other yet: one look in vain
                // tells nothing.
                if seen.heard || looks > 1 {
                    *crate::lock(&watcher.seen) = Some(seen);
                }
                drop(watcher);
                tokio::time::sleep(PERIOD).await;
            }
        });
        watcher
    }

    /// What it last saw; none until it has looked and had time for an answer.
    pub(super) fn seen(&self) -> Option<Seen> {
        crate::lock(&self.seen).clone()
    }

    /// Looks now, rather than at its next round.
    pub(super) async fn now(&self, robot: &dyn RobotPort) -> Seen {
        let served = self.served(robot).await;
        let seen = self.look(robot, &served).await;
        *crate::lock(&self.seen) = Some(seen.clone());
        seen
    }

    /// The moving actions Nav2 serves, and the collision monitor's state topic; the last ones
    /// known when the graph does not answer.
    async fn served(&self, robot: &dyn RobotPort) -> Vec<String> {
        let Ok(graph) = robot.graph_detail().await else {
            return crate::lock(&self.served).clone();
        };
        let pose = robot.endpoints(&self.config.name("amcl_pose")).await;
        *crate::lock(&self.pose_up) = pose.ok().map(|e| !e.publishers.is_empty());
        let monitor = self.config.monitor_node();
        let monitored = graph
            .nodes
            .iter()
            .any(|n| n.trim_start_matches('/') == monitor.trim_start_matches('/'));
        // A dead monitor's last state, latched, would read as what it does now.
        *crate::lock(&self.monitor_up) = Some(monitored);
        if monitored
            && let Ok(values) =
                crate::integrations::get_params(robot, &monitor, &["state_topic".to_owned()]).await
            && let Some(topic) = values
                .first()
                .and_then(|(v, _)| v.as_str())
                .filter(|t| !t.is_empty())
        {
            *crate::lock(&self.state_topic) =
                Some(crate::integrations::resolve(&self.config.namespace, topic));
        }
        let served: Vec<String> = MOVING
            .iter()
            .map(|a| self.config.name(a))
            .filter(|a| has_action(&graph.topics, a))
            .collect();
        crate::lock(&self.served).clone_from(&served);
        served
    }

    async fn look(&self, robot: &dyn RobotPort, served: &[String]) -> Seen {
        let c = &self.config;
        let (is_active, trigger, nothing) = super::asked(c);
        let names = (
            is_active,
            c.name("amcl_pose"),
            format!("{}/_action/feedback", c.name("navigate_to_pose")),
            c.name("speed_limit"),
        );
        let lifecycle = robot.call(&names.0, trigger, nothing, READ_WAIT);
        let pose = robot.latest(
            &names.1,
            "geometry_msgs/msg/PoseWithCovarianceStamped",
            READ_WAIT,
        );
        let statuses = futures::future::join_all(served.iter().map(|a| async move {
            let status = robot
                .latest(
                    &format!("{a}/_action/status"),
                    "action_msgs/msg/GoalStatusArray",
                    READ_WAIT,
                )
                .await;
            (a.clone(), status.is_ok_and(|s| running(&s)))
        }));
        let feedback = robot.latest_fresh(
            &names.2,
            "nav2_msgs/action/NavigateToPose_FeedbackMessage",
            READ_WAIT,
            FEEDBACK_FRESH,
        );
        let limit = robot.latest(&names.3, "nav2_msgs/msg/SpeedLimit", READ_WAIT);
        let state_topic = crate::lock(&self.state_topic).clone();
        let monitor = async {
            match state_topic {
                Some(t) => robot
                    .latest(&t, "nav2_msgs/msg/CollisionMonitorState", READ_WAIT)
                    .await
                    .ok(),
                None => None,
            }
        };
        let (lifecycle, pose, statuses, feedback, limit, monitor) =
            tokio::join!(lifecycle, pose, statuses, feedback, limit, monitor);
        let running: Vec<String> = statuses
            .into_iter()
            .filter(|(_, r)| *r)
            .map(|(a, _)| a.rsplit('/').next().unwrap_or(&a).to_owned())
            .collect();
        let heard = lifecycle.is_ok() || pose.is_ok() || !served.is_empty();
        Seen {
            active: lifecycle.ok().and_then(|r| r["success"].as_bool()),
            spread_m: pose
                .ok()
                .filter(|_| *crate::lock(&self.pose_up) != Some(false))
                .and_then(|p| spread(&p)),
            walk: feedback
                .ok()
                .filter(|_| running.iter().any(|r| r == "navigate_to_pose"))
                .and_then(|f| walk(&f["feedback"])),
            running,
            monitor: monitor.and_then(|m| monitoring(&m)),
            monitor_up: *crate::lock(&self.monitor_up),
            limit: limit.ok().and_then(|l| limit_words(&l)),
            heard,
            failures: crate::lock(&self.failures).iter().cloned().collect(),
        }
    }
}

/// `nav_status`: what Nav2 is doing now, read fresh.
pub(super) struct NavStatus {
    spec: ToolSpec,
    watcher: Arc<Watcher>,
    robot: Arc<dyn RobotPort>,
    zones: Arc<Zones>,
}

impl NavStatus {
    pub(super) fn new(watcher: Arc<Watcher>, robot: Arc<dyn RobotPort>, zones: Arc<Zones>) -> Self {
        let spec = ToolSpec::new(
            "nav_status",
            "Nav2 now: whether its servers are up, how sure localization is of where the robot \
             stands, what moves the base and how far it has to go, what the collision monitor \
             is doing, the speed limit in force, and the zones.",
            json!({"type": "object", "properties": {}, "additionalProperties": false}),
            Risk::Observe,
        );
        Self {
            spec,
            watcher,
            robot,
            zones,
        }
    }
}

#[async_trait::async_trait]
impl Tool for NavStatus {
    fn spec(&self) -> std::borrow::Cow<'_, ToolSpec> {
        std::borrow::Cow::Borrowed(&self.spec)
    }

    async fn call(&self, _args: Value) -> ToolOutcome {
        let seen = self.watcher.now(self.robot.as_ref()).await;
        if !seen.heard {
            return ToolOutcome::failed(
                "Nav2 did not answer: its lifecycle manager, localization and actions are all \
                 silent",
            );
        }
        let mut out = seen.json();
        let zones = self.zones.in_force();
        let count =
            |keep: fn(&crate::zones::Zone) -> bool| zones.iter().filter(|z| keep(z)).count();
        out["zones"] = json!({
            "keep_out": count(crate::zones::Zone::keeps_out),
            "keep_in": count(crate::zones::Zone::keeps_in),
            "slow": zones.len() - count(crate::zones::Zone::keeps_out) - count(crate::zones::Zone::keeps_in),
        });
        ToolOutcome::ok(out)
    }
}

/// Whether an action's status array has a goal accepted, running or being cancelled.
fn running(status: &Value) -> bool {
    status["status_list"]
        .as_array()
        .into_iter()
        .flatten()
        .any(|s| matches!(s["status"].as_u64(), Some(1..=3)))
}

/// The position's spread from a pose's covariance: the larger of x's and y's.
fn spread(pose: &Value) -> Option<f64> {
    let cov = pose["pose"]["covariance"].as_array()?;
    let (xx, yy) = (cov.first()?.as_f64()?, cov.get(7)?.as_f64()?);
    Some(xx.max(yy).max(0.0).sqrt())
}

fn walk(feedback: &Value) -> Option<Walk> {
    let secs = |d: &Value| {
        let s = d["sec"].as_f64()?;
        Some(s + d["nanosec"].as_f64().unwrap_or(0.0) / 1e9)
    };
    Some(Walk {
        remaining_m: feedback["distance_remaining"].as_f64()?,
        eta_s: secs(&feedback["estimated_time_remaining"]).unwrap_or(0.0),
        recoveries: feedback["number_of_recoveries"].as_u64().unwrap_or(0),
    })
}

/// What the collision monitor does, in words, unless it does nothing.
fn monitoring(state: &Value) -> Option<(String, String)> {
    let doing = match state["action_type"].as_u64()? {
        1 => "stopping the robot",
        2 => "slowing the robot",
        3 => "keeping its distance",
        4 => "limiting its speed",
        _ => return None,
    };
    let polygon = state["polygon_name"].as_str().unwrap_or_default();
    Some((doing.to_owned(), polygon.to_owned()))
}

/// The limit a `SpeedLimit` sets, in words; none for 0 or 100 per cent, which set none.
fn limit_words(limit: &Value) -> Option<String> {
    let v = limit["speed_limit"].as_f64().filter(|v| *v > 0.0)?;
    if limit["percentage"].as_bool() == Some(true) {
        (v < 100.0).then(|| format!("{v:.0}%"))
    } else {
        Some(format!("{v:.2} m/s"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_work_that_failed_counts_as_a_failure() {
        let log = json!({"event_log": [
            {"node_name": "ComputePathToPose", "previous_status": "RUNNING",
             "current_status": "FAILURE", "timestamp": {"sec": 5, "nanosec": 0}},
            {"node_name": "GoalUpdated", "previous_status": "IDLE",
             "current_status": "FAILURE", "timestamp": {"sec": 5, "nanosec": 0}},
            {"node_name": "FollowPath", "previous_status": "RUNNING",
             "current_status": "SUCCESS", "timestamp": {"sec": 5, "nanosec": 0}},
        ]});
        assert_eq!(failed_nodes(&log), ["ComputePathToPose".to_owned()]);
        assert!(failed_nodes(&json!({})).is_empty());
    }

    #[tokio::test]
    async fn a_monitor_that_does_not_run_is_not_asked() {
        let graph = nervros_ros::GraphDetail {
            nodes: vec!["/bt_navigator".to_owned()],
            ..nervros_ros::GraphDetail::default()
        };
        // It would answer if it were asked: only the graph says that it does not run.
        let parameters = "/collision_monitor/list_parameters";
        let robot = Arc::new(
            nervros_ros::fake::FakeRobot::new()
                .with_graph(graph)
                .with_service(parameters, |_| Ok(json!({}))),
        );
        let port: Arc<dyn RobotPort> = robot.clone();
        let watcher = Watcher::start(&Nav2Config::default(), Arc::clone(&port));
        assert_eq!(watcher.now(port.as_ref()).await.monitor_up, Some(false));
        let asked = robot.calls();
        assert!(asked.iter().all(|(s, _)| s != parameters), "{asked:?}");
    }

    #[tokio::test(start_paused = true)]
    async fn nothing_is_said_of_a_stack_before_it_had_time_to_answer() {
        let port: Arc<dyn RobotPort> = Arc::new(nervros_ros::fake::FakeRobot::new());
        let watcher = Watcher::start(&Nav2Config::default(), port);
        assert_eq!(watcher.seen(), None, "it has not looked");
        tokio::time::sleep(PERIOD / 2).await;
        assert_eq!(
            watcher.seen(),
            None,
            "its first look may have come too early"
        );
        tokio::time::sleep(PERIOD * 2).await;
        let seen = watcher.seen().unwrap();
        assert_eq!(seen.lasting(), ["Nav2: not heard from"]);
    }

    #[test]
    fn a_collision_monitor_gone_from_the_graph_is_not_taken_for_quiet() {
        let gone = Seen {
            active: Some(true),
            heard: true,
            monitor: Some(("stopping the robot".into(), "PolygonStop".into())),
            monitor_up: Some(false),
            ..Seen::default()
        };
        assert!(
            gone.parts()
                .join("; ")
                .contains("collision monitor not running")
        );
        assert!(
            gone.json()["collision_monitor"]
                .as_str()
                .is_some_and(|m| m.starts_with("not running"))
        );
    }

    #[test]
    fn the_line_says_what_nav2_does_and_what_slows_it() {
        let idle = Seen {
            active: Some(true),
            spread_m: Some(0.05),
            heard: true,
            ..Seen::default()
        };
        assert_eq!(
            idle.parts().join("; "),
            "Nav2: up; localized to ±0.05 m; idle"
        );
        let walking = Seen {
            running: vec!["navigate_to_pose".into()],
            walk: Some(Walk {
                remaining_m: 3.21,
                eta_s: 8.6,
                recoveries: 1,
            }),
            monitor: Some(("slowing the robot".into(), "PolygonSlow".into())),
            limit: Some("30%".into()),
            ..idle
        };
        assert_eq!(
            walking.parts().join("; "),
            "Nav2: up; localized to ±0.05 m; moving the base (navigate_to_pose): 3.2 m to go, \
             about 9 s, 1 recovery; collision monitor slowing the robot (PolygonSlow); speed \
             limit 30%"
        );
        assert_eq!(Seen::default().parts().join("; "), "Nav2: not heard from");
        // None of what it does at the moment holds for long enough to be told.
        assert_eq!(walking.lasting(), ["Nav2: up"]);
        let unwatched = Seen {
            monitor_up: Some(false),
            ..walking
        };
        assert_eq!(
            unwatched.lasting(),
            ["Nav2: up", "collision monitor not running"]
        );
        assert_eq!(Seen::default().lasting(), ["Nav2: not heard from"]);
    }

    #[test]
    fn statuses_spreads_and_limits_read_as_nav2_means_them() {
        assert!(running(
            &json!({"status_list": [{"status": 4}, {"status": 2}]})
        ));
        assert!(!running(
            &json!({"status_list": [{"status": 4}, {"status": 6}]})
        ));
        let mut cov = vec![0.0; 36];
        cov[0] = 0.0025;
        cov[7] = 0.0016;
        let s = spread(&json!({"pose": {"covariance": cov}})).unwrap();
        assert!((s - 0.05).abs() < 1e-9);
        assert_eq!(
            limit_words(&json!({"percentage": true, "speed_limit": 30.0})),
            Some("30%".into())
        );
        assert_eq!(
            limit_words(&json!({"percentage": true, "speed_limit": 0.0})),
            None
        );
        assert_eq!(
            limit_words(&json!({"percentage": false, "speed_limit": 0.2})),
            Some("0.20 m/s".into())
        );
        assert_eq!(
            monitoring(&json!({"action_type": 0, "polygon_name": ""})),
            None
        );
    }
}
