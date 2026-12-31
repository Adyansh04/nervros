//! The connection check: whether the robot offers everything the profile names. The CLI prints
//! it and the GUI shows it on its Doctor tab; `health_check` gives the agent the same, with the
//! cameras' rates, the robot's place on the map, the executor's state, and the known problems
//! the incident playbooks check for.

use std::borrow::Cow;
use std::sync::Arc;
use std::time::Duration;

use async_trait::async_trait;
use nervros_ros::RobotPort;
use serde_json::{Value, json};

use crate::profile::{Profile, WorldConfig};
use crate::tools::{Risk, Tool, ToolKind, ToolOutcome, ToolSpec};

const SERVICE_WAIT: Duration = Duration::from_secs(5);

/// Where a simulator sends its time.
const CLOCK: &str = "/clock";

/// One line of the report.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Check {
    /// Whether it passed.
    pub ok: bool,
    /// What was checked, with the names involved.
    pub what: String,
}

/// Checks the interface files, every tool, the camera, the world model and the mission
/// executor. Call it after discovery has had a moment.
pub async fn run(profile: &Profile, robot: &dyn RobotPort) -> Vec<Check> {
    let mut out = Vec::new();
    let mut report = |ok: bool, what: String| out.push(Check { ok, what });
    let graph = match robot.graph().await {
        Ok(g) => g,
        Err(e) => {
            report(false, format!("reading the ROS graph: {e}"));
            return out;
        }
    };
    let has_topic = |t: &str| graph.topics.iter().any(|(name, _)| name == t);
    // Hundreds of files to parse: off the threads that serve the stop.
    let owned = profile.clone();
    let loaded = tokio::task::spawn_blocking(move || {
        crate::schemas::RosidlSchemas::load(&owned).map(|s| s.len())
    })
    .await;
    match loaded {
        Ok(Ok(n)) => report(
            n > 0 || profile.tools.is_empty(),
            format!("{n} interface definitions loaded"),
        ),
        Ok(Err(e)) => report(false, format!("interface files: {e}")),
        Err(e) => report(false, format!("interface files: {e}")),
    }
    if let Some(check) = clock_check(profile.ros.use_sim_time, robot).await {
        report(check.ok, check.what);
    }
    // A robot that is down answers no service: waited for together, that is one wait, not one
    // per service.
    let tools = futures::future::join_all(profile.tools.iter().map(|t| async move {
        match t.kind {
            ToolKind::Service => {
                robot
                    .service_available(&t.ros_name, &t.ros_type, SERVICE_WAIT)
                    .await
            }
            ToolKind::Topic => has_topic(&t.ros_name),
        }
    }))
    .await;
    for (t, ok) in profile.tools.iter().zip(tools) {
        report(
            ok,
            format!("tool {} -> {} ({})", t.name, t.ros_name, t.ros_type),
        );
    }
    if let Some(look) = &profile.look {
        report(has_topic(&look.image), format!("look image {}", look.image));
        report(
            has_topic(&look.detections.topic),
            format!("look detections {}", look.detections.topic),
        );
    }
    if let Some(world) = &profile.world {
        for check in world_checks(world, robot, &has_topic).await {
            report(check.ok, check.what);
        }
    }
    if let Some(m) = &profile.mission {
        out.extend(mission_checks(m, robot).await);
    }
    out.extend(crate::integrations::discover(profile, robot).await);
    out
}

/// A line per service of the executor, whether it answers.
async fn mission_checks(m: &crate::profile::MissionConfig, robot: &dyn RobotPort) -> Vec<Check> {
    let mut services = vec![
        (
            "validate",
            &m.validate,
            "nervros_interfaces/srv/ValidateMission",
        ),
        ("catalog", &m.catalog, "nervros_interfaces/srv/GetCatalog"),
        ("stop", &m.stop, "nervros_interfaces/srv/StopAll"),
    ];
    // Each optional service the profile names is one the agent will call.
    let optional = [
        ("pause", &m.pause, "nervros_interfaces/srv/PauseMission"),
        (
            "checkpoint",
            &m.checkpoint,
            "nervros_interfaces/srv/Checkpoint",
        ),
        (
            "preview",
            &m.preview,
            "nervros_interfaces/srv/PreviewMission",
        ),
        (
            "define_skill",
            &m.define_skill,
            "nervros_interfaces/srv/DefineSkill",
        ),
        (
            "forget_skill",
            &m.forget_skill,
            "nervros_interfaces/srv/ForgetSkill",
        ),
        ("lend", &m.lend, "nervros_interfaces/srv/LendResources"),
    ];
    for (what, name, ty) in optional {
        if let Some(name) = name {
            services.push((what, name, ty));
        }
    }
    answering("mission", services, robot).await
}

/// A line per service of `part`, each given by what it is for, its name and its type.
async fn answering(
    part: &str,
    services: Vec<(&str, &String, &str)>,
    robot: &dyn RobotPort,
) -> Vec<Check> {
    let asked = services.into_iter().map(|(what, name, ty)| async move {
        Check {
            ok: robot.service_available(name, ty, SERVICE_WAIT).await,
            what: format!("{part} {what} {name}"),
        }
    });
    futures::future::join_all(asked).await
}

/// Whether NervROS is on the clock the robot's nodes are: simulated time where something publishes
/// it. None for a robot on the wall clock, which has none to check.
async fn clock_check(use_sim_time: bool, robot: &dyn RobotPort) -> Option<Check> {
    let published = !robot.endpoints(CLOCK).await.ok()?.publishers.is_empty();
    let (ok, what) = match (use_sim_time, published) {
        (false, false) => return None,
        (true, true) => (true, format!("simulated time from {CLOCK}")),
        (true, false) => (
            false,
            format!("nothing publishes {CLOCK}, and [ros] use_sim_time follows it"),
        ),
        (false, true) => (
            false,
            format!(
                "{CLOCK} is published, but [ros] use_sim_time is off: what the world model saw is \
                 aged by the wall clock"
            ),
        ),
    };
    Some(Check { ok, what })
}

/// One line per `[world]` topic, whether it is on the graph, and one per service, whether it
/// answers.
async fn world_checks(
    world: &WorldConfig,
    robot: &dyn RobotPort,
    has_topic: &impl Fn(&str) -> bool,
) -> Vec<Check> {
    let topics = [
        ("map", &world.map),
        ("rooms", &world.rooms),
        ("objects", &world.objects),
        ("coverage", &world.coverage),
        ("trail", &world.trail),
    ];
    let tracked = world.track.as_ref().map(|t| ("tracked thing", &t.topic));
    let mut out: Vec<Check> = topics
        .into_iter()
        .filter_map(|(what, topic)| Some((what, &topic.as_ref()?.topic)))
        .chain(tracked)
        .map(|(what, topic)| Check {
            ok: has_topic(topic),
            what: format!("world {what} {topic}"),
        })
        .collect();
    let services = [
        ("history", &world.history, WorldConfig::HISTORY_TYPE),
        ("approach", &world.approach, WorldConfig::APPROACH_TYPE),
        ("view", &world.view, WorldConfig::VIEW_TYPE),
        (
            "forget_views",
            &world.forget_views,
            WorldConfig::FORGET_TYPE,
        ),
        (
            "search_views",
            &world.search_views,
            WorldConfig::SEARCH_TYPE,
        ),
        ("tell_place", &world.tell_place, WorldConfig::TELL_TYPE),
        (
            "change_report",
            &world.change_report,
            WorldConfig::CHANGES_TYPE,
        ),
        ("judge_change", &world.judge_change, WorldConfig::JUDGE_TYPE),
    ];
    let track = world.track.as_ref();
    let named = services
        .into_iter()
        .filter_map(|(what, name, ty)| Some((what, name.as_ref()?, ty)))
        .chain(track.map(|t| ("track", &t.service, WorldConfig::TRACK_TYPE)))
        .collect();
    out.extend(answering("world", named, robot).await);
    out
}

/// Well under any camera's rate, so only a stalled or starved one fails.
const MIN_CAMERA_HZ: f64 = 2.0;
const RATE_WINDOW: Duration = Duration::from_secs(1);

/// The `health_check` tool.
pub struct HealthCheck {
    spec: ToolSpec,
    profile: Arc<Profile>,
    robot: Arc<dyn RobotPort>,
    incidents: Option<Arc<crate::incident::Investigator>>,
}

impl HealthCheck {
    /// The check over a profile's robot, with the investigator's playbooks when given.
    #[must_use]
    pub fn new(
        profile: &Profile,
        robot: Arc<dyn RobotPort>,
        incidents: Option<Arc<crate::incident::Investigator>>,
    ) -> Self {
        let spec = ToolSpec::new(
            "health_check",
            "Checks the robot end to end, as a person would before blaming the model: every \
             service and topic the profile uses, each camera's frame rate, whether the robot \
             knows where it is on the map, what the mission executor is doing, and the known \
             problems written down for this robot (playbooks). Returns the problems first.",
            json!({"type": "object", "properties": {}, "additionalProperties": false}),
            Risk::Observe,
        );
        Self {
            spec,
            profile: Arc::new(profile.clone()),
            robot,
            incidents,
        }
    }

    async fn checks(&self) -> Vec<Check> {
        let mut out = run(&self.profile, self.robot.as_ref()).await;
        let cameras: Vec<_> = self
            .profile
            .look
            .iter()
            .flat_map(crate::profile::LookConfig::all_cameras)
            .collect();
        // Each camera's window at once.
        let rates = futures::future::join_all(cameras.iter().map(|(_, camera)| {
            self.robot
                .sample_sizes(&camera.image, "sensor_msgs/msg/Image", RATE_WINDOW, 1000)
        }))
        .await;
        for ((name, camera), frames) in cameras.iter().zip(rates) {
            #[expect(clippy::cast_precision_loss, reason = "a count of frames")]
            let hz = frames.unwrap_or_default().len() as f64 / RATE_WINDOW.as_secs_f64();
            out.push(Check {
                ok: hz >= MIN_CAMERA_HZ,
                what: format!("camera {name} ({}) at {hz:.0} Hz", camera.image),
            });
        }
        let (map, base) = (&self.profile.ros.map_frame, &self.profile.ros.base_frame);
        out.push(match self.robot.transform(map, base) {
            Ok(t) => Check {
                ok: true,
                what: format!(
                    "the robot is at ({:.2}, {:.2}) in {map}",
                    t.translation[0], t.translation[1]
                ),
            },
            Err(e) => Check {
                ok: false,
                what: format!("no {map} to {base} transform: localization is not running ({e})"),
            },
        });
        if let Some(m) = &self.profile.mission {
            let state = self
                .robot
                .latest_fresh(
                    &m.state,
                    "nervros_interfaces/msg/RobotState",
                    RATE_WINDOW,
                    crate::mission::STATE_FRESH,
                )
                .await;
            out.push(match state {
                Ok(s) => {
                    let said = s["message"]
                        .as_str()
                        .filter(|m| !m.is_empty())
                        .map(|m| format!(": {m}"))
                        .unwrap_or_default();
                    let what = match s["mission_id"].as_str().filter(|id| !id.is_empty()) {
                        Some(id) => format!("the executor runs mission {id}{said}"),
                        None => format!("the executor is idle{said}"),
                    };
                    Check { ok: true, what }
                }
                Err(e) => Check {
                    ok: false,
                    what: format!("no executor state on {} ({e})", m.state),
                },
            });
        }
        if let Some(incidents) = &self.incidents {
            out.extend(known_problems(&incidents.preflight().await));
        }
        out
    }
}

/// A line for each known problem the playbooks found, or one saying none was.
fn known_problems(found: &crate::incident::Incident) -> Vec<Check> {
    if found.causes.is_empty() {
        let unchecked = match found.unchecked.len() {
            0 => String::new(),
            n => format!(" ({n} could not be checked)"),
        };
        return vec![Check {
            ok: true,
            what: format!(
                "none of the {} known problems shows{unchecked}",
                found.ruled_out.len() + found.unchecked.len()
            ),
        }];
    }
    found
        .causes
        .iter()
        .map(|c| Check {
            ok: false,
            what: format!("{}: {} Fix: {}", c.title, c.evidence.join("; "), c.fix),
        })
        .collect()
}

#[async_trait]
impl Tool for HealthCheck {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    async fn call(&self, _args: Value) -> ToolOutcome {
        let checks = self.checks().await;
        let problems: Vec<&str> = checks
            .iter()
            .filter(|c| !c.ok)
            .map(|c| c.what.as_str())
            .collect();
        let fine: Vec<&str> = checks
            .iter()
            .filter(|c| c.ok)
            .map(|c| c.what.as_str())
            .collect();
        let mut out = ToolOutcome::ok(
            json!({"healthy": problems.is_empty(), "problems": problems, "fine": fine}),
        );
        out.message = if problems.is_empty() {
            format!("these {} checks pass", checks.len())
        } else {
            format!("{} of {} checks fail", problems.len(), checks.len())
        };
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nervros_ros::fake::FakeRobot;

    #[tokio::test]
    async fn a_missing_camera_fails_its_line() {
        let profile = Profile::from_toml(
            r#"
            [robot]
            name = "t"
            [look]
            image = "/cam"
            detections = { topic = "/det", type = "canopy_msgs/msg/InstanceMaskArray" }
            [models]
            file = "m.toml"
            "#,
            std::path::Path::new("nervros.toml"),
        )
        .unwrap();
        let robot = FakeRobot::new().with_topic("/det", serde_json::json!({}));
        let checks = run(&profile, &robot).await;
        let line = |w: &str| checks.iter().find(|c| c.what.contains(w)).unwrap().ok;
        assert!(!line("/cam"));
        assert!(line("/det"));
    }

    #[tokio::test]
    async fn each_world_model_topic_and_service_gets_a_line() {
        let profile = Profile::from_toml(
            r#"
            [robot]
            name = "t"
            [world]
            rooms = { topic = "/rooms", type = "canopy_msgs/msg/RoomArray" }
            objects = { topic = "/objects", type = "canopy_msgs/msg/WorldObjectArray" }
            history = "/object_history"
            approach = "/approach"
            [models]
            file = "m.toml"
            "#,
            std::path::Path::new("nervros.toml"),
        )
        .unwrap();
        let robot = FakeRobot::new()
            .with_topic("/rooms", serde_json::json!({}))
            .with_service("/approach", |_| Ok(serde_json::json!({})));
        let checks = run(&profile, &robot).await;
        let line = |w: &str| checks.iter().find(|c| c.what.contains(w)).unwrap().ok;
        assert!(line("world rooms /rooms"));
        assert!(!line("world objects /objects"));
        assert!(!line("world history /object_history"));
        assert!(line("world approach /approach"));
    }

    #[tokio::test]
    async fn a_clock_the_profile_does_not_follow_or_nobody_sends_fails_its_line() {
        let quiet = FakeRobot::new();
        let simulated = FakeRobot::new().with_endpoints(
            CLOCK,
            nervros_ros::TopicEndpoints {
                publishers: vec![nervros_ros::Endpoint::default()],
                subscribers: Vec::new(),
            },
        );
        assert_eq!(clock_check(false, &quiet).await, None);
        let ok = |c: Option<Check>| c.map(|c| c.ok);
        assert_eq!(ok(clock_check(true, &simulated).await), Some(true));
        assert_eq!(ok(clock_check(true, &quiet).await), Some(false));
        assert_eq!(ok(clock_check(false, &simulated).await), Some(false));
    }

    #[tokio::test]
    async fn a_keep_out_mask_nothing_reads_fails_its_line() {
        let profile = Profile::from_toml(
            r#"
            [robot]
            name = "t"
            [world]
            map = { topic = "/map", type = "nav_msgs/msg/OccupancyGrid" }
            [nav2]
            keepout_mask = "/keepout_filter_mask"
            [models]
            file = "m.toml"
            "#,
            std::path::Path::new("nervros.toml"),
        )
        .unwrap();
        let unread = run(&profile, &FakeRobot::new()).await;
        assert!(
            unread
                .iter()
                .any(|c| !c.ok && c.what.contains("no costmap reads it"))
        );
        let filter = nervros_ros::Endpoint {
            node: "/global_costmap/global_costmap".into(),
            topic_type: "nav_msgs/msg/OccupancyGrid".into(),
            ..nervros_ros::Endpoint::default()
        };
        let robot = FakeRobot::new().with_endpoints(
            "/keepout_filter_mask",
            nervros_ros::TopicEndpoints {
                publishers: Vec::new(),
                subscribers: vec![filter],
            },
        );
        let read = run(&profile, &robot).await;
        assert!(
            read.iter()
                .any(|c| c.ok && c.what.contains("Nav2 reads it in /global_costmap"))
        );
        let viewer = nervros_ros::Endpoint {
            node: "/rviz2".into(),
            ..nervros_ros::Endpoint::default()
        };
        let robot = FakeRobot::new().with_endpoints(
            "/keepout_filter_mask",
            nervros_ros::TopicEndpoints {
                publishers: Vec::new(),
                subscribers: vec![viewer],
            },
        );
        let by_viewer = run(&profile, &robot).await;
        assert!(
            by_viewer
                .iter()
                .any(|c| !c.ok && c.what.contains("no costmap reads it")),
            "a viewer is not Nav2"
        );
    }
}
