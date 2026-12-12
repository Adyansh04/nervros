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

use crate::profile::Profile;
use crate::tools::{Risk, Tool, ToolKind, ToolOutcome, ToolSpec};

const SERVICE_WAIT: Duration = Duration::from_secs(5);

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
        let answered = futures::future::join_all(
            services
                .iter()
                .map(|(_, name, ty)| robot.service_available(name, ty, SERVICE_WAIT)),
        )
        .await;
        for ((what, name, _), ok) in services.iter().zip(answered) {
            report(ok, format!("mission {what} {name}"));
        }
    }
    out.extend(crate::integrations::discover(profile, robot).await);
    out
}

/// One line per `[world]` topic, whether it is on the graph, and one for the history service.
async fn world_checks(
    world: &crate::profile::WorldConfig,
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
    let mut out: Vec<Check> = topics
        .into_iter()
        .filter_map(|(what, topic)| {
            topic.as_ref().map(|t| Check {
                ok: has_topic(&t.topic),
                what: format!("world {what} {}", t.topic),
            })
        })
        .collect();
    if let Some(history) = &world.history {
        let ok = robot
            .service_available(history, "canopy_msgs/srv/ObjectHistory", SERVICE_WAIT)
            .await;
        out.push(Check {
            ok,
            what: format!("world history {history}"),
        });
    }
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
    async fn each_world_model_topic_and_the_history_get_a_line() {
        let profile = Profile::from_toml(
            r#"
            [robot]
            name = "t"
            [world]
            rooms = { topic = "/rooms", type = "canopy_msgs/msg/RoomArray" }
            objects = { topic = "/objects", type = "canopy_msgs/msg/WorldObjectArray" }
            history = "/object_history"
            [models]
            file = "m.toml"
            "#,
            std::path::Path::new("nervros.toml"),
        )
        .unwrap();
        let robot = FakeRobot::new().with_topic("/rooms", serde_json::json!({}));
        let checks = run(&profile, &robot).await;
        let line = |w: &str| checks.iter().find(|c| c.what.contains(w)).unwrap().ok;
        assert!(line("world rooms /rooms"));
        assert!(!line("world objects /objects"));
        assert!(!line("world history /object_history"));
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
