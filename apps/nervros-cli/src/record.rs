//! `nervros-cli record`: the live robot written as a scripted robot file for `eval --robot`, so a
//! suite runs against what this robot's graph was, without the robot.
//!
//! It keeps the graph, the nodes each component container hosts, every node's topics, services
//! and parameters, the rates and messages of the topics the profile names and of the sensors', the
//! robot's place on the map, a frame from each of the profile's cameras (in a folder beside the
//! file), and the mission executor's catalog, with answers that accept every plan and finish every
//! mission. A mission then moves the recording as its plan says, by the profile's walk and turn
//! skills, its places and the world model's rooms and objects; nothing else about the world changes.

use std::collections::BTreeSet;
use std::path::Path;
use std::sync::Arc;
use std::time::Duration;

use anyhow::{Context as _, Result};
use futures::StreamExt as _;
use nervros_core::profile::Profile;
use nervros_core::ros_tools::BULK_TYPES;
use nervros_ros::{GraphDetail, RobotPort};
use serde_json::{Map, Value, json};

/// Types too large to keep a message of, besides the tool's [`BULK_TYPES`].
const ALSO_BULK: [&str; 2] = [
    "canopy_msgs/msg/InstanceMaskArray",
    "tf2_msgs/msg/TFMessage",
];
/// Types whose rates a suite asks about, or an incident's checks read: a costmap that looks silent
/// would raise a false alarm.
const SENSORS: [&str; 7] = [
    "nav_msgs/msg/OccupancyGrid",
    "sensor_msgs/msg/LaserScan",
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/Imu",
    "sensor_msgs/msg/PointCloud2",
    "nav_msgs/msg/Odometry",
    "sensor_msgs/msg/CameraInfo",
];
/// A kept message larger than this is left out; a recording is read by people too.
const MESSAGE_MAX: usize = 64 * 1024;
const RATE_WINDOW: Duration = Duration::from_secs(2);
const CALL: Duration = Duration::from_secs(3);
/// Nodes asked at once for their parameters.
const AT_ONCE: usize = 8;
/// How long a camera has to give its first frame.
const FRAME_WAIT: Duration = Duration::from_secs(5);

/// Records the robot `profile_path` names into `out`.
///
/// # Errors
///
/// The profile cannot be loaded, the robot cannot be reached, or the file cannot be written.
pub(crate) async fn record(profile_path: &Path, out: &Path) -> Result<()> {
    let profile = crate::load(profile_path)?;
    // A recording of half the graph would be a different robot.
    let robot = crate::live(&profile).await?;
    let graph = robot.graph_detail().await.context("reading the graph")?;
    let mut doc = Map::new();
    let first = |items: &[(String, Vec<String>)]| -> Map<String, Value> {
        items
            .iter()
            .filter_map(|(n, t)| t.first().map(|t| (n.clone(), json!(t))))
            .collect()
    };
    doc.insert(
        "graph".into(),
        json!({"topics": first(&graph.topics), "services": first(&graph.services), "nodes": graph.nodes}),
    );
    eprintln!(
        "{} topics, {} services, {} nodes",
        graph.topics.len(),
        graph.services.len(),
        graph.nodes.len()
    );
    doc.insert("containers".into(), containers(&robot, &graph).await);
    doc.insert("nodes".into(), nodes(&robot, &graph).await);
    let masked: Arc<[String]> = profile
        .ros_tools
        .clone()
        .unwrap_or_default()
        .param_read_deny
        .into();
    doc.insert("params".into(), params(&robot, &graph, &masked).await);
    let named = profile_topics(&profile);
    doc.insert("rates".into(), rates(&robot, &graph, &named).await);
    doc.insert("topics".into(), messages(&robot, &graph, &named).await);
    let (mut services, actions) = executor(&robot, &profile).await;
    services.extend(nervros_core::integrations::states(&profile, robot.as_ref()).await);
    doc.insert("services".into(), Value::Object(services));
    doc.insert("actions".into(), actions);
    doc.insert("frames".into(), frames(&robot, &profile, out).await?);
    if let Some(motion) = motion(&profile, &doc) {
        doc.insert("motion".into(), motion);
    }
    // Where it stands, and where on it the arms' plans are drawn.
    let arms = nervros_core::integrations::planning_frame(&profile, robot.as_ref()).await;
    let base = &profile.ros.base_frame;
    let frames = [(&profile.ros.map_frame, Some(base)), (base, arms.as_ref())];
    let transforms: Vec<Value> = frames
        .into_iter()
        .filter_map(|(parent, child)| {
            let child = child.filter(|c| *c != parent)?;
            let pose = robot.transform(parent, child).ok()?;
            let ((x, y, yaw), z) = (pose.planar(), pose.translation[2]);
            Some(json!({"parent": parent, "child": child, "x": x, "y": y, "z": z, "yaw": yaw}))
        })
        .collect();
    doc.insert("transforms".into(), json!(transforms));
    let text = toml::to_string_pretty(&without_nulls(Value::Object(doc)))
        .context("writing the recording as TOML")?;
    let header = format!(
        "# Recorded by `nervros-cli record` from {} at {}: run a suite on it with\n\
         # `nervros-cli eval <suite> --robot <this file>`. Every plan is accepted, and a mission\n\
         # moves the recording as its plan says.\n\n",
        profile_path.display(),
        humantime::format_rfc3339_seconds(std::time::SystemTime::now())
    );
    std::fs::write(out, header + text.as_str())
        .with_context(|| format!("writing {}", out.display()))?;
    eprintln!("recorded into {}", out.display());
    eprintln!(
        "parameters are hidden by name and by logins in URLs only: read the file before you \
         share it"
    );
    Ok(())
}

/// A frame from each of the profile's cameras, saved in a folder beside `out`: each topic with the
/// file's path relative to `out`, as `eval --robot` reads it.
async fn frames(robot: &Arc<dyn RobotPort>, profile: &Profile, out: &Path) -> Result<Value> {
    let Some(look) = &profile.look else {
        return Ok(json!({}));
    };
    // Frames of a real home stay on the robot: only a simulator's are kept.
    if profile.privacy.mode == nervros_core::providers::router::PrivacyMode::Home {
        eprintln!("privacy mode home: no camera frames kept");
        return Ok(json!({}));
    }
    let folder = format!(
        "{}-frames",
        out.file_stem().unwrap_or_default().to_string_lossy()
    );
    let dir = out.with_file_name(&folder);
    std::fs::create_dir_all(&dir).with_context(|| format!("creating {}", dir.display()))?;
    let topics = std::iter::once(&look.image).chain(look.cameras.values().map(|c| &c.image));
    let mut files = Map::new();
    let mut taken = BTreeSet::new();
    for topic in topics {
        // `/a/b` and `/a_b` flatten alike: the second is numbered.
        let stem = topic.trim_matches('/').replace('/', "_");
        let mut name = format!("{stem}.png");
        for n in 2.. {
            if taken.insert(name.clone()) {
                break;
            }
            name = format!("{stem}-{n}.png");
        }
        match first_frame(robot, topic).await {
            Ok(image) => {
                image
                    .save(dir.join(&name))
                    .with_context(|| format!("saving {name}"))?;
                files.insert(topic.clone(), json!(format!("{folder}/{name}")));
            }
            Err(e) => eprintln!("no frame from {topic}: {e:#}"),
        }
    }
    Ok(Value::Object(files))
}

/// A value that carries a login whatever its parameter is called, as a URL such as
/// `https://user:pass@host`.
fn has_credentials(value: &Value) -> bool {
    value.as_str().is_some_and(|s| {
        s.split_once("://")
            .and_then(|(_, rest)| rest.split('/').next())
            .is_some_and(|authority| authority.contains('@'))
    })
}

async fn first_frame(robot: &Arc<dyn RobotPort>, topic: &str) -> Result<image::RgbImage> {
    let mut frames = robot.frames(topic)?;
    let arrived = frames.wait_for(Option::is_some);
    let frame = tokio::time::timeout(FRAME_WAIT, arrived)
        .await
        .context("waiting for a frame")??
        .clone()
        .context("no frame")?;
    Ok(frame.to_rgb()?)
}

/// The skills of the recorded catalog.
fn skills(doc: &Map<String, Value>, catalog: &str) -> Vec<Value> {
    doc.get("services")
        .and_then(|s| s.get(catalog))
        .and_then(|c| c["catalog_json"].as_str())
        .and_then(|text| serde_json::from_str::<Value>(text).ok())
        .and_then(|c| c["skills"].as_array().cloned())
        .unwrap_or_default()
}

/// The skills that fill and empty the hands, by the effects the recorded catalog gives them:
/// `holding(arm, object_id)` and `hand_empty(arm)`, whose words are the skill's arguments.
fn hands(doc: &Map<String, Value>, catalog: &str, state: &str) -> Value {
    let (mut takes, mut empties) = (Vec::new(), Vec::new());
    for skill in skills(doc, catalog) {
        for effect in skill["effects"].as_array().into_iter().flatten() {
            let Some((what, words)) = effect.as_str().and_then(|e| e.split_once('(')) else {
                continue;
            };
            let mut words = words.trim_end_matches(')').split(',').map(str::trim);
            let (hand, object) = (words.next(), words.next());
            match what.trim() {
                "holding" => {
                    takes.push(json!({"skill": skill["name"], "hand": hand, "object": object}));
                }
                "hand_empty" => empties.push(json!({"skill": skill["name"], "hand": hand})),
                _ => {}
            }
        }
    }
    json!({"state": state, "takes": takes, "empties": empties})
}

/// The arguments of the skills that move the base, other than the walk and the turn, from the
/// recorded catalog: a step sends the recording to the place or station one of them holds.
fn destinations(
    doc: &Map<String, Value>,
    catalog: &str,
    checks: &nervros_core::profile::PlanChecks,
) -> Vec<String> {
    let skip = [
        checks.walk.as_ref().map(|w| w.skill.as_str()),
        checks.turn.as_ref().map(|t| t.skill.as_str()),
    ];
    let names: BTreeSet<String> = skills(doc, catalog)
        .iter()
        .filter(|s| s["risk"] == "motion" && !skip.contains(&s["name"].as_str()))
        .flat_map(|s| s["args"].as_array().cloned().unwrap_or_default())
        .filter_map(|a| a["name"].as_str().map(str::to_owned))
        .collect();
    names.into_iter().collect()
}

/// How a mission moves the recording: the profile's walk and turn skills, and where a step's
/// argument can send it, by the profile's places and the world model's rooms and objects in `doc`.
fn motion(profile: &Profile, doc: &Map<String, Value>) -> Option<Value> {
    let mission = profile.mission.as_ref()?;
    let mut places = Map::new();
    let mut spot = |name: &str, at: &Value, yaw: Option<f64>| {
        if !name.is_empty() {
            places.insert(
                name.to_owned(),
                json!({"x": at["x"], "y": at["y"], "yaw": yaw}),
            );
        }
    };
    let topic = |t: Option<&nervros_core::profile::TopicRef>| {
        t.and_then(|t| doc.get("topics")?.get(&t.topic)).cloned()
    };
    let world = profile.world.as_ref();
    if let Some(objects) = topic(world.and_then(|w| w.objects.as_ref())) {
        for object in objects["objects"].as_array().into_iter().flatten() {
            let at = &object["pose"]["position"];
            for key in ["id", "name"] {
                spot(object[key].as_str().unwrap_or_default(), at, None);
            }
        }
    }
    if let Some(rooms) = topic(world.and_then(|w| w.rooms.as_ref())) {
        for room in rooms["rooms"].as_array().into_iter().flatten() {
            for key in ["id", "name", "type"] {
                spot(
                    room[key].as_str().unwrap_or_default(),
                    &room["centroid"],
                    None,
                );
            }
        }
    }
    for place in &profile.places {
        let at = json!({"x": place.pose.x, "y": place.pose.y});
        spot(&place.name, &at, Some(place.pose.yaw));
        for alias in &place.aliases {
            spot(alias, &at, Some(place.pose.yaw));
        }
    }
    let checks = &mission.checks;
    Some(json!({
        "action": mission.execute,
        "planner": profile.nav2.as_ref().map(|n| n.name("compute_path_to_pose")),
        "route": profile.nav2.as_ref().map(|n| n.name("compute_route")),
        "walks": profile.nav2.as_ref().map_or_else(Vec::new, |n| {
            ["navigate_to_pose", "navigate_through_poses"]
                .map(|a| n.name(a))
                .to_vec()
        }),
        "parent": profile.ros.map_frame,
        "child": profile.ros.base_frame,
        "walk": checks.walk.as_ref().map(|w| json!({
            "skill": w.skill, "metres": w.metres, "direction": w.direction,
        })),
        "turn": checks.turn.as_ref().map(|t| json!({
            "skill": t.skill, "degrees": t.degrees, "positive_left": t.positive_left,
        })),
        "places": places,
        "destinations": destinations(doc, &mission.catalog, checks),
        "hands": hands(doc, &mission.catalog, &mission.state),
    }))
}

/// TOML has no null: a field left out reads as its default. An array with a null in it, as a
/// scan's infinite ranges become, is left out whole: a shorter one would be another message.
fn without_nulls(value: Value) -> Value {
    match value {
        Value::Object(fields) => Value::Object(
            fields
                .into_iter()
                .map(|(k, v)| (k, without_nulls(v)))
                .filter(|(_, v)| !v.is_null())
                .collect(),
        ),
        Value::Array(items) => {
            let items: Vec<Value> = items.into_iter().map(without_nulls).collect();
            if items.iter().any(Value::is_null) {
                Value::Null
            } else {
                Value::Array(items)
            }
        }
        other => other,
    }
}

fn has_service(graph: &GraphDetail, name: &str) -> bool {
    graph.services.iter().any(|(n, _)| n == name)
}

async fn containers(robot: &Arc<dyn RobotPort>, graph: &GraphDetail) -> Value {
    let mut out = Map::new();
    for node in &graph.nodes {
        let service = format!("{node}/_container/list_nodes");
        if !has_service(graph, &service) {
            continue;
        }
        let ty = "composition_interfaces/srv/ListNodes";
        if let Ok(hosted) = robot.call(&service, ty, json!({}), CALL).await {
            out.insert(node.clone(), hosted["full_node_names"].clone());
        }
    }
    Value::Object(out)
}

async fn nodes(robot: &Arc<dyn RobotPort>, graph: &GraphDetail) -> Value {
    let mut out = Map::new();
    let pairs = |items: &[(String, Vec<String>)]| -> Value {
        Value::Object(
            items
                .iter()
                .filter_map(|(n, t)| t.first().map(|t| (n.clone(), json!(t))))
                .collect(),
        )
    };
    for node in &graph.nodes {
        if let Ok(e) = robot.node_entities(node).await {
            out.insert(
                node.clone(),
                json!({
                    "publishers": pairs(&e.publishers),
                    "subscribers": pairs(&e.subscribers),
                    "services": pairs(&e.services),
                    "clients": pairs(&e.clients),
                }),
            );
        }
    }
    Value::Object(out)
}

/// One node's parameters with their descriptions; none when it does not answer. A value the
/// profile hides from the agent, such as a key, is not written down either.
async fn node_params(
    robot: Arc<dyn RobotPort>,
    node: String,
    masked: Arc<[String]>,
) -> Option<(String, Value)> {
    let call = |service: &str, ty: &str, request: Value| {
        let robot = Arc::clone(&robot);
        let name = format!("{node}/{service}");
        let ty = ty.to_owned();
        async move { robot.call(&name, &ty, request, CALL).await.ok() }
    };
    let listed = call(
        "list_parameters",
        "rcl_interfaces/srv/ListParameters",
        json!({"prefixes": [], "depth": 0}),
    )
    .await?;
    let names: Vec<String> = listed["result"]["names"]
        .as_array()?
        .iter()
        .filter_map(|n| n.as_str().map(str::to_owned))
        .collect();
    let values = nervros_core::integrations::get_each(robot.as_ref(), &node, &names)
        .await
        .ok()?;
    let described = call(
        "describe_parameters",
        "rcl_interfaces/srv/DescribeParameters",
        json!({"names": names}),
    )
    .await;
    let descriptors = described
        .and_then(|d| d["descriptors"].as_array().cloned())
        .unwrap_or_default();
    let mut out = Map::new();
    for (i, (name, (value, _))) in names.iter().zip(values).enumerate() {
        let hidden = nervros_core::ros_tools::masked(&masked, name) || has_credentials(&value);
        let value = if hidden { json!("(hidden)") } else { value };
        if value.is_null() {
            continue;
        }
        let d = descriptors.get(i).unwrap_or(&Value::Null);
        let description = d["description"].as_str().unwrap_or_default();
        let read_only = d["read_only"].as_bool().unwrap_or(false);
        out.insert(
            name.clone(),
            if description.is_empty() && !read_only {
                value
            } else {
                json!({"value": value, "description": description, "read_only": read_only})
            },
        );
    }
    Some((node, Value::Object(out)))
}

async fn params(robot: &Arc<dyn RobotPort>, graph: &GraphDetail, masked: &Arc<[String]>) -> Value {
    let askable: Vec<String> = graph
        .nodes
        .iter()
        .filter(|n| has_service(graph, &format!("{n}/list_parameters")))
        .cloned()
        .collect();
    eprintln!("asking {} nodes for their parameters", askable.len());
    let answered: Vec<Option<(String, Value)>> = futures::stream::iter(askable)
        .map(|n| node_params(Arc::clone(robot), n, Arc::clone(masked)))
        .buffer_unordered(AT_ONCE)
        .collect()
        .await;
    Value::Object(answered.into_iter().flatten().collect())
}

/// Every topic the profile names.
fn profile_topics(profile: &Profile) -> BTreeSet<String> {
    let mut named = BTreeSet::new();
    if let Some(look) = &profile.look {
        named.insert(look.image.clone());
        named.insert(look.detections.topic.clone());
        for camera in look.cameras.values() {
            named.insert(camera.image.clone());
            if let Some(d) = &camera.detections {
                named.insert(d.topic.clone());
            }
        }
    }
    if let Some(world) = &profile.world {
        for t in [
            &world.map,
            &world.rooms,
            &world.objects,
            &world.coverage,
            &world.trail,
        ]
        .into_iter()
        .flatten()
        {
            named.insert(t.topic.clone());
        }
    }
    if let Some(mission) = &profile.mission {
        named.insert(mission.state.clone());
    }
    for tool in &profile.tools {
        if matches!(tool.kind, nervros_core::tools::ToolKind::Topic) {
            named.insert(tool.ros_name.clone());
        }
    }
    named
}

fn type_of<'a>(graph: &'a GraphDetail, topic: &str) -> Option<&'a str> {
    graph
        .topics
        .iter()
        .find(|(n, _)| n == topic)
        .and_then(|(_, t)| t.first())
        .map(String::as_str)
}

async fn rates(robot: &Arc<dyn RobotPort>, graph: &GraphDetail, named: &BTreeSet<String>) -> Value {
    let wanted: Vec<(String, String)> = graph
        .topics
        .iter()
        .filter_map(|(n, t)| t.first().map(|t| (n.clone(), t.clone())))
        .filter(|(n, t)| named.contains(n) || SENSORS.contains(&t.as_str()))
        .collect();
    eprintln!(
        "timing {} topics for {} s",
        wanted.len(),
        RATE_WINDOW.as_secs()
    );
    let timed = futures::future::join_all(wanted.iter().map(|(n, t)| async move {
        let sizes = robot.sample_sizes(n, t, RATE_WINDOW, 10_000).await.ok()?;
        if sizes.is_empty() {
            return None;
        }
        let bytes = sizes.iter().map(|(_, b)| b).sum::<usize>() / sizes.len();
        #[expect(clippy::cast_precision_loss, reason = "a message count per window")]
        let hz = sizes.len() as f64 / RATE_WINDOW.as_secs_f64();
        Some((
            n.clone(),
            json!({"hz": (hz * 10.0).round() / 10.0, "bytes": bytes}),
        ))
    }))
    .await;
    Value::Object(timed.into_iter().flatten().collect())
}

async fn messages(
    robot: &Arc<dyn RobotPort>,
    graph: &GraphDetail,
    named: &BTreeSet<String>,
) -> Value {
    let mut out = Map::new();
    for topic in named {
        let Some(ty) = type_of(graph, topic) else {
            continue;
        };
        if BULK_TYPES.contains(&ty) || ALSO_BULK.contains(&ty) {
            continue;
        }
        if let Ok(message) = robot.latest(topic, ty, Duration::from_secs(2)).await
            && serde_json::to_string(&message).is_ok_and(|s| s.len() <= MESSAGE_MAX)
        {
            out.insert(topic.clone(), message);
        }
    }
    Value::Object(out)
}

/// The mission executor's services and action: its catalog as it is, and answers that accept every
/// plan and finish every mission.
async fn executor(robot: &Arc<dyn RobotPort>, profile: &Profile) -> (Map<String, Value>, Value) {
    let mut services = Map::new();
    let mut actions = Map::new();
    let Some(m) = &profile.mission else {
        return (services, Value::Object(actions));
    };
    if let Ok(catalog) = robot
        .call(
            &m.catalog,
            "nervros_interfaces/srv/GetCatalog",
            json!({}),
            CALL,
        )
        .await
    {
        services.insert(m.catalog.clone(), catalog);
    }
    services.insert(
        m.validate.clone(),
        json!({"ok": true, "diagnostics_json": "[]", "worst_case_duration_s": 60.0}),
    );
    services.insert(
        m.stop.clone(),
        json!({"ok": true, "message": "", "state_after": "holding posture"}),
    );
    if let Some(preview) = &m.preview {
        services.insert(
            preview.clone(),
            json!({"ok": true, "message": "", "steps": []}),
        );
    }
    if let Some(pause) = &m.pause {
        services.insert(
            pause.clone(),
            json!({"ok": false, "message": "no mission is running"}),
        );
    }
    if let Some(teleop) = &m.teleop {
        services.insert(teleop.clone(), json!({"ok": true, "message": ""}));
    }
    actions.insert(
        m.execute.clone(),
        json!({
            "feedback": [{"elapsed_s": 1.0, "running_nodes": [], "events": []}],
            "status": "succeeded",
            "result": {"outcome": 0, "failed_node": "", "failed_step_id": "", "failure_reason": "", "diagnostics_json": "[]", "elapsed_s": 1.0},
        }),
    );
    (services, Value::Object(actions))
}

#[cfg(test)]
mod tests {
    use super::*;
    use nervros_ros::fake::FakeRobot;
    use nervros_ros::scripted::ScriptedRobot;

    #[test]
    fn an_array_with_a_null_is_left_out_whole() {
        let kept = without_nulls(json!({"ranges": [1.0, null, 2.0], "frame": "laser", "x": null}));
        assert_eq!(kept, json!({"frame": "laser"}));
    }

    #[tokio::test]
    async fn a_recording_loads_back_as_the_robot_it_was_with_its_secrets_hidden() {
        let graph = GraphDetail {
            topics: vec![("/scan".into(), vec!["sensor_msgs/msg/LaserScan".into()])],
            services: vec![
                (
                    "/nav2_container/_container/list_nodes".into(),
                    vec!["composition_interfaces/srv/ListNodes".into()],
                ),
                (
                    "/amcl/list_parameters".into(),
                    vec!["rcl_interfaces/srv/ListParameters".into()],
                ),
            ],
            nodes: vec!["/nav2_container".into(), "/amcl".into()],
        };
        let robot: Arc<dyn RobotPort> = Arc::new(
            FakeRobot::new()
                .with_graph(graph.clone())
                .with_service("/nav2_container/_container/list_nodes", |_| {
                    Ok(json!({"full_node_names": ["/amcl"], "unique_ids": [1]}))
                })
                .with_service("/amcl/list_parameters", |_| {
                    Ok(json!({"result": {"names": ["max_particles", "map_api_key"], "prefixes": []}}))
                })
                .with_service("/amcl/get_parameters", |_| {
                    Ok(json!({"values": [{"type": 2, "integer_value": 2000},
                                         {"type": 4, "string_value": "s3cr3t"}]}))
                }),
        );
        let masked: Arc<[String]> = vec!["*key*".to_owned()].into();
        let mut doc = Map::new();
        doc.insert("containers".into(), containers(&robot, &graph).await);
        doc.insert("params".into(), params(&robot, &graph, &masked).await);
        let text = toml::to_string_pretty(&without_nulls(Value::Object(doc))).unwrap();
        assert!(!text.contains("s3cr3t"), "{text}");
        let back: ScriptedRobot = toml::from_str(&text).unwrap();
        assert_eq!(back.containers["/nav2_container"], ["/amcl"]);
        assert_eq!(back.params["/amcl"].len(), 2);
        assert!(back.build().is_ok());
    }

    #[test]
    fn a_recording_names_the_arguments_that_send_the_base_somewhere() {
        let catalog = json!({"skills": [
            {"name": "GoToTarget", "risk": "motion", "args": [{"name": "target"}]},
            {"name": "WalkStraight", "risk": "motion", "args": [{"name": "distance_m"}]},
            {"name": "FindInView", "risk": "observe", "args": [{"name": "phrase"}]},
            {"name": "PickObject", "effects": ["holding(arm, object_id)"]},
            {"name": "PlaceOn", "effects": ["on(X, surface_id)", "hand_empty(arm)"]},
        ]});
        let mut doc = Map::new();
        doc.insert(
            "services".into(),
            json!({"/x/catalog": {"catalog_json": catalog.to_string()}}),
        );
        let checks: nervros_core::profile::PlanChecks = toml::from_str(
            r#"walk = { skill = "WalkStraight", metres = "distance_m", direction = "d", max_m = 2.0 }"#,
        )
        .unwrap();
        assert_eq!(destinations(&doc, "/x/catalog", &checks), ["target"]);
        assert_eq!(
            hands(&doc, "/x/catalog", "/x/state"),
            json!({"state": "/x/state",
                   "takes": [{"skill": "PickObject", "hand": "arm", "object": "object_id"}],
                   "empties": [{"skill": "PlaceOn", "hand": "arm"}]})
        );
        assert!(has_credentials(&json!("https://me:pw@example.org/x")));
        assert!(!has_credentials(&json!("https://example.org/a@b")));
    }
}
