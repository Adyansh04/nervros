//! The sampling tasks: the robot and its model, the scan, the cameras and detections, and plots.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use futures::StreamExt as _;
use nervros_core::profile::TopicRef;
use nervros_ros::image::encode_jpeg;
use nervros_ros::{RobotPort, Transform};
use rerun::RecordingStream;
use serde_json::{Value, json};
use tokio::time::{MissedTickBehavior, interval};

use crate::layers::Markers;
use crate::objects::object_colour;
use crate::signals::{Group, Signals};
use crate::spawner::{Layer, to_map};
use crate::{
    CAMERA_PERIOD, CAMERA_QUALITY, FOLLOW_PATH, LOST_MARK, MODEL_PATH, POSE_PERIOD, ROBOT_FRAME,
    ROBOT_MARK, SCAN_PERIOD, SLOW_PERIOD, TOPIC_WAIT, f32s, layers, put, put_static,
};

/// A laser scan as points in the map, redrawn as scans arrive.
pub(super) async fn scan(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    topic: String,
    map: String,
    layer: Layer,
    (r, g, b): (u8, u8, u8),
) {
    let mut tick = interval(SCAN_PERIOD);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let (mut last, mut drawn): (Option<Arc<Value>>, bool) = (None, false);
    loop {
        tick.tick().await;
        if !layer.shown() {
            if drawn {
                layer.clear(&rec);
                drawn = false;
            }
            continue;
        }
        let Ok(msg) = robot
            .latest_shared(&topic, "sensor_msgs/msg/LaserScan", TOPIC_WAIT)
            .await
        else {
            continue;
        };
        // The pointer, not the stamp: a driver or a paused sim clock may leave the stamp alone.
        if drawn && last.as_ref().is_some_and(|l| Arc::ptr_eq(l, &msg)) {
            continue;
        }
        let frame = msg["header"]["frame_id"].as_str().unwrap_or_default();
        let Ok(to_map) = robot.transform(&map, frame) else {
            continue;
        };
        put_static(
            &rec,
            &layer.path,
            &rerun::Points3D::new(layers::scan_points(&msg, &to_map))
                .with_radii([0.025])
                .with_colors([rerun::Color::from_rgb(r, g, b)]),
        );
        (last, drawn) = (Some(msg), true);
    }
}

/// MoveIt's planning scene while its layer shows: the obstacles the arms plan around.
pub(super) async fn arm_scene(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    (service, map): (String, String),
    layer: Layer,
) {
    // `PlanningSceneComponents`: the world's object names and geometry.
    const WORLD_OBJECTS: u64 = 8 | 16;
    // Each call serialises every collision object through `move_group`: a slow period.
    let mut tick = interval(SLOW_PERIOD);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut drawn = BTreeSet::new();
    let mut last: Option<Vec<Value>> = None;
    loop {
        tick.tick().await;
        if !layer.shown() {
            last = None;
            if !drawn.is_empty() {
                layer.clear(&rec);
                drawn.clear();
            }
            continue;
        }
        let Ok(scene) = robot
            .call(
                &service,
                "moveit_msgs/srv/GetPlanningScene",
                json!({"components": {"components": WORLD_OBJECTS}}),
                TOPIC_WAIT,
            )
            .await
        else {
            continue;
        };
        let objects = scene["scene"]["world"]["collision_objects"]
            .as_array()
            .map_or(&[][..], Vec::as_slice);
        if last.as_deref() == Some(objects) {
            continue;
        }
        let placed = layers::draw_scene(
            &rec,
            &layer.path,
            objects,
            |frame| robot.transform(&map, frame).ok(),
            &mut drawn,
        );
        // A scene with an object not yet placed is drawn again at the next call.
        last = placed.then(|| objects.to_vec());
    }
}

/// The detector's boxes on a camera frame, labelled and coloured by label.
pub(super) fn draw_detections(rec: &RecordingStream, path: &str, msg: &Value) {
    let found = nervros_core::vision::parse_detections(msg).instances;
    let (mins, sizes): (Vec<[f32; 2]>, Vec<[f32; 2]>) = found
        .iter()
        .map(|d| {
            #[expect(clippy::cast_precision_loss, reason = "pixel coordinates")]
            let (x, y, w, h) = (
                d.bbox.0 as f32,
                d.bbox.1 as f32,
                d.bbox.2 as f32,
                d.bbox.3 as f32,
            );
            ([x, y], [w, h])
        })
        .unzip();
    put(
        rec,
        path,
        &rerun::Boxes2D::from_mins_and_sizes(mins, sizes)
            .with_labels(found.iter().map(|d| d.label.clone()))
            .with_colors(found.iter().map(|d| object_colour(&d.label, 255))),
    );
    // Each mask's outline in its label's colour; an empty set clears the last one.
    let (points, colours): (Vec<[f32; 2]>, Vec<rerun::Color>) = found
        .iter()
        .filter_map(|d| Some((d.mask.as_deref()?, d)))
        .flat_map(|(mask, d)| {
            let colour = object_colour(&d.label, 255);
            outline(mask, d.bbox).into_iter().map(move |p| (p, colour))
        })
        .unzip();
    put(
        rec,
        &format!("{path}/outline"),
        &rerun::Points2D::new(points)
            .with_colors(colours)
            .with_radii([0.75]),
    );
}

/// The pixels of a mask (row-major over its box) that touch the outside, as image points.
#[expect(clippy::cast_precision_loss, reason = "pixel coordinates")]
fn outline(mask: &[u8], (x0, y0, w, h): (u32, u32, u32, u32)) -> Vec<[f32; 2]> {
    let (Ok(w), Ok(h)) = (usize::try_from(w), usize::try_from(h)) else {
        return Vec::new();
    };
    if mask.len() != w * h {
        return Vec::new();
    }
    let on = |r: usize, c: usize| mask[r * w + c] != 0;
    let mut points = Vec::new();
    for r in 0..h {
        for c in 0..w {
            if !on(r, c) {
                continue;
            }
            let edge = r == 0
                || c == 0
                || r + 1 == h
                || c + 1 == w
                || !on(r - 1, c)
                || !on(r + 1, c)
                || !on(r, c - 1)
                || !on(r, c + 1);
            if edge {
                points.push([x0 as f32 + c as f32, y0 as f32 + r as f32]);
            }
        }
    }
    points
}

pub(super) fn moved(a: &Transform, b: &Transform) -> bool {
    apart(a, b, 0.005, 0.002)
}

/// Whether two poses are more than `metres` or `radians` apart.
fn apart(a: &Transform, b: &Transform, metres: f64, radians: f64) -> bool {
    let step = a.translation.iter().zip(&b.translation);
    let away = step.map(|(p, q)| (p - q).powi(2)).sum::<f64>().sqrt();
    // A quaternion and its negative are the same turn.
    let alike: f64 = a.rotation.iter().zip(&b.rotation).map(|(p, q)| p * q).sum();
    away > metres || 2.0 * alike.abs().min(1.0).acos() > radians
}

pub(super) async fn pose(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    (map, base): (String, String),
    signals: Arc<Signals>,
) {
    // A ring on the floor and an arrow the way it faces, in one bright colour: in a view framed
    // on the whole map the model alone is a few pixels tall.
    mark(&rec, ROBOT_MARK);
    // Rerun orbits a tracked entity at 1.5 times the sphere around its region of interest, which
    // for points is their mean +- 2 sigma, twice the span of two: these give about 5.6 m around
    // the robot's middle.
    put_static(
        &rec,
        FOLLOW_PATH,
        &rerun::Points3D::new([[-1.2, -1.2, 0.05], [1.2, 1.2, 1.55]])
            .with_radii([0.0])
            .with_colors([[0, 0, 0, 0]]),
    );
    let mut tick = interval(POSE_PERIOD);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut last: Option<Transform> = None;
    let mut adrift = false;
    let (mut pace, mut ticks) = (Pace::default(), 0u32);
    loop {
        let now = tick.tick().await;
        // The port refuses a chain with a link gone stale: the robot drawn is where it was, so
        // its mark goes grey until it is placed again.
        let Ok(t) = robot.transform(&map, &base) else {
            if !adrift {
                adrift = true;
                mark(&rec, LOST_MARK);
            }
            continue;
        };
        if adrift {
            adrift = false;
            mark(&rec, ROBOT_MARK);
        }
        // Each other tick is enough for a plot, and evens out how poses come.
        ticks = ticks.wrapping_add(1);
        let (x, y, yaw) = t.planar();
        if ticks.is_multiple_of(2)
            && let Some((speed, turn)) = pace.take(now, [x, y, yaw])
        {
            signals.push(Group::Robot, "Speed", "m/s", speed);
            signals.push(Group::Robot, "Turning", "°/s", turn);
        }
        if last.as_ref().is_some_and(|l| !moved(l, &t)) {
            continue;
        }
        put(
            &rec,
            "world/robot",
            &rerun::Transform3D::from_translation_rotation(
                f32s(t.translation),
                rerun::Quaternion::from_xyzw(f32s(t.rotation)),
            ),
        );
        last = Some(t);
    }
}

/// The robot's ring and heading arrow, in `colour`.
fn mark(rec: &RecordingStream, colour: [u8; 3]) {
    let ring: Vec<[f32; 3]> = (0u8..=48)
        .map(|i| {
            let a = f32::from(i) * std::f32::consts::TAU / 48.0;
            [0.45 * a.cos(), 0.45 * a.sin(), 0.02]
        })
        .collect();
    put_static(
        rec,
        "world/robot/marker",
        &rerun::LineStrips3D::new([ring])
            .with_radii([0.025])
            .with_colors([colour]),
    );
    put_static(
        rec,
        "world/robot/heading",
        &rerun::Arrows3D::from_vectors([[0.75, 0.0, 0.0]])
            .with_origins([[0.0, 0.0, 0.02]])
            .with_radii([0.04])
            .with_colors([colour]),
    );
}

/// A frame of the robot's model that TF moves: the model's root under the robot's pose, or a joint
/// that is not fixed.
#[derive(Debug, PartialEq, Eq)]
pub(super) struct ModelFrame {
    /// The entity its transform is logged on.
    pub(super) entity: String,
    /// TF's parent and child frames.
    pub(super) tf: (String, String),
    /// The viewer's parent frame; the child keeps TF's name, which is the URDF link's.
    pub(super) parent: String,
}

/// The URDF's text with one `<material>` per `<visual>`, the first. Exporters write one per mesh
/// colour, which the format does not allow and its reader refuses, while `RViz` and
/// `robot_state_publisher` take the first.
fn first_material_per_visual(urdf: &str) -> std::borrow::Cow<'_, str> {
    if !urdf.contains("<material") {
        return std::borrow::Cow::Borrowed(urdf);
    }
    let mut out = String::with_capacity(urdf.len());
    let mut rest = urdf;
    while let Some(start) = rest.find("<visual") {
        let Some(len) = rest[start..].find("</visual>") else {
            break;
        };
        let end = start + len + "</visual>".len();
        out.push_str(&rest[..start]);
        out.push_str(&keep_first_material(&rest[start..end]));
        rest = &rest[end..];
    }
    out.push_str(rest);
    std::borrow::Cow::Owned(out)
}

/// One `<visual>` element with every `<material>` after its first removed.
fn keep_first_material(visual: &str) -> String {
    let mut out = String::with_capacity(visual.len());
    let mut rest = visual;
    let mut kept = false;
    while let Some(start) = rest.find("<material") {
        out.push_str(&rest[..start]);
        let tail = &rest[start..];
        // Self-closing when its first `>` closes a `/>`, else up to its `</material>`.
        let len = match (tail.find('>'), tail.find("</material>")) {
            (Some(gt), _) if tail[..gt].ends_with('/') => gt + 1,
            (_, Some(close)) => close + "</material>".len(),
            _ => tail.len(),
        };
        if !kept {
            out.push_str(&tail[..len]);
            kept = true;
        }
        rest = &tail[len..];
    }
    out.push_str(rest);
    out
}

/// Sends the robot's model from its URDF, geometry and joints at rest, all static, and returns the
/// frames TF moves.
pub(super) fn load_model(
    rec: &RecordingStream,
    urdf: &Path,
    base: &str,
) -> Result<Vec<ModelFrame>, String> {
    use rerun::external::re_importer::UrdfTree;
    use rerun::external::urdf_rs::{self, JointType};
    let text = std::fs::read_to_string(urdf).map_err(|e| e.to_string())?;
    let description =
        urdf_rs::read_from_string(&first_material_per_visual(&text)).map_err(|e| e.to_string())?;
    let tree = UrdfTree::new(
        description,
        urdf.parent().map(Path::to_path_buf),
        Some(MODEL_PATH.into()),
    )
    .map_err(|e| e.to_string())?
    .with_static_transform_entity(format!("{MODEL_PATH}/rest"));
    tree.emit(
        &mut |chunk| rec.send_chunk(chunk),
        &rerun::TimePoint::default(),
        true,
    )
    .map_err(|e| e.to_string())?;
    let root = ModelFrame {
        entity: format!("{MODEL_PATH}/joints/root"),
        tf: (base.to_owned(), tree.root().name.clone()),
        parent: ROBOT_FRAME.to_owned(),
    };
    let joints = tree
        .joints()
        .filter(|j| !matches!(j.joint_type, JointType::Fixed))
        .map(|j| ModelFrame {
            entity: format!("{MODEL_PATH}/joints/{}", j.name),
            tf: (j.parent.link.clone(), j.child.link.clone()),
            parent: j.parent.link.clone(),
        });
    Ok(std::iter::once(root).chain(joints).collect())
}

/// The robot's model, posed by TF as often as the robot's pose is drawn; hidden, it is cleared,
/// and loaded again when shown, after a failed load too.
pub(super) async fn robot_model(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    urdf: PathBuf,
    base: String,
    layer: Layer,
) {
    let mut frames: Option<Vec<ModelFrame>> = None;
    let mut failed = false;
    let mut last = Vec::new();
    let mut tick = interval(POSE_PERIOD);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    loop {
        tick.tick().await;
        if !layer.shown() {
            failed = false;
            if frames.take().is_some() {
                layer.clear(&rec);
            }
            continue;
        }
        if failed {
            continue;
        }
        let model = if let Some(model) = &frames {
            model
        } else {
            let (sender, urdf, base) = (rec.clone(), urdf.clone(), base.clone());
            match tokio::task::spawn_blocking(move || load_model(&sender, &urdf, &base)).await {
                Ok(Ok(model)) => {
                    last = vec![None; model.len()];
                    frames.insert(model)
                }
                Ok(Err(e)) => {
                    tracing::warn!(error = %e, "the viewer shows no robot model");
                    failed = true;
                    continue;
                }
                Err(_) => return,
            }
        };
        pose_model(&rec, robot.as_ref(), model, &mut last);
    }
}

/// Logs each model frame TF has and that moved since it was last logged.
pub(super) fn pose_model(
    rec: &RecordingStream,
    robot: &dyn RobotPort,
    frames: &[ModelFrame],
    last: &mut [Option<Transform>],
) {
    for (frame, last) in frames.iter().zip(last) {
        let Ok(t) = robot.transform(&frame.tf.0, &frame.tf.1) else {
            continue;
        };
        if last.as_ref().is_some_and(|l| !moved(l, &t)) {
            continue;
        }
        // The frames' names go in every row: the viewer gives a row without them to the entity's
        // own frame, which leaves the model at its rest pose with the pelvis on the floor.
        put(
            rec,
            &frame.entity,
            &rerun::Transform3D::update_fields()
                .with_translation(f32s(t.translation))
                .with_rotation(rerun::Quaternion::from_xyzw(f32s(t.rotation)))
                .with_parent_frame(frame.parent.as_str())
                .with_child_frame(frame.tf.1.as_str()),
        );
        *last = Some(t);
    }
}

pub(super) async fn camera(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    topic: String,
    path: String,
    lens: Option<(TopicRef, String)>,
) {
    let path = path.as_str();
    let mut tick = interval(CAMERA_PERIOD);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let (mut rx, mut warned) = (None, false);
    let mut last = None;
    let mut lens_at: Option<tokio::time::Instant> = None;
    let mut pinhole_drawn = false;
    loop {
        tick.tick().await;
        // A port that could not subscribe drops the sender; asking again retries the subscription.
        if rx
            .as_ref()
            .is_none_or(|r: &tokio::sync::watch::Receiver<_>| r.has_changed().is_err())
        {
            match robot.frames(&topic) {
                Ok(new) => rx = Some(new),
                Err(e) => {
                    if !std::mem::replace(&mut warned, true) {
                        tracing::warn!(error = %e, topic, "the viewer shows no camera");
                    }
                    rx = None;
                    continue;
                }
            }
        }
        let Some(frame) = rx.as_ref().and_then(|r| r.borrow().clone()) else {
            continue;
        };
        warned = false;
        // The pointer, not the stamp: a driver or a paused sim clock may leave the stamp alone.
        if last.as_ref().is_some_and(|l| Arc::ptr_eq(l, &frame)) {
            continue;
        }
        last = Some(Arc::clone(&frame));
        if let Some((info, base)) = &lens {
            // Where the camera is on the robot, which a waist or head joint can change.
            if let Ok(t) = robot.transform(base, &frame.frame_id) {
                put(
                    &rec,
                    path,
                    &rerun::Transform3D::from_translation_rotation(
                        f32s(t.translation),
                        rerun::Quaternion::from_xyzw(f32s(t.rotation)),
                    ),
                );
            }
            // On its own slow timer: a silent `camera_info` costs a wait, not one per frame.
            if !pinhole_drawn && lens_at.is_none_or(|t| t.elapsed() >= SLOW_PERIOD) {
                lens_at = Some(tokio::time::Instant::now());
                if let Ok(msg) = robot.latest(&info.topic, &info.msg_type, TOPIC_WAIT).await
                    && let Some(pinhole) = pinhole(&msg)
                {
                    put_static(&rec, path, &pinhole);
                    pinhole_drawn = true;
                }
            }
        }
        let jpeg = tokio::task::spawn_blocking(move || {
            frame
                .to_rgb()
                .ok()
                .and_then(|img| encode_jpeg(&img, CAMERA_QUALITY).ok())
        })
        .await;
        if let Ok(Some(bytes)) = jpeg {
            put(&rec, path, &rerun::EncodedImage::from_file_contents(bytes));
        }
    }
}

/// The lens of a `sensor_msgs/msg/CameraInfo`: focal lengths and principal point from `k`.
pub(super) fn pinhole(msg: &Value) -> Option<rerun::Pinhole> {
    let k: Vec<f64> = msg["k"]
        .as_array()?
        .iter()
        .filter_map(Value::as_f64)
        .collect();
    let (w, h) = (msg["width"].as_u64()?, msg["height"].as_u64()?);
    if k.len() != 9 || k[0] <= 0.0 || w == 0 || h == 0 {
        return None;
    }
    #[expect(clippy::cast_precision_loss, reason = "image sizes are far below 2^24")]
    let size = [w as f32, h as f32];
    let [fx, fy, cx, cy] = f32s([k[0], k[4], k[2], k[5]]);
    Some(
        rerun::Pinhole::from_focal_length_and_resolution([fx, fy], size)
            .with_principal_point([cx, cy])
            .with_image_plane_distance(0.4),
    )
}

/// Draws one topic's message under the layer's entity path; objects keep state between calls.
/// False when it could not, as with no transform yet for the message's frame.
pub(super) type Drawer = Box<dyn FnMut(&RecordingStream, &str, &Value) -> bool + Send>;

/// How many of a topic's own gaps between messages pass before it reads as gone quiet.
const QUIET_GAPS: u32 = 4;
/// How long what a camera saw stays on its picture once the camera moves or TF does not place it.
const ON_PICTURE: Duration = Duration::from_secs(3);
/// How far a camera sways, m and rad, before what it saw no longer lies where the picture has it.
const SWAY: (f64, f64) = (0.05, 0.04);

/// A topic's newest message.
struct Heard {
    msg: Arc<Value>,
    at: tokio::time::Instant,
    /// The time from the message before it; a latched one has none.
    gap: Option<Duration>,
    /// For what a camera saw, its frame and where it stood then.
    camera: Option<(String, Option<Transform>)>,
}

impl Heard {
    /// Whether it is not to be drawn as live: its topic has stopped, or the camera that saw it has
    /// moved on. `place` says where a frame is now.
    fn gone(&self, place: impl Fn(&str) -> Option<Transform>) -> bool {
        let age = self.at.elapsed();
        let stood = |frame: &str, then: &Option<Transform>| {
            then.zip(place(frame))
                .is_some_and(|(then, now)| !apart(&then, &now, SWAY.0, SWAY.1))
        };
        self.gap.is_some_and(|gap| age > gap * QUIET_GAPS)
            || self
                .camera
                .as_ref()
                .is_some_and(|(frame, then)| age > ON_PICTURE && !stood(frame, then))
    }
}

/// Polls a topic and redraws when its message changed, or clears the layer while it is hidden.
/// What a camera saw, on a layer over its picture, also goes when the camera moves in `map`.
pub(super) async fn sample(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    topic: TopicRef,
    period: Duration,
    (layer, map): (Layer, Option<String>),
    mut draw: Drawer,
) {
    let mut tick = interval(period);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut last: Option<Arc<Value>> = None;
    let mut heard: Option<Heard> = None;
    let place = |frame: &str| robot.transform(map.as_ref()?, frame).ok();
    loop {
        tick.tick().await;
        if !layer.shown() {
            if last.take().is_some() {
                layer.clear(&rec);
            }
            continue;
        }
        let Ok(msg) = robot
            .latest_shared(&topic.topic, &topic.msg_type, TOPIC_WAIT)
            .await
        else {
            continue;
        };
        if heard.as_ref().is_none_or(|h| !Arc::ptr_eq(&h.msg, &msg)) {
            let frame = msg["header"]["frame_id"].as_str().unwrap_or_default();
            heard = Some(Heard {
                msg: Arc::clone(&msg),
                at: tokio::time::Instant::now(),
                gap: heard.as_ref().map(|h| h.at.elapsed()),
                camera: map.is_some().then(|| (frame.to_owned(), place(frame))),
            });
        } else if heard.as_ref().is_some_and(|h| h.gone(place)) {
            if last.take().is_some() {
                layer.clear(&rec);
            }
            continue;
        }
        // The same message is the same pointer, a map included: compared whole only when a new
        // one arrived, and drawn only when it differs. One not drawn is tried again. The compare
        // and the drawing walk every cell of a large map, so they run off the runtime.
        if last.as_ref().is_some_and(|l| Arc::ptr_eq(l, &msg)) {
            continue;
        }
        let (rec, path, new, old) = (
            rec.clone(),
            layer.path.clone(),
            Arc::clone(&msg),
            last.clone(),
        );
        let job = tokio::task::spawn_blocking(move || {
            let drawn = old.is_some_and(|o| *o == *new) || draw(&rec, &path, &new);
            (draw, drawn)
        })
        .await;
        let Ok((back, drawn)) = job else {
            return;
        };
        draw = back;
        if drawn {
            last = Some(msg);
        }
    }
}

/// Follows a marker topic message by message, since markers add and delete by increments and a
/// sampled topic loses what came between two samples; draws what it holds at most every
/// `period` while the layer is shown, and ends each marker's lifetime.
pub(super) async fn markers(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    topic: TopicRef,
    period: Duration,
    layer: Layer,
    (namespaces, map): (Vec<String>, String),
) {
    let mut model = Markers::default();
    let mut tick = interval(period);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut messages = None;
    let (mut changed, mut shown) = (false, false);
    loop {
        if messages.is_none() {
            messages = robot.messages(&topic.topic, &topic.msg_type).await.ok();
        }
        let got = tokio::select! {
            got = async {
                match messages.as_mut() {
                    Some(m) => m.next().await,
                    None => std::future::pending().await,
                }
            } => Some(got),
            _ = tick.tick() => None,
        };
        match got {
            Some(Some(Ok(msg))) => {
                model.take(&layer.path, &msg, &namespaces, std::time::Instant::now());
                changed = true;
                continue;
            }
            Some(Some(Err(_))) => continue,
            // The subscription ended: made again after the next tick, not at once.
            Some(None) => {
                messages = None;
                tick.tick().await;
            }
            None => {}
        }
        changed |= model.expire(std::time::Instant::now());
        if !layer.shown() {
            if shown {
                layer.clear(&rec);
                model.cleared();
                shown = false;
            }
            continue;
        }
        if !shown {
            shown = true;
            changed = true;
        }
        if !changed {
            continue;
        }
        let (r, place_robot, place_map) = (rec.clone(), Arc::clone(&robot), map.clone());
        let job = tokio::task::spawn_blocking(move || {
            let mut model = model;
            let place = |frame: &str| to_map(place_robot.as_ref(), &place_map, frame);
            let placed = model.draw(&r, &place);
            (model, placed)
        })
        .await;
        let Ok((back, placed)) = job else {
            return;
        };
        model = back;
        // A frame TF could not place yet is tried again at the next tick.
        changed = !placed;
    }
}

/// Keeps one number from a topic's messages for the plots, over `for_s` seconds; `source` is the
/// topic, its type and the field.
pub(super) fn plot(
    signals: &Arc<Signals>,
    robot: &Arc<dyn RobotPort>,
    name: &str,
    (topic, ty, field): (&str, &str, &str),
    for_s: u64,
) -> impl Future<Output = ()> + Send + 'static {
    signals.forget(Group::Asked, name);
    let (signals, robot, name) = (Arc::clone(signals), Arc::clone(robot), name.to_owned());
    let (topic, ty, field) = (topic.to_owned(), ty.to_owned(), field.to_owned());
    let until = tokio::time::Instant::now() + Duration::from_secs(for_s);
    async move {
        let mut tick = interval(POSE_PERIOD);
        tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
        let mut last: Option<Arc<Value>> = None;
        while tokio::time::Instant::now() < until {
            tick.tick().await;
            let Ok(msg) = robot.latest_shared(&topic, &ty, TOPIC_WAIT).await else {
                continue;
            };
            // The newest message stays until the next arrives: keep each once.
            if !last.as_ref().is_some_and(|l| Arc::ptr_eq(l, &msg)) {
                let value = nervros_core::watch::field(&msg, &field).and_then(Value::as_f64);
                if let Some(v) = value {
                    signals.push(Group::Asked, &name, "", v);
                }
                last = Some(msg);
            }
        }
    }
}

/// How often a camera sends, counted each second, for the plots.
pub(super) async fn camera_rate(
    robot: Arc<dyn RobotPort>,
    (name, topic): (String, String),
    signals: Arc<Signals>,
) {
    let label = format!("{name} camera");
    let mut second = interval(Duration::from_secs(1));
    second.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut frames = None;
    let mut count = 0u32;
    loop {
        if frames.is_none() {
            frames = robot.frames(&topic).ok();
        }
        tokio::select! {
            _ = second.tick() => {
                signals.push(Group::Robot, &label, "Hz", f64::from(std::mem::take(&mut count)));
            }
            came = async {
                match frames.as_mut() {
                    Some(rx) => rx.changed().await.is_ok(),
                    None => std::future::pending().await,
                }
            } => {
                if came {
                    count += 1;
                } else {
                    // The port dropped it: subscribed again after the next second.
                    frames = None;
                    second.tick().await;
                }
            }
        }
    }
}

/// How fast the base moves and turns, from one pose to the next, smoothed over a few.
#[derive(Debug, Default)]
struct Pace {
    last: Option<(tokio::time::Instant, [f64; 3])>,
    speed: f64,
    turn: f64,
}

impl Pace {
    /// How much of a new reading counts.
    const NEW: f64 = 0.35;

    /// Takes the pose `[x, y, yaw]` now; metres and degrees a second.
    fn take(&mut self, now: tokio::time::Instant, at: [f64; 3]) -> Option<(f64, f64)> {
        let (before, was) = self.last.replace((now, at))?;
        let dt = now.duration_since(before).as_secs_f64();
        if dt <= 0.0 {
            return None;
        }
        let speed = (at[0] - was[0]).hypot(at[1] - was[1]) / dt;
        let around = std::f64::consts::TAU;
        let turned = (at[2] - was[2] + std::f64::consts::PI).rem_euclid(around);
        let turn = (turned - std::f64::consts::PI).to_degrees() / dt;
        self.speed += Self::NEW * (speed - self.speed);
        self.turn += Self::NEW * (turn - self.turn);
        Some((self.speed, self.turn))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test(start_paused = true)]
    async fn boxes_stay_while_the_camera_stands_and_go_soon_after_it_moves() {
        let at = |x: f64, yaw: f64| Transform::from_yaw([x, 0.0, 1.2], yaw);
        let heard = |then: Option<Transform>| Heard {
            msg: Arc::new(json!({})),
            at: tokio::time::Instant::now(),
            gap: Some(Duration::from_secs(10)),
            camera: Some(("camera".to_owned(), then)),
        };
        let boxes = heard(Some(at(1.0, 0.0)));
        let unplaced = heard(None);
        tokio::time::advance(Duration::from_secs(2)).await;
        assert!(!boxes.gone(|_| Some(at(1.5, 0.0))), "just heard");
        assert!(!unplaced.gone(|_| None), "just heard");
        tokio::time::advance(Duration::from_secs(8)).await;
        assert!(!boxes.gone(|_| Some(at(1.02, 0.02))), "it only sways");
        assert!(boxes.gone(|_| Some(at(1.1, 0.0))), "it drove");
        assert!(boxes.gone(|_| Some(at(1.0, 0.1))), "it turned");
        assert!(boxes.gone(|_| None) && unplaced.gone(|_| Some(at(1.0, 0.0))));
        tokio::time::advance(Duration::from_secs(31)).await;
        assert!(boxes.gone(|_| Some(at(1.0, 0.0))), "the topic stopped");
    }

    #[test]
    fn the_same_turn_is_one_place_whatever_the_quaternions_sign() {
        let a = Transform::from_yaw([0.0; 3], 1.0);
        let b = Transform {
            rotation: a.rotation.map(|q| -q),
            ..a
        };
        assert!(!moved(&a, &b));
        assert!(moved(&a, &Transform::from_yaw([0.0; 3], 1.01)));
    }

    #[test]
    fn a_mask_outline_is_its_edge_pixels_only() {
        // A 4 x 3 box, the right column outside the mask: 3 x 3 inside, its middle not an edge.
        let mask = [1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0];
        let points = outline(&mask, (10, 20, 4, 3));
        assert_eq!(points.len(), 8);
        assert!(!points.contains(&[11.0, 21.0]));
        assert!(points.contains(&[10.0, 20.0]) && points.contains(&[12.0, 22.0]));
        assert!(outline(&[1, 1], (0, 0, 3, 3)).is_empty());
    }

    #[test]
    fn keeps_the_first_material_of_each_visual() {
        let urdf = r#"<robot name="r"><link name="a"><visual><geometry/><material name="m1"><color rgba="1 0 0 1" /></material><material name="m2"/></visual></link><link name="b"><visual><material name="m3"/></visual></link></robot>"#;
        let one = first_material_per_visual(urdf);
        assert!(one.contains(r#"<material name="m1"><color rgba="1 0 0 1" /></material>"#));
        assert!(!one.contains("m2"));
        assert!(one.contains(r#"<material name="m3"/>"#));
    }

    #[test]
    fn leaves_a_urdf_without_materials_as_it_is() {
        let urdf = r#"<robot name="r"><link name="a"><visual><geometry/></visual></link></robot>"#;
        assert!(matches!(
            first_material_per_visual(urdf),
            std::borrow::Cow::Borrowed(_)
        ));
    }
}
