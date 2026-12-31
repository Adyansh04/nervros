//! The sampling tasks: the robot and its model, the cameras and detections, and plots.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use nervros_core::profile::TopicRef;
use nervros_ros::image::encode_jpeg;
use nervros_ros::{RobotPort, Transform};
use rerun::RecordingStream;
use serde_json::{Value, json};
use tokio::time::{MissedTickBehavior, interval};

use crate::cdr::Val;
use crate::draw::markers::Scene;
use crate::draw::pictures::pinhole;
use crate::draw::robots::read_urdf;
use crate::draw::{Canvas, Draw as _};
use crate::objects::object_colour;
use crate::signals::{Group, Signals};
use crate::spawner::{Layer, to_map};
use crate::{
    CAMERA_PERIOD, CAMERA_QUALITY, FOLLOW_PATH, LOST_MARK, MODEL_PATH, POSE_PERIOD, ROBOT_FRAME,
    ROBOT_MARK, SLOW_PERIOD, TOPIC_WAIT, f32s, put, put_static,
};

/// MoveIt's planning scene while its layer shows: the obstacles the arms plan around, and what
/// the robot holds.
pub(super) async fn arm_scene(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    (service, map): (String, String),
    layer: Layer,
) {
    // `PlanningSceneComponents`: what is held, the world's objects by name and shape, and their
    // colours.
    const OBJECTS: u64 = 4 | 8 | 16 | 512;
    // Each call serialises every collision object through `move_group`: a slow period.
    let mut tick = interval(SLOW_PERIOD);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut scene = Scene::new();
    let mut last: Option<Value> = None;
    loop {
        tick.tick().await;
        if !layer.shown() {
            if last.take().is_some() {
                layer.clear(&rec);
                scene.cleared();
            }
            continue;
        }
        let answer = robot
            .call(
                &service,
                "moveit_msgs/srv/GetPlanningScene",
                json!({"components": {"components": OBJECTS}}),
                TOPIC_WAIT,
            )
            .await;
        let new = match answer {
            Ok(mut answer) => answer["scene"].take(),
            Err(_) => continue,
        };
        if last.as_ref() == Some(&new) {
            continue;
        }
        let place = |frame: &str| to_map(robot.as_ref(), &map, frame);
        let on = Canvas {
            rec: &rec,
            path: &layer.path,
            place: &place,
            keeps: layer.keeps,
            placed: std::cell::RefCell::new(None),
        };
        scene.update(&Val::from(&new), true);
        // A scene with an object not placed yet is drawn again at the next call.
        last = scene.show(&on).is_ok().then_some(new);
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

pub(crate) fn moved(a: &Transform, b: &Transform) -> bool {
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
pub(crate) fn first_material_per_visual(urdf: &str) -> std::borrow::Cow<'_, str> {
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
/// frames TF moves. `dir` is the folder its meshes are named from.
pub(super) fn load_model(
    rec: &RecordingStream,
    (text, dir): (&str, Option<PathBuf>),
    base: &str,
) -> Result<Vec<ModelFrame>, String> {
    use rerun::external::re_importer::UrdfTree;
    use rerun::external::urdf_rs::JointType;
    let tree = UrdfTree::new(read_urdf(text)?, dir, Some(MODEL_PATH.into()))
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

/// Where a robot says what it is, when the profile names no URDF.
const DESCRIPTION: &str = "/robot_description";

/// The robot's URDF and the folder its meshes are named from: the profile's file, else what the
/// robot itself says.
pub(super) async fn description(
    robot: &dyn RobotPort,
    file: Option<&PathBuf>,
) -> Result<(String, Option<PathBuf>), String> {
    if let Some(file) = file {
        let text = tokio::fs::read_to_string(file).await;
        let dir = file.parent().map(Path::to_path_buf);
        return text
            .map(|t| (t, dir))
            .map_err(|e| format!("{}: {e}", file.display()));
    }
    let said = robot
        .latest(DESCRIPTION, "std_msgs/msg/String", TOPIC_WAIT)
        .await;
    match said.as_ref().ok().and_then(|m| m["data"].as_str()) {
        Some(text) => Ok((text.to_owned(), None)),
        None => Err(format!("no URDF in the profile, and none on {DESCRIPTION}")),
    }
}

/// The robot's model, posed by TF as often as the robot's pose is drawn; hidden, it is cleared,
/// and loaded again when shown. One that did not load is tried again now and then.
pub(super) async fn robot_model(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    file: Option<PathBuf>,
    base: String,
    layer: Layer,
) {
    const AGAIN: Duration = Duration::from_secs(10);
    let mut frames: Option<Vec<ModelFrame>> = None;
    let mut failed: Option<tokio::time::Instant> = None;
    let mut last = Vec::new();
    let mut tick = interval(POSE_PERIOD);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    loop {
        tick.tick().await;
        if !layer.shown() {
            failed = None;
            if frames.take().is_some() {
                layer.clear(&rec);
            }
            continue;
        }
        if failed.is_some_and(|at| at.elapsed() < AGAIN) {
            continue;
        }
        let model = if let Some(model) = &frames {
            model
        } else {
            let (sender, base) = (rec.clone(), base.clone());
            let loaded = match description(robot.as_ref(), file.as_ref()).await {
                Ok((text, dir)) => {
                    let load = move || load_model(&sender, (&text, dir), &base);
                    match tokio::task::spawn_blocking(load).await {
                        Ok(loaded) => loaded,
                        Err(_) => return,
                    }
                }
                Err(e) => Err(e),
            };
            match loaded {
                Ok(model) => {
                    layer.tell(None);
                    last = vec![None; model.len()];
                    frames.insert(model)
                }
                Err(e) => {
                    if failed.is_none() {
                        tracing::warn!(error = %e, "the viewer shows no robot model");
                    }
                    layer.tell(Some(e));
                    failed = Some(tokio::time::Instant::now());
                    continue;
                }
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
                    && let Some(pinhole) = pinhole(&Val::from(&msg))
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
    let mut plain = layer.layers.without_ids();
    loop {
        tick.tick().await;
        // The same message, but its labels with or without their ids.
        if layer.layers.without_ids() != plain {
            plain = !plain;
            last = None;
        }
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
