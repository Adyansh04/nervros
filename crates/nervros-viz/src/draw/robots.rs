//! Robots a topic describes or poses: another robot's model, a state or a motion MoveIt shows, the
//! effort in each joint, and the frames of TF.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use nervros_ros::{RobotPort, Transform};
use rerun::RecordingStream;
use rerun::external::re_importer::UrdfTree;
use rerun::external::urdf_rs::{self, Geometry, Joint, JointType};

use crate::cdr::Val;
use crate::draw::{Blank, Canvas, Done, Draw, Look, rainbow, tf, transform};
use crate::tasks::first_material_per_visual;
use crate::{f32s, put, put_static};

/// Where a robot says what it is, unless the profile names a file.
const DESCRIPTION: &str = "/robot_description";
const STRING: &str = "std_msgs/msg/String";

/// A robot's model that stands where it is put and bends as it is told, apart from TF: its frames
/// have a prefix of their own.
pub(crate) struct Body {
    tree: UrdfTree,
    path: String,
}

/// A URDF without what is only for collisions: drawn, it would cover the robot's looks and cost the
/// viewer as much again.
pub(crate) fn read_urdf(text: &str) -> Result<urdf_rs::Robot, String> {
    let mut robot =
        urdf_rs::read_from_string(&first_material_per_visual(text)).map_err(|e| e.to_string())?;
    for link in &mut robot.links {
        link.collision.clear();
    }
    Ok(robot)
}

impl Body {
    /// Loads the model under `path`, in `tint` when one is given.
    pub(crate) fn load(
        rec: &RecordingStream,
        path: &str,
        text: &str,
        dir: Option<PathBuf>,
        tint: Option<[u8; 4]>,
    ) -> Result<Self, String> {
        let prefix = format!("{}/", path.rsplit('/').next().unwrap_or(path));
        let tree = UrdfTree::new(read_urdf(text)?, dir, Some(path.into()))
            .map_err(|e| e.to_string())?
            .with_static_transform_entity(format!("{path}/rest"))
            .with_frame_prefix(prefix);
        tree.emit(
            &mut |chunk| rec.send_chunk(chunk),
            &rerun::TimePoint::default(),
            true,
        )
        .map_err(|e| e.to_string())?;
        let body = Self {
            tree,
            path: path.to_owned(),
        };
        // The model hangs from the entity it is put on.
        put(
            rec,
            &format!("{path}/joints/root"),
            &rerun::Transform3D::update_fields()
                .with_translation([0.0f32; 3])
                .with_parent_frame(format!("tf#/{}", path.trim_start_matches('/')))
                .with_child_frame(body.tree.apply_frame_prefix(&body.tree.root().name)),
        );
        if let Some(tint) = tint {
            body.paint(rec, tint);
        }
        Ok(body)
    }

    fn paint(&self, rec: &RecordingStream, [r, g, b, a]: [u8; 4]) {
        let colour = rerun::Color::from_unmultiplied_rgba(r, g, b, a);
        let links = std::iter::once(self.tree.root())
            .chain(self.tree.joints().map(|j| self.tree.get_joint_child(j)));
        for (path, visual) in links
            .filter_map(|l| self.tree.get_visual_geometries(l))
            .flatten()
        {
            let path = path.to_string();
            match &visual.geometry {
                Geometry::Mesh { .. } => put_static(
                    rec,
                    &path,
                    &rerun::Asset3D::update_fields().with_albedo_factor(colour.0),
                ),
                Geometry::Box { .. } => {
                    put_static(
                        rec,
                        &path,
                        &rerun::Boxes3D::update_fields().with_colors([colour]),
                    );
                }
                Geometry::Sphere { .. } => put_static(
                    rec,
                    &path,
                    &rerun::Ellipsoids3D::update_fields().with_colors([colour]),
                ),
                _ => put_static(
                    rec,
                    &path,
                    &rerun::Cylinders3D::update_fields().with_colors([colour]),
                ),
            }
        }
    }

    /// The link the model hangs from.
    pub(crate) fn root(&self) -> &str {
        &self.tree.root().name
    }

    pub(crate) fn stand(&self, rec: &RecordingStream, at: &Transform) {
        put(rec, &self.path, &transform(at));
    }

    /// Bends it as the robot is now, joint by joint, from TF.
    pub(crate) fn as_now(&self, rec: &RecordingStream, robot: &dyn RobotPort) {
        for joint in self.tree.joints() {
            if matches!(joint.joint_type, JointType::Fixed) {
                continue;
            }
            let (parent, child) = (&joint.parent.link, &joint.child.link);
            if let Ok(at) = robot.transform(parent, child) {
                let framed = transform(&at)
                    .with_parent_frame(self.tree.apply_frame_prefix(parent))
                    .with_child_frame(self.tree.apply_frame_prefix(child));
                put(
                    rec,
                    &format!("{}/joints/{}", self.path, joint.name),
                    &framed,
                );
            }
        }
    }

    /// Where these joints of the robot are now, rad or m, from TF; 0 for one it does not know.
    pub(crate) fn joints_now(&self, robot: &dyn RobotPort, joints: &[(String, f64)]) -> Vec<f64> {
        let of = |name: &str| {
            let joint = self.tree.get_joint_by_name(name)?;
            let now = robot
                .transform(&joint.parent.link, &joint.child.link)
                .ok()?;
            Some(value_of(joint, &now))
        };
        joints
            .iter()
            .map(|(name, _)| of(name).unwrap_or(0.0))
            .collect()
    }

    /// Sets joints, rad or m; one the model has not is left out, and one it mimics follows.
    pub(crate) fn bend<'a>(
        &self,
        rec: &RecordingStream,
        joints: impl IntoIterator<Item = (&'a str, f64)>,
    ) {
        let told: BTreeMap<&str, f64> = joints.into_iter().collect();
        for joint in self.tree.joints() {
            if matches!(joint.joint_type, JointType::Fixed) {
                continue;
            }
            let value = match &joint.mimic {
                Some(m) => told
                    .get(m.joint.as_str())
                    .map(|v| v * m.multiplier.unwrap_or(1.0) + m.offset.unwrap_or(0.0)),
                None => told.get(joint.name.as_str()).copied(),
            };
            if let Some(value) = value
                && let Ok(at) = self.tree.compute_joint_transform(joint, value, false)
            {
                put(rec, &format!("{}/joints/{}", self.path, joint.name), &at);
            }
        }
    }
}

/// How far a joint is turned or pushed, when its child stands at `now` in its parent.
fn value_of(joint: &Joint, now: &Transform) -> f64 {
    let [x, y, z] = joint.origin.xyz.0;
    let [roll, pitch, yaw] = joint.origin.rpy.0;
    let half = |a: f64| (a / 2.0).sin_cos();
    let ((sr, cr), (sp, cp), (sy, cy)) = (half(roll), half(pitch), half(yaw));
    let at_zero = Transform {
        translation: [x, y, z],
        rotation: [
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        ],
    };
    let moved = at_zero.inverse().compose(now);
    let axis = joint.axis.xyz.0;
    let along = |v: [f64; 3]| v.iter().zip(axis).map(|(a, b)| a * b).sum::<f64>();
    if matches!(joint.joint_type, JointType::Prismatic) {
        return along(moved.translation);
    }
    let [qx, qy, qz, w] = moved.rotation;
    2.0 * along([qx, qy, qz]).atan2(w)
}

/// The text of the profile's URDF, and the folder its meshes are named from.
fn from_profile(look: &Look) -> Option<(String, Option<PathBuf>)> {
    let file = look.urdf.as_ref()?;
    let text = std::fs::read_to_string(file).ok()?;
    Some((text, file.parent().map(std::path::Path::to_path_buf)))
}

fn describes(msg: &Val) -> Option<&str> {
    msg["data"].as_str().filter(|t| t.contains("<robot"))
}

/// Another robot's model from its description, posed by TF.
struct Described {
    text: Option<String>,
    body: Option<Body>,
    joints: Vec<(String, String, String)>,
    last: Vec<Option<Transform>>,
}

pub(crate) fn description(_look: Look) -> Box<dyn Draw> {
    Box::new(Described {
        text: None,
        body: None,
        joints: Vec::new(),
        last: Vec::new(),
    })
}

impl Described {
    fn follow(&mut self, on: &Canvas<'_>) -> Done {
        let Some(body) = &self.body else {
            return Ok(());
        };
        body.stand(on.rec, &on.frame(body.root())?);
        for ((name, parent, child), last) in self.joints.iter().zip(&mut self.last) {
            let (Some(p), Some(c)) = ((on.place)(parent), (on.place)(child)) else {
                continue;
            };
            let at = p.inverse().compose(&c);
            if last.as_ref().is_none_or(|l| crate::tasks::moved(l, &at)) {
                let framed = transform(&at)
                    .with_parent_frame(body.tree.apply_frame_prefix(parent))
                    .with_child_frame(body.tree.apply_frame_prefix(child));
                put(on.rec, &format!("{}/joints/{name}", body.path), &framed);
                *last = Some(at);
            }
        }
        Ok(())
    }
}

impl Draw for Described {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        let Some(text) = describes(&msg) else {
            return Err(Blank::Nothing("a text that describes no robot".to_owned()));
        };
        if self.body.is_none() || self.text.as_deref() != Some(text) {
            let body = Body::load(on.rec, on.path, text, None, None).map_err(Blank::Nothing)?;
            let moving = |j: &&Joint| !matches!(j.joint_type, JointType::Fixed);
            let named = |j: &Joint| (j.name.clone(), j.parent.link.clone(), j.child.link.clone());
            self.joints = body.tree.joints().filter(moving).map(named).collect();
            self.last = vec![None; self.joints.len()];
            self.body = Some(body);
            self.text = Some(text.to_owned());
        }
        self.follow(on)
    }

    fn tick(&mut self, on: &Canvas<'_>) {
        let _ = self.follow(on);
    }

    fn cleared(&mut self) {
        self.body = None;
    }
}

/// A robot as MoveIt shows it, a state or a motion that plays: apart from the robot itself, so
/// drawn as a ghost.
struct Shown {
    look: Look,
    description: Option<(String, Option<PathBuf>)>,
    body: Option<Body>,
    play: Option<Play>,
}

/// The ghost's colour: the violet of what is only planned.
pub(crate) const GHOST: [u8; 4] = [186, 150, 255, 190];

/// A motion, played a few times and then left at its end.
struct Play {
    names: Vec<String>,
    /// Seconds from the start, and the joints then.
    points: Vec<(f64, Vec<f64>)>,
    since: Instant,
}

const ROUNDS: f64 = 3.0;
const REST_S: f64 = 1.0;

impl Play {
    /// The joints at `s` seconds since it began, and whether it is over.
    fn at(&self, s: f64) -> (Vec<f64>, bool) {
        let length = self.points.last().map_or(0.0, |p| p.0);
        let round = length + REST_S;
        let over = s >= ROUNDS * round;
        let t = if over {
            length
        } else {
            (s % round).min(length)
        };
        let next = self.points.partition_point(|p| p.0 < t);
        let joints = match (
            next.checked_sub(1).and_then(|i| self.points.get(i)),
            self.points.get(next),
        ) {
            (Some(a), Some(b)) => {
                let share = (t - a.0) / (b.0 - a.0).max(1e-9);
                a.1.iter()
                    .zip(&b.1)
                    .map(|(p, q)| p + (q - p) * share)
                    .collect()
            }
            (None, Some(only)) | (Some(only), None) => only.1.clone(),
            (None, None) => Vec::new(),
        };
        (joints, over)
    }
}

pub(crate) fn state(look: Look) -> Box<dyn Draw> {
    let description = from_profile(&look);
    Box::new(Shown {
        look,
        description,
        body: None,
        play: None,
    })
}

pub(crate) fn trajectory(look: Look) -> Box<dyn Draw> {
    state(look)
}

impl Shown {
    fn body(&mut self, on: &Canvas<'_>) -> Result<&Body, Blank> {
        if self.body.is_none() {
            let Some((text, dir)) = &self.description else {
                return Err(Blank::Nothing(format!(
                    "no model of the robot on {DESCRIPTION}"
                )));
            };
            let body = Body::load(on.rec, on.path, text, dir.clone(), Some(GHOST));
            self.body = Some(body.map_err(Blank::Nothing)?);
        }
        self.body
            .as_ref()
            .ok_or_else(|| Blank::Nothing(String::new()))
    }

    /// Puts the ghost in a `moveit_msgs/RobotState`.
    fn pose(&mut self, on: &Canvas<'_>, state: &Val) -> Done {
        let body = self.body(on)?;
        // A robot on a floating or a planar joint stands where that says; else where TF has it.
        let floating = &state["multi_dof_joint_state"];
        let at = match floating["transforms"].list().first() {
            Some(t) => on.frame(super::frame_of(floating))?.compose(&tf(t)),
            None => on.frame(body.root())?,
        };
        body.stand(on.rec, &at);
        let joints = &state["joint_state"];
        let names = joints["name"].list().iter().filter_map(Val::as_str);
        let values = joints["position"].floats();
        body.bend(on.rec, names.zip(values.iter().copied()));
        Ok(())
    }
}

impl Draw for Shown {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        if let Some(text) = describes(&msg) {
            self.description = Some((text.to_owned(), None));
            return Ok(());
        }
        if msg["trajectory"] == Val::Null {
            self.play = None;
            return self.pose(on, &msg["state"]);
        }
        self.pose(on, &msg["trajectory_start"])?;
        // The parts of a motion follow one another.
        let (mut names, mut points, mut begins) = (Vec::new(), Vec::new(), 0.0);
        for part in msg["trajectory"].list() {
            let joints = &part["joint_trajectory"];
            let own = joints["joint_names"].list().iter().filter_map(Val::as_str);
            let own: Vec<String> = own.map(str::to_owned).collect();
            if !names.is_empty() && names != own {
                break;
            }
            names = own;
            for p in joints["points"].list() {
                let t = &p["time_from_start"];
                let at = super::num(&t["sec"]) + 1e-9 * super::num(&t["nanosec"]);
                points.push((begins + at, p["positions"].floats().into_owned()));
            }
            begins = points.last().map_or(begins, |p: &(f64, Vec<f64>)| p.0);
        }
        self.play = (points.len() > 1).then(|| Play {
            names,
            points,
            since: Instant::now(),
        });
        Ok(())
    }

    fn tick(&mut self, on: &Canvas<'_>) {
        let Some(play) = &self.play else {
            return;
        };
        let (joints, over) = play.at(play.since.elapsed().as_secs_f64());
        if let Some(body) = &self.body {
            let names = play.names.iter().map(String::as_str);
            body.bend(on.rec, names.zip(joints));
        }
        if over {
            self.play = None;
        }
    }

    fn pace(&self) -> Duration {
        Duration::from_millis(if self.play.is_some() { 50 } else { 200 })
    }

    fn cleared(&mut self) {
        self.body = None;
    }

    fn beside(&self) -> Vec<(String, &'static str)> {
        if self.look.urdf.is_some() {
            Vec::new()
        } else {
            vec![(DESCRIPTION.to_owned(), STRING)]
        }
    }
}

/// The effort in each joint as a ring about its axis, from green to red as it nears the joint's
/// limit.
struct Effort {
    look: Look,
    /// Each joint's child link, its axis there and its limit.
    joints: BTreeMap<String, (String, [f64; 3], f64)>,
}

pub(crate) fn effort(look: Look) -> Box<dyn Draw> {
    let mut drawer = Effort {
        joints: BTreeMap::new(),
        look,
    };
    if let Some((text, _)) = from_profile(&drawer.look) {
        drawer.know(&text);
    }
    Box::new(drawer)
}

impl Effort {
    fn know(&mut self, text: &str) {
        let Ok(robot) = read_urdf(text) else {
            return;
        };
        self.joints = robot
            .joints
            .into_iter()
            .filter(|j| j.limit.effort > 0.0)
            .map(|j| (j.name, (j.child.link, j.axis.xyz.0, j.limit.effort)))
            .collect();
    }
}

impl Draw for Effort {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        if let Some(text) = describes(&msg) {
            self.know(text);
            return Ok(());
        }
        let efforts = msg["effort"].floats();
        if efforts.is_empty() {
            return Err(Blank::Nothing("joint states without efforts".to_owned()));
        }
        if self.joints.is_empty() {
            return Err(Blank::Nothing(format!(
                "no model of the robot on {DESCRIPTION}"
            )));
        }
        let (mut rings, mut widths, mut colours, mut words) = (vec![], vec![], vec![], vec![]);
        for (name, effort) in msg["name"].list().iter().zip(efforts.iter()) {
            let name = name.as_str().unwrap_or_default();
            let Some((link, axis, limit)) = self.joints.get(name) else {
                continue;
            };
            let Some(at) = (on.place)(link) else {
                continue;
            };
            let share = (effort.abs() / limit).clamp(0.0, 1.0);
            if !share.is_finite() {
                continue;
            }
            rings.push(about(&at, *axis, 0.05 + 0.06 * share));
            let [s] = f32s([share]);
            widths.push(0.003 + 0.007 * s);
            // The rainbow from its green on.
            colours.push(rainbow(0.45 + 0.5 * s));
            words.push(format!("{name}: {effort:.1} Nm, {:.0} %", 100.0 * share));
        }
        on.put(
            "rings",
            &rerun::LineStrips3D::new(rings)
                .with_radii(widths)
                .with_colors(colours)
                .with_labels(words)
                .with_show_labels(false),
        );
        Ok(())
    }

    fn beside(&self) -> Vec<(String, &'static str)> {
        if self.joints.is_empty() {
            vec![(DESCRIPTION.to_owned(), STRING)]
        } else {
            Vec::new()
        }
    }
}

/// A circle of `radius` about `axis` at a pose.
fn about(at: &Transform, axis: [f64; 3], radius: f64) -> Vec<[f32; 3]> {
    let across = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let unit = |v: [f64; 3]| {
        let n = v.iter().map(|x| x * x).sum::<f64>().sqrt().max(1e-9);
        v.map(|x| x / n)
    };
    let axis = unit(axis);
    let other = if axis[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u = unit(across(axis, other));
    let w = across(axis, u);
    (0u8..=28)
        .map(|i| {
            let (s, c) = (std::f64::consts::TAU * f64::from(i) / 28.0).sin_cos();
            f32s(at.apply([0, 1, 2].map(|k| radius * (c * u[k] + s * w[k]))))
        })
        .collect()
}

/// TF's frames: the axes of each, its name, and a line to the frame it hangs from.
struct Frames {
    look: Look,
    /// Each frame's parent.
    parents: BTreeMap<String, String>,
    drawn: Option<Instant>,
}

pub(crate) fn frames(look: Look) -> Box<dyn Draw> {
    Box::new(Frames {
        look,
        parents: BTreeMap::new(),
        drawn: None,
    })
}

impl Frames {
    fn show(&mut self, on: &Canvas<'_>) {
        const LONG: f64 = 0.1;
        self.drawn = Some(Instant::now());
        let (mut axes, mut colours) = (Vec::new(), Vec::new());
        let (mut links, mut at, mut names) = (Vec::new(), Vec::new(), Vec::new());
        for (child, parent) in &self.parents {
            let Some(t) = (on.place)(child) else {
                continue;
            };
            let from = f32s(t.translation);
            for (v, colour) in [
                ([LONG, 0.0, 0.0], [235, 80, 80]),
                ([0.0, LONG, 0.0], [90, 200, 110]),
                ([0.0, 0.0, LONG], [90, 140, 255]),
            ] {
                axes.push([from, f32s(t.apply(v))]);
                colours.push(rerun::Color::from_rgb(colour[0], colour[1], colour[2]));
            }
            if let Some(p) = (on.place)(parent) {
                links.push([from, f32s(p.translation)]);
            }
            at.push(from);
            names.push(child.as_str());
        }
        on.put(
            "axes",
            &rerun::LineStrips3D::new(axes)
                .with_radii([0.004])
                .with_colors(colours),
        );
        on.put(
            "links",
            &rerun::LineStrips3D::new(links)
                .with_radii([0.002])
                .with_colors([self.look.rgba(120)]),
        );
        on.put(
            "names",
            &rerun::Points3D::new(at)
                .with_radii([0.008])
                .with_labels(names)
                // Forty names over a robot hide it: each shows on hover, or by the style `names`.
                .with_show_labels(self.look.style() == "names")
                .with_colors([self.look.rgb()]),
        );
    }
}

impl Draw for Frames {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        for t in msg["transforms"].list() {
            let child = t["child_frame_id"].as_str().unwrap_or_default();
            let parent = super::frame_of(t);
            if self.parents.get(child).is_none_or(|p| p != parent) {
                self.parents.insert(child.to_owned(), parent.to_owned());
            }
        }
        if self.drawn.is_none() {
            self.show(on);
        }
        Ok(())
    }

    fn tick(&mut self, on: &Canvas<'_>) {
        self.show(on);
    }

    fn beside(&self) -> Vec<(String, &'static str)> {
        let still = format!("{}_static", self.look.topic);
        vec![(still, "tf2_msgs/msg/TFMessage")]
    }

    fn cleared(&mut self) {
        self.drawn = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_motion_plays_its_rounds_and_rests_at_its_end() {
        let play = Play {
            names: vec!["a".to_owned()],
            points: vec![(0.0, vec![0.0]), (2.0, vec![1.0])],
            since: Instant::now(),
        };
        assert_eq!(play.at(0.0), (vec![0.0], false));
        assert_eq!(play.at(1.0), (vec![0.5], false));
        assert_eq!(
            play.at(2.5),
            (vec![1.0], false),
            "it rests before the next round"
        );
        assert_eq!(play.at(3.5), (vec![0.25], false));
        assert_eq!(play.at(99.0), (vec![1.0], true));
    }

    #[test]
    fn a_joint_is_read_back_from_where_its_link_stands() {
        let urdf = r#"<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute">
            <origin xyz="0.1 0 0.3" rpy="0 0 0.4"/><parent link="a"/><child link="b"/>
            <axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint></robot>"#;
        let robot = read_urdf(urdf).unwrap();
        let joint = &robot.joints[0];
        for turned in [-1.2, 0.0, 0.7] {
            let stands = Transform::from_yaw([0.1, 0.0, 0.3], 0.4 + turned);
            assert!((value_of(joint, &stands) - turned).abs() < 1e-9, "{turned}");
        }
    }

    #[test]
    fn a_ring_lies_across_its_axis() {
        for axis in [[0.0, 0.0, 1.0], [0.0, 2.0, 0.0], [1.0, 1.0, 0.0]] {
            for p in about(&Transform::IDENTITY, axis, 0.1) {
                let along: f64 = p.iter().zip(axis).map(|(a, b)| f64::from(*a) * b).sum();
                assert!(along.abs() < 1e-6, "{axis:?} {p:?}");
            }
        }
    }

    #[test]
    fn a_body_of_its_own_bends_and_leaves_its_collisions_out() {
        use rerun::external::re_chunk::Chunk;
        use rerun::external::re_log_types::LogMsg;
        let urdf = r#"<robot name="arm">
             <link name="base"><visual><geometry><box size="0.2 0.2 0.2"/></geometry></visual>
               <collision><geometry><box size="0.3 0.3 0.3"/></geometry></collision></link>
             <link name="upper"><visual><geometry><box size="0.1 0.1 0.4"/></geometry></visual></link>
             <joint name="shoulder" type="revolute">
               <parent link="base"/><child link="upper"/><axis xyz="0 1 0"/>
               <limit lower="-1" upper="1" effort="1" velocity="1"/>
             </joint>
           </robot>"#;
        let (rec, storage) = rerun::RecordingStreamBuilder::new("test").memory().unwrap();
        let body = Body::load(&rec, "world/ghost", urdf, None, Some(GHOST)).unwrap();
        assert_eq!(body.root(), "base");
        body.stand(&rec, &Transform::IDENTITY);
        body.bend(&rec, [("shoulder", 0.5), ("no such joint", 1.0)]);
        rec.flush_blocking().unwrap();
        let paths: std::collections::BTreeSet<String> = storage
            .take()
            .into_iter()
            .filter_map(|m| match m {
                LogMsg::ArrowMsg(_, arrow) => Chunk::from_arrow_msg(&arrow).ok(),
                _ => None,
            })
            .map(|c| c.entity_path().to_string())
            .collect();
        assert!(paths.contains("/world/ghost/joints/shoulder"), "{paths:?}");
        assert!(!paths.iter().any(|p| p.contains("collision")), "{paths:?}");
        assert!(Body::load(&rec, "world/ghost", "<robot", None, None).is_err());
    }
}
