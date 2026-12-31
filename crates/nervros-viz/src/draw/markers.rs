//! Markers as RViz draws them, interactive ones with their handles, and MoveIt's planning scene,
//! whose solids are the same shapes. Shapes of one sort go to the viewer together, however many
//! markers they came as: an entity for each would cost the viewer time in every frame.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;
use std::time::{Duration, Instant};

use nervros_ros::Transform;

use crate::cdr::Val;
use crate::draw::clouds::own_colours;
use crate::draw::{
    Blank, Canvas, Done, Draw, Look, colour, frame_of, num, points, pose, quaternion, transform,
    turn, xyz,
};
use crate::f32s;

/// `visualization_msgs/msg/Marker` types and actions.
mod kind {
    pub const ARROW: i64 = 0;
    pub const CUBE: i64 = 1;
    pub const SPHERE: i64 = 2;
    pub const CYLINDER: i64 = 3;
    pub const LINE_STRIP: i64 = 4;
    pub const LINE_LIST: i64 = 5;
    pub const CUBE_LIST: i64 = 6;
    pub const SPHERE_LIST: i64 = 7;
    pub const POINTS: i64 = 8;
    pub const TEXT_VIEW_FACING: i64 = 9;
    pub const MESH_RESOURCE: i64 = 10;
    pub const TRIANGLE_LIST: i64 = 11;
    pub const ARROW_STRIP: i64 = 12;
    pub const DELETE: i64 = 2;
    pub const DELETE_ALL: i64 = 3;
}

/// What one marker looks like, wherever it stands.
#[derive(Debug, Clone, Default, PartialEq)]
struct Shape {
    kind: i64,
    scale: [f32; 3],
    colour: rerun::Color,
    points: Vec<[f32; 3]>,
    /// One for each point, or none.
    colours: Vec<rerun::Color>,
    text: String,
    mesh: Option<Mesh>,
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
enum Mesh {
    /// Its file, and whether it brings its own colours.
    File(String, bool),
    /// The file itself, with its name, sent along.
    Sent(String, Arc<Vec<u8>>, bool),
}

impl Shape {
    fn of(m: &Val) -> Self {
        let points = points(&m["points"]);
        let mut colours = own_colours(&m["colors"]);
        if colours.len() != points.len() {
            colours.clear();
        }
        let file = m["mesh_resource"].as_str().unwrap_or_default();
        let own = m["mesh_use_embedded_materials"].as_bool().unwrap_or(false);
        let sent = m["mesh_file"]["data"].bytes();
        let mesh = if sent.is_empty() {
            (!file.is_empty()).then(|| Mesh::File(file.to_owned(), own))
        } else {
            Some(Mesh::Sent(
                file.to_owned(),
                Arc::new(sent.into_owned()),
                own,
            ))
        };
        let c = &m["color"];
        Self {
            kind: m["type"].as_i64().unwrap_or(-1),
            scale: f32s(xyz(&m["scale"])),
            colour: colour(["r", "g", "b", "a"].map(|n| num(&c[n]))),
            points,
            colours,
            text: m["text"].as_str().unwrap_or_default().to_owned(),
            mesh,
        }
    }
}

type Quat = rerun::Quaternion;

type Points = Vec<[f32; 3]>;
type Colours = Vec<rerun::Color>;
/// Centres, half sizes, turns, colours.
type Solids = (Points, Points, Vec<Quat>, Colours);
/// Lengths, radii, centres, turns, colours.
type Rods = (Vec<f32>, Vec<f32>, Points, Vec<Quat>, Colours);
/// Origins, vectors, radii, colours.
type Arrows = (Points, Points, Vec<f32>, Colours);

/// Shapes of each sort, in the map, as the viewer takes them.
#[derive(Debug, Default, PartialEq)]
struct Batch {
    boxes: Solids,
    balls: Solids,
    rods: Rods,
    arrows: Arrows,
    lines: (Vec<Points>, Vec<f32>, Colours),
    dots: (Points, Vec<f32>, Colours),
    words: (Points, Vec<String>, Colours),
    /// Corners, three for each face, and their colours.
    faces: (Points, Colours),
    /// Meshes from files, each an entity of its own.
    meshes: Vec<Placed>,
}

/// A mesh where it stands.
#[derive(Debug, Clone, PartialEq)]
struct Placed {
    mesh: Mesh,
    at: Transform,
    scale: [f32; 3],
    tint: rerun::Color,
}

fn away(from: [f32; 3], to: [f32; 3]) -> [f32; 3] {
    [to[0] - from[0], to[1] - from[1], to[2] - from[2]]
}

impl Batch {
    fn arrow(&mut self, from: [f32; 3], to: [f32; 3], radius: f32, colour: rerun::Color) {
        self.arrows.0.push(from);
        self.arrows.1.push(away(from, to));
        self.arrows.2.push(radius);
        self.arrows.3.push(colour);
    }

    fn line(&mut self, strip: Vec<[f32; 3]>, radius: f32, colour: rerun::Color) {
        self.lines.0.push(strip);
        self.lines.1.push(radius);
        self.lines.2.push(colour);
    }

    fn block(&mut self, centre: [f32; 3], half: [f32; 3], turn: Quat, colour: rerun::Color) {
        self.boxes.0.push(centre);
        self.boxes.1.push(half);
        self.boxes.2.push(turn);
        self.boxes.3.push(colour);
    }

    fn rod(&mut self, at: &Transform, length: f32, radius: f32, colour: rerun::Color) {
        self.rods.0.push(length);
        self.rods.1.push(radius);
        self.rods.2.push(f32s(at.translation));
        self.rods.3.push(quaternion(at));
        self.rods.4.push(colour);
    }

    /// Adds a shape that stands at `at` in the map. False for a type that is none.
    fn add(&mut self, shape: &Shape, at: &Transform) -> bool {
        let moved = |p: &[f32; 3]| f32s(at.apply(p.map(f64::from)));
        let of = |n: usize| shape.colours.get(n).copied().unwrap_or(shape.colour);
        let [sx, sy, sz] = shape.scale;
        let (centre, turned) = (f32s(at.translation), quaternion(at));
        let half = shape.scale.map(|v| v / 2.0);
        match shape.kind {
            kind::ARROW => match shape.points.as_slice() {
                [from, to, ..] => self.arrow(moved(from), moved(to), sx / 2.0, shape.colour),
                // Along the pose's x axis, `scale.x` long.
                _ => self.arrow(centre, moved(&[sx, 0.0, 0.0]), sy / 2.0, shape.colour),
            },
            kind::ARROW_STRIP => {
                for (n, ends) in shape.points.windows(2).enumerate() {
                    self.arrow(moved(&ends[0]), moved(&ends[1]), sx / 2.0, of(n));
                }
            }
            kind::CUBE => self.block(centre, half, turned, shape.colour),
            kind::CUBE_LIST => {
                for (n, p) in shape.points.iter().enumerate() {
                    self.block(moved(p), half, turned, of(n));
                }
            }
            kind::SPHERE => {
                self.balls.0.push(centre);
                self.balls.1.push(half);
                self.balls.2.push(turned);
                self.balls.3.push(shape.colour);
            }
            kind::CYLINDER => self.rod(at, sz, sx.midpoint(sy) / 2.0, shape.colour),
            kind::LINE_STRIP if shape.colours.windows(2).all(|c| c[0] == c[1]) => {
                let strip = shape.points.iter().map(moved).collect();
                self.line(strip, sx / 2.0, of(0));
            }
            // A line has one colour in the viewer: each piece that has its own is a line.
            kind::LINE_STRIP => {
                for (n, ends) in shape.points.windows(2).enumerate() {
                    self.line(ends.iter().map(moved).collect(), sx / 2.0, of(n));
                }
            }
            kind::LINE_LIST => {
                for (n, ends) in shape.points.chunks_exact(2).enumerate() {
                    self.line(ends.iter().map(moved).collect(), sx / 2.0, of(2 * n));
                }
            }
            kind::SPHERE_LIST | kind::POINTS => {
                for (n, p) in shape.points.iter().enumerate() {
                    self.dots.0.push(moved(p));
                    self.dots.1.push(sx / 2.0);
                    self.dots.2.push(of(n));
                }
            }
            kind::TEXT_VIEW_FACING => {
                self.words.0.push(centre);
                self.words.1.push(shape.text.clone());
                self.words.2.push(shape.colour);
            }
            kind::TRIANGLE_LIST => {
                let whole = shape.points.len() / 3 * 3;
                for (n, p) in shape.points[..whole].iter().enumerate() {
                    self.faces.0.push(moved(&[p[0] * sx, p[1] * sy, p[2] * sz]));
                    self.faces.1.push(of(n));
                }
            }
            kind::MESH_RESOURCE => {
                let Some(mesh) = &shape.mesh else {
                    return false;
                };
                self.meshes.push(Placed {
                    mesh: mesh.clone(),
                    at: *at,
                    scale: shape.scale,
                    tint: shape.colour,
                });
            }
            _ => return false,
        }
        true
    }

    /// Sends the sorts that differ from what is on screen; returns the first mesh that could not
    /// be read.
    fn put(&self, on: &Canvas<'_>, shown: &Self, files: &mut Files) -> Option<String> {
        let solid = rerun::components::FillMode::Solid;
        let send = |differs: bool, empty: bool, child: &str, what: &dyn Fn()| {
            if differs && empty {
                on.clear(child);
            } else if differs {
                what();
            }
        };
        let of = &self.boxes;
        send(*of != shown.boxes, of.0.is_empty(), "boxes", &|| {
            let all = rerun::Boxes3D::from_centers_and_half_sizes(of.0.clone(), of.1.clone())
                .with_quaternions(of.2.clone())
                .with_fill_mode(solid)
                .with_colors(of.3.clone());
            on.put("boxes", &all);
        });
        let of = &self.balls;
        send(*of != shown.balls, of.0.is_empty(), "balls", &|| {
            let all = rerun::Ellipsoids3D::from_centers_and_half_sizes(of.0.clone(), of.1.clone())
                .with_quaternions(of.2.clone())
                .with_fill_mode(solid)
                .with_colors(of.3.clone());
            on.put("balls", &all);
        });
        let of = &self.rods;
        send(*of != shown.rods, of.0.is_empty(), "rods", &|| {
            let all = rerun::Cylinders3D::from_lengths_and_radii(of.0.clone(), of.1.clone())
                .with_centers(of.2.clone())
                .with_quaternions(of.3.clone())
                .with_fill_mode(solid)
                .with_colors(of.4.clone());
            on.put("rods", &all);
        });
        let of = &self.arrows;
        send(*of != shown.arrows, of.0.is_empty(), "arrows", &|| {
            let all = rerun::Arrows3D::from_vectors(of.1.clone())
                .with_origins(of.0.clone())
                .with_radii(of.2.clone())
                .with_colors(of.3.clone());
            on.put("arrows", &all);
        });
        let of = &self.lines;
        send(*of != shown.lines, of.0.is_empty(), "lines", &|| {
            let all = rerun::LineStrips3D::new(of.0.clone())
                .with_radii(of.1.clone())
                .with_colors(of.2.clone());
            on.put("lines", &all);
        });
        let of = &self.dots;
        send(*of != shown.dots, of.0.is_empty(), "dots", &|| {
            let all = rerun::Points3D::new(of.0.clone())
                .with_radii(of.1.clone())
                .with_colors(of.2.clone());
            on.put("dots", &all);
        });
        let of = &self.words;
        send(*of != shown.words, of.0.is_empty(), "words", &|| {
            let all = rerun::Points3D::new(of.0.clone())
                .with_radii([0.01])
                .with_labels(of.1.iter().map(String::as_str))
                .with_show_labels(true)
                .with_colors(of.2.clone());
            on.put("words", &all);
        });
        let of = &self.faces;
        send(*of != shown.faces, of.0.is_empty(), "faces", &|| {
            let all = rerun::Mesh3D::new(of.0.clone()).with_vertex_colors(of.1.clone());
            on.put("faces", &all);
        });
        let mut missing = None;
        for (n, new) in self.meshes.iter().enumerate() {
            let child = format!("meshes/{n}");
            let old = shown.meshes.get(n);
            if old.is_none_or(|old| old.mesh != new.mesh || old.tint != new.tint) {
                match files.read(&new.mesh) {
                    Some(asset) => {
                        let own = matches!(new.mesh, Mesh::File(_, true) | Mesh::Sent(_, _, true));
                        let asset = if own {
                            asset
                        } else {
                            asset.with_albedo_factor(new.tint.0)
                        };
                        on.put(&child, &asset);
                    }
                    None => missing = missing.or_else(|| Some(new.mesh.name())),
                }
            }
            if old != Some(new) {
                on.put(&child, &transform(&new.at).with_scale(new.scale));
            }
        }
        for n in self.meshes.len()..shown.meshes.len() {
            on.clear(&format!("meshes/{n}"));
        }
        missing
    }
}

impl Mesh {
    fn name(&self) -> String {
        match self {
            Self::File(name, _) | Self::Sent(name, ..) => name.clone(),
        }
    }
}

/// Mesh files, read once.
#[derive(Default)]
struct Files(HashMap<String, Option<rerun::Asset3D>>);

impl Files {
    fn read(&mut self, mesh: &Mesh) -> Option<rerun::Asset3D> {
        let (name, sent) = match mesh {
            Mesh::File(name, _) => (name, None),
            Mesh::Sent(name, data, _) => (name, Some(data)),
        };
        let kind = std::path::Path::new(name)
            .extension()
            .and_then(|e| e.to_str())
            .map(str::to_ascii_lowercase);
        let media = kind.and_then(|k| {
            Some(match k.as_str() {
                "stl" => rerun::MediaType::stl(),
                "obj" => rerun::MediaType::obj(),
                "glb" => rerun::MediaType::glb(),
                "gltf" => rerun::MediaType::gltf(),
                "dae" => rerun::MediaType::dae(),
                _ => return None,
            })
        });
        if let Some(data) = sent {
            return Some(rerun::Asset3D::from_file_contents(data.to_vec(), media));
        }
        let read = || {
            let bytes = std::fs::read(on_disk(name)?).ok()?;
            Some(rerun::Asset3D::from_file_contents(bytes, media))
        };
        self.0.entry(name.clone()).or_insert_with(read).clone()
    }
}

/// The file of a `file://` or `package://` name, the latter as ROS finds packages.
pub(crate) fn on_disk(name: &str) -> Option<std::path::PathBuf> {
    if let Some(path) = name.strip_prefix("file://") {
        return Some(path.into());
    }
    let (package, rest) = name.strip_prefix("package://")?.split_once('/')?;
    let folders = |variable: &str| -> Vec<std::path::PathBuf> {
        std::env::var_os(variable)
            .map(|v| std::env::split_paths(&v).collect())
            .unwrap_or_default()
    };
    let sources = folders("ROS_PACKAGE_PATH")
        .into_iter()
        .map(|p| p.join(package));
    let shares = folders("AMENT_PREFIX_PATH");
    let shares = shares.into_iter().map(|p| p.join("share").join(package));
    sources
        .chain(shares)
        .map(|p| p.join(rest))
        .find(|p| p.is_file())
}

/// A marker that is there now.
#[derive(Debug)]
struct Live {
    frame: String,
    pose: Transform,
    shape: Shape,
    /// When its lifetime runs out.
    ends: Option<Instant>,
    /// Moves with its frame; else it stays where that was when the marker came.
    locked: bool,
    at: Option<Transform>,
}

/// The markers a topic holds now: each message adds and deletes by increments, so every one is
/// taken, and a marker with a lifetime ends that long after it came.
struct Markers {
    look: Look,
    live: BTreeMap<(String, i64), Live>,
    shown: Batch,
    files: Files,
    /// Something came or went since the last drawing.
    changed: bool,
}

pub(crate) fn markers(look: Look) -> Box<dyn Draw> {
    Box::new(Markers {
        look,
        live: BTreeMap::new(),
        shown: Batch::default(),
        files: Files::default(),
        changed: false,
    })
}

impl Markers {
    fn take(&mut self, m: &Val, now: Instant) {
        let ns = m["ns"].as_str().unwrap_or_default();
        let id = (ns.to_owned(), m["id"].as_i64().unwrap_or(0));
        match m["action"].as_i64().unwrap_or(0) {
            // Of its own namespace when it names one, as RViz reads it.
            kind::DELETE_ALL => self.live.retain(|(n, _), _| !ns.is_empty() && n != ns),
            kind::DELETE => {
                self.live.remove(&id);
            }
            _ if !self.look.namespaces.is_empty()
                && !self.look.namespaces.iter().any(|n| n == ns) =>
            {
                return;
            }
            _ => {
                let lifetime = num(&m["lifetime"]["sec"]) + num(&m["lifetime"]["nanosec"]) * 1e-9;
                // None, zero or unreadable lasts until it is deleted.
                let ends = Duration::try_from_secs_f64(lifetime)
                    .ok()
                    .filter(|d| !d.is_zero())
                    .and_then(|d| now.checked_add(d));
                let live = Live {
                    frame: frame_of(m).to_owned(),
                    pose: pose(&m["pose"]),
                    shape: Shape::of(m),
                    ends,
                    locked: m["frame_locked"].as_bool().unwrap_or(false),
                    at: None,
                };
                self.live.insert(id, live);
            }
        }
        self.changed = true;
    }

    /// Draws what is there where its frames are now.
    fn show(&mut self, on: &Canvas<'_>) -> Done {
        let mut frames: HashMap<&str, Option<Transform>> = HashMap::new();
        let mut batch = Batch::default();
        let mut blank = Ok(());
        for live in self.live.values_mut() {
            if live.at.is_none() || live.locked {
                let frame = *frames
                    .entry(live.frame.as_str())
                    .or_insert_with(|| (on.place)(&live.frame));
                live.at = frame.map(|f| f.compose(&live.pose)).or(live.at);
            }
            let Some(at) = &live.at else {
                blank = Err(Blank::NoTransform(live.frame.clone()));
                continue;
            };
            batch.add(&live.shape, at);
        }
        if let Some(mesh) = batch.put(on, &self.shown, &mut self.files) {
            blank = blank.and(Err(Blank::Nothing(format!("`{mesh}` cannot be read here"))));
        }
        self.shown = batch;
        // One whose frame is not placed yet is tried again.
        self.changed = matches!(blank, Err(Blank::NoTransform(_)));
        blank
    }
}

impl Draw for Markers {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        let now = Instant::now();
        match &msg["markers"] {
            Val::List(all) => all.iter().for_each(|m| self.take(m, now)),
            // A topic of single markers.
            _ if msg["type"] != Val::Null => self.take(&msg, now),
            _ => {}
        }
        self.show(on)
    }

    fn tick(&mut self, on: &Canvas<'_>) {
        let now = Instant::now();
        let before = self.live.len();
        self.live.retain(|_, l| l.ends.is_none_or(|e| e > now));
        let locked = self.live.values().any(|l| l.locked);
        if self.changed || locked || self.live.len() != before {
            // What it could not place it says at the next message.
            let _ = self.show(on);
        }
    }

    fn cleared(&mut self) {
        self.shown = Batch::default();
        self.changed = true;
    }
}

/// Interactive markers: their shapes, and the handles RViz would let one drag, which this viewer
/// only shows.
struct Interactive {
    live: BTreeMap<String, (Val, Transform)>,
    server: String,
    shown: Batch,
    files: Files,
}

#[expect(clippy::needless_pass_by_value, reason = "as every drawer is made")]
pub(crate) fn interactive(look: Look) -> Box<dyn Draw> {
    let server = look.topic.trim_end_matches("/update").to_owned();
    Box::new(Interactive {
        live: BTreeMap::new(),
        server,
        shown: Batch::default(),
        files: Files::default(),
    })
}

impl Interactive {
    fn show(&mut self, on: &Canvas<'_>) -> Done {
        const MOVE_AXIS: u64 = 3;
        const ROTATE_AXIS: u64 = 5;
        let (mut batch, mut blank) = (Batch::default(), Ok(()));
        for (marker, own) in self.live.values() {
            let Some(frame) = (on.place)(frame_of(marker)) else {
                blank = Err(Blank::NoTransform(frame_of(marker).to_owned()));
                continue;
            };
            let at = frame.compose(own);
            let size = num(&marker["scale"]).max(0.05);
            for control in marker["controls"].list() {
                for m in control["markers"].list() {
                    batch.add(&Shape::of(m), &at.compose(&pose(&m["pose"])));
                }
                let mode = control["interaction_mode"].as_u64().unwrap_or(0);
                if !control["markers"].list().is_empty() || !matches!(mode, MOVE_AXIS | ROTATE_AXIS)
                {
                    continue;
                }
                let handle = at.compose(&Transform {
                    translation: [0.0; 3],
                    rotation: turn(&control["orientation"]),
                });
                // Coloured by the axis it moves along or turns about, as RViz does.
                let axis = Transform {
                    translation: [0.0; 3],
                    rotation: turn(&control["orientation"]),
                };
                let [r, g, b] = axis.apply([1.0, 0.0, 0.0]).map(f64::abs);
                let tint = colour([r, g, b, 0.9]);
                let thin = f32s([size * 0.03])[0];
                if mode == MOVE_AXIS {
                    for way in [-1.0, 1.0] {
                        let from = f32s(handle.apply([way * 0.35 * size, 0.0, 0.0]));
                        let to = f32s(handle.apply([way * 0.6 * size, 0.0, 0.0]));
                        batch.arrow(from, to, thin, tint);
                    }
                } else {
                    batch.line(ring(&handle, 0.5 * size), thin, tint);
                }
            }
        }
        batch.put(on, &self.shown, &mut self.files);
        self.shown = batch;
        blank
    }
}

/// A circle around the pose's x axis.
fn ring(at: &Transform, radius: f64) -> Vec<[f32; 3]> {
    (0u8..=48)
        .map(|i| {
            let a = f64::from(i) * std::f64::consts::TAU / 48.0;
            f32s(at.apply([0.0, radius * a.cos(), radius * a.sin()]))
        })
        .collect()
}

impl Draw for Interactive {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        for m in msg["markers"].list() {
            let name = m["name"].as_str().unwrap_or_default().to_owned();
            self.live.insert(name, (m.clone(), pose(&m["pose"])));
        }
        for p in msg["poses"].list() {
            if let Some((_, at)) = p["name"].as_str().and_then(|n| self.live.get_mut(n)) {
                *at = pose(&p["pose"]);
            }
        }
        for name in msg["erases"].list().iter().filter_map(Val::as_str) {
            self.live.remove(name);
        }
        self.show(on)
    }

    fn cleared(&mut self) {
        self.shown = Batch::default();
    }

    fn asks(&self) -> Option<(String, &'static str)> {
        let service = format!("{}/get_interactive_markers", self.server);
        Some((service, "visualization_msgs/srv/GetInteractiveMarkers"))
    }
}

/// One object of a planning scene.
struct Object {
    frame: String,
    pose: Transform,
    solids: Vec<(Shape, Transform)>,
}

/// MoveIt's planning scene: the obstacles the arms plan around and what the robot holds, taken
/// from whole scenes and from the changes to them.
pub(crate) struct Scene {
    objects: BTreeMap<String, Object>,
    /// The ones on a link of the robot, which move with it.
    held: BTreeSet<String>,
    colours: BTreeMap<String, rerun::Color>,
    shown: Batch,
    files: Files,
}

pub(crate) fn scene(_look: Look) -> Box<dyn Draw> {
    Box::new(Scene::new())
}

impl Scene {
    pub(crate) fn new() -> Self {
        Self {
            objects: BTreeMap::new(),
            held: BTreeSet::new(),
            colours: BTreeMap::new(),
            shown: Batch::default(),
            files: Files::default(),
        }
    }

    /// Takes a `moveit_msgs/CollisionObject`: added, taken away, or moved.
    fn take(&mut self, o: &Val, held: bool) {
        const REMOVE: u64 = 1;
        const APPEND: u64 = 2;
        const MOVE: u64 = 3;
        let Some(id) = o["id"].as_str() else {
            return;
        };
        match o["operation"].as_u64().unwrap_or(0) {
            // Without a name, all of them.
            REMOVE if id.is_empty() => self.objects.clear(),
            REMOVE => {
                self.objects.remove(id);
                self.held.remove(id);
            }
            MOVE => {
                if let Some(known) = self.objects.get_mut(id) {
                    frame_of(o).clone_into(&mut known.frame);
                    known.pose = pose(&o["pose"]);
                }
            }
            action => {
                let new = Object {
                    frame: frame_of(o).to_owned(),
                    pose: pose(&o["pose"]),
                    solids: solids(o),
                };
                let known = self.objects.get_mut(id).filter(|_| action == APPEND);
                if let Some(known) = known {
                    known.solids.extend(new.solids);
                } else {
                    self.objects.insert(id.to_owned(), new);
                }
                if held {
                    self.held.insert(id.to_owned());
                } else {
                    self.held.remove(id);
                }
            }
        }
    }

    /// Takes a `moveit_msgs/PlanningScene`, `whole` or what changed in it.
    pub(crate) fn update(&mut self, scene: &Val, whole: bool) {
        if whole {
            self.objects.clear();
            self.held.clear();
        }
        for c in scene["object_colors"].list() {
            if let Some(id) = c["id"].as_str() {
                let of = colour(["r", "g", "b", "a"].map(|n| num(&c["color"][n])));
                self.colours.insert(id.to_owned(), of);
            }
        }
        for o in scene["world"]["collision_objects"].list() {
            self.take(o, false);
        }
        for o in scene["robot_state"]["attached_collision_objects"].list() {
            self.take(&o["object"], true);
        }
    }

    /// Draws every object where its frame is.
    ///
    /// # Errors
    ///
    /// A frame TF does not know: its objects are left out.
    pub(crate) fn show(&mut self, on: &Canvas<'_>) -> Done {
        // What the arms avoid in violet, what the robot holds in the colour of holding.
        let obstacle = rerun::Color::from_unmultiplied_rgba(153, 122, 255, 102);
        let carried = rerun::Color::from_unmultiplied_rgba(255, 170, 60, 150);
        let (mut batch, mut blank) = (Batch::default(), Ok(()));
        for (id, object) in &self.objects {
            let Some(frame) = (on.place)(&object.frame) else {
                blank = Err(Blank::NoTransform(object.frame.clone()));
                continue;
            };
            let at = frame.compose(&object.pose);
            let held = self.held.contains(id);
            let tint = self.colours.get(id).copied();
            let tint = tint.unwrap_or(if held { carried } else { obstacle });
            for (shape, place) in &object.solids {
                let shape = Shape {
                    colour: tint,
                    ..shape.clone()
                };
                batch.add(&shape, &at.compose(place));
            }
        }
        batch.put(on, &self.shown, &mut self.files);
        self.shown = batch;
        blank
    }
}

/// An object's boxes, spheres, cylinders, cones and meshes, each as a marker's shape at its pose.
fn solids(o: &Val) -> Vec<(Shape, Transform)> {
    let mut all = Vec::new();
    let places = o["primitive_poses"].entries();
    for (p, place) in o["primitives"].entries().iter().zip(places.iter()) {
        let size = f32s([0, 1, 2].map(|k| {
            let sizes = p["dimensions"].floats();
            sizes.get(k).copied().unwrap_or(0.0)
        }));
        // A solid primitive's first three numbers are a marker's for the same shape; a cone, 4,
        // reads as the cylinder around it.
        let (kind, scale) = match p["type"].as_i64() {
            Some(kind::CUBE) => (kind::CUBE, size),
            Some(kind::SPHERE) => (kind::SPHERE, [2.0 * size[0]; 3]),
            Some(kind::CYLINDER | 4) => (kind::CYLINDER, [2.0 * size[1], 2.0 * size[1], size[0]]),
            _ => continue,
        };
        let shape = Shape {
            kind,
            scale,
            ..Shape::default()
        };
        all.push((shape, pose(place)));
    }
    let places = o["mesh_poses"].entries();
    for (m, place) in o["meshes"].list().iter().zip(places.iter()) {
        let corners = points(&m["vertices"]);
        let faces = m["triangles"].list().iter();
        let at = faces.flat_map(|t| t["vertex_indices"].floats().into_owned());
        let points = at.filter_map(|i| {
            #[expect(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "an index"
            )]
            let i = i as usize;
            corners.get(i).copied()
        });
        let shape = Shape {
            kind: kind::TRIANGLE_LIST,
            scale: [1.0; 3],
            points: points.collect(),
            ..Shape::default()
        };
        all.push((shape, pose(place)));
    }
    all
}

impl Draw for Scene {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        if msg["world"] == Val::Null {
            self.take(&msg, false);
        } else {
            let whole = !msg["is_diff"].as_bool().unwrap_or(false);
            self.update(&msg, whole);
        }
        self.show(on)
    }

    fn tick(&mut self, on: &Canvas<'_>) {
        if !self.held.is_empty() {
            let _ = self.show(on);
        }
    }

    fn cleared(&mut self) {
        self.shown = Batch::default();
    }
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    use super::*;

    fn stream() -> rerun::RecordingStream {
        rerun::RecordingStreamBuilder::new("test")
            .buffered()
            .unwrap()
    }

    fn canvas<'a>(
        rec: &'a rerun::RecordingStream,
        place: &'a dyn Fn(&str) -> Option<Transform>,
    ) -> Canvas<'a> {
        Canvas {
            rec,
            path: "world/layers/m",
            place,
            keeps: true,
            placed: std::cell::RefCell::new(None),
        }
    }

    fn marker(ns: &str, id: i64, kind: i64) -> Value {
        json!({"header": {"frame_id": "map"}, "ns": ns, "id": id, "type": kind, "action": 0,
            "pose": {"position": {"x": 1.0, "y": 2.0, "z": 0.0}, "orientation": {"w": 1.0}},
            "scale": {"x": 0.3, "y": 0.3, "z": 0.04}, "color": {"r": 1.0, "g": 0.5, "b": 0.0, "a": 1.0},
            "points": [{"x": 0.0, "y": 0.0, "z": 0.0}, {"x": 1.0, "y": 0.0, "z": 0.0}],
            "colors": [], "text": "a"})
    }

    fn all(namespaces: &[&str]) -> Markers {
        Markers {
            look: Look {
                namespaces: namespaces.iter().map(|n| (*n).to_owned()).collect(),
                ..Look::default()
            },
            live: BTreeMap::new(),
            shown: Batch::default(),
            files: Files::default(),
            changed: false,
        }
    }

    #[test]
    fn markers_are_kept_by_namespace_and_cleared_by_deleteall() {
        let rec = stream();
        let here = |_: &str| Some(Transform::IDENTITY);
        let on = canvas(&rec, &here);
        let mut m = all(&["viewpoint", "names"]);
        let msg = json!({"markers": [marker("viewpoint", 0, kind::CYLINDER),
            marker("room_areas", 1, kind::CUBE_LIST), marker("names", 2, kind::TEXT_VIEW_FACING)]});
        assert_eq!(m.draw(&on, Val::from(&msg)), Ok(()));
        assert_eq!((m.shown.rods.0.len(), m.shown.words.0.len()), (1, 1));
        assert!(
            m.shown.boxes.0.is_empty(),
            "a namespace that was not asked for"
        );
        let again = json!({"markers": [{"action": 3}, marker("viewpoint", 5, kind::SPHERE)]});
        assert_eq!(m.draw(&on, Val::from(&again)), Ok(()));
        assert!(m.shown.rods.0.is_empty() && m.shown.balls.0.len() == 1);
    }

    #[test]
    fn a_marker_in_an_unknown_frame_waits_and_one_that_came_stays() {
        let rec = stream();
        let known = std::cell::Cell::new(false);
        let place = |_: &str| known.get().then_some(Transform::IDENTITY);
        let mut m = all(&[]);
        let msg = json!({"markers": [marker("a", 1, kind::CUBE)]});
        let on = canvas(&rec, &place);
        assert!(matches!(
            m.draw(&on, Val::from(&msg)),
            Err(Blank::NoTransform(_))
        ));
        known.set(true);
        m.tick(&on);
        assert_eq!(
            m.shown.boxes.0,
            [[1.0, 2.0, 0.0]],
            "drawn once its frame is known"
        );
        known.set(false);
        m.tick(&on);
        assert_eq!(m.shown.boxes.0.len(), 1);
    }

    #[test]
    fn markers_sent_apart_are_all_kept_and_a_lifetime_ends_one() {
        let rec = stream();
        let here = |_: &str| Some(Transform::IDENTITY);
        let on = canvas(&rec, &here);
        let mut m = all(&[]);
        let mut short = marker("", 2, kind::SPHERE);
        short["lifetime"] = json!({"sec": 0, "nanosec": 1_000_000});
        for one in [marker("", 1, kind::SPHERE), short] {
            assert_eq!(
                m.draw(&on, Val::from(&one)),
                Ok(()),
                "a topic of single markers"
            );
        }
        assert_eq!(m.live.len(), 2);
        std::thread::sleep(Duration::from_millis(3));
        m.tick(&on);
        assert_eq!(m.shown.balls.0.len(), 1, "the one without a lifetime lasts");
    }

    #[test]
    fn every_type_of_marker_has_its_shape() {
        let mut batch = Batch::default();
        let at = Transform::IDENTITY;
        for k in 0..=12 {
            let mut m = marker("", 0, k);
            m["points"] = json!([{"x": 0.0, "y": 0.0, "z": 0.0}, {"x": 1.0, "y": 0.0, "z": 0.0},
                {"x": 0.0, "y": 1.0, "z": 0.0}, {"x": 1.0, "y": 1.0, "z": 0.0}]);
            m["mesh_resource"] = json!("package://nowhere/mug.stl");
            assert!(batch.add(&Shape::of(&Val::from(&m)), &at), "type {k}");
        }
        assert!(!batch.add(&Shape::of(&Val::from(&marker("", 0, 40))), &at));
        assert_eq!(batch.boxes.0.len(), 5, "a cube and a list of four");
        assert_eq!(batch.lines.0.len(), 3, "a strip and a list of two");
        assert_eq!(batch.arrows.0.len(), 4, "an arrow and a strip of three");
        assert_eq!(batch.dots.0.len(), 8);
        assert_eq!(batch.faces.0.len(), 3, "a face needs three corners");
        assert_eq!(batch.meshes.len(), 1);
    }

    #[test]
    fn a_strip_with_colours_along_it_is_drawn_piece_by_piece() {
        let mut m = marker("", 0, kind::LINE_STRIP);
        m["colors"] = json!([{"r": 1.0, "g": 0.0, "b": 0.0, "a": 1.0}, {"r": 0.0, "g": 1.0, "b": 0.0, "a": 1.0}]);
        let mut batch = Batch::default();
        batch.add(&Shape::of(&Val::from(&m)), &Transform::IDENTITY);
        assert_eq!(batch.lines.2, [rerun::Color::from_rgb(255, 0, 0)]);
    }

    #[test]
    fn a_planning_scene_adds_moves_holds_and_removes() {
        let rec = stream();
        let here = |_: &str| Some(Transform::IDENTITY);
        let on = canvas(&rec, &here);
        let cube = json!({"type": 1, "dimensions": [0.3, 0.2, 0.1]});
        let object = |id: &str, x: f64, operation: u64| {
            json!({"header": {"frame_id": "map"}, "id": id, "operation": operation,
                "pose": {"position": {"x": x, "y": 0.0, "z": 0.0}},
                "primitives": [cube], "primitive_poses": [{"position": {"x": 0.0, "y": 0.0, "z": 0.8}}]})
        };
        let mut scene = Scene::new();
        let whole =
            json!({"is_diff": false, "world": {"collision_objects": [object("Box 1", 1.0, 0)]}});
        assert_eq!(scene.draw(&on, Val::from(&whole)), Ok(()));
        assert_eq!(scene.shown.boxes.0, [[1.0, 0.0, 0.8]]);
        assert_eq!(scene.shown.boxes.1, [[0.15, 0.1, 0.05]]);
        let moved = json!({"is_diff": true, "world": {"collision_objects": [object("Box 1", 2.0, 3)]},
            "robot_state": {"attached_collision_objects": [{"object": object("Mug", 0.0, 0)}]}});
        assert_eq!(scene.draw(&on, Val::from(&moved)), Ok(()));
        assert_eq!(scene.shown.boxes.0.len(), 2);
        assert_ne!(
            scene.shown.boxes.3[0], scene.shown.boxes.3[1],
            "what is held stands out"
        );
        let gone =
            json!({"is_diff": true, "world": {"collision_objects": [object("Box 1", 0.0, 1)]}});
        assert_eq!(scene.draw(&on, Val::from(&gone)), Ok(()));
        assert_eq!(scene.shown.boxes.0.len(), 1);
    }

    #[test]
    fn a_control_without_shapes_gets_its_handle() {
        let rec = stream();
        let here = |_: &str| Some(Transform::IDENTITY);
        let on = canvas(&rec, &here);
        let mut drawer = Interactive {
            live: BTreeMap::new(),
            server: "/goal".to_owned(),
            shown: Batch::default(),
            files: Files::default(),
        };
        let control =
            |mode: u64| json!({"orientation": {"w": 1.0}, "interaction_mode": mode, "markers": []});
        let msg = json!({"markers": [{"header": {"frame_id": "map"}, "name": "a", "scale": 1.0,
            "pose": {}, "controls": [control(3), control(5), control(2)]}]});
        assert_eq!(drawer.draw(&on, Val::from(&msg)), Ok(()));
        assert_eq!(
            (drawer.shown.arrows.0.len(), drawer.shown.lines.0.len()),
            (2, 1)
        );
        let erased = json!({"erases": ["a"]});
        assert_eq!(drawer.draw(&on, Val::from(&erased)), Ok(()));
        assert!(drawer.shown.arrows.0.is_empty());
        assert_eq!(drawer.asks().unwrap().0, "/goal/get_interactive_markers");
    }
}
