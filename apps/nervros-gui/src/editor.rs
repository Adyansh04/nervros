//! The world editor, native: canopy's saved world on its floor plan, where the operator picks,
//! moves, resizes, turns, splits, merges and adds objects and types rooms, as on canopy's own
//! editor page. Every change goes through the editor's HTTP API, so the agent's edits and the
//! operator's are one history, and each shows in the other within a poll.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use nervros_core::editor::EditorClient;
use nervros_ros::{RobotPort, lock};
use rerun::external::egui::{self, Pos2, Rect, Vec2};
use serde_json::Value;

mod canvas;
mod geometry;
mod panel;
mod world;

use geometry::Shape2;
use world::{MapMeta, World, floor_plan};

/// How often the world is read again, for edits made elsewhere (the agent, the web page).
const POLL: Duration = Duration::from_secs(2);
/// How long a crop that could not be fetched waits before it is asked for again.
const CROP_RETRY: Duration = Duration::from_secs(10);
const HANDLE_PX: f32 = 7.0;
const ROTATE_PX: f32 = 26.0;
/// The longest outline a pinned box is drawn dashed along, in pixels.
const MAX_DASHED_PX: f32 = 20_000.0;

/// A box's smallest side, in metres, as the web page keeps it.
const MIN_SIDE_M: f64 = 0.05;
/// The least of the map around a small thing to review, m across.
const AROUND_M: f64 = 4.0;

/// What is selected.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Picked {
    Object(u64),
    Room(String),
}

/// What the next gesture on the map means.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    Browse,
    Add,
    Split,
    Merge,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Grip {
    Move,
    Rotate,
    Corner(usize),
}

#[derive(Debug, Clone, Copy)]
enum Drag {
    Pan {
        from: Pos2,
        offset: Vec2,
    },
    Draw {
        start: [f64; 2],
        yaw: f64,
    },
    Box {
        grip: Grip,
        from: [f64; 2],
        at: Pos2,
        origin: Shape2,
        moved: bool,
    },
}

/// Where the map frame is on screen: its origin at `offset`, `scale` screen points per metre. A
/// map that grows as the robot explores stays where it is.
#[derive(Debug, Clone, Copy, PartialEq)]
struct View {
    scale: f32,
    offset: Vec2,
}

impl Default for View {
    fn default() -> Self {
        Self {
            scale: 20.0,
            offset: Vec2::ZERO,
        }
    }
}

impl View {
    /// The part of the map between the corners `[left, top]` and `[right, bottom]` in the middle of
    /// `rect`; none for a canvas not laid out yet, which has no size.
    fn over([[left, top], [right, bottom]]: [[f64; 2]; 2], rect: Rect) -> Option<Self> {
        #[expect(clippy::cast_possible_truncation, reason = "screen coordinates")]
        let (w, h) = ((right - left) as f32, (top - bottom) as f32);
        let scale = (rect.width() / w).min(rect.height() / h) * 0.95;
        if !(scale.is_finite() && scale > 0.0) {
            return None;
        }
        let mut view = Self {
            scale,
            offset: Vec2::ZERO,
        };
        let middle = [f64::midpoint(left, right), f64::midpoint(top, bottom)];
        view.offset = rect.center() - view.to_screen(middle);
        Some(view)
    }

    /// What lies between `points`, with a little of what is around it, in the middle of `rect`.
    fn around(points: &[[f64; 2]], rect: Rect) -> Option<Self> {
        let side = |axis: usize| {
            let along = || points.iter().map(|p| p[axis]);
            let (low, high) = (along().reduce(f64::min)?, along().reduce(f64::max)?);
            let half = ((high - low) * 0.75).max(AROUND_M / 2.0);
            let middle = f64::midpoint(low, high);
            Some([middle - half, middle + half])
        };
        let ([left, right], [bottom, top]) = (side(0)?, side(1)?);
        Self::over([[left, top], [right, bottom]], rect)
    }

    fn to_screen(self, [x, y]: [f64; 2]) -> Pos2 {
        #[expect(clippy::cast_possible_truncation, reason = "screen coordinates")]
        let (x, y) = (x as f32, y as f32);
        Pos2::new(x, -y) * self.scale + self.offset
    }

    fn to_world(self, p: Pos2) -> [f64; 2] {
        let at = (p - self.offset).to_vec2() / self.scale;
        [f64::from(at.x), f64::from(-at.y)]
    }
}

/// An object's crop, as far as it has been fetched.
enum Crop {
    Fetching,
    Failed(Instant),
    Got(Arc<egui::ColorImage>),
}

/// What the requests running on the runtime hand back.
#[derive(Default)]
struct Shared {
    /// Shared with each frame that draws it: it changes every few seconds, frames come far more
    /// often.
    world: Option<Arc<World>>,
    /// A floor plan just fetched, and the map it is of.
    plan: Option<(MapMeta, egui::ColorImage)>,
    /// Each object's crop, with how many times it had been seen when it was asked for.
    crops: HashMap<u64, (u64, Crop)>,
    status: Option<(String, bool)>,
    busy: bool,
    select: Option<Picked>,
    reachable: Option<bool>,
    /// Requests sent so far: an answer to an older one than the newest brings an older world.
    sent: u64,
}

impl Shared {
    /// Takes a world the editor sent; one this window cannot read keeps the last and says why,
    /// rather than leaving an empty canvas that waits for ever.
    fn take(&mut self, world: Value) -> Result<(), String> {
        self.world = Some(read(world)?);
        Ok(())
    }
}

fn read(world: Value) -> Result<Arc<World>, String> {
    serde_json::from_value(world)
        .map(Arc::new)
        .map_err(|e| format!("the editor sent a world this window cannot read: {e}"))
}

/// The form fields of the selection card.
#[derive(Default)]
struct Form {
    label: String,
    name: String,
    kind: String,
    low: f64,
    high: f64,
    /// Whose fields these are, so a new selection fills them afresh.
    of: Option<Picked>,
}

/// A request to the editor.
enum Call {
    Edit(Value, String),
    Command(&'static str, &'static str),
    Save,
}

/// The editor's state in the app.
pub(crate) struct WorldEditor {
    client: Arc<EditorClient>,
    /// For the world model's reload after a save.
    robot: Arc<dyn RobotPort>,
    runtime: tokio::runtime::Handle,
    shared: Arc<Mutex<Shared>>,
    /// The floor plan, and the map it is of: a world with another map brings another.
    plan: Option<(MapMeta, egui::TextureHandle)>,
    crops: HashMap<u64, (u64, egui::TextureHandle)>,
    view: Option<View>,
    /// The folder of the world the view was fitted to.
    fitted: String,
    selected: Option<Picked>,
    mode: Mode,
    drag: Option<Drag>,
    preview: Option<(u64, Shape2)>,
    drawn: Option<Shape2>,
    merge_with: Option<u64>,
    confirm_delete: bool,
    /// Reload was clicked with edits not saved: it asks before dropping them.
    confirm_reload: bool,
    confirm_phantoms: bool,
    form: Form,
    last_poll: Option<Instant>,
    /// Where the canvas was last drawn, for centring on a thing picked from the dock.
    canvas: Rect,
}

impl WorldEditor {
    /// An editor for the world model behind `client`, its calls run on `runtime`.
    pub(crate) fn new(
        client: Arc<EditorClient>,
        robot: Arc<dyn RobotPort>,
        runtime: tokio::runtime::Handle,
    ) -> Self {
        Self {
            client,
            robot,
            runtime,
            shared: Arc::default(),
            plan: None,
            crops: HashMap::new(),
            view: None,
            fitted: String::new(),
            selected: None,
            mode: Mode::Browse,
            drag: None,
            preview: None,
            drawn: None,
            merge_with: None,
            confirm_delete: false,
            confirm_reload: false,
            confirm_phantoms: false,
            form: Form::default(),
            last_poll: None,
            canvas: Rect::NOTHING,
        }
    }

    /// A world already in hand, as a test shows one.
    #[cfg(test)]
    pub(crate) fn show_world(&mut self, world: &Value, map: egui::ColorImage) {
        let world = read(world.clone()).unwrap();
        let mut shared = lock(&self.shared);
        shared.plan = Some((world.map.clone(), map));
        shared.world = Some(world);
        shared.reachable = Some(true);
    }

    /// Selects what a click in the viewer would.
    #[cfg(test)]
    pub(crate) fn select(&mut self, picked: Picked) {
        self.selected = Some(picked);
        self.last_poll = Some(Instant::now());
    }

    fn world(&self) -> Option<Arc<World>> {
        lock(&self.shared).world.clone()
    }

    /// Reads the world, and the floor plan when it is another, unless a request is running.
    fn poll(&mut self, ctx: &egui::Context) {
        let due = self.last_poll.is_none_or(|t| t.elapsed() >= POLL);
        if !due || self.drag.is_some() || lock(&self.shared).busy {
            return;
        }
        self.last_poll = Some(Instant::now());
        let (client, shared, ctx) = (
            Arc::clone(&self.client),
            Arc::clone(&self.shared),
            ctx.clone(),
        );
        let held = self.plan.as_ref().map(|(of, _)| of.clone());
        let asked = lock(&self.shared).sent;
        // Detached: it ends with its requests, which the client bounds.
        self.runtime.spawn(async move {
            let world = client.world().await.map(read);
            let mut plan = None;
            if let Ok(Ok(w)) = &world
                && held.as_ref() != Some(&w.map)
                && let Ok(png) = client.map_png().await
            {
                plan = floor_plan(&png).map(|image| (w.map.clone(), image));
            }
            let mut s = lock(&shared);
            s.reachable = Some(world.is_ok());
            match world {
                // An edit sent since brings a newer world than this read.
                Ok(_) if s.sent != asked => {}
                Ok(Ok(w)) => s.world = Some(w),
                Ok(Err(why)) => s.status = Some((why, true)),
                Err(e) => s.status = Some((e.to_string(), true)),
            }
            if plan.is_some() {
                s.plan = plan;
            }
            drop(s);
            ctx.request_repaint();
        });
    }

    fn call(&self, ctx: &egui::Context, call: Call) {
        let (client, robot, shared, ctx) = (
            Arc::clone(&self.client),
            Arc::clone(&self.robot),
            Arc::clone(&self.shared),
            ctx.clone(),
        );
        let mine = {
            let mut s = lock(&self.shared);
            s.busy = true;
            s.sent += 1;
            s.sent
        };
        // A newer request owns the flag; this one clears it only while it is the newest.
        let done = crate::Reset::new(
            Arc::clone(&self.shared),
            move |s: &mut Shared| {
                if s.sent == mine {
                    s.busy = false;
                }
            },
            ctx.clone(),
        );
        // Detached: it ends with its requests, which the client bounds.
        self.runtime.spawn(async move {
            let _done = done;
            let answer = match call {
                Call::Edit(op, message) => client.edit(&op).await.map(|e| {
                    let select = e.created.first().map(|id| Picked::Object(*id));
                    (message, e.world, select, false)
                }),
                Call::Command(name, message) => client.command(name).await.map(|(said, w)| {
                    (
                        if said.is_empty() {
                            message.to_owned()
                        } else {
                            said
                        },
                        w,
                        None,
                        false,
                    )
                }),
                Call::Save => {
                    client
                        .save_and_reload(robot.as_ref())
                        .await
                        .map(|(said, w, read)| {
                            match read {
                                None => (said, w, None, false),
                                Some(Ok(())) => {
                                    (format!("{said}; the world model read them"), w, None, false)
                                }
                                // Saved, but the world model still works from the old world.
                                Some(Err(why)) => (format!("{said}, but {why}"), w, None, true),
                            }
                        })
                }
            };
            let mut s = lock(&shared);
            // Only the newest request's answer sets the world: two edits can end out of order.
            let newest = s.sent == mine;
            if newest {
                s.busy = false;
            }
            match answer {
                Ok((message, world, select, trouble)) if newest => match s.take(world) {
                    Ok(()) => {
                        s.status = Some((message, trouble));
                        s.select = select;
                    }
                    Err(why) => s.status = Some((format!("{message}, but {why}"), true)),
                },
                // An older answer's world is stale, but its trouble, as a save the world model
                // did not take, still stands.
                Ok((message, _, _, true)) => s.status = Some((message, true)),
                Ok(_) => {}
                Err(e) => s.status = Some((e.to_string(), true)),
            }
            drop(s);
            ctx.request_repaint();
        });
    }

    fn edit(&self, ctx: &egui::Context, op: Value, message: String) {
        self.call(ctx, Call::Edit(op, message));
    }

    /// The camera's view of an object, fetched again once the object has been `seen` again; a
    /// failed fetch is tried again after [`CROP_RETRY`]. The last one shows meanwhile.
    fn crop(&mut self, ctx: &egui::Context, id: u64, seen: u64) -> Option<egui::TextureHandle> {
        if let Some((at, t)) = self.crops.get(&id)
            && *at == seen
        {
            return Some(t.clone());
        }
        let (got, fetch) = match lock(&self.shared).crops.get(&id) {
            Some((at, Crop::Got(pixels))) if *at == seen => (Some(Arc::clone(pixels)), false),
            Some((at, Crop::Fetching)) if *at == seen => (None, false),
            Some((at, Crop::Failed(when))) if *at == seen => (None, when.elapsed() >= CROP_RETRY),
            _ => (None, true),
        };
        if let Some(pixels) = got {
            let texture =
                ctx.load_texture(format!("crop-{id}"), pixels, egui::TextureOptions::LINEAR);
            self.crops.insert(id, (seen, texture.clone()));
            return Some(texture);
        }
        if fetch {
            lock(&self.shared).crops.insert(id, (seen, Crop::Fetching));
            let (client, shared, ctx) = (
                Arc::clone(&self.client),
                Arc::clone(&self.shared),
                ctx.clone(),
            );
            // Detached: it ends with its request, which the client bounds.
            self.runtime.spawn(async move {
                let image = client
                    .crop(id)
                    .await
                    .ok()
                    .flatten()
                    .and_then(|b| crate::chat::decode(&b));
                let crop =
                    image.map_or_else(|| Crop::Failed(Instant::now()), |i| Crop::Got(Arc::new(i)));
                lock(&shared).crops.insert(id, (seen, crop));
                ctx.request_repaint();
            });
        }
        self.crops.get(&id).map(|(_, t)| t.clone())
    }
}

#[cfg(test)]
mod tests {
    use rerun::external::egui::Color32;
    use serde_json::json;

    use super::geometry::wall_yaw;
    use super::world::Object;
    use super::*;
    use nervros_core::builtins::inside;

    #[test]
    fn a_box_knows_its_corners_and_what_it_holds() {
        let shape = Shape2 {
            centre: [1.0, 2.0],
            size: [2.0, 1.0],
            yaw: std::f64::consts::FRAC_PI_2,
        };
        let corners = shape.corners();
        // Turned a quarter: its length runs along y.
        assert!(
            (corners[0][0] - 0.5).abs() < 1e-9 && (corners[0][1] - 3.0).abs() < 1e-9,
            "{corners:?}"
        );
        assert!(shape.contains([1.0, 2.9]));
        assert!(!shape.contains([1.9, 2.0]));
        let back = shape.to_box(shape.to_map([0.3, -0.2]));
        assert!((back[0] - 0.3).abs() < 1e-9 && (back[1] + 0.2).abs() < 1e-9);
    }

    /// A 10 x 6 m floor plan at 5 cm: walls round the edge and between the two rooms.
    fn plan() -> egui::ColorImage {
        let (w, h) = (200_usize, 120_usize);
        let pixels = (0..w * h)
            .map(|i| {
                let (x, y) = (i % w, i / w);
                let wall = x < 3
                    || y < 3
                    || x >= w - 3
                    || y >= h - 3
                    || (x == 100 && !(50..70).contains(&y));
                if wall {
                    Color32::from_rgb(190, 195, 205)
                } else {
                    Color32::from_rgb(44, 47, 55)
                }
            })
            .collect();
        egui::ColorImage::new([w, h], pixels)
    }

    fn fixture() -> Value {
        json!({
            "map": {"resolution": 0.05, "origin": [0.0, 0.0], "width": 200, "height": 120},
            "rooms": [
                {"id": "R1", "type": "kitchen", "name": "", "outline": [[0.1, 0.1], [5.0, 0.1], [5.0, 5.9], [0.1, 5.9]]},
                {"id": "R2", "type": "", "name": "room B", "outline": [[5.0, 0.1], [9.9, 0.1], [9.9, 5.9], [5.0, 5.9]]}
            ],
            "objects": [
                {"id": 1, "label": "table", "centre": [2.0, 3.0], "size": [1.2, 0.8], "yaw": 0.0, "shown": true, "checked": true, "state": "active", "votes": {"table": 3.2}, "observations": 9, "z_max": 0.75},
                {"id": 2, "label": "chair", "centre": [3.2, 2.0], "size": [0.5, 0.5], "yaw": 0.3, "shown": true, "state": "active",
                 "votes": {"chair": 1.2, "stool": 1.0}, "observations": 3, "weight": 2.2, "caption": "a wooden chair", "z_max": 0.9, "voxels": 41},
                {"id": 3, "label": "sofa", "centre": [7.5, 3.0], "size": [2.0, 0.9], "yaw": 0.0, "shown": true, "state": "active", "box_pinned": true},
                {"id": 4, "label": "box", "centre": [8.5, 1.0], "size": [0.4, 0.4], "yaw": 0.0, "shown": false, "state": "removed", "removed_by": "no depth behind it"}
            ],
            "suggestions": [
                {"kind": "object", "id": 2, "reasons": ["split vote: chair 1.2, stool 1.0"], "phantom": false},
                {"kind": "room", "id": "R2", "reasons": ["no room type yet"], "phantom": false}
            ],
            "labels": ["chair", "sofa", "stool", "table"],
            "room_types": ["bedroom", "kitchen", "living room"],
            "can_undo": true, "can_redo": false, "unsaved": 2
        })
    }

    #[test]
    fn snapshot_editor() {
        let runtime = tokio::runtime::Runtime::new().unwrap();
        let config: nervros_core::profile::EditorConfig =
            serde_json::from_value(json!({"url": "http://127.0.0.1:9"})).unwrap();
        let client = Arc::new(EditorClient::new(&config).unwrap());
        let robot = Arc::new(nervros_ros::fake::FakeRobot::new());
        let mut editor = WorldEditor::new(client, robot, runtime.handle().clone());
        editor.show_world(&fixture(), plan());
        editor.select(Picked::Object(2));
        let mut harness = crate::testkit::harness(egui::vec2(1100.0, 560.0), move |ui| {
            egui::Panel::right("editor_panel")
                .exact_size(340.0)
                .frame(
                    egui::Frame::new()
                        .fill(crate::theme::pan())
                        .inner_margin(12),
                )
                .show(ui, |ui| editor.panel(ui));
            egui::CentralPanel::no_frame().show(ui, |ui| editor.canvas(ui));
        });
        harness.run_steps(4);
        crate::testkit::compare(
            &mut harness,
            "editor",
            &egui_kittest::SnapshotOptions::new(),
        );
    }

    #[test]
    fn a_map_that_grows_stays_where_it_is_on_screen() {
        let rect = Rect::from_min_size(Pos2::new(10.0, 20.0), Vec2::new(800.0, 600.0));
        let map: MapMeta = serde_json::from_value(fixture()["map"].clone()).unwrap();
        let view = View::over(map.corners(), rect).unwrap();
        // 10 m by 6 m, fitted to 95 % of the 800 points across.
        assert!((view.scale - 76.0).abs() < 1e-3);
        assert!(view.to_screen([5.0, 3.0]).distance(rect.center()) < 1e-2);
        let [x, y] = view.to_world(view.to_screen([1.25, 4.5]));
        assert!((x - 1.25).abs() < 1e-4 && (y - 4.5).abs() < 1e-4);
        assert!(view.to_screen([5.0, 4.0]).y < view.to_screen([5.0, 3.0]).y);
        // A map grown by 2 m to the left and 1 m down has its other two edges where they were.
        let mut larger = map.clone();
        larger.origin = [-2.0, -1.0];
        (larger.width, larger.height) = (240, 140);
        assert_eq!(larger.corners(), [[-2.0, 6.0], [10.0, -1.0]]);
        assert_eq!(map.corners(), [[0.0, 6.0], [10.0, 0.0]]);
        assert_eq!(
            View::over(map.corners(), Rect::from_min_size(Pos2::ZERO, Vec2::ZERO)),
            None
        );
    }

    #[test]
    fn a_thing_to_review_fills_the_canvas_with_what_is_around_it() {
        let rect = Rect::from_min_size(Pos2::new(10.0, 20.0), Vec2::new(800.0, 600.0));
        let room = [[5.0, 0.0], [9.0, 0.0], [9.0, 6.0], [5.0, 6.0]];
        let view = View::around(&room, rect).unwrap();
        assert!(room.iter().all(|p| rect.contains(view.to_screen(*p))));
        assert!(view.to_screen([7.0, 3.0]).distance(rect.center()) < 1e-2);
        let cup = View::around(&[[1.0, 1.0], [1.1, 1.1]], rect).unwrap();
        assert!(rect.contains(cup.to_screen([2.9, 1.0])), "4 m are in view");
        assert_eq!(View::around(&[], rect), None);
    }

    #[test]
    fn rooms_are_found_by_outline_and_the_walls_by_the_common_yaw() {
        let square = vec![[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]];
        assert!(inside([1.0, 1.0], &square));
        assert!(!inside([5.0, 1.0], &square));
        let object = |yaw, shown| Object {
            yaw,
            shown,
            ..Object::default()
        };
        let quarter = std::f64::consts::FRAC_PI_2;
        let mut objects = vec![
            object(0.1, true),
            object(0.1 + quarter, true),
            object(0.4, true),
        ];
        assert!((wall_yaw(&objects) - 0.1).abs() < 0.02);
        // Ones not shown, as removed ones, do not count, and a tie takes the smaller angle.
        objects.extend([object(0.4, false), object(0.4, false), object(0.4, true)]);
        assert!((wall_yaw(&objects) - 0.1).abs() < 0.02);
    }
}
