//! Which tasks a profile starts, and the viewer's layout for the cameras and layers it has.

use std::collections::BTreeSet;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use nervros_core::profile::{LayerConfig, LookConfig, Profile, TopicRef};
use nervros_core::zones::Zones;
use nervros_ros::{RobotPort, Transform};
use rerun::RecordingStream;
use tokio::sync::watch;
use tokio::task::JoinSet;

use crate::blueprint::Layout;
use crate::cdr::Types;
use crate::draw::Look;
use crate::follow::{Topic, follow};
use crate::ghost::{Rehearsal, beside, ghost};
use crate::grid::{draw_coverage, draw_map};
use crate::objects::{Drawn, draw_object_names, draw_objects};
use crate::plan::{draw_plan, draw_trail};
use crate::rooms::draw_rooms;
use crate::signals::{Group, Signals};
use crate::tasks::{Drawer, arm_scene, camera, camera_rate, draw_detections, robot_model, sample};
use crate::zones::zones;
use crate::{
    CAMERA_PATH, CAMERA_PERIOD, Layers, MODEL_PATH, OBJECT_PALETTE, OBJECTS_PERIOD, PLAN_PATH,
    POSE_PERIOD, SLOW_PERIOD, layers, put, put_static,
};

/// How many bytes of maps a millisecond are kept to look back at, 0.5 MB a second.
const KEPT_BYTES_MS: u64 = 500;

/// A layer as a task draws it: its name in [`Layers`] and the entity it draws under.
#[derive(Clone)]
pub(super) struct Layer {
    pub(super) name: String,
    pub(super) path: String,
    pub(super) layers: Arc<Layers>,
    /// What it drew before is kept, to look back at.
    pub(super) keeps: bool,
    /// Clears so far, for a drawer that leaves out what it drew before.
    clears: Arc<AtomicU64>,
}

impl Layer {
    pub(super) fn shown(&self) -> bool {
        self.layers.shown(&self.name)
    }

    /// Takes everything the layer drew out of the viewer from now on.
    pub(super) fn clear(&self, rec: &RecordingStream) {
        // One or the other: a clear for all time hides every later one for a moment.
        if self.keeps {
            put(rec, &self.path, &rerun::Clear::recursive());
        } else {
            put_static(rec, &self.path, &rerun::Clear::recursive());
        }
        self.clears.fetch_add(1, Ordering::Relaxed);
    }

    /// Counts its clears: shown again, the layer is empty, whatever a drawer kept.
    pub(super) fn clears(&self) -> Arc<AtomicU64> {
        Arc::clone(&self.clears)
    }

    /// Says why the layer is not on the map, or that it is.
    pub(super) fn tell(&self, note: Option<String>) {
        self.layers.tell(&self.name, note);
    }

    /// Counts a message of its topic.
    pub(super) fn came(&self) {
        self.layers.came(&self.name);
    }

    fn kept(mut self) -> Self {
        self.keeps = true;
        self
    }
}

/// What `spawn` starts the tasks with.
pub(super) struct Spawner {
    pub(super) rec: RecordingStream,
    pub(super) robot: Arc<dyn RobotPort>,
    pub(super) layers: Arc<Layers>,
    pub(super) signals: Arc<Signals>,
    pub(super) types: Arc<Mutex<Types>>,
    pub(super) layout: Arc<Layout>,
    /// The robot's URDF, for the topics that pose it.
    pub(super) urdf: Option<PathBuf>,
    /// The entities of the topics' layers so far, for a name of its own for each.
    pub(super) drawn: BTreeSet<String>,
    pub(super) tasks: JoinSet<()>,
}

impl Spawner {
    fn layer(&self, name: &str, path: &str, shown: bool) -> Layer {
        self.layers.add(name, shown);
        Layer {
            name: name.to_owned(),
            path: path.to_owned(),
            layers: Arc::clone(&self.layers),
            keeps: false,
            clears: Arc::default(),
        }
    }

    fn watch(&mut self, topic: Option<TopicRef>, period: Duration, layer: Layer, draw: Drawer) {
        if let Some(topic) = topic {
            let (rec, robot) = (self.rec.clone(), Arc::clone(&self.robot));
            self.tasks
                .spawn(sample(rec, robot, topic, period, (layer, None), draw));
        }
    }

    pub(super) fn robot_model(&mut self, profile: &Profile) {
        let layer = self.layer("Robot model", MODEL_PATH, true);
        self.tasks.spawn(robot_model(
            self.rec.clone(),
            Arc::clone(&self.robot),
            self.urdf.clone(),
            profile.ros.base_frame.clone(),
            layer,
        ));
    }

    /// Every camera the profile names, each in its own view, the first in the world when the
    /// profile gives its lens; with the detector's boxes on the frames. Returns each camera's name
    /// and entity path.
    pub(super) fn cameras(&mut self, profile: &Profile) -> Vec<(String, String)> {
        let lens = profile
            .viz
            .as_ref()
            .and_then(|v| v.camera_info.clone())
            .map(|info| (info, profile.ros.base_frame.clone()));
        let cameras = profile
            .look
            .as_ref()
            .map(LookConfig::all_cameras)
            .unwrap_or_default();
        let mut views = Vec::new();
        let mut used = BTreeSet::new();
        for (i, (name, config)) in cameras.into_iter().enumerate() {
            let path = if i == 0 {
                CAMERA_PATH[usize::from(lens.is_some())].to_owned()
            } else {
                format!("/cameras/{}", layers::unique_slug(&name, &mut used))
            };
            self.tasks.spawn(camera_rate(
                Arc::clone(&self.robot),
                (crate::blueprint::capitalised(&name), config.image.clone()),
                Arc::clone(&self.signals),
            ));
            self.tasks.spawn(camera(
                self.rec.clone(),
                Arc::clone(&self.robot),
                config.image,
                path.clone(),
                if i == 0 { lens.clone() } else { None },
            ));
            // A layer only where there is a topic to draw, or its toggle does nothing.
            if let Some(topic) = config.detections {
                let boxes = self
                    .layer("Detections", &format!("{path}/detections"), true)
                    .kept();
                self.tasks.spawn(sample(
                    self.rec.clone(),
                    Arc::clone(&self.robot),
                    topic,
                    CAMERA_PERIOD,
                    (boxes, Some(profile.ros.map_frame.clone())),
                    Box::new(|rec, path, msg| {
                        draw_detections(rec, path, msg);
                        true
                    }),
                ));
            }
            views.push((name, path));
        }
        views
    }

    /// The world model's layers; the first map frames the 3D view.
    pub(super) fn world(&mut self, profile: &Profile) {
        if let Some(world) = &profile.world {
            let map = self.layer("Map", "world/map", true).kept();
            let layout = Arc::clone(&self.layout);
            let mut again = None;
            self.watch(
                world.map.clone(),
                OBJECTS_PERIOD,
                map,
                Box::new(move |rec, path, msg| {
                    if again.is_some_and(|at| Instant::now() < at) {
                        return false;
                    }
                    let Some((extent, bytes)) = draw_map(rec, path, msg) else {
                        return true;
                    };
                    // Every map stays to look back at: a large one is drawn less often.
                    let pause = Duration::from_millis(bytes / KEPT_BYTES_MS);
                    again = Some(Instant::now() + pause);
                    if let Some(extent) = extent {
                        layout.map(extent);
                    }
                    true
                }),
            );
            let coverage = self.layer("Camera coverage", "world/coverage", true);
            self.watch(
                world.coverage.clone(),
                OBJECTS_PERIOD,
                coverage,
                Box::new(|rec, path, msg| {
                    draw_coverage(rec, path, msg);
                    true
                }),
            );
            let rooms = self.layer("Rooms", "world/rooms", true).kept();
            let mut drawn = BTreeSet::new();
            let (signals, layers) = (Arc::clone(&self.signals), Arc::clone(&self.layers));
            self.watch(
                world.rooms.clone(),
                OBJECTS_PERIOD,
                rooms,
                Box::new(move |rec, path, msg| {
                    let mapped = draw_rooms(rec, path, msg, &mut drawn, layers.without_ids());
                    #[expect(clippy::cast_precision_loss, reason = "a handful of rooms")]
                    let rooms = mapped.rooms as f64;
                    signals.push(Group::Exploring, "Rooms", "", rooms);
                    if let Some(seen) = mapped.seen {
                        signals.push(Group::Exploring, "Seen", "%", seen);
                    }
                    true
                }),
            );
            let trail = self.layer("Trail", "world/trail", true).kept();
            self.watch(
                world.trail.clone(),
                SLOW_PERIOD,
                trail,
                Box::new(|rec, path, msg| {
                    draw_trail(rec, path, msg);
                    true
                }),
            );
            let objects = self.layer("Objects", "world/objects", true).kept();
            let mut drawn = Drawn::new(objects.clears());
            let signals = Arc::clone(&self.signals);
            self.watch(
                world.objects.clone(),
                OBJECTS_PERIOD,
                objects,
                Box::new(move |rec, path, msg| {
                    let known = draw_objects(rec, path, msg, drawn.looks());
                    #[expect(clippy::cast_precision_loss, reason = "far fewer than 2^52")]
                    signals.push(Group::Exploring, "Things", "", known as f64);
                    true
                }),
            );
            // Off by default: forty names bury the map, and hovering a box names it.
            let names = self.layer("Object names", "world/object_names", false);
            let layers = Arc::clone(&self.layers);
            self.watch(
                world.objects.clone(),
                OBJECTS_PERIOD,
                names,
                Box::new(move |rec, path, msg| {
                    draw_object_names(rec, path, msg, layers.without_ids());
                    true
                }),
            );
        }
        if let Some(topic) = profile.viz.as_ref().and_then(|v| v.plan.clone()) {
            let plan = self.layer("Plan", PLAN_PATH, true).kept();
            self.watch(
                Some(topic),
                POSE_PERIOD * 5,
                plan,
                Box::new(|rec, path, msg| {
                    draw_plan(rec, path, msg);
                    true
                }),
            );
        }
    }

    /// The keep-out zones, redrawn as the operator adds or removes them.
    pub(super) fn zones(&mut self, all: &Arc<Zones>) {
        let layer = self.layer("Zones", "world/zones", true);
        self.tasks
            .spawn(zones(self.rec.clone(), Arc::clone(all), layer));
    }

    /// What MoveIt plans the arms around, on a robot with MoveIt.
    pub(super) fn arm_scene(&mut self, profile: &Profile) {
        if let Some(moveit) = &profile.moveit {
            let layer = self.layer("Arm obstacles", "world/arm_scene", true);
            self.tasks.spawn(arm_scene(
                self.rec.clone(),
                Arc::clone(&self.robot),
                (
                    moveit.name("get_planning_scene"),
                    profile.ros.map_frame.clone(),
                ),
                layer,
            ));
        }
    }

    pub(super) fn profile_layers(&mut self, profile: &Profile) {
        for config in profile.viz.iter().flat_map(|v| &v.layers) {
            self.topic_layer(config, &profile.ros.map_frame);
        }
        // The review's object models: each found object as the library's closest model.
        if let Some(review) = profile.review.clone().map(|r| r.resolved(profile.dir()))
            && let Some(dir) = review.models.clone()
        {
            let layer = self.layer("Object models", "world/models", true);
            self.tasks.spawn(crate::models::object_models(
                self.rec.clone(),
                Arc::clone(&self.robot),
                review,
                dir,
                layer,
            ));
        }
    }
}

impl Spawner {
    /// The ghost that plays a plan before it is approved, and the words beside the robot.
    pub(super) fn company(
        &mut self,
        profile: &Profile,
        words: watch::Receiver<String>,
    ) -> Rehearsal {
        let (plan, plays) = watch::channel(None);
        let layer = self.layer(crate::GHOST_LAYER, "world/ghost", true);
        self.tasks.spawn(ghost(
            self.rec.clone(),
            Arc::clone(&self.robot),
            self.urdf.clone(),
            (
                profile.ros.map_frame.clone(),
                profile.ros.base_frame.clone(),
            ),
            layer,
            plays,
        ));
        let layer = self
            .layer(crate::BESIDE_LAYER, "world/robot/words", true)
            .kept();
        self.tasks.spawn(beside(self.rec.clone(), layer, words));
        plan
    }

    /// Starts drawing a topic as `config` says, as a layer of its own.
    pub(super) fn topic_layer(&mut self, config: &LayerConfig, map: &str) {
        let i = self.drawn.len();
        let path = format!(
            "world/layers/{}",
            layers::unique_slug(&config.name, &mut self.drawn)
        );
        let from = (Some(config.topic.as_str()), config.group.as_deref());
        self.layers.add_topic(&config.name, from, !config.hidden);
        let layer = self.layer(&config.name, &path, !config.hidden);
        let (r, g, b) = OBJECT_PALETTE[i % OBJECT_PALETTE.len()];
        // Above the map and coverage, one layer over the next.
        #[expect(clippy::cast_precision_loss, reason = "a handful of layers")]
        let lift = 0.02 + 0.005 * i as f32;
        let look = Look {
            topic: config.topic.clone(),
            colour: config.color.unwrap_or([r, g, b]),
            chosen: config.color.is_some(),
            lift,
            style: config.style.clone(),
            namespaces: config.namespaces.clone(),
            urdf: self.urdf.clone(),
        };
        self.tasks.spawn(follow(Topic {
            rec: self.rec.clone(),
            robot: Arc::clone(&self.robot),
            types: Arc::clone(&self.types),
            map: map.to_owned(),
            config: config.clone(),
            look,
            layer,
            layout: Arc::clone(&self.layout),
        }));
    }

    /// TF's frames, on every robot: hidden until someone asks where a frame is.
    pub(super) fn frames(&mut self, map: &str) {
        let config = LayerConfig {
            name: "Frames".to_owned(),
            topic: "/tf".to_owned(),
            msg_type: "tf2_msgs/msg/TFMessage".to_owned(),
            hidden: true,
            color: Some([200, 205, 215]),
            group: Some("Robot".to_owned()),
            ..LayerConfig::default()
        };
        self.topic_layer(&config, map);
    }
}

/// `frame` in the map frame: the identity for an empty frame or the map's own, else TF's.
pub(super) fn to_map(robot: &dyn RobotPort, map: &str, frame: &str) -> Option<Transform> {
    if frame.is_empty() || frame == map {
        Some(Transform::IDENTITY)
    } else {
        robot.transform(map, frame).ok()
    }
}
