//! A drawer for each message type, as RViz has a display for each. It gets a layer's messages and
//! logs them under the layer's entity, placed on the map by the message's frame. A type without
//! one is drawn by what its definition holds ([`own`]).

use std::cell::RefCell;
use std::path::PathBuf;
use std::time::Duration;

use nervros_ros::Transform;
use rerun::{AsComponents, RecordingStream};

use crate::cdr::Val;
use crate::{f32s, put, put_static};

pub(crate) mod boxes;
pub(crate) mod clouds;
pub(crate) mod grids;
pub(crate) mod markers;
pub(crate) mod own;
pub(crate) mod pictures;
pub(crate) mod poses;
pub(crate) mod robots;
pub(crate) mod voxels;

/// What a layer was asked to look like.
#[derive(Debug, Clone, Default)]
pub(crate) struct Look {
    pub(crate) topic: String,
    pub(crate) colour: [u8; 3],
    /// The profile chose the colour, so the values do not.
    pub(crate) chosen: bool,
    /// How far above the floor what lies on it is drawn, m: one layer over the next.
    pub(crate) lift: f32,
    pub(crate) style: Option<String>,
    pub(crate) namespaces: Vec<String>,
    /// The robot's model, for a type that poses it.
    pub(crate) urdf: Option<PathBuf>,
}

impl Look {
    pub(crate) fn style(&self) -> &str {
        self.style.as_deref().unwrap_or_default()
    }

    pub(crate) fn rgb(&self) -> rerun::Color {
        self.rgba(255)
    }

    pub(crate) fn rgba(&self, alpha: u8) -> rerun::Color {
        let [r, g, b] = self.colour;
        rerun::Color::from_unmultiplied_rgba(r, g, b, alpha)
    }
}

/// Why a message is not on the map; its text is shown under the layer's name.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Blank {
    /// TF does not place this frame yet: tried again.
    NoTransform(String),
    /// Nothing in it that can be drawn.
    Nothing(String),
}

impl std::fmt::Display for Blank {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoTransform(frame) => write!(f, "TF does not place `{frame}` on the map"),
            Self::Nothing(why) => f.write_str(why),
        }
    }
}

pub(crate) type Done = Result<(), Blank>;

/// Where a drawer draws: under the layer's entity, in the map.
pub(crate) struct Canvas<'a> {
    pub(crate) rec: &'a RecordingStream,
    pub(crate) path: &'a str,
    /// A frame in the map frame, by TF.
    pub(crate) place: &'a dyn Fn(&str) -> Option<Transform>,
    /// Keeps what was drawn before, to look back at; only the newest otherwise.
    pub(crate) keeps: bool,
    /// The frame the layer's entity was last placed by, and where.
    pub(crate) placed: RefCell<Option<(String, Transform)>>,
}

impl Canvas<'_> {
    fn child(&self, child: &str) -> String {
        if child.is_empty() {
            self.path.to_owned()
        } else {
            format!("{}/{child}", self.path)
        }
    }

    /// Logs under the layer's entity, or on it for an empty `child`.
    pub(crate) fn put(&self, child: &str, what: &impl AsComponents) {
        if self.keeps {
            put(self.rec, &self.child(child), what);
        } else {
            put_static(self.rec, &self.child(child), what);
        }
    }

    /// Takes `child` and what is under it off the map.
    pub(crate) fn clear(&self, child: &str) {
        self.put(child, &rerun::Clear::recursive());
    }

    /// Where a frame stands in the map.
    ///
    /// # Errors
    ///
    /// TF does not know it.
    pub(crate) fn frame(&self, frame: &str) -> Result<Transform, Blank> {
        (self.place)(frame).ok_or_else(|| Blank::NoTransform(frame.to_owned()))
    }

    /// Places the layer by the message's frame: everything under it is then in that frame.
    ///
    /// # Errors
    ///
    /// TF does not know the frame.
    pub(crate) fn place(&self, msg: &Val) -> Done {
        let frame = frame_of(msg);
        let at = self.frame(frame)?;
        self.pose("", &at);
        *self.placed.borrow_mut() = Some((frame.to_owned(), at));
        Ok(())
    }

    /// Gives `child` a pose in its parent.
    pub(crate) fn pose(&self, child: &str, at: &Transform) {
        self.put(child, &transform(at));
    }
}

/// Draws a layer's messages, keeping what it needs between them.
pub(crate) trait Draw: Send {
    /// Draws a message.
    ///
    /// # Errors
    ///
    /// Why it could not.
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done;

    /// Time passed without a message: takes away what ran out.
    fn tick(&mut self, _on: &Canvas<'_>) {}

    /// How often [`Self::tick`] comes.
    fn pace(&self) -> Duration {
        Duration::from_millis(200)
    }

    /// The viewer holds nothing of the layer any more.
    fn cleared(&mut self) {}

    /// Topics it needs beside its own, with their types; their messages come to [`Self::draw`]
    /// too.
    fn beside(&self) -> Vec<(String, &'static str)> {
        Vec::new()
    }

    /// A service whose answer holds what was there before the first message.
    fn asks(&self) -> Option<(String, &'static str)> {
        None
    }

    /// The picture it draws, for a view of its own: the entity.
    fn picture(&self) -> Option<String> {
        None
    }
}

type Plain = fn(&Canvas<'_>, &Look, &Val) -> Done;

/// A drawer that keeps nothing between messages.
struct Each {
    look: Look,
    draw: Plain,
}

impl Draw for Each {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        (self.draw)(on, &self.look, &msg)
    }
}

enum Make {
    Plain(Plain),
    Keeping(fn(Look) -> Box<dyn Draw>),
}

/// How the messages of some types become a layer.
pub(crate) struct Kind {
    pub(crate) types: &'static [&'static str],
    make: Make,
    /// The least time between two drawings.
    pub(crate) period: Duration,
    /// Earlier drawings are kept, to look back at: for what is small.
    pub(crate) keeps: bool,
    /// Every message counts, as each adds to the last; only the newest otherwise.
    pub(crate) every: bool,
    /// Moves with its frame between messages, as a costmap does; what a sensor saw stays where it
    /// was seen.
    pub(crate) rides: bool,
}

impl Kind {
    const fn new(types: &'static [&'static str], make: Make) -> Self {
        Self {
            types,
            make,
            period: Duration::from_millis(100),
            keeps: true,
            every: false,
            rides: true,
        }
    }

    /// How a type without a drawing of its own comes in.
    pub(crate) const fn own() -> Self {
        Self::plain(&[], |_, _, _| Ok(()))
    }

    const fn plain(types: &'static [&'static str], draw: Plain) -> Self {
        Self::new(types, Make::Plain(draw))
    }

    const fn keeping(types: &'static [&'static str], make: fn(Look) -> Box<dyn Draw>) -> Self {
        Self::new(types, Make::Keeping(make))
    }

    /// Too large to keep each: the newest alone, at most every `ms`.
    const fn newest(mut self, ms: u64) -> Self {
        self.keeps = false;
        self.period = Duration::from_millis(ms);
        self
    }

    const fn sensed(mut self) -> Self {
        self.rides = false;
        self
    }

    const fn every(mut self) -> Self {
        self.every = true;
        self
    }

    pub(crate) fn drawer(&self, look: Look) -> Box<dyn Draw> {
        match self.make {
            Make::Plain(draw) => Box::new(Each { look, draw }),
            Make::Keeping(make) => make(look),
        }
    }
}

/// Every type with a drawing of its own.
pub(crate) static KINDS: [Kind; 33] = [
    Kind::keeping(&["nav_msgs/msg/OccupancyGrid"], grids::occupancy).newest(200),
    Kind::plain(&["nav2_msgs/msg/Costmap"], grids::costmap).newest(200),
    Kind::plain(&["grid_map_msgs/msg/GridMap"], grids::heights).newest(500),
    Kind::plain(&["nav_msgs/msg/GridCells"], grids::cells),
    Kind::plain(&["nav2_msgs/msg/VoxelGrid"], voxels::voxel_grid).newest(200),
    Kind::plain(
        &[
            "octomap_msgs/msg/Octomap",
            "octomap_msgs/msg/OctomapWithPose",
        ],
        voxels::octomap,
    )
    .newest(500),
    Kind::keeping(
        &[
            "visualization_msgs/msg/MarkerArray",
            "visualization_msgs/msg/Marker",
        ],
        markers::markers,
    )
    .every(),
    Kind::keeping(
        &[
            "visualization_msgs/msg/InteractiveMarkerUpdate",
            "visualization_msgs/msg/InteractiveMarkerInit",
        ],
        markers::interactive,
    )
    .every(),
    Kind::plain(
        &[
            "sensor_msgs/msg/LaserScan",
            "sensor_msgs/msg/MultiEchoLaserScan",
        ],
        clouds::scan,
    )
    .sensed(),
    Kind::plain(&["sensor_msgs/msg/PointCloud2"], clouds::cloud)
        .newest(100)
        .sensed(),
    Kind::plain(&["sensor_msgs/msg/PointCloud"], clouds::old_cloud)
        .newest(100)
        .sensed(),
    Kind::plain(&["sensor_msgs/msg/Range"], poses::range).sensed(),
    Kind::keeping(
        &["sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"],
        pictures::image,
    )
    .newest(66)
    .sensed(),
    Kind::plain(&["sensor_msgs/msg/CameraInfo"], pictures::lens).newest(1000),
    Kind::plain(
        &[
            "geometry_msgs/msg/PolygonStamped",
            "geometry_msgs/msg/PolygonInstanceStamped",
        ],
        poses::polygon,
    ),
    Kind::plain(&["nav_msgs/msg/Path"], poses::path),
    Kind::keeping(&["nav_msgs/msg/Odometry"], poses::odometry).sensed(),
    Kind::plain(
        &[
            "geometry_msgs/msg/PoseStamped",
            "geometry_msgs/msg/PoseWithCovarianceStamped",
        ],
        poses::pose_stamped,
    ),
    Kind::plain(
        &[
            "geometry_msgs/msg/PoseArray",
            "nav_msgs/msg/Goals",
            "nav2_msgs/msg/ParticleCloud",
        ],
        poses::many,
    ),
    Kind::plain(&["geometry_msgs/msg/PointStamped"], poses::point),
    Kind::plain(
        &["geometry_msgs/msg/TransformStamped"],
        poses::transform_stamped,
    ),
    Kind::plain(
        &[
            "geometry_msgs/msg/WrenchStamped",
            "geometry_msgs/msg/TwistStamped",
            "geometry_msgs/msg/TwistWithCovarianceStamped",
            "geometry_msgs/msg/AccelStamped",
            "geometry_msgs/msg/AccelWithCovarianceStamped",
        ],
        poses::pushes_and_turns,
    ),
    Kind::plain(
        &[
            "geometry_msgs/msg/Vector3Stamped",
            "sensor_msgs/msg/MagneticField",
        ],
        poses::vector,
    ),
    Kind::plain(&["sensor_msgs/msg/Imu"], poses::imu),
    Kind::plain(
        &[
            "sensor_msgs/msg/Temperature",
            "sensor_msgs/msg/FluidPressure",
            "sensor_msgs/msg/RelativeHumidity",
            "sensor_msgs/msg/Illuminance",
        ],
        poses::reading,
    ),
    Kind::plain(
        &[
            "vision_msgs/msg/Detection3DArray",
            "vision_msgs/msg/Detection3D",
            "vision_msgs/msg/BoundingBox3DArray",
            "vision_msgs/msg/BoundingBox3D",
        ],
        boxes::boxes,
    ),
    Kind::keeping(
        &[
            "moveit_msgs/msg/PlanningScene",
            "moveit_msgs/msg/CollisionObject",
        ],
        markers::scene,
    )
    .every(),
    Kind::keeping(&["moveit_msgs/msg/DisplayTrajectory"], robots::trajectory),
    Kind::keeping(&["moveit_msgs/msg/DisplayRobotState"], robots::state),
    Kind::keeping(&["sensor_msgs/msg/JointState"], robots::effort),
    Kind::keeping(&["std_msgs/msg/String"], robots::description),
    Kind::keeping(&["tf2_msgs/msg/TFMessage"], robots::frames).every(),
    Kind::plain(
        &["trajectory_msgs/msg/MultiDOFJointTrajectory"],
        poses::flight,
    ),
];

/// The type's own drawing.
pub(crate) fn kind(msg_type: &str) -> Option<&'static Kind> {
    KINDS.iter().find(|k| k.types.contains(&msg_type))
}

pub(crate) fn frame_of(msg: &Val) -> &str {
    msg["header"]["frame_id"].as_str().unwrap_or_default()
}

pub(crate) fn num(v: &Val) -> f64 {
    v.as_f64().unwrap_or(0.0)
}

pub(crate) fn xyz(v: &Val) -> [f64; 3] {
    ["x", "y", "z"].map(|n| num(&v[n]))
}

/// The points of a list of them, m.
pub(crate) fn points(v: &Val) -> Vec<[f32; 3]> {
    v.rows(["x", "y", "z"]).into_iter().map(f32s).collect()
}

/// Lenient where [`Transform::from_pose`] is strict: a missing or all-zero orientation is none,
/// as RViz reads it, and one that is not of length 1 is made so.
pub(crate) fn pose(p: &Val) -> Transform {
    Transform {
        translation: xyz(&p["position"]),
        rotation: turn(&p["orientation"]),
    }
}

/// A `geometry_msgs/Transform`.
pub(crate) fn tf(t: &Val) -> Transform {
    Transform {
        translation: xyz(&t["translation"]),
        rotation: turn(&t["rotation"]),
    }
}

pub(crate) fn turn(q: &Val) -> [f64; 4] {
    let w = q["w"].as_f64().unwrap_or(1.0);
    let q = [num(&q["x"]), num(&q["y"]), num(&q["z"]), w];
    let length = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if length < 1e-6 || !length.is_finite() {
        Transform::IDENTITY.rotation
    } else {
        q.map(|v| v / length)
    }
}

pub(crate) fn transform(at: &Transform) -> rerun::Transform3D {
    rerun::Transform3D::from_translation_rotation(f32s(at.translation), quaternion(at))
}

pub(crate) fn quaternion(at: &Transform) -> rerun::Quaternion {
    rerun::Quaternion::from_xyzw(f32s(at.rotation))
}

/// A colour of `std_msgs/ColorRGBA`'s four shares.
pub(crate) fn colour(rgba: [f64; 4]) -> rerun::Color {
    let [r, g, b, a] = rgba.map(|v| {
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "clamped to a byte"
        )]
        let byte = (v.clamp(0.0, 1.0) * 255.0).round() as u8;
        byte
    });
    rerun::Color::from_unmultiplied_rgba(r, g, b, a)
}

/// Blue through green and yellow to red for 0 to 1, as RViz colours by a value (Google's turbo,
/// by its polynomial: <https://gist.github.com/mikhailov-work/0d177465a8151eb6ede1768d51d476c7>).
pub(crate) fn rainbow(share: f32) -> rerun::Color {
    let x = if share.is_finite() {
        share.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let fit = |c: [f32; 6]| {
        let v = c.iter().rev().fold(0.0, |sum, c| sum * x + c);
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "clamped to a byte"
        )]
        let byte = (v.clamp(0.0, 1.0) * 255.0) as u8;
        byte
    };
    rerun::Color::from_rgb(
        fit([
            0.135_721, 4.615_392, -42.660_32, 132.131_08, -152.942_4, 59.286_38,
        ]),
        fit([
            0.091_402,
            2.194_188,
            4.842_966,
            -14.185_033,
            4.277_298,
            2.829_566,
        ]),
        fit([
            0.106_673, 12.641_946, -60.582_05, 110.362_77, -89.903_1, 27.348_25,
        ]),
    )
}

/// The range most of `values` lie in, so that one odd value does not take all the colours.
pub(crate) fn spread(values: &[f32]) -> (f32, f32) {
    const LOOKED_AT: usize = 2048;
    let step = (values.len() / LOOKED_AT).max(1);
    let mut some: Vec<f32> = values
        .iter()
        .step_by(step)
        .copied()
        .filter(|v| v.is_finite())
        .collect();
    if some.is_empty() {
        return (0.0, 1.0);
    }
    some.sort_unstable_by(f32::total_cmp);
    let edge = some.len() / 50;
    let (low, high) = (some[edge], some[some.len() - 1 - edge]);
    (low, high.max(low + 1e-3))
}

#[cfg(test)]
pub(crate) mod tests {
    use serde_json::json;

    use super::*;

    #[test]
    fn a_type_has_one_drawing() {
        let mut seen = std::collections::BTreeSet::new();
        for t in KINDS.iter().flat_map(|k| k.types) {
            assert!(seen.insert(t), "{t} is listed twice");
            assert!(t.parse::<rosidl_schema::TypeName>().is_ok(), "{t}");
        }
    }

    #[test]
    #[expect(clippy::float_cmp, reason = "the values are set, not computed")]
    fn an_orientation_is_none_or_a_unit() {
        let of = |v| turn(&Val::from(&v));
        assert_eq!(
            of(json!({"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0})),
            [0.0, 0.0, 0.0, 1.0]
        );
        assert_eq!(of(json!({"z": 2.0, "w": 0.0})), [0.0, 0.0, 1.0, 0.0]);
        assert_eq!(of(json!({})), [0.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn a_spread_leaves_out_the_odd_value() {
        let mut values: Vec<f32> = (0..1000u16).map(|v| f32::from(v) / 1000.0).collect();
        values.push(1e6);
        values.push(f32::NAN);
        let (low, high) = spread(&values);
        assert!(low < 0.05 && (0.9..1.0).contains(&high), "{low} {high}");
        assert_eq!(spread(&[]), (0.0, 1.0));
    }

    /// Every message definition of the ROS this is built against; none where there is no ROS.
    fn installed() -> Option<std::sync::Arc<rosidl_schema::Registry>> {
        let ros = std::env::var("AMENT_PREFIX_PATH").ok()?;
        let prefixes: Vec<_> = std::env::split_paths(&ros)
            .map(rosidl_schema::SearchPath::Prefix)
            .collect();
        rosidl_schema::Registry::load(&prefixes, &[])
            .ok()
            .map(std::sync::Arc::new)
    }

    #[test]
    fn no_message_however_empty_or_odd_breaks_a_drawer() {
        let Some(registry) = installed() else {
            return;
        };
        let rec = rerun::RecordingStreamBuilder::new("test")
            .buffered()
            .unwrap();
        let mut types = crate::cdr::Types::new(registry);
        let mut drawn = 0;
        for kind in &KINDS {
            for msg_type in kind.types {
                // A package this machine has not, such as `grid_map_msgs`.
                let Ok(reader) = types.reader(msg_type) else {
                    continue;
                };
                for known in [true, false] {
                    let place = |_: &str| known.then_some(Transform::IDENTITY);
                    let mut drawer = kind.drawer(Look {
                        topic: "/a/topic".to_owned(),
                        ..Look::default()
                    });
                    for (length, number) in [(0, 0.0), (1, 1.0), (3, 2.0), (2, f64::NAN), (5, -1.0)]
                    {
                        let bytes = reader.sample(length, number);
                        let msg = reader
                            .read(&bytes)
                            .unwrap_or_else(|e| panic!("{msg_type}: {e}"));
                        let on = Canvas {
                            rec: &rec,
                            path: "world/layers/x",
                            place: &place,
                            keeps: kind.keeps,
                            placed: RefCell::new(None),
                        };
                        let _ = drawer.draw(&on, msg);
                        drawer.tick(&on);
                    }
                    drawer.cleared();
                }
                drawn += 1;
            }
        }
        assert!(drawn > 40, "only {drawn} types are installed");
    }
}
