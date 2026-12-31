//! The robot profile: one `nervros.toml` per robot, kept in the robot's own repository.
//!
//! It names the robot, how to reach its ROS graph, the policy, the places, the cameras and
//! detection topics `look` and `segment` read, the mission executor's interfaces, the tools and the
//! models file. Paths are relative to the profile's directory.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::Duration;

use serde::{Deserialize, Deserializer};

use crate::guard::Policy;
use crate::mission::hands::Hands;
use crate::tools::ToolConfig;

/// A whole profile.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Profile {
    /// Who the robot is.
    pub robot: RobotConfig,
    /// How to reach its graph.
    #[serde(default)]
    pub ros: RosConfig,
    /// Where camera images may go.
    #[serde(default)]
    pub privacy: PrivacyConfig,
    /// What the agent may do.
    #[serde(default)]
    pub policy: Policy,
    /// Inputs of the `look` builtin.
    pub look: Option<LookConfig>,
    /// Each camera's frames kept on disk as its view changes, for `when`; it needs `[look]`.
    pub keyframes: Option<KeyframesConfig>,
    /// The `segment` builtin; it needs `[look]`'s cameras.
    pub segment: Option<SegmentConfig>,
    /// The world editor the agent and the app edit the saved world through.
    pub editor: Option<EditorConfig>,
    /// The robot's mission executor.
    pub mission: Option<MissionConfig>,
    /// Named places beyond the world model's rooms.
    #[serde(rename = "place", default)]
    pub places: Vec<PlaceConfig>,
    /// Keep-out zones.
    #[serde(default)]
    pub geofence: GeofenceConfig,
    /// Nav2, when the robot runs it.
    pub nav2: Option<crate::integrations::nav2::Nav2Config>,
    /// MoveIt, when the robot runs it.
    pub moveit: Option<crate::integrations::moveit::MoveItConfig>,
    /// The review of stored images against a checklist, when the robot inspects things.
    pub review: Option<crate::review::ReviewConfig>,
    /// The incident investigator: what it watches and the robot's playbooks.
    pub incidents: Option<IncidentConfig>,
    /// Conditions on topics the operator hears about at once, such as a fallen ladder.
    #[serde(rename = "alert", default)]
    pub alerts: Vec<crate::alerts::AlertConfig>,
    /// Tools declared by ROS name and type.
    #[serde(rename = "tool", default)]
    pub tools: Vec<ToolConfig>,
    /// The world model's topics, when one runs.
    pub world: Option<WorldConfig>,
    /// What the viewer draws beyond the world model.
    pub viz: Option<VizConfig>,
    /// The speech node the window's talk button switches, when the robot has one.
    pub voice: Option<crate::voice::VoiceConfig>,
    /// Generic ROS tools: the graph, topics, parameters and logs, and where listed, calls and
    /// publishing.
    pub ros_tools: Option<crate::ros_tools::RosToolsConfig>,
    /// MCP servers whose tools the agent may use, each tool by name.
    #[serde(rename = "mcp_server", default)]
    pub mcp_servers: Vec<McpServerConfig>,
    /// Folders of skills, `SKILL.md` procedures for rare situations, relative to the profile.
    #[serde(default)]
    pub skills: Vec<PathBuf>,
    /// The models file, relative to the profile.
    pub models: ModelsRef,
    #[serde(skip)]
    dir: PathBuf,
}

/// Zones that keep the robot out or slow it down; more are added in chat.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeofenceConfig {
    /// The fixed zones.
    #[serde(rename = "zone", default)]
    pub zones: Vec<ZoneConfig>,
    /// The slowest a slow zone may make the robot, in per cent of its top speed: a robot that
    /// cannot go slower than a fifth of its top speed sets 20.
    #[serde(default = "default_slowest")]
    pub slowest_percent: f64,
    /// The robot's top speed, m/s: a slow zone may then give its speed in m/s too.
    pub top_speed_mps: Option<f64>,
}

impl Default for GeofenceConfig {
    fn default() -> Self {
        Self {
            zones: Vec::new(),
            slowest_percent: default_slowest(),
            top_speed_mps: None,
        }
    }
}

fn default_slowest() -> f64 {
    5.0
}

/// How keyframes are kept: a camera's frame is kept when it differs from that camera's last kept
/// one, looked at every `period_s`, and the oldest go past `keep_h` or `max_mb`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct KeyframesConfig {
    /// How often each camera's newest frame is looked at, s.
    #[serde(default = "default_keyframe_period")]
    pub period_s: f64,
    /// How long frames are kept, h.
    #[serde(default = "default_keyframe_hours")]
    pub keep_h: f64,
    /// The most disk they take together, MB.
    #[serde(default = "default_keyframe_mb")]
    pub max_mb: u64,
    /// The longest side of a kept frame, px.
    #[serde(default = "default_keyframe_edge")]
    pub edge_px: u32,
    /// What is blurred in a frame before it is kept: a label of the cameras' detectors, such as "person".
    /// Only frames a detector has looked through are kept then.
    pub blur: Option<String>,
}

fn default_keyframe_period() -> f64 {
    2.0
}

fn default_keyframe_hours() -> f64 {
    24.0
}

fn default_keyframe_mb() -> u64 {
    2000
}

fn default_keyframe_edge() -> u32 {
    640
}

/// What the incident investigator watches, and where this robot's playbooks are.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IncidentConfig {
    /// Folders of playbooks, relative to the profile, beside the ones NervROS carries.
    #[serde(default)]
    pub playbooks: Vec<PathBuf>,
    /// How far back the flight recorder keeps, s.
    #[serde(default = "default_incident_window")]
    pub window_s: f64,
    /// Topics whose going quiet opens an incident.
    #[serde(default)]
    pub watch: Vec<WatchedTopic>,
    /// Nodes whose stopping opens an incident, by full name or last part.
    #[serde(default)]
    pub nodes: Vec<String>,
}

impl Default for IncidentConfig {
    fn default() -> Self {
        Self {
            playbooks: Vec::new(),
            window_s: default_incident_window(),
            watch: Vec::new(),
            nodes: Vec::new(),
        }
    }
}

fn default_incident_window() -> f64 {
    300.0
}

/// A topic the flight recorder keeps an eye on.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WatchedTopic {
    /// Its name.
    pub topic: String,
    /// Its type.
    #[serde(rename = "type")]
    pub msg_type: String,
    /// Under this rate for a few seconds, after keeping it, it has gone quiet.
    pub min_hz: f64,
    /// What people call it, such as "head camera".
    #[serde(default)]
    pub name: String,
}

/// A zone the profile sets: a keep-out zone, a slow one with `slow`, or a keep-in one with
/// `keep_in`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ZoneConfig {
    /// What the operator calls it.
    pub name: String,
    /// Its corners in the map frame, metres, in order around it.
    pub polygon: Vec<[f64; 2]>,
    /// How fast the robot may go in it, `{ percent = 30 }` or `{ mps = 0.2 }`; a keep-out zone
    /// without it.
    pub slow: Option<crate::zones::SpeedLimit>,
    /// The robot stays inside it: where no keep-in zone reaches is kept out. Not with `slow`.
    #[serde(default)]
    pub keep_in: bool,
}

/// An MCP server: how to reach it, and which of its tools the agent may use.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct McpServerConfig {
    /// Short, as a tool-name prefix: `docs` makes `docs__search`.
    pub id: String,
    /// How to reach it.
    #[serde(default)]
    pub transport: McpTransport,
    /// For stdio: the program, as an absolute path; nothing is fetched to run it.
    pub command: Option<PathBuf>,
    /// For stdio: its arguments.
    #[serde(default)]
    pub args: Vec<String>,
    /// For stdio: its whole environment. Nothing else passes, so no model key reaches it.
    #[serde(default)]
    pub env: BTreeMap<String, String>,
    /// For http: the endpoint.
    pub url: Option<String>,
    /// For http: a file holding a bearer token, read at connect.
    pub bearer_file: Option<PathBuf>,
    /// The tools the agent may use, by the server's names; any other the server has does not
    /// exist for the agent.
    #[serde(default)]
    pub tools: BTreeMap<String, McpToolConfig>,
    /// A result past this many bytes is cut.
    #[serde(default = "default_mcp_result_bytes")]
    pub max_result_bytes: usize,
    /// How long a call may take.
    #[serde(default = "default_mcp_timeout", deserialize_with = "duration")]
    pub timeout: Duration,
    /// It reaches the internet: off in the `home` privacy mode.
    #[serde(default)]
    pub open_world: bool,
}

fn default_mcp_result_bytes() -> usize {
    8192
}

fn default_mcp_timeout() -> Duration {
    Duration::from_secs(20)
}

/// How an MCP server is reached.
#[derive(Debug, Clone, Copy, Default, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum McpTransport {
    /// A child process speaking on its stdin and stdout.
    #[default]
    Stdio,
    /// Streamable HTTP.
    Http,
}

/// What the profile says of one MCP tool. The server's own hints are never trusted.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct McpToolConfig {
    /// `observe` for a tool that only reads; anything else acts, with the arming and approval
    /// that takes.
    #[serde(default)]
    pub observe: bool,
    /// What the model reads instead of the server's description.
    pub description: Option<String>,
}

/// Who the robot is.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotConfig {
    /// Display name.
    pub name: String,
    /// A markdown file describing the robot, its abilities and limits, for the system prompt.
    pub persona: Option<PathBuf>,
    /// Its `sensor_msgs/msg/BatteryState` topic, for the robot dock.
    #[serde(default)]
    pub battery: Option<String>,
    /// Its `diagnostic_msgs/msg/DiagnosticArray` topic with motor temperatures, for the dock.
    #[serde(default)]
    pub diagnostics: Option<String>,
}

/// How the agent joins the ROS graph.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RosConfig {
    /// `ROS_DOMAIN_ID`.
    #[serde(default)]
    pub domain_id: u32,
    /// `udp` turns off Fast DDS shared memory, for a graph run by another user.
    #[serde(default)]
    pub transport: Transport,
    /// The agent's node name.
    #[serde(default = "default_node_name")]
    pub node_name: String,
    /// How long start-up waits for the graph.
    #[serde(default = "default_discovery", deserialize_with = "duration")]
    pub discovery_timeout: Duration,
    /// Directories holding interface packages, for tool schemas.
    #[serde(default)]
    pub interfaces: Vec<PathBuf>,
    /// Path prefixes to rewrite when install symlinks point at another machine's paths.
    #[serde(default)]
    pub remap: std::collections::BTreeMap<PathBuf, PathBuf>,
    /// The fixed frame places and poses are in.
    #[serde(default = "default_map_frame")]
    pub map_frame: String,
    /// Where NervROS keeps the action goals its own motions have open, as
    /// `nervros_interfaces/msg/OpenGoals`, latched and sent twice a second while any is open: a
    /// watchdog on the robot cancels them when it goes quiet.
    #[serde(default)]
    pub open_goals: Option<String>,
    /// The robot's base frame.
    #[serde(default = "default_base_frame")]
    pub base_frame: String,
    /// Takes the robot's time from `/clock`, for a robot whose nodes do, as in a simulator.
    #[serde(default)]
    pub use_sim_time: bool,
}

fn default_map_frame() -> String {
    "map".to_owned()
}

fn default_base_frame() -> String {
    "base_footprint".to_owned()
}

impl Default for RosConfig {
    fn default() -> Self {
        Self {
            domain_id: 0,
            transport: Transport::default(),
            node_name: default_node_name(),
            discovery_timeout: default_discovery(),
            interfaces: Vec::new(),
            remap: std::collections::BTreeMap::new(),
            map_frame: default_map_frame(),
            open_goals: None,
            base_frame: default_base_frame(),
            use_sim_time: false,
        }
    }
}

fn default_node_name() -> String {
    "nervros".to_owned()
}

fn default_discovery() -> Duration {
    Duration::from_secs(20)
}

/// DDS transports.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Transport {
    /// The middleware's defaults.
    #[default]
    Default,
    /// UDP only.
    Udp,
}

/// The privacy mode, see [`crate::providers::router::PrivacyMode`].
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PrivacyConfig {
    /// `sim` or `home`.
    #[serde(default)]
    pub mode: crate::providers::router::PrivacyMode,
}

/// Where `look` reads from: its own camera, the default, and any others in `cameras`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LookConfig {
    /// The camera's name, as the `camera` argument of `look` and `segment` takes it.
    #[serde(default = "default_camera_name")]
    pub name: String,
    /// The colour image topic.
    pub image: String,
    /// The detection topic and its type.
    pub detections: TopicRef,
    /// The image topic the detector reads, when it is not `image`, such as frames from a still
    /// base: kept apart, so its marks are drawn on the frame they were cut from.
    #[serde(default)]
    pub detection_image: Option<String>,
    /// At most this many marks.
    #[serde(default = "default_marks")]
    pub max_marks: usize,
    /// Detections older than this are ignored, and `look` waits this long for the first.
    #[serde(default = "default_look_age", deserialize_with = "duration")]
    pub max_age: Duration,
    /// A `canopy_msgs/srv/LookNow` service asked for a new look when the newest detections are
    /// too old: canopy has a working robot's cameras segmented only now and then.
    #[serde(default)]
    pub refresh: Option<String>,
    /// What the vision model should know about this camera, such as where it points and how far
    /// it sees, so it does not take a view of the floor for an empty room.
    #[serde(default)]
    pub about: Option<String>,
    /// Other cameras by name, such as `[look.cameras.head]`.
    #[serde(default)]
    pub cameras: BTreeMap<String, CameraConfig>,
}

/// A camera beyond `[look]`'s own.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CameraConfig {
    /// The colour image topic.
    pub image: String,
    /// Its detections; without them `look` shows the frame unmarked.
    pub detections: Option<TopicRef>,
    /// As [`LookConfig::detection_image`].
    #[serde(default)]
    pub detection_image: Option<String>,
    /// What the vision model should know about this camera.
    #[serde(default)]
    pub about: Option<String>,
}

impl LookConfig {
    /// Every camera by name, `[look]`'s own first.
    #[must_use]
    pub fn all_cameras(&self) -> Vec<(String, CameraConfig)> {
        let own = CameraConfig {
            image: self.image.clone(),
            detections: Some(self.detections.clone()),
            detection_image: self.detection_image.clone(),
            about: self.about.clone(),
        };
        std::iter::once((self.name.clone(), own))
            .chain(self.cameras.iter().map(|(n, c)| (n.clone(), c.clone())))
            .collect()
    }
}

fn default_camera_name() -> String {
    "main".to_owned()
}

/// canopy's world editor (`editor/canopy_editor.py`), which serves a saved world over HTTP.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EditorConfig {
    /// Its address.
    #[serde(default = "default_editor_url")]
    pub url: String,
    /// Its token, when it serves off loopback.
    pub token: Option<crate::secret::KeySource>,
    /// A `std_srvs/srv/Trigger` service that makes the running world model read the saved world
    /// again, called after a save.
    pub reload: Option<String>,
}

fn default_editor_url() -> String {
    "http://127.0.0.1:8765".to_owned()
}

/// Where `segment`'s masks come from.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SegmentBackend {
    /// A vision model, the models file's `segment` role, asked for outlines.
    #[default]
    Model,
    /// The `service` below.
    Service,
}

/// The `segment` builtin.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SegmentConfig {
    /// The backend a call gets unless it names the other.
    #[serde(default)]
    pub backend: SegmentBackend,
    /// A `canopy_msgs/srv/Segment` service: a camera name, as `[look]` names it, and a prompt in;
    /// `success`, `message` and an `InstanceMaskArray` out.
    pub service: Option<String>,
    /// How long the service may take; its first call may load the models.
    #[serde(default = "default_segment_timeout", deserialize_with = "duration")]
    pub timeout: Duration,
}

fn default_segment_timeout() -> Duration {
    Duration::from_secs(40)
}

fn default_marks() -> usize {
    12
}

fn default_look_age() -> Duration {
    Duration::from_secs(5)
}

/// A topic and its message type.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TopicRef {
    /// Topic name.
    pub topic: String,
    /// `pkg/msg/Name`.
    #[serde(rename = "type")]
    pub msg_type: String,
}

/// The robot's mission executor (see `nervros_interfaces`).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MissionConfig {
    /// `ExecuteMission` action.
    pub execute: String,
    /// `ValidateMission` service.
    pub validate: String,
    /// `GetCatalog` service.
    pub catalog: String,
    /// `StopAll` service.
    pub stop: String,
    /// `PauseMission` service, for pausing and resuming a mission from the chat and the window.
    pub pause: Option<String>,
    /// `Checkpoint` service: the executor's missions wait after each step for NervROS to say
    /// whether it did its work. Without it the work is judged only when the mission ends.
    pub checkpoint: Option<String>,
    /// `PreviewMission` service, for the picture of a plan beside its approval card.
    pub preview: Option<String>,
    /// `DefineSkill` and `ForgetSkill` services, for the skills the agent teaches the robot.
    pub define_skill: Option<String>,
    /// See [`MissionConfig::define_skill`].
    pub forget_skill: Option<String>,
    /// `RobotState` topic.
    pub state: String,
    /// The robot's hands by name, for one whose hands are not a left and a right.
    #[serde(default)]
    pub hands: Hands,
    /// Replans allowed after a failed mission.
    #[serde(default = "default_replans")]
    pub max_replans: u32,
    /// Where the agent's `nervros_interfaces/msg/Heartbeat` goes, for the executor's deadman.
    /// Without it a mission keeps running when the agent stops.
    pub heartbeat: Option<String>,
    /// How long a mission may go without a heartbeat before the executor stops it.
    #[serde(default = "default_heartbeat_timeout")]
    pub heartbeat_timeout_s: f64,
    /// `Teleop` service, for driving the base by hand from the window.
    pub teleop: Option<String>,
    /// Where the hand-driving `geometry_msgs/msg/Twist` commands go while it is on.
    pub teleop_cmd: Option<String>,
    /// Full hand-driving speed forward (m/s), sideways (m/s) and turning (rad/s); the executor
    /// clamps to its own limits.
    #[serde(default = "default_teleop_speed")]
    pub teleop_speed: [f64; 3],
    /// The skills whose arguments a plan is checked against the operator's words with.
    #[serde(default)]
    pub checks: PlanChecks,
    /// `LendResources` service: the executor lends the arms it holds to the arm moves NervROS
    /// runs itself, and takes them back after.
    pub lend: Option<String>,
    /// What the robot measures that says how a step went, read before and after each one and shown
    /// when it fails.
    #[serde(default, rename = "signal")]
    pub signals: Vec<SignalConfig>,
}

/// One number the robot measures, such as how far a hand has closed.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignalConfig {
    /// What it is, for the model: "right hand closed by".
    pub name: String,
    /// The topic it is on.
    pub topic: String,
    /// The topic's type.
    #[serde(rename = "type")]
    pub msg_type: String,
    /// The number in the message: `force.z`, `data[2]`, or `position[left_finger]`, where the
    /// message's `name` array says which it is, as in a `JointState`. Of several, their mean.
    pub fields: Vec<String>,
    /// What the mean is multiplied by: another unit, or -1 for a finger that closes backwards.
    #[serde(default = "one")]
    pub scale: f64,
    /// Its unit.
    #[serde(default)]
    pub unit: String,
    /// The hand it is about, or `base`; empty for every step.
    #[serde(default)]
    pub about: String,
    /// What a value says, the first that fits.
    #[serde(default)]
    pub means: Vec<Meaning>,
}

fn one() -> f64 {
    1.0
}

/// What a signal says between two bounds.
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Meaning {
    /// Fits from this value up.
    pub from: Option<f64>,
    /// Fits below this value.
    pub below: Option<f64>,
    /// In words: "closed on nothing".
    pub says: String,
}

/// The executor's skills the plan checks know: names, units and signs are the robot's own, so
/// each check runs only for a skill named here.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlanChecks {
    /// A turn on the spot, checked for side and angle.
    pub turn: Option<TurnSkill>,
    /// A straight walk, checked for direction and distance.
    pub walk: Option<WalkSkill>,
    /// The argument that names an arm, `left` or `right`, checked against the hand asked for.
    pub arm: Option<String>,
}

/// A turn on the spot.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TurnSkill {
    /// Its name in the catalog.
    pub skill: String,
    /// The argument with the angle in degrees.
    pub degrees: String,
    /// Positive degrees turn left (counterclockwise from above, as in ROS); `false` for a robot
    /// whose positive turns are to the right.
    #[serde(default = "yes")]
    pub positive_left: bool,
}

/// A straight walk.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WalkSkill {
    /// Its name in the catalog.
    pub skill: String,
    /// The argument with the distance in metres.
    pub metres: String,
    /// The argument with the way, `forward` or `backward`.
    pub direction: String,
    /// The longest walk one step makes, in metres: a longer one takes more steps.
    pub max_m: f64,
}

fn yes() -> bool {
    true
}

fn default_teleop_speed() -> [f64; 3] {
    [0.5, 0.3, 0.8]
}

fn default_replans() -> u32 {
    2
}

fn default_heartbeat_timeout() -> f64 {
    2.0
}

/// The world model's topics.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorldConfig {
    /// The occupancy grid (`nav_msgs/msg/OccupancyGrid`), drawn in the viewer.
    pub map: Option<TopicRef>,
    /// Rooms (`canopy_msgs/msg/RoomArray` or compatible).
    pub rooms: Option<TopicRef>,
    /// Objects (`canopy_msgs/msg/WorldObjectArray` or compatible).
    pub objects: Option<TopicRef>,
    /// What the camera has seen, as an occupancy grid (canopy's: 0 seen, 90 still to see, 99
    /// written off), drawn over the map while the building is explored.
    pub coverage: Option<TopicRef>,
    /// Where the robot has been (`nav_msgs/msg/Path`), drawn as a line.
    pub trail: Option<TopicRef>,
    /// canopy's `ObjectHistory` service: what happened to an object, for `recall` and for a
    /// failed mission's report.
    pub history: Option<String>,
    /// canopy's `GetApproachPose` service: where the robot can stand for a room, whose centre may
    /// be under a table, or for an object.
    pub approach: Option<String>,
    /// canopy's `GetView` service: a picture it kept, for `recall`.
    pub view: Option<String>,
    /// canopy's `ForgetViews` service: deletes its pictures, for `forget`.
    pub forget_views: Option<String>,
    /// canopy's `SearchViews` service: looks through its pictures for a thing the map does not
    /// hold, for `search_views`.
    pub search_views: Option<String>,
    /// canopy's `TellPlace` service: where a person says a thing is, for `tell_place`.
    pub tell_place: Option<String>,
    /// canopy's `ChangeReport` service: what is different since a time, for `changes`.
    pub change_report: Option<String>,
    /// canopy's `JudgeChange` service: whether a change it reported is so, for `changes`.
    pub judge_change: Option<String>,
    /// What keeps a moving thing in sight, for a robot that follows it.
    pub track: Option<TrackConfig>,
    /// What canopy calls this robot, when it serves several on one map (its `robots`): where this
    /// one can stand, what its cameras look at and whom it follows is then asked in its name.
    #[serde(default)]
    pub robot: String,
}

/// `[world] track`: who looks for a moving thing, and where its place comes out.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TrackConfig {
    /// canopy's `Track` service, asked again and again while the thing is followed.
    pub service: String,
    /// Where the thing is each time it is seen, as a `geometry_msgs/msg/PoseStamped` in the map
    /// frame.
    pub topic: String,
}

impl WorldConfig {
    /// The type of the `history` service.
    pub const HISTORY_TYPE: &str = "canopy_msgs/srv/ObjectHistory";
    /// The type of the `approach` service.
    pub const APPROACH_TYPE: &str = "canopy_msgs/srv/GetApproachPose";
    /// The type of the `view` service.
    pub const VIEW_TYPE: &str = "canopy_msgs/srv/GetView";
    /// The type of the `forget_views` service.
    pub const FORGET_TYPE: &str = "canopy_msgs/srv/ForgetViews";
    /// The type of the `search_views` service.
    pub const SEARCH_TYPE: &str = "canopy_msgs/srv/SearchViews";
    /// The type of the `tell_place` service.
    pub const TELL_TYPE: &str = "canopy_msgs/srv/TellPlace";
    /// The type of the `change_report` service.
    pub const CHANGES_TYPE: &str = "canopy_msgs/srv/ChangeReport";
    /// The type of the `judge_change` service.
    pub const JUDGE_TYPE: &str = "canopy_msgs/srv/JudgeChange";
    /// The type of the `track` service.
    pub const TRACK_TYPE: &str = "canopy_msgs/srv/Track";
}

/// What the viewer draws beyond the world model.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VizConfig {
    /// The path the navigation stack follows (`nav_msgs/msg/Path`, Nav2's `/plan`).
    pub plan: Option<TopicRef>,
    /// The `[look]` camera's `sensor_msgs/msg/CameraInfo`: with it, the frame is drawn in the world
    /// where the camera is, as a frustum, placed by TF from the base frame to the image's frame.
    pub camera_info: Option<TopicRef>,
    /// The robot's URDF, relative to the profile: the viewer draws the robot with it, posed by TF.
    /// `package://` meshes are found through `ROS_PACKAGE_PATH` or `AMENT_PREFIX_PATH`.
    pub urdf: Option<PathBuf>,
    /// More topics the viewer draws, as RViz would.
    #[serde(rename = "layer", default)]
    pub layers: Vec<LayerConfig>,
}

/// A topic the viewer draws in the world as RViz would.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LayerConfig {
    /// What the app's Layers list calls it.
    pub name: String,
    /// The topic.
    pub topic: String,
    /// Its message type, such as `nav_msgs/msg/Path`. A type the viewer has no drawing for is
    /// drawn by the poses and points its definition holds.
    #[serde(rename = "type")]
    pub msg_type: String,
    /// For a marker array, the namespaces to draw; all when empty.
    #[serde(default)]
    pub namespaces: Vec<String>,
    /// Starts hidden.
    #[serde(default)]
    pub hidden: bool,
    /// Its colour, `[r, g, b]`; one of the viewer's own otherwise.
    pub color: Option<[u8; 3]>,
    /// The heading the Layers tab lists it under, such as `Navigation`; one chosen by its type
    /// otherwise.
    pub group: Option<String>,
    /// How it is drawn where a type has more than one way: `costmap` for an occupancy grid of
    /// Nav2's costs, `axes` for poses, and for a point cloud `flat`, `height` or the name of the
    /// field that colours it.
    pub style: Option<String>,
    /// The shape each entry of a type without a drawing becomes; by its fields when left out.
    pub draw: Option<LayerShape>,
    /// The field that lists the entries, such as `tracks`: the first list with a pose or a point
    /// in it when left out, else the message itself.
    pub each: Option<String>,
    /// An entry's pose, position or list of points, such as `state.pose`.
    pub pose: Option<String>,
    /// An entry's size, a vector or one number, m.
    pub size: Option<String>,
    /// An entry's name.
    pub label: Option<String>,
}

/// A shape for what a message without a drawing of its own holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LayerShape {
    /// A dot at each place.
    Points,
    /// An arrow along each pose's x axis.
    Arrows,
    /// The three axes of each pose.
    Axes,
    /// Each entry's points joined.
    Lines,
    /// A box of each entry's size.
    Boxes,
    /// A ball of each entry's size.
    Spheres,
    /// Its name alone.
    Text,
}

/// A named place.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlaceConfig {
    /// The id plans use, such as `zone_a`.
    pub name: String,
    /// Other names people use for it.
    #[serde(default)]
    pub aliases: Vec<String>,
    /// The pose's frame.
    #[serde(default = "default_frame")]
    pub frame: String,
    /// Where the robot stands.
    pub pose: PlacePose,
    /// What the robot reaches from here that the world model may not know, such as a detector's
    /// name for an object: a step that needs the robot near one walks here first.
    #[serde(default)]
    pub near: Vec<String>,
}

fn default_frame() -> String {
    "map".to_owned()
}

/// A planar pose.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlacePose {
    /// Metres.
    pub x: f64,
    /// Metres.
    pub y: f64,
    /// Radians.
    #[serde(default)]
    pub yaw: f64,
}

/// The `[models]` table.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModelsRef {
    /// Path to `models.toml`.
    pub file: PathBuf,
}

/// A profile that cannot be used.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ProfileError {
    /// The file could not be read.
    #[error("cannot read {path}: {source}")]
    Read {
        /// The file.
        path: PathBuf,
        /// The underlying error.
        source: std::io::Error,
    },
    /// The TOML does not match the schema.
    #[error("invalid profile {path}: {source}")]
    Parse {
        /// The file.
        path: PathBuf,
        /// The parse error.
        source: toml::de::Error,
    },
    /// Two tools, places or cameras share a name.
    #[error("duplicate {kind} `{name}`")]
    Duplicate {
        /// `tool`, `place` or `camera`.
        kind: &'static str,
        /// The repeated name.
        name: String,
    },
    /// Settings that cannot work together.
    #[error("{0}")]
    Invalid(String),
}

impl Profile {
    /// Loads and checks a profile.
    ///
    /// # Errors
    ///
    /// Unreadable files, schema errors and duplicate names.
    pub fn load(path: &Path) -> Result<Self, ProfileError> {
        let text = std::fs::read_to_string(path).map_err(|source| ProfileError::Read {
            path: path.to_path_buf(),
            source,
        })?;
        Self::from_toml(&text, path)
    }

    /// A profile from its TOML text, as the file at `path` would load: relative paths in it are
    /// relative to `path`'s folder.
    ///
    /// # Errors
    ///
    /// [`ProfileError::Parse`] or a duplicate name.
    pub fn from_toml(text: &str, path: &Path) -> Result<Self, ProfileError> {
        let mut profile: Self = toml::from_str(text).map_err(|source| ProfileError::Parse {
            path: path.to_path_buf(),
            source,
        })?;
        profile.dir = path.parent().map(Path::to_path_buf).unwrap_or_default();
        profile.check()?;
        Ok(profile)
    }

    /// What the world model calls this robot, `[world] robot`: empty when it has but one.
    #[must_use]
    pub fn named_to_world(&self) -> &str {
        self.world.as_ref().map_or("", |world| &world.robot)
    }

    /// Refuses a name NervROS itself sends to that the hard deny list forbids: these come from
    /// the profile, past every tool's check, and a typo such as a heartbeat named `rt/lowcmd`
    /// would otherwise go out.
    fn check_sent(&self) -> Result<(), ProfileError> {
        let mut sent: Vec<&str> = self.ros.open_goals.iter().map(String::as_str).collect();
        if let Some(m) = &self.mission {
            sent.extend([m.execute.as_str(), &m.validate, &m.catalog, &m.stop]);
            let optional = [
                &m.pause,
                &m.checkpoint,
                &m.preview,
                &m.define_skill,
                &m.forget_skill,
                &m.heartbeat,
                &m.teleop,
                &m.teleop_cmd,
                &m.lend,
            ];
            sent.extend(optional.into_iter().flatten().map(String::as_str));
        }
        let deny = crate::guard::default_hard_deny();
        let denied = sent.into_iter().find(|name| {
            let name =
                crate::guard::canonical_ros_name(name).unwrap_or_else(|_| (*name).to_owned());
            deny.iter().any(|p| crate::guard::glob_match(p, &name))
        });
        match denied {
            Some(name) => Err(ProfileError::Invalid(format!(
                "`{name}` is on the hard deny list, which NervROS never sends to"
            ))),
            None => Ok(()),
        }
    }

    /// The arm's speed shares and the flight recorder's window and rates.
    fn check_rates(&self) -> Result<(), ProfileError> {
        // MoveIt takes a scaling outside (0, 1] as its own default speed.
        if let Some(m) = &self.moveit
            && !(m.max_scaling.is_finite()
                && m.max_scaling <= 1.0
                && m.scaling > 0.0
                && m.scaling <= m.max_scaling)
        {
            return Err(ProfileError::Invalid(
                "[moveit] scaling is above 0 and at most max_scaling, which is at most 1"
                    .to_owned(),
            ));
        }
        if let Some(i) = &self.incidents {
            let positive = |v: f64| v.is_finite() && v > 0.0;
            if !positive(i.window_s) || i.watch.iter().any(|w| !positive(w.min_hz)) {
                return Err(ProfileError::Invalid(
                    "[incidents] window_s and each watch's min_hz are finite and above 0"
                        .to_owned(),
                ));
            }
        }
        Ok(())
    }

    /// The zones' names are unique and each zone and speed usable, within the speeds allowed.
    fn check_zones(&self) -> Result<(), ProfileError> {
        let g = &self.geofence;
        let top_ok = g.top_speed_mps.is_none_or(|t| t.is_finite() && t > 0.0);
        if !(1.0..=99.0).contains(&g.slowest_percent) || !top_ok {
            return Err(ProfileError::Invalid(
                "[geofence] slowest_percent is 1 to 99, top_speed_mps above 0".to_owned(),
            ));
        }
        let mut seen = std::collections::BTreeSet::new();
        for z in &self.geofence.zones {
            if !seen.insert(z.name.to_lowercase()) {
                return Err(ProfileError::Duplicate {
                    kind: "zone",
                    name: z.name.clone(),
                });
            }
            let zone = crate::zones::Zone::from(z);
            let speed = match (z.slow, z.keep_in) {
                (Some(_), true) => Err("a keep-in zone has no speed".to_owned()),
                (Some(limit), false) => {
                    limit.check(self.geofence.slowest_percent, self.geofence.top_speed_mps)
                }
                (None, _) => Ok(()),
            };
            zone.check().and(speed).map_err(|why| {
                ProfileError::Invalid(format!("[[geofence.zone]] `{}`: {why}", z.name))
            })?;
        }
        Ok(())
    }

    /// The executor's section: a deadman it can keep, and arms lent only to an agent that beats.
    fn check_mission(&self) -> Result<(), ProfileError> {
        // The executor reads a timeout of zero or less as "no deadman", and NaN reaches it as one.
        if let Some(m) = &self.mission
            && !(m.heartbeat_timeout_s.is_finite() && m.heartbeat_timeout_s > 0.0)
        {
            return Err(ProfileError::Invalid(format!(
                "[mission] heartbeat_timeout_s must be a number of seconds above 0, not {}",
                m.heartbeat_timeout_s
            )));
        }
        // The executor takes lent arms back once their borrower's beats stop: with none, every
        // arm move NervROS makes would be cut off within seconds.
        if let Some(m) = &self.mission
            && m.lend.is_some()
            && m.heartbeat.is_none()
        {
            return Err(ProfileError::Invalid(
                "[mission] lend needs heartbeat: the executor takes the arms back from a borrower \
                 it hears no heartbeat from"
                    .to_owned(),
            ));
        }
        for signal in self.mission.iter().flat_map(|m| &m.signals) {
            let bounds = signal.means.iter().flat_map(|m| [m.from, m.below]);
            let mut numbers = bounds.flatten().chain([signal.scale]);
            if !numbers.all(f64::is_finite) {
                return Err(ProfileError::Invalid(format!(
                    "[[mission.signal]] `{}`: scale, from and below are finite numbers",
                    signal.name
                )));
            }
        }
        Ok(())
    }

    fn check(&self) -> Result<(), ProfileError> {
        self.check_mission()?;
        // At zero the agent would refuse every call, or every approval would expire at once.
        let b = &self.policy.budgets;
        if b.model_calls == 0
            || b.tool_calls == 0
            || b.wall_time.is_zero()
            || self.policy.approval_ttl.is_zero()
            || self.policy.question_ttl.is_zero()
        {
            return Err(ProfileError::Invalid(
                "[policy] budgets (model_calls, tool_calls, wall_time), approval_ttl and \
                 question_ttl must be above 0"
                    .to_owned(),
            ));
        }
        let mut seen = std::collections::BTreeSet::new();
        for t in &self.tools {
            if !seen.insert(t.name.as_str()) {
                return Err(ProfileError::Duplicate {
                    kind: "tool",
                    name: t.name.clone(),
                });
            }
        }
        // As every lookup finds a place: by its words, case aside, the first that matches.
        for (i, p) in self.places.iter().enumerate() {
            if self.places[..i]
                .iter()
                .any(|q| crate::tools::places::same_words(&q.name, &p.name))
            {
                return Err(ProfileError::Duplicate {
                    kind: "place",
                    name: p.name.clone(),
                });
            }
        }
        self.check_zones()?;
        self.check_rates()?;
        self.check_sent()?;
        if let Some(k) = &self.keyframes {
            let sane = |v: f64, most: f64| v.is_finite() && v > 0.0 && v <= most;
            if !sane(k.period_s, 3600.0) || !sane(k.keep_h, 24.0 * 30.0) || k.edge_px < 64 {
                return Err(ProfileError::Invalid(
                    "[keyframes] period_s is above 0 and at most 3600, keep_h above 0 and at most \
                     720, edge_px at least 64"
                        .to_owned(),
                ));
            }
            if self.look.is_none() {
                return Err(ProfileError::Invalid(
                    "[keyframes] needs [look]: it keeps the frames of its cameras".to_owned(),
                ));
            }
        }
        let masks = self
            .nav2
            .as_ref()
            .is_some_and(|n| n.keepout_mask.is_some() || n.speed_zones.is_some());
        if masks && self.world.as_ref().is_none_or(|w| w.map.is_none()) {
            return Err(ProfileError::Invalid(
                "[nav2] keepout_mask and speed_zones need [world] map: a mask is drawn on the \
                 map's grid"
                    .to_owned(),
            ));
        }
        for layer in self.viz.iter().flat_map(|v| &v.layers) {
            let named = layer.msg_type.parse::<rosidl_schema::TypeName>();
            if !named.is_ok_and(|n| n.kind == rosidl_schema::Kind::Msg) {
                return Err(ProfileError::Invalid(format!(
                    "[[viz.layer]] `{}`: `{}` is no message type, such as nav_msgs/msg/Path",
                    layer.name, layer.msg_type
                )));
            }
        }
        if let Some(look) = &self.look
            && look.cameras.contains_key(&look.name)
        {
            return Err(ProfileError::Duplicate {
                kind: "camera",
                name: look.name.clone(),
            });
        }
        if let Some(segment) = &self.segment {
            if self.look.is_none() {
                return Err(ProfileError::Invalid(
                    "[segment] needs [look]'s cameras".to_owned(),
                ));
            }
            if segment.backend == SegmentBackend::Service && segment.service.is_none() {
                return Err(ProfileError::Invalid(
                    "[segment] backend = \"service\" needs `service`".to_owned(),
                ));
            }
        }
        Ok(())
    }

    /// The folder the profile was read from.
    #[must_use]
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// The robot's hands, a left and a right one unless `[mission]` names others.
    #[must_use]
    pub fn hands(&self) -> Hands {
        self.mission
            .as_ref()
            .map(|m| m.hands.clone())
            .unwrap_or_default()
    }

    /// A path from the profile, resolved against its directory; `~/` means home.
    #[must_use]
    pub fn resolve(&self, path: &Path) -> PathBuf {
        let path = crate::secret::expand_home(path);
        if path.is_absolute() {
            path
        } else {
            self.dir.join(path)
        }
    }
}

/// Reads `"5s"`, `"250ms"`, `"2m"` or a bare number of seconds.
///
/// # Errors
///
/// Any other text.
pub fn duration<'de, D: Deserializer<'de>>(de: D) -> Result<Duration, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum Raw {
        Secs(f64),
        Text(String),
    }
    let secs = match Raw::deserialize(de)? {
        Raw::Secs(s) => s,
        Raw::Text(t) => parse_duration(&t)
            .ok_or_else(|| serde::de::Error::custom(format!("bad duration `{t}`")))?,
    };
    Duration::try_from_secs_f64(secs).map_err(serde::de::Error::custom)
}

fn parse_duration(text: &str) -> Option<f64> {
    let text = text.trim();
    let (number, scale) = if let Some(n) = text.strip_suffix("ms") {
        (n, 0.001)
    } else if let Some(n) = text.strip_suffix('s') {
        (n, 1.0)
    } else if let Some(n) = text.strip_suffix('m') {
        (n, 60.0)
    } else {
        (text, 1.0)
    };
    number
        .trim()
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite() && *v >= 0.0)
        .map(|v| v * scale)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_durations() {
        assert_eq!(parse_duration("5s"), Some(5.0));
        assert_eq!(parse_duration("250ms"), Some(0.25));
        assert_eq!(parse_duration("2m"), Some(120.0));
        assert_eq!(parse_duration("1.5"), Some(1.5));
        assert_eq!(parse_duration("-1s"), None);
        assert_eq!(parse_duration("soon"), None);
    }

    fn check(text: &str) -> Result<(), ProfileError> {
        toml::from_str::<Profile>(text).unwrap().check()
    }

    const BASE: &str = "[robot]\nname = \"r\"\n[models]\nfile = \"m.toml\"\n";
    const LOOK: &str = "[look]\nname = \"chest\"\nimage = \"/chest\"\n\
        detections = { topic = \"/d\", type = \"canopy_msgs/msg/InstanceMaskArray\" }\n";

    #[test]
    fn a_keep_in_zone_has_no_speed() {
        let zone = "[[geofence.zone]]\nname = \"site\"\npolygon = [[0, 0], [10, 0], [10, 10]]\n";
        assert!(check(&format!("{BASE}{zone}keep_in = true\n")).is_ok());
        let slow = format!("{BASE}{zone}keep_in = true\nslow = {{ percent = 50 }}\n");
        assert!(check(&slow).is_err_and(|e| e.to_string().contains("no speed")));
    }

    #[test]
    fn arms_are_lent_only_to_an_agent_that_beats() {
        let mission = "[mission]\nexecute = \"/e\"\nvalidate = \"/v\"\ncatalog = \"/c\"\n\
            stop = \"/s\"\nstate = \"/st\"\nlend = \"/l\"\n";
        let lone = format!("{BASE}{mission}");
        assert!(check(&lone).is_err_and(|e| e.to_string().contains("lend needs heartbeat")));
        let beating = format!("{BASE}{mission}heartbeat = \"/h\"\n");
        assert!(check(&beating).is_ok());
    }

    #[test]
    fn cameras_segment_and_layers_are_checked() {
        let text = format!("{BASE}{LOOK}[look.cameras.head]\nimage = \"/head\"\n");
        let profile: Profile = toml::from_str(&text).unwrap();
        let names: Vec<String> = profile
            .look
            .unwrap()
            .all_cameras()
            .into_iter()
            .map(|(n, _)| n)
            .collect();
        assert_eq!(names, ["chest", "head"]);
        let twice = format!("{BASE}{LOOK}[look.cameras.chest]\nimage = \"/other\"\n");
        assert!(matches!(
            check(&twice),
            Err(ProfileError::Duplicate { kind: "camera", .. })
        ));
        let blind = format!("{BASE}[segment]\n");
        assert!(
            check(&blind)
                .unwrap_err()
                .to_string()
                .contains("needs [look]")
        );
        let no_service = format!("{BASE}{LOOK}[segment]\nbackend = \"service\"\n");
        assert!(
            check(&no_service)
                .unwrap_err()
                .to_string()
                .contains("needs `service`")
        );
        let fine = format!("{BASE}{LOOK}[segment]\nservice = \"/segmenter/segment\"\n");
        assert!(check(&fine).is_ok());
        let layer =
            |lines: &str| format!("{BASE}[[viz.layer]]\nname = \"L\"\ntopic = \"/l\"\n{lines}");
        let odd = check(&layer("type = \"PointCloud2\"\n")).unwrap_err();
        assert!(odd.to_string().contains("is no message type"), "{odd}");
        let own =
            "type = \"my_msgs/msg/Tracks\"\ndraw = \"boxes\"\neach = \"tracks\"\nlabel = \"id\"\n";
        assert!(check(&layer(own)).is_ok(), "a type of another project");
    }

    #[test]
    fn the_example_profile_loads() {
        let path =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../profiles/example/nervros.toml");
        let profile = Profile::load(&path).unwrap();
        assert_eq!(profile.robot.name, "Example robot");
        assert!(
            profile
                .resolve(&profile.models.file)
                .ends_with("profiles/example/models.toml")
        );
        assert!(!profile.tools.is_empty());
    }
}
