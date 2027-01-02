//! Assembles a running agent from a profile and a robot port: the model layer, schemas, guard,
//! tools and the session. The CLI and the GUI both start here.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use nervros_ros::RobotPort;
use tokio::task::JoinHandle;

use crate::builtins::{ListPlaces, RobotState, Stop};
use crate::context::system_prompt;
use crate::guard::Guard;
use crate::integrations::Integrations;
use crate::llm::Llm;
use crate::look::LookTool;
use crate::memory::{ForgetTool, Kept, MemoryTool, Recall, Records, WorldMemory};
use crate::mission::Missions;
use crate::mission::rules::RuleTool;
use crate::profile::Profile;
use crate::providers::ModelsConfig;
use crate::providers::router::{PrivacyMode, Router};
use crate::schemas::RosidlSchemas;
use crate::segment::SegmentTool;
use crate::session::{Session, SessionConfig};
use crate::tools::{Registry, SchemaSource, Tool};
use crate::vision::{Cameras, SnapshotStore};

/// A running agent.
pub struct Agent {
    /// The conversation.
    pub session: Session,
    /// The profile it runs.
    pub profile: Profile,
    /// The guard, for arming state.
    pub guard: Arc<Guard>,
    /// The robot.
    pub robot: Arc<dyn RobotPort>,
    /// Marked images by snapshot id.
    pub snapshots: Arc<SnapshotStore>,
    /// The model layer, for quota display.
    pub llm: Arc<Llm>,
    /// Tool names, in order.
    pub tools: Vec<String>,
    /// The world editor, when the profile names one.
    pub editor: Option<Arc<crate::editor::EditorClient>>,
    /// What the robot remembers: the operator's notes for the window's list, and the rest.
    pub memory: Arc<Records>,
    /// Missions run again and again, when the robot has an executor.
    pub schedules: Option<Arc<crate::schedule::Schedules>>,
    /// Missions, when the robot has an executor: their ledger is the window's history.
    pub missions: Option<Arc<Missions>>,
    /// What the MCP servers brought, for the doctor.
    pub mcp: Vec<crate::doctor::Check>,
    /// What the operator should hear as the session starts, before anything subscribes to it: a
    /// provider without its key, an MCP server that did not connect.
    pub notices: Vec<String>,
    /// Requests the last session ended waiting on the operator for, to offer again.
    pub unanswered: Vec<crate::session::Unanswered>,
    /// The keep-out zones, for what draws them.
    pub zones: Arc<crate::zones::Zones>,
    /// The named places, the profile's and the operator's, for the window's list.
    pub places: Arc<crate::places::Places>,
    /// Programs and searches the operator approved once, for the window's list and its Stop.
    pub jobs: Arc<crate::job::Jobs>,
    /// The programs kept by name, when the robot has an executor to run them.
    pub programs: Option<Arc<crate::program::Store>>,
    /// What went wrong, investigated, for the Doctor tab.
    pub incidents: Arc<crate::incident::Investigator>,
    /// Fixes proposed after a step failed again, for the Inbox tab.
    pub inbox: Option<Arc<crate::mission::inbox::Inbox>>,
    /// The robot's stacks, Nav2's and MoveIt's, for the Robot tab.
    pub integrations: Arc<Integrations>,
    /// The definitions of the robot's messages, for the viewer, which reads their bytes.
    pub interfaces: Arc<rosidl_schema::Registry>,
}

impl std::fmt::Debug for Agent {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Agent")
            .field("robot", &self.profile.robot.name)
            .field("tools", &self.tools)
            .finish_non_exhaustive()
    }
}

/// Why an agent could not start.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum StartError {
    /// The profile.
    #[error(transparent)]
    Profile(#[from] crate::profile::ProfileError),
    /// The models file.
    #[error(transparent)]
    Models(#[from] crate::providers::ConfigError),
    /// Interface files.
    #[error("interface files: {0}")]
    Schemas(#[from] rosidl_schema::Error),
    /// A tool.
    #[error(transparent)]
    Tool(#[from] crate::tools::RegistryError),
    /// The camera subscription for `look`.
    #[error("look: {0}")]
    Look(nervros_ros::RosError),
    /// The ROS environment does not match the profile.
    #[error("{0}")]
    Environment(String),
    /// The ROS node.
    #[error("starting the ROS node: {0}")]
    Ros(nervros_ros::RosError),
    /// A `[[policy.rule]]` that could never apply.
    #[error("{0}")]
    Rule(String),
    /// Something to leave out that the agent does not have, or must keep.
    #[error("cannot leave out `{0}`: {1}")]
    Without(String, &'static str),
    /// The session log.
    #[error("opening the session log: {0}")]
    Log(std::io::Error),
    /// Another NervROS runs this robot.
    #[error("{0}")]
    Busy(String),
}

/// Where the quota ledger and session logs live: `$XDG_STATE_HOME/nervros`, else
/// `~/.local/state/nervros`.
#[must_use]
pub fn state_dir() -> PathBuf {
    std::env::var_os("XDG_STATE_HOME").map_or_else(
        || crate::secret::expand_home(Path::new("~/.local/state/nervros")),
        |d| PathBuf::from(d).join("nervros"),
    )
}

/// Waits until discovery stops adding to the graph, at most `most`. A node that has just started
/// sees only part of it for seconds: over UDP a one-shot command saw 40 of 150 topics after 2 s.
pub async fn settled(robot: &dyn RobotPort, most: std::time::Duration) {
    use std::time::Duration;
    const POLL: Duration = Duration::from_millis(250);
    // Unchanged this long: discovery adds a participant's names in bursts, a few hundred ms apart.
    const STEADY: u32 = 6;
    let deadline = tokio::time::Instant::now() + most;
    let (mut last, mut steady) = (None, 0);
    while tokio::time::Instant::now() < deadline {
        // A robot that cannot list its graph has nothing to wait for.
        let Ok(g) = robot.graph_detail().await else {
            return;
        };
        let size = Some((g.topics.len(), g.services.len(), g.nodes.len()));
        steady = if size == last { steady + 1 } else { 0 };
        if steady >= STEADY {
            return;
        }
        last = size;
        tokio::time::sleep(POLL).await;
    }
}

/// Starts the ROS node after checking the environment matches the profile; the environment
/// decides, because ROS reads it when the node starts.
///
/// # Errors
///
/// [`StartError::Environment`] on a mismatch, [`StartError::Ros`] if the node cannot start.
#[cfg(feature = "rcl")]
pub fn connect(profile: &Profile) -> Result<Arc<dyn RobotPort>, StartError> {
    use crate::profile::Transport;
    let domain = std::env::var("ROS_DOMAIN_ID")
        .ok()
        .and_then(|d| d.parse::<u32>().ok())
        .unwrap_or(0);
    if domain != profile.ros.domain_id {
        return Err(StartError::Environment(format!(
            "ROS_DOMAIN_ID is {domain} but the profile says {}; export it before starting",
            profile.ros.domain_id
        )));
    }
    let udp = std::env::var("FASTDDS_BUILTIN_TRANSPORTS").is_ok_and(|t| t == "UDPv4");
    if profile.ros.transport == Transport::Udp && !udp {
        return Err(StartError::Environment(
            "the profile wants UDP only; export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
             (NERVROS_UDP_ONLY=1 with scripts/ros-env.sh)"
                .to_owned(),
        ));
    }
    let config = nervros_ros::R2rConfig {
        node_name: profile.ros.node_name.clone(),
        use_sim_time: profile.ros.use_sim_time,
        ..nervros_ros::R2rConfig::default()
    };
    Ok(Arc::new(
        nervros_ros::R2rPort::start(config).map_err(StartError::Ros)?,
    ))
}

/// How long start-up waits for the executor's latched `RobotState`.
const ORPHAN_WAIT: std::time::Duration = std::time::Duration::from_secs(5);

/// What to tell the operator when the robot is running a mission this session did not start.
fn orphan_notice(state: &serde_json::Value) -> Option<String> {
    let id = state["mission_id"].as_str().filter(|id| !id.is_empty())?;
    let step = state["mission_step"]
        .as_str()
        .filter(|s| !s.is_empty())
        .map_or_else(String::new, |s| format!(", at {s}"));
    Some(format!(
        "The robot is running mission {id}{step}, started before this session. It carries on \
         unwatched until it ends; Stop ends it now."
    ))
}

/// What seeing set up beyond its tools: the world editor's client, for the app, and the camera
/// check of a mission's end, for the missions.
struct Seeing {
    editor: Option<Arc<crate::editor::EditorClient>>,
    vision: Option<crate::mission::camera::Vision>,
    /// The cameras, for the watches on what they show.
    cameras: Option<Arc<Cameras>>,
    /// Their frames kept as the view changes, for `when`.
    keyframes: Option<Arc<crate::vision::Keyframes>>,
}

/// `look`, `point`, `segment` and the world editor's tools, as the profile has them.
fn seeing_tools(
    profile: &Profile,
    robot: &Arc<dyn RobotPort>,
    (llm, ledger): (&Arc<Llm>, &Path),
    (snapshots, kept): (&Arc<SnapshotStore>, Option<Arc<dyn crate::asks::Pictures>>),
    registry: &mut Registry,
) -> Result<Seeing, StartError> {
    let robot = Arc::clone(robot);
    let snapshots = Arc::clone(snapshots);
    let llm = Arc::clone(llm);
    let mut seen_by = None;
    let mut looked_by = None;
    if let Some(look) = profile.look.clone() {
        let cameras =
            Cameras::start(&look, profile.named_to_world(), &robot).map_err(StartError::Look)?;
        seen_by = Some(Arc::clone(&cameras));
        let look_tool = Arc::new(LookTool::new(
            Arc::clone(&cameras),
            Arc::clone(&robot),
            Arc::clone(&snapshots),
        ));
        looked_by = Some(Arc::clone(&look_tool));
        registry.add(look_tool)?;
        // Pointing asks the models that outline, a skill few models have.
        if !llm.router().config().roles.segment.is_empty() {
            let pointer = Arc::clone(&llm) as Arc<dyn crate::segment::Outliner>;
            registry.add(Arc::new(crate::point::PointTool::new(
                Arc::clone(&cameras),
                Arc::clone(&robot),
                Arc::clone(&snapshots),
                pointer,
            )))?;
        }
        if let Some(segment) = profile.segment.clone() {
            let outliner = Arc::clone(&llm) as Arc<dyn crate::segment::Outliner>;
            registry.add(Arc::new(SegmentTool::new(
                segment,
                cameras,
                Arc::clone(&robot),
                Arc::clone(&snapshots),
                Some(outliner),
            )))?;
        }
    }
    let editor = match &profile.editor {
        Some(config) => Some(Arc::new(
            crate::editor::EditorClient::new(config).map_err(StartError::Environment)?,
        )),
        None => None,
    };
    if let Some(editor) = &editor {
        for tool in crate::editor::tools(editor, kept, &robot, &snapshots) {
            registry.add(tool)?;
        }
    }
    let keyframes = seen_by
        .as_ref()
        .zip(profile.keyframes.clone())
        .and_then(|(c, config)| {
            let dir = keyframes_dir(profile, ledger.parent()?);
            let on = (Arc::clone(&robot), profile.ros.map_frame.clone());
            Some(crate::vision::Keyframes::start(
                config,
                Arc::clone(c),
                on,
                dir,
            ))
        });
    let cameras = seen_by.clone();
    let vision = seen_by
        .zip(looked_by)
        .map(|(cameras, look)| crate::mission::camera::Vision {
            look,
            cameras,
            seer: Arc::clone(&llm) as Arc<dyn crate::look::Seer>,
            scene_check: !llm.router().config().roles.scene_check.is_empty(),
        });
    Ok(Seeing {
        editor,
        vision,
        cameras,
        keyframes,
    })
}

/// The improvement inbox, when the robot has missions and the `plan` role models to draft fixes;
/// a fix calls one of the agent's own tools, so it is made once they are all known.
fn improvement_inbox(
    profile: &Profile,
    ledger: &Path,
    llm: &Arc<Llm>,
    registry: &Registry,
    missions: Option<&Arc<Missions>>,
) -> Option<Arc<crate::mission::inbox::Inbox>> {
    let missions = missions?;
    if llm.router().config().roles.plan.is_empty() {
        return None;
    }
    let fixes = crate::mission::inbox::FIXES
        .iter()
        .filter_map(|fix| registry.get(fix.tool).map(|t| t.spec().into_owned()))
        .collect();
    let drafter = Arc::clone(llm) as Arc<dyn crate::mission::inbox::Drafter>;
    let inbox =
        crate::mission::inbox::Inbox::new(robot_file(profile, ledger, "inbox"), fixes, drafter);
    missions.use_inbox(Arc::clone(&inbox));
    Some(inbox)
}

/// `robot_state`, and the generic ROS tools the profile lists.
fn robot_tools(
    profile: &Profile,
    robot: &Arc<dyn RobotPort>,
    (schemas, guard): (&Arc<dyn SchemaSource>, &Arc<Guard>),
    goals: Arc<crate::integrations::Goals>,
    registry: &mut Registry,
) -> Result<(), StartError> {
    registry.add(Arc::new(RobotState::new(
        profile,
        Arc::clone(robot),
        Arc::clone(guard),
    )))?;
    if let Some(config) = &profile.ros_tools {
        for tool in crate::ros_tools::tools(config, robot, (schemas, guard), Some(goals)) {
            registry.add(tool)?;
        }
    }
    Ok(())
}

/// What the cameras give beyond `look`: watches on what they show, and `when` over the frames
/// they kept, which the world model's history narrows.
fn camera_memory(
    (profile, seeing): (&Profile, &Seeing),
    (llm, snapshots): (&Arc<Llm>, &Arc<SnapshotStore>),
    (watches, world): (&crate::watch::Watches, &WorldMemory),
    registry: &mut Registry,
) -> Result<(), StartError> {
    let seer = Arc::clone(llm) as Arc<dyn crate::look::Seer>;
    if let Some(cameras) = &seeing.cameras {
        watches.see_through(Arc::clone(cameras), Arc::clone(&seer));
    }
    if let Some((keyframes, config)) = seeing.keyframes.as_ref().zip(profile.keyframes.as_ref()) {
        registry.add(Arc::new(crate::tools::when::WhenTool::new(
            Arc::clone(keyframes),
            seer,
            Arc::clone(snapshots),
            world.clone(),
            config.keep_h,
        )))?;
    }
    Ok(())
}

/// Where the places the operator tagged are kept, in `state`.
#[must_use]
pub fn places_file(profile: &Profile, state: &Path) -> Option<PathBuf> {
    robot_file(profile, &state.join("ledger"), "places")
}

/// `list_places`, `tag_place` and `forget_place`, over the profile's places and the ones remembered
/// beside the quota ledger, one file per robot.
fn place_tools(
    profile: &Profile,
    robot: &Arc<dyn RobotPort>,
    ledger: &Path,
    registry: &mut Registry,
) -> Result<Arc<crate::places::Places>, StartError> {
    let file = robot_file(profile, ledger, "places");
    let places = crate::places::Places::new(profile, file);
    registry.add(Arc::new(ListPlaces::new(
        profile,
        Arc::clone(&places),
        Arc::clone(robot),
    )))?;
    registry.add(Arc::new(crate::places::TagPlace::new(
        profile,
        Arc::clone(&places),
        Arc::clone(robot),
    )))?;
    registry.add(Arc::new(crate::places::ForgetPlace::new(Arc::clone(
        &places,
    ))))?;
    Ok(places)
}

/// What runs missions: the port missions go through and its `[mission]` config. With native
/// motions it is the composite executor, the robot's executor (if any) and the natives together.
type MissionPort = (Arc<dyn RobotPort>, Option<crate::profile::MissionConfig>);

/// The zones, the profile's and the operator's, kept beside the places: the guard checks every
/// pose goal and plan against them. And the robot's stacks, Nav2's and MoveIt's, which read them
/// too, with their tools, and what runs missions.
fn zone_and_stack_tools(
    profile: &Profile,
    (robot, schemas): (&Arc<dyn RobotPort>, &Arc<dyn SchemaSource>),
    (ledger, places, guard, llm): (&Path, &Arc<crate::places::Places>, &Arc<Guard>, &Arc<Llm>),
    registry: &mut Registry,
) -> Result<(Arc<crate::zones::Zones>, Arc<Integrations>, MissionPort), StartError> {
    let zones = crate::zones::Zones::new(profile, robot_file(profile, ledger, "zones"));
    let hands = profile.mission.as_ref();
    let hands = hands.map(|m| (m.state.clone(), m.hands.clone()));
    zones.follow(Arc::clone(robot), profile, hands);
    guard.set_zones(Arc::clone(&zones));
    registry.add(Arc::new(crate::zones::GeofenceTool::new(
        profile,
        Arc::clone(&zones),
        Arc::clone(places),
        Arc::clone(robot),
    )))?;
    let integrations = Integrations::start(&crate::integrations::Parts {
        profile,
        robot,
        zones: &zones,
        places,
        ledger,
        llm,
        schemas,
    });
    for tool in integrations.tools() {
        registry.add(tool)?;
    }
    let natives = integrations.natives();
    let port: MissionPort = if natives.is_empty() {
        (Arc::clone(robot), profile.mission.clone())
    } else {
        let real = profile.mission.clone();
        let config = crate::mission::composite::config(real.as_ref());
        let composite = crate::mission::composite::Composite::new(Arc::clone(robot), real, natives)
            .with_goals(integrations.goals());
        (Arc::new(composite), Some(config))
    };
    Ok((zones, integrations, port))
}

/// `stop`, which cancels what the robot's stacks and its executor run.
fn stop_tool(
    (port, mission): &MissionPort,
    integrations: &Arc<Integrations>,
    registry: &mut Registry,
) -> Result<Arc<dyn Tool>, StartError> {
    let halts = Arc::clone(integrations);
    let stop: Arc<dyn Tool> = Arc::new(Stop::new(Arc::clone(port), mission.clone(), halts));
    registry.add(Arc::clone(&stop))?;
    Ok(stop)
}

/// `memory`, `recall` and `forget`, over every record the robot keeps, and what the world model
/// can say of the past.
fn memory_tools(
    records: Records,
    (snapshots, schemas): (&Arc<SnapshotStore>, &dyn SchemaSource),
    registry: &mut Registry,
) -> Result<RobotMemory, StartError> {
    let records = Arc::new(records);
    let notebook = Arc::clone(&records.kept.notebook);
    let journal = Arc::clone(&records.kept.journal);
    registry.add(Arc::new(MemoryTool::new(notebook, journal)))?;
    registry.add(Arc::new(Recall::new(
        Arc::clone(&records),
        Arc::clone(snapshots),
    )))?;
    for tool in crate::memory::world_tools(&records, snapshots, schemas) {
        registry.add(tool)?;
    }
    let forget = ForgetTool::new(Arc::clone(&records));
    registry.add(Arc::clone(&forget) as Arc<dyn Tool>)?;
    Ok(RobotMemory {
        records,
        forget,
        writers: Mutex::default(),
    })
}

/// The robot's records, and what writes them while a session runs.
struct RobotMemory {
    records: Arc<Records>,
    forget: Arc<ForgetTool>,
    /// They hold the records weakly and end with them.
    writers: Mutex<Vec<JoinHandle<()>>>,
}

impl RobotMemory {
    /// Writes what `session` says and where `robot` stands from now on.
    fn attach(
        &self,
        session: &crate::session::SessionHandle,
        (robot, profile): (&Arc<dyn RobotPort>, &Profile),
    ) {
        self.forget.attach(session.clone());
        let journal = &self.records.kept.journal;
        crate::lock(&self.writers).extend([
            journal.follow(session.subscribe()),
            journal.track(Arc::clone(robot), profile),
        ]);
    }
}

/// `<kind>/<robot>.json` beside the quota ledger: what this robot keeps across sessions.
pub(crate) fn robot_file(profile: &Profile, ledger: &Path, kind: &str) -> Option<PathBuf> {
    ledger.parent().map(|dir| {
        let name = Some(crate::places::slug(&profile.robot.name))
            .filter(|n| !n.is_empty())
            .unwrap_or_else(|| "robot".into());
        dir.join(kind).join(format!("{name}.json"))
    })
}

/// Where a robot's proposed fixes live under the state folder `state`.
#[must_use]
pub fn inbox_file(profile: &Profile, state: &Path) -> PathBuf {
    robot_file(profile, &state.join("quota.json"), "inbox")
        .unwrap_or_else(|| state.join("inbox").join("robot.json"))
}

/// Where a robot's goals live under the state folder `state`.
#[must_use]
pub fn goals_file(profile: &Profile, state: &Path) -> PathBuf {
    robot_file(profile, &state.join("quota.json"), "goals")
        .unwrap_or_else(|| state.join("goals").join("robot.json"))
}

/// Where a robot's memory lives under the state folder `state`: its missions, its journal and the
/// operator's notes.
#[must_use]
pub fn memory_file(profile: &Profile, state: &Path) -> PathBuf {
    memory_notes(profile, state).with_extension("sqlite3")
}

/// Where an earlier NervROS kept a robot's notes.
fn memory_notes(profile: &Profile, state: &Path) -> PathBuf {
    robot_file(profile, &state.join("quota.json"), "memory")
        .unwrap_or_else(|| state.join("memory").join("robot.json"))
}

/// Opens a robot's memory under the state folder `state`, taking over the mission ledger and the
/// notes that an earlier NervROS kept in files of their own.
///
/// # Errors
///
/// The file cannot be opened.
pub fn open_memory(profile: &Profile, state: &Path) -> rusqlite::Result<Kept> {
    let ledger = robot_file(profile, &state.join("quota.json"), "missions")
        .unwrap_or_else(|| state.join("missions").join("robot.json"))
        .with_extension("sqlite3");
    let notes = memory_notes(profile, state);
    Kept::open(&memory_file(profile, state), &ledger, &notes)
}

/// The programs a robot keeps by name under the state folder `state`.
#[must_use]
pub fn open_programs(profile: &Profile, state: &Path) -> Arc<crate::program::Store> {
    crate::program::Store::open(robot_file(profile, &state.join("quota.json"), "programs"))
}

/// Where the frames of a robot's cameras are kept under the state folder `state`.
#[must_use]
pub fn keyframes_dir(profile: &Profile, state: &Path) -> PathBuf {
    robot_file(profile, &state.join("quota.json"), "keyframes")
        .unwrap_or_else(|| state.join("keyframes").join("robot.json"))
        .with_extension("")
}

/// Where a robot's incidents are kept under the state folder `state`, and the playbooks it was
/// asked to remember.
#[must_use]
pub fn incident_files(profile: &Profile, state: &Path) -> (PathBuf, PathBuf) {
    let file = |kind: &str| {
        robot_file(profile, &state.join("quota.json"), kind)
            .unwrap_or_else(|| state.join(kind).join("robot.json"))
    };
    (file("incidents"), file("playbooks").with_extension(""))
}

/// The robot's memory, beside the quota ledger. One that cannot be opened is said, and the
/// session goes on with one that ends with it.
fn robot_memory(profile: &Profile, ledger: &Path) -> Result<Kept, StartError> {
    let state = ledger.parent().unwrap_or(Path::new("."));
    open_memory(profile, state)
        .or_else(|e| {
            tracing::warn!(error = %e, "the robot's memory did not open: this session's is not kept");
            Ok::<_, rusqlite::Error>(Kept {
                instead: Some(e.to_string()),
                ..Kept::in_memory()?
            })
        })
        .map_err(|e| StartError::Environment(format!("the robot's memory: {e}")))
}

/// The watches, the incident investigator and the health check: what a person runs before
/// blaming the model. Incidents and remembered playbooks are kept per robot beside its memory.
fn debug_tools(
    profile: &Profile,
    (robot, schemas): (&Arc<dyn RobotPort>, &Arc<dyn SchemaSource>),
    ledger: &Path,
    registry: &mut Registry,
) -> Result<
    (
        Arc<crate::watch::Watches>,
        Arc<crate::incident::Investigator>,
    ),
    StartError,
> {
    let read_deny = profile
        .ros_tools
        .as_ref()
        .map(|c| c.read_deny.clone())
        .unwrap_or_default();
    let watches = crate::watch::Watches::new(Arc::clone(robot), read_deny);
    watches.read_types(Arc::clone(schemas));
    if let Some(objects) = profile.world.as_ref().and_then(|w| w.objects.clone()) {
        watches.read_objects(objects);
    }
    for tool in watches.tools() {
        registry.add(tool)?;
    }
    let files = ledger.parent().map(|state| incident_files(profile, state));
    let investigator = crate::incident::Investigator::start(
        profile,
        Arc::clone(robot),
        files.as_ref().map(|f| f.0.clone()),
        files.map(|f| f.1),
    );
    for tool in crate::incident::tools(&investigator) {
        registry.add(tool)?;
    }
    registry.add(Arc::new(crate::doctor::HealthCheck::new(
        profile,
        Arc::clone(robot),
        Some(Arc::clone(&investigator)),
    )))?;
    Ok((watches, investigator))
}

/// How a session starts: where it keeps its conversation, the conversation it carries on, and
/// the model it talks on.
#[derive(Default, Clone)]
pub struct StartOptions {
    /// Written after every turn, so the session can be resumed.
    pub history: Option<PathBuf>,
    /// An earlier conversation to carry on.
    pub resume: Option<crate::llm::History>,
    /// The only model for the routine role, by its `models.toml` id: an eval's arm.
    pub model: Option<String>,
    /// What the session talks to in place of `models.toml`'s models, such as a scripted model
    /// for a scenario; the profile's other roles (plan checks, vision) keep theirs.
    pub source: Option<Arc<dyn crate::llm::AgentSource>>,
    /// Where the robot's own files go (its missions, memory, places, programs, zones and
    /// incidents) in place of the state folder: an eval's, so its cases neither find the
    /// operator's nor leave theirs behind. The quota ledger stays where it is, so free-tier
    /// counts hold.
    pub state: Option<PathBuf>,
    /// Parts to do without, so an eval can say what each is worth: `critic`, `advisor`, `questions`
    /// (the harness's own), `checkpoints` (after each step), `measurements` (of a failed step),
    /// `reach` (whether a hand gets to its thing), `pictures` (of the past), `map-memory` (what the
    /// world model remembers), a skill of the robot (`skill:PointAt`), and tools by name or pattern,
    /// such as `nav_*`.
    pub without: Vec<String>,
}

/// A session for the window or the terminal: its conversation saved after every turn and its
/// events logged, as `session-<secs>-<pid>` files in `<state>/logs`.
#[cfg(feature = "rcl")]
pub struct LoggedSession {
    /// The agent.
    pub agent: Agent,
    /// Subscribed at start, so start-up notices reach the caller too.
    pub events: tokio::sync::broadcast::Receiver<crate::session::Event>,
    /// The NDJSON event log.
    pub log_path: PathBuf,
    /// Where the log keeps the session's images.
    pub blobs: PathBuf,
    /// The log's writer, which ends with the session.
    pub log: tokio::task::JoinHandle<()>,
    /// This NervROS's hold on the robot, given up when dropped: keep it for the session's life.
    pub lock: std::fs::File,
}

/// Starts a session on the profile's robot, with the quota ledger, conversation and log under
/// `state`, carrying on `resume` when given, and talking on `model` alone when named. Must run
/// inside a tokio runtime.
///
/// # Errors
///
/// Anything in [`StartError`].
#[cfg(feature = "rcl")]
pub fn start_logged(
    profile_path: &Path,
    state: &Path,
    resume: Option<crate::llm::History>,
    model: Option<String>,
) -> Result<LoggedSession, StartError> {
    let profile = Profile::load(profile_path)?;
    let lock = take_robot(state, &profile.robot.name)?;
    let robot = connect(&profile)?;
    let logs = state.join("logs");
    // Two sessions in one second, as a window and a CLI, keep logs of their own.
    let name = format!(
        "session-{}-{}",
        crate::unix_secs(std::time::SystemTime::now()),
        std::process::id()
    );
    let files = StartOptions {
        history: Some(logs.join(format!("{name}.history.json"))),
        resume,
        model,
        ..StartOptions::default()
    };
    let agent = start_with(profile_path, robot, &state.join("quota.json"), files)?;
    let events = agent.session.subscribe();
    let (log_path, log) = crate::log::spawn(
        &logs,
        (&name, &profile.robot.name),
        agent.session.subscribe(),
    )
    .map_err(StartError::Log)?;
    Ok(LoggedSession {
        agent,
        events,
        log_path,
        blobs: logs.join(name),
        log,
        lock,
    })
}

/// This NervROS's hold on `robot`: a second agent on it would share its files, settle the
/// first's mission as one left running, and command the robot beside it.
///
/// # Errors
///
/// Another one holds it, or its lock cannot be made.
pub fn take_robot(state: &Path, robot: &str) -> Result<std::fs::File, StartError> {
    std::fs::create_dir_all(state).map_err(StartError::Log)?;
    let path = state.join(format!("{robot}.lock"));
    let file = std::fs::OpenOptions::new()
        .create(true)
        .truncate(false)
        .write(true)
        .open(&path)
        .map_err(StartError::Log)?;
    match file.try_lock() {
        Ok(()) => Ok(file),
        Err(std::fs::TryLockError::WouldBlock) => Err(StartError::Busy(format!(
            "another NervROS runs {robot} already: close it first (it holds {})",
            path.display()
        ))),
        Err(std::fs::TryLockError::Error(e)) => Err(StartError::Log(e)),
    }
}

/// Starts an agent with a fresh conversation that is not saved. Must run inside a tokio runtime.
///
/// # Errors
///
/// Anything in [`StartError`].
pub fn start(
    profile_path: &Path,
    robot: Arc<dyn RobotPort>,
    ledger: &Path,
) -> Result<Agent, StartError> {
    start_with(profile_path, robot, ledger, StartOptions::default())
}

/// Missions, when the robot has an executor or native motions: kept in the robot's ledger, checked by
/// `critic` too when a model has the `plan_check` role, helped by `advisor` when the `plan` role
/// has models of its own, and their ends seen through the camera with `vision`.
#[expect(
    clippy::too_many_arguments,
    reason = "each is one optional part of the missions"
)]
fn missions(
    profile: &Profile,
    places: Arc<crate::places::Places>,
    (robot, config): MissionPort,
    guard: &Arc<Guard>,
    (ledger, kept): (&Path, &Kept),
    critic: Option<Arc<dyn crate::mission::sanity::Critic>>,
    advisor: Option<Arc<dyn crate::mission::advice::Advisor>>,
    vision: Option<crate::mission::camera::Vision>,
    asks: &Arc<crate::asks::Asks>,
    unaided: &Unaided,
) -> Option<Arc<Missions>> {
    let goals = crate::mission::goals::Goals::new(robot_file(profile, ledger, "goals"));
    let mut config = config?;
    config.checkpoint.take_if(|_| unaided.checkpoints);
    let mut m = Missions::with_config(profile, config, places, robot)
        .with_guard(Arc::clone(guard))
        .with_goals(goals);
    if !unaided.questions {
        m = m.with_asks(Arc::clone(asks));
    }
    if unaided.measurements {
        m = m.without_measurements();
    }
    if unaided.reach {
        m = m.without_reach();
    }
    if !unaided.skills.is_empty() {
        m = m.without_skills(unaided.skills.clone());
    }
    m = m
        .with_ledger(Arc::clone(&kept.ledger))
        .with_rules(Arc::clone(&kept.rules))
        .with_trials(Arc::clone(&kept.trials));
    if let Some(c) = critic {
        m = m.with_critic(c);
    }
    if let Some(a) = advisor {
        m = m.with_advisor(a);
    }
    if let Some(v) = vision {
        m = m.with_vision(v);
    }
    Some(m)
}

/// A mission started before this session runs on unwatched, as without a deadman: says so, once,
/// at start.
fn say_orphan(
    profile: &Profile,
    robot: &Arc<dyn RobotPort>,
    handle: crate::session::SessionHandle,
) {
    let Some(mission) = profile.mission.clone() else {
        return;
    };
    let robot = Arc::clone(robot);
    tokio::spawn(async move {
        let state = crate::mission::settled_state(robot.as_ref(), &mission, ORPHAN_WAIT).await;
        if let Some(text) = state.as_ref().and_then(orphan_notice) {
            handle.emit(crate::session::Event::Notice { text });
        }
    });
}

/// A skill of the robot among the parts an eval does without: `skill:PointAt`.
const SKILL_PART: &str = "skill:";

/// What the missions and the memory do without, for an eval.
#[expect(
    clippy::struct_excessive_bools,
    reason = "each part is there or not, by itself"
)]
struct Unaided {
    questions: bool,
    checkpoints: bool,
    measurements: bool,
    reach: bool,
    pictures: bool,
    map_memory: bool,
    skills: Vec<String>,
}

impl Unaided {
    /// Takes the names of these parts out of `without`.
    fn take(without: &mut Vec<String>) -> Self {
        let skills = without
            .extract_if(.., |part| part.starts_with(SKILL_PART))
            .map(|part| part[SKILL_PART.len()..].to_owned())
            .collect();
        let mut named = |part: &str| {
            let before = without.len();
            without.retain(|p| p != part);
            without.len() < before
        };
        Self {
            questions: named("questions"),
            checkpoints: named("checkpoints"),
            measurements: named("measurements"),
            reach: named("reach"),
            pictures: named("pictures"),
            map_memory: named("map-memory"),
            skills,
        }
    }

    /// Refuses a part this robot does not have, whose missions `config` runs: the agent without it
    /// is the whole one, and a comparison of the two would say that the part is worth nothing.
    fn check(
        &self,
        config: Option<&crate::profile::MissionConfig>,
        (pictures, world): (bool, bool),
    ) -> Result<(), StartError> {
        const NO_MISSIONS: &str = "the robot runs no missions";
        let idle = config.is_none();
        let judged = config.is_some_and(|c| c.checkpoint.is_some());
        let skill = self.skills.first().map(|s| format!("{SKILL_PART}{s}"));
        let parts = [
            ("questions", self.questions && idle, NO_MISSIONS),
            ("measurements", self.measurements && idle, NO_MISSIONS),
            ("reach", self.reach && idle, NO_MISSIONS),
            (
                skill.as_deref().unwrap_or_default(),
                skill.is_some() && idle,
                NO_MISSIONS,
            ),
            (
                "checkpoints",
                self.checkpoints && !judged,
                "the profile names no checkpoint service",
            ),
            (
                "pictures",
                self.pictures && !pictures,
                "the robot keeps none",
            ),
            (
                "map-memory",
                self.map_memory && !world,
                "the profile names no world model",
            ),
        ];
        match parts.iter().find(|(_, absent, _)| *absent) {
            Some(&(part, _, why)) => Err(StartError::Without(part.to_owned(), why)),
            None => Ok(()),
        }
    }
}

/// The model layer and the second opinions it gives on plans.
struct ModelLayer {
    llm: Arc<Llm>,
    privacy: PrivacyMode,
    critic: Option<Arc<dyn crate::mission::sanity::Critic>>,
    advisor: Option<Arc<dyn crate::mission::advice::Advisor>>,
}

impl ModelLayer {
    /// Drops the second opinions named in `without`, and gives back the rest of it: tools, which
    /// are known only later.
    fn do_without(&mut self, without: Vec<String>) -> Result<Vec<String>, StartError> {
        let mut tools = Vec::new();
        for part in without {
            let had = match part.as_str() {
                "critic" => self.critic.take().is_some(),
                "advisor" => self.advisor.take().is_some(),
                _ => {
                    tools.push(part);
                    continue;
                }
            };
            if !had {
                return Err(StartError::Without(part, "models.toml gives it no model"));
            }
        }
        Ok(tools)
    }
}

/// Takes the tools `patterns` match out of the agent, all but `stop`.
fn leave_out(patterns: Vec<String>, registry: &mut Registry) -> Result<(), StartError> {
    for pattern in patterns {
        if crate::guard::glob_match(&pattern, "stop") {
            return Err(StartError::Without(pattern, "`stop` always stays"));
        }
        if registry.leave_out(&pattern) == 0 {
            return Err(StartError::Without(pattern, "no tool has that name"));
        }
    }
    Ok(())
}

/// The profile's models behind a router that keeps its privacy mode and the shared quota ledger,
/// for what calls models outside a session, such as the CLI's `ask`.
///
/// # Errors
///
/// The models file cannot be read.
pub fn router(profile: &Profile) -> Result<Router, StartError> {
    let models = ModelsConfig::load(&profile.resolve(&profile.models.file))?;
    Ok(Router::with_ledger_file(
        models,
        &state_dir().join("quota.json"),
        profile.privacy.mode,
    ))
}

/// The profile's models behind one router, the routine role on `model` alone when one is given.
fn model_layer(
    profile: &Profile,
    ledger: &Path,
    model: Option<String>,
) -> Result<ModelLayer, StartError> {
    let mut models = ModelsConfig::load(&profile.resolve(&profile.models.file))?;
    if let Some(id) = model {
        if models.model(&id).is_none() {
            return Err(crate::providers::ConfigError::Unknown {
                from: "the model asked for".to_owned(),
                kind: "model",
                id,
            }
            .into());
        }
        models.roles.routine = vec![id];
        // An eval's arm: no other model may answer for it.
        models.roles.routine_only = true;
    }
    let privacy = profile.privacy.mode;
    let checks_plans = !models.roles.plan_check.is_empty();
    // An advisor that is the planner itself would only repeat it.
    let advises = !models.roles.plan.is_empty() && models.roles.plan != models.roles.routine;
    let router = Router::with_ledger_file(models, ledger, privacy);
    let llm = Arc::new(Llm::new(router));
    Ok(ModelLayer {
        critic: checks_plans.then(|| Arc::clone(&llm) as Arc<dyn crate::mission::sanity::Critic>),
        advisor: advises.then(|| Arc::clone(&llm) as Arc<dyn crate::mission::advice::Advisor>),
        llm,
        privacy,
    })
}

/// Where a session keeps the requests waiting on the operator: beside its conversation, so one
/// that keeps a conversation keeps what it was asking too. And what the last session left there.
fn waiting_requests(history: Option<&Path>) -> (Option<PathBuf>, Vec<crate::session::Unanswered>) {
    let file = history.map(|h| h.with_file_name("pending.json"));
    let left = file
        .as_deref()
        .map(crate::session::take_unanswered)
        .unwrap_or_default();
    (file, left)
}

/// The missions' tools, their history's and the schedules', and the schedules themselves.
fn mission_tools(
    missions: Option<&Arc<Missions>>,
    (guard, incidents, kept): (&Arc<Guard>, &Arc<crate::incident::Investigator>, &Kept),
    registry: &mut Registry,
) -> Result<Option<Arc<crate::schedule::Schedules>>, StartError> {
    let Some(missions) = missions else {
        return Ok(None);
    };
    let schedules = crate::schedule::Schedules::new(Arc::clone(missions), Arc::clone(guard));
    for tool in missions
        .tools()
        .into_iter()
        .chain(crate::mission::history::tools(missions))
        .chain(crate::mission::learn::tools(missions))
        .chain(schedules.tools())
    {
        registry.add(tool)?;
    }
    registry.add(Arc::new(RuleTool::new(
        Arc::clone(&kept.rules),
        Arc::clone(&kept.journal),
        Arc::clone(missions),
    )))?;
    if let Some(goals) = missions.goals() {
        registry.add(Arc::new(crate::mission::goals::GoalTool::new(
            Arc::clone(goals),
            Arc::clone(missions),
        )))?;
    }
    registry.add(Arc::new(crate::mission::digest::DigestTool::new(
        Arc::clone(missions),
        Arc::clone(incidents),
    )))?;
    Ok(Some(schedules))
}

/// The tool that records topics, its files beside the robot's others.
fn bag_tool(
    profile: &Profile,
    (robot, schemas): (&Arc<dyn RobotPort>, &Arc<dyn SchemaSource>),
    ledger: &Path,
    registry: &mut Registry,
) -> Result<Arc<crate::bag::Bags>, StartError> {
    let read_deny = profile
        .ros_tools
        .as_ref()
        .map(|c| c.read_deny.clone())
        .unwrap_or_default();
    let dir = robot_file(profile, ledger, "bags")
        .map_or_else(|| PathBuf::from("bags"), |f| f.with_extension(""));
    let bags = crate::bag::Bags::new(Arc::clone(robot), Arc::clone(schemas), read_deny, dir);
    registry.add(bags.tool())?;
    Ok(bags)
}

/// The tool that lists and ends what runs in the background.
fn background_tool(
    watches: &Arc<crate::watch::Watches>,
    jobs: &Arc<crate::job::Jobs>,
    (schedules, bags): (
        Option<&Arc<crate::schedule::Schedules>>,
        &Arc<crate::bag::Bags>,
    ),
    registry: &mut Registry,
) -> Result<(), StartError> {
    let mut kinds: Vec<Arc<dyn crate::background::Background>> = vec![
        Arc::clone(watches) as _,
        Arc::clone(jobs) as _,
        Arc::clone(bags) as _,
    ];
    if let Some(s) = schedules {
        kinds.push(Arc::clone(s) as _);
    }
    registry.add(Arc::new(crate::background::BackgroundTool::new(kinds)))?;
    Ok(())
}

/// The tools that start jobs the operator approves once, programs and searches, when the robot
/// has an executor to run their missions; the kept programs.
fn job_tools(
    profile: &Profile,
    missions: Option<&Arc<Missions>>,
    jobs: &Arc<crate::job::Jobs>,
    ledger: &Path,
    registry: &mut Registry,
) -> Result<Option<Arc<crate::program::Store>>, StartError> {
    let Some(missions) = missions else {
        return Ok(None);
    };
    let store = crate::program::Store::open(robot_file(profile, ledger, "programs"));
    let frames = (
        profile.ros.map_frame.clone(),
        profile.ros.base_frame.clone(),
    );
    registry.add(Arc::new(crate::program::ProgramTool::new(
        Arc::clone(missions),
        Arc::clone(jobs),
        Arc::clone(&store),
        frames.clone(),
    )))?;
    registry.add(Arc::new(crate::search::SearchTool::new(
        Arc::clone(missions),
        Arc::clone(jobs),
        frames,
    )))?;
    registry.add(Arc::new(crate::search::PatrolTool::new(
        Arc::clone(missions),
        Arc::clone(jobs),
    )))?;
    Ok(Some(store))
}

/// What runs while the conversation goes on, beside the watches and schedules.
struct InBackground {
    jobs: Arc<crate::job::Jobs>,
    programs: Option<Arc<crate::program::Store>>,
    bags: Arc<crate::bag::Bags>,
}

/// The tools of what runs in the background, and the one that lists and ends it all.
fn background_tools(
    (profile, ledger): (&Profile, &Path),
    (robot, schemas, guard): (&Arc<dyn RobotPort>, &Arc<dyn SchemaSource>, &Arc<Guard>),
    (watches, missions, schedules): (
        &Arc<crate::watch::Watches>,
        Option<&Arc<Missions>>,
        Option<&Arc<crate::schedule::Schedules>>,
    ),
    registry: &mut Registry,
) -> Result<InBackground, StartError> {
    let jobs = crate::job::Jobs::new(Arc::clone(guard));
    let programs = job_tools(profile, missions, &jobs, ledger, registry)?;
    let bags = bag_tool(profile, (robot, schemas), ledger, registry)?;
    background_tool(watches, &jobs, (schedules, &bags), registry)?;
    Ok(InBackground {
        jobs,
        programs,
        bags,
    })
}

/// What an agent is made of before its session starts: its tools, and the parts behind them that
/// the session, the window and the doctor reach.
struct Parts {
    registry: Registry,
    stop: Arc<dyn Tool>,
    snapshots: Arc<SnapshotStore>,
    editor: Option<Arc<crate::editor::EditorClient>>,
    places: Arc<crate::places::Places>,
    zones: Arc<crate::zones::Zones>,
    integrations: Arc<Integrations>,
    watches: Arc<crate::watch::Watches>,
    incidents: Arc<crate::incident::Investigator>,
    mcp: Vec<crate::doctor::Check>,
    skills: Vec<crate::skills::Skill>,
    memory: RobotMemory,
    missions: Option<Arc<Missions>>,
    schedules: Option<Arc<crate::schedule::Schedules>>,
    background: InBackground,
    inbox: Option<Arc<crate::mission::inbox::Inbox>>,
    asks: Arc<crate::asks::Asks>,
    interfaces: Arc<rosidl_schema::Registry>,
}

impl Parts {
    /// Builds every part the profile has, its files beside `ledger`, without the parts named in
    /// `without`.
    #[expect(
        clippy::too_many_lines,
        reason = "each part built once, in the order they need each other"
    )]
    fn assemble(
        profile: &Profile,
        (robot, guard): (&Arc<dyn RobotPort>, &Arc<Guard>),
        ledger: &Path,
        mut models: ModelLayer,
        mut without: Vec<String>,
    ) -> Result<Self, StartError> {
        let unaided = Unaided::take(&mut without);
        let tools_out = models.do_without(without)?;
        let llm = models.llm;
        let loaded = RosidlSchemas::load(profile)?;
        let interfaces = loaded.registry();
        let schemas: Arc<dyn SchemaSource> = Arc::new(loaded);
        let mut registry = Registry::from_config(&profile.tools, robot, &schemas, guard)?;
        let snapshots = Arc::new(SnapshotStore::default());
        let world = WorldMemory::new(Some(Arc::clone(robot)), profile.world.clone());
        // What an eval does without is missing from what the robot recalls, not from its questions.
        let recalled = if unaided.map_memory {
            WorldMemory::new(Some(Arc::clone(robot)), None)
        } else if unaided.pictures {
            world.clone().without_pictures()
        } else {
            world.clone()
        };
        let views = (&snapshots, recalled.pictures());
        let mut seeing = seeing_tools(profile, robot, (&llm, ledger), views, &mut registry)?;
        let places = place_tools(profile, robot, ledger, &mut registry)?;
        let stack_parts = (ledger, &places, guard, &llm);
        let (zones, integrations, port) =
            zone_and_stack_tools(profile, (robot, &schemas), stack_parts, &mut registry)?;
        let pictures = world.pictures().is_some() || seeing.keyframes.is_some();
        unaided.check(port.1.as_ref(), (pictures, profile.world.is_some()))?;
        let goals = integrations.goals();
        robot_tools(profile, robot, (&schemas, guard), goals, &mut registry)?;
        let (watches, incidents) = debug_tools(profile, (robot, &schemas), ledger, &mut registry)?;
        let mcp = mcp_tools(profile, models.privacy, &mut registry);
        let skills = skill_tools(profile, &mut registry)?;
        let stop = stop_tool(&port, &integrations, &mut registry)?;
        let kept = robot_memory(profile, ledger)?;
        let shown = world
            .pictures()
            .or_else(|| seeing.editor.clone().map(|e| e as Arc<_>));
        let asks = crate::asks::Asks::new(profile.policy.question_ttl).with_pictures(shown);
        let asks = Arc::new(asks);
        let missions = missions(
            profile,
            Arc::clone(&places),
            port,
            guard,
            (ledger, &kept),
            models.critic,
            models.advisor,
            seeing.vision.take(),
            &asks,
            &unaided,
        );
        registry.add(Arc::new(crate::asks::AskTool::new(Arc::clone(&asks))))?;
        let schedules =
            mission_tools(missions.as_ref(), (guard, &incidents, &kept), &mut registry)?;
        camera_memory(
            (profile, &seeing),
            (&llm, &snapshots),
            (watches.as_ref(), &world),
            &mut registry,
        )?;
        let records = Records {
            kept,
            world: recalled,
            places: Arc::clone(&places),
            incidents: incidents.store(),
            keyframes: seeing.keyframes.clone().filter(|_| !unaided.pictures),
            logs: ledger.parent().map(|state| state.join("logs")),
            robot: profile.robot.name.clone(),
        };
        let memory = memory_tools(records, (&snapshots, schemas.as_ref()), &mut registry)?;
        let background = background_tools(
            (profile, ledger),
            (robot, &schemas, guard),
            (&watches, missions.as_ref(), schedules.as_ref()),
            &mut registry,
        )?;
        check_rules(profile, &registry)?;
        leave_out(tools_out, &mut registry)?;
        if let Some(m) = missions
            .as_ref()
            .filter(|_| registry.get("teach_skill").is_none())
        {
            m.leave_taught_alone();
        }
        let inbox = improvement_inbox(profile, ledger, &llm, &registry, missions.as_ref());
        Ok(Self {
            registry,
            stop,
            snapshots,
            editor: seeing.editor,
            places,
            zones,
            integrations,
            watches,
            incidents,
            mcp,
            skills,
            memory,
            missions,
            schedules,
            background,
            inbox,
            asks,
            interfaces,
        })
    }

    /// Gives every part that speaks up by itself the session to speak in.
    fn report_into(
        &self,
        session: &crate::session::SessionHandle,
        robot: (&Arc<dyn RobotPort>, &Profile),
    ) {
        self.memory.attach(session, robot);
        if let Some(m) = &self.missions {
            m.attach(session.clone());
            m.set_arms(Arc::clone(&self.integrations) as Arc<dyn crate::mission::Arms>);
        }
        self.asks.attach(session.clone());
        self.watches.attach(session.clone());
        self.background.bags.attach(session.clone());
        if let Some(s) = &self.schedules {
            s.attach(session.clone());
        }
        self.integrations.attach(session);
        self.background.jobs.attach(session.clone());
        self.incidents.attach(session);
    }
}

/// Starts an agent as `options` say. Must run inside a tokio runtime.
///
/// # Errors
///
/// Anything in [`StartError`].
pub fn start_with(
    profile_path: &Path,
    robot: Arc<dyn RobotPort>,
    ledger: &Path,
    options: StartOptions,
) -> Result<Agent, StartError> {
    let profile = Profile::load(profile_path)?;
    let models = model_layer(&profile, ledger, options.model)?;
    let llm = Arc::clone(&models.llm);
    let guard = Arc::new(Guard::new(profile.policy.clone()));
    // The robot's files live beside the quota ledger unless the caller keeps them elsewhere.
    let own = options.state.map(|dir| dir.join("quota.json"));
    let ledger = own.as_deref().unwrap_or(ledger);
    let mut parts = Parts::assemble(&profile, (&robot, &guard), ledger, models, options.without)?;
    let (pending_file, unanswered) = waiting_requests(options.history.as_deref());
    let config = SessionConfig {
        pending_file,
        history_file: options.history,
        resume: options.resume,
        eyes: Some(Arc::clone(&llm) as Arc<dyn crate::look::Eyes>),
        ..session_config(&profile, &parts)
    };
    let source = options
        .source
        .unwrap_or_else(|| Arc::clone(&llm) as Arc<dyn crate::llm::AgentSource>);
    let registry = Arc::new(std::mem::take(&mut parts.registry));
    let tools = registry.iter().map(|t| t.spec().name.clone()).collect();
    let stop = Some(Arc::clone(&parts.stop));
    let session = Session::start(source, registry, Arc::clone(&guard), stop, config);
    parts.report_into(&session.handle(), (&robot, &profile));
    say_orphan(&profile, &robot, session.handle());
    let kept = &parts.memory.records.kept;
    let notices = start_notices(&llm, &parts.mcp, kept.instead.as_deref());
    Ok(Agent {
        session,
        profile,
        guard,
        robot,
        snapshots: parts.snapshots,
        llm,
        tools,
        editor: parts.editor,
        memory: parts.memory.records,
        schedules: parts.schedules,
        missions: parts.missions,
        notices,
        mcp: parts.mcp,
        unanswered,
        zones: parts.zones,
        places: parts.places,
        jobs: parts.background.jobs,
        programs: parts.background.programs,
        incidents: parts.incidents,
        inbox: parts.inbox,
        integrations: parts.integrations,
        interfaces: parts.interfaces,
    })
}

/// What the operator should hear as the session starts: a provider without its key, an MCP server
/// that did not connect, the robot's memory that did not open and why.
fn start_notices(
    llm: &Llm,
    mcp: &[crate::doctor::Check],
    memory_lost: Option<&str>,
) -> Vec<String> {
    let memory = memory_lost.map(|why| {
        format!(
            "The robot's memory did not open ({why}): your rules and notes are NOT in force, and \
             nothing of this session is kept."
        )
    });
    memory
        .into_iter()
        .chain(llm.missing_keys())
        .chain(mcp.iter().filter(|c| !c.ok).map(|c| c.what.clone()))
        .collect()
}

/// The session's prompt, budgets and the parts of the agent it calls on, from the profile.
fn session_config(profile: &Profile, parts: &Parts) -> SessionConfig {
    let has = |tool: &str| parts.registry.get(tool).is_some();
    let missions = parts.missions.as_ref();
    let goals = missions.and_then(|m| m.goals()).cloned();
    let notes: [Option<Arc<dyn crate::memory::Notes>>; 3] = [
        Some(Arc::clone(&parts.memory.records.kept.notebook) as _),
        Some(Arc::clone(&parts.integrations) as _),
        goals.map(|g| g as _),
    ];
    let pulses: [Option<Arc<dyn crate::session::Pulse>>; 2] = [
        missions.map(|m| Arc::clone(m) as _),
        Some(parts.integrations.goals() as _),
    ];
    SessionConfig {
        preamble: system_prompt(profile, &parts.skills, &has),
        max_model_calls: usize::try_from(profile.policy.budgets.model_calls).unwrap_or(6),
        approval_ttl: profile.policy.approval_ttl,
        turn_time: profile.policy.budgets.wall_time,
        asks: Some(Arc::clone(&parts.asks)),
        notes: notes.into_iter().flatten().collect(),
        pulse: Some(Arc::new(Pulses(pulses.into_iter().flatten().collect()))),
        ..SessionConfig::default()
    }
}

/// Everything the session's loop proves alive by its beat: the executor's deadman, and the open
/// goals a watchdog hears of.
#[derive(Debug)]
struct Pulses(Vec<Arc<dyn crate::session::Pulse>>);

impl crate::session::Pulse for Pulses {
    fn pulse(&self) {
        for p in &self.0 {
            p.pulse();
        }
    }
}

/// Each `[[policy.rule]]` names a tool of this agent and an argument it takes: a rule that can
/// never match refuses nothing, with no sign of it.
fn check_rules(profile: &Profile, registry: &Registry) -> Result<(), StartError> {
    for r in profile.policy.rules.iter().filter(|r| r.tool != "*") {
        let Some(tool) = registry.get(&r.tool) else {
            return Err(StartError::Rule(format!(
                "[[policy.rule]] for `{}`: no tool has that name",
                r.tool
            )));
        };
        let first = r.arg.split('.').next().unwrap_or_default();
        let spec = tool.spec();
        let takes = spec.parameters["properties"]
            .as_object()
            .is_none_or(|p| first == "*" || p.contains_key(first));
        if !takes {
            return Err(StartError::Rule(format!(
                "[[policy.rule]] for `{}`: it takes no argument `{first}`",
                r.tool
            )));
        }
    }
    Ok(())
}

/// The profile's skills, and the `skill` tool to read them when there are any. A folder or file
/// that cannot be read is logged and left out.
fn skill_tools(
    profile: &Profile,
    registry: &mut Registry,
) -> Result<Vec<crate::skills::Skill>, StartError> {
    let (skills, problems) = crate::skills::load_for(profile);
    for problem in problems {
        tracing::warn!(%problem, "a skill was left out");
    }
    if !skills.is_empty() {
        registry.add(Arc::new(crate::skills::SkillTool::new(skills.clone())))?;
    }
    Ok(skills)
}

/// The approved tools of the profile's MCP servers, connected once at start: the tool set stays
/// fixed for the session, which keeps the model server's prompt cache whole.
fn mcp_tools(
    profile: &Profile,
    privacy: PrivacyMode,
    registry: &mut Registry,
) -> Vec<crate::doctor::Check> {
    if profile.mcp_servers.is_empty() {
        return Vec::new();
    }
    let home = privacy == PrivacyMode::Home;
    // Start-up is not async; the runtime it runs in has threads to spare for this one wait.
    let (servers, mut checks) = tokio::task::block_in_place(|| {
        tokio::runtime::Handle::current().block_on(crate::mcp::connect_all(profile, home))
    });
    for server in &servers {
        for tool in server.tools() {
            // A name the registry refuses loses that tool, as any other MCP failure does, not
            // the whole start.
            let name = tool.spec().name.clone();
            if let Err(e) = registry.add(tool) {
                checks.push(crate::doctor::Check {
                    ok: false,
                    what: format!("MCP tool {name} left out: {e}"),
                });
            }
        }
    }
    checks
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_mission_left_running_is_told_and_an_idle_robot_is_not() {
        let running = serde_json::json!({"mission_id": "m7", "mission_step": "s2_GoToPlace"});
        let text = orphan_notice(&running).unwrap();
        assert!(text.contains("m7, at s2_GoToPlace"), "{text}");
        assert!(orphan_notice(&serde_json::json!({"mission_id": ""})).is_none());
    }

    #[test]
    fn leaving_out_what_is_not_there_or_the_stop_fails_by_name() {
        let refused = |pattern: &str| {
            leave_out(vec![pattern.to_owned()], &mut Registry::default())
                .unwrap_err()
                .to_string()
        };
        assert_eq!(
            refused("lok"),
            "cannot leave out `lok`: no tool has that name"
        );
        assert_eq!(refused("s*"), "cannot leave out `s*`: `stop` always stays");
    }

    #[test]
    fn a_part_the_robot_does_not_have_cannot_be_left_out() {
        let check = |part: &str, checkpoint: Option<&str>, has: (bool, bool)| {
            let mut without = vec![part.to_owned()];
            let config = checkpoint.map(|checkpoint| -> crate::profile::MissionConfig {
                toml::from_str(&format!(
                    "execute = \"/x/execute\"\nvalidate = \"/x/validate\"\ncatalog = \"/x/catalog\"\n\
                     stop = \"/x/stop\"\nstate = \"/x/state\"\n{checkpoint}"
                ))
                .unwrap()
            });
            let unaided = Unaided::take(&mut without);
            assert!(without.is_empty(), "{part} is a part");
            unaided
                .check(config.as_ref(), has)
                .map_err(|e| e.to_string())
        };
        for part in ["questions", "measurements", "reach", "skill:PointAt"] {
            let why = format!("cannot leave out `{part}`: the robot runs no missions");
            assert_eq!(check(part, None, (true, true)), Err(why));
            assert_eq!(check(part, Some(""), (false, false)), Ok(()));
        }
        assert!(check("checkpoints", Some(""), (true, true)).is_err());
        let judged = Some("checkpoint = \"/x/checkpoint\"");
        assert!(check("checkpoints", judged, (true, true)).is_ok());
        assert!(check("pictures", Some(""), (false, true)).is_err());
        assert!(check("map-memory", Some(""), (true, false)).is_err());
        assert!(check("map-memory", Some(""), (false, true)).is_ok());
    }
}
