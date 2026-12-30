//! A robot from a file: what the scenario tests talk to, and what `nervros-cli eval --robot` and
//! the window's own eval run against, so models can be compared in seconds, without a simulator.
//!
//! Services answer with a fixed response, or one chosen by a word in the request; actions run to a
//! fixed end and topics hold one message. A camera gives the one image its file holds, and a
//! mission that succeeds moves the robot as its plan says, so a suite can judge looking, walking
//! and turning. The graph, what each node publishes and subscribes to, the nodes each component
//! container hosts, parameters, topic rates and frames make it look to the ROS tools like a live
//! graph; a service the graph lists without a response is not reachable.
//! [`ScriptedRobot::read`] reads TOML files; a file inside another one parses into
//! [`ScriptedRobot`], and either is [`ScriptedRobot::build`] into the robot.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use serde::Deserialize;
use serde_json::{Value, json};

use crate::fake::{FakeRobot, OnEnd, OnFeedback, ScriptedRun, Topics};
use crate::image::Frame;
use crate::lock;
use crate::tf::TfBuffer;
use crate::{
    Endpoint, GoalResult, GoalStatus, GraphDetail, NamesAndTypes, NodeEntities, QosInfo,
    TopicEndpoints, Transform,
};

/// The code the path planner refuses every goal with, once a mission failed for want of a path.
type NoPath = Arc<Mutex<Option<u16>>>;

/// The service every rclcpp component container offers to list what it runs.
const LIST_NODES: &str = "composition_interfaces/srv/ListNodes";

/// A robot as a file says it is.
#[derive(Debug, Default, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScriptedRobot {
    /// Services by name, each with the response it always gives.
    #[serde(default)]
    pub services: BTreeMap<String, Value>,
    /// Services by name, each answering by a word in the request.
    #[serde(default)]
    pub replies: BTreeMap<String, Reply>,
    /// Actions by name, each with how a goal runs.
    #[serde(default)]
    pub actions: BTreeMap<String, Run>,
    /// Topics by name, each with the message it holds.
    #[serde(default)]
    pub topics: BTreeMap<String, Value>,
    /// The graph's topic and service types, and its nodes.
    #[serde(default)]
    pub graph: GraphFile,
    /// Component containers by name, each with the nodes it hosts.
    #[serde(default)]
    pub containers: BTreeMap<String, Vec<String>>,
    /// What a node publishes, subscribes to, serves and calls.
    #[serde(default)]
    pub nodes: BTreeMap<String, NodeFile>,
    /// Parameters by node, then by name.
    #[serde(default)]
    pub params: BTreeMap<String, BTreeMap<String, Param>>,
    /// Topics that arrive at a rate.
    #[serde(default)]
    pub rates: BTreeMap<String, Rate>,
    /// Frames, each a child's pose in its parent.
    #[serde(default)]
    pub transforms: Vec<FrameFile>,
    /// Camera topics, each with the image file it gives. A relative path is the caller's to resolve
    /// against the robot file's folder.
    #[serde(default)]
    pub frames: BTreeMap<String, PathBuf>,
    /// How a mission moves the robot; without it, nothing does.
    pub motion: Option<Motion>,
    /// What the world model saw happen to its objects.
    pub history: Option<History>,
}

/// A world model's object history: canopy's `ObjectHistory` service and its events.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct History {
    /// The service.
    pub service: String,
    /// The events, in no order.
    #[serde(default, rename = "event")]
    pub events: Vec<Happened>,
}

/// One event: how long before the robot started, and the fields of an `ObjectEvent`.
#[derive(Debug, Clone, Deserialize)]
pub struct Happened {
    /// Seconds.
    pub ago_s: f64,
    /// The message, but for its stamp.
    #[serde(flatten)]
    pub event: serde_json::Map<String, Value>,
}

impl History {
    /// Answers as canopy does: the events of the objects a query names by id or by a word of
    /// their label, since a time, the newest `max_events`, oldest first.
    fn answering(self) -> impl Fn(&Value) -> Result<Value, crate::RosError> + Send + Sync {
        let began_s = crate::now_s();
        let mut events: Vec<(f64, Value)> = self
            .events
            .into_iter()
            .map(|h| {
                let at_s = began_s - h.ago_s;
                let mut event = Value::Object(h.event);
                event["stamp"] = json!({"sec": whole(at_s), "nanosec": 0});
                (at_s, event)
            })
            .collect();
        events.sort_by(|a, b| a.0.total_cmp(&b.0));
        move |request| {
            let since = request["since"]["sec"].as_f64().unwrap_or(0.0);
            let query = request["query"].as_str().unwrap_or_default().to_lowercase();
            let most = request["max_events"].as_u64().filter(|n| *n > 0);
            let most = most.map_or(50, |n| usize::try_from(n).unwrap_or(usize::MAX));
            let found: Vec<&Value> = events
                .iter()
                .filter(|(at_s, event)| *at_s >= since && names(&query, event))
                .map(|(_, event)| event)
                .collect();
            Ok(json!({"events": found[found.len().saturating_sub(most)..], "message": ""}))
        }
    }
}

/// Whether a query names an event's object: by its id, or by words its label has.
fn names(query: &str, event: &Value) -> bool {
    let of = |key: &str| event[key].as_str().unwrap_or_default().to_lowercase();
    let (id, label) = (of("id"), of("label"));
    query.split_whitespace().all(|word| {
        word == id
            || label
                .split_whitespace()
                .any(|w| w.trim_end_matches('s') == word.trim_end_matches('s'))
    })
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "seconds since 1970 fit for centuries"
)]
fn whole(seconds: f64) -> i64 {
    seconds as i64
}

/// A service that answers by what a request's text field says.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Reply {
    /// The request's field to read.
    pub field: String,
    /// Answers by word: the longest one the field holds, in lower case, answers.
    pub by: BTreeMap<String, Value>,
    /// The answer when none does.
    pub otherwise: Value,
}

impl Reply {
    fn answer(&self, request: &Value) -> Value {
        let said = request[&self.field]
            .as_str()
            .unwrap_or_default()
            .to_lowercase();
        self.by
            .iter()
            .filter(|(word, _)| said.contains(word.as_str()))
            .max_by_key(|(word, _)| word.len())
            .map_or(&self.otherwise, |(_, answer)| answer)
            .clone()
    }
}

/// How a successful mission moves the robot: its plan, read from the goal's behaviour tree, step by
/// step, nothing in the way.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Motion {
    /// The mission action.
    pub action: String,
    /// A path planner's action, answered with a straight line to the goal.
    pub planner: Option<String>,
    /// A route planner's action, answered the same way.
    pub route: Option<String>,
    /// Actions that walk the robot, to the last pose their goal names.
    #[serde(default)]
    pub walks: Vec<String>,
    /// The map's frame.
    pub parent: String,
    /// The base's frame.
    pub child: String,
    /// The skill that walks a distance.
    pub walk: Option<Walk>,
    /// The skill that turns on the spot.
    pub turn: Option<Turn>,
    /// Where a destination argument naming one of these sends the robot.
    #[serde(default)]
    pub places: BTreeMap<String, Spot>,
    /// The arguments, by name, that send the robot to the place or `x;y;yaw` station they hold,
    /// as `target` or `station`: an argument not named here moves nothing, whatever it says.
    #[serde(default)]
    pub destinations: Vec<String>,
    /// How long a mission takes, seconds.
    #[serde(default = "mission_seconds")]
    pub seconds: f64,
    /// What its steps do with the robot's hands; without it, those never change.
    pub hands: Option<Hands>,
}

/// The skills that fill and empty the robot's hands.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Hands {
    /// The topic of the robot's state, whose `holding_left` and `holding_right` are the ids of what
    /// the hands hold.
    pub state: String,
    /// The side, `left` or `right`, of each hand that a plan calls otherwise, as the profile's
    /// `[mission] hands` gives it.
    #[serde(default)]
    pub names: BTreeMap<String, String>,
    /// Skills that take a thing.
    #[serde(default)]
    pub takes: Vec<Handling>,
    /// Skills that leave a hand empty.
    #[serde(default)]
    pub empties: Vec<Handling>,
}

/// A skill that uses a hand, and its arguments' names.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Handling {
    /// The skill.
    pub skill: String,
    /// The hand.
    pub hand: String,
    /// The id of what it takes.
    #[serde(default)]
    pub object: String,
}

impl Hands {
    /// Fills and empties the hands in the state as the plan in `tree`, up to the step named
    /// `until`, says. A step that does not name its hand changes none.
    fn apply(&self, topics: &Topics, tree: &str, until: Option<&str>) {
        let (Ok(doc), Some(mut state)) =
            (roxmltree::Document::parse(tree), topics.newest(&self.state))
        else {
            return;
        };
        for (skill, step) in steps(&doc, until) {
            let used = |by: &[Handling]| -> Option<(String, String)> {
                let how = by.iter().find(|h| h.skill == skill)?;
                let object = step.attribute(how.object.as_str()).unwrap_or_default();
                let hand = step.attribute(how.hand.as_str())?;
                let side = self.names.get(hand).map_or(hand, String::as_str);
                Some((format!("holding_{side}"), object.to_owned()))
            };
            if let Some((field, object)) = used(&self.takes).or_else(|| used(&self.empties)) {
                state[field] = Value::String(object);
            }
        }
        topics.set(&self.state, state);
    }
}

/// The steps of a plan's tree, up to the one named `until`, each with its skill: NervROS writes a
/// step as a `SubTree` that names its skill.
fn steps<'t>(
    doc: &'t roxmltree::Document,
    until: Option<&'t str>,
) -> impl Iterator<Item = (&'t str, roxmltree::Node<'t, 't>)> {
    doc.descendants()
        .filter(roxmltree::Node::is_element)
        .take_while(move |n| until.is_none() || n.attribute("name") != until)
        .map(|n| (n.attribute("ID").unwrap_or_else(|| n.tag_name().name()), n))
}

fn mission_seconds() -> f64 {
    1.0
}

/// Which way a walk goes, as the walk skill's direction argument says it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Way {
    Forward,
    Backward,
    Left,
    Right,
}

impl Way {
    /// The direction's word; another is no direction, and its walk moves nothing.
    fn parse(word: &str) -> Option<Self> {
        match word.trim().to_ascii_lowercase().as_str() {
            "forward" => Some(Self::Forward),
            "backward" | "back" => Some(Self::Backward),
            "left" => Some(Self::Left),
            "right" => Some(Self::Right),
            _ => None,
        }
    }
}

/// The skill that walks a distance, and its arguments' names.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Walk {
    /// The skill.
    pub skill: String,
    /// Its metres.
    pub metres: String,
    /// Its direction: `forward`, `backward`, `left` or `right`.
    pub direction: Option<String>,
}

/// The skill that turns on the spot, and its argument's name.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Turn {
    /// The skill.
    pub skill: String,
    /// Its degrees.
    pub degrees: String,
    /// Whether positive degrees turn left.
    #[serde(default = "turns_left")]
    pub positive_left: bool,
}

fn turns_left() -> bool {
    true
}

/// A pose on the map.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spot {
    /// Metres.
    pub x: f64,
    /// Metres.
    pub y: f64,
    /// Radians, or none to keep the robot's heading.
    pub yaw: Option<f64>,
}

impl Motion {
    /// Where the plan in `tree`, up to the step named `until`, leaves a robot at `(x, y, yaw)`; an
    /// unreadable tree moves nothing.
    fn after(
        &self,
        tree: &str,
        until: Option<&str>,
        (mut x, mut y, mut yaw): (f64, f64, f64),
    ) -> (f64, f64, f64) {
        let Ok(doc) = roxmltree::Document::parse(tree) else {
            return (x, y, yaw);
        };
        let number = |node: &roxmltree::Node, name: &str| -> Option<f64> {
            node.attribute(name)?
                .parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
        };
        for (skill, node) in steps(&doc, until) {
            if let Some(walk) = self.walk.as_ref().filter(|w| w.skill == skill) {
                let metres = number(&node, &walk.metres).unwrap_or(0.0);
                // No direction is forward, the skill's own default; one it cannot read is none.
                let way = match walk.direction.as_deref().and_then(|d| node.attribute(d)) {
                    None => Some(Way::Forward),
                    Some(word) => Way::parse(word),
                };
                let (along, across) = match way {
                    Some(Way::Forward) => (metres, 0.0),
                    Some(Way::Backward) => (-metres, 0.0),
                    Some(Way::Left) => (0.0, metres),
                    Some(Way::Right) => (0.0, -metres),
                    None => (0.0, 0.0),
                };
                x += along * yaw.cos() - across * yaw.sin();
                y += along * yaw.sin() + across * yaw.cos();
            } else if let Some(turn) = self.turn.as_ref().filter(|t| t.skill == skill) {
                let degrees = number(&node, &turn.degrees).unwrap_or(0.0);
                let sign = if turn.positive_left { 1.0 } else { -1.0 };
                yaw += sign * degrees.to_radians();
            } else if let Some(spot) = node
                .attributes()
                .filter(|a| self.destinations.iter().any(|d| d == a.name()))
                .find_map(|a| {
                    self.places
                        .get(a.value())
                        .copied()
                        .or_else(|| station(a.value()))
                })
            {
                (x, y) = (spot.x, spot.y);
                yaw = spot.yaw.unwrap_or(yaw);
            }
        }
        (x, y, yaw)
    }

    /// Moves the robot in `tf`, and what its hands hold in `topics`, as `goal`'s plan says, up to
    /// the step named `until`.
    fn apply(&self, (tf, topics): (&Mutex<TfBuffer>, &Topics), goal: &Value, until: Option<&str>) {
        let tree = goal["tree_xml"].as_str().unwrap_or_default();
        if let Some(hands) = &self.hands {
            hands.apply(topics, tree, until);
        }
        let mut tf = lock(tf);
        let Ok(now) = tf.lookup(&self.parent, &self.child) else {
            return;
        };
        let (x, y, yaw) = self.after(tree, until, now.planar());
        tf.insert(
            &self.parent,
            &self.child,
            Transform::from_yaw([x, y, now.translation[2]], yaw),
        );
    }

    /// Moves the robot in `tf` to the last pose `goal` names, as a walk there would.
    fn walk_to(&self, tf: &Mutex<TfBuffer>, goal: &Value) {
        // A route's poses are a bare list, or in a `nav_msgs/Goals` since ROS 2 Kilted.
        let route = [&goal["poses"], &goal["poses"]["goals"]];
        let last = route.iter().find_map(|list| list.as_array()?.last());
        let Some(stamped) = last.or_else(|| goal.get("pose")) else {
            return;
        };
        // A pose missing a field is no pose: the walk goes nowhere rather than to the origin.
        let Some(goal_pose) = Transform::from_pose(&stamped["pose"]) else {
            return;
        };
        let (x, y, yaw) = goal_pose.planar();
        let mut tf = lock(tf);
        let z = tf
            .lookup(&self.parent, &self.child)
            .map_or(0.0, |t| t.translation[2]);
        tf.insert(
            &self.parent,
            &self.child,
            Transform::from_yaw([x, y, z], yaw),
        );
    }

    /// A straight path from the robot, or the goal's start, to its target.
    fn path(&self, tf: &Mutex<TfBuffer>, goal: &Value) -> Value {
        let at = |p: &Value| json!({"pose": {"position": {"x": p["x"], "y": p["y"]}}});
        let target = &goal["goal"]["pose"]["position"];
        let start = if goal["use_start"].as_bool().unwrap_or(false) {
            goal["start"]["pose"]["position"].clone()
        } else {
            let (x, y, _) = lock(tf)
                .lookup(&self.parent, &self.child)
                .map_or((0.0, 0.0, 0.0), |t| t.planar());
            json!({"x": x, "y": y})
        };
        json!({"error_code": 0, "path": {"poses": [at(&start), at(target)]}})
    }
}

/// A `station` argument, `x;y;yaw`, as the executor contract writes a pose.
fn station(value: &str) -> Option<Spot> {
    let numbers: Vec<f64> = value
        .split(';')
        .map(|n| n.trim().parse::<f64>().ok().filter(|v| v.is_finite()))
        .collect::<Option<_>>()?;
    match numbers[..] {
        [x, y, yaw] => Some(Spot {
            x,
            y,
            yaw: Some(yaw),
        }),
        _ => None,
    }
}

/// How often a scripted camera sends its frame again.
const FRAME_PERIOD: Duration = Duration::from_millis(500);

/// An image file as a camera's one frame.
fn frame_of(topic: &str, file: &std::path::Path) -> Result<Frame, String> {
    let image = image::open(file)
        .map_err(|e| format!("{topic}: {}: {e}", file.display()))?
        .into_rgb8();
    let (width, height) = image.dimensions();
    Ok(Frame {
        stamp_s: crate::now_s(),
        frame_id: "scripted".to_owned(),
        width,
        height,
        encoding: "rgb8".to_owned(),
        step: width * 3,
        is_bigendian: false,
        data: image.into_raw().into(),
    })
}

/// How a scripted goal ends: `succeeded`, `aborted` or `canceled`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Ended {
    /// It did what it was asked.
    Succeeded,
    /// It gave up.
    Aborted,
    /// It was cancelled.
    Canceled,
}

impl From<Ended> for GoalStatus {
    fn from(ended: Ended) -> Self {
        match ended {
            Ended::Succeeded => Self::Succeeded,
            Ended::Aborted => Self::Aborted,
            Ended::Canceled => Self::Canceled,
        }
    }
}

/// How a goal runs.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Run {
    /// Feedback messages, in order.
    #[serde(default)]
    pub feedback: Vec<Value>,
    /// How it ends.
    pub status: Ended,
    /// The result message.
    #[serde(default)]
    pub result: Value,
    /// Messages that topics hold while it runs, or while the step that fails does, by topic: a hand
    /// that closes.
    #[serde(default)]
    pub during: BTreeMap<String, Value>,
    /// And from its end: the hand found empty.
    #[serde(default)]
    pub after: BTreeMap<String, Value>,
    /// For the mission action: the skill whose first step in a plan fails. A plan without it runs
    /// as the rest of this says, with neither `during` nor `after`.
    pub fails: Option<Fails>,
}

/// How a mission's step fails.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fails {
    /// The step's skill, as the plan names it.
    pub skill: String,
    /// The skill server's words for it.
    pub reason: String,
    /// The error code of the stack below, such as `moveit:-31`; one of Nav2's planner, `nav2:208`,
    /// is the planner's answer from then on.
    #[serde(default)]
    pub code: String,
}

impl Fails {
    /// The code Nav2's planner failed it with, if that is what failed.
    fn planner_code(&self) -> Option<u16> {
        let code = self.code.strip_prefix("nav2:")?.parse().ok()?;
        (200..300).contains(&code).then_some(code)
    }

    /// The steps of the plan in `goal` up to the one that fails, by their names in the tree; none
    /// when the plan has no such step.
    fn steps(&self, goal: &Value) -> Option<Vec<String>> {
        let doc = roxmltree::Document::parse(goal["tree_xml"].as_str()?).ok()?;
        let steps = doc.descendants().filter(|n| n.has_tag_name("SubTree"));
        let mut names = Vec::new();
        for name in steps.filter_map(|step| step.attribute("name")) {
            names.push(name.to_owned());
            // A step is named by its number and its skill, `s1_GoToPlace`; the tree that runs it may
            // have another name.
            if name
                .split_once('_')
                .is_some_and(|(_, skill)| skill == self.skill)
            {
                return Some(names);
            }
        }
        None
    }

    /// The feedback of a mission that gets as far as the last of `steps`, and its result.
    fn run(&self, steps: &[String]) -> (Vec<Value>, Value) {
        const RUNNING: u8 = 1;
        const SUCCESS: u8 = 2;
        const FAILURE: u8 = 3;
        let event = |name: &str, status: u8| json!({"name": name, "path": name, "status": status});
        let mut feedback = Vec::new();
        for (at, name) in steps.iter().enumerate() {
            let mut events = vec![event(name, RUNNING)];
            if at > 0 {
                events.insert(0, event(&steps[at - 1], SUCCESS));
            }
            feedback.push(json!({"elapsed_s": 1.0, "events": events, "outputs_json": "{}"}));
        }
        let failed = steps.last().map_or("", String::as_str);
        // One while it runs, one for what it leaves, and one as it fails.
        for events in [json!([]), json!([]), json!([event(failed, FAILURE)])] {
            feedback.push(json!({"elapsed_s": 1.0, "events": events, "outputs_json": "{}"}));
        }
        let step = failed.split('_').next().unwrap_or_default();
        let result = json!({"outcome": 1, "failed_node": failed, "failed_step_id": step,
                            "failure_reason": self.reason, "failure_code": self.code,
                            "diagnostics_json": "[]", "elapsed_s": 1.0, "cause": 0,
                            "outputs_json": "{}"});
        (feedback, result)
    }
}

/// Types by name, and nodes.
#[derive(Debug, Default, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GraphFile {
    /// Topics and their types.
    #[serde(default)]
    pub topics: BTreeMap<String, String>,
    /// Services and their types.
    #[serde(default)]
    pub services: BTreeMap<String, String>,
    /// Full node names.
    #[serde(default)]
    pub nodes: Vec<String>,
}

/// A node's topics and services, each name with its type.
#[derive(Debug, Default, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NodeFile {
    /// Topics it publishes.
    #[serde(default)]
    pub publishers: BTreeMap<String, String>,
    /// Topics it subscribes to.
    #[serde(default)]
    pub subscribers: BTreeMap<String, String>,
    /// Services it offers.
    #[serde(default)]
    pub services: BTreeMap<String, String>,
    /// Services it calls.
    #[serde(default)]
    pub clients: BTreeMap<String, String>,
}

/// A parameter: its value, or its value with a description.
#[derive(Debug, Clone, Deserialize)]
#[serde(untagged)]
pub enum Param {
    /// Value and description.
    Described {
        /// The value.
        value: Value,
        /// What it is for.
        #[serde(default)]
        description: String,
        /// Whether it may not be set.
        #[serde(default)]
        read_only: bool,
    },
    /// The value alone.
    Plain(Value),
}

impl Param {
    fn value(&self) -> &Value {
        match self {
            Self::Described { value, .. } | Self::Plain(value) => value,
        }
    }
}

/// A topic's rate and message size.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rate {
    /// Messages a second.
    pub hz: f64,
    /// Bytes a message.
    #[serde(default)]
    pub bytes: usize,
}

/// A child frame's planar pose in its parent.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FrameFile {
    /// The parent frame.
    pub parent: String,
    /// The child frame.
    pub child: String,
    /// Metres.
    #[serde(default)]
    pub x: f64,
    /// Metres.
    #[serde(default)]
    pub y: f64,
    /// Metres.
    #[serde(default)]
    pub z: f64,
    /// Radians about z.
    #[serde(default)]
    pub yaw: f64,
}

/// A JSON value as a `rcl_interfaces/msg/ParameterValue`.
fn parameter_value(value: &Value) -> Value {
    let all = |items: &[Value], f: fn(&Value) -> bool| !items.is_empty() && items.iter().all(f);
    match value {
        Value::Bool(b) => json!({"type": 1, "bool_value": b}),
        Value::Number(n) if n.is_i64() || n.is_u64() => json!({"type": 2, "integer_value": n}),
        Value::Number(n) => json!({"type": 3, "double_value": n}),
        Value::String(s) => json!({"type": 4, "string_value": s}),
        Value::Array(items) if all(items, Value::is_boolean) => {
            json!({"type": 6, "bool_array_value": items})
        }
        Value::Array(items) if all(items, |v| v.is_i64() || v.is_u64()) => {
            json!({"type": 7, "integer_array_value": items})
        }
        Value::Array(items) if all(items, Value::is_number) => {
            json!({"type": 8, "double_array_value": items})
        }
        Value::Array(items) if all(items, Value::is_string) => {
            json!({"type": 9, "string_array_value": items})
        }
        _ => json!({"type": 0}),
    }
}

/// Each topic's publishers and subscribers, from what the nodes say they do; their `QoS` is
/// the ROS default, as a file does not say.
fn endpoints(nodes: &BTreeMap<String, NodeFile>) -> BTreeMap<String, TopicEndpoints> {
    let mut out: BTreeMap<String, TopicEndpoints> = BTreeMap::new();
    for (node, n) in nodes {
        let endpoint = |ty: &String| Endpoint {
            node: node.clone(),
            topic_type: ty.clone(),
            qos: QosInfo {
                reliability: crate::Reliability::Reliable,
                durability: crate::Durability::Volatile,
                history: crate::History::KeepLast,
                depth: 10,
                ..QosInfo::default()
            },
            gid: String::new(),
        };
        for (topic, ty) in &n.publishers {
            out.entry(topic.clone())
                .or_default()
                .publishers
                .push(endpoint(ty));
        }
        for (topic, ty) in &n.subscribers {
            out.entry(topic.clone())
                .or_default()
                .subscribers
                .push(endpoint(ty));
        }
    }
    out
}

fn names_and_types(map: &BTreeMap<String, String>) -> NamesAndTypes {
    map.iter()
        .map(|(n, t)| (n.clone(), vec![t.clone()]))
        .collect()
}

impl ScriptedRobot {
    /// The robot that TOML `files` describe, each over the one before, key by key; a camera's
    /// image is found beside the file that names it.
    ///
    /// # Errors
    ///
    /// A file cannot be read or parsed.
    pub fn read(files: &[PathBuf]) -> Result<Self, String> {
        let mut robot = Self::default();
        for file in files {
            let wrong = |e: &dyn std::fmt::Display| format!("{}: {e}", file.display());
            let text = std::fs::read_to_string(file).map_err(|e| wrong(&e))?;
            let mut next: Self = toml::from_str(&text).map_err(|e| wrong(&e))?;
            let folder = file.parent().unwrap_or_else(|| Path::new("."));
            for image in next.frames.values_mut() {
                *image = folder.join(&*image);
            }
            robot = robot.with(next);
        }
        Ok(robot)
    }

    /// This robot with `other`'s entries in place of its own, key by key.
    #[must_use]
    pub fn with(mut self, other: Self) -> Self {
        self.services.extend(other.services);
        self.replies.extend(other.replies);
        self.frames.extend(other.frames);
        self.motion = other.motion.or(self.motion);
        self.history = other.history.or(self.history);
        self.actions.extend(other.actions);
        self.topics.extend(other.topics);
        self.graph.topics.extend(other.graph.topics);
        self.graph.services.extend(other.graph.services);
        self.graph.nodes.extend(other.graph.nodes);
        self.containers.extend(other.containers);
        self.nodes.extend(other.nodes);
        self.params.extend(other.params);
        self.rates.extend(other.rates);
        self.transforms.extend(other.transforms);
        self
    }

    /// The robot, answering as the file says.
    ///
    /// # Errors
    ///
    /// A rate is out of reach, or a camera's image cannot be read.
    pub fn build(self) -> Result<FakeRobot, String> {
        // Its messages read as a live publisher's, stamped as the frames its cameras send.
        let mut robot = FakeRobot::new().with_live_stamps(FRAME_PERIOD);
        let mut graph = GraphDetail {
            topics: names_and_types(&self.graph.topics),
            services: names_and_types(&self.graph.services),
            nodes: self.graph.nodes.clone(),
        };
        // What the file sets is in the graph too, untyped where `[graph]` gives no type: the ros
        // tools look a topic or a service up there before they read it.
        for name in self.topics.keys() {
            if !graph.topics.iter().any(|(n, _)| n == name) {
                graph.topics.push((name.clone(), Vec::new()));
            }
        }
        for name in self.services.keys().chain(self.replies.keys()) {
            if !graph.services.iter().any(|(n, _)| n == name) {
                graph.services.push((name.clone(), Vec::new()));
            }
        }
        for (name, response) in self.services {
            robot = robot.with_service(&name, move |_| Ok(response.clone()));
        }
        for (name, reply) in self.replies {
            robot = robot.with_service(&name, move |request| Ok(reply.answer(request)));
        }
        for (topic, file) in &self.frames {
            robot = robot.with_camera(topic, frame_of(topic, file)?, FRAME_PERIOD);
        }
        robot = with_actions(robot, self.actions, self.motion.as_ref());
        for (name, message) in self.topics {
            robot = robot.with_topic(&name, message);
        }
        for (container, hosted) in self.containers {
            let service = format!("{container}/_container/list_nodes");
            graph
                .services
                .push((service.clone(), vec![LIST_NODES.to_owned()]));
            graph.nodes.push(container);
            graph.nodes.extend(hosted.iter().cloned());
            let ids: Vec<usize> = (1..=hosted.len()).collect();
            robot = robot.with_service(&service, move |_| {
                Ok(json!({"full_node_names": hosted, "unique_ids": ids}))
            });
        }
        if let Some(history) = self.history {
            let service = history.service.clone();
            let kind = "canopy_msgs/srv/ObjectHistory".to_owned();
            graph.services.push((service.clone(), vec![kind]));
            robot = robot.with_service(&service, history.answering());
        }
        for (node, params) in self.params {
            robot = with_params(robot, &mut graph, &node, params);
        }
        for (topic, ends) in endpoints(&self.nodes) {
            robot = robot.with_endpoints(&topic, ends);
        }
        for (name, n) in self.nodes {
            robot = robot.with_node(
                &name,
                NodeEntities {
                    publishers: names_and_types(&n.publishers),
                    subscribers: names_and_types(&n.subscribers),
                    services: names_and_types(&n.services),
                    clients: names_and_types(&n.clients),
                },
            );
        }
        for (topic, rate) in self.rates {
            // A rate makes the sampled period; zero, below or past these is not one.
            if !(0.001..=10_000.0).contains(&rate.hz) {
                return Err(format!("{topic}: hz must be from 0.001 to 10000"));
            }
            robot = robot.with_rate(&topic, rate.hz, rate.bytes);
        }
        for f in self.transforms {
            robot = robot.with_transform(
                &f.parent,
                &f.child,
                Transform::from_yaw([f.x, f.y, f.z], f.yaw),
            );
        }
        if graph != GraphDetail::default() {
            graph.topics.sort();
            graph.topics.dedup();
            graph.services.sort();
            graph.services.dedup();
            graph.nodes.sort();
            graph.nodes.dedup();
            robot = robot.with_graph(graph);
        }
        Ok(robot)
    }
}

/// `robot` with the file's actions, and the planner and mission that move it as `motion` says.
fn with_actions(
    mut robot: FakeRobot,
    actions: BTreeMap<String, Run>,
    motion: Option<&Motion>,
) -> FakeRobot {
    let (tf, topics) = (robot.tf(), robot.topics());
    let no_path = NoPath::default();
    if let Some(motion) = motion.cloned() {
        let planners = [
            (motion.planner.clone(), Arc::clone(&no_path)),
            (motion.route.clone(), NoPath::default()),
        ];
        for (planner, no_path) in planners {
            let Some(planner) = planner else { continue };
            let (motion, tf) = (motion.clone(), Arc::clone(&tf));
            robot = robot.with_action(&planner, move |goal| {
                let result = match *lock(&no_path) {
                    Some(code) => GoalResult {
                        status: GoalStatus::Aborted,
                        result: json!({"error_code": code, "path": {"poses": []}}),
                    },
                    None => GoalResult {
                        status: GoalStatus::Succeeded,
                        result: motion.path(&tf, goal),
                    },
                };
                ScriptedRun {
                    result: Ok(result),
                    ..ScriptedRun::default()
                }
            });
        }
        for walk in motion.walks.clone() {
            let (motion, tf) = (motion.clone(), Arc::clone(&tf));
            // The robot arrives when the walk ends, and stays where it was if it is stopped.
            robot = robot.with_action(&walk, move |goal| {
                let (motion, tf, goal) = (motion.clone(), Arc::clone(&tf), goal.clone());
                ScriptedRun {
                    on_end: Some(OnEnd(Arc::new(move || motion.walk_to(&tf, &goal)))),
                    ..ScriptedRun::default()
                }
            });
        }
    }
    for (name, run) in actions {
        let motion = motion.cloned().filter(|m| m.action == name);
        let (tf, topics, no_path) = (Arc::clone(&tf), Arc::clone(&topics), Arc::clone(&no_path));
        robot = robot.with_action(&name, move |goal| {
            run.runs(motion.as_ref(), (&tf, &topics, &no_path), goal)
        });
    }
    robot
}

impl Run {
    /// How a goal goes: as the file says, moving the robot as `motion` reads the plan.
    fn runs(
        &self,
        motion: Option<&Motion>,
        (tf, topics, no_path): (&Arc<Mutex<TfBuffer>>, &Arc<Topics>, &NoPath),
        goal: &Value,
    ) -> ScriptedRun {
        // An endless or unreadable time is the default step, not a panic.
        let seconds = motion.map(|m| m.seconds.max(0.0));
        let step = seconds
            .and_then(|s| Duration::try_from_secs_f64(s).ok())
            .unwrap_or(ScriptedRun::default().step);
        let failing = self.fails.as_ref().map(|f| (f, f.steps(goal)));
        let set = |messages: &BTreeMap<String, Value>| {
            let (topics, messages) = (Arc::clone(topics), messages.clone());
            move || {
                for (topic, message) in &messages {
                    topics.set(topic, message.clone());
                }
            }
        };
        let mut run = ScriptedRun {
            feedback: self.feedback.clone(),
            result: Ok(GoalResult {
                status: GoalStatus::from(self.status),
                result: self.result.clone(),
            }),
            step,
            ..ScriptedRun::default()
        };
        // Moved as the mission ends, not as it starts: a stop half way leaves it put.
        let mut moves = motion.filter(|_| self.status == Ended::Succeeded).cloned();
        let mut until = None;
        let mut refuses = None;
        let mut leaves = set(&self.after);
        match failing {
            Some((fails, Some(mut steps))) => {
                let (feedback, result) = fails.run(&steps);
                (run.feedback, run.result) = (
                    feedback,
                    Ok(GoalResult {
                        status: GoalStatus::Succeeded,
                        result,
                    }),
                );
                // Its measures are taken by when it says that it failed.
                let (at, shows, leaves) = (steps.len(), set(&self.during), set(&self.after));
                run.on_feedback = Some(OnFeedback(Arc::new(move |number| {
                    if number == at {
                        shows();
                    } else if number == at + 1 {
                        leaves();
                    }
                })));
                moves = motion.cloned();
                until = steps.pop();
                refuses = fails.planner_code();
            }
            // The step that would fail is not in this plan.
            Some((_, None)) => leaves = set(&BTreeMap::new()),
            None => set(&self.during)(),
        }
        let (tf, topics) = (Arc::clone(tf), Arc::clone(topics));
        let (goal, no_path) = (goal.clone(), Arc::clone(no_path));
        run.on_end = Some(OnEnd(Arc::new(move || {
            if refuses.is_some() {
                *lock(&no_path) = refuses;
            }
            if let Some(motion) = &moves {
                motion.apply((&tf, &topics), &goal, until.as_deref());
            }
            leaves();
        })));
        run
    }
}

/// A node's parameter services, answering from `params`; a set is refused, since the file is the
/// robot.
fn with_params(
    robot: FakeRobot,
    graph: &mut GraphDetail,
    node: &str,
    params: BTreeMap<String, Param>,
) -> FakeRobot {
    let services = [
        ("list_parameters", "rcl_interfaces/srv/ListParameters"),
        ("get_parameters", "rcl_interfaces/srv/GetParameters"),
        (
            "describe_parameters",
            "rcl_interfaces/srv/DescribeParameters",
        ),
        ("set_parameters", "rcl_interfaces/srv/SetParameters"),
    ];
    for (service, ty) in services {
        graph
            .services
            .push((format!("{node}/{service}"), vec![ty.to_owned()]));
    }
    graph.nodes.push(node.to_owned());
    let (listed, got, described) = (params.clone(), params.clone(), params);
    let requested = |request: &Value| -> Vec<String> {
        request["names"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|n| n.as_str().map(str::to_owned))
            .collect()
    };
    robot
        .with_service(&format!("{node}/list_parameters"), move |request| {
            let prefixes: Vec<&str> = request["prefixes"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
                .collect();
            let names: Vec<&String> = listed
                .keys()
                .filter(|n| prefixes.is_empty() || prefixes.iter().any(|p| n.starts_with(p)))
                .collect();
            Ok(json!({"result": {"names": names, "prefixes": []}}))
        })
        .with_service(&format!("{node}/get_parameters"), move |request| {
            let values: Vec<Value> = requested(request)
                .iter()
                .map(|n| got.get(n).map_or(json!({"type": 0}), |p| parameter_value(p.value())))
                .collect();
            Ok(json!({"values": values}))
        })
        .with_service(&format!("{node}/describe_parameters"), move |request| {
            let descriptors: Vec<Value> = requested(request)
                .iter()
                .map(|n| match described.get(n) {
                    Some(Param::Described {
                        value,
                        description,
                        read_only,
                    }) => json!({
                        "name": n,
                        "type": parameter_value(value)["type"],
                        "description": description,
                        "read_only": read_only,
                    }),
                    Some(Param::Plain(value)) => {
                        json!({"name": n, "type": parameter_value(value)["type"], "description": ""})
                    }
                    None => json!({"name": n, "type": 0, "description": ""}),
                })
                .collect();
            Ok(json!({"descriptors": descriptors}))
        })
        .with_service(&format!("{node}/set_parameters"), |request| {
            let n = request["parameters"].as_array().map_or(0, Vec::len);
            Ok(json!({"results": vec![
                json!({"successful": false, "reason": "a scripted robot keeps its parameters"});
                n
            ]}))
        })
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;
    use crate::RobotPort;

    fn robot(text: &serde_json::Value) -> FakeRobot {
        serde_json::from_value::<ScriptedRobot>(text.clone())
            .unwrap()
            .build()
            .unwrap()
    }

    /// A robot whose picks fail with an empty hand, and its left fingers after each message of a
    /// mission of `tree`.
    async fn picks_and_drops(tree: &str) -> (Value, Vec<f64>) {
        let robot: ScriptedRobot = toml::from_str(
            r#"
            [topics]
            "/fingers" = { closed = 0.0 }
            [actions."/run"]
            status = "succeeded"
            result = { outcome = 0 }
            during = { "/fingers" = { closed = 0.5 } }
            after = { "/fingers" = { closed = 0.8 } }
            fails = { skill = "PickObject", reason = "it slipped", code = "moveit:-4" }
            "#,
        )
        .unwrap();
        let robot = robot.build().unwrap();
        let goal = json!({"tree_xml": tree});
        let wait = Duration::from_secs(1);
        let mut run = robot.send_goal("/run", "x", goal, wait).await.unwrap();
        let mut closed = Vec::new();
        while run.feedback.recv().await.is_some() {
            tokio::task::yield_now().await;
            let message = robot.latest("/fingers", "x", wait).await.unwrap();
            closed.push(message["closed"].as_f64().unwrap());
        }
        let result = run.result.await.unwrap().unwrap().result;
        let message = robot.latest("/fingers", "x", wait).await.unwrap();
        closed.push(message["closed"].as_f64().unwrap());
        (result, closed)
    }

    #[tokio::test]
    async fn a_mission_fails_at_the_first_step_of_the_skill_named() {
        let tree = r#"<root><Sequence><SubTree ID="GoToTarget" name="s1_GoToPlace"/><SubTree
            ID="PickObject" name="s2_PickObject"/><SubTree ID="PlaceInto" name="s3_PlaceInto"/>
            </Sequence></root>"#;
        let (result, closed) = picks_and_drops(tree).await;
        assert_eq!(result["outcome"], 1);
        assert_eq!(result["failed_step_id"], "s2");
        assert_eq!(result["failure_reason"], "it slipped");
        assert_eq!(result["failure_code"], "moveit:-4");
        assert_eq!(
            closed,
            [0.0, 0.0, 0.5, 0.8, 0.8, 0.8],
            "closed while it picks, empty by when it fails"
        );
        let walk = r#"<root><SubTree ID="GoToPlace" name="s1_GoToPlace"/></root>"#;
        let (result, closed) = picks_and_drops(walk).await;
        assert_eq!(result["outcome"], 0, "a plan without a pick succeeds");
        assert_eq!(closed, [0.0], "and closes no hand");
    }

    #[tokio::test]
    async fn a_hand_holds_what_a_plan_picked_until_it_is_put_down() {
        let robot = robot(&json!({
            "topics": {"/state": {"holding_left": "", "holding_right": "", "message": "idle"}},
            "actions": {"/run": {"status": "succeeded"}},
            "motion": {"action": "/run", "parent": "map", "child": "base", "seconds": 0.0, "hands": {
                "state": "/state", "names": {"gripper": "right"},
                "takes": [{"skill": "PickObject", "hand": "arm", "object": "object_id"}],
                "empties": [{"skill": "PlaceOn", "hand": "arm"}]}},
        }));
        let held = |tree: &'static str| {
            let robot = &robot;
            async move {
                let wait = Duration::from_secs(1);
                let goal = robot.send_goal("/run", "t", json!({"tree_xml": tree}), wait);
                goal.await.unwrap().result.await.unwrap().unwrap();
                let state = robot.latest("/state", "t", wait).await.unwrap();
                [&state["holding_left"], &state["holding_right"]]
                    .map(|h| h.as_str().unwrap().to_owned())
            }
        };
        let pick = r#"<root><SubTree ID="PickObject" arm="left" object_id="O7"/></root>"#;
        assert_eq!(held(pick).await, ["O7", ""]);
        let no_hand = r#"<root><SubTree ID="PickObject" object_id="O8"/></root>"#;
        assert_eq!(held(no_hand).await, ["O7", ""]);
        let place = r#"<root><SubTree ID="PlaceOn" arm="left" surface_id="O3"/></root>"#;
        assert_eq!(held(place).await, ["", ""]);
        let own_name = r#"<root><SubTree ID="PickObject" arm="gripper" object_id="O9"/></root>"#;
        assert_eq!(held(own_name).await, ["", "O9"]);
    }

    #[tokio::test]
    async fn a_walk_that_fails_for_want_of_a_path_leaves_the_planner_without_one() {
        let robot = robot(&json!({
            "motion": {"action": "/run", "planner": "/plan", "parent": "map", "child": "base",
                       "seconds": 0.0},
            "actions": {"/run": {"status": "succeeded", "fails": {
                "skill": "GoToPlace", "reason": "no path leads there", "code": "nav2:208"}}},
            "transforms": [{"parent": "map", "child": "base"}],
        }));
        let end = |action: &'static str, goal: Value| {
            let robot = &robot;
            async move {
                let sent = robot.send_goal(action, "t", goal, Duration::from_secs(1));
                sent.await.unwrap().result.await.unwrap().unwrap()
            }
        };
        let there = json!({"goal": {"pose": {"position": {"x": 3.0, "y": 0.0}}}});
        let before = end("/plan", there.clone()).await;
        assert_eq!(before.status, GoalStatus::Succeeded);
        let walk = r#"<root><SubTree ID="GoToPlace" name="s1_GoToPlace"/></root>"#;
        end("/run", json!({"tree_xml": walk})).await;
        let after = end("/plan", there).await;
        assert_eq!(after.status, GoalStatus::Aborted);
        assert_eq!(after.result["error_code"], 208);
    }

    #[tokio::test]
    async fn a_file_scripts_the_graph_containers_and_parameters() {
        let robot = robot(&json!({
            "graph": {"topics": {"/scan": "sensor_msgs/msg/LaserScan"}},
            "containers": {"/nav2_container": ["/amcl", "/controller_server"]},
            "params": {"/controller_server": {
                "FollowPath.desired_linear_vel": {"value": 0.6, "description": "Cruise speed, m/s."},
                "use_sim_time": true,
            }},
            "rates": {"/scan": {"hz": 10.0, "bytes": 7000}},
            "transforms": [{"parent": "map", "child": "base_footprint", "x": 1.0, "yaw": 0.5}],
        }));
        let graph = robot.graph_detail().await.unwrap();
        assert!(graph.nodes.contains(&"/amcl".to_owned()), "{graph:?}");
        assert!(
            graph
                .services
                .iter()
                .any(|(n, _)| n == "/controller_server/describe_parameters")
        );
        let hosted = robot
            .call(
                "/nav2_container/_container/list_nodes",
                LIST_NODES,
                json!({}),
                Duration::from_secs(1),
            )
            .await
            .unwrap();
        assert_eq!(
            hosted["full_node_names"],
            json!(["/amcl", "/controller_server"])
        );
        let values = robot
            .call(
                "/controller_server/get_parameters",
                "rcl_interfaces/srv/GetParameters",
                json!({"names": ["FollowPath.desired_linear_vel", "use_sim_time", "nope"]}),
                Duration::from_secs(1),
            )
            .await
            .unwrap();
        assert_eq!(
            values["values"],
            json!([{"type": 3, "double_value": 0.6}, {"type": 1, "bool_value": true}, {"type": 0}])
        );
        let described = robot
            .call(
                "/controller_server/describe_parameters",
                "rcl_interfaces/srv/DescribeParameters",
                json!({"names": ["FollowPath.desired_linear_vel"]}),
                Duration::from_secs(1),
            )
            .await
            .unwrap();
        assert_eq!(
            described["descriptors"][0]["description"],
            "Cruise speed, m/s."
        );
        let pose = robot.transform("map", "base_footprint").unwrap();
        assert!((pose.translation[0] - 1.0).abs() < 1e-9);
        assert!((pose.yaw() - 0.5).abs() < 1e-9);
    }

    #[tokio::test]
    async fn the_nodes_say_who_publishes_a_camera_waits_and_a_rate_must_be_one() {
        let robot = robot(&json!({
            "nodes": {"/laser": {"publishers": {"/scan": "sensor_msgs/msg/LaserScan"}},
                      "/amcl": {"subscribers": {"/scan": "sensor_msgs/msg/LaserScan"}}},
        }));
        let ends = robot.endpoints("/scan").await.unwrap();
        assert_eq!(ends.publishers[0].node, "/laser");
        assert_eq!(ends.subscribers[0].node, "/amcl");
        assert!(robot.frames("/camera/image").unwrap().borrow().is_none());
        for hz in [0.0, -1.0, f64::NAN] {
            let file = ScriptedRobot {
                rates: BTreeMap::from([("/scan".to_owned(), Rate { hz, bytes: 0 })]),
                ..ScriptedRobot::default()
            };
            assert!(file.build().is_err(), "{hz}");
        }
    }

    #[tokio::test]
    async fn a_walk_goes_to_the_last_pose_its_goal_names() {
        let robot = robot(&json!({
            "transforms": [{"parent": "map", "child": "base"}],
            "motion": {
                "action": "/execute", "parent": "map", "child": "base",
                "route": "/route", "walks": ["/through", "/to"],
            },
        }));
        let send = |action: &'static str, goal: Value| {
            let robot = &robot;
            async move {
                let goal = robot
                    .send_goal(action, "t", goal, Duration::from_secs(1))
                    .await
                    .unwrap();
                goal.result.await.unwrap().unwrap()
            }
        };
        let at = |x: f64| json!({"pose": {"position": {"x": x, "y": 1.0}}});
        let pose = |x: f64| {
            let mut p = at(x);
            p["pose"]["orientation"] = json!({"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0});
            p
        };
        send("/through", json!({"poses": [pose(1.0), pose(2.0)]})).await;
        assert!((robot.transform("map", "base").unwrap().planar().0 - 2.0).abs() < 1e-9);
        send(
            "/through",
            json!({"poses": {"goals": [pose(4.0), pose(3.0)]}}),
        )
        .await;
        assert!((robot.transform("map", "base").unwrap().planar().0 - 3.0).abs() < 1e-9);
        send("/to", json!({"pose": pose(5.0)})).await;
        assert!((robot.transform("map", "base").unwrap().planar().0 - 5.0).abs() < 1e-9);
        // A pose without its orientation is none: the walk goes nowhere, not to the origin.
        send("/to", json!({"pose": at(7.0)})).await;
        assert!((robot.transform("map", "base").unwrap().planar().0 - 5.0).abs() < 1e-9);
        let route = send("/route", json!({"goal": pose(9.0)})).await;
        assert_eq!(route.result["path"]["poses"][1], at(9.0));
    }

    #[tokio::test]
    async fn a_mission_moves_the_robot_as_its_plan_says() {
        let robot = robot(&json!({
            "actions": {"/execute": {"status": "succeeded"}},
            "transforms": [{"parent": "map", "child": "base"}],
            "motion": {
                "action": "/execute", "planner": "/plan", "parent": "map", "child": "base",
                "seconds": 0.0,
                "walk": {"skill": "Walk", "metres": "m", "direction": "way"},
                "turn": {"skill": "Turn", "degrees": "deg"},
                "places": {"kitchen": {"x": 3.0, "y": 4.0}, "hall": {"x": -1.0, "y": -1.0}},
                "destinations": ["place", "station"],
            },
        }));
        let run = |tree: &'static str| {
            let robot = &robot;
            async move {
                let goal = robot
                    .send_goal(
                        "/execute",
                        "t",
                        json!({"tree_xml": tree}),
                        Duration::from_secs(1),
                    )
                    .await
                    .unwrap();
                goal.result.await.unwrap().unwrap();
                robot.transform("map", "base").unwrap().planar()
            }
        };
        let near = |a: f64, b: f64| (a - b).abs() < 1e-6;
        let (x, y, _) = run(
            r#"<root><Timeout msec="9"><SubTree ID="Walk" m="2" way="forward"/></Timeout></root>"#,
        )
        .await;
        assert!(near(x, 2.0) && near(y, 0.0));
        let (_, _, yaw) = run(r#"<root><Turn deg="90"/></root>"#).await;
        assert!(near(yaw, std::f64::consts::FRAC_PI_2));
        let (x, y, _) = run(r#"<root><Walk m="1" way="backward"/></root>"#).await;
        assert!(
            near(x, 2.0) && near(y, -1.0),
            "along its new heading: {x} {y}"
        );
        let (x, y, yaw) = run(r#"<root><Go place="kitchen"/></root>"#).await;
        assert!(near(x, 3.0) && near(y, 4.0) && near(yaw, std::f64::consts::FRAC_PI_2));
        let (x, _, yaw) = run(r#"<root><SubTree ID="Pose" station="1.5;-2;0.5"/></root>"#).await;
        assert!(near(x, 1.5) && near(yaw, 0.5));
        let (x, y, _) = run(r#"<root><Go place="kitchen"/></root>"#).await;
        assert!(near(x, 3.0) && near(y, 4.0));
        // A walk it cannot read, and a step that only mentions a place, move nothing.
        let (x, y, _) = run(r#"<root><Walk m="2" way="sideways"/></root>"#).await;
        assert!(near(x, 3.0) && near(y, 4.0));
        let (x, y, _) = run(r#"<root><Look phrase="hall"/></root>"#).await;
        assert!(near(x, 3.0) && near(y, 4.0), "only a destination moves it");
        let path = robot
            .send_goal(
                "/plan",
                "t",
                json!({"goal": {"pose": {"position": {"x": 3.0, "y": 8.0}}}}),
                Duration::from_secs(1),
            )
            .await
            .unwrap()
            .result
            .await
            .unwrap()
            .unwrap()
            .result;
        assert_eq!(path["path"]["poses"][0]["pose"]["position"]["y"], 4.0);
        assert_eq!(path["path"]["poses"][1]["pose"]["position"]["y"], 8.0);
    }

    #[tokio::test]
    async fn a_reply_goes_by_the_longest_word_the_request_holds() {
        let robot = robot(&json!({"replies": {"/find": {
            "field": "query",
            "by": {"mug": {"n": 1}, "red mug": {"n": 2}},
            "otherwise": {"n": 0},
        }}}));
        let ask = |query: &'static str| {
            let robot = &robot;
            async move {
                robot
                    .call(
                        "/find",
                        "t",
                        json!({"query": query}),
                        Duration::from_secs(1),
                    )
                    .await
                    .unwrap()["n"]
                    .as_u64()
            }
        };
        assert_eq!(ask("the small Red Mug").await, Some(2));
        assert_eq!(ask("a mug").await, Some(1));
        assert_eq!(ask("sofa").await, Some(0));
    }

    #[tokio::test]
    async fn a_camera_gives_its_file() {
        let dir = std::env::temp_dir().join(format!("scripted-frame-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("a.png");
        image::RgbImage::new(4, 2).save(&file).unwrap();
        let robot = robot(&json!({"frames": {"/cam": file}}));
        let mut frames = robot.frames("/cam").unwrap();
        let frame = frames.borrow_and_update().clone().unwrap();
        assert_eq!((frame.width, frame.height, frame.step), (4, 2, 12));
        tokio::time::timeout(FRAME_PERIOD * 4, frames.changed())
            .await
            .unwrap()
            .unwrap();
        assert!(frames.borrow().as_ref().unwrap().stamp_s > frame.stamp_s);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[tokio::test]
    async fn a_scripted_message_is_stamped_as_the_frame_on_screen() {
        let dir = std::env::temp_dir().join(format!("scripted-dets-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("a.png");
        image::RgbImage::new(4, 2).save(&file).unwrap();
        let robot = robot(&json!({
            "frames": {"/cam": file},
            "topics": {"/dets": {"header": {"stamp": {"sec": 5}}, "detections": []}},
        }));
        let mut frames = robot.frames("/cam").unwrap();
        tokio::time::timeout(FRAME_PERIOD * 4, frames.changed())
            .await
            .unwrap()
            .unwrap();
        let shown = frames.borrow().as_ref().unwrap().stamp_s;
        let msg = robot.latest("/dets", "", Duration::ZERO).await.unwrap();
        let stamp = &msg["header"]["stamp"];
        let at = stamp["sec"].as_f64().unwrap() + stamp["nanosec"].as_f64().unwrap() * 1e-9;
        // The read may fall one frame later than the frame shown.
        let ahead = at - shown;
        assert!(
            ahead.abs() < 0.01 || (ahead - FRAME_PERIOD.as_secs_f64()).abs() < 0.01,
            "{at} against {shown}"
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_later_file_replaces_an_earlier_one_key_by_key() {
        let base: ScriptedRobot = serde_json::from_value(json!({
            "services": {"/a": {"x": 1}, "/b": {"x": 1}},
        }))
        .unwrap();
        let over: ScriptedRobot =
            serde_json::from_value(json!({"services": {"/b": {"x": 2}}})).unwrap();
        let both = base.with(over);
        assert_eq!(both.services["/a"], json!({"x": 1}));
        assert_eq!(both.services["/b"], json!({"x": 2}));
    }
}
