//! The robot's skill catalog, as its executor's `GetCatalog` serves it.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use serde::Deserialize;

/// The navigation macros a plan never names: it writes `GoToPlace`, which becomes one of these.
pub const GO_TO_POSE: &str = "GoToPose";
/// See [`GO_TO_POSE`].
pub const GO_TO_TARGET: &str = "GoToTarget";
/// The skill plans use to move the base.
pub const GO_TO_PLACE: &str = "GoToPlace";
/// Walks through places in turn without stopping at each, as Nav2 runs it for NervROS.
pub const WALK_ROUTE: &str = "WalkRoute";
/// Walks to a target along the robot's route graph, as Nav2 runs it for `NervROS`.
pub const WALK_GRAPH: &str = "WalkGraph";
/// The skill that looks for something with the detector, and says what it calls it.
pub const FIND_IN_VIEW: &str = "FindInView";

/// Every skill the executor can run.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Catalog {
    /// Changes whenever the catalog does; approvals name it.
    pub catalog_version: String,
    /// The skills.
    pub skills: Vec<Skill>,
    /// What a skill an agent teaches may be built from, when the executor takes taught skills.
    #[serde(default)]
    pub learnable: Option<Learnable>,
}

/// The leaves a taught skill may use, and its bounds.
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
pub struct Learnable {
    /// Each leaf by its tag.
    pub leaves: BTreeMap<String, LearnableLeaf>,
    /// The longest a taught skill may take.
    pub max_duration_s: f64,
    /// Its size, in nodes.
    pub max_nodes: u32,
}

/// One leaf a taught skill may use.
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
pub struct LearnableLeaf {
    /// What it takes: `base`, `arms`, or empty.
    #[serde(default)]
    pub holds: String,
    /// Its inputs: name to what it is for.
    #[serde(default)]
    pub ports: BTreeMap<String, String>,
    /// Groups of inputs of which a body sets exactly one, such as a target or a frame.
    #[serde(default)]
    pub one_of: Vec<Vec<String>>,
    /// The inputs that take a world-model id, when the executor types them: a `world_id`
    /// argument may feed only these.
    #[serde(default)]
    pub world_ids: Option<Vec<String>>,
    /// The only values an input takes, for the inputs the executor fixes, as an arm's `left` or
    /// `right`: an argument fed to one takes only these too.
    #[serde(default)]
    pub values: BTreeMap<String, Vec<String>>,
    /// The longest the leaf runs, s, when the executor says.
    #[serde(default)]
    pub time_s: Option<f64>,
}

/// A skill whose catalog entry does not say counts as idempotent, as before the field existed.
const fn idempotent_unless_said() -> bool {
    true
}

/// One skill: a behaviour-tree macro in the executor's library.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Skill {
    /// The name plans use.
    pub name: String,
    /// For the model.
    #[serde(default)]
    pub description: String,
    /// Its inputs, all required.
    #[serde(default)]
    pub args: Vec<Arg>,
    /// What it hands on, which a later step of the same mission can take as an argument.
    #[serde(default)]
    pub outputs: Vec<Arg>,
    /// Predicates that must hold before it runs.
    #[serde(default)]
    pub requires: Vec<String>,
    /// Predicates that hold after it succeeds.
    #[serde(default)]
    pub effects: Vec<String>,
    /// `base`, `left_arm`, `right_arm`.
    #[serde(default)]
    pub resources: Vec<String>,
    /// Its own timeout; a step may ask for less, never more.
    pub max_duration_s: f64,
    /// The argument that says how long it takes, s, as a wait's does: its step then has that long
    /// and a little more, unless the plan gives it a timeout of its own.
    #[serde(default)]
    pub lasts: Option<String>,
    /// Whether running it twice does no more than running it once. One that is not (a straight
    /// walk, a turn, a pick) may not be retried: a retry would repeat what it already did.
    #[serde(default = "idempotent_unless_said")]
    pub idempotent: bool,
    /// The `SubTree` ID in the executor's library.
    pub template: String,
    /// For a skill an agent taught: `draft` until a mission with it succeeds, then `kept`.
    #[serde(default)]
    pub learned: String,
    /// For a taught skill: the operator's request it was taught for.
    #[serde(default)]
    pub taught_for: String,
    /// For a taught skill: when it was last taught or kept, in seconds since 1970.
    #[serde(default)]
    pub taught_s: f64,
    /// The stack NervROS runs it through itself, such as Nav2, where the robot's executor has no
    /// skill of the name; empty for the executor's own.
    #[serde(default)]
    pub native: String,
    /// Whether a mission can wait after it for its work to be judged. Unsaid, as in the executor's
    /// own catalog, it is as the profile says of the executor.
    #[serde(default)]
    pub checkpoint: Option<bool>,
    /// How much nearer to its thing it brings the base itself, as a pick that walks up to a table;
    /// none for a skill that leaves the base where it stands.
    #[serde(default)]
    pub approach: Option<Approach>,
}

/// How a skill brings the base up to what it handles.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct Approach {
    /// The farthest it moves the base, m.
    pub m: f64,
    /// How near the base's centre gets to the edge of what the thing stands on, m.
    #[serde(default)]
    pub edge_m: f64,
    /// The farthest ahead of the base's centre it leaves its thing, m.
    #[serde(default = "arms_length")]
    pub to_m: f64,
    /// How far to a side of the robot's heading the thing may be when it starts, degrees.
    #[serde(default = "anywhere")]
    pub ahead_deg: f64,
}

const fn anywhere() -> f64 {
    180.0
}

/// Farther ahead than any hand is used.
const fn arms_length() -> f64 {
    1.5
}

/// One input of a skill, or one of its outputs.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Arg {
    /// The port name.
    pub name: String,
    /// `world_id` for an id from the world model, else `string`.
    #[serde(default, rename = "type")]
    pub kind: String,
    /// How the executor checks the value: `id`, `phrase`, `station`, `number`, or empty for any
    /// text. A `world_id` with `phrase` also takes plain words the world model searches for.
    #[serde(default)]
    pub format: String,
    /// What a `world_id` names: `object`, `room`, or empty for either.
    #[serde(default)]
    pub names: String,
    /// For the model.
    #[serde(default)]
    pub description: String,
    /// Allowed values; empty means any.
    #[serde(default, rename = "enum")]
    pub choices: Vec<String>,
    /// The robot narrowed `choices` to what it can do where it is, as the only names a simulated
    /// detector knows: what an earlier step found may stand in for one.
    #[serde(default)]
    pub narrowed: bool,
    /// The value it has when nobody says, as a turn is a quarter turn unless told otherwise. An
    /// amount without one is the operator's to give.
    #[serde(default)]
    pub default: Option<String>,
    /// Filled in by the planner instead of the model, as `label(<arg>)`: the world model's label
    /// of the object another argument names.
    #[serde(default)]
    pub default_from: Option<String>,
}

impl Arg {
    /// Whether the value must be a world model id. A catalog that gives no type falls back on the
    /// `*_id` naming convention.
    #[must_use]
    pub fn is_world_id(&self) -> bool {
        match self.kind.as_str() {
            "world_id" => true,
            "" => self.name.ends_with("_id"),
            _ => false,
        }
    }
}

impl Catalog {
    /// Parses `GetCatalog.catalog_json`.
    ///
    /// # Errors
    ///
    /// The JSON does not have the catalog's shape, or a skill has no time to run.
    pub fn parse(json: &str) -> Result<Self, serde_json::Error> {
        let catalog: Self = serde_json::from_str(json)?;
        match catalog.skills.iter().find(|s| s.max_duration_s <= 0.0) {
            Some(s) => Err(serde::de::Error::custom(format!(
                "skill {} has max_duration_s {}; it must be positive",
                s.name, s.max_duration_s
            ))),
            None => Ok(catalog),
        }
    }

    /// A skill by name.
    #[must_use]
    pub fn skill(&self, name: &str) -> Option<&Skill> {
        self.skills.iter().find(|s| s.name == name)
    }

    /// Whether the base can be sent somewhere: the executor has either navigation macro.
    #[must_use]
    pub fn can_travel(&self) -> bool {
        self.skill(GO_TO_POSE).is_some() || self.skill(GO_TO_TARGET).is_some()
    }

    /// The skill names a plan may use: the catalog's, with the navigation macros folded into
    /// `GoToPlace`.
    #[must_use]
    pub fn plan_skills(&self) -> Vec<String> {
        let mut names: Vec<String> = self
            .skills
            .iter()
            .filter(|s| s.name != GO_TO_POSE && s.name != GO_TO_TARGET)
            .map(|s| s.name.clone())
            .collect();
        if self.can_travel() {
            names.insert(0, GO_TO_PLACE.to_owned());
        }
        names
    }

    fn plan_facing(&self) -> impl Iterator<Item = &Skill> {
        self.skills
            .iter()
            .filter(|s| s.name != GO_TO_POSE && s.name != GO_TO_TARGET)
    }

    /// Each plan skill as `Name(arg, arg)`, with only the arguments the model fills.
    #[must_use]
    pub fn signatures(&self) -> Vec<String> {
        let mut out = Vec::new();
        if self.can_travel() {
            out.push(format!("{GO_TO_PLACE}(place)"));
        }
        for s in self.plan_facing() {
            let names: Vec<&str> = s.model_args().map(|a| a.name.as_str()).collect();
            out.push(format!("{}({})", s.name, names.join(", ")));
        }
        out
    }

    /// Each plan skill with what it does, what it needs and its arguments, for the model.
    #[must_use]
    pub fn describe(&self) -> String {
        let mut out = Vec::new();
        if self.can_travel() {
            let mut text = format!(
                "- {GO_TO_PLACE}(place): go to a named place, a room, or up to an object.\n    \
                 place: a place or room from list_places, or an object id from find_objects"
            );
            for o in self.skill(GO_TO_TARGET).iter().flat_map(|s| &s.outputs) {
                let _ = write!(
                    text,
                    "; or what an object is (red mug), for the nearest one, when a later step \
                     takes its {}\n    hands on {} (to a room or an object): {}",
                    o.name, o.name, o.description
                );
            }
            out.push(text);
        }
        for (s, signature) in self.plan_facing().zip(
            self.signatures()
                .into_iter()
                .skip(usize::from(self.can_travel())),
        ) {
            let mut text = format!("- {signature}: {}", s.description);
            match s.learned.as_str() {
                "draft" => text.push_str(" (Taught, not yet tried: say so when you plan it.)"),
                "kept" => text.push_str(" (Taught.)"),
                _ => {}
            }
            if !s.requires.is_empty() {
                let _ = write!(text, " Needs {}.", s.requires.join(" and "));
            }
            for a in s.model_args() {
                // A bare value reads like an example: say what it is and that only those go.
                let what = match (a.choices.is_empty(), a.description.is_empty()) {
                    (true, _) => a.description.clone(),
                    (false, true) => format!("only {}", a.choices.join(" or ")),
                    (false, false) => {
                        format!("{}; only {}", a.description, a.choices.join(" or "))
                    }
                };
                let _ = write!(text, "\n    {}: {what}", a.name);
            }
            for o in &s.outputs {
                let _ = write!(text, "\n    hands on {}: {}", o.name, o.description);
            }
            out.push(text);
        }
        out.join("\n")
    }
}

impl Skill {
    /// The arguments the model fills: all but those the planner derives.
    pub fn model_args(&self) -> impl Iterator<Item = &Arg> {
        self.args.iter().filter(|a| a.default_from.is_none())
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// The catalog shape grove-g1's executor serves, trimmed.
    pub(crate) const CATALOG: &str = r#"{"catalog_version": "a1b2c3d4e5f6", "skills": [
        {"name": "GoToPose", "description": "Walk to a pose.", "args": [{"name": "station", "type": "string", "description": "x;y;yaw", "enum": []}],
         "requires": [], "effects": ["at(station)"], "resources": ["base"], "idempotent": true, "risk": "motion", "max_duration_s": 300, "template": "GoToPose"},
        {"name": "GoToTarget", "description": "Walk to a room or object.", "args": [{"name": "target", "type": "string", "description": "id", "enum": []}],
         "requires": [], "effects": ["at(target)"], "resources": ["base"], "idempotent": true, "risk": "motion", "max_duration_s": 300, "template": "GoToTarget"},
        {"name": "PickObject", "description": "Pick an object up.", "args": [
            {"name": "object_id", "type": "string", "description": "its world model id, or the name the detector reports", "enum": []},
            {"name": "phrase", "type": "string", "description": "what the detector looks for", "enum": []},
            {"name": "arm", "type": "string", "description": "which arm", "enum": ["left", "right"]}],
         "requires": ["near(object_id)", "hand_empty(arm)"], "effects": ["holding(arm, object_id)"], "resources": ["base", "left_arm", "right_arm"], "idempotent": false, "risk": "manipulation", "max_duration_s": 420, "template": "PickObject"},
        {"name": "PlaceInto", "description": "Put the held object into a container.", "args": [
            {"name": "container_id", "type": "string", "description": "its world model id, or the name the detector reports", "enum": []},
            {"name": "phrase", "type": "string", "description": "what the detector looks for", "enum": []},
            {"name": "arm", "type": "string", "description": "the arm that holds it", "enum": ["left", "right"]}],
         "requires": ["near(container_id)", "holding(arm, X)"], "effects": ["inside(X, container_id)", "hand_empty(arm)"], "resources": ["base", "left_arm", "right_arm"], "idempotent": false, "risk": "manipulation", "max_duration_s": 360, "template": "PlaceInto"},
        {"name": "TuckForTravel", "description": "Fold the arms for walking.", "args": [],
         "requires": [], "effects": [], "resources": ["left_arm", "right_arm"], "idempotent": true, "risk": "manipulation", "max_duration_s": 30, "template": "TuckForTravel"}
    ]}"#;

    #[test]
    fn navigation_folds_into_go_to_place() {
        let c = Catalog::parse(CATALOG).unwrap();
        assert_eq!(
            c.plan_skills(),
            ["GoToPlace", "PickObject", "PlaceInto", "TuckForTravel"]
        );
        let text = c.describe();
        assert!(text.contains(
            "- PickObject(object_id, phrase, arm): Pick an object up. Needs near(object_id) and hand_empty(arm)."
        ));
        assert!(text.contains("\n    arm: which arm; only left or right"));
        assert!(text.contains("\n    phrase: what the detector looks for"));
        assert!(!text.contains("GoToPose"));
    }
}
