//! Plans: what the model sends, and how one becomes a behaviour tree for the executor.
//!
//! A plan is a list of steps, each naming a catalog skill. Compiling checks every step against
//! the catalog and the world model, and writes a `Mission` tree of `SubTree` references to the
//! executor's own macros, each wrapped in its step's timeout, retries and optional flag. The
//! executor validates the tree again; the hash of the exact XML is what the operator approves.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use serde::{Deserialize, Deserializer, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};

use super::catalog::{
    Arg, Catalog, GO_TO_PLACE, GO_TO_POSE, GO_TO_TARGET, Skill, WALK_GRAPH, WALK_ROUTE,
};
use super::check::AT_PLACE_M;
use super::hands::in_words;
use crate::profile::PlaceConfig;
use crate::zones::Held;

/// Plans longer than this are split by the model into several missions.
pub const MAX_STEPS: usize = 12;
/// What a step that says how long it takes has beside that, to start and to end, s.
const LASTS_SPARE_S: f64 = 30.0;
/// What a `Checkpoint` in the tree is named by, before the id of the step it judges: `check_s2`.
pub(super) const CHECKPOINT_NAME: &str = "check_";
const MAX_RETRIES: u8 = 2;
/// The longest id a plan may give a step.
const MAX_ID: usize = 24;
/// The longest phrase the executor takes, in characters.
const MAX_PHRASE: usize = 80;
/// How near the robot must already stand for a skill that needs it near an object; the executor's
/// skills ask for about half a metre.
const NEAR_M: f64 = 0.6;

/// What the model sends to `run_mission`.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Plan {
    /// What the operator asked for, in a few words; the first step's `why` when left out.
    #[serde(default)]
    pub intent: String,
    /// A model's own end state, accepted and ignored: [`Compiled::goal`] comes from the steps.
    #[serde(default)]
    pub goal: Vec<String>,
    /// In order.
    pub steps: Vec<Step>,
}

/// One step.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Step {
    /// The plan's own name for it, by which a later step takes what it hands on: an argument
    /// whose value is `{look.object_id}` takes the `object_id` of the step with id `look`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub id: Option<String>,
    /// A catalog skill, or `GoToPlace`.
    pub skill: String,
    /// The skill's arguments. A list of `{name, value}` or an object both work.
    #[serde(default, deserialize_with = "args_list_or_map")]
    pub args: Vec<StepArg>,
    /// Extra attempts after a failure, 0 to 2.
    #[serde(default)]
    pub retries: u8,
    /// At most the skill's own timeout, which is also the default.
    #[serde(default)]
    pub timeout_s: Option<f64>,
    /// A failure here does not fail the mission.
    #[serde(default)]
    pub optional: bool,
    /// Why this step, for the operator.
    #[serde(default)]
    pub why: String,
}

/// One argument.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct StepArg {
    /// The skill's port name.
    pub name: String,
    /// Its value.
    pub value: String,
}

/// The value of argument `name`, trimmed as every reader takes it: ` O17` is `O17`.
#[must_use]
pub fn arg<'a>(args: &'a [StepArg], name: &str) -> Option<&'a str> {
    args.iter().find(|a| a.name == name).map(|a| a.value.trim())
}

/// The step id and output a value that is wholly `{look.object_id}` takes, if it is one.
#[must_use]
pub fn reference(value: &str) -> Option<(&str, &str)> {
    value
        .trim()
        .strip_prefix('{')?
        .strip_suffix('}')?
        .split_once('.')
}

/// Why an earlier step's output cannot be argument `arg`, as the executor judges it too.
fn mismatch(arg: &Arg, out: &Arg) -> Option<String> {
    let name = &arg.name;
    // Narrowed to the robot's own names, an argument takes what a step found on the robot, but
    // not a world model's id.
    if !arg.choices.is_empty() && (!arg.narrowed || out.kind == "world_id") {
        return Some(format!(
            "`{name}` takes only {}, not what a step hands on",
            arg.choices.join(", ")
        ));
    }
    if arg.kind == "world_id" && out.kind != "world_id" {
        return Some(format!(
            "`{name}` takes an id from the world model, and {} is not one",
            out.name
        ));
    }
    if arg.format == "id" && out.kind != "world_id" && out.format != "id" {
        return Some(format!("`{name}` takes an id, and {} is not one", out.name));
    }
    if arg.kind != "world_id"
        && arg.format != "id"
        && !arg.format.is_empty()
        && arg.format != out.format
    {
        return Some(format!(
            "`{name}` takes a {}, and {} is not one",
            arg.format, out.name
        ));
    }
    None
}

/// A step that hands something on, as the steps after it see it.
struct Producer<'a> {
    /// Its id in the tree, such as `s3`.
    compiled: String,
    /// The skill it compiled to: `GoToPlace` becomes `GoToTarget` or `GoToPose`.
    skill: &'a Skill,
    step: &'a Step,
}

/// What a step needs to know of the others: the earlier ones that hand things on, by their
/// plan ids, and which of its own outputs later steps take.
struct Links<'a> {
    produced: BTreeMap<String, Producer<'a>>,
    taken: BTreeMap<String, BTreeSet<String>>,
}

impl Links<'_> {
    fn taken(&self, step: &Step) -> Option<&BTreeSet<String>> {
        step.id.as_ref().and_then(|id| self.taken.get(id))
    }

    /// What a walk to a label leaves the robot at, `at(red mug)`, when a later step takes the
    /// object it chose.
    fn chosen(&self, step: &Step, spot: Option<&Spot>) -> Option<String> {
        spot.filter(|s| s.xy.is_none())
            .filter(|_| self.taken(step).is_some_and(|t| t.contains("target_id")))
            .map(|s| format!("at({})", s.id))
    }

    /// What step `id` should leave, by the keys the tree hands things on under: a walk to a label
    /// ends at whichever object it chose, which it hands on.
    fn expected(&self, id: &str, left: Vec<String>, chosen: Option<&str>) -> Vec<String> {
        left.into_iter()
            .map(|p| match chosen {
                Some(at) if at == p => format!("at({{{id}_target_id}})"),
                _ => self.keyed(&p),
            })
            .collect()
    }

    /// `predicate` with each `{look.object_id}` of the plan as the key the tree hands it on under,
    /// `{s1_object_id}`.
    fn keyed(&self, predicate: &str) -> String {
        self.produced
            .iter()
            .fold(predicate.to_owned(), |p, (name, by)| {
                p.replace(&format!("{{{name}."), &format!("{{{}_", by.compiled))
            })
    }
}

/// Checks the plan's step ids, and gathers which outputs later steps take from each.
fn links<'a>(plan: &Plan, problems: &mut Vec<Problem>) -> Links<'a> {
    let mut ids = BTreeSet::new();
    for (i, step) in plan.steps.iter().enumerate() {
        let Some(id) = &step.id else { continue };
        let shaped = id.len() <= MAX_ID
            && id.starts_with(|c: char| c.is_ascii_alphabetic())
            && id.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
        if !shaped {
            problems.push(Problem::new(
                &format!("step {}", i + 1),
                "id",
                format!("an id is a letter, then letters, digits or _, at most {MAX_ID}"),
            ));
        } else if !ids.insert(id.clone()) {
            problems.push(Problem::new(
                &format!("step {}", i + 1),
                "id",
                format!("two steps have the id `{id}`"),
            ));
        }
    }
    let mut taken: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for a in plan.steps.iter().flat_map(|s| &s.args) {
        if let Some((from, out)) = reference(&a.value) {
            taken
                .entry(from.to_owned())
                .or_default()
                .insert(out.to_owned());
        }
    }
    Links {
        produced: BTreeMap::new(),
        taken,
    }
}

// Small models often send `{"arm": "right"}` for the list form; both mean the same.
fn args_list_or_map<'de, D: Deserializer<'de>>(d: D) -> Result<Vec<StepArg>, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum Form {
        List(Vec<StepArg>),
        Map(BTreeMap<String, Value>),
    }
    Ok(match Form::deserialize(d)? {
        Form::List(list) => list,
        Form::Map(map) => map
            .into_iter()
            .map(|(name, v)| StepArg {
                name,
                value: v.as_str().map_or_else(|| v.to_string(), str::to_owned),
            })
            .collect(),
    })
}

/// Something in the world model a plan can name.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Thing {
    /// Its id, such as `O17` or `R2`.
    pub id: String,
    /// Its name or label.
    pub name: String,
    /// Everything the world model calls it, its name and its label, to find it by in words.
    pub called: String,
    /// Where it is on the map, when known.
    pub xy: Option<(f64, f64)>,
    /// The room an object is in, by its id; empty when unknown, and for a room.
    pub room: String,
}

impl Thing {
    /// Every word for it.
    pub(super) fn words(&self) -> String {
        format!("{} {}", self.name, self.called)
    }
}

/// What exists when a plan is compiled, and the robot as it starts.
#[derive(Debug, Clone, Default)]
pub struct World {
    /// Named places.
    pub places: Vec<PlaceConfig>,
    /// Rooms, placed at their centroids.
    pub rooms: Vec<Thing>,
    /// The room each named place is in, by the place's name and the room's id.
    pub place_rooms: BTreeMap<String, String>,
    /// Objects.
    pub objects: Vec<Thing>,
    /// The robot on the map, when known.
    pub robot: Option<(f64, f64)>,
    /// Which way it faces, radians, when known.
    pub heading: Option<f64>,
    /// What each hand holds, by arm; empty when nothing.
    pub holding: BTreeMap<String, String>,
    /// What the robot's hands get to, when its arms are modelled.
    pub reach: Option<super::reach::Reach>,
}

impl World {
    /// Whether an object or room with this id is in the world model.
    fn knows(&self, id: &str) -> bool {
        self.objects.iter().chain(&self.rooms).any(|t| t.id == id)
    }

    /// The things with these ids, with what the world model calls them.
    pub(super) fn held(&self, ids: &[String]) -> Vec<Held> {
        ids.iter()
            .map(|id| Held {
                id: id.clone(),
                name: self
                    .objects
                    .iter()
                    .find(|o| o.id == *id)
                    .map(Thing::words)
                    .unwrap_or_default(),
            })
            .collect()
    }

    /// Whether the world model holds `id` as what an argument `names`: an object, a room, or
    /// either when it does not say.
    fn holds(&self, id: &str, names: &str) -> bool {
        match names {
            "object" => self.objects.iter().any(|t| t.id == id),
            "room" => self.rooms.iter().any(|t| t.id == id),
            _ => self.knows(id),
        }
    }
}

/// Where a `GoToPlace` leaves the robot.
struct Spot {
    id: String,
    xy: Option<(f64, f64)>,
    yaw: Option<f64>,
}

/// The robot as the plan so far leaves it.
struct Sim {
    at: Option<String>,
    xy: Option<(f64, f64)>,
    yaw: Option<f64>,
    holding: BTreeMap<String, String>,
    /// Where each placed object rests: the object, its host and `inside` or `on`.
    placed: Vec<(String, String, &'static str)>,
    /// The named pose each arm was sent to.
    arms: BTreeMap<String, String>,
}

impl Sim {
    /// The robot as a plan begins.
    fn of(world: &World) -> Self {
        Self {
            at: None,
            xy: world.robot,
            yaw: world.heading,
            holding: world.holding.clone(),
            placed: Vec::new(),
            arms: BTreeMap::new(),
        }
    }

    /// What its hands hold, by id.
    fn in_hand(&self) -> Vec<String> {
        let held = self.holding.values().filter(|held| !held.is_empty());
        held.cloned().collect()
    }

    /// The named place the robot is at: the one the plan walked to last or, before any walk, the
    /// one it stands at now.
    fn place<'w>(&self, world: &'w World) -> Option<&'w PlaceConfig> {
        world.places.iter().find(|p| match (&self.at, self.xy) {
            (Some(at), _) => p.name == *at,
            (None, Some((x, y))) => (p.pose.x - x).hypot(p.pose.y - y) <= AT_PLACE_M,
            (None, None) => false,
        })
    }

    /// Whether the robot is near enough to `target` for `step` to handle it: beside it with it in
    /// its hand's reach, or at a named place its hand gets to it from. Such a place was chosen to
    /// work from, and a walk up to the thing would only take the robot off it.
    fn near(&self, target: &str, (step, skill): (&Step, &Skill), world: &World) -> bool {
        if self.at.as_deref() == Some(target) {
            return true;
        }
        if let Some(at) = &self.at
            && world
                .places
                .iter()
                .any(|p| p.name == *at && p.near.iter().any(|n| n == target))
        {
            return true;
        }
        let thing = world.objects.iter().find(|o| o.id == target);
        let (Some((x, y)), Some((tx, ty))) = (self.xy, thing.and_then(|t| t.xy)) else {
            return false;
        };
        let gets = world.reach.as_ref().and_then(|reach| {
            let (hand, _) = super::reach::handled(&step.args, skill, reach.arm())?;
            reach.gets(hand, target, skill, (x, y, self.yaw))
        });
        match gets {
            Some(gets) if self.place(world).is_some() => gets,
            Some(false) => false,
            _ => (tx - x).hypot(ty - y) <= NEAR_M,
        }
    }

    /// Checks a skill's needs against the robot so far, then applies what it does. Understands
    /// `near(x)`, `holding(arm, x)` and `hand_empty(arm)`, where `x` names an argument or, as a
    /// capital letter, any object; other predicates are left to the executor.
    fn run(&mut self, id: &str, step: &Step, skill: &Skill, world: &World) -> Vec<Problem> {
        let value = |name: &str| arg(&step.args, name).map(str::to_owned);
        let mut problems = Vec::new();
        let mut problem = |field: &str, text: String| {
            problems.push(Problem::new(id, field, format!("{} {text}", skill.name)));
        };
        for need in &skill.requires {
            let Some((name, args)) = predicate(need) else {
                continue;
            };
            match (name, args.as_slice()) {
                // Only what the world model knows can be judged; nearness to anything else, such
                // as a detector's name for an object, is the executor's to check.
                ("near", [x]) => {
                    if let Some(target) = value(x)
                        && world.knows(&target)
                        && !self.near(&target, (step, skill), world)
                    {
                        problem(
                            x,
                            format!(
                                "needs the robot near {target} first: add {GO_TO_PLACE}(place={target}) before this step"
                            ),
                        );
                    }
                }
                ("holding", [a, x]) => {
                    let Some(arm) = value(a) else { continue };
                    let held = self.held(&arm);
                    let wanted = value(x);
                    let ok = wanted.as_ref().map_or(!held.is_empty(), |obj| held == *obj);
                    if !ok {
                        let what = wanted.unwrap_or_else(|| "something".to_owned());
                        problem(
                            a,
                            format!(
                                "needs the {} to hold {what} first: pick it up earlier in the plan{}",
                                in_words(&arm),
                                if self.holding.len() > 1 {
                                    ", or use the arm that holds it"
                                } else {
                                    ""
                                }
                            ),
                        );
                    }
                }
                ("hand_empty", [a]) => {
                    let Some(arm) = value(a) else { continue };
                    let held = self.held(&arm);
                    if !held.is_empty() {
                        problem(
                            a,
                            format!(
                                "needs the {} empty, but it holds {held}: place it first{}",
                                in_words(&arm),
                                if self.holding.len() > 1 {
                                    " or use the other hand"
                                } else {
                                    ""
                                }
                            ),
                        );
                    }
                }
                _ => {}
            }
        }
        problems.append(&mut self.apply(id, step, skill));
        // A skill that takes the base may move it, as a pick backs off the surface afterwards, so
        // the robot's position is unknown until the next walk; `still()` says it stays, as a wait.
        let stays = skill
            .effects
            .iter()
            .any(|e| predicate(e).is_some_and(|(name, _)| name == "still"));
        if !stays && skill.resources.iter().any(|r| r == "base") {
            self.at = None;
            self.xy = None;
        }
        problems
    }

    /// Applies what a skill does, as `run` checked it may.
    fn apply(&mut self, id: &str, step: &Step, skill: &Skill) -> Vec<Problem> {
        let value = |name: &str| arg(&step.args, name).map(str::to_owned);
        let mut problems = Vec::new();
        for effect in &skill.effects {
            let Some((name, args)) = predicate(effect) else {
                continue;
            };
            match (name, args.as_slice()) {
                ("holding", [a, x]) => {
                    if let (Some(arm), Some(obj)) = (value(a), value(x)) {
                        self.placed.retain(|(o, _, _)| *o != obj);
                        // A replan after a failed place tends to pick the object up again.
                        if let Some((hand, _)) = self.holding.iter().find(|(_, held)| **held == obj)
                        {
                            problems.push(Problem::new(
                                id,
                                x,
                                format!(
                                    "{obj} is already in the {}: place it instead of picking it up again",
                                    in_words(hand)
                                ),
                            ));
                        }
                        self.holding.insert(arm, obj);
                    }
                }
                ("hand_empty", [a]) => {
                    if let Some(arm) = value(a) {
                        self.holding.insert(arm, String::new());
                    }
                }
                ("arm_at", [a, at]) => {
                    if let (Some(arm), Some(pose)) = (value(a), value(at)) {
                        self.arms.insert(arm, pose);
                    }
                }
                // `X`, a capital, is what the hand the skill needs holding holds: its effects
                // come before `hand_empty` empties it.
                ("inside" | "on", [x, c]) => {
                    let relation = if name == "on" { "on" } else { "inside" };
                    let obj = if x.starts_with(char::is_uppercase) {
                        skill
                            .requires
                            .iter()
                            .find_map(|need| match predicate(need) {
                                Some(("holding", r)) if r.len() == 2 && r[1] == *x => {
                                    value(r[0]).map(|arm| self.held(&arm))
                                }
                                _ => None,
                            })
                            .filter(|o| !o.is_empty())
                    } else {
                        value(x)
                    };
                    if let (Some(obj), Some(container)) = (obj, value(c)) {
                        self.placed.retain(|(o, _, _)| *o != obj);
                        self.placed.push((obj, container, relation));
                    }
                }
                _ => {}
            }
        }
        problems
    }

    fn held(&self, arm: &str) -> String {
        self.holding.get(arm).cloned().unwrap_or_default()
    }

    /// What holds once every step has run, of what can be named beforehand: what a step finds is
    /// known only once it runs, so nothing can be checked against it.
    fn end_state(&self) -> Vec<String> {
        let mut out = self.state();
        out.retain(|p| !p.contains('{'));
        out
    }

    /// Where the last walk leaves the robot, what each hand still holds and what went into what.
    fn state(&self) -> Vec<String> {
        let mut out: Vec<String> = self.at.iter().map(|p| format!("at({p})")).collect();
        out.extend(
            self.holding
                .iter()
                .filter(|(_, held)| !held.is_empty())
                .map(|(arm, held)| format!("holding({arm}, {held})")),
        );
        out.extend(self.placed.iter().map(|(o, c, r)| format!("{r}({o}, {c})")));
        out.extend(self.arms.iter().map(|(a, p)| format!("arm_at({a}, {p})")));
        out
    }

    /// What holds now that did not in `before`, an earlier [`Self::state`].
    fn since(&self, before: &[String]) -> Vec<String> {
        self.state()
            .into_iter()
            .filter(|p| !before.contains(p))
            .collect()
    }

    /// The walk a step needs first: a `GoToPlace` up to the object or room, known to the world
    /// model, that the step's skill needs the robot near and the plan has not reached yet.
    fn walk_for(&self, step: &Step, catalog: &Catalog, world: &World) -> Option<Step> {
        let skill = catalog.skill(&step.skill)?;
        catalog.skill(GO_TO_TARGET)?;
        skill.requires.iter().find_map(|need| {
            let ("near", args) = predicate(need)? else {
                return None;
            };
            let [x] = args.as_slice() else { return None };
            let target = arg(&step.args, x)?.to_owned();
            if self.near(&target, (step, skill), world) {
                return None;
            }
            // A thing only the detector knows is reached from the place the profile says.
            let place = if world.knows(&target) {
                target
            } else {
                world
                    .places
                    .iter()
                    .find(|p| p.near.contains(&target))?
                    .name
                    .clone()
            };
            Some(Step {
                id: None,
                skill: GO_TO_PLACE.to_owned(),
                args: vec![StepArg {
                    name: "place".to_owned(),
                    value: place,
                }],
                retries: 0,
                timeout_s: None,
                optional: false,
                why: format!("{} needs the robot near it", step.skill),
            })
        })
    }
}

/// `name(a, b)` as `("name", ["a", "b"])`.
pub(crate) fn predicate(text: &str) -> Option<(&str, Vec<&str>)> {
    let (name, rest) = text.trim().split_once('(')?;
    let args = rest.strip_suffix(')')?;
    Some((name.trim(), args.split(',').map(str::trim).collect()))
}

/// A step as the operator sees it, with what it takes to plan it again after an edit.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct PlannedStep {
    /// `s1`, `s2`, ...: the executor's events carry it.
    pub id: String,
    /// The plan's own id for it, which later steps take its outputs by.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// The skill as planned, such as `GoToPlace`.
    pub skill: String,
    /// One line, such as `PickObject(object_id=O17, arm=right)`.
    pub summary: String,
    /// Its arguments, as planned.
    pub args: Vec<StepArg>,
    /// Its timeout.
    pub timeout_s: f64,
    /// Extra attempts after a failure.
    #[serde(skip_serializing_if = "is_zero")]
    pub retries: u8,
    /// A failure here does not fail the mission.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub optional: bool,
    /// The planner added it, as a walk up to what the next step must be near; planned again
    /// after an edit rather than kept.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub added: bool,
    /// How it has gone before, from the ledger; none before its first run.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub track: Option<super::ledger::Track>,
    /// For a walk: the place's name, or the room's or object's id, that its `place` resolved to.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub target: Option<String>,
    /// For a skill an agent taught: `draft` on its first try, else `kept`; empty for the rest.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub learned: String,
    /// The stack NervROS runs it through itself, such as Nav2; empty for the executor's skills.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub native: String,
    /// What its arguments may turn out to be when they are known only as it runs, for the
    /// profile's rules: each object a walk to a label may reach, and what a step it takes an
    /// output from went for.
    #[serde(skip)]
    pub may_take: Vec<StepArg>,
    /// What should hold once it succeeds, from its effects: `at(R3)` after a walk, `holding(right,
    /// O17)` after a pick, `inside(O17, tray_1)` after a place, with `{s1_object_id}` for what is
    /// known only once a step hands it on. Code derives it from the plan, so no model can weaken
    /// it; an end check that fails names the step that should have made it.
    #[serde(skip)]
    pub expect: Vec<String>,
    /// What the hands hold as it begins, by id.
    #[serde(skip)]
    pub carries: Vec<String>,
    /// The mission waits after it for its work to be judged.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub checked: bool,
    /// How well its hand gets to what it handles from where the robot will stand, when the arms
    /// are modelled.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reach: Option<super::reach::HandReach>,
    /// The arguments the planner filled in, which the tree carries though the model left them
    /// out: a `phrase` from an object's label, the one value an argument allows.
    #[serde(skip)]
    pub filled: Vec<StepArg>,
}

impl PlannedStep {
    /// The value of argument `name`, trimmed.
    #[must_use]
    pub fn arg(&self, name: &str) -> Option<&str> {
        arg(&self.args, name)
    }

    /// Argument `name` read as a number.
    #[must_use]
    pub fn number(&self, name: &str) -> Option<f64> {
        self.arg(name)?.parse().ok()
    }

    /// The step as the profile's rules read it: every argument trimmed, and a walk's `place` as
    /// said and as resolved, so a rule on a room's id holds whatever name the model used.
    #[must_use]
    pub fn for_rules(&self) -> serde_json::Value {
        let mut args: Vec<serde_json::Value> = self
            .args
            .iter()
            .chain(&self.filled)
            .map(|a| serde_json::json!({"name": a.name, "value": a.value.trim()}))
            .collect();
        if let Some(target) = &self.target {
            args.push(serde_json::json!({"name": "place", "value": target}));
        }
        args.extend(
            self.may_take
                .iter()
                .map(|a| serde_json::json!({"name": a.name, "value": a.value})),
        );
        serde_json::json!({"skill": self.skill, "args": args})
    }
}

#[expect(
    clippy::trivially_copy_pass_by_ref,
    reason = "serde's skip_serializing_if passes a reference"
)]
fn is_zero(n: &u8) -> bool {
    *n == 0
}

/// A plan that compiled.
#[derive(Debug, Clone, PartialEq)]
pub struct Compiled {
    /// The plan.
    pub plan: Plan,
    /// The tree.
    pub xml: String,
    /// SHA-256 of the XML's bytes, lowercase hex.
    pub sha256: String,
    /// The steps.
    pub steps: Vec<PlannedStep>,
    /// The longest it can take, from the steps' timeouts and retries.
    pub worst_case_s: f64,
    /// The catalog it was checked against.
    pub catalog_version: String,
    /// What should hold at the end, from the steps' effects: a model's own goals once
    /// contradicted its steps, and their failed checks sent it to repeat a mission that worked.
    pub goal: Vec<String>,
    /// The checks' doubts about it, one line each, for the operator who approves it.
    pub concerns: Vec<String>,
    /// What the harness asked the operator about it, each with their answer, which is in it.
    pub answers: Vec<String>,
    /// What the job that runs it has done before: a rule may want one thing before another.
    pub(super) after: Vec<PlannedStep>,
    /// The hours at which a rule of the operator's forbids a step, by the step's id: read as the
    /// mission starts, for steps that begin while it runs.
    pub(super) forbidden: super::rules::Forbidden,
}

/// Something wrong with a plan, for the model to fix.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Problem {
    /// `s1`, or empty for the whole plan.
    pub step: String,
    /// The argument, or empty.
    pub field: String,
    /// What to change.
    pub message: String,
}

impl Problem {
    pub(crate) fn new(step: &str, field: &str, message: impl Into<String>) -> Self {
        Self {
            step: step.to_owned(),
            field: field.to_owned(),
            message: message.into(),
        }
    }
}

/// Who wrote a plan. The model's go back once when they may not match the operator's words, and
/// its failed checks count against its attempts; the operator's own edits only show their
/// concerns. The model moves the base only through `GoToPlace`, so it never makes up a pose; the
/// operator may also send it to a point they picked on the map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Author {
    /// The model, from the operator's words.
    Model,
    /// The operator, in the window.
    Operator,
    /// A job the operator approved once, such as a program the model wrote: held to the model's
    /// rules, but a failed check is the job's to handle, not one of the model's attempts.
    Job,
}

/// The behaviour tree of a mission whose steps are `body`. No Timeout around the whole: the
/// executor's watchdog is the mission's limit, and it does not count a pause, which a Timeout would.
fn tree(body: &str) -> String {
    format!(
        "<root BTCPP_format=\"4\" main_tree_to_execute=\"Mission\">\n  \
         <BehaviorTree ID=\"Mission\">\n    <Sequence name=\"mission\">\n\
         {body}    </Sequence>\n  </BehaviorTree>\n</root>\n",
    )
}

/// Compiles a plan.
///
/// # Errors
///
/// Every problem found, not just the first, so the model fixes them in one go.
pub fn compile(
    plan: &Plan,
    catalog: &Catalog,
    world: &World,
    author: Author,
) -> Result<Compiled, Vec<Problem>> {
    let mut problems = Vec::new();
    if plan.steps.is_empty() {
        problems.push(Problem::new("", "steps", "a plan needs at least one step"));
    }
    if plan.steps.len() > MAX_STEPS {
        problems.push(Problem::new(
            "",
            "steps",
            format!("at most {MAX_STEPS} steps; split the task into several missions"),
        ));
    }
    let mut body = String::new();
    let mut steps = Vec::new();
    let mut worst = 0.0;
    let mut sim = Sim::of(world);
    let mut links = links(plan, &mut problems);
    let mut n = 0;
    for planned in &plan.steps {
        let walk = sim.walk_for(planned, catalog, world);
        for (step, added) in walk.iter().map(|w| (w, true)).chain([(planned, false)]) {
            n += 1;
            let id = format!("s{n}");
            match compile_step(&id, step, catalog, world, author, &links) {
                Ok((node, timeout_s, spot, skill, filled)) => {
                    if let (Some(name), false) = (&planned.id, added) {
                        links.produced.insert(
                            name.clone(),
                            Producer {
                                compiled: id.clone(),
                                skill,
                                step: planned,
                            },
                        );
                    }
                    let target = spot.as_ref().map(|s| s.id.clone());
                    let may_take = may_take(step, spot.as_ref(), world, &steps);
                    let (carries, before) = (sim.in_hand(), sim.state());
                    let chosen = links.chosen(step, spot.as_ref());
                    if let Some(spot) = spot {
                        sim.at = Some(spot.id);
                        (sim.xy, sim.yaw) = (spot.xy, spot.yaw);
                    } else if let Some(skill) = catalog.skill(&step.skill) {
                        problems.append(&mut sim.run(&id, step, skill, world));
                    }
                    let expect = links.expected(&id, sim.since(&before), chosen.as_deref());
                    let checked = skill.checkpoint == Some(true)
                        && expect.iter().any(|p| super::check::judged(p));
                    let attempts = f64::from(step.retries) + 1.0;
                    worst += timeout_s * attempts;
                    body.push_str(&wrap(&node, step, timeout_s, checked.then_some(&id)));
                    steps.push(PlannedStep {
                        id,
                        name: if added { None } else { step.id.clone() },
                        skill: step.skill.clone(),
                        summary: summary(step, &filled) + if added { " (added)" } else { "" },
                        args: step.args.clone(),
                        timeout_s,
                        retries: step.retries,
                        optional: step.optional,
                        added,
                        track: None,
                        target,
                        learned: catalog
                            .skill(&step.skill)
                            .map(|s| s.learned.clone())
                            .unwrap_or_default(),
                        native: skill.native.clone(),
                        checked,
                        reach: None,
                        may_take,
                        expect,
                        carries,
                        filled,
                    });
                }
                Err(mut p) => problems.append(&mut p),
            }
        }
    }
    if !problems.is_empty() {
        return Err(problems);
    }
    let xml = tree(&body);
    let sha256 = format!("{:x}", Sha256::digest(xml.as_bytes()));
    Ok(Compiled {
        plan: plan.clone(),
        xml,
        sha256,
        steps,
        worst_case_s: worst,
        catalog_version: catalog.catalog_version.clone(),
        goal: sim.end_state(),
        concerns: Vec::new(),
        answers: Vec::new(),
        after: Vec::new(),
        forbidden: super::rules::Forbidden::new(),
    })
}

/// What `step`'s arguments may turn out to be as it runs: each object a walk to a label may
/// reach, and for an output taken from an earlier step, what that step went for.
fn may_take(
    step: &Step,
    spot: Option<&Spot>,
    world: &World,
    before: &[PlannedStep],
) -> Vec<StepArg> {
    let mut out: Vec<StepArg> = spot
        .filter(|s| s.xy.is_none())
        .into_iter()
        .flat_map(|s| {
            world
                .objects
                .iter()
                .filter(|o| o.name.eq_ignore_ascii_case(&s.id))
        })
        .map(|o| StepArg {
            name: "place".into(),
            value: o.id.clone(),
        })
        .collect();
    for a in &step.args {
        let Some((from, _)) = reference(&a.value) else {
            continue;
        };
        let Some(by) = before.iter().find(|p| p.name.as_deref() == Some(from)) else {
            continue;
        };
        let went_for = by
            .may_take
            .iter()
            .map(|m| m.value.clone())
            .chain(by.target.clone())
            .chain(arg(&by.args, "phrase").map(str::to_owned));
        out.extend(went_for.map(|value| StepArg {
            name: a.name.clone(),
            value,
        }));
    }
    out
}

/// A step's `SubTree` element, its timeout in seconds, where a `GoToPlace` leaves the robot, and
/// the skill it runs.
/// A step's node, timeout, where it leaves the robot, its skill, and the arguments the planner
/// filled in for it.
type CompiledStep<'c> = (String, f64, Option<Spot>, &'c Skill, Vec<StepArg>);

/// Why `step` may not retry `skill`: one that is not idempotent would repeat what it already did.
fn retry_refusal(id: &str, step: &Step, skill: &Skill) -> Option<Problem> {
    (step.retries > 0 && !skill.idempotent).then(|| {
        Problem::new(
            id,
            "retries",
            format!(
                "{} may not be retried: a retry repeats what it already did, such as going the \
                 whole distance again; leave retries at 0",
                skill.name
            ),
        )
    })
}

/// Where a walk that names its own end leaves the robot: at the last place of a route, or where the
/// lanes were to take it. None when only the walk will tell, as with an object by what it is.
fn walk_end(step: &Step, world: &World) -> Option<Spot> {
    let end = match step.skill.as_str() {
        WALK_ROUTE => arg(&step.args, "places")?
            .split([',', ';'])
            .map(str::trim)
            .rfind(|n| !n.is_empty())?,
        WALK_GRAPH => arg(&step.args, "target")?,
        _ => return None,
    };
    if let Some(p) = crate::places::find(&world.places, end) {
        return Some(Spot {
            id: p.name.clone(),
            xy: Some((p.pose.x, p.pose.y)),
            yaw: Some(p.pose.yaw),
        });
    }
    let is_room = |r: &&Thing| r.id == end || crate::places::same_words(&r.name, end);
    let mut objects = world.objects.iter();
    let thing = world.rooms.iter().find(is_room);
    let thing = thing.or_else(|| objects.find(|o| o.id == end))?;
    Some(Spot {
        id: thing.id.clone(),
        xy: thing.xy,
        yaw: None,
    })
}

/// The step's `SubTree` element, with the outputs later steps take, its timeout in seconds and,
/// for a walk, where it leaves the robot.
fn compile_step<'c>(
    id: &str,
    step: &Step,
    catalog: &'c Catalog,
    world: &World,
    author: Author,
    links: &Links<'_>,
) -> Result<CompiledStep<'c>, Vec<Problem>> {
    let mut problems = Vec::new();
    // The tree is XML read by the executor, and the goal a ROS string: neither takes these.
    for a in step
        .args
        .iter()
        .filter(|a| a.value.chars().any(char::is_control))
    {
        problems.push(Problem::new(
            id,
            &a.name,
            "must be plain text, without control characters",
        ));
    }
    if !problems.is_empty() {
        return Err(problems);
    }
    if step.retries > MAX_RETRIES {
        problems.push(Problem::new(
            id,
            "retries",
            format!("retries is 0 to {MAX_RETRIES}"),
        ));
    }
    let spot;
    let taken = links.taken(step);
    let (skill, mut ports) = if step.skill == GO_TO_PLACE {
        let label_ok = taken.is_some_and(|t| t.contains("target_id"));
        match go_to_place(id, step, catalog, world, label_ok) {
            Ok((skill, ports, to)) => {
                spot = Some(to);
                (skill, ports)
            }
            Err(p) => {
                problems.push(p);
                return Err(problems);
            }
        }
    } else if (step.skill == GO_TO_POSE || step.skill == GO_TO_TARGET) && author != Author::Operator
    {
        problems.push(Problem::new(
            id,
            "skill",
            format!(
                "use {GO_TO_PLACE}(place) to move; it picks {} itself",
                step.skill
            ),
        ));
        return Err(problems);
    } else if let Some(skill) = catalog.skill(&step.skill) {
        spot = walk_end(step, world);
        match ports_for(id, step, skill, world, links) {
            Ok(ports) => (skill, ports),
            Err(mut p) => {
                problems.append(&mut p);
                return Err(problems);
            }
        }
    } else {
        problems.push(Problem::new(
            id,
            "skill",
            format!(
                "`{}` is not a skill of this robot; use one of: {}",
                step.skill,
                catalog.signatures().join(", ")
            ),
        ));
        return Err(problems);
    };
    problems.extend(retry_refusal(id, step, skill));
    let timeout_s = match step.timeout_s {
        // At least a second, unless the skill itself is quicker.
        Some(t) if t.is_finite() && t > 0.0 => {
            t.clamp(skill.max_duration_s.min(1.0), skill.max_duration_s)
        }
        Some(_) => {
            problems.push(Problem::new(id, "timeout_s", "timeout_s must be positive"));
            skill.max_duration_s
        }
        None => lasting(skill, &ports).unwrap_or(skill.max_duration_s),
    };
    // What it finds goes under this step's own key: later steps' arguments name it, and the
    // mission's end tells it.
    for output in &skill.outputs {
        ports.push((output.name.clone(), format!("{{{id}_{}}}", output.name)));
    }
    if !problems.is_empty() {
        return Err(problems);
    }
    let filled = filled_in(step, &ports);
    let mut node = format!(
        "<SubTree ID=\"{}\" name=\"{id}_{}\"",
        xml_attr(&skill.template),
        xml_attr(&step.skill)
    );
    for (name, value) in ports {
        let _ = write!(node, " {name}=\"{}\"", xml_attr(&value));
    }
    node.push_str("/>");
    Ok((node, timeout_s, spot, skill, filled))
}

/// How long a step may take by the argument its skill names for that; none when it names none, or an
/// earlier step hands it on.
fn lasting(skill: &Skill, ports: &[(String, String)]) -> Option<f64> {
    let named = skill.lasts.as_ref()?;
    let (_, value) = ports.iter().find(|(name, _)| name == named)?;
    let seconds: f64 = value.trim().parse().ok()?;
    (seconds.is_finite() && seconds >= 0.0)
        .then(|| (seconds + LASTS_SPARE_S).min(skill.max_duration_s))
}

/// What the tree carries beyond the model's words: a value derived, or the one allowed. A walk's
/// resolved pose is its target, not an argument, and what a step takes or hands on is a key.
fn filled_in(step: &Step, ports: &[(String, String)]) -> Vec<StepArg> {
    if step.skill == GO_TO_PLACE {
        return Vec::new();
    }
    ports
        .iter()
        .filter(|(name, value)| !value.starts_with('{') && arg(&step.args, name).is_none())
        .map(|(name, value)| StepArg {
            name: name.clone(),
            value: value.clone(),
        })
        .collect()
}

/// An argument that takes what an earlier step hands on: that step, the output, and a fit.
fn taken_port(
    id: &str,
    arg: &Arg,
    (from, out): (&str, &str),
    links: &Links<'_>,
) -> Result<String, Problem> {
    let problem = |text: String| Problem::new(id, &arg.name, text);
    let Some(producer) = links.produced.get(from) else {
        return Err(problem(format!(
            "`{{{from}.{out}}}` names no earlier step: give the step that hands it on \
             \"id\": \"{from}\", before this one"
        )));
    };
    let Some(output) = producer.skill.outputs.iter().find(|o| o.name == out) else {
        let names: Vec<&str> = producer
            .skill
            .outputs
            .iter()
            .map(|o| o.name.as_str())
            .collect();
        return Err(problem(format!(
            "{from} ({}) hands on {}, not {out}",
            producer.step.skill,
            if names.is_empty() {
                "nothing".to_owned()
            } else {
                names.join(", ")
            }
        )));
    };
    if producer.step.optional {
        return Err(problem(format!(
            "{from} is optional, so it may hand on nothing: make it required, or take {out} \
             from a step that must succeed"
        )));
    }
    if let Some(why) = mismatch(arg, output) {
        return Err(problem(why));
    }
    Ok(format!("{{{}_{out}}}", producer.compiled))
}

/// Checks a skill's arguments: all given, none unknown, enums respected, ids known, and what
/// earlier steps hand on fitting where it is taken.
fn ports_for(
    id: &str,
    step: &Step,
    skill: &Skill,
    world: &World,
    links: &Links<'_>,
) -> Result<Vec<(String, String)>, Vec<Problem>> {
    let mut problems = Vec::new();
    for a in &step.args {
        if !skill.args.iter().any(|s| s.name == a.name) {
            let names: Vec<&str> = skill.args.iter().map(|s| s.name.as_str()).collect();
            problems.push(Problem::new(
                id,
                &a.name,
                format!(
                    "{} has no argument `{}`; its arguments are: {}",
                    skill.name,
                    a.name,
                    names.join(", ")
                ),
            ));
        }
    }
    let mut ports = Vec::new();
    for arg in &skill.args {
        let derived;
        let only = match arg.choices.as_slice() {
            [only] => Some(only.as_str()),
            _ => None,
        };
        let value = match (self::arg(&step.args, &arg.name), only, &arg.default_from) {
            (Some(given), _, _) => given,
            // One allowed value is the value, whatever a rule would derive.
            (None, Some(only), _) => only,
            (None, None, Some(rule)) => {
                if let Some(v) = derive(rule, step, world, links) {
                    derived = v;
                    derived.as_str()
                } else {
                    problems.push(Problem::new(
                        id,
                        &arg.name,
                        format!(
                            "give `{}`: it could not be filled in from `{rule}`",
                            arg.name
                        ),
                    ));
                    continue;
                }
            }
            (None, None, None) => {
                problems.push(Problem::new(
                    id,
                    &arg.name,
                    format!("{} needs `{}`", skill.name, arg.name),
                ));
                continue;
            }
        };
        if let Some(taken) = reference(value) {
            match taken_port(id, arg, taken, links) {
                Ok(key) => ports.push((arg.name.clone(), key)),
                Err(p) => problems.push(p),
            }
            continue;
        }
        if !arg.choices.is_empty() && !arg.choices.iter().any(|c| c == value) {
            problems.push(Problem::new(
                id,
                &arg.name,
                format!("`{}` must be one of: {}", arg.name, arg.choices.join(", ")),
            ));
        }
        // BehaviorTree.CPP reads `{name}` as a blackboard entry, not text.
        if value.contains(['{', '}']) {
            problems.push(Problem::new(
                id,
                &arg.name,
                format!("`{}` may not contain {{ or }}", arg.name),
            ));
        }
        // Plain words where the argument takes them, as GoToTarget does, are for the world model
        // to search; only an id has to be one it holds.
        let id_shaped = value.len() >= 2
            && value.starts_with(|c: char| c.is_ascii_uppercase())
            && value[1..].chars().all(|c| c.is_ascii_digit());
        let words = arg.format == "phrase" && !id_shaped;
        if arg.is_world_id() && !words && !world.holds(value, &arg.names) {
            let what = match arg.names.as_str() {
                "object" if world.knows(value) => format!("{value} is a room, not an object"),
                "room" if world.knows(value) => format!("{value} is an object, not a room"),
                _ => format!("{value} is not in the world model"),
            };
            problems.push(Problem::new(
                id,
                &arg.name,
                format!("{what}; call find_objects and use an id it returns"),
            ));
        }
        ports.push((arg.name.clone(), value.to_owned()));
    }
    if problems.is_empty() {
        Ok(ports)
    } else {
        Err(problems)
    }
}

/// A navigation macro, its one port, and where it leaves the robot.
type Resolved<'c> = (&'c Skill, Vec<(String, String)>, Spot);

/// `text` in the words the executor takes as a phrase: ASCII letters and digits, spaces, `-`, `_`
/// and `'`, at most [`MAX_PHRASE`] characters. Accents are taken off and anything else is a space:
/// "café mug (blue)" is "cafe mug blue".
fn to_phrase(text: &str) -> String {
    use unicode_normalization::{UnicodeNormalization, char::is_combining_mark};
    let plain: String = text
        .nfd()
        .filter(|c| !is_combining_mark(*c))
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '\'') {
                c
            } else {
                ' '
            }
        })
        .collect();
    let words = plain.split_whitespace().collect::<Vec<_>>().join(" ");
    words
        .chars()
        .take(MAX_PHRASE)
        .collect::<String>()
        .trim_end()
        .to_owned()
}

/// A derived argument's value: `label(x)` is the world model's label of what argument `x` names,
/// or, for something it does not know, such as a detector's `red_block`, that name in words. For
/// what an earlier step hands on, it is the words that step searched by.
fn derive(rule: &str, step: &Step, world: &World, links: &Links<'_>) -> Option<String> {
    let ("label", args) = predicate(rule)? else {
        return None;
    };
    let from = args.first()?;
    let id = arg(&step.args, from)?;
    // Taken from an earlier step: what that step was sent for names it, an id as well as words.
    let id = match reference(id) {
        Some((producer, _)) => {
            let by = &links.produced.get(producer)?.step.args;
            arg(by, "phrase").or_else(|| arg(by, "place"))?
        }
        None => id,
    };
    let label = world
        .objects
        .iter()
        .chain(&world.rooms)
        .find(|t| t.id == id)
        .map(|t| t.name.clone())
        .filter(|n| !n.is_empty());
    // In the executor's plain words: a world model's name may hold more.
    label
        .or_else(|| Some(super::check::words_of(id)))
        .map(|w| to_phrase(&w))
        .filter(|w| !w.is_empty())
}

/// `GoToPlace(place)`: a profile place becomes `GoToPose` at its pose; a room or object id, or a
/// room's name, becomes `GoToTarget`. With `label_ok`, when a later step takes the id it walks
/// to, what several objects are becomes `GoToTarget` too, for the world model's nearest one.
fn go_to_place<'c>(
    id: &str,
    step: &Step,
    catalog: &'c Catalog,
    world: &World,
    label_ok: bool,
) -> Result<Resolved<'c>, Problem> {
    let Some(place) = arg(&step.args, "place") else {
        return Err(Problem::new(id, "place", "GoToPlace needs `place`"));
    };
    // "living room" is canopy's living_room, and "dining table side" the dining_table_side place.
    let same = |a: &str| crate::places::same_words(a, place);
    let named = crate::places::find(&world.places, place);
    if let (Some(p), Some(skill)) = (named, catalog.skill(GO_TO_POSE)) {
        let station = format!("{};{};{}", p.pose.x, p.pose.y, p.pose.yaw);
        let spot = Spot {
            id: p.name.clone(),
            xy: Some((p.pose.x, p.pose.y)),
            yaw: Some(p.pose.yaw),
        };
        return Ok((skill, vec![(port(skill, "station"), station)], spot));
    }
    let rooms: Vec<&Thing> = world
        .rooms
        .iter()
        .filter(|r| r.id == place || same(&r.name))
        .collect();
    // Two rooms can be the same thing, two bedrooms: which one is not for the planner to guess.
    if let [_, _, ..] = rooms.as_slice() {
        let ids: Vec<&str> = rooms.iter().map(|r| r.id.as_str()).collect();
        return Err(Problem::new(
            id,
            "place",
            format!(
                "`{place}` could be {} rooms ({}); use one id, as list_places gives it",
                rooms.len(),
                ids.join(", ")
            ),
        ));
    }
    let mut target = rooms
        .first()
        .copied()
        .or_else(|| world.objects.iter().find(|o| o.id == place));
    // "the sofa": an object by what it is, when only one object is that.
    if target.is_none() {
        let named: Vec<&Thing> = world.objects.iter().filter(|o| same(&o.name)).collect();
        match named.as_slice() {
            [] => {}
            [one] => target = Some(one),
            [_, ..] if label_ok => {
                if let Some(skill) = catalog.skill(GO_TO_TARGET) {
                    let spot = Spot {
                        id: place.to_owned(),
                        xy: None,
                        yaw: None,
                    };
                    return Ok((skill, vec![(port(skill, "target"), place.to_owned())], spot));
                }
            }
            many => {
                let ids: Vec<&str> = many.iter().take(8).map(|o| o.id.as_str()).collect();
                return Err(Problem::new(
                    id,
                    "place",
                    format!(
                        "`{place}` could be {} objects ({}); use one id, as find_objects gives it",
                        many.len(),
                        ids.join(", ")
                    ),
                ));
            }
        }
    }
    if let (Some(t), Some(skill)) = (target, catalog.skill(GO_TO_TARGET)) {
        let spot = Spot {
            id: t.id.clone(),
            xy: t.xy,
            yaw: None,
        };
        return Ok((skill, vec![(port(skill, "target"), t.id.clone())], spot));
    }
    Err(Problem::new(
        id,
        "place",
        format!("`{place}` is not a known place, room or object; call list_places or find_objects"),
    ))
}

/// The navigation macro's single port; the conventional name if the catalog lists none.
fn port(skill: &Skill, conventional: &str) -> String {
    skill
        .args
        .first()
        .map_or_else(|| conventional.to_owned(), |a| a.name.clone())
}

/// A step's element with its limits around it. With `checked`, its id, the mission waits after it
/// for its work to be judged: inside the retries, which a step that did not do its work uses.
fn wrap(node: &str, step: &Step, timeout_s: f64, checked: Option<&str>) -> String {
    let mut inner = format!("<Timeout msec=\"{}\">{node}</Timeout>", msec(timeout_s));
    if let Some(id) = checked {
        inner = format!(
            "<Sequence name=\"checked_{id}\">{inner}<Checkpoint name=\"{CHECKPOINT_NAME}{id}\" \
             step=\"{id}\"/></Sequence>"
        );
    }
    if step.retries > 0 {
        inner = format!(
            "<RetryUntilSuccessful num_attempts=\"{}\">{inner}</RetryUntilSuccessful>",
            step.retries + 1
        );
    }
    if step.optional {
        inner = format!("<ForceSuccess>{inner}</ForceSuccess>");
    }
    format!("      {inner}\n")
}

/// One line for a step, with what the planner `filled` in: the operator approves what runs.
fn summary(step: &Step, filled: &[StepArg]) -> String {
    let args: Vec<String> = step
        .args
        .iter()
        .chain(filled)
        .map(|a| format!("{}={}", a.name, a.value))
        .collect();
    format!("{}({})", step.skill, args.join(", "))
}

#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "timeouts are positive and far below u64::MAX milliseconds"
)]
fn msec(seconds: f64) -> u64 {
    (seconds * 1000.0).ceil() as u64
}

/// Text as an XML attribute value holds it, for every tree NervROS writes.
pub(crate) fn xml_attr(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::catalog::tests::CATALOG;
    use crate::profile::PlacePose;
    use serde_json::json;

    fn thing(id: &str, name: &str, x: f64, y: f64) -> Thing {
        Thing {
            id: id.to_owned(),
            name: name.to_owned(),
            xy: Some((x, y)),
            ..Thing::default()
        }
    }

    fn world() -> World {
        World {
            places: vec![PlaceConfig {
                near: Vec::new(),
                name: "dock".to_owned(),
                aliases: vec!["charging dock".to_owned()],
                frame: "map".to_owned(),
                pose: PlacePose {
                    x: 1.5,
                    y: -2.0,
                    yaw: 0.5,
                },
            }],
            rooms: vec![thing("R2", "kitchen", 5.2, 1.3)],
            objects: vec![
                thing("O17", "red mug", 5.0, 1.0),
                thing("O31", "basket", 5.3, 1.2),
            ],
            robot: Some((0.0, 0.0)),
            ..World::default()
        }
    }

    fn plan(steps: &Value) -> Plan {
        serde_json::from_value(json!({"intent": "fetch the mug", "steps": steps})).unwrap()
    }

    fn catalog() -> Catalog {
        Catalog::parse(CATALOG).unwrap()
    }

    #[test]
    fn a_walk_ends_where_its_route_or_lanes_lead() {
        let place = crate::profile::PlaceConfig {
            name: "dock".into(),
            aliases: vec!["the dock".into()],
            frame: "map".into(),
            pose: crate::profile::PlacePose {
                x: 1.0,
                y: 2.0,
                yaw: 0.0,
            },
            near: Vec::new(),
        };
        let world = World {
            places: vec![place],
            rooms: vec![Thing {
                id: "R8".into(),
                name: "hallway".into(),
                xy: Some((8.0, 0.0)),
                ..Thing::default()
            }],
            objects: vec![thing("O4", "chair", 8.0, 1.0)],
            ..World::default()
        };
        let ends = |skill: &str, arg: &str, value: &str| {
            let step = json!({"skill": skill, "args": [{"name": arg, "value": value}]});
            walk_end(&serde_json::from_value(step).unwrap(), &world).map(|s| (s.id, s.xy))
        };
        let end = |places: &str| ends(WALK_ROUTE, "places", places);
        assert_eq!(
            end("hallway, the dock"),
            Some(("dock".into(), Some((1.0, 2.0))))
        );
        assert_eq!(end("dock; hallway "), Some(("R8".into(), Some((8.0, 0.0)))));
        assert_eq!(end("nowhere"), None);
        let lanes = |target: &str| ends(WALK_GRAPH, "target", target).map(|(id, _)| id);
        assert_eq!(lanes("hallway"), Some("R8".into()));
        assert_eq!(lanes("O4"), Some("O4".into()));
        assert_eq!(lanes("a chair"), None, "which one, only the walk tells");
        assert_eq!(ends(GO_TO_PLACE, "place", "R8"), None);
    }

    #[test]
    fn a_place_on_a_surface_ends_with_the_object_on_it() {
        let mut c: Value = serde_json::from_str(CATALOG).unwrap();
        let skills = c["skills"].as_array_mut().unwrap();
        let mut place_on = skills
            .iter()
            .find(|s| s["name"] == "PlaceInto")
            .unwrap()
            .clone();
        place_on["name"] = json!("PlaceOn");
        place_on["template"] = json!("PlaceOn");
        place_on["args"][0]["name"] = json!("surface_id");
        place_on["requires"] = json!(["near(surface_id)", "holding(arm, X)"]);
        place_on["effects"] = json!(["on(X, surface_id)", "hand_empty(arm)"]);
        skills.push(place_on);
        let catalog = Catalog::parse(&c.to_string()).unwrap();
        let p = plan(&json!([
            {"skill": "GoToPlace", "args": {"place": "Basket"}},
            {"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": "right"}},
            {"skill": "PlaceOn", "args": {"surface_id": "O31", "phrase": "basket", "arm": "right"}}
        ]));
        let compiled = compile(&p, &catalog, &world(), Author::Model).unwrap();
        assert_eq!(compiled.goal, ["on(O17, O31)"]);
    }

    #[test]
    fn an_argument_that_names_objects_takes_no_room() {
        let mut c: Value = serde_json::from_str(CATALOG).unwrap();
        let pick = c["skills"]
            .as_array_mut()
            .unwrap()
            .iter_mut()
            .find(|s| s["name"] == "PickObject")
            .unwrap();
        let arg = pick["args"]
            .as_array_mut()
            .unwrap()
            .iter_mut()
            .find(|a| a["name"] == "object_id")
            .unwrap();
        arg["type"] = json!("world_id");
        arg["names"] = json!("object");
        let catalog = Catalog::parse(&c.to_string()).unwrap();
        let p = plan(&json!([
            {"skill": "PickObject", "args": {"object_id": "R2", "phrase": "kitchen", "arm": "right"}}
        ]));
        let problems = compile(&p, &catalog, &world(), Author::Model).unwrap_err();
        assert!(
            problems
                .iter()
                .any(|p| p.message.starts_with("R2 is a room, not an object")),
            "{problems:?}"
        );
    }

    #[test]
    fn an_object_is_walked_to_by_what_it_is_and_the_end_state_follows_the_steps() {
        let p = plan(&json!([
            {"skill": "GoToPlace", "args": {"place": "Basket"}},
            {"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": "right"}},
            {"skill": "PlaceInto", "args": {"container_id": "O31", "phrase": "basket", "arm": "right"}}
        ]));
        let c = compile(&p, &catalog(), &world(), Author::Model).unwrap();
        assert!(c.xml.contains(r#"target="O31""#), "{}", c.xml);
        // The mug ends in the basket and the hand empty; the pick and place moved the base.
        assert_eq!(c.goal, ["inside(O17, O31)"]);
        let expect: Vec<&[String]> = c.steps.iter().map(|s| s.expect.as_slice()).collect();
        assert_eq!(
            expect,
            [
                &["at(O31)".to_owned()][..],
                &["holding(right, O17)".to_owned()],
                &["at(O31)".to_owned()],
                &["inside(O17, O31)".to_owned()]
            ],
            "what each step should leave, the walk added after the pick moved the base too"
        );
        let mut two = world();
        two.objects.push(thing("O32", "basket", 1.0, 1.0));
        let problems = compile(&p, &catalog(), &two, Author::Model).unwrap_err();
        assert!(
            problems[0]
                .message
                .contains("could be 2 objects (O31, O32)"),
            "{problems:?}"
        );
    }

    #[test]
    fn a_thing_only_the_detector_knows_is_walked_to_from_its_place() {
        let mut w = world();
        for (name, thing, x) in [("table_side", "cup_9", 2.0), ("shelf", "bin_2", 4.0)] {
            w.places.push(PlaceConfig {
                near: vec![thing.to_owned()],
                name: name.to_owned(),
                aliases: Vec::new(),
                frame: "map".to_owned(),
                pose: PlacePose {
                    x,
                    y: 0.0,
                    yaw: 0.0,
                },
            });
        }
        let p = plan(&json!([
            {"skill": "PickObject", "args": {"object_id": "cup_9", "phrase": "cup", "arm": "right"}},
            {"skill": "PlaceInto", "args": {"container_id": "bin_2", "phrase": "bin", "arm": "right"}}
        ]));
        let c = compile(&p, &catalog(), &w, Author::Model).unwrap();
        let summaries: Vec<&str> = c.steps.iter().map(|s| s.summary.as_str()).collect();
        assert_eq!(
            summaries[0], "GoToPlace(place=table_side) (added)",
            "{summaries:?}"
        );
        assert_eq!(
            summaries[2], "GoToPlace(place=shelf) (added)",
            "{summaries:?}"
        );
        assert_eq!(c.goal, ["inside(cup_9, bin_2)"]);
    }

    #[test]
    fn a_skill_that_is_not_idempotent_is_never_retried() {
        let p = plan(&json!([
            {"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": "right"}, "retries": 1}
        ]));
        let problems = compile(&p, &catalog(), &world(), Author::Model).unwrap_err();
        assert!(
            format!("{problems:?}").contains("may not be retried"),
            "{problems:?}"
        );
    }

    #[test]
    fn a_plan_compiles_to_subtree_references() {
        let p = plan(&json!([
            {"skill": "GoToPlace", "args": [{"name": "place", "value": "kitchen"}]},
            {"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": "right"}},
            {"skill": "GoToPlace", "args": {"place": "Charging Dock"}, "optional": true, "timeout_s": 60}
        ]));
        let c = compile(&p, &catalog(), &world(), Author::Model).unwrap();
        assert!(
            c.xml
                .contains(r#"<SubTree ID="GoToTarget" name="s1_GoToPlace" target="R2"/>"#)
        );
        assert!(c.xml.contains(
            r#"<Timeout msec="420000"><SubTree ID="PickObject" name="s2_PickObject" object_id="O17" phrase="red mug" arm="right"/></Timeout>"#
        ));
        assert!(c.xml.contains(
            r#"<ForceSuccess><Timeout msec="60000"><SubTree ID="GoToPose" name="s3_GoToPlace" station="1.5;-2;0.5"/></Timeout></ForceSuccess>"#
        ));
        assert!((c.worst_case_s - (300.0 + 420.0 + 60.0)).abs() < 1e-9);
        // The executor's watchdog is the limit, which a pause does not run down.
        assert!(
            c.xml
                .contains("<BehaviorTree ID=\"Mission\">\n    <Sequence name=\"mission\">")
        );
        assert_eq!(c.sha256, format!("{:x}", Sha256::digest(c.xml.as_bytes())));
        assert_eq!(
            c.steps[1].summary,
            "PickObject(arm=right, object_id=O17, phrase=red mug)"
        );
    }

    /// The test catalog as the executor serves it now: `GoToTarget` takes words too and hands on
    /// what it walked to, and `FindInView` hands on what the detector found.
    fn catalog_with_outputs() -> Catalog {
        Catalog::parse(&outputs_json().to_string()).unwrap()
    }

    /// [`catalog_with_outputs`] as JSON, for a test to change before it is parsed.
    fn outputs_json() -> Value {
        let mut c: Value = serde_json::from_str(CATALOG).unwrap();
        let skills = c["skills"].as_array_mut().unwrap();
        for s in skills.iter_mut() {
            if s["name"] == "GoToTarget" {
                s["args"][0]["type"] = json!("world_id");
                s["args"][0]["format"] = json!("phrase");
                s["outputs"] = json!([{"name": "target_id", "type": "world_id",
                    "description": "what it walked to"}]);
            }
            if s["name"] == "PickObject" {
                s["args"][0]["format"] = json!("id");
                s["args"][1]["default_from"] = json!("label(object_id)");
            }
        }
        skills.push(json!({"name": "FindInView", "description": "Look for something.",
            "args": [{"name": "phrase", "type": "string", "format": "phrase", "description": "words", "enum": []}],
            "outputs": [{"name": "object_id", "type": "string", "format": "id", "description": "the detector's name"}],
            "requires": [], "effects": [], "resources": [], "idempotent": true, "risk": "observe",
            "max_duration_s": 60, "template": "FindInView"}));
        c
    }

    #[test]
    fn a_step_takes_what_an_earlier_step_hands_on() {
        let p = plan(&json!([
            {"id": "look", "skill": "FindInView", "args": {"phrase": "red mug"}},
            {"skill": "PickObject", "args": {"object_id": "{look.object_id}", "arm": "right"}}
        ]));
        let c = compile(&p, &catalog_with_outputs(), &world(), Author::Model).unwrap();
        assert!(
            c.xml.contains(
                r#"<SubTree ID="FindInView" name="s1_FindInView" phrase="red mug" object_id="{s1_object_id}"/>"#
            ),
            "{}",
            c.xml
        );
        // The phrase is the words the look searched by.
        assert!(
            c.xml.contains(
                r#"<SubTree ID="PickObject" name="s2_PickObject" object_id="{s1_object_id}" phrase="red mug" arm="right"/>"#
            ),
            "{}",
            c.xml
        );
        assert_eq!(c.steps[0].name.as_deref(), Some("look"));
        assert_eq!(
            c.steps.len(),
            2,
            "no walk is added up to what is not known yet"
        );
        assert!(
            c.goal.iter().all(|g| !g.contains('{')),
            "nothing found at run time is checked afterwards: {:?}",
            c.goal
        );
    }

    #[test]
    fn a_room_two_rooms_share_the_name_of_is_not_guessed() {
        let walk = plan(&json!([{"skill": "GoToPlace", "args": {"place": "Kitchen"}}]));
        let mut w = world();
        let one = compile(&walk, &catalog(), &w, Author::Model).unwrap();
        assert!(one.xml.contains(r#"target="R2""#), "{}", one.xml);
        w.rooms.push(thing("R7", "kitchen", -3.0, 2.0));
        let two = compile(&walk, &catalog(), &w, Author::Model).unwrap_err();
        assert!(
            two.iter()
                .any(|p| p.message.contains("could be 2 rooms (R2, R7)")),
            "{two:?}"
        );
    }

    #[test]
    fn a_step_hands_on_what_it_finds_with_no_later_step() {
        let p = plan(&json!([{"skill": "FindInView", "args": {"phrase": "red mug"}}]));
        let look = compile(&p, &catalog_with_outputs(), &world(), Author::Model).unwrap();
        assert!(
            look.xml.contains(r#"object_id="{s1_object_id}""#),
            "{}",
            look.xml
        );
    }

    #[test]
    fn a_reference_names_an_earlier_step_and_something_it_hands_on_that_fits() {
        let problem = |steps: Value| {
            let problems = compile(
                &plan(&steps),
                &catalog_with_outputs(),
                &world(),
                Author::Model,
            )
            .unwrap_err();
            problems[0].message.clone()
        };
        let later = problem(json!([
            {"skill": "PickObject", "args": {"object_id": "{look.object_id}", "phrase": "mug", "arm": "right"}},
            {"id": "look", "skill": "FindInView", "args": {"phrase": "red mug"}}
        ]));
        assert!(later.contains("names no earlier step"), "{later}");
        let other = problem(json!([
            {"id": "look", "skill": "FindInView", "args": {"phrase": "red mug"}},
            {"skill": "PickObject", "args": {"object_id": "{look.target_id}", "phrase": "mug", "arm": "right"}}
        ]));
        assert!(
            other.contains("look (FindInView) hands on object_id, not target_id"),
            "{other}"
        );
        let arm = problem(json!([
            {"id": "look", "skill": "FindInView", "args": {"phrase": "red mug"}},
            {"skill": "PickObject", "args": {"object_id": "O17", "phrase": "mug", "arm": "{look.object_id}"}}
        ]));
        assert!(arm.contains("`arm` takes only left, right"), "{arm}");
        let twice = problem(json!([
            {"id": "look", "skill": "FindInView", "args": {"phrase": "red mug"}},
            {"id": "look", "skill": "FindInView", "args": {"phrase": "basket"}}
        ]));
        assert!(twice.contains("two steps have the id `look`"), "{twice}");
        let optional = problem(json!([
            {"id": "look", "skill": "FindInView", "args": {"phrase": "red mug"}, "optional": true},
            {"skill": "PickObject", "args": {"object_id": "{look.object_id}", "arm": "right"}}
        ]));
        assert!(optional.contains("look is optional"), "{optional}");
    }

    #[test]
    fn a_walk_by_id_names_what_a_later_step_takes_from_it() {
        let p = plan(&json!([
            {"id": "walk", "skill": "GoToPlace", "args": {"place": "O17"}},
            {"skill": "PickObject", "args": {"object_id": "{walk.target_id}", "arm": "right"}}
        ]));
        let c = compile(&p, &catalog_with_outputs(), &world(), Author::Model).unwrap();
        assert!(
            c.xml
                .contains(r#"object_id="{s1_target_id}" phrase="red mug""#),
            "{}",
            c.xml
        );
    }

    #[test]
    fn the_mission_waits_after_each_step_whose_work_can_be_judged() {
        let mut c = outputs_json();
        for skill in c["skills"].as_array_mut().unwrap() {
            skill["checkpoint"] = json!(true);
        }
        let catalog = Catalog::parse(&c.to_string()).unwrap();
        let plan = plan(&json!([
            {"id": "look", "skill": "FindInView", "args": {"phrase": "red mug"}},
            {"skill": "PickObject", "optional": true,
             "args": {"object_id": "{look.object_id}", "phrase": "red mug", "arm": "right"}},
        ]));
        let c = compile(&plan, &catalog, &world(), Author::Model).unwrap();
        // A look leaves nothing behind to judge; the pick is judged by what the look finds.
        assert!(!c.steps[0].checked && c.steps[1].checked, "{:?}", c.steps);
        assert_eq!(c.steps[1].expect, ["holding(right, {s1_object_id})"]);
        assert!(
            c.goal.is_empty(),
            "nothing can be named beforehand: {:?}",
            c.goal
        );
        let (before, after) = (
            r#"<ForceSuccess><Sequence name="checked_s2"><Timeout msec="420000"><SubTree ID="PickObject""#,
            r#"</Timeout><Checkpoint name="check_s2" step="s2"/></Sequence></ForceSuccess>"#,
        );
        assert!(c.xml.contains(before) && c.xml.contains(after), "{}", c.xml);
    }

    #[test]
    fn a_narrowed_argument_takes_a_name_found_on_the_robot_but_not_a_world_id() {
        let mut c = outputs_json();
        for s in c["skills"].as_array_mut().unwrap() {
            if s["name"] == "PickObject" {
                s["args"][0]["enum"] = json!(["mug_4"]);
                s["args"][0]["narrowed"] = json!(true);
            }
        }
        let narrowed = Catalog::parse(&c.to_string()).unwrap();
        let found = plan(&json!([
            {"id": "look", "skill": "FindInView", "args": {"phrase": "mug"}},
            {"skill": "PickObject", "args": {"object_id": "{look.object_id}", "arm": "right"}}
        ]));
        assert!(compile(&found, &narrowed, &world(), Author::Model).is_ok());
        let walked = plan(&json!([
            {"id": "walk", "skill": "GoToPlace", "args": {"place": "O17"}},
            {"skill": "PickObject", "args": {"object_id": "{walk.target_id}", "arm": "right"}}
        ]));
        let problems = compile(&walked, &narrowed, &world(), Author::Model).unwrap_err();
        assert!(
            problems[0].message.contains("takes only mug_4"),
            "{problems:?}"
        );
    }

    #[test]
    fn a_walk_to_what_several_objects_are_takes_the_nearest_when_a_later_step_uses_which() {
        let mut w = world();
        w.objects.push(thing("O18", "red mug", 1.0, 1.0));
        let p = plan(&json!([
            {"id": "walk", "skill": "GoToPlace", "args": {"place": "red mug"}},
            {"skill": "PickObject", "args": {"object_id": "{walk.target_id}", "arm": "right"}}
        ]));
        let c = compile(&p, &catalog_with_outputs(), &w, Author::Model).unwrap();
        assert!(
            c.xml.contains(
                r#"<SubTree ID="GoToTarget" name="s1_GoToPlace" target="red mug" target_id="{s1_target_id}"/>"#
            ),
            "{}",
            c.xml
        );
        assert!(
            c.xml
                .contains(r#"object_id="{s1_target_id}" phrase="red mug" arm="right""#),
            "{}",
            c.xml
        );
        // The profile's rules see each mug the walk may reach, there and where it is taken.
        for step in &c.steps {
            let rules = step.for_rules().to_string();
            assert!(rules.contains("O17") && rules.contains("O18"), "{rules}");
        }
        // With nothing taking which one, the plan has to say.
        let alone = plan(&json!([{"skill": "GoToPlace", "args": {"place": "red mug"}}]));
        assert!(compile(&alone, &catalog_with_outputs(), &w, Author::Model).is_err());
        // One red mug: walked to by its id, which it still hands on.
        let one = compile(&p, &catalog_with_outputs(), &world(), Author::Model).unwrap();
        assert!(
            one.xml
                .contains(r#"target="O17" target_id="{s1_target_id}""#),
            "{}",
            one.xml
        );
    }

    #[test]
    fn a_control_character_in_an_argument_is_a_problem() {
        let p = plan(&json!([{"skill": "PickObject",
            "args": {"object_id": "O17", "phrase": "red\u{0}mug", "arm": "right"}}]));
        let problems = compile(&p, &catalog(), &world(), Author::Model).unwrap_err();
        assert_eq!(
            (problems[0].step.as_str(), problems[0].field.as_str()),
            ("s2", "phrase")
        );
    }

    #[test]
    fn only_the_operator_sends_the_robot_to_a_pose_of_their_own() {
        let to_pose = plan(
            &json!([{"skill": "GoToPose", "args": [{"name": "station", "value": "2.00;1.00;0.500"}]}]),
        );
        let refused = compile(&to_pose, &catalog(), &world(), Author::Model).unwrap_err();
        assert!(refused[0].message.contains("use GoToPlace"), "{refused:?}");
        let c = compile(&to_pose, &catalog(), &world(), Author::Operator).unwrap();
        assert!(c.xml.contains(r#"station="2.00;1.00;0.500""#), "{}", c.xml);
        let to_room =
            plan(&json!([{"skill": "GoToPlace", "args": [{"name": "place", "value": "R2"}]}]));
        assert!(compile(&to_room, &catalog(), &world(), Author::Operator).is_ok());
    }

    #[test]
    fn every_problem_is_reported_at_once() {
        let p = plan(&json!([
            {"skill": "PickObject", "args": {"object_id": "O99", "arm": "middle", "grip": "firm"}},
            {"skill": "GoToPose", "args": {"station": "1;2;3"}},
            {"skill": "Fly"},
            {"skill": "GoToPlace", "args": {"place": "moon"}},
            {"skill": "TuckForTravel", "retries": 5}
        ]));
        let problems = compile(&p, &catalog(), &world(), Author::Model).unwrap_err();
        let has =
            |step: &str, field: &str| problems.iter().any(|q| q.step == step && q.field == field);
        assert!(has("s1", "grip") && has("s1", "phrase") && has("s1", "arm"));
        assert!(
            has("s2", "skill") && has("s3", "skill") && has("s4", "place") && has("s5", "retries")
        );
        assert!(problems.iter().any(|q| q.message.contains("find_objects")));
    }

    #[test]
    fn a_walk_is_added_before_a_skill_that_needs_the_robot_near() {
        let pick = json!({"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": "right"}});
        let c = compile(&plan(&json!([pick])), &catalog(), &world(), Author::Model).unwrap();
        let summaries: Vec<&str> = c.steps.iter().map(|s| s.summary.as_str()).collect();
        assert_eq!(
            summaries,
            [
                "GoToPlace(place=O17) (added)",
                "PickObject(arm=right, object_id=O17, phrase=red mug)"
            ]
        );
        assert!(
            c.xml
                .contains(r#"<SubTree ID="GoToTarget" name="s1_GoToPlace" target="O17"/>"#)
        );
        assert!(c.xml.contains(r#"name="s2_PickObject""#));
        let walked = plan(&json!([{"skill": "GoToPlace", "args": {"place": "O17"}}, pick]));
        assert_eq!(
            compile(&walked, &catalog(), &world(), Author::Model)
                .unwrap()
                .steps
                .len(),
            2
        );
        let mut close = world();
        close.robot = Some((5.2, 1.1));
        assert_eq!(
            compile(&plan(&json!([pick])), &catalog(), &close, Author::Model)
                .unwrap()
                .steps
                .len(),
            1
        );
        // An object the world model does not know, such as a detector's name for it, cannot be
        // judged or walked to: the plan stands as written and the executor checks it.
        let unknown = json!({"skill": "PickObject", "args": {"object_id": "red_block", "phrase": "red block", "arm": "right"}});
        let c = compile(
            &plan(&json!([unknown])),
            &catalog(),
            &world(),
            Author::Model,
        )
        .unwrap();
        assert_eq!(c.steps.len(), 1);
    }

    #[test]
    fn a_place_needs_the_hand_that_holds_the_object() {
        let steps = |place_arm: &str| {
            plan(&json!([
                {"skill": "GoToPlace", "args": {"place": "O17"}},
                {"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": "right"}},
                {"skill": "PlaceInto", "args": {"container_id": "O31", "phrase": "basket", "arm": place_arm}},
                {"skill": "PlaceInto", "args": {"container_id": "O31", "phrase": "basket", "arm": "right"}}
            ]))
        };
        let wrong = compile(&steps("left"), &catalog(), &world(), Author::Model).unwrap_err();
        assert!(
            wrong
                .iter()
                .any(|p| p.step == "s4" && p.message.contains("left hand to hold something")),
            "{wrong:?}"
        );
        // After the first place the right hand is empty, so placing again fails too.
        let twice = compile(&steps("right"), &catalog(), &world(), Author::Model).unwrap_err();
        assert_eq!(twice.len(), 1, "{twice:?}");
        assert_eq!(twice[0].step, "s6", "a walk is added before each place");
        let mut held = world();
        held.robot = Some((5.0, 1.0));
        held.holding.insert("left".to_owned(), "O17".to_owned());
        let place = plan(
            &json!([{"skill": "PlaceInto", "args": {"container_id": "O31", "phrase": "basket", "arm": "left"}}]),
        );
        assert!(
            compile(&place, &catalog(), &held, Author::Model).is_ok(),
            "a hand may hold something from before"
        );
    }

    #[test]
    fn after_a_skill_that_moves_the_base_the_next_one_walks_again() {
        let p = plan(&json!([
            {"skill": "GoToPlace", "args": {"place": "O17"}},
            {"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": "right"}},
            {"skill": "PlaceInto", "args": {"container_id": "O31", "phrase": "basket", "arm": "right"}}
        ]));
        let c = compile(&p, &catalog(), &world(), Author::Model).unwrap();
        let summaries: Vec<&str> = c.steps.iter().map(|s| s.summary.as_str()).collect();
        assert_eq!(
            summaries[2], "GoToPlace(place=O31) (added)",
            "{summaries:?}"
        );
        // Folding the arms does not take the base, so the robot stays where it was.
        let tuck = plan(&json!([
            {"skill": "GoToPlace", "args": {"place": "O17"}},
            {"skill": "TuckForTravel"},
            {"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": "right"}}
        ]));
        assert_eq!(
            compile(&tuck, &catalog(), &world(), Author::Model)
                .unwrap()
                .steps
                .len(),
            3
        );
        // Nor does one that holds the base to stand still.
        let mut c: Value = serde_json::from_str(CATALOG).unwrap();
        c["skills"].as_array_mut().unwrap().push(json!({
            "name": "Wait", "template": "Wait", "resources": ["base"], "effects": ["still()"],
            "max_duration_s": 600, "args": [{"name": "seconds", "type": "string"}]}));
        let wait = plan(&json!([
            {"skill": "GoToPlace", "args": {"place": "O17"}},
            {"skill": "Wait", "args": {"seconds": "5"}},
            {"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": "right"}}
        ]));
        let catalog = Catalog::parse(&c.to_string()).unwrap();
        assert_eq!(
            compile(&wait, &catalog, &world(), Author::Model)
                .unwrap()
                .steps
                .len(),
            3
        );
    }

    #[test]
    fn a_step_that_says_how_long_it_takes_has_that_long_and_a_little_more() {
        let mut c: Value = serde_json::from_str(CATALOG).unwrap();
        c["skills"].as_array_mut().unwrap().push(json!({
            "name": "Wait", "template": "Wait", "resources": ["base"], "lasts": "seconds",
            "max_duration_s": 600, "args": [{"name": "seconds", "type": "string"}]}));
        let catalog = Catalog::parse(&c.to_string()).unwrap();
        let limit = |step: Value| {
            let c = compile(&plan(&json!([step])), &catalog, &world(), Author::Model).unwrap();
            assert!((c.worst_case_s - c.steps[0].timeout_s).abs() < 1e-9);
            c.steps[0].timeout_s
        };
        let wait = |seconds: &str| json!({"skill": "Wait", "args": {"seconds": seconds}});
        assert!((limit(wait("10")) - 40.0).abs() < 1e-9);
        assert!((limit(wait("590")) - 600.0).abs() < 1e-9);
        assert!((limit(wait("a while")) - 600.0).abs() < 1e-9);
        let mut short = wait("10");
        short["timeout_s"] = json!(12);
        assert!((limit(short) - 12.0).abs() < 1e-9);
    }

    #[test]
    fn a_pick_needs_an_empty_hand() {
        let mut full = world();
        full.robot = Some((5.0, 1.0));
        full.holding.insert("left".to_owned(), "O31".to_owned());
        let pick = |arm: &str| {
            plan(
                &json!([{"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": arm}}]),
            )
        };
        let problems = compile(&pick("left"), &catalog(), &full, Author::Model).unwrap_err();
        assert!(
            problems[0]
                .message
                .contains("left hand empty, but it holds O31"),
            "{problems:?}"
        );
        assert!(compile(&pick("right"), &catalog(), &full, Author::Model).is_ok());
    }

    #[test]
    fn an_object_in_hand_is_not_picked_up_again() {
        let mut held = world();
        held.robot = Some((5.0, 1.0));
        held.holding.insert("right".to_owned(), "O17".to_owned());
        let p = plan(
            &json!([{"skill": "PickObject", "args": {"object_id": "O17", "phrase": "red mug", "arm": "left"}}]),
        );
        let problems = compile(&p, &catalog(), &held, Author::Model).unwrap_err();
        assert!(
            problems[0].message.contains("already in the right hand"),
            "{problems:?}"
        );
    }

    #[test]
    fn a_derived_argument_comes_from_the_world_model() {
        let mut c = catalog();
        let pick = c
            .skills
            .iter_mut()
            .find(|s| s.name == "PickObject")
            .unwrap();
        pick.args
            .iter_mut()
            .find(|a| a.name == "phrase")
            .unwrap()
            .default_from = Some("label(object_id)".to_owned());
        assert!(c.describe().contains("PickObject(object_id, arm)"));
        let p = plan(&json!([
            {"skill": "GoToPlace", "args": {"place": "O17"}},
            {"skill": "PickObject", "args": {"object_id": "O17", "arm": "right"}}
        ]));
        let compiled = compile(&p, &c, &world(), Author::Model).unwrap();
        assert!(
            compiled
                .xml
                .contains(r#"object_id="O17" phrase="red mug" arm="right""#),
            "{}",
            compiled.xml
        );
        let pick = &compiled.steps[1];
        assert_eq!(
            pick.summary, "PickObject(arm=right, object_id=O17, phrase=red mug)",
            "the operator approves what the tree carries"
        );
        assert!(
            pick.for_rules()["args"]
                .as_array()
                .unwrap()
                .contains(&json!({"name": "phrase", "value": "red mug"})),
            "a rule on the phrase sees it"
        );
    }

    #[test]
    fn text_is_escaped() {
        let mut p = plan(
            &json!([{"skill": "PickObject", "args": {"object_id": "O17", "phrase": "\"mug\" & <cup>", "arm": "left"}}]),
        );
        p.intent = "a <b> & \"c\"".to_owned();
        let mut near = world();
        near.robot = Some((5.0, 1.0));
        let c = compile(&p, &catalog(), &near, Author::Model).unwrap();
        assert!(
            c.xml
                .contains("phrase=\"&quot;mug&quot; &amp; &lt;cup&gt;\"")
        );
        // Node names must be identifiers, so the intent stays out of the tree.
        assert!(c.xml.contains("<Sequence name=\"mission\">"));
        assert!(!c.xml.contains("&lt;b&gt;"));
    }

    #[test]
    fn a_name_the_world_model_does_not_know_gives_its_own_words() {
        let mut c = catalog();
        let pick = c
            .skills
            .iter_mut()
            .find(|s| s.name == "PickObject")
            .unwrap();
        pick.args
            .iter_mut()
            .find(|a| a.name == "phrase")
            .unwrap()
            .default_from = Some("label(object_id)".to_owned());
        // Which of several it is says nothing of what it looks like.
        for id in ["red_block", "red_block_2"] {
            let p =
                plan(&json!([{"skill": "PickObject", "args": {"object_id": id, "arm": "left"}}]));
            let compiled = compile(&p, &c, &world(), Author::Model).unwrap();
            assert!(
                compiled
                    .xml
                    .contains(&format!(r#"object_id="{id}" phrase="red block""#)),
                "{}",
                compiled.xml
            );
        }
    }

    #[test]
    fn a_derived_phrase_is_plain_words() {
        assert_eq!(to_phrase("café mug (blue)"), "cafe mug blue");
        assert_eq!(to_phrase("Tom's cup, large"), "Tom's cup large");
        assert_eq!(to_phrase("(:)"), "");
        assert_eq!(to_phrase(&"word ".repeat(40)).chars().count(), 79);
    }

    #[test]
    fn the_one_allowed_value_wins_over_a_derived_one() {
        let mut c = catalog();
        let pick = c
            .skills
            .iter_mut()
            .find(|s| s.name == "PickObject")
            .unwrap();
        let phrase = pick.args.iter_mut().find(|a| a.name == "phrase").unwrap();
        phrase.default_from = Some("label(object_id)".to_owned());
        phrase.choices = vec!["red mug".to_owned()];
        let p =
            plan(&json!([{"skill": "PickObject", "args": {"object_id": "mug_4", "arm": "left"}}]));
        let compiled = compile(&p, &c, &world(), Author::Model).unwrap();
        assert!(
            compiled
                .xml
                .contains(r#"object_id="mug_4" phrase="red mug""#),
            "{}",
            compiled.xml
        );
    }

    #[test]
    fn braces_are_refused() {
        let p = plan(
            &json!([{"skill": "PickObject", "args": {"object_id": "O17", "phrase": "{secret}", "arm": "left"}}]),
        );
        let mut near = world();
        near.robot = Some((5.0, 1.0));
        let problems = compile(&p, &catalog(), &near, Author::Model).unwrap_err();
        assert!(
            problems[0].message.contains("may not contain { or }"),
            "{problems:?}"
        );
    }
}
