//! Whether a hand gets to what a step handles, from where the robot will stand: judged before
//! anyone approves the plan, and again once the robot is there.
//!
//! A long task fails most often because the robot stopped a hand's breadth too far away, behind a
//! deep table, or with its back to the thing. The arm's own model says which places a hand gets to
//! (`crate::integrations::moveit`); the world model where the thing is, and how far in from the edge
//! of what it stands on; the catalog how much nearer a skill brings the base itself.

use std::sync::Arc;
use std::sync::atomic::Ordering;

use nervros_ros::Transform;
use serde::Serialize;
use serde_json::{Value, json};

use super::catalog::{Approach, Catalog, Skill};
use super::check::{self, Observed};
use super::plan::{Compiled, PlannedStep, StepArg, World, predicate};
use super::sanity::Concern;
use super::stance::{self, Stance};
use super::{Missions, Reached};
use crate::text;

/// How well a hand, by its name, gets to a point of the robot's base frame, m, the robot standing
/// as it does now; none for a hand nothing models.
pub type ReachFn = Arc<dyn Fn(&str, [f64; 3]) -> Option<Reached> + Send + Sync>;

/// A thing wider than this both ways is taken hold of, or put on, at the edge nearest to the robot.
const WIDE_M: f64 = 0.4;
/// How far in from that edge.
const IN_FROM_EDGE_M: f64 = 0.08;
/// A thing taller than this is gripped near its top, this far under it, else round its middle.
const TALL_M: f64 = 0.2;
/// How finely the stances a skill may take are tried, and how far to a side of the base.
const TRY_EVERY_M: f64 = 0.05;
const ASIDE_M: f64 = 0.75;

/// How well a step's hand gets to what it handles.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct HandReach {
    /// How well.
    pub how: Reached,
    /// For the card: "the right hand gets to mug O17 from there".
    pub said: String,
}

/// What reaches are judged by.
#[derive(Clone)]
pub struct Reach {
    hands: ReachFn,
    /// The argument that names a skill's hand.
    arm: Option<String>,
    things: Vec<Thing>,
    /// How high the base frame is on the map, m.
    base_z: f64,
}

impl std::fmt::Debug for Reach {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Reach")
            .field("things", &self.things.len())
            .finish_non_exhaustive()
    }
}

/// An upright box on the map.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Upright {
    at: [f64; 3],
    yaw: f64,
    size: [f64; 3],
}

/// An object as far as reaching for it goes.
#[derive(Debug, Clone, PartialEq)]
struct Thing {
    id: String,
    /// "mug O17".
    what: String,
    space: Upright,
    /// What it stands on: "the dining table".
    support: Option<(String, Upright)>,
    /// No camera has seen it where the world model has it.
    guessed: bool,
}

impl Upright {
    fn of(object: &Value) -> Option<Self> {
        let pose = Transform::from_pose(&object["pose"])?;
        let side = |k: &str| object["size"][k].as_f64().unwrap_or(0.0).max(0.0);
        Some(Self {
            at: pose.translation,
            yaw: pose.yaw(),
            size: [side("x"), side("y"), side("z")],
        })
    }

    /// `(x, y)` along the box's own sides, from its centre.
    fn inside(&self, (x, y): (f64, f64)) -> (f64, f64) {
        turned((x - self.at[0], y - self.at[1]), -self.yaw)
    }

    /// The point of its footprint nearest to `(x, y)`, `in_m` in from its edge.
    fn nearest(&self, from: (f64, f64), in_m: f64) -> (f64, f64) {
        let (u, v) = self.inside(from);
        let hold = |c: f64, side: f64| {
            let most = (side / 2.0 - in_m).max(0.0);
            c.clamp(-most, most)
        };
        let (x, y) = turned((hold(u, self.size[0]), hold(v, self.size[1])), self.yaw);
        (self.at[0] + x, self.at[1] + y)
    }

    /// How far `from`, inside it, is from its edge along `heading`; 0 outside.
    fn edge_from(&self, from: (f64, f64), heading: f64) -> f64 {
        let (u, v) = self.inside(from);
        let (du, dv) = turned((heading.cos(), heading.sin()), -self.yaw);
        let along = |c: f64, d: f64, side: f64| {
            if d.abs() < 1e-9 {
                f64::INFINITY
            } else {
                (side / 2.0 * d.signum() - c) / d
            }
        };
        let far = along(u, du, self.size[0]).min(along(v, dv, self.size[1]));
        if far.is_finite() { far.max(0.0) } else { 0.0 }
    }
}

/// How far from a thing a place may lie and still be at it, m.
const AT_M: f64 = 0.8;

/// The thing of the world model's `objects` that the point `at` of the map is at: the nearest to it,
/// and of those that hold it the largest, as the table rather than the mug on it.
pub(crate) fn thing_at(objects: &Value, at: (f64, f64)) -> Option<&Value> {
    let gone = |o: &Value| o["state"].as_u64() == Some(2) || !text(o, "held_by").is_empty();
    objects["objects"]
        .as_array()?
        .iter()
        .filter(|o| !gone(o))
        .filter_map(|o| {
            let space = Upright::of(o)?;
            let (x, y) = space.nearest(at, 0.0);
            let off = (at.0 - x).hypot(at.1 - y);
            (off <= AT_M).then_some((off, space.size[0] * space.size[1], o))
        })
        .min_by(|(off, area, _), (other, its, _)| off.total_cmp(other).then(its.total_cmp(area)))
        .map(|(.., o)| o)
}

fn turned((x, y): (f64, f64), by: f64) -> (f64, f64) {
    let (s, c) = by.sin_cos();
    (c * x - s * y, s * x + c * y)
}

impl Reach {
    /// Judges by `hands` where the things of `seen` are, the base frame `base_z` m up on the map.
    pub(super) fn new(hands: ReachFn, arm: Option<String>, seen: &Observed, base_z: f64) -> Self {
        let objects = seen.objects["objects"].as_array();
        let things = objects.into_iter().flatten().filter_map(|o| {
            let id = text(o, "id");
            let support = check::object(&seen.objects, text(o, "support_id"));
            Some(Thing {
                id: id.to_owned(),
                what: format!("{} {id}", text(o, "label")).trim().to_owned(),
                space: Upright::of(o)?,
                support: support
                    .and_then(|s| Some((format!("the {}", text(s, "label")), Upright::of(s)?))),
                guessed: check::placed_unseen(o),
            })
        });
        Self {
            things: things.collect(),
            arm,
            hands,
            base_z,
        }
    }

    /// The argument that names a skill's hand.
    pub(super) fn arm(&self) -> Option<&str> {
        self.arm.as_deref()
    }

    /// How well `hand` gets to thing `id` for `skill` from `stance`, and what is in the way of it;
    /// none when nothing tells.
    fn judge(
        &self,
        hand: &str,
        id: &str,
        skill: &Skill,
        stance: Stance,
    ) -> Option<(Reached, String)> {
        let thing = self.things.iter().find(|t| t.id == id)?;
        let (x, y, yaw) = stance;
        let Upright { at, size, .. } = thing.space;
        let wide = size[0].min(size[1]) > WIDE_M;
        let (tx, ty) = if wide {
            thing.space.nearest((x, y), IN_FROM_EDGE_M)
        } else {
            (at[0], at[1])
        };
        let top = at[2] + size[2] / 2.0;
        let z = if wide {
            top
        } else if size[2] > TALL_M {
            top - TALL_M / 2.0
        } else {
            at[2]
        };
        let z = z - self.base_z;
        // Stopped facing it, when nothing says otherwise.
        let yaw = yaw.unwrap_or_else(|| (ty - y).atan2(tx - x));
        let (ahead, aside) = turned((tx - x, ty - y), -yaw);
        let Some(approach) = &skill.approach else {
            let how = (self.hands)(hand, [ahead, aside, z])?;
            let far = ahead.hypot(aside);
            return Some((how, format!("it is {far:.1} m from it there")));
        };
        let bearing = aside.atan2(ahead).to_degrees();
        if bearing.abs() > approach.ahead_deg {
            let side = match bearing {
                b if b.abs() > 135.0 => "behind it",
                b if b > 0.0 => "to its left",
                _ => "to its right",
            };
            return Some((Reached::Not, format!("it has it {side} there, not ahead")));
        }
        let (in_m, from_edge) = match &thing.support {
            _ if wide => (IN_FROM_EDGE_M, String::new()),
            Some((support, space)) => {
                let in_m = space.edge_from((tx, ty), yaw + std::f64::consts::PI);
                (
                    in_m,
                    format!("it stands {in_m:.2} m in from the edge of {support} on that side"),
                )
            }
            None => (0.0, String::new()),
        };
        let how = self.nearer(hand, [ahead, aside, z], approach, in_m)?;
        let why = if from_edge.is_empty() || in_m < IN_FROM_EDGE_M {
            format!("it is {:.1} m from it there", ahead.hypot(aside))
        } else {
            from_edge
        };
        Some((how, why))
    }

    /// The best `hand` gets to a point of the base frame once the skill has brought the base up to
    /// it, no nearer than the edge it stands `in_m` in from allows.
    fn nearer(&self, hand: &str, at: [f64; 3], approach: &Approach, in_m: f64) -> Option<Reached> {
        let mut best = None;
        let steps = |from: f64, to: f64| {
            std::iter::successors(Some(from), |v| Some(v + TRY_EVERY_M))
                .take_while(move |v| *v <= to)
        };
        for ahead in steps(approach.edge_m + in_m, approach.to_m) {
            for aside in steps(-ASIDE_M, ASIDE_M) {
                if (at[0] - ahead).hypot(at[1] - aside) > approach.m {
                    continue;
                }
                match (self.hands)(hand, [ahead, aside, at[2]])? {
                    Reached::Well => return Some(Reached::Well),
                    Reached::Barely => best = Some(Reached::Barely),
                    Reached::Not => {}
                }
            }
        }
        Some(best.unwrap_or(Reached::Not))
    }

    /// Whether `hand` gets to thing `id` for `skill` from `stance`; none when nothing tells.
    pub(super) fn gets(&self, hand: &str, id: &str, skill: &Skill, stance: Stance) -> Option<bool> {
        self.judge(hand, id, skill, stance)
            .map(|(how, _)| how != Reached::Not)
    }
}

/// A hand that does not get to its thing: why and what would help, for the model and the operator,
/// and the hand that does, if one does.
struct OutOfReach {
    why: String,
    other: Option<String>,
}

/// The hand a step uses, by the argument `arm` that names it, and the thing it must be near to use
/// it on.
pub(super) fn handled<'s>(
    args: &'s [StepArg],
    skill: &Skill,
    arm: Option<&str>,
) -> Option<(&'s str, &'s str)> {
    let hand = super::plan::arg(args, arm?)?;
    let near = skill.requires.iter().find_map(|need| {
        let ("near", names) = predicate(need)? else {
            return None;
        };
        names.first().copied()
    })?;
    Some((hand, super::plan::arg(args, near)?))
}

/// The step of `steps` that uses a hand from where walk `walk` ends; none when it is no walk, or
/// the robot moves on first, a turn or a straight walk included.
pub(super) fn used_from<'s>(
    steps: &'s [PlannedStep],
    walk: &str,
    catalog: &Catalog,
) -> Option<&'s PlannedStep> {
    let at = steps
        .iter()
        .position(|s| s.id == walk && stance::goes_somewhere(s))?;
    let moves = |s: &PlannedStep| {
        let skill = catalog.skill(&s.skill);
        stance::goes_somewhere(s) || skill.is_some_and(|k| k.resources.iter().any(|r| r == "base"))
    };
    steps[at + 1..]
        .iter()
        .find(|s| s.reach.is_some() || moves(s))
        .filter(|s| s.reach.is_some())
}

impl Missions {
    /// What reaches are judged by now; none for a robot whose arms nothing models, and none when an
    /// eval does without them.
    pub(super) async fn reach(&self, seen: &Observed) -> Option<Reach> {
        if self.unreached.load(Ordering::Relaxed) {
            return None;
        }
        let arm = self.config.checks.arm.clone()?;
        let hands = self.arms.get()?.reach().await?;
        let (map, base) = (&self.profile.ros.map_frame, &self.profile.ros.base_frame);
        let base = self.robot.transform(map, base);
        Some(Reach::new(
            hands,
            Some(arm),
            seen,
            base.map_or(0.0, |t| t.translation[2]),
        ))
    }

    /// Notes on each step of `compiled` that uses a hand how well it gets to its thing from where
    /// the plan leaves the robot then, and gives the concerns about those it does not get to.
    pub(super) async fn judge_reach(
        &self,
        compiled: &mut Compiled,
        catalog: &Catalog,
        world: &World,
    ) -> Vec<Concern> {
        let Some(reach) = &world.reach else {
            return Vec::new();
        };
        let checks = &self.config.checks;
        let mut at = world.robot.map(|(x, y)| (x, y, world.heading));
        let mut walked: Option<String> = None;
        let mut concerns = Vec::new();
        for step in &mut compiled.steps {
            if stance::goes_somewhere(step) {
                walked = Some(step.id.clone());
            }
            let used = catalog.skill(&step.skill).and_then(|skill| {
                Some((skill, handled(&step.args, skill, checks.arm.as_deref())?))
            });
            if let (Some((skill, (hand, id))), Some(stance)) = (used, at) {
                let from = walked.as_ref().map_or_else(
                    || "from where the robot stands".to_owned(),
                    |walk| format!("from where {walk} ends"),
                );
                if let Some((note, concern)) =
                    self.judged_at(reach, (skill, hand, id), stance, &from)
                {
                    step.reach = Some(note);
                    concerns.extend(concern.map(|out| Concern {
                        step: step.id.clone(),
                        message: out.why,
                        fix: out.other.map(|value| StepArg {
                            name: checks.arm.clone().unwrap_or_default(),
                            value,
                        }),
                    }));
                }
            }
            at = match stance::target(step).filter(|_| stance::goes_somewhere(step)) {
                // It stops beside a thing, at a spot only the world model knows.
                Some(id) if world.objects.iter().any(|o| o.id == id) => {
                    self.beside(&id, at.map(|(x, y, _)| (x, y))).await
                }
                _ => stance::after(step, at, world, catalog, checks),
            };
        }
        concerns
    }

    /// The note on one hand's reach from `stance`, and when it does not get there, a concern with
    /// the hand that does.
    fn judged_at(
        &self,
        reach: &Reach,
        (skill, hand, id): (&Skill, &str, &str),
        stance: Stance,
        from: &str,
    ) -> Option<(HandReach, Option<OutOfReach>)> {
        let (how, why) = reach.judge(hand, id, skill, stance)?;
        let thing = reach.things.iter().find(|t| t.id == id)?;
        let named = super::hands::in_words(hand);
        let what = &thing.what;
        let said = match how {
            Reached::Well => format!("the {named} gets to {what} {from}"),
            Reached::Barely => format!("the {named} only just gets to {what} {from}: {why}"),
            Reached::Not => format!("the {named} does not get to {what} {from}: {why}"),
        };
        let said = if thing.guessed && how != Reached::Not {
            format!("{said}, if it is where it is taken to be")
        } else {
            said
        };
        if how != Reached::Not {
            return Some((HandReach { how, said }, None));
        }
        let arm = self.config.checks.arm.as_deref();
        let hands = skill.args.iter().find(|a| Some(a.name.as_str()) == arm);
        // What one hand holds, no other can put down.
        let holds = |need: &String| predicate(need).is_some_and(|(name, _)| name == "holding");
        let other = hands
            .into_iter()
            .filter(|_| !skill.requires.iter().any(holds))
            .flat_map(|a| &a.choices)
            .filter(|h| h.as_str() != hand)
            .find(|h| reach.gets(h, id, skill, stance) == Some(true))
            .cloned();
        let places = self.places.all();
        let place = places.iter().find(|p| {
            let there = (p.pose.x, p.pose.y, Some(p.pose.yaw));
            reach.gets(hand, id, skill, there) == Some(true)
        });
        let help = match (&other, place) {
            (Some(other), _) => format!("; the {} does", super::hands::in_words(other)),
            (None, Some(place)) => format!("; from {} it does: walk there first", place.name),
            (None, None) => ": stand somewhere else for it".to_owned(),
        };
        let why = format!("{said}{help}");
        Some((HandReach { how, said }, Some(OutOfReach { why, other })))
    }

    /// Where the robot stops for the thing `id`, facing it.
    async fn beside(&self, id: &str, from: Option<(f64, f64)>) -> Option<Stance> {
        let known = (&self.profile, self.places.as_ref(), self.robot.as_ref());
        let spot = crate::integrations::stand_at(&json!({"object": id}), known, from).await;
        spot.ok().map(|s| (s.x, s.y, s.yaw))
    }

    /// Why `next`, the step after a walk that has just ended, cannot be done from where it ended;
    /// none when its hand gets to its thing, nothing tells, or the operator approved it all the
    /// same.
    pub(super) async fn out_of_reach_here(&self, next: &PlannedStep) -> Option<String> {
        let approved = next.reach.as_ref().is_some_and(|r| r.how == Reached::Not);
        if approved {
            return None;
        }
        let catalog = self.catalog().await.ok()?;
        let skill = catalog.skill(&next.skill)?;
        let (hand, id) = handled(&next.args, skill, self.config.checks.arm.as_deref())?;
        let seen = self.observe().await;
        let reach = self.reach(&seen).await?;
        let (x, y, yaw) = self.stands()?;
        let (_, concern) =
            self.judged_at(&reach, (skill, hand, id), (x, y, Some(yaw)), "from here")?;
        concern.map(|out| out.why)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A hand that gets 0.6 m ahead and to its side of the base, at any height, and only just to
    /// 0.7 m.
    fn hands() -> ReachFn {
        Arc::new(|hand, [x, y, _]| {
            let out = x.hypot(if hand == "left" { y - 0.2 } else { y + 0.2 });
            Some(match out {
                d if x < 0.0 || d > 0.7 => Reached::Not,
                d if d > 0.6 => Reached::Barely,
                _ => Reached::Well,
            })
        })
    }

    /// A mug 0.2 m in from the west edge of a table 1.2 by 2 m, a plant in its middle.
    fn reach() -> Reach {
        let thing = |id: &str, label: &str, at: [f64; 3], size: [f64; 3], on: &str| {
            json!({"id": id, "label": label, "state": 0, "support_id": on,
                   "pose": {"position": {"x": at[0], "y": at[1], "z": at[2]},
                            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
                   "size": {"x": size[0], "y": size[1], "z": size[2]}})
        };
        let seen = Observed {
            objects: json!({"objects": [
                thing("O1", "table", [3.0, 0.0, 0.4], [1.2, 2.0, 0.8], ""),
                thing("O2", "mug", [2.6, 0.0, 0.85], [0.08, 0.08, 0.1], "O1"),
                thing("O3", "plant", [3.0, 0.0, 1.0], [0.2, 0.2, 0.4], "O1"),
            ]}),
            ..Observed::default()
        };
        Reach::new(hands(), Some("arm".to_owned()), &seen, 0.0)
    }

    fn skill(approach: Option<Approach>) -> Skill {
        let mut skill: Skill = serde_json::from_value(json!({
            "name": "Pick", "max_duration_s": 60.0, "template": "Pick",
            "requires": ["near(object_id)"], "resources": ["base"]}))
        .unwrap();
        skill.approach = approach;
        skill
    }

    const WALKS: Approach = Approach {
        m: 0.6,
        edge_m: 0.2,
        to_m: 1.5,
        ahead_deg: 45.0,
    };

    #[test]
    fn a_hand_that_stays_put_gets_as_far_as_its_arm() {
        let (reach, still) = (reach(), skill(None));
        let how = |id: &str, stance| reach.judge("right", id, &still, stance).unwrap().0;
        assert_eq!(how("O2", (2.1, 0.0, Some(0.0))), Reached::Well);
        assert_eq!(how("O2", (1.6, 0.0, Some(0.0))), Reached::Not);
        assert_eq!(how("O2", (2.1, 0.0, Some(3.1))), Reached::Not, "behind it");
        // A table is taken at its near edge.
        assert_eq!(how("O1", (2.0, 0.0, None)), Reached::Well);
        assert!(
            reach
                .judge("right", "O9", &still, (0.0, 0.0, None))
                .is_none()
        );
    }

    #[test]
    fn a_skill_that_walks_up_is_stopped_by_the_table() {
        let (reach, walks) = (reach(), skill(Some(WALKS)));
        let judged = |id: &str, stance| reach.judge("right", id, &walks, stance).unwrap();
        assert_eq!(judged("O2", (1.6, 0.0, Some(0.0))).0, Reached::Well);
        assert_eq!(
            judged("O2", (1.0, 0.0, Some(0.0))).0,
            Reached::Not,
            "too far to close"
        );
        // The mug from the far side, a metre in from that edge.
        let (how, why) = judged("O2", (4.1, 0.0, Some(std::f64::consts::PI)));
        assert_eq!(how, Reached::Not);
        assert_eq!(
            why,
            "it stands 1.00 m in from the edge of the table on that side"
        );
        let (how, why) = judged("O2", (2.1, 0.0, Some(-std::f64::consts::FRAC_PI_2)));
        assert_eq!(how, Reached::Not);
        assert_eq!(why, "it has it to its left there, not ahead");
        assert!(
            reach.gets("right", "O3", &walks, (1.9, 0.0, Some(0.0))) == Some(false),
            "0.6 m in"
        );
        // One that always leaves its thing right before the robot is stopped sooner.
        let close = skill(Some(Approach {
            to_m: 0.35,
            ..WALKS
        }));
        assert_eq!(
            reach.gets("right", "O2", &close, (1.6, 0.0, Some(0.0))),
            Some(false)
        );
    }

    #[test]
    fn a_hand_is_judged_from_the_height_of_its_base_frame() {
        let level: ReachFn = Arc::new(|_, [x, _, z]| {
            Some(if x < 0.7 && z.abs() < 0.3 {
                Reached::Well
            } else {
                Reached::Not
            })
        });
        let judged = |base_z: f64| {
            let reach = Reach {
                hands: Arc::clone(&level),
                base_z,
                ..reach()
            };
            let judged = reach.judge("right", "O2", &skill(None), (2.1, 0.0, Some(0.0)));
            judged.unwrap().0
        };
        assert_eq!(judged(0.0), Reached::Not, "the mug stands 0.85 m up");
        assert_eq!(judged(0.8), Reached::Well);
    }

    #[test]
    fn what_a_step_uses_after_another_move_is_not_used_from_the_walk() {
        let catalog: Catalog = serde_json::from_value(json!({"catalog_version": "t", "skills": [
            {"name": "TurnInPlace", "max_duration_s": 10.0, "template": "T", "resources": ["base"]},
            {"name": "FindInView", "max_duration_s": 10.0, "template": "F"},
            {"name": "PickObject", "max_duration_s": 60.0, "template": "P",
             "resources": ["base", "left_arm"]}]}))
        .unwrap();
        let step = |id: &str, skill: &str| PlannedStep {
            id: id.into(),
            skill: skill.into(),
            reach: (skill == "PickObject").then(|| HandReach {
                how: Reached::Well,
                said: String::new(),
            }),
            ..PlannedStep::default()
        };
        let used_after = |between: &str| {
            let steps = [
                step("s1", "GoToPlace"),
                step("s2", between),
                step("s3", "PickObject"),
            ];
            used_from(&steps, "s1", &catalog).map(|s| s.id.clone())
        };
        assert_eq!(used_after("FindInView").as_deref(), Some("s3"));
        assert_eq!(used_after("TurnInPlace"), None);
        assert_eq!(used_after("GoToPlace"), None);
    }

    #[test]
    fn a_place_on_the_map_is_at_the_nearest_thing_and_the_largest_that_holds_it() {
        let thing = |id: &str, x: f64, side: f64, state: u8| {
            json!({"id": id, "state": state, "size": {"x": side, "y": side, "z": 0.5},
                   "pose": {"position": {"x": x, "y": 0.0, "z": 0.3},
                            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}})
        };
        let objects = json!({"objects": [thing("O1", 0.0, 0.2, 0), thing("O2", 0.0, 1.4, 0),
            thing("O3", 1.8, 0.6, 0), thing("O4", 1.2, 0.4, 2)]});
        let at = |x: f64| thing_at(&objects, (x, 0.0)).map(|o| text(o, "id"));
        assert_eq!(at(0.05), Some("O2"), "the table, not the mug");
        assert_eq!(at(1.2), Some("O3"), "O4 is gone");
        assert_eq!(at(2.8), Some("O3"));
        assert_eq!(at(4.0), None);
    }

    #[test]
    fn the_hand_and_the_thing_are_read_off_the_skill() {
        let arg = |name: &str, value: &str| StepArg {
            name: name.into(),
            value: value.into(),
        };
        let args = [arg("object_id", "O2"), arg("arm", "left")];
        assert_eq!(
            handled(&args, &skill(None), Some("arm")),
            Some(("left", "O2"))
        );
        assert_eq!(handled(&args, &skill(None), None), None);
        assert_eq!(handled(&args[..1], &skill(None), Some("arm")), None);
    }
}
