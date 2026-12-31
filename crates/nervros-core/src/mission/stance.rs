//! Where the robot stands as a plan goes on, followed from where it stands now without asking
//! anyone: what the checks of keep-out zones and of the arm's reach judge a step from.
//!
//! A turn changes only the heading. Any skill that takes the base, as a pick backing off a table
//! does, leaves the stance unknown until the next walk to a place.

use super::catalog::{Catalog, GO_TO_PLACE, GO_TO_POSE, GO_TO_TARGET, WALK_GRAPH, WALK_ROUTE};
use super::plan::{PlannedStep, World, arg, predicate};
use crate::builtins::triple;
use crate::profile::PlanChecks;

/// The robot on the map: x, y and its heading in radians, when known.
pub(super) type Stance = (f64, f64, Option<f64>);

/// Whether `step` walks to one place, whatever is on the way.
pub(super) fn goes_somewhere(step: &PlannedStep) -> bool {
    [GO_TO_PLACE, GO_TO_POSE, GO_TO_TARGET, WALK_GRAPH].contains(&step.skill.as_str())
}

/// What a walk to a place or a target heads for: a place's name, an id, or a label.
pub(super) fn target(step: &PlannedStep) -> Option<String> {
    if step.skill == GO_TO_TARGET || step.skill == WALK_GRAPH {
        arg(&step.args, "target").map(str::to_owned)
    } else {
        step.target.clone()
    }
}

/// Where a walk to a place, a pose or a target leaves the robot.
fn destination(step: &PlannedStep, world: &World) -> Option<Stance> {
    if step.skill == GO_TO_POSE {
        let [x, y, yaw] = triple(arg(&step.args, "station")?)?;
        return Some((x, y, Some(yaw)));
    }
    let target = target(step)?;
    // Resolved as the walk resolves it: a place by any of its names, a room by its id or name.
    if let Some(stance) = waypoint(&target, world) {
        return Some(stance);
    }
    // An object: the robot stops near it, facing it, its heading unknown here.
    let thing = world.objects.iter().find(|t| t.id == target)?;
    thing.xy.map(|(x, y)| (x, y, None))
}

/// The names of the places a route passes, in order.
pub(super) fn waypoints(step: &PlannedStep) -> impl Iterator<Item = &str> {
    arg(&step.args, "places")
        .unwrap_or_default()
        .split([',', ';'])
        .map(str::trim)
        .filter(|n| !n.is_empty())
}

/// Where a route passes `name`: a place, or a room's centre.
pub(super) fn waypoint(name: &str, world: &World) -> Option<Stance> {
    if let Some(p) = crate::places::find(&world.places, name) {
        return Some((p.pose.x, p.pose.y, Some(p.pose.yaw)));
    }
    let same = |a: &str| crate::places::same_words(a, name);
    let room = world.rooms.iter().find(|r| r.id == name || same(&r.name))?;
    room.xy.map(|(x, y)| (x, y, None))
}

/// Where `step` leaves a robot that stands at `stance`; none where nothing tells.
pub(super) fn after(
    step: &PlannedStep,
    stance: Option<Stance>,
    world: &World,
    catalog: &Catalog,
    checks: &PlanChecks,
) -> Option<Stance> {
    if goes_somewhere(step) {
        return destination(step, world);
    }
    if step.skill == WALK_ROUTE {
        return waypoint(waypoints(step).last()?, world);
    }
    if let Some(walk) = checks.walk.as_ref().filter(|w| w.skill == step.skill) {
        let (x, y, yaw) = stance?;
        let metres = step.number(&walk.metres).filter(|m| *m > 0.0)?;
        let back = arg(&step.args, &walk.direction).is_some_and(|d| d.starts_with("back"));
        let along = if back { -metres } else { metres };
        let yaw = yaw?;
        return Some((x + along * yaw.cos(), y + along * yaw.sin(), Some(yaw)));
    }
    if let Some(turn) = checks.turn.as_ref().filter(|t| t.skill == step.skill) {
        return stance.map(|(x, y, yaw)| {
            let left = step
                .number(&turn.degrees)
                .map(|d| if turn.positive_left { d } else { -d });
            (x, y, yaw.zip(left).map(|(h, d)| h + d.to_radians()))
        });
    }
    let moves = catalog.skill(&step.skill).is_some_and(|s| {
        let stays = |e: &String| predicate(e).is_some_and(|(name, _)| name == "still");
        s.resources.iter().any(|r| r == "base") && !s.effects.iter().any(stays)
    });
    stance.filter(|_| !moves)
}
