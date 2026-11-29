//! Whether a plan sends the robot into a keep-out zone, checked before the executor or the
//! operator sees it: where each walk to a place ends, and what a straight walk passes through,
//! followed from where the robot stands.
//!
//! A turn changes only the heading. Any other skill that takes the base, as a pick backing off a
//! table does, leaves the pose unknown until the next walk to a place, and a straight walk from an
//! unknown pose is left to Nav2's keepout filter, which stops it at the zone's edge.

use super::catalog::{Catalog, GO_TO_PLACE, GO_TO_POSE, GO_TO_TARGET, WALK_GRAPH, WALK_ROUTE};
use super::plan::{PlannedStep, Problem, World, arg};
use crate::builtins::triple;
use crate::profile::{PlanChecks, WalkSkill};
use crate::zones::Zones;

/// The robot on the map: x, y and its heading in radians, when known.
type Pose = (f64, f64, Option<f64>);

/// What a walk to a place or a target heads for: a place's name, an id, or a label.
fn target(step: &PlannedStep) -> Option<String> {
    if step.skill == GO_TO_TARGET || step.skill == WALK_GRAPH {
        arg(&step.args, "target").map(str::to_owned)
    } else {
        step.target.clone()
    }
}

/// Where a walk to a place, a pose or a target leaves the robot.
fn destination(step: &PlannedStep, world: &World) -> Option<Pose> {
    if step.skill == GO_TO_POSE {
        let [x, y, yaw] = triple(arg(&step.args, "station")?)?;
        return Some((x, y, Some(yaw)));
    }
    let target = target(step)?;
    // Resolved as the walk resolves it: a place by any of its names, a room by its id or name.
    if let Some(pose) = waypoint(&target, world) {
        return Some(pose);
    }
    // An object: the robot stops near it, facing it, its heading unknown here.
    let thing = world.objects.iter().find(|t| t.id == target)?;
    thing.xy.map(|(x, y)| (x, y, None))
}

/// Where a route ends, each place it passes checked against the zones.
fn route(
    step: &PlannedStep,
    world: &World,
    zones: &Zones,
    problems: &mut Vec<Problem>,
) -> Option<Pose> {
    let mut pose = None;
    let names = arg(&step.args, "places").unwrap_or_default();
    for name in names
        .split([',', ';'])
        .map(str::trim)
        .filter(|n| !n.is_empty())
    {
        pose = waypoint(name, world);
        if let Some((x, y, _)) = pose
            && let Some(zone) = zones.at(x, y)
        {
            problems.push(Problem::new(
                &step.id,
                "places",
                format!(
                    "{} passes through `{name}`, {}: leave it out, or ask the operator to remove \
                     the zone",
                    step.summary,
                    zone.kept_from()
                ),
            ));
        }
    }
    pose
}

/// Where a route passes `name`: a place, or a room's centre.
fn waypoint(name: &str, world: &World) -> Option<Pose> {
    if let Some(p) = crate::places::find(&world.places, name) {
        return Some((p.pose.x, p.pose.y, Some(p.pose.yaw)));
    }
    let same = |a: &str| crate::places::same_words(a, name);
    let room = world.rooms.iter().find(|r| r.id == name || same(&r.name))?;
    room.xy.map(|(x, y)| (x, y, None))
}

/// Where a straight walk ends, refusing one that would enter a keep-out zone or that starts too
/// blind to tell.
fn straight(
    step: &PlannedStep,
    walk: &WalkSkill,
    pose: Option<Pose>,
    zones: &Zones,
    problems: &mut Vec<Problem>,
) -> Option<Pose> {
    let back = arg(&step.args, &walk.direction).is_some_and(|d| d.starts_with("back"));
    match (pose, step.number(&walk.metres)) {
        (Some((x, y, Some(yaw))), Some(metres)) if metres > 0.0 => {
            let along = if back { -metres } else { metres };
            let end = (x + along * yaw.cos(), y + along * yaw.sin());
            if let Some((zone, d)) = zones.crossed((x, y), end) {
                let why = if zone.keeps_out() && zone.contains(x, y) && zone.contains(end.0, end.1)
                {
                    format!(
                        "{} stays inside the keep-out zone `{}`, where the robot stands: \
                         walk it out",
                        step.summary, zone.name
                    )
                } else {
                    format!(
                        "{} would {} after {d:.1} m: walk less, or around it",
                        step.summary,
                        zone.broken_by()
                    )
                };
                problems.push(Problem::new(&step.id, &walk.metres, why));
            }
            Some((end.0, end.1, Some(yaw)))
        }
        (start, Some(metres)) if metres > 0.0 => {
            if let Some(why) = blind_walk(start, metres, zones) {
                problems.push(Problem::new(
                    &step.id,
                    &walk.metres,
                    format!("{} {why}", step.summary),
                ));
            }
            None
        }
        _ => None,
    }
}

/// Why a straight walk of `metres` from a start known only in part may enter a keep-out zone:
/// with the robot's place unknown any zone may be in reach, with only its heading unknown one
/// within `metres` of it.
fn blind_walk(start: Option<Pose>, metres: f64, zones: &Zones) -> Option<String> {
    let fences = zones.fences();
    if fences.is_empty() {
        return None;
    }
    let Some((x, y, _)) = start else {
        return Some(
            "starts where the robot's place on the map is unknown, so it cannot be checked \
             against the keep-out zones: walk to a place first"
                .to_owned(),
        );
    };
    // The joined check: a point in any keep-in zone is inside the keep-in zones.
    let near = if let Some(zone) = zones.at(x, y) {
        zone.kept_from()
    } else {
        let zone = fences
            .iter()
            .find(|z| edges(&z.polygon).any(|(a, b)| to_segment((x, y), a, b) <= metres))?;
        format!("within {metres:.1} m of the zone `{}`", zone.name)
    };
    Some(format!(
        "starts facing a way the plan cannot tell, {near}: walk to a place with a heading first"
    ))
}

/// A polygon's edges, the last closing it.
fn edges(polygon: &[[f64; 2]]) -> impl Iterator<Item = ([f64; 2], [f64; 2])> + '_ {
    polygon
        .iter()
        .zip(polygon.iter().cycle().skip(1))
        .map(|(a, b)| (*a, *b))
}

/// How far `(px, py)` is from the segment `a` to `b`, in metres.
fn to_segment((px, py): (f64, f64), [ax, ay]: [f64; 2], [bx, by]: [f64; 2]) -> f64 {
    let (dx, dy) = (bx - ax, by - ay);
    let length2 = dx * dx + dy * dy;
    let t = if length2 > 0.0 {
        (((px - ax) * dx + (py - ay) * dy) / length2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (px - ax - t * dx).hypot(py - ay - t * dy)
}

/// Every step of `steps` that would take the robot into a zone, from `start` (x, y, heading).
pub(crate) fn check(
    steps: &[PlannedStep],
    start: Option<(f64, f64, f64)>,
    world: &World,
    catalog: &Catalog,
    checks: &PlanChecks,
    zones: &Zones,
) -> Vec<Problem> {
    let mut problems = Vec::new();
    let mut pose: Option<Pose> = start.map(|(x, y, yaw)| (x, y, Some(yaw)));
    // An optional step that failed left the robot where it was: after one that moves the base,
    // where the robot stands is not known.
    let mut uncertain = false;
    for step in steps {
        if std::mem::take(&mut uncertain) {
            pose = None;
        }
        uncertain = step.optional
            && catalog
                .skill(&step.skill)
                .is_some_and(|s| s.resources.iter().any(|r| r == "base"));
        if [GO_TO_PLACE, GO_TO_POSE, GO_TO_TARGET, WALK_GRAPH].contains(&step.skill.as_str()) {
            pose = destination(step, world);
            if let Some((x, y, _)) = pose
                && let Some(zone) = zones.at(x, y)
            {
                problems.push(Problem::new(
                    &step.id,
                    "",
                    format!(
                        "{} ends {}: go somewhere the zones allow, or ask the operator to remove \
                         the zone",
                        step.summary,
                        zone.kept_from()
                    ),
                ));
            }
            // A label several objects share: the walk ends at the nearest, known only as it runs.
            let label = target(step).filter(|_| pose.is_none()).unwrap_or_default();
            let inside = world
                .objects
                .iter()
                .filter(|o| !label.is_empty() && o.name.eq_ignore_ascii_case(&label))
                .find_map(|o| {
                    let (x, y) = o.xy?;
                    zones.at(x, y).map(|zone| (o, zone))
                });
            if let Some((object, zone)) = inside {
                problems.push(Problem::new(
                    &step.id,
                    "",
                    format!(
                        "{} may end at {}, {}: name another by its id, or ask the operator to \
                         remove the zone",
                        step.summary,
                        object.id,
                        zone.kept_from()
                    ),
                ));
            }
            continue;
        }
        if step.skill == WALK_ROUTE {
            pose = route(step, world, zones, &mut problems);
            continue;
        }
        if let Some(walk) = checks.walk.as_ref().filter(|w| w.skill == step.skill) {
            pose = straight(step, walk, pose, zones, &mut problems);
            continue;
        }
        if let Some(turn) = checks.turn.as_ref().filter(|t| t.skill == step.skill) {
            pose = pose.map(|(x, y, yaw)| {
                let left = step
                    .number(&turn.degrees)
                    .map(|d| if turn.positive_left { d } else { -d });
                (x, y, yaw.zip(left).map(|(h, d)| h + d.to_radians()))
            });
            continue;
        }
        if catalog
            .skill(&step.skill)
            .is_some_and(|s| s.resources.iter().any(|r| r == "base"))
        {
            pose = None;
        }
    }
    problems
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::plan::{StepArg, Thing};
    use crate::profile::{PlaceConfig, PlacePose, TurnSkill, WalkSkill};
    use crate::zones::Zone;

    fn step(id: &str, skill: &str, args: &[(&str, &str)], target: Option<&str>) -> PlannedStep {
        PlannedStep {
            id: id.into(),
            skill: skill.into(),
            summary: format!(
                "{skill}({})",
                args.iter().map(|(_, v)| *v).collect::<Vec<_>>().join(", ")
            ),
            args: args
                .iter()
                .map(|(n, v)| StepArg {
                    name: (*n).into(),
                    value: (*v).into(),
                })
                .collect(),
            target: target.map(Into::into),
            ..PlannedStep::default()
        }
    }

    fn checks() -> PlanChecks {
        PlanChecks {
            walk: Some(WalkSkill {
                skill: "WalkStraight".into(),
                metres: "distance_m".into(),
                direction: "direction".into(),
                max_m: 2.0,
            }),
            turn: Some(TurnSkill {
                skill: "TurnInPlace".into(),
                degrees: "degrees".into(),
                positive_left: true,
            }),
            arm: None,
        }
    }

    fn zones() -> std::sync::Arc<Zones> {
        let profile: crate::profile::Profile =
            toml::from_str("[robot]\nname = \"x\"\n[models]\nfile = \"m.toml\"\n").unwrap();
        let zones = Zones::new(&profile, None);
        // A strip from x = 2 to 3 across the robot's way, and the kitchen around O17.
        zones
            .add(Zone {
                name: "stairs".into(),
                polygon: vec![[2.0, -5.0], [3.0, -5.0], [3.0, 5.0], [2.0, 5.0]],
                rule: crate::zones::Rule::KeepOut,
                fixed: false,
            })
            .unwrap();
        zones
            .add(Zone {
                name: "kitchen".into(),
                polygon: vec![[10.0, 10.0], [12.0, 10.0], [12.0, 12.0], [10.0, 12.0]],
                rule: crate::zones::Rule::KeepOut,
                fixed: false,
            })
            .unwrap();
        zones
    }

    fn world() -> World {
        World {
            places: vec![PlaceConfig {
                name: "dock".into(),
                aliases: Vec::new(),
                frame: "map".into(),
                pose: PlacePose {
                    x: 0.0,
                    y: 0.0,
                    yaw: std::f64::consts::PI,
                },
                near: Vec::new(),
            }],
            objects: vec![Thing {
                id: "O17".into(),
                name: "red mug".into(),
                xy: Some((11.0, 11.0)),
            }],
            ..World::default()
        }
    }

    fn catalog() -> Catalog {
        serde_json::from_value(serde_json::json!({"catalog_version": "t", "skills": []})).unwrap()
    }

    #[test]
    fn a_route_through_a_place_in_a_zone_is_refused() {
        let mut world = world();
        world.places.push(PlaceConfig {
            name: "landing".into(),
            aliases: Vec::new(),
            frame: "map".into(),
            pose: PlacePose {
                x: 2.5,
                y: 0.0,
                yaw: 0.0,
            },
            near: Vec::new(),
        });
        let route = [step("s1", WALK_ROUTE, &[("places", "dock, landing")], None)];
        let problems = check(&route, None, &world, &catalog(), &checks(), &zones());
        assert_eq!(problems.len(), 1, "{problems:?}");
        assert!(
            problems[0]
                .message
                .contains("`landing`, inside the keep-out zone `stairs`")
        );
        let fine = [step("s1", WALK_ROUTE, &[("places", "dock")], None)];
        assert!(check(&fine, None, &world, &catalog(), &checks(), &zones()).is_empty());
    }

    #[test]
    fn a_walk_to_a_place_by_another_of_its_names_is_fenced_too() {
        let mut world = world();
        world.places.push(PlaceConfig {
            name: "landing".into(),
            aliases: vec!["top of the stairs".into()],
            frame: "map".into(),
            pose: PlacePose {
                x: 2.5,
                y: 0.0,
                yaw: 0.0,
            },
            near: Vec::new(),
        });
        let walk = [step(
            "s1",
            WALK_GRAPH,
            &[("target", "Top of the stairs")],
            None,
        )];
        let problems = check(&walk, None, &world, &catalog(), &checks(), &zones());
        assert_eq!(problems.len(), 1, "{problems:?}");
        assert!(
            problems[0].message.contains("`stairs`"),
            "{}",
            problems[0].message
        );
    }

    #[test]
    fn a_straight_walk_from_nowhere_known_is_refused_while_zones_are_set() {
        let walk = [step(
            "s1",
            "WalkStraight",
            &[("direction", "forward"), ("distance_m", "1.5")],
            None,
        )];
        let problems = check(&walk, None, &world(), &catalog(), &checks(), &zones());
        assert_eq!(problems.len(), 1, "{problems:?}");
        assert!(
            problems[0].message.contains("unknown"),
            "{}",
            problems[0].message
        );
    }

    #[test]
    fn a_walk_through_a_zone_is_refused_and_one_short_of_it_is_not() {
        let start = Some((0.0, 0.0, 0.0));
        let far = [step(
            "s1",
            "WalkStraight",
            &[("direction", "forward"), ("distance_m", "2.5")],
            None,
        )];
        let problems = check(&far, start, &world(), &catalog(), &checks(), &zones());
        assert_eq!(problems.len(), 1, "{problems:?}");
        assert!(
            problems[0].message.contains("`stairs` after 2.0 m"),
            "{}",
            problems[0].message
        );
        let short = [step(
            "s1",
            "WalkStraight",
            &[("direction", "forward"), ("distance_m", "1.5")],
            None,
        )];
        assert!(check(&short, start, &world(), &catalog(), &checks(), &zones()).is_empty());
        // Turned round, the same walk goes away from the stairs.
        let turned = [
            step("s1", "TurnInPlace", &[("degrees", "180")], None),
            step(
                "s2",
                "WalkStraight",
                &[("direction", "forward"), ("distance_m", "2.5")],
                None,
            ),
        ];
        assert!(check(&turned, start, &world(), &catalog(), &checks(), &zones()).is_empty());
        let back = [step(
            "s1",
            "WalkStraight",
            &[("direction", "backward"), ("distance_m", "2.5")],
            None,
        )];
        assert!(check(&back, start, &world(), &catalog(), &checks(), &zones()).is_empty());
    }

    #[test]
    fn a_walk_to_a_label_is_refused_when_any_object_it_names_is_in_a_zone() {
        let mut world = world();
        world.objects.push(Thing {
            id: "O31".into(),
            name: "Red mug".into(),
            xy: Some((1.0, 1.0)),
        });
        let to_mugs = [step(
            "s1",
            "GoToPlace",
            &[("place", "red mug")],
            Some("red mug"),
        )];
        let problems = check(&to_mugs, None, &world, &catalog(), &checks(), &zones());
        assert_eq!(problems.len(), 1, "{problems:?}");
        assert!(
            problems[0]
                .message
                .contains("may end at O17, inside the keep-out zone `kitchen`"),
            "{}",
            problems[0].message
        );
        world.objects.remove(0);
        assert!(check(&to_mugs, None, &world, &catalog(), &checks(), &zones()).is_empty());
    }

    #[test]
    fn a_robot_standing_in_a_zone_may_walk_out_of_it() {
        let inside = Some((2.5, 0.0, 0.0));
        let out = [step(
            "s1",
            "WalkStraight",
            &[("direction", "forward"), ("distance_m", "1.0")],
            None,
        )];
        assert!(check(&out, inside, &world(), &catalog(), &checks(), &zones()).is_empty());
        let stay = [step(
            "s1",
            "WalkStraight",
            &[("direction", "forward"), ("distance_m", "0.2")],
            None,
        )];
        let problems = check(&stay, inside, &world(), &catalog(), &checks(), &zones());
        assert!(
            problems[0]
                .message
                .contains("stays inside the keep-out zone `stairs`"),
            "{problems:?}"
        );
    }

    #[test]
    fn a_walk_to_something_in_a_zone_is_refused() {
        let to_mug = [step("s1", "GoToPlace", &[("place", "O17")], Some("O17"))];
        let problems = check(&to_mug, None, &world(), &catalog(), &checks(), &zones());
        assert!(problems[0].message.contains("`kitchen`"), "{problems:?}");
        // The dock faces back towards x < 0: a walk from it heads away from the stairs.
        let from_dock = [
            step("s1", "GoToPlace", &[("place", "dock")], Some("dock")),
            step(
                "s2",
                "WalkStraight",
                &[("direction", "forward"), ("distance_m", "2")],
                None,
            ),
        ];
        assert!(check(&from_dock, None, &world(), &catalog(), &checks(), &zones()).is_empty());
        let pose = [step("s1", "GoToPose", &[("station", "2.5;0;0")], None)];
        assert_eq!(
            check(&pose, None, &world(), &catalog(), &checks(), &zones()).len(),
            1
        );
    }

    #[test]
    fn a_blind_walk_inside_any_keep_in_zone_is_not_blamed_on_the_others() {
        let profile: crate::profile::Profile =
            toml::from_str("[robot]\nname = \"x\"\n[models]\nfile = \"m.toml\"\n").unwrap();
        let zones = Zones::new(&profile, None);
        for (name, x) in [("west", 0.0), ("east", 20.0)] {
            zones
                .add(Zone {
                    name: name.into(),
                    polygon: vec![[x, 0.0], [x + 10.0, 0.0], [x + 10.0, 10.0], [x, 10.0]],
                    rule: crate::zones::Rule::KeepIn,
                    fixed: false,
                })
                .unwrap();
        }
        assert_eq!(blind_walk(Some((25.0, 5.0, None)), 1.0, &zones), None);
        let between = blind_walk(Some((15.0, 5.0, None)), 1.0, &zones).unwrap();
        assert!(between.contains("outside the keep-in zone"), "{between}");
    }
}
