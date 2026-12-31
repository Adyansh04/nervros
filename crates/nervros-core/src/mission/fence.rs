//! Whether a plan sends the robot into a keep-out zone, checked before the executor or the
//! operator sees it: where each walk to a place ends, and what a straight walk passes through,
//! followed from where the robot stands.
//!
//! A straight walk from a stance nobody knows (`super::stance`) is left to Nav2's keepout filter,
//! which stops it at the zone's edge.

use super::catalog::{Catalog, WALK_ROUTE};
use super::plan::{PlannedStep, Problem, World};
use super::stance::{self, Stance};
use crate::profile::{PlanChecks, WalkSkill};
use crate::zones::Zones;

/// The places a route passes that lie in a zone.
fn route(step: &PlannedStep, world: &World, zones: &Zones, problems: &mut Vec<Problem>) {
    for name in stance::waypoints(step) {
        if let Some((x, y, _)) = stance::waypoint(name, world)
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
}

/// What a straight walk from `start` to `end` would enter, or that it starts too blind to tell.
fn straight(
    step: &PlannedStep,
    walk: &WalkSkill,
    (start, end): (Option<Stance>, Option<Stance>),
    zones: &Zones,
    problems: &mut Vec<Problem>,
) {
    let Some(metres) = step.number(&walk.metres).filter(|m| *m > 0.0) else {
        return;
    };
    let why = if let (Some((x, y, _)), Some((ex, ey, _))) = (start, end) {
        let Some((zone, d)) = zones.crossed((x, y), (ex, ey)) else {
            return;
        };
        if zone.keeps_out() && zone.contains(x, y) && zone.contains(ex, ey) {
            format!(
                "{} stays inside the keep-out zone `{}`, where the robot stands: move it out",
                step.summary, zone.name
            )
        } else {
            format!(
                "{} would {} after {d:.1} m: go less far, or around it",
                step.summary,
                zone.broken_by()
            )
        }
    } else {
        let Some(why) = blind_walk(start, metres, zones) else {
            return;
        };
        format!("{} {why}", step.summary)
    };
    problems.push(Problem::new(&step.id, &walk.metres, why));
}

/// Why a straight walk of `metres` from a start known only in part may enter a keep-out zone:
/// with the robot's place unknown any zone may be in reach, with only its heading unknown one
/// within `metres` of it.
fn blind_walk(start: Option<Stance>, metres: f64, zones: &Zones) -> Option<String> {
    let fences = zones.fences();
    if fences.is_empty() {
        return None;
    }
    let Some((x, y, _)) = start else {
        return Some(
            "starts where the robot's place on the map is unknown, so it cannot be checked \
             against the keep-out zones: go to a place first"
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
        "starts facing a way the plan cannot tell, {near}: go to a place with a heading first"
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

/// A walk whose `end` is in a zone, or that may end at something in one.
fn ends_in_a_zone(
    step: &PlannedStep,
    end: Option<Stance>,
    world: &World,
    zones: &Zones,
    problems: &mut Vec<Problem>,
) {
    if let Some((x, y, _)) = end
        && let Some(zone) = zones.at(x, y)
    {
        problems.push(Problem::new(
            &step.id,
            "",
            format!(
                "{} ends {}: go somewhere the zones allow, or ask the operator to remove the zone",
                step.summary,
                zone.kept_from()
            ),
        ));
    }
    // A label several objects share: the walk ends at the nearest, known only as it runs.
    let label = stance::target(step)
        .filter(|_| end.is_none())
        .unwrap_or_default();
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
                "{} may end at {}, {}: name another by its id, or ask the operator to remove the \
                 zone",
                step.summary,
                object.id,
                zone.kept_from()
            ),
        ));
    }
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
    let mut at: Option<Stance> = start.map(|(x, y, yaw)| (x, y, Some(yaw)));
    // An optional step that failed left the robot where it was: after one that moves the base,
    // where the robot stands is not known.
    let mut uncertain = false;
    let minded = zones.mind_what_is_carried();
    for step in steps {
        if std::mem::take(&mut uncertain) {
            at = None;
        }
        // A zone that holds only while something is carried, for the steps that carry it.
        let carried;
        let zones = if minded {
            carried = zones.with_held(world.held(&step.carries));
            &carried
        } else {
            zones
        };
        uncertain = step.optional
            && catalog
                .skill(&step.skill)
                .is_some_and(|s| s.resources.iter().any(|r| r == "base"));
        let end = stance::after(step, at, world, catalog, checks);
        if stance::goes_somewhere(step) {
            ends_in_a_zone(step, end, world, zones, &mut problems);
        } else if step.skill == WALK_ROUTE {
            route(step, world, zones, &mut problems);
        } else if let Some(walk) = checks.walk.as_ref().filter(|w| w.skill == step.skill) {
            straight(step, walk, (at, end), zones, &mut problems);
        }
        at = end;
    }
    problems
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::catalog::WALK_GRAPH;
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
                ..Zone::default()
            })
            .unwrap();
        zones
            .add(Zone {
                name: "kitchen".into(),
                polygon: vec![[10.0, 10.0], [12.0, 10.0], [12.0, 12.0], [10.0, 12.0]],
                rule: crate::zones::Rule::KeepOut,
                fixed: false,
                ..Zone::default()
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
                ..Thing::default()
            }],
            ..World::default()
        }
    }

    fn catalog() -> Catalog {
        serde_json::from_value(serde_json::json!({"catalog_version": "t", "skills": []})).unwrap()
    }

    #[test]
    fn a_zone_for_what_is_carried_holds_from_the_pick_to_the_place() {
        let profile: crate::profile::Profile =
            toml::from_str("[robot]\nname = \"x\"\n[models]\nfile = \"m.toml\"\n").unwrap();
        let zones = Zones::new(&profile, None);
        zones
            .add(Zone {
                name: "bedroom".into(),
                polygon: vec![[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]],
                carrying: "mug".into(),
                ..Zone::default()
            })
            .unwrap();
        let mut to_dock = step("s2", "GoToPlace", &[("place", "dock")], Some("dock"));
        let told = |steps: &[PlannedStep]| {
            let problems = check(steps, None, &world(), &catalog(), &checks(), &zones);
            problems.into_iter().map(|p| p.message).collect::<Vec<_>>()
        };
        assert!(
            told(&[to_dock.clone()]).is_empty(),
            "with empty hands it may go"
        );
        to_dock.carries = vec!["O17".into()];
        let wrong = told(&[to_dock.clone()]);
        assert!(
            wrong[0].contains("inside the keep-out zone `bedroom` while carrying mug"),
            "{wrong:?}"
        );
        to_dock.carries = vec!["O99".into()];
        assert!(told(&[to_dock]).is_empty(), "something else in its hand");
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
            ..Thing::default()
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
                    ..Zone::default()
                })
                .unwrap();
        }
        assert_eq!(blind_walk(Some((25.0, 5.0, None)), 1.0, &zones), None);
        let between = blind_walk(Some((15.0, 5.0, None)), 1.0, &zones).unwrap();
        assert!(between.contains("outside the keep-in zone"), "{between}");
    }
}
