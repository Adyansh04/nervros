//! The robot's ghost: a see-through copy of its model that walks a plan, and moves its arms to the
//! poses the plan names, while the plan waits for the operator's word. They approve what they saw.

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use nervros_core::mission::preview::PreviewStep;
use nervros_ros::{RobotPort, Transform};
use rerun::RecordingStream;
use tokio::sync::watch;
use tokio::time::{Instant, MissedTickBehavior, interval};

use crate::draw::robots::{Body, GHOST};
use crate::spawner::Layer;
use crate::tasks::description;
use crate::{put, put_static};

/// The plan to play, while one waits.
pub(super) type Rehearsal = watch::Sender<Option<Arc<Vec<PreviewStep>>>>;

/// How fast it walks, m/s, and turns, rad/s: faster than the robot, so that a long way is seen in
/// a few seconds.
const WALK: f64 = 1.6;
const TURN: f64 = 2.6;
/// How long an arm takes, and how long it stands at the end of a step and of the plan, seconds.
const ARM_S: f64 = 1.2;
const REST_S: f64 = 0.4;
const AGAIN_S: f64 = 1.2;
const PERIOD: Duration = Duration::from_millis(50);

/// Where the ghost is on the floor: x, y and the way it faces.
type Place = [f64; 3];

/// One stretch of the play: from its first moment to its last, seconds.
#[derive(Debug, Clone, PartialEq)]
struct Stretch {
    from: Place,
    to: Place,
    lasts: f64,
    /// The joints it moves, and where to.
    joints: Vec<(String, f64)>,
}

impl Stretch {
    fn moves(&self) -> bool {
        let far = |(a, b): (&f64, &f64)| (a - b).abs() > 1e-3;
        self.from.iter().zip(&self.to).any(far) || !self.joints.is_empty()
    }
}

/// The way from one heading to another, the short way round.
fn turn(from: f64, to: f64) -> f64 {
    let around = std::f64::consts::TAU;
    (to - from + std::f64::consts::PI).rem_euclid(around) - std::f64::consts::PI
}

/// The plan as stretches one after another, from where the robot stands.
fn stretches(steps: &[PreviewStep], start: Place) -> Vec<Stretch> {
    let mut at = start;
    let mut all = Vec::new();
    let stretch = |from: Place, to: Place, lasts: f64| Stretch {
        from,
        to,
        lasts,
        joints: Vec::new(),
    };
    for step in steps {
        let ways = step.path.iter().map(|p| (p.0, p.1));
        // Without a path, straight to where the step ends.
        let end = step
            .goal
            .filter(|_| step.path.is_empty())
            .map(|g| (g.0, g.1));
        for (x, y) in ways.chain(end) {
            let far = (x - at[0]).hypot(y - at[1]);
            if far < 0.02 {
                continue;
            }
            let to = [x, y, (y - at[1]).atan2(x - at[0])];
            let swing = turn(at[2], to[2]).abs();
            if swing > 0.6 {
                let here = [at[0], at[1], to[2]];
                all.push(stretch(at, here, swing / TURN));
                at = here;
            }
            all.push(stretch(at, to, far / WALK));
            at = to;
        }
        if let Some((x, y, yaw)) = step.goal {
            let to = [x, y, yaw];
            all.push(stretch(at, to, turn(at[2], yaw).abs() / TURN));
            at = to;
        }
        if !step.joints.is_empty() {
            all.push(Stretch {
                joints: step.joints.iter().map(|(j, v)| (j.clone(), *v)).collect(),
                ..stretch(at, at, ARM_S)
            });
        }
        all.push(stretch(at, at, REST_S));
    }
    all
}

/// Where the ghost is `s` seconds into the play: its place, and the stretch it is in with the
/// share of it done.
fn at(play: &[Stretch], mut s: f64) -> Option<(Place, usize, f64)> {
    for (n, stretch) in play.iter().enumerate() {
        if s < stretch.lasts {
            let share = s / stretch.lasts;
            let mix = |a: f64, b: f64| a + (b - a) * share;
            let yaw = stretch.from[2] + turn(stretch.from[2], stretch.to[2]) * share;
            let to = &stretch.to;
            let place = [
                mix(stretch.from[0], to[0]),
                mix(stretch.from[1], to[1]),
                yaw,
            ];
            return Some((place, n, share));
        }
        s -= stretch.lasts;
    }
    None
}

/// Plays each plan that waits, over and over, while its layer is shown.
pub(super) async fn ghost(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    urdf: Option<PathBuf>,
    (map, base): (String, String),
    layer: Layer,
    mut plan: watch::Receiver<Option<Arc<Vec<PreviewStep>>>>,
) {
    let mut switched = layer.layers.switched();
    let mut body: Option<Body> = None;
    let mut tick = interval(PERIOD);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    loop {
        let steps = plan.borrow_and_update().clone().filter(|_| layer.shown());
        let Some(steps) = steps else {
            if body.take().is_some() {
                layer.clear(&rec);
                put_static(
                    &rec,
                    &format!("{}_disc", layer.path),
                    &rerun::Clear::recursive(),
                );
            }
            tokio::select! {
                changed = plan.changed() => if changed.is_err() { return; },
                changed = switched.changed() => if changed.is_err() { return; },
            }
            continue;
        };
        let Ok(start) = robot.transform(&map, &base) else {
            tokio::time::sleep(Duration::from_secs(1)).await;
            continue;
        };
        let (x, y, yaw) = start.planar();
        let scenes = stretches(&steps, [x, y, yaw]);
        // A plan that moves nothing the map can show has no ghost.
        if !scenes.iter().any(Stretch::moves) {
            if plan.changed().await.is_err() {
                return;
            }
            continue;
        }
        if body.is_none() {
            body = load(&rec, robot.as_ref(), urdf.as_ref(), &layer).await;
        }
        let Some(ghost) = &body else {
            // Without a model there is nothing to walk; a later plan tries again.
            if plan.changed().await.is_err() {
                return;
            }
            continue;
        };
        let bases = Bases::of(robot.as_ref(), &base, ghost.root(), start);
        let disc = format!("{}_disc", layer.path);
        let began = Instant::now();
        let mut arms = None;
        loop {
            tick.tick().await;
            if plan.has_changed().unwrap_or(true) || !layer.shown() {
                break;
            }
            let s = began.elapsed().as_secs_f64();
            let Some((place, n, share)) = at(&scenes, s) else {
                if s > scenes.iter().map(|s| s.lasts).sum::<f64>() + AGAIN_S {
                    break;
                }
                continue;
            };
            if s < PERIOD.as_secs_f64() * 1.5 {
                ghost.as_now(&rec, robot.as_ref());
            }
            ghost.stand(&rec, &bases.at(place));
            let [x, y, _] = place;
            let under = Transform {
                translation: [x, y, bases.floor + 0.03],
                ..Transform::IDENTITY
            };
            put(&rec, &disc, &crate::draw::transform(&under));
            let joints = &scenes[n].joints;
            if !joints.is_empty() {
                // From where each joint was when the stretch began.
                let (_, from) = arms
                    .take_if(|(m, _): &mut (usize, Vec<f64>)| *m == n)
                    .unwrap_or_else(|| (n, ghost.joints_now(robot.as_ref(), joints)));
                let eased = share * share * (3.0 - 2.0 * share);
                let to = joints.iter().zip(&from);
                let to = to.map(|((j, v), was)| (j.as_str(), was + (v - was) * eased));
                ghost.bend(&rec, to.collect::<Vec<_>>());
                arms = Some((n, from));
            }
        }
    }
}

/// A disc under the ghost, as the robot itself has a ring: from above the model alone is small.
fn mark(rec: &RecordingStream, path: &str) {
    let [r, g, b, _] = GHOST;
    let tint = rerun::Color::from_unmultiplied_rgba(r, g, b, 90);
    put_static(
        rec,
        &format!("{path}_disc"),
        &rerun::Cylinders3D::from_lengths_and_radii([0.01], [0.45])
            .with_centers([[0.0f32; 3]])
            .with_fill_mode(rerun::components::FillMode::Solid)
            .with_colors([tint]),
    );
}

async fn load(
    rec: &RecordingStream,
    robot: &dyn RobotPort,
    urdf: Option<&PathBuf>,
    layer: &Layer,
) -> Option<Body> {
    let (text, dir) = description(robot, urdf).await.ok()?;
    let (to, path) = (rec.clone(), layer.path.clone());
    let load = move || {
        let body = Body::load(&to, &path, &text, dir, Some(GHOST))?;
        mark(&to, &path);
        Ok(body)
    };
    match tokio::task::spawn_blocking(load).await.ok()? {
        Ok(body) => Some(body),
        Err(why) => {
            layer.tell(Some(why));
            None
        }
    }
}

/// Where the model's root stands over the robot's base, as a humanoid's pelvis over its feet.
struct Bases {
    over: Transform,
    floor: f64,
}

impl Bases {
    fn of(robot: &dyn RobotPort, base: &str, link: &str, stands: Transform) -> Self {
        Self {
            over: robot.transform(base, link).unwrap_or(Transform::IDENTITY),
            floor: stands.translation[2],
        }
    }

    fn at(&self, [x, y, yaw]: Place) -> Transform {
        Transform::from_yaw([x, y, self.floor], yaw).compose(&self.over)
    }
}

/// What is said beside the robot on the map, such as its speed and battery.
pub(super) async fn beside(rec: RecordingStream, layer: Layer, mut words: watch::Receiver<String>) {
    let mut switched = layer.layers.switched();
    let mut said = String::new();
    loop {
        let new = if layer.shown() {
            words.borrow_and_update().clone()
        } else {
            words.mark_unchanged();
            String::new()
        };
        if new != said {
            if new.is_empty() {
                layer.clear(&rec);
            } else {
                put(
                    &rec,
                    &layer.path,
                    // Over its head, whatever its size: two metres clear a person's height.
                    &rerun::Points3D::new([[0.0f32, 0.0, 1.75]])
                        .with_radii([0.004])
                        .with_colors([[230, 235, 245]])
                        .with_labels([new.as_str()])
                        .with_show_labels(true),
                );
            }
            said = new;
        }
        tokio::select! {
            changed = words.changed() => if changed.is_err() { return; },
            changed = switched.changed() => if changed.is_err() { return; },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn step(path: &[(f64, f64)], goal: Option<(f64, f64, f64)>) -> PreviewStep {
        PreviewStep {
            id: "s1".to_owned(),
            goal,
            path: path.to_vec(),
            joints: std::collections::BTreeMap::new(),
            note: String::new(),
        }
    }

    #[test]
    #[expect(clippy::float_cmp, reason = "the ends are the plan's own numbers")]
    fn it_turns_walks_and_ends_as_the_plan_does() {
        let steps = [step(&[(0.0, 0.0), (0.0, 1.6)], Some((0.0, 1.6, 0.0)))];
        let play = stretches(&steps, [0.0; 3]);
        // A turn on the spot, a second of walking, the turn at the goal, and a rest.
        assert_eq!(play.len(), 4, "{play:?}");
        assert_eq!(play[0].to[..2], [0.0, 0.0]);
        assert!((play[1].lasts - 1.0).abs() < 1e-9);
        let half = play[0].lasts + 0.5;
        let (place, n, share) = at(&play, half).unwrap();
        assert_eq!(n, 1);
        assert!(
            (place[1] - 0.8).abs() < 1e-9 && (share - 0.5).abs() < 1e-9,
            "{place:?}"
        );
        assert_eq!(play[3].from, [0.0, 1.6, 0.0]);
        assert!(at(&play, 60.0).is_none(), "over");
    }

    #[test]
    #[expect(clippy::float_cmp, reason = "the ends are the plan's own numbers")]
    fn a_step_without_a_path_goes_straight_to_its_end() {
        let play = stretches(&[step(&[], Some((1.6, 0.0, 0.0)))], [0.0; 3]);
        assert!((play[0].lasts - 1.0).abs() < 1e-9);
        assert_eq!(play[0].to, [1.6, 0.0, 0.0]);
    }

    #[test]
    fn a_turn_takes_the_short_way() {
        assert!((turn(3.0, -3.0) - 0.283_185).abs() < 1e-5);
        assert!((turn(-3.0, 3.0) + 0.283_185).abs() < 1e-5);
    }
}
