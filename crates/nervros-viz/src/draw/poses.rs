//! Poses, paths and what is measured at a place: arrows, axes, lines and rings.

use std::collections::VecDeque;

use nervros_ros::Transform;

use crate::cdr::Val;
use crate::draw::{
    Blank, Canvas, Done, Draw, Look, frame_of, num, points, pose, quaternion, tf, turn, xyz,
};
use crate::f32s;

/// How long a pose's arrow or axis is, m: one alone, and one of many.
const ALONE: f64 = 0.5;
const ONE_OF_MANY: f64 = 0.22;
/// The colours of x, y and z, as every robot's tools draw them.
const AXES: [[u8; 3]; 3] = [[235, 80, 80], [90, 200, 110], [90, 140, 255]];
/// A path's half width, m.
const THIN: f32 = 0.02;
/// Red for the arrow of a push or a speed, gold for a turn, as RViz has them.
const PUSH: rerun::Color = rerun::Color(rerun::datatypes::Rgba32(0xE6_5A_5A_FF));
const TURN: rerun::Color = rerun::Color(rerun::datatypes::Rgba32(0xE6_B4_3C_FF));

fn along(at: &Transform, v: [f64; 3]) -> [f32; 3] {
    let tip = at.apply(v);
    let from = at.translation;
    f32s([tip[0] - from[0], tip[1] - from[1], tip[2] - from[2]])
}

/// Poses as arrows along their x axis, or as three axes for the style `axes`.
pub(crate) fn draw(on: &Canvas<'_>, look: &Look, child: &str, poses: &[Transform], length: f64) {
    let lift = |t: &Transform| {
        let [x, y, z] = f32s(t.translation);
        [x, y, z + look.lift]
    };
    let radius = f32s([length * 0.05])[0];
    if look.style() == "axes" {
        let strips = poses.iter().flat_map(|p| {
            let from = lift(p);
            [[length, 0.0, 0.0], [0.0, length, 0.0], [0.0, 0.0, length]].map(|v| {
                let [x, y, z] = along(p, v);
                [from, [from[0] + x, from[1] + y, from[2] + z]]
            })
        });
        on.put(
            child,
            &rerun::LineStrips3D::new(strips.collect::<Vec<_>>())
                .with_radii([radius * 0.7])
                .with_colors((0..poses.len()).flat_map(|_| AXES)),
        );
        return;
    }
    on.put(
        child,
        &rerun::Arrows3D::from_vectors(poses.iter().map(|p| along(p, [length, 0.0, 0.0])))
            .with_origins(poses.iter().map(lift))
            .with_radii([radius])
            .with_colors([look.rgb()]),
    );
}

/// A pose, with how sure it is when the message says.
pub(crate) fn pose_stamped(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    on.place(msg)?;
    match &msg["pose"]["pose"] {
        Val::Null => draw(on, look, "pose", &[pose(&msg["pose"])], ALONE),
        inner => {
            let at = pose(inner);
            draw(on, look, "pose", &[at], ALONE);
            sure(on, look, &at, &msg["pose"]["covariance"].floats());
        }
    }
    Ok(())
}

/// Many poses: an array, a list of goals, or a filter's particles, the likely ones longer.
pub(crate) fn many(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    on.place(msg)?;
    if let Val::List(particles) = &msg["particles"] {
        let weights: Vec<f64> = particles.iter().map(|p| num(&p["weight"])).collect();
        let most = weights.iter().copied().fold(1e-12, f64::max);
        let shown = particles.iter().zip(&weights);
        let (at, vectors): (Vec<_>, Vec<_>) = shown
            .map(|(p, w)| {
                let at = pose(&p["pose"]);
                let [x, y, z] = f32s(at.translation);
                let length = ONE_OF_MANY * (0.35 + 0.65 * w / most);
                ([x, y, z + look.lift], along(&at, [length, 0.0, 0.0]))
            })
            .unzip();
        on.put(
            "particles",
            &rerun::Arrows3D::from_vectors(vectors)
                .with_origins(at)
                .with_radii([0.006])
                .with_colors([look.rgb()]),
        );
        return Ok(());
    }
    let list = if msg["goals"] == Val::Null {
        "poses"
    } else {
        "goals"
    };
    let poses: Vec<Transform> = msg[list]
        .list()
        .iter()
        // Goals carry a header each.
        .map(|p| {
            if p["pose"] == Val::Null {
                pose(p)
            } else {
                pose(&p["pose"])
            }
        })
        .collect();
    draw(on, look, "poses", &poses, ONE_OF_MANY);
    Ok(())
}

/// A path as a line, with its poses for the styles `arrows` and `axes`.
pub(crate) fn path(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    on.place(msg)?;
    let poses: Vec<Transform> = msg["poses"]
        .list()
        .iter()
        .map(|p| pose(&p["pose"]))
        .collect();
    let line: Vec<[f32; 3]> = poses
        .iter()
        .map(|p| {
            let [x, y, z] = f32s(p.translation);
            [x, y, z + look.lift]
        })
        .collect();
    on.put(
        "line",
        &rerun::LineStrips3D::new([line])
            .with_radii([THIN])
            .with_colors([look.rgb()]),
    );
    if !look.style().is_empty() {
        draw(on, look, "poses", &poses, ONE_OF_MANY);
    }
    Ok(())
}

/// The path of a body that flies: `MultiDOFJointTrajectory`'s first joint.
pub(crate) fn flight(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    on.place(msg)?;
    let line: Vec<[f32; 3]> = msg["points"]
        .list()
        .iter()
        .filter_map(|p| p["transforms"].list().first())
        .map(|t| f32s(tf(t).translation))
        .collect();
    on.put(
        "line",
        &rerun::LineStrips3D::new([line])
            .with_radii([THIN])
            .with_colors([look.rgb()]),
    );
    Ok(())
}

/// Odometry: where the body is, how sure that is, and where it has been.
struct Odometry {
    look: Look,
    trail: VecDeque<[f32; 3]>,
}

/// The most places a trail keeps, and how far apart they are, m.
const TRAIL: usize = 2000;
const APART: f32 = 0.05;

pub(crate) fn odometry(look: Look) -> Box<dyn Draw> {
    Box::new(Odometry {
        look,
        trail: VecDeque::new(),
    })
}

impl Draw for Odometry {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        on.place(&msg)?;
        let at = pose(&msg["pose"]["pose"]);
        let here = f32s(at.translation);
        let far = |p: &[f32; 3]| {
            let d: f32 = p.iter().zip(&here).map(|(a, b)| (a - b).powi(2)).sum();
            d > APART * APART
        };
        draw(on, &self.look, "pose", &[at], ALONE);
        sure(on, &self.look, &at, &msg["pose"]["covariance"].floats());
        if self.trail.back().is_none_or(far) {
            if self.trail.len() == TRAIL {
                self.trail.pop_front();
            }
            self.trail.push_back(here);
            on.put(
                "trail",
                &rerun::LineStrips3D::new([self.trail.iter().copied().collect::<Vec<_>>()])
                    .with_radii([THIN * 0.6])
                    .with_colors([self.look.rgba(170)]),
            );
        }
        Ok(())
    }

    fn cleared(&mut self) {
        self.trail.clear();
    }
}

/// How sure a pose is, from its 6 x 6 covariance: an ellipsoid of two standard deviations around
/// it and, about z, the wedge it may face. Nothing for a covariance of zeros or of nonsense.
fn sure(on: &Canvas<'_>, look: &Look, at: &Transform, covariance: &[f64]) {
    if covariance.len() != 36 {
        return;
    }
    let of = |r: usize, c: usize| covariance[6 * r + c];
    let (sizes, turned) = axes_of([0, 1, 2].map(|r| [0, 1, 2].map(|c| of(r, c))));
    let half = sizes.map(|v| 2.0 * v.max(0.0).sqrt());
    if !half.iter().all(|h| h.is_finite()) || half.iter().all(|h| *h < 1e-3) || half[0] > 50.0 {
        on.clear("sure");
        return;
    }
    let body = Transform {
        translation: at.translation,
        rotation: turned,
    };
    on.put(
        "sure",
        &rerun::Ellipsoids3D::from_centers_and_half_sizes(
            [f32s(body.translation)],
            // Flat where it is certain, as a robot on the floor is in height.
            [f32s(half.map(|h| h.max(0.004)))],
        )
        .with_quaternions([quaternion(&body)])
        .with_fill_mode(rerun::components::FillMode::Solid)
        .with_colors([look.rgba(60)]),
    );
    let swing = 2.0 * of(5, 5).max(0.0).sqrt();
    if swing.is_finite() && swing > 0.01 {
        let swing = swing.min(std::f64::consts::PI);
        let arc = (-12i8..=12).map(|i| {
            let a = swing * f64::from(i) / 12.0;
            [ALONE * a.cos(), ALONE * a.sin(), 0.0]
        });
        let edge = std::iter::once([0.0; 3]).chain(arc).chain([[0.0; 3]]);
        let line: Vec<[f32; 3]> = edge.map(|p| f32s(at.apply(p))).collect();
        on.put(
            "sure/swing",
            &rerun::LineStrips3D::new([line])
                .with_radii([THIN * 0.35])
                .with_colors([look.rgba(150)]),
        );
    }
}

/// The spread along each axis of a symmetric 3 x 3 matrix, and the turn to those axes, by Jacobi's
/// method.
fn axes_of(mut a: [[f64; 3]; 3]) -> ([f64; 3], [f64; 4]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..12 {
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-15 {
                continue;
            }
            let theta = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
            let (s, c) = theta.sin_cos();
            for row in &mut a {
                (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
            }
            let (upper, lower) = (a[p], a[q]);
            a[p] = [0, 1, 2].map(|k| c * upper[k] - s * lower[k]);
            a[q] = [0, 1, 2].map(|k| s * upper[k] + c * lower[k]);
            for row in &mut v {
                (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
            }
        }
    }
    // Turned over, the axes are the same and a turn has no mirror in it.
    let cross = |m: &[[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    if cross(&v) < 0.0 {
        for row in &mut v {
            row[2] = -row[2];
        }
    }
    ([a[0][0], a[1][1], a[2][2]], of_matrix(&v))
}

/// The quaternion of a rotation matrix.
#[expect(clippy::many_single_char_names, reason = "the names of the formula")]
fn of_matrix(m: &[[f64; 3]; 3]) -> [f64; 4] {
    let trace = m[0][0] + m[1][1] + m[2][2];
    if trace > 0.0 {
        let s = 2.0 * (trace + 1.0).sqrt();
        return [
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
            0.25 * s,
        ];
    }
    // From the largest of the diagonal, where the root is far from 0.
    let largest = (0..3).max_by(|i, j| m[*i][*i].total_cmp(&m[*j][*j]));
    let i = largest.unwrap_or(0);
    let (j, k) = ((i + 1) % 3, (i + 2) % 3);
    let s = 2.0 * (1.0 + m[i][i] - m[j][j] - m[k][k]).max(1e-12).sqrt();
    let mut q = [0.0; 4];
    q[i] = 0.25 * s;
    q[j] = (m[j][i] + m[i][j]) / s;
    q[k] = (m[k][i] + m[i][k]) / s;
    q[3] = (m[k][j] - m[j][k]) / s;
    q
}

pub(crate) fn point(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    on.place(msg)?;
    on.put(
        "point",
        &rerun::Points3D::new([f32s(xyz(&msg["point"]))])
            .with_radii([0.05])
            .with_colors([look.rgb()]),
    );
    Ok(())
}

pub(crate) fn transform_stamped(on: &Canvas<'_>, _look: &Look, msg: &Val) -> Done {
    on.place(msg)?;
    let axes = Look {
        style: Some("axes".to_owned()),
        ..Look::default()
    };
    draw(on, &axes, "frame", &[tf(&msg["transform"])], ALONE);
    let name = msg["child_frame_id"].as_str().unwrap_or_default();
    on.put(
        "name",
        &rerun::Points3D::new([f32s(xyz(&msg["transform"]["translation"]))])
            .with_radii([0.01])
            .with_labels([name])
            .with_show_labels(true),
    );
    Ok(())
}

/// A polygon's outline, closed; an empty one is cleared, as a collision monitor's with no shape
/// yet.
pub(crate) fn polygon(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let of = match &msg["polygon"]["polygon"] {
        Val::Null => &msg["polygon"],
        inner => inner,
    };
    let mut line: Vec<[f32; 3]> = points(&of["points"])
        .into_iter()
        .map(|[x, y, z]| [x, y, z + look.lift])
        .collect();
    if line.len() < 2 {
        on.clear("outline");
        return Ok(());
    }
    on.place(msg)?;
    line.push(line[0]);
    on.put(
        "outline",
        &rerun::LineStrips3D::new([line])
            .with_radii([THIN])
            .with_colors([look.rgb()]),
    );
    Ok(())
}

/// A force and a torque, a speed and a turn, or an acceleration of both, where they act.
pub(crate) fn pushes_and_turns(on: &Canvas<'_>, _look: &Look, msg: &Val) -> Done {
    // What the message calls them, how long one of the unit is drawn, m, and the units.
    let kinds = [
        ("wrench", "force", "torque", 0.01, 0.05, "N", "Nm"),
        ("twist", "linear", "angular", 1.0, 0.25, "m/s", "rad/s"),
        ("accel", "linear", "angular", 0.1, 0.1, "m/s²", "rad/s²"),
    ];
    let Some((name, push, turns, per_push, per_turn, unit, turn_unit)) =
        kinds.into_iter().find(|k| msg[k.0] != Val::Null)
    else {
        return Err(Blank::Nothing(
            "neither a force, a speed nor an acceleration".to_owned(),
        ));
    };
    // With a covariance the pair lies one deeper.
    let of = match &msg[name][name] {
        Val::Null => &msg[name],
        inner => inner,
    };
    on.place(msg)?;
    pushed(on, "push", xyz(&of[push]), per_push, unit, PUSH);
    turned(on, "turn", xyz(&of[turns]), per_turn, turn_unit);
    Ok(())
}

fn size(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// An arrow for `v`, `per` metres long for each unit, saying how much it is; no longer than 1.5 m,
/// so that one odd value does not fill the view.
fn pushed(on: &Canvas<'_>, child: &str, v: [f64; 3], per: f64, unit: &str, tint: rerun::Color) {
    let much = size(v);
    if much * per < 0.02 || !much.is_finite() {
        on.clear(child);
        return;
    }
    let length = (much * per).min(1.5);
    on.put(
        child,
        &rerun::Arrows3D::from_vectors([f32s(v.map(|x| x / much * length))])
            .with_origins([[0.0; 3]])
            .with_radii([0.015])
            .with_labels([format!("{much:.1} {unit}")])
            .with_colors([tint]),
    );
}

/// An arc about `v`'s axis, as wide as the turn is strong, with a head the way it goes.
#[expect(clippy::many_single_char_names, reason = "the names of the formula")]
fn turned(on: &Canvas<'_>, child: &str, v: [f64; 3], per: f64, unit: &str) {
    let much = size(v);
    if much * per < 0.02 || !much.is_finite() {
        on.clear(child);
        return;
    }
    let axis = v.map(|x| x / much);
    // Two directions across the axis.
    let other = if axis[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let across = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let u = across(axis, other);
    let u = u.map(|x| x / size(u));
    let w = across(axis, u);
    let radius = (much * per).clamp(0.12, 0.5);
    let arc: Vec<[f32; 3]> = (0u8..=36)
        .map(|i| {
            let (s, c) = (1.5 * std::f64::consts::PI * f64::from(i) / 36.0).sin_cos();
            f32s([0, 1, 2].map(|k| radius * (c * u[k] + s * w[k])))
        })
        .collect();
    let (from, to) = (arc[34], arc[36]);
    on.put(
        child,
        &rerun::LineStrips3D::new([arc])
            .with_radii([0.012])
            .with_labels([format!("{much:.2} {unit}")])
            .with_show_labels(false)
            .with_colors([TURN]),
    );
    on.put(
        &format!("{child}/head"),
        &rerun::Arrows3D::from_vectors([[to[0] - from[0], to[1] - from[1], to[2] - from[2]]])
            .with_origins([from])
            .with_radii([0.02])
            .with_colors([TURN]),
    );
}

/// A vector where it was measured, one of length 1 drawn half a metre long whatever its unit.
pub(crate) fn vector(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let v = match &msg["magnetic_field"] {
        Val::Null => xyz(&msg["vector"]),
        field => xyz(field),
    };
    on.place(msg)?;
    let much = size(v).max(1e-12);
    on.put(
        "vector",
        &rerun::Arrows3D::from_vectors([f32s(v.map(|x| x / much * ALONE))])
            .with_origins([[0.0; 3]])
            .with_radii([0.015])
            .with_labels([format!("{much:.3}")])
            .with_show_labels(false)
            .with_colors([look.rgb()]),
    );
    Ok(())
}

/// An IMU: how it is turned as axes, its acceleration as an arrow and its turning as an arc.
pub(crate) fn imu(on: &Canvas<'_>, _look: &Look, msg: &Val) -> Done {
    on.place(msg)?;
    let axes = Look {
        style: Some("axes".to_owned()),
        ..Look::default()
    };
    // The first number of an orientation's covariance is -1 when there is no orientation.
    let known = msg["orientation_covariance"]
        .floats()
        .first()
        .is_none_or(|c| *c >= 0.0);
    if known {
        // The orientation is against the world, not the frame it is measured in.
        let frame = on.frame(frame_of(msg))?;
        let against = Transform {
            translation: [0.0; 3],
            rotation: frame.inverse().rotation,
        };
        let own = Transform {
            translation: [0.0; 3],
            rotation: turn(&msg["orientation"]),
        };
        draw(on, &axes, "turned", &[against.compose(&own)], ONE_OF_MANY);
    }
    pushed(
        on,
        "push",
        xyz(&msg["linear_acceleration"]),
        0.05,
        "m/s²",
        PUSH,
    );
    turned(on, "turn", xyz(&msg["angular_velocity"]), 0.25, "rad/s");
    Ok(())
}

/// A range sensor's beam: a cone as wide as it sees and as long as it measured.
pub(crate) fn range(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let (far, wide) = (num(&msg["range"]), num(&msg["field_of_view"]));
    on.place(msg)?;
    if !far.is_finite() || far <= 0.0 {
        on.clear("beam");
        return Ok(());
    }
    let half = (wide / 2.0).clamp(0.0, 1.5);
    let rim = |a: f64| {
        let r = far * half.sin();
        [far * half.cos(), r * a.cos(), r * a.sin()]
    };
    let turn = |i: u8, of: u8| std::f64::consts::TAU * f64::from(i) / f64::from(of);
    let mut lines: Vec<Vec<[f32; 3]>> = (0..8)
        .map(|i| vec![[0.0; 3], f32s(rim(turn(i, 8)))])
        .collect();
    lines.push((0..=36).map(|i| f32s(rim(turn(i, 36)))).collect());
    on.put(
        "beam",
        &rerun::LineStrips3D::new(lines)
            .with_radii([0.006])
            .with_colors([look.rgb()]),
    );
    Ok(())
}

/// One number measured at a place: a point that says it.
pub(crate) fn reading(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let kinds = [
        ("temperature", "°C", 1.0),
        ("fluid_pressure", "hPa", 0.01),
        ("relative_humidity", "%", 100.0),
        ("illuminance", "lx", 1.0),
    ];
    let of = kinds.into_iter().find(|k| msg[k.0] != Val::Null);
    let Some((name, unit, per)) = of else {
        return Err(Blank::Nothing("no reading in it".to_owned()));
    };
    on.place(msg)?;
    let value = per * num(&msg[name]);
    on.put(
        "reading",
        &rerun::Points3D::new([[0.0f32; 3]])
            .with_radii([0.04])
            .with_labels([format!("{value:.1} {unit}")])
            .with_show_labels(true)
            .with_colors([look.rgb()]),
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_covariance_gives_its_axes_and_their_turn() {
        // 4 along a line 30 degrees from x, 1 across it, none up.
        let (s, c) = std::f64::consts::FRAC_PI_6.sin_cos();
        let m = [
            [4.0 * c * c + s * s, 3.0 * s * c, 0.0],
            [3.0 * s * c, 4.0 * s * s + c * c, 0.0],
            [0.0, 0.0, 0.0],
        ];
        let (sizes, turn) = axes_of(m);
        let turned = Transform {
            translation: [0.0; 3],
            rotation: turn,
        };
        let longest = (0..3)
            .max_by(|a, b| sizes[*a].total_cmp(&sizes[*b]))
            .unwrap();
        assert!((sizes[longest] - 4.0).abs() < 1e-9, "{sizes:?}");
        let mut unit = [0.0; 3];
        unit[longest] = 1.0;
        let along = turned.apply(unit);
        assert!(
            (along[0].abs() - c).abs() < 1e-9 && (along[1].abs() - s).abs() < 1e-9,
            "{along:?}"
        );
        assert!((sizes.iter().sum::<f64>() - 5.0).abs() < 1e-9);
    }

    #[test]
    fn a_rotation_matrix_and_its_quaternion_agree() {
        for q in [
            [0.0, 0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.5, 0.5, 0.5, 0.5],
            [0.0, 0.8, 0.6, 0.0],
        ] {
            let t = Transform {
                translation: [0.0; 3],
                rotation: q,
            };
            let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|a| t.apply(a));
            let m = [0, 1, 2].map(|r| [0, 1, 2].map(|c| axes[c][r]));
            let back = of_matrix(&m);
            let same: f64 = back.iter().zip(&q).map(|(a, b)| a * b).sum();
            assert!(
                (same.abs() - 1.0).abs() < 1e-9,
                "{q:?} came back as {back:?}"
            );
        }
    }
}
