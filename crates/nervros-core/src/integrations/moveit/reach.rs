//! Where a hand gets to, from the robot's own model: the arm set to many poses spread evenly over
//! its joints' limits, and the place of the hand in each.
//!
//! No planner is asked, so a place can be judged from stances the robot has yet to walk to, many
//! at a time. It says what the arm's lengths and limits allow, not what stands in its way.

use super::srdf::Srdf;
use super::urdf::{Frame, Joint, Motion, dot};
use crate::mission::Reached;

/// The side of a cell, m.
const CELL_M: f32 = 0.05;
/// How many poses are tried: enough to fill the cells at the rim of an arm with seven joints.
const POSES: u32 = 400_000;
/// The steepest a hand may point up as it takes something (the sine of the angle): what it takes
/// stands on something, so it does not come from below.
const FROM_BELOW: f32 = 0.35;
/// A hand whose links lie this near its wrist says nothing of where it grips, m.
const NO_GRIP_M: f32 = 0.01;

/// Where the hand of one arm gets to.
#[derive(Clone, PartialEq)]
pub(crate) struct Workspace {
    /// The link the arm hangs from: the cells are in its frame.
    pub(crate) frame: String,
    /// Cells along each side of the cube round the frame's origin.
    side: usize,
    /// Whether the hand comes to each cell.
    cells: Vec<bool>,
}

impl std::fmt::Debug for Workspace {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Workspace")
            .field("frame", &self.frame)
            .field("side", &self.side)
            .finish_non_exhaustive()
    }
}

/// A joint of the chain as it is set.
enum Link<'m> {
    Still(Frame),
    /// Between `lower` and `lower + span`, moved on by `step` of the span from pose to pose.
    Moves {
        joint: &'m Joint,
        lower: f32,
        span: f32,
        step: f64,
    },
}

impl Workspace {
    /// The workspace of the arm `group`; none when the SRDF and the URDF do not give its chain.
    pub(crate) fn of(srdf: &Srdf, group: &str) -> Option<Self> {
        let model = &srdf.model;
        let base = srdf.base(group)?;
        let tip = srdf.tip(group)?;
        let links = links(&model.chain(&base, &tip)?);
        let grip = grip(srdf, group, &tip);
        // Every link stretched out: nothing is farther.
        let longest: f32 = links.iter().map(Link::length).sum::<f32>() + length(grip);
        let half = whole((longest / CELL_M).ceil());
        let side = 2 * half + 1;
        let mut cells = vec![false; side * side * side];
        let up = model.up_in(&base);
        for pose in 0..POSES {
            let hand = links
                .iter()
                .fold(Frame::IDENTITY, |at, link| at.then(&link.set(pose)));
            if dot(hand.rotate(grip), up) > FROM_BELOW * length(grip) {
                continue;
            }
            if let Some(cell) = cell(hand.apply(grip), side) {
                cells[cell] = true;
            }
        }
        Some(Self {
            frame: base,
            side,
            cells,
        })
    }

    /// How well the hand gets to `at`, in [`Self::frame`]: well where it gets to every cell
    /// round it too.
    pub(crate) fn reached(&self, at: [f64; 3]) -> Reached {
        let at = at.map(narrow);
        let around = [-CELL_M, 0.0, CELL_M];
        let mut got = 0;
        for dx in around {
            for dy in around {
                for dz in around {
                    let p = [at[0] + dx, at[1] + dy, at[2] + dz];
                    got += u32::from(cell(p, self.side).is_some_and(|c| self.cells[c]));
                }
            }
        }
        match got {
            27 => Reached::Well,
            0 => Reached::Not,
            _ => Reached::Barely,
        }
    }
}

impl Link<'_> {
    /// The link's end in its start, in pose `pose` of the spread.
    fn set(&self, pose: u32) -> Frame {
        match self {
            Self::Still(frame) => *frame,
            Self::Moves {
                joint,
                lower,
                span,
                step,
            } => joint.at(lower + span * narrow((f64::from(pose) * step + 0.5).fract())),
        }
    }

    /// The most it adds to the arm's length.
    fn length(&self) -> f32 {
        match self {
            Self::Still(frame) => length(frame.at),
            Self::Moves { joint, .. } => {
                let slide = match joint.motion {
                    Motion::Slides { lower, upper } => lower.abs().max(upper.abs()),
                    _ => 0.0,
                };
                length(joint.at(0.0).at) + slide
            }
        }
    }
}

/// The chain's joints with the steps that spread their poses evenly together: multiples of the
/// powers of a root, which leave no gaps however many joints there are (Roberts' R sequence).
fn links<'m>(chain: &[&'m Joint]) -> Vec<Link<'m>> {
    let moving = chain.iter().filter(|j| j.motion != Motion::Fixed).count();
    // The root of x^(n+1) = x + 1.
    let power = 1.0 / f64::from(u32::try_from(moving + 1).unwrap_or(u32::MAX));
    let mut root = 2.0_f64;
    for _ in 0..40 {
        root = (1.0 + root).powf(power);
    }
    let mut step = 1.0;
    chain
        .iter()
        .map(|joint| match joint.motion {
            Motion::Fixed => Link::Still(joint.at(0.0)),
            Motion::Turns { lower, upper } | Motion::Slides { lower, upper } => {
                step /= root;
                Link::Moves {
                    joint,
                    lower,
                    span: upper - lower,
                    step,
                }
            }
        })
        .collect()
}

/// Where the hand grips, in the frame of its `tip`: amid its links, or just ahead of the tip when
/// they say nothing.
fn grip(srdf: &Srdf, group: &str, tip: &str) -> [f32; 3] {
    let links: Vec<[f32; 3]> = srdf
        .hand_links(group)
        .iter()
        .filter_map(|link| Some(srdf.model.beside(tip, link)?.at))
        .collect();
    let share = 1.0 / count(links.len().max(1));
    let middle = links.iter().fold([0.0; 3], |sum: [f32; 3], link| {
        std::array::from_fn(|i| sum[i] + link[i] * share)
    });
    if length(middle) < NO_GRIP_M {
        return [NO_GRIP_M, 0.0, 0.0];
    }
    middle
}

/// The cell `at` lies in, in a cube of `side` cells round the origin.
fn cell(at: [f32; 3], side: usize) -> Option<usize> {
    let middle = count(side / 2);
    let mut out = 0;
    for v in at {
        let i = (v / CELL_M).round() + middle;
        if !(i >= 0.0 && i < count(side)) {
            return None;
        }
        out = out * side + whole(i);
    }
    Some(out)
}

/// A small count as a number.
fn count(n: usize) -> f32 {
    u16::try_from(n).map_or(f32::MAX, f32::from)
}

fn length(v: [f32; 3]) -> f32 {
    dot(v, v).sqrt()
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "metres and angles keep all the digits that matter here"
)]
fn narrow(v: f64) -> f32 {
    v as f32
}

#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "a count of cells, checked to be in range"
)]
fn whole(v: f32) -> usize {
    v as usize
}

#[cfg(test)]
mod tests {
    use super::super::urdf::tests::URDF;
    use super::*;

    const SRDF: &str = r#"<robot name="arm">
      <group name="arm"><chain base_link="torso" tip_link="palm"/></group>
      <group name="hand"><joint name="left_finger"/><joint name="right_finger"/></group>
      <end_effector name="gripper" parent_link="palm" group="hand" parent_group="arm"/>
    </robot>"#;

    #[test]
    fn a_hand_gets_as_far_as_its_arm_and_no_farther() {
        let srdf = Srdf::parse(SRDF).unwrap().with_urdf(URDF);
        let grip = grip(&srdf, "arm", "palm");
        assert!(
            (grip[0] - 0.1).abs() < 1e-6 && grip[1].abs() < 1e-6,
            "{grip:?}"
        );
        let space = Workspace::of(&srdf, "arm").unwrap();
        assert_eq!(space.frame, "torso");
        assert_eq!(space.reached([0.6, 0.0, 0.0]), Reached::Well);
        assert_eq!(space.reached([0.2, 0.6, 0.2]), Reached::Well);
        assert_eq!(
            space.reached([0.95, 0.0, 0.0]),
            Reached::Barely,
            "at the rim"
        );
        assert_eq!(space.reached([1.1, 0.0, 0.0]), Reached::Not);
        assert_eq!(space.reached([-0.6, 0.0, 0.0]), Reached::Not, "behind it");
        assert_eq!(space.reached([9.0, 0.0, 0.0]), Reached::Not);
        assert_eq!(Workspace::of(&srdf, "hand"), None);
    }

    #[test]
    fn an_arm_given_by_its_joints_or_links_gets_as_far_as_one_given_by_its_chain() {
        let of = |arm: &str| {
            let chain = r#"<chain base_link="torso" tip_link="palm"/>"#;
            let srdf = Srdf::parse(&SRDF.replace(chain, arm)).unwrap();
            Workspace::of(&srdf.with_urdf(URDF), "arm").unwrap()
        };
        let whole = of(r#"<chain base_link="torso" tip_link="palm"/>"#);
        let joints = r#"<joint name="pan"/><joint name="lift"/><joint name="elbow"/>"#;
        assert_eq!(of(joints), whole);
        let links = r#"<link name="shoulder"/><link name="upper"/><link name="fore"/>"#;
        assert_eq!(of(links), whole);
    }

    /// How a robot's arms fill: `REACH_URDF` and `REACH_SRDF` name its files.
    #[test]
    #[ignore = "prints one robot's workspace, for tuning"]
    fn a_robots_workspace() {
        let read = |name: &str| std::fs::read_to_string(std::env::var(name).unwrap()).unwrap();
        let srdf = Srdf::parse(&read("REACH_SRDF"))
            .unwrap()
            .with_urdf(&read("REACH_URDF"));
        for arm in srdf.arms() {
            let began = std::time::Instant::now();
            let Some(space) = Workspace::of(&srdf, &arm.name) else {
                continue;
            };
            println!(
                "{} in {} after {:?}, grip {:?}",
                arm.name,
                space.frame,
                began.elapsed(),
                grip(&srdf, &arm.name, &srdf.tip(&arm.name).unwrap()),
            );
            for z in [0.4, 0.2, 0.0, -0.2] {
                println!(" z {z}: x down from 0 to 0.8, y across from -0.6 to 0.6");
                for x in 0_i16..17 {
                    let x = f64::from(x) * f64::from(CELL_M);
                    let row: Vec<&str> = (-12_i16..=12)
                        .map(
                            |y| match space.reached([x, f64::from(y) * f64::from(CELL_M), z]) {
                                Reached::Well => "##",
                                Reached::Barely => "+ ",
                                Reached::Not => ". ",
                            },
                        )
                        .collect();
                    println!("  {x:.2} {}", row.join(" "));
                }
            }
        }
    }
}
