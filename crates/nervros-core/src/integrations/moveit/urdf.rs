//! The robot's URDF as far as its joints go: which link hangs from which, and how it moves.

use std::collections::BTreeMap;

/// A rigid frame: a rotation, row by row, then a translation, m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Frame {
    turn: [[f32; 3]; 3],
    pub(crate) at: [f32; 3],
}

impl Frame {
    pub(crate) const IDENTITY: Self = Self {
        turn: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        at: [0.0; 3],
    };

    /// From a URDF `origin`: `xyz`, and `rpy` about the fixed axes x, y and z.
    fn origin(xyz: [f32; 3], [roll, pitch, yaw]: [f32; 3]) -> Self {
        let turn = |axis, angle| Self::about(axis, angle).turn;
        let (x, y, z) = (
            turn([1.0, 0.0, 0.0], roll),
            turn([0.0, 1.0, 0.0], pitch),
            turn([0.0, 0.0, 1.0], yaw),
        );
        Self {
            turn: product(&z, &product(&y, &x)),
            at: xyz,
        }
    }

    /// A turn by `angle` about the unit vector `axis` (Rodrigues' formula).
    fn about(axis: [f32; 3], angle: f32) -> Self {
        let (sin, cos) = angle.sin_cos();
        let [x, y, z] = axis;
        let across = [[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]];
        let turn = std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                let same = if i == j { cos } else { 0.0 };
                same + sin * across[i][j] + (1.0 - cos) * axis[i] * axis[j]
            })
        });
        Self { turn, at: [0.0; 3] }
    }

    /// `self` then `next`, which is given in `self`.
    pub(crate) fn then(&self, next: &Self) -> Self {
        Self {
            turn: product(&self.turn, &next.turn),
            at: self.apply(next.at),
        }
    }

    /// The point `p` of this frame in its parent.
    pub(crate) fn apply(&self, p: [f32; 3]) -> [f32; 3] {
        let r = self.rotate(p);
        std::array::from_fn(|i| r[i] + self.at[i])
    }

    /// The parent in this frame.
    pub(crate) fn back(&self) -> Self {
        let turn = std::array::from_fn(|i| std::array::from_fn(|j| self.turn[j][i]));
        let mut out = Self { turn, at: [0.0; 3] };
        out.at = out.rotate(self.at).map(|v| -v);
        out
    }

    /// The direction `d` of this frame in its parent.
    pub(crate) fn rotate(&self, d: [f32; 3]) -> [f32; 3] {
        std::array::from_fn(|i| dot(self.turn[i], d))
    }
}

pub(crate) fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn product(a: &[[f32; 3]; 3], b: &[[f32; 3]; 3]) -> [[f32; 3]; 3] {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j])
    })
}

/// How a joint moves its child.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Motion {
    Fixed,
    /// About its axis, between two angles, rad.
    Turns {
        lower: f32,
        upper: f32,
    },
    /// Along its axis, between two offsets, m.
    Slides {
        lower: f32,
        upper: f32,
    },
}

/// One joint.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Joint {
    name: String,
    parent: String,
    /// The child in the parent with the joint at zero.
    origin: Frame,
    axis: [f32; 3],
    pub(crate) motion: Motion,
}

impl Joint {
    /// The child in the parent with the joint at `value`.
    pub(crate) fn at(&self, value: f32) -> Frame {
        match self.motion {
            Motion::Fixed => self.origin,
            Motion::Turns { .. } => self.origin.then(&Frame::about(self.axis, value)),
            Motion::Slides { .. } => self.origin.then(&Frame {
                at: self.axis.map(|a| a * value),
                ..Frame::IDENTITY
            }),
        }
    }
}

/// The robot's joints, each by the link it moves.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct Model {
    joints: BTreeMap<String, Joint>,
}

impl Model {
    /// Reads a URDF document; joints without a parent or a child are left out.
    ///
    /// # Errors
    ///
    /// The text is not XML.
    pub(crate) fn parse(text: &str) -> Result<Self, String> {
        let doc =
            roxmltree::Document::parse(text).map_err(|e| format!("the URDF is not XML: {e}"))?;
        let joints = doc
            .root_element()
            .children()
            .filter(|n| n.has_tag_name("joint"))
            .filter_map(joint)
            .collect();
        Ok(Self { joints })
    }

    /// The link that joint `name` moves.
    pub(crate) fn moved_by(&self, name: &str) -> Option<&str> {
        let mut joints = self.joints.iter();
        joints
            .find(|(_, joint)| joint.name == name)
            .map(|(link, _)| link.as_str())
    }

    /// The joints from `base` out to `tip`; none when `tip` does not hang from `base`.
    pub(crate) fn chain(&self, base: &str, tip: &str) -> Option<Vec<&Joint>> {
        let mut out = Vec::new();
        let mut link = tip;
        while link != base {
            let joint = self.joints.get(link)?;
            out.push(joint);
            // A loop in a broken URDF would never reach the base.
            if out.len() > self.joints.len() {
                return None;
            }
            link = &joint.parent;
        }
        out.reverse();
        Some(out)
    }

    /// The link that those of `links` on the way from the root out to `tip` hang from.
    pub(crate) fn hangs_from(&self, tip: &str, links: &[String]) -> Option<&str> {
        let (mut at, mut base) = (tip, None);
        // A loop in a broken URDF would never reach the root.
        for _ in 0..self.joints.len() {
            let Some(joint) = self.joints.get(at) else {
                break;
            };
            if links.iter().any(|link| link == at) {
                base = Some(joint.parent.as_str());
            }
            at = &joint.parent;
        }
        base
    }

    /// Where `link` is in the robot's root, with every joint at zero.
    fn at_rest(&self, link: &str) -> Frame {
        let mut above = Vec::new();
        let mut at = link;
        // A loop in a broken URDF would never reach the root.
        while let Some(joint) = self.joints.get(at)
            && above.len() < self.joints.len()
        {
            above.push(joint.at(0.0));
            at = &joint.parent;
        }
        above
            .iter()
            .rev()
            .fold(Frame::IDENTITY, |at, joint| at.then(joint))
    }

    /// Where `link` is in `tip` with every joint at zero; none when the robot lacks one.
    pub(crate) fn beside(&self, tip: &str, link: &str) -> Option<Frame> {
        let known = |link: &str| self.joints.contains_key(link);
        (known(tip) && known(link)).then(|| self.at_rest(tip).back().then(&self.at_rest(link)))
    }

    /// Which way is up in `link`, with every joint at zero and the robot's root upright.
    pub(crate) fn up_in(&self, link: &str) -> [f32; 3] {
        self.at_rest(link).back().rotate([0.0, 0.0, 1.0])
    }
}

/// A `joint` element, by the link it moves.
fn joint(node: roxmltree::Node<'_, '_>) -> Option<(String, Joint)> {
    let part = |name: &str| node.children().find(|c| c.has_tag_name(name));
    let link = |name: &str| part(name)?.attribute("link").map(str::to_owned);
    let vector = |name: &str, attribute: &str| -> Option<[f32; 3]> {
        let mut numbers = part(name)?.attribute(attribute)?.split_whitespace();
        let mut next = || {
            numbers
                .next()?
                .parse::<f32>()
                .ok()
                .filter(|n| n.is_finite())
        };
        Some([next()?, next()?, next()?])
    };
    // One without limits is taken to stand still, as its links still hang together; a side the
    // limits leave out is 0.
    let between = || {
        let limits = part("limit")?;
        let limit = |name: &str| {
            let given = limits.attribute(name).unwrap_or("0").trim();
            given.parse::<f32>().ok().filter(|l| l.is_finite())
        };
        Some((limit("lower")?, limit("upper")?))
    };
    let motion = match node.attribute("type")? {
        "revolute" => between().map(|(lower, upper)| Motion::Turns { lower, upper }),
        "prismatic" => between().map(|(lower, upper)| Motion::Slides { lower, upper }),
        "continuous" => Some(Motion::Turns {
            lower: -std::f32::consts::PI,
            upper: std::f32::consts::PI,
        }),
        _ => None,
    };
    let motion = motion.unwrap_or(Motion::Fixed);
    let axis = vector("axis", "xyz").unwrap_or([1.0, 0.0, 0.0]);
    let length = dot(axis, axis).sqrt();
    let joint = Joint {
        name: node.attribute("name").unwrap_or_default().to_owned(),
        parent: link("parent")?,
        origin: Frame::origin(
            vector("origin", "xyz").unwrap_or_default(),
            vector("origin", "rpy").unwrap_or_default(),
        ),
        axis: if length > 0.0 {
            axis.map(|a| a / length)
        } else {
            [1.0, 0.0, 0.0]
        },
        motion,
    };
    Some((link("child")?, joint))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// An arm of two links of 0.4 m that turns about z at its base and folds up and down at its
    /// shoulder and elbow, with a gripper of two fingers at its end.
    pub(crate) const URDF: &str = r#"<robot name="arm">
      <link name="torso"/><link name="shoulder"/><link name="upper"/><link name="fore"/><link name="palm"/>
      <joint name="mount" type="fixed"><origin xyz="0 0 0.9"/><parent link="base"/><child link="torso"/></joint>
      <joint name="pan" type="revolute"><parent link="torso"/><child link="shoulder"/><axis xyz="0 0 1"/>
        <limit lower="-1.6" upper="1.6"/></joint>
      <joint name="lift" type="revolute"><parent link="shoulder"/><child link="upper"/><axis xyz="0 1 0"/>
        <limit lower="-1.6" upper="1.6"/></joint>
      <joint name="elbow" type="revolute"><origin xyz="0.4 0 0"/><parent link="upper"/><child link="fore"/>
        <axis xyz="0 1 0"/><limit lower="0" upper="2.6"/></joint>
      <joint name="wrist" type="fixed"><origin xyz="0.4 0 0"/><parent link="fore"/><child link="palm"/></joint>
      <joint name="left_finger" type="prismatic"><origin xyz="0.1 0.02 0"/><parent link="palm"/>
        <child link="left_finger"/><axis xyz="0 1 0"/><limit lower="0" upper="0.04"/></joint>
      <joint name="right_finger" type="prismatic"><origin xyz="0.1 -0.02 0"/><parent link="palm"/>
        <child link="right_finger"/><axis xyz="0 -1 0"/><limit lower="0" upper="0.04"/></joint>
    </robot>"#;

    fn near(a: [f32; 3], b: [f32; 3]) -> bool {
        a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-5)
    }

    #[test]
    fn a_chain_places_its_tip() {
        let model = Model::parse(URDF).unwrap();
        let chain = model.chain("base", "palm").unwrap();
        assert_eq!(chain.len(), 5);
        let palm = |values: [f32; 5]| {
            chain
                .iter()
                .zip(values)
                .fold(Frame::IDENTITY, |at, (joint, v)| at.then(&joint.at(v)))
                .at
        };
        assert!(near(palm([0.0; 5]), [0.8, 0.0, 0.9]));
        let quarter = std::f32::consts::FRAC_PI_2;
        assert!(near(palm([0.0, quarter, 0.0, 0.0, 0.0]), [0.0, 0.8, 0.9]));
        assert!(near(palm([0.0, 0.0, 0.0, quarter, 0.0]), [0.4, 0.0, 0.5]));
        assert_eq!(model.chain("palm", "base"), None);
        assert!(near(model.up_in("palm"), [0.0, 0.0, 1.0]));
        assert!(near(
            model.beside("left_finger", "right_finger").unwrap().at,
            [0.0, -0.04, 0.0]
        ));
    }

    #[test]
    fn an_origins_angles_turn_about_the_fixed_axes() {
        let half = std::f32::consts::FRAC_PI_2;
        let frame = Frame::origin([1.0, 0.0, 0.0], [half, 0.0, half]);
        assert!(near(frame.apply([1.0, 0.0, 0.0]), [1.0, 1.0, 0.0]));
        assert!(near(frame.apply([0.0, 1.0, 0.0]), [1.0, 0.0, 1.0]));
        assert!(
            near(frame.back().rotate([0.0, 0.0, 1.0]), [0.0, 1.0, 0.0]),
            "its y points up"
        );
    }
}
