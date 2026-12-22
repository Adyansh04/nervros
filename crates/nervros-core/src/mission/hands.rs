//! The robot's hands by name, and what each holds.

use std::collections::BTreeMap;

use serde::Deserialize;
use serde_json::Value;

/// What a hand holds when the executor cannot say: after a pick that was cut off, it trusts the
/// hand again only once a place with it succeeds.
pub const UNKNOWN_HELD: &str = "something unknown";

/// The field of `RobotState` that says what a hand holds: `holding_left` or `holding_right`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Side {
    /// `holding_left`.
    Left,
    /// `holding_right`.
    Right,
}

impl Side {
    fn name(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
        }
    }
}

/// A robot's hands, by the names its skills' arguments, goals and reports use: `left` and `right`
/// unless `[mission] hands` names others, such as a single arm's `gripper`.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(try_from = "BTreeMap<String, Side>")]
pub struct Hands(BTreeMap<String, Side>);

impl Default for Hands {
    fn default() -> Self {
        Self(
            [Side::Left, Side::Right]
                .map(|s| (s.name().to_owned(), s))
                .into(),
        )
    }
}

impl TryFrom<BTreeMap<String, Side>> for Hands {
    type Error = String;

    fn try_from(hands: BTreeMap<String, Side>) -> Result<Self, String> {
        let sides: std::collections::BTreeSet<Side> = hands.values().copied().collect();
        if hands.is_empty() || sides.len() < hands.len() {
            return Err(
                "`hands` names one hand or two, each with its own side of `RobotState`, such as \
                 { gripper = \"right\" }"
                    .to_owned(),
            );
        }
        if hands.keys().any(|name| name.trim().is_empty()) {
            return Err("a hand in `hands` has no name".to_owned());
        }
        Ok(Self(hands))
    }
}

impl Hands {
    /// Their names, in order.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.0.keys().map(String::as_str)
    }

    /// What a `RobotState` (as JSON) says hand `name` holds: an object id, [`UNKNOWN_HELD`], or
    /// empty for nothing. `None` for a hand the robot does not have, or a state not heard.
    ///
    /// The executor leaves the field empty for a hand it is not sure of and says so in `message`,
    /// as "<hand> hand unknown".
    #[must_use]
    pub fn held(&self, state: &Value, name: &str) -> Option<String> {
        let side = self.0.get(name)?.name();
        let held = state[format!("holding_{side}")].as_str()?;
        let message = state["message"].as_str().unwrap_or_default();
        let unknown = |hand: &str| message.contains(&format!("{hand} hand unknown"));
        Some(if held.is_empty() && (unknown(name) || unknown(side)) {
            UNKNOWN_HELD.to_owned()
        } else {
            held.to_owned()
        })
    }

    /// What each hand holds by `state`, as [`Self::held`] reads it; nothing by a state not heard.
    pub fn all<'h>(&'h self, state: &'h Value) -> impl Iterator<Item = (&'h str, String)> {
        self.names()
            .map(|name| (name, self.held(state, name).unwrap_or_default()))
    }

    /// The hand of the arm or hand group `group`: the one its name holds, as `right_arm` does, or
    /// else the one on the right, or the only one.
    #[must_use]
    pub fn of_group(&self, group: &str) -> &str {
        let right = |(_, side): &(&String, &Side)| **side == Side::Right;
        self.names()
            .find(|name| group.contains(name))
            .or_else(|| self.0.iter().find(right).map(|(name, _)| name.as_str()))
            .or_else(|| self.names().next())
            .unwrap_or_default()
    }
}

/// A hand in words: "left hand", or a name of its own such as "gripper" as it is.
#[must_use]
pub fn in_words(name: &str) -> String {
    match name {
        "left" | "right" => format!("{name} hand"),
        other => other.replace('_', " "),
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    fn hands(text: &str) -> Result<Hands, toml::de::Error> {
        #[derive(Deserialize)]
        struct Config {
            hands: Hands,
        }
        toml::from_str::<Config>(text).map(|c| c.hands)
    }

    #[test]
    fn a_state_says_what_each_hand_holds_and_which_it_is_not_sure_of() {
        let state = json!({"holding_left": "", "holding_right": "O17",
                           "message": "idle; left hand unknown (it may hold something)"});
        let two = Hands::default();
        let held: Vec<(&str, String)> = two.all(&state).collect();
        assert_eq!(
            held,
            [
                ("left", UNKNOWN_HELD.to_owned()),
                ("right", "O17".to_owned())
            ]
        );
        assert_eq!(two.held(&state, "gripper"), None);
        assert_eq!(two.held(&Value::Null, "right"), None);
    }

    #[test]
    fn one_gripper_goes_by_its_own_name() {
        let one = hands("hands = { gripper = \"right\" }").unwrap();
        let state = json!({"holding_left": "", "holding_right": "O17", "message": ""});
        assert_eq!(one.held(&state, "gripper").as_deref(), Some("O17"));
        assert_eq!(one.held(&state, "right"), None);
        for said in ["gripper hand unknown", "right hand unknown"] {
            let state = json!({"holding_right": "", "message": said});
            assert_eq!(one.held(&state, "gripper").as_deref(), Some(UNKNOWN_HELD));
        }
        assert_eq!(in_words("gripper"), "gripper");
        assert_eq!(in_words("left"), "left hand");
    }

    #[test]
    fn a_group_has_the_hand_its_name_holds() {
        let two = Hands::default();
        assert_eq!(two.of_group("left_arm"), "left");
        assert_eq!(two.of_group("right_hand"), "right");
        assert_eq!(two.of_group("manipulator"), "right");
        let one = hands("hands = { gripper = \"left\" }").unwrap();
        assert_eq!(one.of_group("manipulator"), "gripper");
    }

    #[test]
    fn hands_need_names_and_a_side_each() {
        for wrong in [
            "hands = {}",
            "hands = { a = \"left\", b = \"left\" }",
            "hands = { a = \"left\", b = \"right\", c = \"right\" }",
            "hands = { \" \" = \"left\" }",
            "hands = { a = \"middle\" }",
        ] {
            assert!(hands(wrong).is_err(), "{wrong}");
        }
    }
}
