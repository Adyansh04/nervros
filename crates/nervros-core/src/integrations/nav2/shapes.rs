//! Nav2's requests whose shape differs between ROS 2 distributions, made as the installed Nav2
//! takes them, and lists of poses read in any shape.

use serde_json::{Value, json};

use super::motion::THROUGH_POSES;
use crate::integrations::stamped;
use crate::tools::{SchemaPart, SchemaSource};

const GET_COST: &str = "nav2_msgs/srv/GetCost";
const GET_COSTS: &str = "nav2_msgs/srv/GetCosts";

/// The shapes the installed Nav2 takes: both changed in ROS 2 Kilted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Shapes {
    /// A route's poses go in a `nav_msgs/Goals`, not as a bare list.
    goals: bool,
    /// A costmap is asked for the costs at some poses, not for the cost at a point.
    costs: bool,
}

impl Shapes {
    /// As the installed interfaces have them; the older ones for a Nav2 whose interfaces are not
    /// installed.
    pub(super) fn installed(schemas: &dyn SchemaSource) -> Self {
        let route = schemas.schema(THROUGH_POSES.1, SchemaPart::Goal, &[]);
        Self {
            goals: route.is_ok_and(|goal| goal["properties"]["poses"]["type"] == "object"),
            costs: schemas.schema(GET_COSTS, SchemaPart::Request, &[]).is_ok(),
        }
    }

    /// A goal to go through `poses` in order.
    pub(super) fn route(self, poses: Vec<Value>) -> Value {
        let mut list = Value::Array(poses);
        if self.goals {
            list = json!({"goals": list});
        }
        json!({"poses": list, "behavior_tree": ""})
    }

    /// The type of a costmap's `get_cost` service, and its request for the cost at a point of
    /// `frame`.
    pub(super) fn cost_at(self, frame: &str, (x, y): (f64, f64)) -> (&'static str, Value) {
        if self.costs {
            let poses = [stamped(frame, x, y, 0.0)];
            (GET_COSTS, json!({"use_footprint": false, "poses": poses}))
        } else {
            let point = json!({"use_footprint": false, "x": x, "y": y, "theta": 0.0});
            (GET_COST, point)
        }
    }

    /// The same for several points: a request for all of them, or one for each.
    pub(super) fn costs_at(self, frame: &str, points: &[(f64, f64)]) -> Vec<(&'static str, Value)> {
        if !self.costs {
            return points.iter().map(|p| self.cost_at(frame, *p)).collect();
        }
        let poses = points.iter().map(|(x, y)| stamped(frame, *x, *y, 0.0));
        let poses = poses.collect::<Vec<_>>();
        vec![(GET_COSTS, json!({"use_footprint": false, "poses": poses}))]
    }
}

/// The cost a costmap's answer gives for the one point asked for, below 0 for a point off it; none
/// when the answer holds none.
pub(super) fn cost_in(answer: &Value) -> Option<f64> {
    // `GetCost` says -1 itself, where `GetCosts` gives a lethal cost and says that it failed.
    if answer["success"] == false {
        return Some(-1.0);
    }
    answer["cost"].as_f64().or(answer["costs"][0].as_f64())
}

/// The costs an answer to one of [`Shapes::costs_at`]'s requests gives, a point off the costmap's
/// below 0 or lethal.
pub(super) fn costs_in(answer: &Value) -> Vec<f64> {
    let several = answer["costs"].as_array();
    several.map_or_else(
        || answer["cost"].as_f64().into_iter().collect(),
        |costs| costs.iter().filter_map(Value::as_f64).collect(),
    )
}

/// The poses of a list: a bare one, a `nav_msgs/Goals` or a `nav_msgs/Path`.
pub(super) fn poses(list: &Value) -> &[Value] {
    let inner = [list, &list["goals"], &list["poses"]];
    inner
        .into_iter()
        .find_map(Value::as_array)
        .map_or(&[], Vec::as_slice)
}

/// A route goal through the last `left` of its poses only, at least one.
pub(super) fn last_of(mut route: Value, left: usize) -> Value {
    let list = &mut route["poses"];
    let list = if list.is_object() {
        &mut list["goals"]
    } else {
        list
    };
    if let Some(poses) = list.as_array_mut() {
        poses.drain(..poses.len().saturating_sub(left.max(1)));
    }
    route
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;

    /// The interfaces of a distribution before Kilted, or from it on.
    pub(crate) struct Distribution {
        pub(crate) kilted: bool,
    }

    impl SchemaSource for Distribution {
        fn schema(&self, ty: &str, _: SchemaPart, _: &[String]) -> Result<Value, String> {
            let poses = if self.kilted { "object" } else { "array" };
            match ty {
                _ if ty == THROUGH_POSES.1 => Ok(json!({"properties": {"poses": {"type": poses}}})),
                GET_COSTS if self.kilted => Ok(json!({"type": "object"})),
                _ => Err(format!("unknown interface `{ty}`")),
            }
        }
    }

    pub(crate) fn before_and_after() -> [Shapes; 2] {
        [false, true].map(|kilted| Shapes::installed(&Distribution { kilted }))
    }

    #[test]
    fn several_costs_are_asked_for_at_once_where_nav2_can() {
        let points = [(1.0, 2.0), (3.0, 4.0)];
        let [older, newer] = before_and_after().map(|s| s.costs_at("map", &points));
        assert_eq!(older.len(), 2);
        assert_eq!((older[1].0, &older[1].1["x"]), (GET_COST, &json!(3.0)));
        assert_eq!(newer.len(), 1);
        assert_eq!(newer[0].1["poses"][1]["pose"]["position"]["y"], 4.0);
        assert_eq!(costs_in(&json!({"cost": -1.0})), [-1.0]);
        let failed = json!({"costs": [0.0, 254.0], "success": false});
        assert_eq!(costs_in(&failed), [0.0, 254.0]);
        assert!(costs_in(&json!({})).is_empty());
    }

    #[test]
    fn a_route_goes_in_the_shape_the_installed_nav2_takes() {
        let stops = || vec![json!(1), json!(2), json!(3)];
        let [older, newer] = before_and_after().map(|s| s.route(stops()));
        assert_eq!(older, json!({"poses": [1, 2, 3], "behavior_tree": ""}));
        assert_eq!(newer["poses"], json!({"goals": [1, 2, 3]}));
        for route in [older, newer] {
            assert_eq!(poses(&route["poses"]), stops());
            let rest = last_of(route.clone(), 2);
            assert_eq!(poses(&rest["poses"]), [json!(2), json!(3)]);
            assert_eq!(rest["poses"].is_object(), route["poses"].is_object());
            assert_eq!(poses(&last_of(route.clone(), 0)["poses"]), [json!(3)]);
            assert_eq!(last_of(route.clone(), 9), route);
        }
        assert_eq!(poses(&json!({"header": {}, "poses": [4]})), [json!(4)]);
        assert!(poses(&Value::Null).is_empty());
    }

    #[test]
    fn a_cost_is_asked_for_in_the_shape_the_installed_nav2_takes() {
        let [older, newer] = before_and_after().map(|s| s.cost_at("map", (1.0, 2.0)));
        assert_eq!((older.0, &older.1["y"]), (GET_COST, &json!(2.0)));
        assert_eq!(newer.0, GET_COSTS);
        let pose = &newer.1["poses"][0];
        assert_eq!(pose["header"]["frame_id"], "map");
        assert_eq!(pose["pose"]["position"]["y"], 2.0);

        assert_eq!(cost_in(&json!({"cost": 40.0})), Some(40.0));
        assert_eq!(cost_in(&json!({"cost": -1.0})), Some(-1.0));
        assert_eq!(
            cost_in(&json!({"costs": [40.0], "success": true})),
            Some(40.0)
        );
        let off = json!({"costs": [254.0], "success": false});
        assert_eq!(cost_in(&off), Some(-1.0));
        assert_eq!(cost_in(&json!({"costs": [], "success": true})), None);
    }
}
