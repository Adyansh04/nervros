//! What Nav2's goals and messages ask of the base, as the keep-out checks read them.

use serde_json::Value;

use super::shapes;

/// Where a goal or message of some type sends the base.
#[derive(Debug, PartialEq)]
pub(crate) enum Destinations<'a> {
    /// The stamped poses it goes to, or plans a path to, and the frame of one that names none.
    Poses(Vec<&'a Value>, &'a str),
    /// A move with no pose on the map to read, relative to where the robot stands or given in
    /// another way, which only a mission step can check against the zones.
    Unchecked,
    /// Not a move of the base.
    Elsewhere,
}

/// Where a goal or message of type `ty` with this payload sends the base: Nav2's pose goals and
/// paths, and a pose published for Nav2 to go to.
pub(crate) fn destinations<'a>(ty: &str, payload: &'a Value) -> Destinations<'a> {
    fn one(pose: &Value) -> Destinations<'_> {
        Destinations::Poses(vec![pose], "")
    }
    fn all(list: &Value) -> Destinations<'_> {
        let frame = list["header"]["frame_id"].as_str().unwrap_or_default();
        Destinations::Poses(shapes::poses(list).iter().collect(), frame)
    }
    match ty {
        "nav2_msgs/action/NavigateToPose" => one(&payload["pose"]),
        "nav2_msgs/action/ComputePathToPose" => one(&payload["goal"]),
        "nav2_msgs/action/NavigateThroughPoses" | "nav2_msgs/action/FollowWaypoints" => {
            all(&payload["poses"])
        }
        "nav2_msgs/action/ComputePathThroughPoses" => all(&payload["goals"]),
        "nav2_msgs/action/FollowPath" => all(&payload["path"]),
        // By pose only: a route's node ids mean nothing without its graph.
        "nav2_msgs/action/ComputeRoute" | "nav2_msgs/action/ComputeAndTrackRoute"
            if payload["use_poses"].as_bool() == Some(true) =>
        {
            one(&payload["goal"])
        }
        "geometry_msgs/msg/PoseStamped" => one(payload),
        "nav2_msgs/action/DriveOnHeading"
        | "nav2_msgs/action/BackUp"
        | "nav2_msgs/action/AssistedTeleop"
        | "nav2_msgs/action/ComputeRoute"
        | "nav2_msgs/action/ComputeAndTrackRoute"
        | "nav2_msgs/action/FollowGPSWaypoints"
        | "nav2_msgs/action/FollowObject"
        | "nav2_msgs/action/DockRobot"
        | "nav2_msgs/action/UndockRobot" => Destinations::Unchecked,
        _ => Destinations::Elsewhere,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn each_nav2_goal_names_where_it_sends_the_base() {
        let goal = json!({"pose": {"header": {"frame_id": "map"}}});
        assert_eq!(
            destinations("nav2_msgs/action/NavigateToPose", &goal),
            Destinations::Poses(vec![&goal["pose"]], "")
        );
        let stops = json!([{"pose": {}}, {"pose": {}}]);
        let named = json!({"header": {"frame_id": "odom"}, "goals": stops});
        let path = json!({"header": {"frame_id": "odom"}, "poses": stops});
        for (ty, goal, frame) in [
            ("FollowWaypoints", json!({"poses": stops}), ""),
            ("NavigateThroughPoses", json!({"poses": stops}), ""),
            ("NavigateThroughPoses", json!({"poses": named}), "odom"),
            ("ComputePathThroughPoses", json!({"goals": named}), "odom"),
            ("FollowPath", json!({"path": path}), "odom"),
        ] {
            assert_eq!(
                destinations(&format!("nav2_msgs/action/{ty}"), &goal),
                Destinations::Poses(vec![&stops[0], &stops[1]], frame),
                "{ty}"
            );
        }
        assert_eq!(
            destinations("nav2_msgs/action/BackUp", &json!({})),
            Destinations::Unchecked
        );
        let by_pose = json!({"use_poses": true, "goal": {"header": {"frame_id": "map"}}});
        assert_eq!(
            destinations("nav2_msgs/action/ComputeAndTrackRoute", &by_pose),
            Destinations::Poses(vec![&by_pose["goal"]], "")
        );
        for ty in [
            "ComputeRoute",
            "FollowGPSWaypoints",
            "FollowObject",
            "AssistedTeleop",
        ] {
            assert_eq!(
                destinations(&format!("nav2_msgs/action/{ty}"), &json!({"goal_id": 3})),
                Destinations::Unchecked,
                "{ty}"
            );
        }
        assert_eq!(
            destinations("nav2_msgs/action/Spin", &json!({})),
            Destinations::Elsewhere
        );
    }
}
