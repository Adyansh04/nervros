//! Where a tool's arguments point on the map, and where to stand for what they name.

use nervros_ros::{RobotPort, RosError, Transform};
use serde_json::{Value, json};

use super::READ_WAIT;
use crate::places::Places;
use crate::profile::{Profile, WorldConfig};
use crate::text;

/// How far from an object's box to stand when the world model does not say where.
const BESIDE_M: f64 = 0.5;
/// The world model's state for an object it removed (`WorldObject.STATE_REMOVED`).
const REMOVED_STATE: u64 = 2;

/// What arguments are looked up in: the profile, the named places, and the robot whose world model
/// answers.
pub(crate) type Known<'a> = (&'a Profile, &'a Places, &'a dyn RobotPort);

/// A point on the map a tool was asked about, and what it is.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Spot {
    /// In the map frame, metres.
    pub(crate) x: f64,
    /// In the map frame, metres.
    pub(crate) y: f64,
    /// Which way to face there, when it matters.
    pub(crate) yaw: Option<f64>,
    /// What it is, for the operator: a place's or room's name, an object's label.
    pub(crate) what: String,
}

/// A room or an object of the world model.
struct Thing {
    id: String,
    centre: (f64, f64),
    /// How far an object's box reaches from its centre, m; none for a room.
    reach_m: Option<f64>,
    what: String,
}

enum Named {
    /// A named place, or a point: somewhere to stand as it is.
    Spot(Spot),
    Thing(Thing),
}

/// The spot `args` name: `place` (a named place), `room` (an id or name), `object` (an id) or `x`
/// and `y` (and `yaw`) on the map. A room's or an object's is its centre, which may be occupied;
/// [`stand_at`] is where to go for it.
///
/// # Errors
///
/// None of them, or one that names nothing known, in words for the model.
pub(crate) async fn locate(args: &Value, known: Known<'_>) -> Result<Spot, String> {
    Ok(match named(args, known).await? {
        Named::Spot(spot) => spot,
        Named::Thing(thing) => Spot {
            x: thing.centre.0,
            y: thing.centre.1,
            yaw: None,
            what: thing.what,
        },
    })
}

/// Where to stand for what `args` name, as [`locate`] reads them: at a place or point itself, and
/// for a room or an object where the world model says a robot can. Without its answer that is a
/// room's centre, and beside an object, on the side toward `from`.
///
/// # Errors
///
/// As [`locate`].
pub(crate) async fn stand_at(
    args: &Value,
    known: Known<'_>,
    from: Option<(f64, f64)>,
) -> Result<Spot, String> {
    let thing = match named(args, known).await? {
        Named::Spot(spot) => return Ok(spot),
        Named::Thing(thing) => thing,
    };
    let (profile, _, robot) = known;
    let service = profile.world.as_ref().and_then(|w| w.approach.as_deref());
    let approach = match service {
        Some(service) => approach(robot, service, profile.named_to_world(), &thing.id).await,
        None => None,
    };
    let (x, y, yaw) = match (approach, thing.reach_m) {
        // A room is faced along the way there, which the caller knows.
        (Some((x, y, _)), None) => (x, y, None),
        (Some((x, y, yaw)), Some(_)) => (x, y, Some(yaw)),
        (None, None) => (thing.centre.0, thing.centre.1, None),
        (None, Some(reach_m)) => {
            let (x, y, yaw) = beside(thing.centre, reach_m + BESIDE_M, from);
            (x, y, Some(yaw))
        }
    };
    let what = thing.what;
    Ok(Spot { x, y, yaw, what })
}

/// Where the world model has the robot stand for the room `id`: for one it cannot stand in, a spot
/// before it; `None` when it knows none.
pub(crate) async fn before(
    profile: &Profile,
    robot: &dyn RobotPort,
    id: &str,
) -> Option<(f64, f64)> {
    let service = profile.world.as_ref()?.approach.as_deref()?;
    let (x, y, _) = approach(robot, service, profile.named_to_world(), id).await?;
    Some((x, y))
}

/// Where the world model says the robot it calls `asker` can stand for room or object `id`, facing
/// it; `None` when it knows no such spot or does not answer.
async fn approach(
    robot: &dyn RobotPort,
    service: &str,
    asker: &str,
    id: &str,
) -> Option<(f64, f64, f64)> {
    let request = json!({"target": id, "room": "", "standoff": 0.0, "robot": asker});
    match robot
        .call(service, WorldConfig::APPROACH_TYPE, request, READ_WAIT)
        .await
    {
        Ok(reply) if reply["success"].as_bool() == Some(true) => {
            Transform::from_pose(&reply["pose"]["pose"]).map(|t| t.planar())
        }
        Ok(reply) => {
            tracing::debug!(id, why = text(&reply, "message"), "nowhere to stand for it");
            None
        }
        Err(e) => {
            tracing::debug!(id, error = %e, "the world model did not say where to stand");
            None
        }
    }
}

/// `off_m` from `centre` on the side toward `from`, facing it.
fn beside((cx, cy): (f64, f64), off_m: f64, from: Option<(f64, f64)>) -> (f64, f64, f64) {
    let (fx, fy) = from.unwrap_or((cx - 1.0, cy));
    let (dx, dy) = (fx - cx, fy - cy);
    let d = dx.hypot(dy).max(1e-6);
    (cx + dx / d * off_m, cy + dy / d * off_m, (-dy).atan2(-dx))
}

async fn named(args: &Value, (profile, places, robot): Known<'_>) -> Result<Named, String> {
    let given = |key: &str| Some(text(args, key).trim()).filter(|v| !v.is_empty());
    let all = places.all();
    let known = |name: &str| crate::places::find(&all, name).cloned();
    // A model gives a place's name as an object as often as not.
    let place = given("place").or_else(|| given("object").filter(|o| known(o).is_some()));
    if let Some(place) = place {
        return known(place)
            .map(|p| {
                Named::Spot(Spot {
                    x: p.pose.x,
                    y: p.pose.y,
                    yaw: Some(p.pose.yaw),
                    what: p.name,
                })
            })
            .ok_or_else(|| format!("`{place}` is not a known place; list_places names them"));
    }
    let world = profile.world.as_ref();
    // A world model that does not answer is not one without the room or the object.
    let silent = |e: RosError| format!("the world model did not answer: {e}");
    match (given("room"), given("object")) {
        (Some(_), Some(_)) => Err("say a room or an object, not both".to_owned()),
        (Some(name), None) => {
            let Some(topic) = world.and_then(|w| w.rooms.as_ref()) else {
                return Err("this robot has no world model with rooms".to_owned());
            };
            let rooms = robot
                .latest(&topic.topic, &topic.msg_type, READ_WAIT)
                .await
                .map_err(silent)?;
            room(&rooms, name).map(Named::Thing)
        }
        (None, Some(id)) => {
            let Some(topic) = world.and_then(|w| w.objects.as_ref()) else {
                return Err("this robot has no world model with objects".to_owned());
            };
            let objects = robot
                .latest(&topic.topic, &topic.msg_type, READ_WAIT)
                .await
                .map_err(silent)?;
            object(&objects, id, robot.ros_now_s()).map(Named::Thing)
        }
        (None, None) => match (args["x"].as_f64(), args["y"].as_f64()) {
            (Some(x), Some(y)) if x.is_finite() && y.is_finite() => Ok(Named::Spot(Spot {
                x,
                y,
                yaw: args["yaw"].as_f64().filter(|v| v.is_finite()),
                what: format!("({x:.2}, {y:.2})"),
            })),
            _ => Err("say where: a place, a room, an object, or x and y on the map".to_owned()),
        },
    }
}

/// The room of the world model's `rooms` that `name` is the id, name or type of.
fn room(rooms: &Value, name: &str) -> Result<Thing, String> {
    let found = rooms["rooms"].as_array().into_iter().flatten().find(|r| {
        ["id", "name", "type"]
            .iter()
            .any(|k| crate::places::same_words(text(r, k), name))
    });
    let Some(found) = found else {
        return Err(format!(
            "the world model has no room `{name}`; list_places names them"
        ));
    };
    Ok(Thing {
        id: text(found, "id").to_owned(),
        centre: xy(&found["centroid"])
            .ok_or_else(|| format!("the world model gives `{name}` no centre"))?,
        reach_m: None,
        what: crate::places::room_label(found).unwrap_or(name).to_owned(),
    })
}

/// Object `id` of the world model's `objects`. `now_s` is on the robot's ROS clock, as the world
/// model's stamps are.
fn object(objects: &Value, id: &str, now_s: f64) -> Result<Thing, String> {
    let found = objects["objects"]
        .as_array()
        .into_iter()
        .flatten()
        .find(|o| o["id"].as_str() == Some(id));
    let Some(found) = found else {
        return Err(format!(
            "the world model has no object `{id}`; find_objects gives ids"
        ));
    };
    if found["state"].as_u64() == Some(REMOVED_STATE) {
        return Err(format!(
            "the world model removed `{id}`: it is no longer there; find_objects gives ids"
        ));
    }
    if !text(found, "held_by").is_empty() {
        return Err(format!("`{id}` is in a robot's hand: it stands nowhere"));
    }
    let centre = xy(&found["pose"]["position"])
        .ok_or_else(|| format!("`{id}` has no position in the world model"))?;
    let (size_x, size_y) = xy(&found["size"]).unwrap_or_default();
    let label = Some(text(found, "label"))
        .filter(|l| !l.is_empty())
        .unwrap_or(id);
    // Where it was when last seen: an old sighting says so.
    let seen_s = crate::stamp_s(&found["last_seen"]);
    let age_h = (now_s - seen_s) / 3600.0;
    let what = if seen_s > 0.0 && age_h >= 1.0 {
        format!("{label}, as last seen {age_h:.0} h ago")
    } else {
        label.to_owned()
    };
    Ok(Thing {
        id: id.to_owned(),
        centre,
        reach_m: Some(size_x.hypot(size_y) / 2.0),
        what,
    })
}

fn xy(at: &Value) -> Option<(f64, f64)> {
    at["x"].as_f64().zip(at["y"].as_f64())
}

#[cfg(test)]
mod tests {
    use nervros_ros::fake::FakeRobot;

    use super::*;

    fn profile(approach: &str) -> Profile {
        let toml = format!(
            r#"
            [robot]
            name = "t"
            [world]
            rooms = {{ topic = "/rooms", type = "canopy_msgs/msg/RoomArray" }}
            objects = {{ topic = "/objects", type = "canopy_msgs/msg/WorldObjectArray" }}
            {approach}
            [[place]]
            name = "desk_tray"
            pose = {{ x = 5.0, y = -4.0, yaw = 0.5 }}
            [models]
            file = "m.toml"
            "#
        );
        Profile::from_toml(&toml, std::path::Path::new("nervros.toml")).unwrap()
    }

    /// A world model that knows where to stand for the meeting room and the table, but not for the
    /// office or the shelf.
    fn robot() -> FakeRobot {
        let at = |x: f64, y: f64| json!({"position": {"x": x, "y": y}});
        FakeRobot::new()
            .with_topic(
                "/rooms",
                json!({"rooms": [
                    {"id": "R1", "type": "meeting room", "centroid": {"x": 5.0, "y": 6.0}},
                    {"id": "R2", "type": "office", "centroid": {"x": 1.0, "y": 2.0}},
                ]}),
            )
            .with_topic(
                "/objects",
                json!({"objects": [
                    {"id": "O1", "label": "table", "pose": at(4.0, 0.0), "size": {"x": 1.2, "y": 1.6}},
                    {"id": "O2", "label": "shelf", "pose": at(4.0, 0.0), "size": {"x": 1.2, "y": 1.6}},
                    {"id": "O3", "label": "mug", "pose": at(0.3, 0.0), "held_by": "robot"},
                    {"id": "O4", "label": "box", "pose": at(2.0, 0.0), "state": 2},
                ]}),
            )
            .with_service("/approach", |request| {
                let (x, y, yaw) = match request["target"].as_str() {
                    Some("R1") => (4.0, 5.0, 1.0),
                    Some("O1") => (4.0, 1.5, -1.5),
                    _ => return Ok(json!({"success": false, "message": "no reachable spot"})),
                };
                let pose = Transform::from_yaw([x, y, 0.0], yaw).to_pose();
                Ok(json!({"success": true, "pose": {"pose": pose}}))
            })
    }

    async fn stand(approach: &str, args: Value) -> Result<(f64, f64, Option<f64>), String> {
        let (profile, robot) = (profile(approach), robot());
        let places = Places::new(&profile, None);
        let spot = stand_at(&args, (&profile, &places, &robot), Some((0.0, 0.0))).await?;
        let round = |v: f64| (v * 1e3).round() / 1e3;
        Ok((round(spot.x), round(spot.y), spot.yaw.map(round)))
    }

    const APPROACH: &str = r#"approach = "/approach""#;

    #[tokio::test]
    async fn a_robot_stands_where_the_world_model_says_it_can() {
        let room = json!({"room": "meeting room"});
        let table = json!({"object": "O1"});
        assert_eq!(stand(APPROACH, room).await, Ok((4.0, 5.0, None)));
        assert_eq!(stand(APPROACH, table).await, Ok((4.0, 1.5, Some(-1.5))));
    }

    #[tokio::test]
    async fn one_of_several_robots_asks_by_the_name_the_world_model_has_for_it() {
        let named = format!("{APPROACH}\nrobot = \"lifter\"");
        for (extra, name) in [(APPROACH, ""), (named.as_str(), "lifter")] {
            let (profile, robot) = (profile(extra), robot());
            let places = Places::new(&profile, None);
            let args = json!({"object": "O1"});
            let spot = stand_at(&args, (&profile, &places, &robot), None).await;
            assert!(spot.is_ok(), "{spot:?}");
            assert_eq!(robot.calls()[0].1["robot"], name);
        }
    }

    #[tokio::test]
    async fn without_a_known_spot_it_stands_in_the_middle_of_a_room_and_beside_an_object() {
        let not_running = r#"approach = "/nobody""#;
        // A box of 1.2 by 1.6 m reaches 1 m from its centre.
        let beside = Ok((2.5, 0.0, Some(0.0)));
        for (approach, room, middle, object) in [
            (APPROACH, "office", (1.0, 2.0, None), "O2"),
            (not_running, "R1", (5.0, 6.0, None), "O1"),
            ("", "R1", (5.0, 6.0, None), "O1"),
        ] {
            let args = json!({"room": room});
            assert_eq!(stand(approach, args).await, Ok(middle), "{approach} {room}");
            let args = json!({"object": object});
            assert_eq!(stand(approach, args).await, beside, "{approach} {object}");
        }
    }

    #[tokio::test]
    async fn a_thing_itself_is_its_centre() {
        let (profile, robot) = (profile(APPROACH), robot());
        let places = Places::new(&profile, None);
        let known = (&profile, places.as_ref(), &robot as &dyn RobotPort);
        for (args, at) in [
            (json!({"room": "R1"}), (5.0, 6.0)),
            (json!({"object": "O1"}), (4.0, 0.0)),
        ] {
            let spot = locate(&args, known).await.unwrap();
            assert_eq!((spot.x, spot.y, spot.yaw), (at.0, at.1, None));
        }
    }

    #[tokio::test]
    async fn a_place_named_as_an_object_is_the_place() {
        let args = json!({"object": "desk tray"});
        assert_eq!(stand(APPROACH, args).await, Ok((5.0, -4.0, Some(0.5))));
    }

    #[tokio::test]
    async fn what_stands_nowhere_is_refused_with_the_reason() {
        for (args, why) in [
            (json!({"object": "O3"}), "in a robot's hand"),
            (json!({"object": "O4"}), "no longer there"),
            (json!({"object": "O9"}), "no object `O9`"),
            (json!({"room": "attic"}), "no room `attic`"),
            (json!({"room": "R1", "object": "O1"}), "not both"),
            (json!({"x": 1.0}), "say where"),
        ] {
            let said = stand(APPROACH, args).await.unwrap_err();
            assert!(said.contains(why), "{said}");
        }
    }
}
