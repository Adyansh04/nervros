//! Nav2's motions as mission steps NervROS runs itself: walks, routes, turns, straight walks, waits,
//! docking and following, for a robot whose executor has no skill of the name or that has no
//! executor. They take the names an executor's skills would, so plans read the same either way.

mod follow;

use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};
use std::time::Duration;

use async_trait::async_trait;
use nervros_ros::{GoalResult, GoalStatus, RobotPort};
use serde_json::{Value, json};

use super::Nav2Config;
use super::shapes::{self, Shapes};
use crate::builtins::triple;
use crate::integrations::{
    Again, Control, Failed, Goals, NativeSkill, Spot, run_goal, stamped, stand_at, turns,
};
use crate::mission::catalog::GO_TO_PLACE;
use crate::places::Places;
use crate::profile::{Profile, WorldConfig};
use crate::zones::Zones;

/// The action that goes through poses without stopping, and its type.
pub(super) const THROUGH_POSES: (&str, &str) = (
    "navigate_through_poses",
    "nav2_msgs/action/NavigateThroughPoses",
);
const READ_WAIT: Duration = Duration::from_secs(3);
/// The longest a single walk or route may take.
const WALK_S: f64 = 240.0;
const TURN_S: f64 = 60.0;
const STRAIGHT_S: f64 = 60.0;
/// The longest one step follows something, and how long it does unless told, s.
const FOLLOW_S: f64 = 1800.0;
const FOLLOW_USUAL_S: f64 = 600.0;
/// Past its own time, a step that follows has this long to let go of the base, s.
const FOLLOW_SPARE_S: f64 = 30.0;
/// The last word of a step that follows, for one that ends with its target's walk.
const IT_STOPS: &str = "it_stops";
/// The longest straight walk one step takes, as executors' walks keep it.
const STRAIGHT_MAX_M: f64 = 2.0;
/// Points along a straight walk tested for a slow zone, after its start.
const STRAIGHT_SAMPLES: u32 = 8;
/// How near the end of a route the robot may stand for the route to be a round, m: well past
/// Nav2's goal tolerance.
const ROUND_M: f64 = 1.0;
/// How high a walk's drawing floats over the floor, m.
const DRAWN_Z: f64 = 0.05;
/// How far apart the points of a walk along the route graph are, m: well past the 0.7 m at which
/// a route's point counts as passed, and near enough that the planner keeps to the lane.
const LANE_STEP_M: f64 = 2.0;

/// The motions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    GoToPose,
    GoToTarget,
    WalkRoute,
    WalkGraph,
    TurnInPlace,
    WalkStraight,
    Wait,
    Dock,
    Undock,
    Follow,
}

/// What the motions share.
pub(super) struct Motions {
    config: Nav2Config,
    profile: Profile,
    robot: Arc<dyn RobotPort>,
    places: Arc<Places>,
    goals: Arc<Goals>,
    zones: Arc<Zones>,
    shapes: Shapes,
    /// Where a walk's goal or route is drawn while it runs.
    session: OnceLock<crate::session::SessionHandle>,
}

impl Motions {
    /// The motions this robot's Nav2 can serve: walks to targets need a world model, docking a
    /// docking server.
    pub(super) fn natives(
        config: &Nav2Config,
        profile: &Profile,
        (robot, places, goals, zones): (Arc<dyn RobotPort>, Arc<Places>, &Arc<Goals>, Arc<Zones>),
        shapes: Shapes,
    ) -> (Arc<Self>, Vec<Arc<dyn NativeSkill>>) {
        let world = profile
            .world
            .as_ref()
            .is_some_and(|w| w.rooms.is_some() || w.objects.is_some());
        let shared = Arc::new(Self {
            config: config.clone(),
            profile: profile.clone(),
            robot,
            places,
            goals: Arc::clone(goals),
            zones,
            shapes,
            session: OnceLock::new(),
        });
        let mut kinds = vec![
            Kind::GoToPose,
            Kind::WalkRoute,
            Kind::TurnInPlace,
            Kind::WalkStraight,
            Kind::Wait,
            Kind::Follow,
        ];
        if world {
            kinds.push(Kind::GoToTarget);
        }
        if world && config.route_server {
            kinds.push(Kind::WalkGraph);
        }
        if config.docking {
            kinds.extend([Kind::Dock, Kind::Undock]);
        }
        let natives = kinds
            .into_iter()
            .map(|kind| {
                Arc::new(Native {
                    kind,
                    shared: Arc::clone(&shared),
                }) as Arc<dyn NativeSkill>
            })
            .collect();
        (shared, natives)
    }

    /// Where to draw walks, once the session has started.
    pub(super) fn attach(&self, session: &crate::session::SessionHandle) {
        let _ = self.session.set(session.clone());
    }

    /// Draws the way from where the robot stands through `to`, until the guard drops.
    fn show(&self, label: &str, to: &[(f64, f64)]) -> Shown<'_> {
        let mut points: Vec<[f64; 3]> = self
            .here()
            .map(|(x, y, _)| [x, y, DRAWN_Z])
            .into_iter()
            .collect();
        points.extend(to.iter().map(|&(x, y)| [x, y, DRAWN_Z]));
        self.draw(label, points);
        Shown(self)
    }

    fn draw(&self, label: &str, points: Vec<[f64; 3]>) {
        if let Some(session) = self.session.get() {
            session.emit(crate::session::Event::Drawn {
                layer: "walk".to_owned(),
                frame: self.profile.ros.map_frame.clone(),
                points,
                label: label.to_owned(),
            });
        }
    }

    fn here(&self) -> Option<(f64, f64, f64)> {
        let (map, base) = (&self.profile.ros.map_frame, &self.profile.ros.base_frame);
        self.robot.transform(map, base).ok().map(|t| t.planar())
    }

    fn pose(&self, x: f64, y: f64, yaw: f64) -> Value {
        stamped(&self.profile.ros.map_frame, x, y, yaw)
    }

    async fn walk(&self, pose: Value, ctl: &Control) -> Result<(), Failed> {
        self.clear_of_zones(&pose)?;
        let goal = json!({"pose": pose, "behavior_tree": ""});
        // Paused, the walk stops; resumed, it sets out for the same pose again.
        let again = |goal: &Value, _: &Value| goal.clone();
        let types = ("navigate_to_pose", "nav2_msgs/action/NavigateToPose");
        self.send(types, goal, ctl, Some(&again)).await.map(|_| ())
    }

    /// Walks through `places`, separated by commas, without stopping at them, and stops at the last.
    async fn walk_route(&self, places: &str, ctl: &Control) -> Result<(), Failed> {
        let (route, names) = self.route(places).await?;
        let through: Vec<(f64, f64)> = route.iter().map(|&(x, y, _)| (x, y)).collect();
        let _shown = self.show(&format!("through {names}"), &through);
        // Nav2 ends a route at once when the robot already stands at its end, as a round
        // does: such a route walks the rest first, then back to its end.
        let (way, end) = match route.split_last() {
            Some((&(x, y, yaw), rest))
                if !rest.is_empty()
                    && self
                        .here()
                        .is_some_and(|(hx, hy, _)| (x - hx).hypot(y - hy) < ROUND_M) =>
            {
                (rest.to_vec(), Some((x, y, yaw)))
            }
            _ => (route, None),
        };
        let poses: Vec<Value> = way
            .into_iter()
            .map(|(x, y, yaw)| self.pose(x, y, yaw))
            .collect();
        let goal = self.shapes.route(poses);
        self.send(THROUGH_POSES, goal, ctl, Some(&route_left))
            .await?;
        if let Some((x, y, yaw)) = end {
            self.walk(self.pose(x, y, yaw), ctl).await?;
        }
        Ok(())
    }

    /// Walks to `goal` by the way the robot's route graph gives: through points along it, with
    /// Nav2's planner between them, so that the walk goes round what the graph does not know of and
    /// keeps Nav2's recoveries, which tracking the route's own path does not.
    async fn walk_graph(&self, goal: Value, ctl: &Control) -> Result<(), Failed> {
        self.clear_of_zones(&goal)?;
        let asked = json!({"goal": goal, "use_poses": true, "use_start": false});
        let types = ("compute_route", "nav2_msgs/action/ComputeRoute");
        let route = self
            .send(types, asked, ctl, None)
            .await
            .map_err(|failed| match failed {
                // The route server aborts without a word while it has no lanes.
                f if f == failed_with(0) => failed_with(NO_LANES),
                f => f,
            })?;
        let path = &route["path"];
        // A route's edges are the graph's, which Nav2's keep-out filter never sees.
        if let Some(zone) = self.crossed(path, &goal) {
            return Err(format!(
                "the route graph's way there would {zone}: go with {GO_TO_PLACE}, which plans \
                 around it"
            )
            .into());
        }
        let mut poses: Vec<Value> = along_lane(path)
            .into_iter()
            .map(|(x, y, yaw)| self.pose(x, y, yaw))
            .collect();
        poses.push(goal);
        let through = self.shapes.route(poses);
        self.send(THROUGH_POSES, through, ctl, Some(&route_left))
            .await
            .map(|_| ())
    }

    /// How fast a straight walk of `metres` (negative backward) goes: the profile's speed, no
    /// faster than the slowest zone along the line allows, which Nav2's speed filter may not
    /// apply to a behaviour's goal.
    fn straight_speed(&self, metres: f64) -> Result<f64, String> {
        let speed = self.config.drive_speed_mps.abs();
        if !speed.is_finite() || speed <= 0.0 || metres.abs() <= 0.0 {
            return Err(format!(
                "a straight move needs a distance and a speed above 0 m/s, not {metres} m at \
                 {speed} m/s (`drive_speed_mps`)"
            ));
        }
        let (Some((x, y, yaw)), Some(top)) = (self.here(), self.zones.top_speed_mps()) else {
            return Ok(speed);
        };
        Ok((0..=STRAIGHT_SAMPLES)
            .map(|i| f64::from(i) / f64::from(STRAIGHT_SAMPLES) * metres)
            .filter_map(|d| self.zones.slow_at(x + yaw.cos() * d, y + yaw.sin() * d))
            .map(|(_, percent)| top * percent / 100.0)
            .fold(speed, f64::min))
    }

    /// Refuses a walk that ends where the zones keep the robot from: the plan's fence tests what a step names, not
    /// the spot beside it a walk resolves to, and a zone may have been added since.
    fn clear_of_zones(&self, pose: &Value) -> Result<(), String> {
        let at = &pose["pose"]["position"];
        let (x, y) = (
            at["x"].as_f64().unwrap_or(0.0),
            at["y"].as_f64().unwrap_or(0.0),
        );
        match self.zones.at(x, y) {
            Some(zone) => Err(format!(
                "the way would end at ({x:.1}, {y:.1}), {}",
                zone.kept_from()
            )),
            None => Ok(()),
        }
    }

    /// The keep-out zone a path crosses, if any.
    fn crossed(&self, path: &Value, goal: &Value) -> Option<String> {
        let at = |p: &Value| {
            let at = &p["pose"]["position"];
            (
                at["x"].as_f64().unwrap_or(0.0),
                at["y"].as_f64().unwrap_or(0.0),
            )
        };
        // From the robot onto the route and off it to the goal too, taken as straight lines.
        let mut points: Vec<(f64, f64)> = self.here().map(|(x, y, _)| (x, y)).into_iter().collect();
        points.extend(path["poses"].as_array().into_iter().flatten().map(at));
        points.push(at(goal));
        points
            .windows(2)
            .find_map(|w| self.zones.crossed(w[0], w[1]))
            .map(|(zone, _)| zone.broken_by())
    }

    /// Sends `goal` to Nav2's action `name` and follows it to its end, as [`run_goal`] does.
    async fn send(
        &self,
        (name, action_type): (&str, &str),
        goal: Value,
        ctl: &Control,
        again: Option<Again<'_>>,
    ) -> Result<Value, Failed> {
        let action = self.config.name(name);
        let types = (action.as_str(), action_type);
        ended(run_goal(self.robot.as_ref(), &self.goals, types, goal, ctl, again).await?)
    }

    /// Where `target` is: a place, a room by id or name, an object by id, or the nearest object
    /// it names; and its id.
    async fn target(&self, target: &str) -> Result<(Spot, String), String> {
        let here = self.here().map(|(x, y, _)| (x, y));
        let ctx = (&self.profile, self.places.as_ref(), self.robot.as_ref());
        if let Ok(spot) = stand_at(&json!({"place": target}), ctx, here).await {
            return Ok((spot, target.to_owned()));
        }
        let world = self.profile.world.as_ref();
        if let Some(topic) = world.and_then(|w| w.rooms.as_ref()) {
            let rooms = self
                .robot
                .latest(&topic.topic, &topic.msg_type, READ_WAIT)
                .await
                .unwrap_or(Value::Null);
            if let Some(id) = named(&rooms["rooms"], target, &["id", "name", "type"]) {
                let spot = stand_at(&json!({"room": id}), ctx, here).await?;
                return Ok((spot, id));
            }
        }
        if let Some(topic) = world.and_then(|w| w.objects.as_ref()) {
            let objects = self
                .robot
                .latest(&topic.topic, &topic.msg_type, READ_WAIT)
                .await
                .unwrap_or(Value::Null);
            let id = named(&objects["objects"], target, &["id"])
                .or_else(|| nearest(&objects["objects"], target, here));
            if let Some(id) = id {
                let spot = stand_at(&json!({"object": id}), ctx, here).await?;
                return Ok((spot, id));
            }
        }
        Err(format!(
            "`{target}` is no place, room or object the robot knows; find_objects and list_places name them"
        ))
    }

    /// The poses a route passes through, each a place or a room, in order, facing on along it; and
    /// what the operator calls them.
    async fn route(&self, names: &str) -> Result<(Vec<(f64, f64, f64)>, String), String> {
        let ctx = (&self.profile, self.places.as_ref(), self.robot.as_ref());
        let mut from = self.here().map(|(x, y, _)| (x, y));
        let (mut out, mut called) = (Vec::new(), Vec::new());
        for name in names
            .split([',', ';'])
            .map(str::trim)
            .filter(|n| !n.is_empty())
        {
            let mut spot = Err(String::new());
            for key in ["place", "room"] {
                spot = stand_at(&json!({key: name}), ctx, from).await;
                if spot.is_ok() {
                    break;
                }
            }
            let spot = spot.map_err(|_| format!("`{name}` is not a known place or room"))?;
            if let Some(zone) = self.zones.at(spot.x, spot.y) {
                return Err(format!(
                    "`{name}` lies {}, so the route may not pass it",
                    zone.kept_from()
                ));
            }
            let yaw = spot
                .yaw
                .unwrap_or_else(|| from.map_or(0.0, |(fx, fy)| (spot.y - fy).atan2(spot.x - fx)));
            out.push((spot.x, spot.y, yaw));
            from = Some((spot.x, spot.y));
            called.push(spot.what);
        }
        if out.is_empty() {
            return Err("the route names no places".to_owned());
        }
        Ok((out, called.join(", ")))
    }
}

/// The id of the thing in `things` one of `keys` names as `wanted`.
fn named(things: &Value, wanted: &str, keys: &[&str]) -> Option<String> {
    things.as_array()?.iter().find_map(|t| {
        keys.iter()
            .any(|k| {
                t[k].as_str()
                    .is_some_and(|v| crate::places::same_words(v, wanted))
            })
            .then(|| t["id"].as_str().map(str::to_owned))
            .flatten()
    })
}

/// The id of the object labelled `label` nearest `from`, one in a hand only when there is no other.
fn nearest(objects: &Value, label: &str, from: Option<(f64, f64)>) -> Option<String> {
    let (fx, fy) = from.unwrap_or_default();
    objects
        .as_array()?
        .iter()
        .filter(|o| {
            o["label"]
                .as_str()
                .is_some_and(|l| crate::places::same_words(l, label))
        })
        .filter_map(|o| {
            let p = &o["pose"]["position"];
            let d = (p["x"].as_f64()? - fx).hypot(p["y"].as_f64()? - fy);
            let held = !crate::text(o, "held_by").is_empty();
            Some((held, d, o["id"].as_str()?.to_owned()))
        })
        .min_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)))
        .map(|(_, _, id)| id)
}

/// A walk's drawing, cleared however the walk ends.
struct Shown<'a>(&'a Motions);

impl Drop for Shown<'_> {
    fn drop(&mut self) {
        self.0.draw("", Vec::new());
    }
}

/// A finished Nav2 goal: its result, or what went wrong in words.
fn ended(r: GoalResult) -> Result<Value, Failed> {
    let msg = r.result["error_msg"].as_str().unwrap_or_default().trim();
    let code = r.result["error_code"].as_u64().unwrap_or(0);
    let why = match r.status {
        GoalStatus::Succeeded if r.result["success"].as_bool() != Some(false) => {
            return Ok(r.result);
        }
        GoalStatus::Canceled => return Err("Nav2 cancelled it".into()),
        _ if !msg.is_empty() => format!("Nav2: {msg}"),
        _ => return Err(failed_with(code)),
    };
    Err(Failed {
        why,
        ..failed_with(code)
    })
}

/// A failure with Nav2's `code`, 0 for none.
fn failed_with(code: u64) -> Failed {
    Failed {
        why: format!("Nav2: {}", error_words(code)),
        code: if code == 0 {
            String::new()
        } else {
            format!("nav2:{code}")
        },
    }
}

/// Nav2's code for a route server without a graph.
const NO_LANES: u64 = 402;

/// Nav2's error codes in words: the navigators pass on their planner's and controller's.
fn error_words(code: u64) -> &'static str {
    match code {
        102 | 202 | 401 | 702 | 722 => "a frame could not be looked up (TF)",
        103 => "the path was invalid",
        104 | 105 => "the robot made no progress",
        106 => "no velocity it could send was safe",
        107 | 207 | 404 | 701 | 721 => "it ran out of time",
        203 => "the robot is off the map",
        204 => "the goal is off the map",
        205 => "the robot stands in an obstacle",
        206 => "the goal is in an obstacle",
        208 => "no path reaches it",
        703 | 723 => "something is in the way",
        724 => "it was asked for something it cannot do",
        NO_LANES => "no route graph is loaded",
        403 => "the route graph has no node near the start or the goal",
        405 => "the route graph has no way there",
        901 => "no such dock",
        902 => "the dock is not valid",
        903 => "it could not reach the dock's staging pose",
        904 => "it could not see the dock",
        905 => "it could not drive onto the dock",
        906 => "it is docked but not charging",
        _ => "it failed",
    }
}

/// Whether the same walk again may help after `code`, and why.
pub(crate) fn another_try(code: u64) -> Option<(bool, &'static str)> {
    Some(match code {
        204 | 206 => (
            false,
            "the goal itself is no place to stand: choose another",
        ),
        208 | 405 => (false, "the way is blocked: clear it, or go another way"),
        NO_LANES => (
            false,
            "the route server has no lanes yet: it gets them with the world model's next save",
        ),
        203 | 205 => (
            false,
            "the robot stands where Nav2 cannot start: step clear, or localise",
        ),
        703 | 723 => (false, "something is in the way"),
        104..=107 | 207 | 404 | 701 | 721 => (true, "it was slow or stuck, not shut out"),
        102 | 202 | 401 | 702 | 722 => (true, "once the robot knows where it is again"),
        _ => return None,
    })
}

fn number(args: &BTreeMap<String, String>, name: &str) -> Result<f64, String> {
    args.get(name)
        .and_then(|v| v.trim().parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .ok_or_else(|| format!("`{name}` must be a number"))
}

/// `x;y;yaw` on the map.
fn station(text: &str) -> Result<(f64, f64, f64), String> {
    let [x, y, yaw] = triple(text).ok_or_else(|| format!("`{text}` is not x;y;yaw"))?;
    Ok((x, y, yaw))
}

/// One motion.
struct Native {
    kind: Kind,
    shared: Arc<Motions>,
}

#[async_trait]
impl NativeSkill for Native {
    #[expect(clippy::too_many_lines, reason = "one catalog entry per motion")]
    fn skill(&self) -> Value {
        let base = json!(["base"]);
        let (name, description, args, outputs, effects, resources, max) = match self.kind {
            Kind::GoToPose => (
                "GoToPose",
                "Go to a fixed place given as coordinates in the map frame, then turn to face \
                 the given heading. Use it for a named place whose coordinates are known.",
                json!([{"name": "station", "type": "string", "format": "station",
                        "description": "Where to stand and face, as x;y;yaw in the map frame, metres and radians, such as 4.30;-5.60;1.5708."}]),
                json!([]),
                json!(["at(station)"]),
                base,
                WALK_S,
            ),
            Kind::GoToTarget => (
                "GoToTarget",
                "Go to a room or an object in the world model and stop facing it. Given what an \
                 object is rather than its id, it goes to the nearest one, and target_id says \
                 which it was.",
                json!([{"name": "target", "type": "world_id", "format": "phrase",
                        "description": "The id of a room or an object in the world model, such as R2 or O17; or a room's name, or what an object is in plain words, for the nearest one."}]),
                json!([{"name": "target_id", "type": "world_id",
                        "description": "The id of the room or object it went to."}]),
                json!(["near(target)"]),
                base,
                WALK_S,
            ),
            Kind::WalkRoute => (
                "WalkRoute",
                "Go through named places or rooms in order without stopping at each, and stop \
                 at the last one. Use it for \"go through the hallway to the kitchen\" or a round \
                 of several places; to stop and do something at a place, go to it on its own.",
                json!([{"name": "places", "type": "string",
                        "description": "The places or rooms to pass through, in order, separated by commas, such as hallway, kitchen."}]),
                json!([]),
                json!([]),
                base,
                WALK_S * 2.0,
            ),
            Kind::WalkGraph => (
                "WalkGraph",
                "Go to a room or an object along the robot's route graph, its fixed lanes, \
                 rather than the shortest way Nav2 would plan: for \"keep to the lanes\" or \
                 \"take the marked route\". Otherwise use GoToPlace.",
                json!([{"name": "target", "type": "world_id", "format": "phrase",
                        "description": "The id of a room or an object in the world model, such as R2 or O17; or what it is."}]),
                json!([{"name": "target_id", "type": "world_id",
                        "description": "The id of the room or object it went to."}]),
                json!(["near(target)"]),
                base,
                WALK_S,
            ),
            Kind::TurnInPlace => (
                "TurnInPlace",
                "Turn on the spot by an angle from where the robot faces now, and stop: positive \
                 turns left, negative right, up to half a turn either way.",
                json!([{"name": "degrees", "type": "string", "format": "number", "min": -180, "max": 180,
                        "description": "How far to turn, in degrees; positive is left."}]),
                json!([]),
                json!([]),
                base,
                TURN_S,
            ),
            Kind::WalkStraight => (
                "WalkStraight",
                "Move straight forward or backward by a set distance and stop, without turning. \
                 Use it for small exact moves such as \"back up half a metre\"; to get to a place \
                 go to it. It stops short and fails when something is in the way.",
                json!([
                    {"name": "direction", "type": "string", "enum": ["forward", "backward"],
                     "description": "Which way to move, relative to where the robot faces."},
                    {"name": "distance_m", "type": "string", "format": "number", "min": 0.1, "max": STRAIGHT_MAX_M,
                     "description": "How far to move, in metres; always positive."},
                ]),
                json!([]),
                json!([]),
                base,
                STRAIGHT_S,
            ),
            Kind::Wait => (
                "Wait",
                "Stand still for a while, as in \"wait a minute by the door, then come back\".",
                json!([{"name": "seconds", "type": "string", "format": "number", "min": 1, "max": 600,
                        "description": "How long to wait, in seconds."}]),
                json!([]),
                json!(["still()"]),
                // Standing still holds the base.
                base,
                600.0,
            ),
            Kind::Dock => (
                "Dock",
                "Go to a dock and dock onto it, to charge.",
                json!([{"name": "dock", "type": "string", "format": "id",
                        "description": "The dock's id in the robot's docking database."}]),
                json!([]),
                json!([]),
                base,
                600.0,
            ),
            Kind::Undock => (
                "Undock",
                "Drive off the dock the robot is on.",
                json!([]),
                json!([]),
                json!([]),
                base,
                60.0,
            ),
            Kind::Follow => {
                let usual = self.shared.config.follow.distance_m;
                (
                    "Follow",
                    "Walk behind something that moves, a person or a thing, and stay a set distance \
                     from it. It stands when the target stands and looks for one it has lost. For \
                     \"follow me\" the target is person. To go to something that stands still, go \
                     to it.",
                    json!([
                        {"name": "target", "type": "string",
                         "description": "What to follow: what it is in plain words, such as person or cart; its id in the world model; or a TF frame that tracks it."},
                        {"name": "distance_m", "type": "string", "format": "number", "min": 0.6, "max": 5.0,
                         "default": usual.to_string(),
                         "description": format!("How far to stay from it, in metres; {usual} unless the operator says.")},
                        {"name": "seconds", "type": "string", "format": "number", "min": 5, "max": FOLLOW_S,
                         "default": FOLLOW_USUAL_S.to_string(),
                         "description": format!("For how long at most, in seconds; {FOLLOW_USUAL_S} unless the operator says.")},
                        {"name": "until", "type": "string", "enum": ["told", IT_STOPS],
                         "description": "told: until the operator stops the robot or the time is over; it_stops: also once the target has walked and then stood still for a while"},
                    ]),
                    json!([{"name": "target_at", "type": "string",
                            "description": "Where on the map the target was last seen, x;y in metres."}]),
                    json!([]),
                    base,
                    FOLLOW_S + FOLLOW_SPARE_S,
                )
            }
        };
        let mut skill = json!({
            "name": name, "description": description, "args": args, "outputs": outputs,
            "requires": [], "effects": effects, "resources": resources, "risk": "motion",
            "idempotent": false, "max_duration_s": max, "template": name, "native": "Nav2",
        });
        if matches!(self.kind, Kind::Wait | Kind::Follow) {
            skill["lasts"] = json!("seconds");
        }
        skill
    }

    fn needs(&self) -> Vec<String> {
        let name = |n: &str| self.shared.config.name(n);
        match self.kind {
            Kind::GoToPose | Kind::GoToTarget => vec![name("navigate_to_pose")],
            Kind::WalkRoute => vec![name(THROUGH_POSES.0)],
            Kind::WalkGraph => vec![name("compute_route"), name(THROUGH_POSES.0)],
            Kind::TurnInPlace => vec![name("spin")],
            Kind::WalkStraight => vec![name("drive_on_heading")],
            Kind::Wait => Vec::new(),
            Kind::Dock => vec![name("dock_robot")],
            Kind::Undock => vec![name("undock_robot")],
            Kind::Follow => vec![name("navigate_to_pose"), name("spin")],
        }
    }

    async fn check(&self, args: &BTreeMap<String, String>) -> Option<String> {
        if self.kind != Kind::Follow {
            return None;
        }
        let m = &self.shared;
        let target = args.get("target").map_or("", |v| v.trim());
        if m.has_frame(target) {
            return None;
        }
        let service = match m.tracker(target) {
            Ok(tracker) => &tracker.service,
            Err(why) => return Some(why),
        };
        let types = WorldConfig::TRACK_TYPE;
        let there = m.robot.service_available(service, types, READ_WAIT).await;
        (!there)
            .then(|| format!("{service} is not running, so nothing can keep `{target}` in sight"))
    }

    async fn preview(&self, args: &BTreeMap<String, String>) -> Option<Value> {
        let m = &self.shared;
        let arg = |name: &str| args.get(name).map_or("", |v| v.trim());
        let (goal, path, note) = match self.kind {
            Kind::GoToPose => {
                let at = station(arg("station")).ok()?;
                (
                    Some(at),
                    Vec::new(),
                    "goes there along Nav2's path".to_owned(),
                )
            }
            Kind::GoToTarget | Kind::WalkGraph => {
                let (spot, _) = m.target(arg("target")).await.ok()?;
                let at = (spot.x, spot.y, spot.yaw.unwrap_or_default());
                let how = if self.kind == Kind::WalkGraph {
                    " along the route graph"
                } else {
                    ""
                };
                let note = format!("goes to {}{how}", spot.what);
                (Some(at), Vec::new(), note)
            }
            Kind::WalkRoute => {
                let (route, names) = m.route(arg("places")).await.ok()?;
                let note =
                    format!("goes through {names} without stopping; Nav2 plans the way between");
                (route.last().copied(), route, note)
            }
            Kind::Wait => (None, Vec::new(), format!("waits {} s", arg("seconds"))),
            Kind::Dock => (None, Vec::new(), format!("docks at {}", arg("dock"))),
            Kind::Follow => {
                let note = format!("follows {} at {} m", arg("target"), arg("distance_m"));
                (None, Vec::new(), note)
            }
            _ => return None,
        };
        let map = &m.profile.ros.map_frame;
        let poses: Vec<Value> = path.iter().map(|&(x, y, yaw)| m.pose(x, y, yaw)).collect();
        Some(json!({
            "goal": goal.map_or_else(|| json!({"header": {"frame_id": ""}}), |(x, y, yaw)| m.pose(x, y, yaw)),
            "path": {"header": {"frame_id": map}, "poses": poses},
            "note": note,
        }))
    }

    async fn run(
        &self,
        args: &BTreeMap<String, String>,
        ctl: &Control,
    ) -> Result<BTreeMap<String, String>, Failed> {
        let m = &self.shared;
        let arg = |name: &str| args.get(name).map_or("", |v| v.trim());
        let none = BTreeMap::new();
        match self.kind {
            Kind::GoToPose => {
                let (x, y, yaw) = station(arg("station"))?;
                let _shown = m.show(&format!("to ({x:.1}, {y:.1})"), &[(x, y)]);
                m.walk(m.pose(x, y, yaw), ctl).await.map(|()| none)
            }
            Kind::GoToTarget | Kind::WalkGraph => {
                let (spot, id) = m.target(arg("target")).await?;
                let _shown = m.show(&format!("to {}", spot.what), &[(spot.x, spot.y)]);
                let yaw = spot.yaw.unwrap_or_else(|| {
                    m.here()
                        .map_or(0.0, |(x, y, _)| (spot.y - y).atan2(spot.x - x))
                });
                let pose = m.pose(spot.x, spot.y, yaw);
                if self.kind == Kind::WalkGraph {
                    m.walk_graph(pose, ctl).await?;
                } else {
                    m.walk(pose, ctl).await?;
                }
                Ok(BTreeMap::from([("target_id".to_owned(), id)]))
            }
            Kind::WalkRoute => {
                m.walk_route(arg("places"), ctl).await?;
                Ok(none)
            }
            Kind::TurnInPlace => {
                let degrees = number(args, "degrees")?.clamp(-180.0, 180.0);
                let types = ("spin", "nav2_msgs/action/Spin");
                m.send(types, spin(degrees.to_radians()), ctl, Some(&spin_left))
                    .await
                    .map(|_| none)
            }
            Kind::WalkStraight => {
                let metres = number(args, "distance_m")?.clamp(0.0, STRAIGHT_MAX_M);
                let sign = if arg("direction") == "backward" {
                    -1.0
                } else {
                    1.0
                };
                let speed = m.straight_speed(sign * metres)?;
                let goal = drive(sign * metres, sign * speed);
                let types = ("drive_on_heading", "nav2_msgs/action/DriveOnHeading");
                m.send(types, goal, ctl, Some(&drive_left))
                    .await
                    .map(|_| none)
            }
            Kind::Wait => {
                let seconds = number(args, "seconds")?.clamp(0.0, 600.0);
                wait(Duration::from_secs_f64(seconds), ctl).await?;
                Ok(none)
            }
            // Paused, the docking stops; resumed, it starts again, as a walk does.
            Kind::Dock => {
                let goal = json!({"use_dock_id": true, "dock_id": arg("dock"),
                                  "navigate_to_staging_pose": true, "max_staging_time": 1000.0});
                let types = ("dock_robot", "nav2_msgs/action/DockRobot");
                m.send(types, goal, ctl, Some(&same_again))
                    .await
                    .map(|_| none)
            }
            Kind::Undock => {
                let goal = json!({"dock_type": "", "max_undocking_time": 30.0});
                let types = ("undock_robot", "nav2_msgs/action/UndockRobot");
                m.send(types, goal, ctl, Some(&same_again))
                    .await
                    .map(|_| none)
            }
            Kind::Follow => {
                let wanted = follow::Wanted {
                    target: arg("target"),
                    distance_m: number(args, "distance_m")?,
                    seconds: number(args, "seconds")?.clamp(0.0, FOLLOW_S),
                    until_it_stops: arg("until") == IT_STOPS,
                };
                let seen = m.follow(wanted, ctl).await?;
                Ok(seen
                    .map(|(x, y)| ("target_at".to_owned(), format!("{x:.1};{y:.1}")))
                    .into_iter()
                    .collect())
            }
        }
    }
}

/// Points along a route's path, each [`LANE_STEP_M`] on from the last and facing the next, short
/// of the path's end, which the walk's goal stands in for.
fn along_lane(path: &Value) -> Vec<(f64, f64, f64)> {
    let at = |pose: &Value| {
        let at = &pose["pose"]["position"];
        (
            at["x"].as_f64().unwrap_or(0.0),
            at["y"].as_f64().unwrap_or(0.0),
        )
    };
    let all: Vec<(f64, f64)> = path["poses"]
        .as_array()
        .map_or(&[][..], Vec::as_slice)
        .iter()
        .map(at)
        .collect();
    let Some(&end) = all.last() else {
        return Vec::new();
    };
    let dist = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
    let mut picked = Vec::new();
    let mut walked = 0.0;
    for pair in all.windows(2) {
        walked += dist(pair[0], pair[1]);
        if walked >= LANE_STEP_M && dist(pair[1], end) >= LANE_STEP_M / 2.0 {
            picked.push(pair[1]);
            walked = 0.0;
        }
    }
    picked
        .iter()
        .enumerate()
        .map(|(i, &(x, y))| {
            let (next_x, next_y) = picked.get(i + 1).copied().unwrap_or(end);
            (x, y, (next_y - y).atan2(next_x - x))
        })
        .collect()
}

/// Resumed, a route walks on through the places it had not reached.
fn route_left(goal: &Value, fb: &Value) -> Value {
    let left = fb["number_of_poses_remaining"]
        .as_u64()
        .and_then(|n| usize::try_from(n).ok())
        .unwrap_or(usize::MAX);
    shapes::last_of(goal.clone(), left)
}

/// A `Spin` goal of `radians`, positive left.
fn spin(radians: f64) -> Value {
    json!({"target_yaw": radians, "time_allowance": {"sec": 50, "nanosec": 0}})
}

/// Resumed, a turn turns what was left.
fn spin_left(goal: &Value, fb: &Value) -> Value {
    let target = goal["target_yaw"].as_f64().unwrap_or(0.0);
    let done = fb["angular_distance_traveled"]
        .as_f64()
        .unwrap_or(0.0)
        .abs();
    spin(target.signum() * (target.abs() - done).max(0.0))
}

/// The same goal once more, for a step whose server has no progress to resume from.
fn same_again(goal: &Value, _: &Value) -> Value {
    goal.clone()
}

/// Resumed, a straight walk walks what was left.
fn drive_left(goal: &Value, fb: &Value) -> Value {
    let target = goal["target"]["x"].as_f64().unwrap_or(0.0);
    let done = fb["distance_traveled"].as_f64().unwrap_or(0.0).abs();
    let left = target.signum() * (target.abs() - done).max(0.0);
    drive(left, goal["speed"].as_f64().unwrap_or(0.0))
}

/// A `DriveOnHeading` goal: `metres` along the heading, negative backward, at `speed` of the same
/// sign, with time to spare.
fn drive(metres: f64, speed: f64) -> Value {
    let allowance = (metres / speed.abs().max(0.05)).abs() * 2.0 + 10.0;
    let secs = Duration::from_secs_f64(allowance.min(STRAIGHT_S - 5.0)).as_secs() + 1;
    json!({
        "target": {"x": metres, "y": 0.0, "z": 0.0},
        "speed": speed,
        "time_allowance": {"sec": secs, "nanosec": 0},
    })
}

/// Stands still for `left`, which runs only while the mission is not paused.
async fn wait(mut left: Duration, ctl: &Control) -> Result<(), String> {
    let mut paused = ctl.paused.clone();
    while !left.is_zero() {
        if *paused.borrow() {
            tokio::select! {
                true = turns(&mut paused, false) => {}
                () = ctl.until_stopped() => return Err("stopped".to_owned()),
            }
        }
        let started = tokio::time::Instant::now();
        tokio::select! {
            () = tokio::time::sleep(left) => left = Duration::ZERO,
            () = ctl.until_stopped() => return Err("stopped".to_owned()),
            true = turns(&mut paused, true) => left = left.saturating_sub(started.elapsed()),
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::integrations::nav2::shapes::tests::before_and_after;

    #[test]
    fn a_station_is_three_numbers() {
        assert_eq!(station("1;-2.5; 0.5"), Ok((1.0, -2.5, 0.5)));
        assert!(station("1;2").is_err());
        assert!(station("1;NaN;0").is_err());
    }

    #[test]
    fn a_straight_walk_back_drives_backward_and_resumes_with_what_is_left() {
        let back = drive(-0.8, -0.25);
        assert_eq!(back["target"]["x"], json!(-0.8));
        assert_eq!(back["speed"], json!(-0.25));
        // A Duration's seconds are an integer on the wire.
        assert!(back["time_allowance"]["sec"].as_u64().unwrap() <= 56);
        let rest = drive_left(&back, &json!({"distance_traveled": 0.3}));
        assert!((rest["target"]["x"].as_f64().unwrap() + 0.5).abs() < 1e-9);
        assert_eq!(rest["speed"], json!(-0.25));
        let right = spin(-1.5);
        let rest = spin_left(&right, &json!({"angular_distance_traveled": 1.0}));
        assert!((rest["target_yaw"].as_f64().unwrap() + 0.5).abs() < 1e-9);
    }

    #[test]
    fn a_resumed_route_walks_on_through_the_places_it_had_not_reached() {
        let route = json!({"poses": [1, 2, 3], "behavior_tree": ""});
        let rest = route_left(&route, &json!({"number_of_poses_remaining": 2}));
        assert_eq!(rest["poses"], json!([2, 3]));
        assert_eq!(route_left(&route, &json!({}))["poses"], json!([1, 2, 3]));
        assert_eq!(
            route_left(&route, &json!({"number_of_poses_remaining": 0}))["poses"],
            json!([3])
        );
    }

    #[test]
    fn nav2_failures_read_as_words() {
        let aborted = |result: Value| GoalResult {
            status: GoalStatus::Aborted,
            result,
        };
        let failed = ended(aborted(json!({"error_code": 208, "error_msg": ""}))).unwrap_err();
        assert_eq!(failed.why, "Nav2: no path reaches it");
        assert_eq!(failed.code, "nav2:208");
        assert_eq!(
            crate::integrations::another_try(&failed.code).map(|(helps, _)| helps),
            Some(false)
        );
        let occupied = json!({"error_code": 208, "error_msg": "Goal occupied"});
        assert_eq!(
            ended(aborted(occupied)).unwrap_err().why,
            "Nav2: Goal occupied"
        );
        let docked_not_charging = GoalResult {
            status: GoalStatus::Succeeded,
            result: json!({"success": false, "error_code": 906, "error_msg": ""}),
        };
        assert_eq!(
            ended(docked_not_charging).unwrap_err().why,
            "Nav2: it is docked but not charging"
        );
    }

    #[test]
    fn the_nearest_object_of_a_label_is_taken() {
        let objects = json!([
            {"id": "O1", "label": "mug", "pose": {"position": {"x": 5.0, "y": 0.0}}},
            {"id": "O2", "label": "mug", "pose": {"position": {"x": 1.0, "y": 0.0}}},
            {"id": "O3", "label": "book", "pose": {"position": {"x": 0.5, "y": 0.0}}},
            {"id": "O4", "label": "mug", "held_by": "robot",
             "pose": {"position": {"x": 0.3, "y": 0.0}}},
        ]);
        assert_eq!(
            nearest(&objects, "mug", Some((0.0, 0.0))).as_deref(),
            Some("O2")
        );
        assert_eq!(named(&objects, "o3", &["id"]).as_deref(), Some("O3"));
        assert!(nearest(&objects, "plate", None).is_none());
    }

    /// The motions of a robot with a route server, a place 4 m along x and a zone across the way.
    fn along_the_graph(
        path_x: &[f64],
        shapes: Shapes,
    ) -> (Arc<dyn NativeSkill>, Arc<nervros_ros::fake::FakeRobot>) {
        let toml = r#"
            [robot]
            name = "t"
            [world]
            objects = { topic = "/objects", type = "canopy_msgs/msg/WorldObjectArray" }
            [[place]]
            name = "far"
            pose = { x = 4.0, y = 0.0, yaw = 0.0 }
            [[geofence.zone]]
            name = "wet floor"
            polygon = [[1.0, -1.0], [2.0, -1.0], [2.0, 1.0], [1.0, 1.0]]
            [models]
            file = "m.toml"
        "#;
        let profile = Profile::from_toml(toml, std::path::Path::new("nervros.toml")).unwrap();
        let poses: Vec<Value> = path_x
            .iter()
            .map(|x| json!({"pose": {"position": {"x": x, "y": 0.0}}}))
            .collect();
        // Without lanes the route server aborts, and leaves its error code at 0.
        let status = if poses.is_empty() {
            GoalStatus::Aborted
        } else {
            GoalStatus::Succeeded
        };
        let fake = Arc::new(
            nervros_ros::fake::FakeRobot::new()
                .with_action("/compute_route", move |_| nervros_ros::fake::ScriptedRun {
                    result: Ok(GoalResult {
                        status,
                        result: json!({"path": {"poses": poses.clone()}, "error_code": 0}),
                    }),
                    ..Default::default()
                })
                .with_action("/navigate_through_poses", |_| {
                    nervros_ros::fake::ScriptedRun::default()
                }),
        );
        let robot = Arc::clone(&fake) as Arc<dyn RobotPort>;
        let config = Nav2Config {
            route_server: true,
            ..Nav2Config::default()
        };
        let goals = Goals::published(Arc::clone(&robot), None);
        let places = Places::new(&profile, None);
        let zones = Zones::new(&profile, None);
        let parts = (robot, places, &goals, zones);
        let (_, natives) = Motions::natives(&config, &profile, parts, shapes);
        let walk = natives
            .into_iter()
            .find(|n| n.skill()["name"] == "WalkGraph")
            .unwrap();
        (walk, fake)
    }

    fn sent(fake: &nervros_ros::fake::FakeRobot) -> Vec<String> {
        fake.calls().into_iter().map(|(name, _)| name).collect()
    }

    #[tokio::test]
    async fn a_walk_along_the_graph_asks_its_route_then_walks_through_it() {
        for shapes in before_and_after() {
            let (walk, fake) = along_the_graph(&[3.0, 3.5], shapes);
            let (_stop, stop) = tokio::sync::watch::channel(false);
            let (_pause, paused) = tokio::sync::watch::channel(false);
            let args = BTreeMap::from([("target".to_owned(), "far".to_owned())]);
            let done = walk.run(&args, &Control { stop, paused }).await.unwrap();
            assert_eq!(done["target_id"], "far");
            assert_eq!(sent(&fake), ["/compute_route", "/navigate_through_poses"]);
            let (_, goal) = fake.calls().pop().unwrap();
            let end = shapes::poses(&goal["poses"]).last().unwrap().clone();
            assert_eq!(goal, shapes.route(vec![end.clone()]));
            assert_eq!(end["pose"]["position"]["x"], 4.0);
        }
    }

    #[test]
    fn a_lane_gives_a_point_every_few_metres_each_facing_the_next() {
        let path = |xs: &[f64]| {
            let poses: Vec<Value> = xs
                .iter()
                .map(|x| json!({"pose": {"position": {"x": x, "y": 0.0}}}))
                .collect();
            json!({"poses": poses})
        };
        // Every half metre for 7 m: 6 m is the last point more than half a step from the end.
        let long: Vec<f64> = (0..=14).map(|i| f64::from(i) * 0.5).collect();
        let points = along_lane(&path(&long));
        let xs: Vec<f64> = points.iter().map(|p| p.0).collect();
        assert_eq!(xs, [2.0, 4.0, 6.0]);
        assert!(points.iter().all(|p| p.2.abs() < 1e-9), "{points:?}");
        // The goal alone does for a short way, and for no way.
        assert!(along_lane(&path(&[0.0, 0.5, 1.0])).is_empty());
        assert!(along_lane(&json!({})).is_empty());
    }

    #[tokio::test]
    async fn a_route_across_a_keep_out_zone_stops_before_it_moves() {
        let (walk, fake) = along_the_graph(&[0.0, 3.0], before_and_after()[0]);
        let (_stop, stop) = tokio::sync::watch::channel(false);
        let (_pause, paused) = tokio::sync::watch::channel(false);
        let args = BTreeMap::from([("target".to_owned(), "far".to_owned())]);
        let why = walk
            .run(&args, &Control { stop, paused })
            .await
            .unwrap_err();
        assert!(why.why.contains("wet floor"), "{why:?}");
        assert_eq!(sent(&fake), ["/compute_route"]);
    }

    #[tokio::test]
    async fn a_route_server_without_lanes_is_said_to_have_none() {
        let (walk, _fake) = along_the_graph(&[], before_and_after()[0]);
        let (_stop, stop) = tokio::sync::watch::channel(false);
        let (_pause, paused) = tokio::sync::watch::channel(false);
        let args = BTreeMap::from([("target".to_owned(), "far".to_owned())]);
        let failed = walk.run(&args, &Control { stop, paused }).await;
        assert_eq!(failed, Err(failed_with(NO_LANES)));
        assert_eq!(failed_with(NO_LANES).code, "nav2:402");
        let (helps, why) = another_try(NO_LANES).unwrap();
        assert!(!helps && why.contains("no lanes yet"), "{why}");
    }

    #[tokio::test]
    async fn a_wait_ends_early_when_stopped_and_holds_while_paused() {
        let (stop_tx, stop) = tokio::sync::watch::channel(false);
        let (pause_tx, paused) = tokio::sync::watch::channel(true);
        let ctl = Control { stop, paused };
        let waiting = tokio::spawn(async move { wait(Duration::from_millis(30), &ctl).await });
        tokio::time::sleep(Duration::from_millis(60)).await;
        assert!(!waiting.is_finished(), "a paused wait does not count down");
        pause_tx.send_replace(false);
        tokio::time::sleep(Duration::from_millis(80)).await;
        assert!(waiting.is_finished());
        assert_eq!(waiting.await.unwrap(), Ok(()));

        let (_pause, paused) = tokio::sync::watch::channel(false);
        let ctl = Control {
            stop: stop_tx.subscribe(),
            paused,
        };
        let long = tokio::spawn(async move { wait(Duration::from_mins(1), &ctl).await });
        stop_tx.send_replace(true);
        assert_eq!(long.await.unwrap(), Err("stopped".to_owned()));
    }
}
