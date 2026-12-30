//! Zones: polygons on the map that keep the robot out, or slow it down.
//!
//! The profile's zones are fixed; the operator adds others in chat (`geofence`), around a room,
//! an object, a place or a polygon, and they are kept across sessions beside the places. The guard
//! refuses a pose goal inside a keep-out zone, the plan check a mission that would end in one or
//! walk through one, and with `[nav2]` Nav2 keeps its own paths out of them too and slows down in
//! the slow zones. Adding a zone or slowing one only makes the robot more careful, so it is free;
//! removing one or speeding one up asks the operator, a keep-out zone every time.
//!
//! A zone may hold only at some hours, or only while the robot carries something ("never the
//! kettle into the bedroom"), and may stand for every room of a kind ("slow in every corridor"),
//! which follows the map. What is in force now is worked out once, when any of that changes, and
//! every check and Nav2's masks read that.

use std::borrow::Cow;
use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

use async_trait::async_trait;
use nervros_ros::RobotPort;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use tokio::sync::watch;

use crate::memory::clock::Hours;
use crate::mission::hands::{Hands, UNKNOWN_HELD};
use crate::places::Places;
use crate::profile::{Profile, TopicRef, ZoneConfig};
use crate::tools::{Assessment, KEPT, Risk, Tool, ToolOutcome, ToolSpec};

/// A zone smaller than this is a mistake, not a fence.
const MIN_AREA_M2: f64 = 0.05;
/// How far from the map's origin a zone's corner may be, m: further is a slip of units or digits.
const MAX_REACH_M: f64 = 100_000.0;
/// Kept clear around an object or a place, by default.
const MARGIN_M: f64 = 0.3;
/// How often what decides which zones are in force is read.
const FOLLOW_EVERY: Duration = Duration::from_secs(1);
/// Half the side of the square around a place: about the robot's own footprint.
const PLACE_HALF_M: f64 = 0.5;
const WORLD_WAIT: Duration = Duration::from_secs(3);
/// The executor's state older than this says nothing of the hands now.
const STATE_OLD: Duration = crate::mission::STATE_FRESH;

/// What a zone does to the robot.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Rule {
    /// The robot may not be sent in.
    #[default]
    KeepOut,
    /// The robot may go in, no faster than this.
    Slow(SpeedLimit),
    /// The robot stays inside: where no keep-in zone reaches is kept out (a site's boundary
    /// with openings in its walls).
    KeepIn,
}

/// How fast a slow zone lets the robot go.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SpeedLimit {
    /// A share of the robot's top speed, in per cent.
    Percent(f64),
    /// Metres a second.
    Mps(f64),
}

impl SpeedLimit {
    /// As a share of the robot's top speed, in per cent; a speed in m/s needs the top speed.
    #[must_use]
    pub fn percent(self, top_mps: Option<f64>) -> Option<f64> {
        match self {
            Self::Percent(p) => Some(p),
            Self::Mps(v) => top_mps.filter(|t| *t > 0.0).map(|t| v / t * 100.0),
        }
    }

    /// As people say it: `30%`, `0.30 m/s`.
    #[must_use]
    pub fn words(self) -> String {
        match self {
            Self::Percent(p) => format!("{p:.0}%"),
            Self::Mps(v) => format!("{v:.2} m/s"),
        }
    }

    /// Why this is no speed a zone may set, if it is not: a share from `slowest` to 99 per cent,
    /// or a speed in m/s that is that share of `top_mps`.
    pub(crate) fn check(self, slowest: f64, top_mps: Option<f64>) -> Result<(), String> {
        let Some(p) = self.percent(top_mps).filter(|p| p.is_finite()) else {
            return Err(
                "this robot's profile gives no top speed (`[geofence] top_speed_mps`), so a slow \
                 zone takes a share of it in per cent, not m/s"
                    .to_owned(),
            );
        };
        if p < slowest || p > 99.0 {
            return Err(format!(
                "a slow zone lets the robot go {slowest:.0}% to 99% of its top speed, not {}; to \
                 keep the robot out, add the zone with no speed (a keep-out zone)",
                self.words()
            ));
        }
        Ok(())
    }
}

/// One zone.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Zone {
    /// What the operator calls it.
    pub name: String,
    /// Its corners in the map frame, metres, in order around it.
    pub polygon: Vec<[f64; 2]>,
    /// What it does to the robot.
    #[serde(default)]
    pub rule: Rule,
    /// Set in the profile: only an edit of the profile removes it.
    #[serde(default, skip_serializing)]
    pub fixed: bool,
    /// Every room called so or of that kind, instead of the polygon: "hallway".
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub rooms: String,
    /// Only at these hours.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hours: Option<Hours>,
    /// Only while the robot carries this: an id, words for it, or "anything".
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub carrying: String,
    /// Only for what the robot is asked for now, as "slowly, this once".
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub once: bool,
    /// The room it is over now, by its id, as one of every room of a kind.
    #[serde(skip)]
    pub room: String,
}

/// Something the robot has in a hand.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Held {
    /// Its id, or the executor's name for it.
    pub id: String,
    /// What the world model calls it.
    pub name: String,
}

impl Held {
    /// Whether `words`, an id, words of its name or "anything", mean it. What nobody can name may
    /// be any of them.
    #[must_use]
    pub fn is(&self, words: &str) -> bool {
        const ANY: [&str; 3] = ["anything", "something", "any object"];
        let words = crate::search::bare(words).to_lowercase();
        let plain = |text: &str| -> Vec<String> {
            text.to_lowercase()
                .split(|c: char| !c.is_alphanumeric())
                .filter(|w| !w.is_empty())
                .map(|w| crate::mission::check::singular(w).to_owned())
                .collect()
        };
        let known = plain(&format!("{} {}", self.id, self.name));
        self.id == UNKNOWN_HELD
            || ANY.contains(&words.as_str())
            || self.id.eq_ignore_ascii_case(&words)
            || (!words.is_empty() && plain(&words).iter().all(|w| known.contains(w)))
    }
}

/// A room of the world model, as a zone for its kind takes it.
#[derive(Debug, Clone, PartialEq)]
struct Room {
    id: String,
    name: String,
    kind: String,
    outline: Vec<[f64; 2]>,
}

impl Room {
    /// As the operator reads it: "entrance hall (R8)".
    fn said(&self) -> String {
        if self.name.is_empty() {
            self.id.clone()
        } else {
            format!("{} ({})", self.name, self.id)
        }
    }
}

/// What decides which zones are in force, beside the clock.
#[derive(Debug, Clone, Default, PartialEq)]
struct Given {
    /// What the hands hold; none until somebody has said, which may be anything.
    held: Option<Vec<Held>>,
    rooms: Vec<Room>,
    /// The robot on the map.
    at: Option<(f64, f64)>,
}

impl From<&ZoneConfig> for Zone {
    fn from(z: &ZoneConfig) -> Self {
        Self {
            name: z.name.clone(),
            polygon: z.polygon.clone(),
            rule: if z.keep_in {
                Rule::KeepIn
            } else {
                z.slow.map_or(Rule::KeepOut, Rule::Slow)
            },
            fixed: true,
            ..Self::default()
        }
    }
}

impl Default for Zone {
    fn default() -> Self {
        Self {
            name: String::new(),
            polygon: Vec::new(),
            rule: Rule::KeepOut,
            fixed: false,
            rooms: String::new(),
            hours: None,
            carrying: String::new(),
            once: false,
            room: String::new(),
        }
    }
}

impl Zone {
    /// When and over what it holds, for a sentence: " while carrying the kettle, from 22:00 to
    /// 07:00", " this once"; empty for always.
    #[must_use]
    pub fn when(&self) -> String {
        let carrying = match self.carrying.as_str() {
            "" => None,
            "anything" => Some("while carrying anything".to_owned()),
            what => Some(format!("while carrying {what}")),
        };
        let hours = self.hours.as_ref().map(Hours::said);
        let once = self.once.then(|| "this once".to_owned());
        let said: Vec<String> = [carrying, hours, once].into_iter().flatten().collect();
        if said.is_empty() {
            String::new()
        } else {
            format!(" {}", said.join(", "))
        }
    }

    /// Whether it holds only at times: the robot may stand in it as it begins.
    fn comes_and_goes(&self) -> bool {
        self.hours.is_some() || !self.carrying.is_empty() || !self.rooms.is_empty()
    }

    /// Whether its conditions hold at `at_s` with this in the robot's hands, none for not known.
    fn holds(&self, at_s: f64, held: Option<&[Held]>) -> bool {
        let carried = || held.is_none_or(|held| held.iter().any(|h| h.is(&self.carrying)));
        self.hours.as_ref().is_none_or(|h| h.hold(at_s)) && (self.carrying.is_empty() || carried())
    }

    /// What tells it from every other zone in force: its name, and the room of its kind it is over.
    fn key(&self) -> (String, String) {
        (self.name.clone(), self.room.clone())
    }

    /// The zone over each polygon it stands for now: its own, or one for each room of its kind.
    fn over(&self, rooms: &[Room]) -> Vec<Self> {
        if self.rooms.is_empty() {
            return vec![self.clone()];
        }
        self.of_its_kind(rooms)
            .map(|r| Self {
                polygon: r.outline.clone(),
                room: r.id.clone(),
                ..self.clone()
            })
            .collect()
    }

    /// The rooms it stands for as every room of a kind.
    fn of_its_kind<'r>(&self, rooms: &'r [Room]) -> impl Iterator<Item = &'r Room> {
        rooms.iter().filter(|r| {
            r.id.eq_ignore_ascii_case(&self.rooms)
                || [&r.name, &r.kind]
                    .iter()
                    .any(|n| crate::places::same_words(n, &self.rooms))
        })
    }

    /// Whether it keeps the robot out.
    #[must_use]
    pub fn keeps_out(&self) -> bool {
        self.rule == Rule::KeepOut
    }

    /// Whether it keeps the robot in.
    #[must_use]
    pub fn keeps_in(&self) -> bool {
        self.rule == Rule::KeepIn
    }

    /// Where a point it keeps the robot from lies, for a sentence: "inside the keep-out zone
    /// `stairs`", or "outside the keep-in zone `site`".
    #[must_use]
    pub fn kept_from(&self) -> String {
        if self.keeps_in() {
            format!("outside the keep-in zone `{}`", self.name)
        } else {
            format!("inside the keep-out zone `{}`{}", self.name, self.when())
        }
    }

    /// What a move that breaks it does, for a sentence: "enter the keep-out zone `stairs`", or
    /// "leave the keep-in zone `site`".
    #[must_use]
    pub fn broken_by(&self) -> String {
        if self.keeps_in() {
            format!("leave the keep-in zone `{}`", self.name)
        } else {
            format!("enter the keep-out zone `{}`{}", self.name, self.when())
        }
    }

    /// How far along a straight move from `from` to `to` it crosses this zone's edge on the way
    /// out, each time, nearest first.
    #[must_use]
    pub fn exits(&self, from: (f64, f64), to: (f64, f64)) -> Vec<f64> {
        let length = (to.0 - from.0).hypot(to.1 - from.1);
        let mut inside = self.contains(from.0, from.1);
        let mut out = Vec::new();
        for share in self.crossings(from, to) {
            if inside {
                out.push(share * length);
            }
            inside = !inside;
        }
        out
    }

    /// Where a straight move from `from` to `to` meets the zone's edges, as shares of the move,
    /// nearest first, a corner counted once.
    fn crossings(&self, from: (f64, f64), to: (f64, f64)) -> Vec<f64> {
        let (dx, dy) = (to.0 - from.0, to.1 - from.1);
        let corners = self.polygon.len();
        let mut crossings: Vec<f64> = (0..corners)
            .filter_map(|i| {
                let ([x1, y1], [x2, y2]) = (self.polygon[i], self.polygon[(i + 1) % corners]);
                let (ex, ey) = (x2 - x1, y2 - y1);
                let denom = dx * ey - dy * ex;
                if denom.abs() < f64::EPSILON {
                    return None;
                }
                // Where the move meets the edge, as shares of the move and of the edge.
                let along = ((x1 - from.0) * ey - (y1 - from.1) * ex) / denom;
                let on_edge = ((x1 - from.0) * dy - (y1 - from.1) * dx) / denom;
                ((0.0..=1.0).contains(&along) && (0.0..=1.0).contains(&on_edge)).then_some(along)
            })
            .collect();
        crossings.sort_by(f64::total_cmp);
        // Through a corner the move meets both its edges at once.
        crossings.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        crossings
    }

    /// Whether a point is inside.
    #[must_use]
    pub fn contains(&self, x: f64, y: f64) -> bool {
        crate::builtins::inside([x, y], &self.polygon)
    }

    /// How far along a straight move from `from` to `to` it first enters this zone, none when it
    /// never does. A move that starts inside is the way out: it enters only where it comes back
    /// in, or at 0 when it never leaves.
    #[must_use]
    pub fn entered(&self, from: (f64, f64), to: (f64, f64)) -> Option<f64> {
        let crossings = self.crossings(from, to);
        let length = (to.0 - from.0).hypot(to.1 - from.1);
        if self.contains(from.0, from.1) {
            return match crossings.get(1) {
                Some(back_in) => Some(back_in * length),
                None => self.contains(to.0, to.1).then_some(0.0),
            };
        }
        crossings.first().map(|share| share * length)
    }

    /// Its area, by the shoelace formula.
    #[must_use]
    pub fn area(&self) -> f64 {
        crate::builtins::area(&self.polygon)
    }

    /// Why this is not a usable zone, if it is not; the profile's are held to it too.
    pub(crate) fn check(&self) -> Result<(), String> {
        if self.name.trim().is_empty() {
            return Err("a zone needs a name".to_owned());
        }
        if self.keeps_in() && self.comes_and_goes() {
            return Err("a keep-in zone holds always, over one polygon".to_owned());
        }
        // The rooms it stands for come from the map.
        if !self.rooms.is_empty() {
            return Ok(());
        }
        if self.polygon.len() < 3 {
            return Err("a zone needs at least three corners".to_owned());
        }
        if self.polygon.iter().flatten().any(|v| !v.is_finite()) {
            return Err("a zone's corners must be numbers".to_owned());
        }
        if self.polygon.iter().flatten().any(|v| v.abs() > MAX_REACH_M) {
            return Err(format!(
                "a zone's corners must lie within {MAX_REACH_M} m of the map's origin"
            ));
        }
        if self.area() < MIN_AREA_M2 {
            return Err(format!(
                "a zone of {:.2} m² is too small to keep anything out",
                self.area()
            ));
        }
        Ok(())
    }
}

/// A number that changes when the map's cells or geometry do.
fn fingerprint(map: &Value) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    map["info"].to_string().hash(&mut hasher);
    map["data"].to_string().hash(&mut hasher);
    hasher.finish()
}

/// What the robot's hands hold, by the executor's `state`; none when it does not say.
async fn what_is_held(
    robot: &dyn RobotPort,
    (state, hands): (&str, &Hands),
    objects: Option<&TopicRef>,
) -> Option<Vec<Held>> {
    let said = robot
        .latest_fresh_shared(state, crate::mission::STATE, FOLLOW_EVERY, STATE_OLD)
        .await
        .ok()?;
    let ids: Vec<String> = hands
        .all(&said)
        .map(|(_, held)| held)
        .filter(|held| !held.is_empty())
        .collect();
    if ids.is_empty() {
        return Some(Vec::new());
    }
    let known = match objects {
        Some(t) => robot
            .latest_shared(&t.topic, &t.msg_type, FOLLOW_EVERY)
            .await
            .ok(),
        None => None,
    };
    let name = |id: &str| {
        let found = known
            .as_ref()
            .and_then(|k| crate::mission::check::object(k, id))?;
        Some(format!(
            "{} {}",
            crate::text(found, "name"),
            crate::text(found, "label")
        ))
    };
    Some(
        ids.into_iter()
            .map(|id| Held {
                name: name(&id).unwrap_or_default(),
                id,
            })
            .collect(),
    )
}

/// Refuses a message whose coordinates are in another frame than `map`; one that names none is taken
/// to be in it.
pub(crate) fn in_map_frame(message: &Value, map: &str) -> Result<(), String> {
    match message["header"]["frame_id"].as_str() {
        Some(frame) if !frame.is_empty() && frame.trim_start_matches('/') != map => Err(format!(
            "the world model gives it in `{frame}`, not in the map's frame `{map}`"
        )),
        _ => Ok(()),
    }
}

/// The rooms with their outlines in the world model's message `said`; none when it holds no list.
fn rooms_in(said: &Value) -> Option<Vec<Room>> {
    let corner = |p: &Value| Some([p["x"].as_f64()?, p["y"].as_f64()?]);
    Some(
        said["rooms"]
            .as_array()?
            .iter()
            .filter_map(|r| {
                // An outline short of a point would leave part of the room out.
                let outline: Option<Vec<[f64; 2]>> = r["outline"]["points"]
                    .as_array()?
                    .iter()
                    .map(corner)
                    .collect();
                Some(Room {
                    id: crate::text(r, "id").to_owned(),
                    name: crate::places::room_label(r).unwrap_or_default().to_owned(),
                    kind: crate::text(r, "type").to_owned(),
                    outline: outline.filter(|o| o.len() >= 3)?,
                })
            })
            .collect(),
    )
}

/// The world model's rooms on `map`; none when it does not say, or not in that frame.
async fn rooms_of(robot: &dyn RobotPort, topic: Option<&TopicRef>, map: &str) -> Option<Vec<Room>> {
    let topic = topic?;
    let said = robot
        .latest_shared(&topic.topic, &topic.msg_type, FOLLOW_EVERY)
        .await
        .ok()?;
    in_map_frame(&said, map).ok()?;
    rooms_in(&said)
}

/// The first keep-in zone, when keep-in zones are set and none of them holds `(x, y)`.
fn outside_keep_in<'z>(zones: &[&'z Zone], x: f64, y: f64) -> Option<&'z Zone> {
    let mut keep_in = zones.iter().copied().filter(|z| z.keeps_in()).peekable();
    let first = *keep_in.peek()?;
    (!keep_in.any(|z| z.contains(x, y))).then_some(first)
}

/// The operator's zones kept in `file`, each read on its own: one entry a hand edit or another
/// version broke leaves the others keeping the robot out. The file, which the next save rewrites
/// without what was left out, is copied aside first.
fn remembered(file: &std::path::Path) -> Vec<Zone> {
    let entries: Vec<Value> = crate::persist::read_or_default(file);
    let total = entries.len();
    let mut zones = Vec::with_capacity(total);
    for entry in entries {
        match serde_json::from_value::<Zone>(entry.clone())
            .map_err(|e| e.to_string())
            .and_then(|z| z.check().map(|()| z))
        {
            Ok(zone) => zones.push(zone),
            Err(e) => tracing::error!(%entry, error = %e, "a remembered zone is left out"),
        }
    }
    if zones.len() < total {
        let aside = file.with_extension("json.left-out");
        if let Err(e) = std::fs::copy(file, &aside) {
            tracing::error!(error = %e, "the zones file was not copied before zones were left out");
        }
    }
    zones
}

/// A square around `(x, y)`, `half` metres out each way.
fn square(x: f64, y: f64, half: f64) -> Vec<[f64; 2]> {
    vec![
        [x - half, y - half],
        [x + half, y - half],
        [x + half, y + half],
        [x - half, y + half],
    ]
}

/// The profile's zones and the operator's, and a counter every change moves on.
#[derive(Debug)]
pub struct Zones {
    fixed: Vec<Zone>,
    added: Mutex<Vec<Zone>>,
    file: Option<PathBuf>,
    frame: String,
    /// The slowest a slow zone may make the robot, in per cent of its top speed.
    slowest: f64,
    /// The robot's top speed, which a slow zone in m/s is a share of.
    top_mps: Option<f64>,
    version: watch::Sender<u64>,
    given: Mutex<Given>,
    /// The zones in force, over the polygons they stand for now.
    now: Mutex<Arc<[Zone]>>,
    waiting: Mutex<Waiting>,
}

/// Keep-out zones that began while the robot stood in them: not in force until it has left, or it
/// could not leave.
#[derive(Debug, Default)]
struct Waiting {
    /// Each by its [`Zone::key`].
    zones: BTreeSet<(String, String)>,
    /// Whether anybody knew where the robot stands when they were last worked out.
    placed: bool,
}

impl Zones {
    /// The profile's zones, and the operator's remembered in `file` when it exists.
    #[must_use]
    pub fn new(profile: &Profile, file: Option<PathBuf>) -> Arc<Self> {
        let fixed = profile.geofence.zones.iter().map(Zone::from).collect();
        let mut added = file.as_deref().map(remembered).unwrap_or_default();
        // What they were for ended with the NervROS that added them.
        added.retain(|z| !z.once);
        let zones = Self {
            fixed,
            added: Mutex::new(added),
            file,
            frame: profile.ros.map_frame.clone(),
            slowest: profile.geofence.slowest_percent,
            top_mps: profile.geofence.top_speed_mps,
            version: watch::Sender::new(0),
            given: Mutex::default(),
            now: Mutex::new(Arc::from([])),
            waiting: Mutex::default(),
        };
        zones.work_out();
        Arc::new(zones)
    }

    /// These zones as they would be with `held` in the robot's hands: for a plan that has
    /// something in them on its way. None of them waits for the robot to leave it: by then it
    /// stands where the plan has taken it.
    #[must_use]
    pub fn with_held(&self, held: Vec<Held>) -> Self {
        let given = Given {
            held: Some(held),
            at: None,
            ..crate::lock(&self.given).clone()
        };
        let zones = Self {
            fixed: self.fixed.clone(),
            added: Mutex::new(self.lock().clone()),
            file: None,
            frame: self.frame.clone(),
            slowest: self.slowest,
            top_mps: self.top_mps,
            version: watch::Sender::new(0),
            given: Mutex::new(given),
            now: Mutex::new(Arc::from([])),
            waiting: Mutex::default(),
        };
        zones.work_out();
        zones
    }

    /// Whether any zone holds only while something is carried.
    #[must_use]
    pub fn mind_what_is_carried(&self) -> bool {
        self.all().iter().any(|z| !z.carrying.is_empty())
    }

    /// Takes where the robot stands and, when given, the world model's rooms, as they are now.
    fn know(&self, at: Option<(f64, f64)>, rooms: Option<Vec<Room>>) {
        let mut given = crate::lock(&self.given);
        given.at = at.or(given.at);
        if let Some(rooms) = rooms {
            given.rooms = rooms;
        }
    }

    /// The rooms that `zone`, for every room of a kind, covers by the map as last known; none for
    /// any other zone.
    fn covered(&self, zone: &Zone) -> Option<Vec<String>> {
        let given = crate::lock(&self.given);
        let rooms = zone.of_its_kind(&given.rooms).map(Room::said);
        (!zone.rooms.is_empty()).then(|| rooms.collect())
    }

    /// How much of the map `zone` covers, m².
    fn area_of(&self, zone: &Zone) -> f64 {
        let area: f64 = zone
            .over(&crate::lock(&self.given).rooms)
            .iter()
            .map(Zone::area)
            .sum();
        (area * 100.0).round() / 100.0
    }

    /// The zones in force now, one for each polygon they stand for.
    #[must_use]
    pub fn in_force(&self) -> Arc<[Zone]> {
        Arc::clone(&crate::lock(&self.now))
    }

    /// Works out what is in force and tells who follows the zones, whatever that is: the list
    /// changed.
    fn changed(&self) {
        self.work_out();
        self.version.send_modify(|v| *v += 1);
    }

    /// Works out which zones are in force, and tells who follows them when that changed.
    fn work_out(&self) {
        let given = crate::lock(&self.given).clone();
        let at_s = crate::now_s();
        let holding: Vec<Zone> = self
            .all()
            .iter()
            .filter(|z| z.holds(at_s, given.held.as_deref()))
            .flat_map(|z| z.over(&given.rooms))
            .collect();
        let inside = |z: &Zone| given.at.is_some_and(|(x, y)| z.contains(x, y));
        let before = self.in_force();
        let mut waiting = crate::lock(&self.waiting);
        // One that begins round the robot waits, or that turns out to be round it once its place is
        // known; one that ended, or that the robot left, does not.
        let begins = |z: &Zone| !waiting.placed || !before.iter().any(|b| b.key() == z.key());
        let zones: BTreeSet<_> = holding
            .iter()
            .filter(|z| z.keeps_out() && z.comes_and_goes() && inside(z))
            .filter(|z| begins(z) || waiting.zones.contains(&z.key()))
            .map(Zone::key)
            .collect();
        let next: Arc<[Zone]> = holding
            .into_iter()
            .filter(|z| !zones.contains(&z.key()))
            .collect();
        *waiting = Waiting {
            zones,
            placed: given.at.is_some(),
        };
        drop(waiting);
        if *next != *before {
            *crate::lock(&self.now) = next;
            self.version.send_modify(|v| *v += 1);
        }
    }

    /// Follows what decides which zones are in force, until they are gone: the clock, the robot's
    /// place, what `hands` hold by the executor's `state` topic, and the world model's rooms. With
    /// no hands to read, a zone for something carried holds always.
    pub fn follow(
        self: &Arc<Self>,
        robot: Arc<dyn RobotPort>,
        profile: &Profile,
        hands: Option<(String, Hands)>,
    ) {
        let me = Arc::downgrade(self);
        let world = profile.world.clone();
        let base = profile.ros.base_frame.clone();
        // It holds the zones weakly, and ends with them.
        tokio::spawn(async move {
            loop {
                tokio::time::sleep(FOLLOW_EVERY).await;
                let Some(me) = me.upgrade() else { return };
                if !me.all().iter().any(Zone::comes_and_goes) {
                    continue;
                }
                let at = robot
                    .transform(&me.frame, &base)
                    .ok()
                    .map(|t| (t.translation[0], t.translation[1]));
                let rooms = world.as_ref().and_then(|w| w.rooms.as_ref());
                let objects = world.as_ref().and_then(|w| w.objects.as_ref());
                let held = match &hands {
                    Some((topic, hands)) => {
                        what_is_held(robot.as_ref(), (topic, hands), objects).await
                    }
                    None => None,
                };
                let rooms = rooms_of(robot.as_ref(), rooms, &me.frame).await;
                // What does not answer stays as it was known.
                if held.is_some() {
                    crate::lock(&me.given).held = held;
                }
                me.know(at, rooms);
                me.work_out();
            }
        });
    }

    /// The robot's top speed, when the profile gives it.
    #[must_use]
    pub fn top_speed_mps(&self) -> Option<f64> {
        self.top_mps
    }

    /// The keep-out zones in force: the profile's, then the operator's.
    #[must_use]
    pub fn keep_out(&self) -> Vec<Zone> {
        let now = self.in_force();
        now.iter().filter(|z| z.keeps_out()).cloned().collect()
    }

    /// The zones in force that bound where the robot may go, keep-out and keep-in.
    #[must_use]
    pub fn fences(&self) -> Vec<Zone> {
        let now = self.in_force();
        now.iter()
            .filter(|z| z.keeps_out() || z.keeps_in())
            .cloned()
            .collect()
    }

    /// The slow zones a point is in, and the share of the top speed the slowest of them allows.
    #[must_use]
    pub fn slow_at(&self, x: f64, y: f64) -> Option<(Zone, f64)> {
        self.find(|zones| {
            zones
                .iter()
                .filter(|z| z.contains(x, y))
                .filter_map(|z| match z.rule {
                    Rule::Slow(limit) => limit.percent(self.top_mps).map(|p| (z, p)),
                    Rule::KeepOut | Rule::KeepIn => None,
                })
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(z, p)| (z.clone(), p))
        })
    }

    /// What `pick` finds among the zones in force, looked through in place: the queries run per
    /// pose pair, and only the zone found is copied.
    fn find<T>(&self, pick: impl FnOnce(&[Zone]) -> Option<T>) -> Option<T> {
        pick(&self.in_force())
    }

    fn lock(&self) -> MutexGuard<'_, Vec<Zone>> {
        crate::lock(&self.added)
    }

    /// Every zone, in force or not: the profile's, then the operator's.
    #[must_use]
    pub fn all(&self) -> Vec<Zone> {
        let mut all = self.fixed.clone();
        all.extend(self.lock().iter().cloned());
        all
    }

    /// The frame the zones are drawn in.
    #[must_use]
    pub fn frame(&self) -> &str {
        &self.frame
    }

    /// Moves on with every change, for what draws or publishes the zones.
    #[must_use]
    pub fn changes(&self) -> watch::Receiver<u64> {
        self.version.subscribe()
    }

    /// The zone that keeps the robot from a point: a keep-out zone it is in, or, when keep-in
    /// zones are set and none holds it, the first keep-in zone.
    #[must_use]
    pub fn at(&self, x: f64, y: f64) -> Option<Zone> {
        self.find(|zones| {
            let zones: Vec<&Zone> = zones.iter().collect();
            zones
                .iter()
                .copied()
                .find(|z| z.keeps_out() && z.contains(x, y))
                .or_else(|| outside_keep_in(&zones, x, y))
                .cloned()
        })
    }

    /// The first zone a straight move from `a` to `b` breaks, and how far along it does: where it
    /// enters a keep-out zone, or leaves the keep-in zones (a move from one into another does not
    /// leave them).
    #[must_use]
    pub fn crossed(&self, a: (f64, f64), b: (f64, f64)) -> Option<(Zone, f64)> {
        self.find(|zones| {
            let zones: Vec<&Zone> = zones.iter().collect();
            let length = (b.0 - a.0).hypot(b.1 - a.1);
            // Just past an exit: outside every keep-in zone, or into another.
            let gone = |d: f64| {
                let t = if length > 0.0 {
                    ((d + 1e-6) / length).min(1.0)
                } else {
                    1.0
                };
                outside_keep_in(&zones, a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1)).is_some()
            };
            let entered = zones
                .iter()
                .filter(|z| z.keeps_out())
                .filter_map(|z| z.entered(a, b).map(|d| (*z, d)));
            let left = zones.iter().filter(|z| z.keeps_in()).flat_map(|z| {
                z.exits(a, b)
                    .into_iter()
                    .filter(|d| gone(*d))
                    .map(move |d| (*z, d))
            });
            entered
                .chain(left)
                .min_by(|x, y| x.1.total_cmp(&y.1))
                .map(|(z, d)| (z.clone(), d))
        })
    }

    fn save(&self, added: &[Zone]) -> Result<(), String> {
        let Some(file) = &self.file else {
            return Ok(());
        };
        crate::persist::write_json(file, added)
    }

    /// Adds a zone of the operator's.
    ///
    /// # Errors
    ///
    /// The zone is not a usable polygon, its name is taken, or it could not be kept.
    pub fn add(&self, zone: Zone) -> Result<(), String> {
        zone.check()?;
        if let Rule::Slow(limit) = zone.rule {
            limit.check(self.slowest, self.top_mps)?;
        }
        // Checked under the lock it is added under: two adds of one name cannot both pass.
        let mut added = self.lock();
        if self
            .fixed
            .iter()
            .chain(added.iter())
            .any(|z| z.name.eq_ignore_ascii_case(&zone.name))
        {
            return Err(format!("there is already a zone called `{}`", zone.name));
        }
        let mut next = added.clone();
        next.push(Zone {
            fixed: false,
            ..zone
        });
        // Kept first: a zone that could not be kept is not in force either.
        self.save(&next)?;
        *added = next;
        drop(added);
        self.changed();
        Ok(())
    }

    /// Removes a zone of the operator's.
    ///
    /// # Errors
    ///
    /// No such zone, the profile sets it, or the change could not be kept.
    pub fn remove(&self, name: &str) -> Result<(), String> {
        self.removable(name)?;
        let mut added = self.lock();
        let mut next = added.clone();
        // The one named, never two at once.
        let Some(at) = next.iter().position(|z| z.name.eq_ignore_ascii_case(name)) else {
            return Err(format!("there is no zone called `{name}`"));
        };
        next.remove(at);
        // Kept first: a removal that could not be kept leaves the zone in force.
        self.save(&next)?;
        *added = next;
        drop(added);
        self.changed();
        Ok(())
    }

    /// Lets go of the zones that were for what the robot was asked, now that it is done; their
    /// names.
    pub fn end_once(&self) -> Vec<String> {
        let mut added = self.lock();
        let ended: Vec<String> = added.extract_if(.., |z| z.once).map(|z| z.name).collect();
        if ended.is_empty() {
            return ended;
        }
        if let Err(e) = self.save(&added) {
            tracing::warn!(error = %e, "the zones file keeps a zone that has ended; the next start drops it");
        }
        drop(added);
        self.changed();
        ended
    }

    /// Sets a slow zone of the operator's to `limit`; the speed it had.
    ///
    /// # Errors
    ///
    /// No such slow zone, the profile sets it, the speed is out of range, or the change could not
    /// be kept.
    pub fn set_speed(&self, name: &str, limit: SpeedLimit) -> Result<SpeedLimit, String> {
        self.removable(name)?;
        limit.check(self.slowest, self.top_mps)?;
        let mut added = self.lock();
        let mut next = added.clone();
        let Some(zone) = next.iter_mut().find(|z| z.name.eq_ignore_ascii_case(name)) else {
            return Err(format!("there is no zone called `{name}`"));
        };
        let Rule::Slow(was) = zone.rule else {
            return Err(format!(
                "`{name}` keeps the robot out; only a slow zone has a speed"
            ));
        };
        zone.rule = Rule::Slow(limit);
        self.save(&next)?;
        *added = next;
        drop(added);
        self.changed();
        Ok(was)
    }

    /// The zone called `name`, if any.
    #[must_use]
    pub fn named(&self, name: &str) -> Option<Zone> {
        self.all()
            .into_iter()
            .find(|z| z.name.eq_ignore_ascii_case(name))
    }

    /// Why the zone `name` cannot be removed, if it cannot: none has that name, or the profile
    /// sets it.
    ///
    /// # Errors
    ///
    /// The reason, for the model.
    pub fn removable(&self, name: &str) -> Result<(), String> {
        if self.fixed.iter().any(|z| z.name.eq_ignore_ascii_case(name)) {
            return Err(format!(
                "`{name}` is set in the robot's profile; only an edit of the profile removes it"
            ));
        }
        if self
            .lock()
            .iter()
            .any(|z| z.name.eq_ignore_ascii_case(name))
        {
            Ok(())
        } else {
            let names: Vec<String> = self.all().into_iter().map(|z| z.name).collect();
            Err(format!(
                "there is no zone called `{name}`; the zones are: {}",
                if names.is_empty() {
                    "none".to_owned()
                } else {
                    names.join(", ")
                }
            ))
        }
    }
}

/// `geofence`: keep-out and slow zones, listed, added, slowed and removed in chat.
pub(crate) struct GeofenceTool {
    spec: ToolSpec,
    zones: Arc<Zones>,
    places: Arc<Places>,
    robot: Arc<dyn RobotPort>,
    profile: Profile,
    /// The keep-in zone `propose` drew last with a fingerprint of the map it came from, until
    /// `approve` adds it or the map changes.
    proposed: Mutex<Option<(Vec<[f64; 2]>, u64)>>,
}

impl GeofenceTool {
    /// The tool over the robot's zones.
    #[must_use]
    pub(crate) fn new(
        profile: &Profile,
        zones: Arc<Zones>,
        places: Arc<Places>,
        robot: Arc<dyn RobotPort>,
    ) -> Self {
        let spec = ToolSpec::new(
            "geofence",
            "Zones on the map. A keep-out zone the robot may not be sent into, and Nav2 keeps its \
             paths out of. A slow zone the robot may enter no faster than slow_percent of its top \
             speed (or slow_mps), and Nav2 slows down in. list them; add one around a room (id or \
             name), an object (id), a place (name) or a polygon of map corners [[x, y], ...]: a \
             keep-out zone, a slow zone when slow_percent or slow_mps is given above 0, or with \
             keep_in a keep-in zone the robot stays inside (where none reaches is kept out). With \
             rooms it is every room of a kind (\"hallway\"), also ones found later; with carrying \
             it holds only while the robot carries that (\"never take the kettle into the \
             bedroom\"), with hours only then (\"not at night\"), and with once only until what they \
             ask for now is done (\"slowly this once\"). speed changes a slow zone's speed; remove \
             one the operator added, only when they ask for it to go and never to make way for a \
             mission; propose draws a keep-in zone round the mapped space the robot stands in (its \
             openings cut where the floor runs on beyond them), and approve adds that one (`site` \
             unless named). Removing a zone or speeding one up needs the operator's approval; a \
             zone the profile sets cannot be changed here.",
            json!({
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["list", "add", "speed", "remove", "propose", "approve"]},
                    "name": {"type": "string", "description": "The zone's name; for add, defaults to what it is around"},
                    "room": {"type": "string", "description": "One room, by its id or name"},
                    "rooms": {"type": "string", "description": "Instead of room: every room of this kind or name, such as hallway"},
                    "carrying": {"type": "string", "description": "Only while the robot carries this: an id, words such as kettle, or anything"},
                    "hours": {"type": "string", "description": "Only then, such as \"22:00 to 07:00\", \"night\" or \"sunday\""},
                    "once": {"type": "boolean", "description": "Only for what they ask for now: it goes by itself when that is done"},
                    "object": {"type": "string"},
                    "place": {"type": "string"},
                    "polygon": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                    "margin_m": {"type": "number", "description": "Kept clear around an object or a place; default 0.3"},
                    "slow_percent": {"type": "number", "description": "A slow zone: how fast the robot may go in it, in per cent of its top speed"},
                    "slow_mps": {"type": "number", "description": "A slow zone: how fast the robot may go in it, m/s"},
                    "keep_in": {"type": "boolean", "description": "A keep-in zone: the robot stays inside it, as within a site's boundary"},
                },
                "required": ["action"],
            }),
            Risk::Observe,
        );
        Self {
            spec,
            zones,
            places,
            robot,
            profile: profile.clone(),
            proposed: Mutex::new(None),
        }
    }

    async fn latest(&self, topic: Option<&crate::profile::TopicRef>) -> Value {
        match topic {
            Some(t) => self
                .robot
                .latest(&t.topic, &t.msg_type, WORLD_WAIT)
                .await
                .unwrap_or(Value::Null),
            None => Value::Null,
        }
    }

    /// Where the robot stands on the map; none when that is not known now.
    fn stands(&self) -> Option<(f64, f64)> {
        let (map, base) = (&self.profile.ros.map_frame, &self.profile.ros.base_frame);
        let t = self.robot.transform(map, base).ok()?;
        Some((t.translation[0], t.translation[1]))
    }

    /// Draws a keep-in zone round the mapped space the robot stands in, from `[world] map`, and
    /// keeps it for `approve`.
    async fn propose(&self) -> ToolOutcome {
        let topic = self.profile.world.as_ref().and_then(|w| w.map.as_ref());
        let map = self.latest(topic).await;
        if map.is_null() {
            return ToolOutcome::failed("no map yet on the profile's [world] map".to_owned());
        }
        if let Err(why) = in_map_frame(&map, &self.profile.ros.map_frame) {
            return ToolOutcome::failed(why);
        }
        let grid = match super::boundary::Grid::read(&map) {
            Ok(grid) => grid,
            Err(why) => return ToolOutcome::failed(why),
        };
        let Some((x, y)) = self.stands() else {
            return ToolOutcome::refused(
                "where the robot stands is not known now: the outline starts from it".to_owned(),
            );
        };
        let rule = super::boundary::OutlineRule::default();
        match super::boundary::outline(&grid, [x, y], &rule) {
            Ok(polygon) => {
                let area = crate::builtins::area(&polygon);
                let message = format!(
                    "drew a keep-in zone round the mapped space: {} corners, {area:.0} m²; approve \
                     adds it as `site`, or redraw it by its corners",
                    polygon.len()
                );
                *crate::lock(&self.proposed) = Some((polygon.clone(), fingerprint(&map)));
                ToolOutcome {
                    message,
                    ..ToolOutcome::ok(json!({
                        "proposed": polygon,
                        "area_m2": (area * 10.0).round() / 10.0,
                    }))
                }
            }
            Err(why) => ToolOutcome::failed(why),
        }
    }

    /// A room's outline from the world model, and its name.
    async fn room(&self, room: &str) -> Result<(String, Vec<[f64; 2]>), String> {
        let topic = self.profile.world.as_ref().and_then(|w| w.rooms.as_ref());
        let rooms = self.latest(topic).await;
        in_map_frame(&rooms, &self.profile.ros.map_frame)?;
        let rooms: Vec<&Value> = rooms["rooms"].as_array().into_iter().flatten().collect();
        // By id, else name, else type; a type several rooms share must not fence only one.
        let tier = ["id", "name", "type"].iter().find_map(|key| {
            let hits: Vec<&Value> = rooms
                .iter()
                .copied()
                .filter(|r| {
                    r[key]
                        .as_str()
                        .is_some_and(|v| crate::places::same_words(v, room))
                })
                .collect();
            (!hits.is_empty()).then_some(hits)
        });
        let found = match tier.as_deref() {
            Some([one]) => *one,
            Some(many) => {
                let ids: Vec<&str> = many.iter().filter_map(|r| r["id"].as_str()).collect();
                return Err(format!(
                    "`{room}` is {} rooms ({}): add each by its id, with a name of its own",
                    many.len(),
                    ids.join(", ")
                ));
            }
            None => {
                return Err(format!(
                    "the world model has no room `{room}`; list_places names them"
                ));
            }
        };
        // A point dropped would shrink the fence: a broken outline is no fence at all.
        let polygon: Option<Vec<[f64; 2]>> = found["outline"]["points"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|p| Some([p["x"].as_f64()?, p["y"].as_f64()?]))
            .collect();
        let Some(polygon) = polygon else {
            return Err(format!(
                "the world model's outline of `{room}` has a point without x or y"
            ));
        };
        let name = crate::places::room_label(found).unwrap_or(room);
        Ok((name.to_owned(), polygon))
    }

    /// A square about an object from the world model, `margin` clear of it, and its label.
    async fn object(&self, id: &str, margin: f64) -> Result<(String, Vec<[f64; 2]>), String> {
        let topic = self.profile.world.as_ref().and_then(|w| w.objects.as_ref());
        let objects = self.latest(topic).await;
        in_map_frame(&objects, &self.profile.ros.map_frame)?;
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
        let p = &found["pose"]["position"];
        let (Some(x), Some(y)) = (p["x"].as_f64(), p["y"].as_f64()) else {
            return Err(format!("`{id}` has no position in the world model"));
        };
        // Wide enough for any turn of the object's box.
        let size = &found["size"];
        let half = size["x"]
            .as_f64()
            .unwrap_or(0.0)
            .hypot(size["y"].as_f64().unwrap_or(0.0))
            / 2.0;
        let label = found["label"]
            .as_str()
            .filter(|l| !l.is_empty())
            .unwrap_or(id);
        Ok((label.to_owned(), square(x, y, half + margin)))
    }

    /// The speed `args` ask for, if they ask for one.
    fn speed_in(args: &Value) -> Option<SpeedLimit> {
        args["slow_percent"]
            .as_f64()
            .map(SpeedLimit::Percent)
            .or_else(|| args["slow_mps"].as_f64().map(SpeedLimit::Mps))
    }

    /// The zone `args` ask for, with its name, or why there is none.
    async fn zone_for(&self, args: &Value) -> Result<Zone, String> {
        let margin = args["margin_m"]
            .as_f64()
            .filter(|m| m.is_finite() && *m >= 0.0)
            .unwrap_or(MARGIN_M);
        let text = |key: &str| args[key].as_str().filter(|v| !v.is_empty());
        let (default, polygon) = if let Some(kind) = text("rooms") {
            (format!("every {kind}"), Vec::new())
        } else if let Some(room) = text("room") {
            self.room(room).await?
        } else if let Some(id) = text("object") {
            self.object(id, margin).await?
        } else if let Some(place) = text("place") {
            let all = self.places.all();
            let Some(p) = crate::places::find(&all, place).cloned() else {
                return Err(format!(
                    "`{place}` is not a known place; list_places names them"
                ));
            };
            (p.name, square(p.pose.x, p.pose.y, PLACE_HALF_M + margin))
        } else if let Some(points) = args["polygon"].as_array() {
            let polygon: Option<Vec<[f64; 2]>> = points
                .iter()
                .map(|p| Some([p.get(0)?.as_f64()?, p.get(1)?.as_f64()?]))
                .collect();
            let Some(polygon) = polygon else {
                return Err("polygon is a list of [x, y] map corners, in metres".to_owned());
            };
            ("zone".to_owned(), polygon)
        } else {
            return Err("add needs a room, rooms, an object, a place or a polygon".to_owned());
        };
        let name = text("name").map_or(default, |n| n.trim().to_owned());
        Ok(Zone {
            name,
            polygon,
            // No speed at all is a zone the robot may not enter: a model asks for 0% to mean it.
            rule: if args["keep_in"].as_bool() == Some(true) {
                Rule::KeepIn
            } else {
                Self::speed_in(args)
                    .filter(|l| match l {
                        SpeedLimit::Percent(v) | SpeedLimit::Mps(v) => *v > 0.0,
                    })
                    .map_or(Rule::KeepOut, Rule::Slow)
            },
            fixed: false,
            rooms: text("rooms").unwrap_or_default().to_owned(),
            hours: text("hours").map(Hours::read).transpose()?,
            carrying: text("carrying").unwrap_or_default().to_owned(),
            once: args["once"].as_bool() == Some(true),
            room: String::new(),
        })
    }

    async fn add(&self, args: &Value) -> ToolOutcome {
        let zone = match self.zone_for(args).await {
            Ok(z) => z,
            Err(why) => return ToolOutcome::failed(why),
        };
        if !zone.carrying.is_empty() && self.profile.mission.is_none() {
            return ToolOutcome::refused(
                "nothing tells what this robot's hands hold (its profile has no `[mission]`), so \
                 no zone can hold only while it carries something"
                    .to_owned(),
            );
        }
        // It holds from now on, not from the next look at the robot and the map, and the answer
        // says where.
        let stands = self.stands();
        let rooms = if zone.rooms.is_empty() {
            None
        } else {
            let topic = self.profile.world.as_ref().and_then(|w| w.rooms.as_ref());
            let said = self.latest(topic).await;
            if let Err(why) = in_map_frame(&said, &self.profile.ros.map_frame) {
                return ToolOutcome::failed(why);
            }
            rooms_in(&said)
        };
        self.zones.know(stands, rooms);
        if zone.keeps_in() {
            // Outside a keep-in zone the robot could be sent nowhere but back in.
            if !stands.is_some_and(|(x, y)| zone.contains(x, y)) {
                return ToolOutcome::refused(format!(
                    "the robot does not stand inside `{}` (or where it stands is not known): a \
                     keep-in zone goes round where the robot is",
                    zone.name
                ));
            }
        }
        // A keep-out zone around the robot would leave it no way out, so it is refused, unless it
        // comes and goes: that one waits until the robot has left it.
        if zone.keeps_out() && !zone.comes_and_goes() {
            // Not knowing where the robot stands is no proof it stands outside.
            let Some((x, y)) = stands else {
                return ToolOutcome::refused(format!(
                    "where the robot stands is not known now, so `{}` cannot be checked against \
                     it: try again once it is placed on the map",
                    zone.name
                ));
            };
            if zone.contains(x, y) {
                return ToolOutcome::refused(format!(
                    "the robot stands inside `{}`: move it out first, or it could not move at \
                     all",
                    zone.name
                ));
            }
        }
        let area = self.zones.area_of(&zone);
        let name = zone.name.clone();
        let covered = self.zones.covered(&zone);
        let mut message = match zone.rule {
            Rule::KeepOut => format!("added the keep-out zone `{name}`{}", zone.when()),
            Rule::KeepIn => format!("added the keep-in zone `{name}`: the robot stays inside it"),
            Rule::Slow(limit) => format!(
                "added the slow zone `{name}`: the robot goes at most {} in it{}",
                limit.words(),
                zone.when()
            ),
        };
        let mut data = json!({"added": name, "area_m2": area});
        if !zone.once {
            data["kept"] = json!(KEPT);
        }
        if let Some(covered) = covered {
            let kind = &zone.rooms;
            let _ = if covered.is_empty() {
                write!(
                    message,
                    "; no room on the map is a {kind} yet: it holds as soon as one is"
                )
            } else {
                write!(
                    message,
                    "; it covers {} now, and every {kind} found later",
                    covered.join(", ")
                )
            };
            data["covers"] = json!(covered);
        }
        match self.zones.add(zone) {
            Ok(()) => ToolOutcome {
                message,
                ..ToolOutcome::ok(data)
            },
            Err(why) => ToolOutcome::failed(why),
        }
    }

    /// The speed a slow zone has, and the speed `args` would give it.
    fn speeds(&self, args: &Value) -> Result<(SpeedLimit, SpeedLimit), String> {
        let name = args["name"].as_str().unwrap_or_default();
        let Some(zone) = self.zones.named(name) else {
            return Err(format!("there is no zone called `{name}`"));
        };
        let Rule::Slow(now) = zone.rule else {
            return Err(format!(
                "`{name}` keeps the robot out; only a slow zone has a speed"
            ));
        };
        let Some(next) = Self::speed_in(args) else {
            return Err("speed needs slow_percent or slow_mps".to_owned());
        };
        Ok((now, next))
    }

    /// Whether `next` lets the robot go faster than `now`; a speed in m/s against one in per cent
    /// counts as faster when the top speed that would compare them is unknown.
    fn faster(&self, now: SpeedLimit, next: SpeedLimit) -> bool {
        let top = self.zones.top_speed_mps();
        match (now.percent(top), next.percent(top)) {
            (Some(a), Some(b)) => b > a,
            _ => true,
        }
    }
}

#[async_trait]
impl Tool for GeofenceTool {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    async fn assess(&self, args: &Value) -> Option<Result<Assessment, ToolOutcome>> {
        let name = args["name"].as_str().unwrap_or_default();
        let reason = match args["action"].as_str() {
            Some("remove") => {
                // Nothing to ask the operator about a zone that is not there, or that only they can
                // remove.
                if let Err(why) = self.zones.removable(name) {
                    return Some(Err(ToolOutcome::failed(why)));
                }
                match self.zones.named(name).map(|z| z.rule) {
                    Some(Rule::Slow(limit)) => format!(
                        "removes the slow zone `{name}`: the robot may go faster than {} there \
                         again",
                        limit.words()
                    ),
                    Some(Rule::KeepIn) => {
                        format!("removes the keep-in zone `{name}`: the robot may leave it again")
                    }
                    _ => {
                        format!("removes the keep-out zone `{name}`: the robot may go there again")
                    }
                }
            }
            Some("speed") => {
                if let Err(why) = self.zones.removable(name) {
                    return Some(Err(ToolOutcome::failed(format!(
                        "{why}. A new slow zone is added: action add, around a room, an object or \
                         a place, with slow_percent"
                    ))));
                }
                let (now, next) = match self.speeds(args) {
                    Ok(s) => s,
                    Err(why) => return Some(Err(ToolOutcome::failed(why))),
                };
                // Slowing a zone only makes the robot more careful: free.
                if !self.faster(now, next) {
                    return None;
                }
                format!(
                    "lets the robot go faster in the slow zone `{name}`: {} instead of {}",
                    next.words(),
                    now.words()
                )
            }
            Some("approve") => {
                "adds the proposed keep-in zone: the robot stays inside it, and everything the \
                 outline leaves out is kept out"
                    .to_owned()
            }
            _ => return None,
        };
        Some(Ok(Assessment {
            risk: Risk::Annotate,
            resources: Vec::new(),
            reason,
            args: None,
        }))
    }

    fn always_asks(&self, args: &Value) -> bool {
        // A keep-out or keep-in zone's removal, and a keep-in zone's approval, are asked every
        // time; a slow zone's removal may be allowed for the session.
        match args["action"].as_str() {
            Some("approve") => true,
            Some("remove") => self
                .zones
                .named(args["name"].as_str().unwrap_or_default())
                .is_none_or(|z| z.keeps_out() || z.keeps_in()),
            _ => false,
        }
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        match args["action"].as_str().unwrap_or("list") {
            "list" => {
                let now = self.zones.in_force();
                let zones: Vec<Value> = self
                    .zones
                    .all()
                    .iter()
                    .map(|z| {
                        let mut out = json!({
                            "name": z.name,
                            "kind": match z.rule {
                                Rule::KeepOut => "keep_out",
                                Rule::KeepIn => "keep_in",
                                Rule::Slow(_) => "slow",
                            },
                            "set_in": if z.fixed { "profile" } else { "chat" },
                            "area_m2": self.zones.area_of(z),
                        });
                        if let Rule::Slow(limit) = z.rule {
                            out["speed"] = json!(limit.words());
                        }
                        if let Some(covered) = self.zones.covered(z) {
                            out["rooms"] = json!(format!("every {}", z.rooms));
                            out["covers"] = json!(covered);
                        } else {
                            out["polygon"] = json!(z.polygon);
                        }
                        if !z.when().is_empty() {
                            out["holds"] = json!(z.when().trim());
                            out["in_force"] = json!(now.iter().any(|n| n.name == z.name));
                        }
                        out
                    })
                    .collect();
                ToolOutcome::ok(json!({"frame": self.zones.frame(), "zones": zones}))
            }
            "add" => self.add(&args).await,
            "propose" => self.propose().await,
            "approve" => {
                let Some((polygon, drawn_from)) = crate::lock(&self.proposed).clone() else {
                    return ToolOutcome::failed("nothing is proposed: propose first".to_owned());
                };
                let topic = self.profile.world.as_ref().and_then(|w| w.map.as_ref());
                if fingerprint(&self.latest(topic).await) != drawn_from {
                    crate::lock(&self.proposed).take();
                    return ToolOutcome::failed(
                        "the map changed since the proposal was drawn: propose again".to_owned(),
                    );
                }
                let name = args["name"].as_str().unwrap_or("site");
                let outcome = self
                    .add(&json!({"action": "add", "name": name, "polygon": polygon, "keep_in": true}))
                    .await;
                if outcome.message.starts_with("added") {
                    crate::lock(&self.proposed).take();
                }
                outcome
            }
            "speed" => {
                let name = args["name"].as_str().unwrap_or_default();
                let next = match self.speeds(&args) {
                    Ok((_, next)) => next,
                    Err(why) => return ToolOutcome::failed(why),
                };
                match self.zones.set_speed(name, next) {
                    Ok(was) => ToolOutcome {
                        message: format!(
                            "the slow zone `{name}` now lets the robot go {} (was {})",
                            next.words(),
                            was.words()
                        ),
                        ..ToolOutcome::ok(json!({"zone": name, "speed": next.words()}))
                    },
                    Err(why) => ToolOutcome::failed(why),
                }
            }
            "remove" => {
                let name = args["name"].as_str().unwrap_or_default();
                let kind = match self.zones.named(name).map(|z| z.rule) {
                    Some(Rule::Slow(_)) => "slow",
                    Some(Rule::KeepIn) => "keep-in",
                    _ => "keep-out",
                };
                match self.zones.remove(name) {
                    Ok(()) => ToolOutcome {
                        message: format!("removed the {kind} zone `{name}`"),
                        ..ToolOutcome::ok(json!({"removed": name}))
                    },
                    Err(why) => ToolOutcome::failed(why),
                }
            }
            other => ToolOutcome::failed(format!(
                "action `{other}` is not one of list, add, speed, remove, propose, approve"
            )),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_broken_remembered_zone_leaves_the_others_in_force() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("zones.json");
        let good = json!({"name": "hall", "polygon": [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]});
        let broken = json!({"name": "", "polygon": "garbled"});
        std::fs::write(&file, json!([good, broken]).to_string()).unwrap();
        let zones = remembered(&file);
        assert_eq!(zones.len(), 1);
        assert_eq!(zones[0].name, "hall");
        assert!(
            dir.path().join("zones.json.left-out").exists(),
            "the file is kept aside"
        );
    }

    fn zone(name: &str, polygon: &[[f64; 2]]) -> Zone {
        Zone {
            name: name.into(),
            polygon: polygon.to_vec(),
            rule: Rule::KeepOut,
            fixed: false,
            ..Zone::default()
        }
    }

    fn bare_profile() -> Profile {
        toml::from_str("[robot]\nname = \"x\"\n[models]\nfile = \"m.toml\"\n").unwrap()
    }

    /// The zones in force of a robot at `at` with `held` in its hands and these rooms on its map.
    fn given(zones: &Zones, at: (f64, f64), held: &[&str], rooms: Vec<Room>) -> Vec<String> {
        let held = held.iter().map(|name| Held {
            id: "O1".to_owned(),
            name: (*name).to_owned(),
        });
        *crate::lock(&zones.given) = Given {
            held: Some(held.collect()),
            rooms,
            at: Some(at),
        };
        zones.work_out();
        let now = zones.in_force();
        now.iter().map(|z| z.name.clone()).collect()
    }

    const UNIT: [[f64; 2]; 4] = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];

    #[test]
    fn a_plan_that_carries_something_back_to_where_the_robot_stands_meets_the_zone_there() {
        let profile: Profile =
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
        // It stands in the bedroom with empty hands, and is to fetch the mug from elsewhere.
        assert!(given(&zones, (0.0, 0.0), &[], Vec::new()).is_empty());
        let mug = Held {
            id: "mug_4".to_owned(),
            name: String::new(),
        };
        assert!(zones.at(0.0, 0.0).is_none());
        assert!(zones.with_held(vec![mug]).at(0.0, 0.0).is_some());
    }

    #[test]
    fn a_zone_for_something_carried_waits_until_the_robot_has_left_it() {
        let zones = Zones::new(&bare_profile(), None);
        zones
            .add(Zone {
                carrying: "kettle".into(),
                ..zone("bedroom", &UNIT)
            })
            .unwrap();
        let changes = zones.changes();
        let (inside, outside) = ((0.5, 0.5), (3.0, 0.5));
        assert!(given(&zones, inside, &[], Vec::new()).is_empty());
        let before = *changes.borrow();
        assert!(
            given(&zones, inside, &["old kettle"], Vec::new()).is_empty(),
            "picked up in there: it has to get out"
        );
        assert_eq!(*changes.borrow(), before);
        assert_eq!(
            given(&zones, outside, &["old kettle"], Vec::new()),
            ["bedroom"]
        );
        assert!(*changes.borrow() > before, "Nav2's masks hear of it");
        assert!(zones.at(0.5, 0.5).is_some());
        assert!(given(&zones, outside, &["mug"], Vec::new()).is_empty());
        assert_eq!(zones.all().len(), 1, "listed, whether it holds now or not");
    }

    #[test]
    fn a_zone_for_something_carried_holds_while_nobody_knows_what_is() {
        let zones = Zones::new(&bare_profile(), None);
        let kettle = Zone {
            carrying: "the kettles".into(),
            ..zone("bedroom", &UNIT)
        };
        zones.add(kettle).unwrap();
        let away = (3.0, 0.5);
        assert!(zones.at(0.5, 0.5).is_some(), "nobody has said yet");
        assert!(given(&zones, away, &["mug"], Vec::new()).is_empty());
        assert_eq!(
            given(&zones, away, &["old kettle"], Vec::new()),
            ["bedroom"]
        );
        crate::lock(&zones.given).held = Some(vec![Held {
            id: UNKNOWN_HELD.to_owned(),
            name: String::new(),
        }]);
        zones.work_out();
        assert!(zones.at(0.5, 0.5).is_some(), "it may be the kettle");
        let glass = Held {
            id: "O3".into(),
            name: "wine glass".into(),
        };
        assert!(glass.is("the glasses") && !glass.is("the glass jar"));
    }

    #[test]
    fn of_every_room_of_a_kind_only_the_one_round_the_robot_waits() {
        let zones = Zones::new(&bare_profile(), None);
        let room = |id: &str, x: f64| Room {
            id: id.into(),
            name: String::new(),
            kind: "bathroom".into(),
            outline: UNIT.iter().map(|[a, b]| [a + x, *b]).collect(),
        };
        zones
            .add(Zone {
                rooms: "bathroom".into(),
                ..zone("bathrooms", &[])
            })
            .unwrap();
        let (two, three) = (
            vec![room("R2", 0.0), room("R5", 5.0)],
            vec![room("R2", 0.0), room("R5", 5.0), room("R7", 9.0)],
        );
        assert_eq!(given(&zones, (0.5, 0.5), &[], two), ["bathrooms"]);
        assert!(zones.at(5.5, 0.5).is_some() && zones.at(0.5, 0.5).is_none());
        // Mapped round a robot that is on its way: it has to get out of that one too.
        given(&zones, (9.5, 0.5), &[], three);
        assert!(zones.at(0.5, 0.5).is_some() && zones.at(9.5, 0.5).is_none());
    }

    #[test]
    fn a_zone_found_to_be_round_the_robot_after_a_restart_waits() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("zones.json");
        let night = Zone {
            hours: Some(serde_json::from_value(json!({"from": 0, "to": 0})).unwrap()),
            ..zone("kitchen", &UNIT)
        };
        let zones = Zones::new(&bare_profile(), Some(file.clone()));
        zones.know(Some((0.5, 0.5)), None);
        zones.add(night).unwrap();
        assert!(zones.at(0.5, 0.5).is_none(), "added while it stands there");
        let again = Zones::new(&bare_profile(), Some(file));
        assert!(again.at(0.5, 0.5).is_some(), "nobody knows where it stands");
        assert!(given(&again, (0.5, 0.5), &[], Vec::new()).is_empty());
        assert_eq!(given(&again, (3.0, 0.5), &[], Vec::new()), ["kitchen"]);
    }

    #[test]
    fn a_zone_for_this_once_ends_with_it_and_with_a_restart() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("zones.json");
        let zones = Zones::new(&bare_profile(), Some(file.clone()));
        let slow = Rule::Slow(SpeedLimit::Percent(40.0));
        zones.add(zone("stairs", &UNIT)).unwrap();
        for name in ["once", "again"] {
            let once = Zone {
                rule: slow,
                once: true,
                ..zone(name, &UNIT)
            };
            assert_eq!(once.when(), " this once");
            zones.add(once).unwrap();
            assert!(zones.slow_at(0.5, 0.5).is_some());
            let names = |zones: &Zones| -> Vec<String> {
                zones.all().into_iter().map(|z| z.name).collect()
            };
            assert_eq!(
                names(&Zones::new(&bare_profile(), Some(file.clone()))),
                ["stairs"]
            );
            assert_eq!(zones.end_once(), [name]);
            assert_eq!(names(&zones), ["stairs"], "what was to last stays");
            assert!(zones.slow_at(0.5, 0.5).is_none());
        }
    }

    #[test]
    fn a_zone_for_a_kind_of_room_follows_the_map() {
        let zones = Zones::new(&bare_profile(), None);
        zones
            .add(Zone {
                rooms: "hallway".into(),
                rule: Rule::Slow(SpeedLimit::Percent(40.0)),
                ..zone("corridors", &[])
            })
            .unwrap();
        let room = |id: &str, kind: &str, x: f64| Room {
            id: id.into(),
            name: kind.into(),
            kind: kind.into(),
            outline: UNIT.iter().map(|[a, b]| [a + x, *b]).collect(),
        };
        let away = (9.0, 9.0);
        assert!(given(&zones, away, &[], vec![room("R1", "kitchen", 0.0)]).is_empty());
        let two = vec![room("R1", "Hallway", 0.0), room("R2", "hallway", 5.0)];
        assert_eq!(given(&zones, away, &[], two), ["corridors", "corridors"]);
        assert!(zones.slow_at(5.5, 0.5).is_some() && zones.slow_at(3.0, 0.5).is_none());
    }

    fn l_shape() -> Zone {
        // An L: concave, as a room often is.
        zone(
            "l",
            &[
                [0.0, 0.0],
                [4.0, 0.0],
                [4.0, 1.0],
                [1.0, 1.0],
                [1.0, 4.0],
                [0.0, 4.0],
            ],
        )
    }

    #[test]
    fn a_point_is_inside_a_concave_zone_only_where_it_is() {
        let l = l_shape();
        assert!(l.contains(0.5, 3.0));
        assert!(l.contains(3.5, 0.5));
        assert!(!l.contains(2.0, 2.0), "the L's notch is outside");
        assert!((l.area() - 7.0).abs() < 1e-9);
    }

    #[test]
    fn a_walk_enters_a_zone_where_it_crosses_its_edge() {
        let box_ = zone("box", &[[2.0, -1.0], [3.0, -1.0], [3.0, 1.0], [2.0, 1.0]]);
        assert_eq!(box_.entered((0.0, 0.0), (1.5, 0.0)), None, "stops short");
        let d = box_.entered((0.0, 0.0), (5.0, 0.0)).unwrap();
        assert!((d - 2.0).abs() < 1e-9, "{d}");
        assert_eq!(box_.entered((2.5, 0.0), (5.0, 0.0)), None, "walks out");
        assert_eq!(box_.entered((2.5, 0.0), (2.8, 0.0)), Some(0.0), "stays in");
        // Out of one arm of the L, across its notch, and back in through the other.
        let back_in = l_shape().entered((0.5, 3.5), (3.5, 0.5)).unwrap();
        assert!((back_in - 2.5 * 2_f64.sqrt()).abs() < 1e-9, "{back_in}");
    }

    #[test]
    fn a_keep_in_zone_keeps_out_what_no_keep_in_zone_holds_and_a_move_leaving_them() {
        let profile: Profile = toml::from_str(
            "[robot]\nname = \"x\"\n[models]\nfile = \"m.toml\"\n\
             [[geofence.zone]]\nname = \"site\"\nkeep_in = true\n\
             polygon = [[0, 0], [10, 0], [10, 10], [0, 10]]\n\
             [[geofence.zone]]\nname = \"annex\"\nkeep_in = true\n\
             polygon = [[10, 0], [14, 0], [14, 4], [10, 4]]\n\
             [[geofence.zone]]\nname = \"pit\"\npolygon = [[4, 4], [6, 4], [6, 6], [4, 6]]\n",
        )
        .unwrap();
        let zones = Zones::new(&profile, None);
        assert!(zones.at(2.0, 2.0).is_none());
        assert_eq!(zones.at(5.0, 5.0).map(|z| z.name), Some("pit".to_owned()));
        let out = zones.at(2.0, 12.0).unwrap();
        assert_eq!(out.kept_from(), "outside the keep-in zone `site`");
        assert!(
            zones.at(12.0, 2.0).is_none(),
            "the annex is a keep-in zone too"
        );
        // North through the site's edge: it leaves both keep-in zones at y 10.
        let (zone, d) = zones.crossed((2.0, 8.0), (2.0, 12.0)).unwrap();
        assert_eq!(zone.broken_by(), "leave the keep-in zone `site`");
        assert!((d - 2.0).abs() < 1e-6, "{d}");
        // East from the site into the annex leaves neither.
        assert!(zones.crossed((8.0, 2.0), (12.0, 2.0)).is_none());
        // From outside back in is the way back, not a breach.
        assert!(zones.crossed((2.0, 12.0), (2.0, 8.0)).is_none());
        // The pit still keeps the robot out inside the site.
        let (pit, d) = zones.crossed((1.0, 5.0), (9.0, 5.0)).unwrap();
        assert_eq!(pit.name, "pit");
        assert!((d - 3.0).abs() < 1e-6, "{d}");
        assert_eq!(zones.fences().len(), 3);
        assert_eq!(zones.keep_out().len(), 1);
    }

    fn tool_on(robot: nervros_ros::fake::FakeRobot) -> (GeofenceTool, Arc<Zones>) {
        let profile: Profile = toml::from_str(
            "[robot]\nname = \"x\"\n[models]\nfile = \"m.toml\"\n\
             [world]\nrooms = { topic = \"/rooms\", type = \"canopy_msgs/msg/RoomArray\" }\n\
             objects = { topic = \"/objects\", type = \"canopy_msgs/msg/WorldObjectArray\" }\n\
             [[place]]\nname = \"dock\"\npose = { x = 8.0, y = 8.0 }\n",
        )
        .unwrap();
        let zones = Zones::new(&profile, None);
        let places = Places::new(&profile, None);
        let tool = GeofenceTool::new(&profile, Arc::clone(&zones), places, Arc::new(robot));
        (tool, zones)
    }

    fn flat() -> nervros_ros::fake::FakeRobot {
        let square = |x: f64, y: f64| json!([{"x": x, "y": y}, {"x": x + 4.0, "y": y}, {"x": x + 4.0, "y": y + 4.0}, {"x": x, "y": y + 4.0}]);
        nervros_ros::fake::FakeRobot::new()
            .with_topic(
                "/rooms",
                json!({"rooms": [
                    {"id": "R1", "name": "living room", "outline": {"points": square(0.0, 0.0)}},
                    {"id": "R2", "name": "kitchen", "outline": {"points": square(4.0, 0.0)}},
                    {"id": "R3", "name": "room C", "type": "bedroom", "outline": {"points": square(0.0, 10.0)}},
                ]}),
            )
            .with_topic(
                "/objects",
                json!({"objects": [{"id": "O17", "label": "red mug", "pose": {"position": {"x": 5.0, "y": 1.0}}, "size": {"x": 0.1, "y": 0.1}}]}),
            )
            .with_transform("map", "base_footprint", nervros_ros::Transform::IDENTITY)
    }

    #[tokio::test]
    async fn a_zone_is_added_around_a_room_an_object_or_a_place() {
        let (tool, zones) = tool_on(flat());
        let kitchen = tool.call(json!({"action": "add", "room": "kitchen"})).await;
        assert_eq!(kitchen.data["added"], "kitchen", "{}", kitchen.message);
        assert!(zones.at(6.0, 2.0).is_some());
        let mug = tool
            .call(json!({"action": "add", "object": "O17", "name": "mug", "margin_m": 0.2}))
            .await;
        assert_eq!(mug.data["added"], "mug", "{}", mug.message);
        // A slow zone at no speed is how a model asks to keep the robot out.
        let dock = tool
            .call(json!({"action": "add", "place": "dock", "slow_percent": 0}))
            .await;
        assert_eq!(dock.message, "added the keep-out zone `dock`");
        assert_eq!(dock.data["kept"], KEPT);
        assert!(
            zones.at(8.6, 8.6).is_some(),
            "the place's square with its margin"
        );
        // canopy's "room C" says nothing; the zone takes what the room is.
        let bedroom = tool.call(json!({"action": "add", "room": "bedroom"})).await;
        assert_eq!(bedroom.data["added"], "bedroom", "{}", bedroom.message);
        let listed = tool.call(json!({"action": "list"})).await;
        assert_eq!(listed.data["zones"].as_array().unwrap().len(), 4);
        let removed = tool
            .call(json!({"action": "remove", "name": "bedroom"}))
            .await;
        assert_eq!(removed.message, "removed the keep-out zone `bedroom`");
    }

    #[tokio::test]
    async fn a_zone_for_a_kind_of_room_says_what_it_covers_and_holds_at_once() {
        let (tool, zones) = tool_on(flat());
        let added = tool
            .call(json!({"action": "add", "rooms": "bedroom", "slow_percent": 50}))
            .await;
        assert_eq!(
            added.message,
            "added the slow zone `every bedroom`: the robot goes at most 50% in it; it covers \
             bedroom (R3) now, and every bedroom found later"
        );
        assert_eq!(added.data["area_m2"], 16.0);
        assert!(
            zones.slow_at(1.0, 11.0).is_some(),
            "without waiting for the next look"
        );
        let none = tool
            .call(json!({"action": "add", "rooms": "hallway", "slow_percent": 50}))
            .await;
        assert!(
            none.message.contains("no room on the map is a hallway yet"),
            "{}",
            none.message
        );
        let listed = tool.call(json!({"action": "list"})).await;
        assert_eq!(listed.data["zones"][0]["covers"], json!(["bedroom (R3)"]));
        assert_eq!(listed.data["zones"][0]["area_m2"], 16.0);
        assert_eq!(listed.data["zones"][1]["covers"], json!([]));
    }

    #[tokio::test]
    async fn a_zone_that_could_never_hold_is_refused() {
        let (tool, zones) = tool_on(flat());
        let carrying = tool
            .call(json!({"action": "add", "room": "kitchen", "carrying": "kettle"}))
            .await;
        assert!(
            carrying.message.contains("nothing tells what"),
            "{}",
            carrying.message
        );
        let elsewhere = json!({"header": {"frame_id": "odom"}, "rooms": []});
        let (tool, _) = tool_on(flat().with_topic("/rooms", elsewhere));
        let hallways = tool
            .call(json!({"action": "add", "rooms": "hallway", "slow_percent": 50}))
            .await;
        assert!(
            hallways.message.contains("in `odom`"),
            "{}",
            hallways.message
        );
        assert!(zones.all().is_empty());
    }

    #[tokio::test]
    async fn a_keep_in_zone_goes_round_the_robot_and_its_removal_is_asked_each_time() {
        let (tool, zones) = tool_on(flat());
        // The robot stands at the origin: a keep-in zone away from it is refused.
        let away = tool
            .call(json!({"action": "add", "room": "R3", "keep_in": true}))
            .await;
        assert!(
            away.message.contains("does not stand inside"),
            "{}",
            away.message
        );
        let site = tool
            .call(json!({"action": "add", "name": "site", "keep_in": true,
                         "polygon": [[-1.0, -1.0], [9.0, -1.0], [9.0, 5.0], [-1.0, 5.0]]}))
            .await;
        assert_eq!(
            site.message,
            "added the keep-in zone `site`: the robot stays inside it"
        );
        assert!(zones.at(8.0, 8.0).is_some(), "the dock is outside it now");
        let listed = tool.call(json!({"action": "list"})).await;
        assert_eq!(listed.data["zones"][0]["kind"], "keep_in");
        assert!(tool.always_asks(&json!({"action": "remove", "name": "site"})));
    }

    #[tokio::test]
    async fn a_proposed_site_boundary_is_drawn_from_the_map_and_approved_as_keep_in() {
        // A 12 x 10 m room at 0.1 m cells round the robot at the origin, walls two cells thick.
        let (cols, rows) = (120_usize, 100_usize);
        let data: Vec<i64> = (0..rows)
            .flat_map(|j| {
                (0..cols).map(move |i| {
                    if i < 2 || j < 2 || i >= cols - 2 || j >= rows - 2 {
                        100
                    } else {
                        0
                    }
                })
            })
            .collect();
        let map = json!({
            "header": {"frame_id": "map"},
            "info": {"resolution": 0.1, "width": cols, "height": rows,
                     "origin": {"position": {"x": -6.0, "y": -5.0},
                                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}},
            "data": data,
        });
        let profile: Profile = toml::from_str(
            "[robot]\nname = \"x\"\n[models]\nfile = \"m.toml\"\n\
             [world]\nmap = { topic = \"/map\", type = \"nav_msgs/msg/OccupancyGrid\" }\n",
        )
        .unwrap();
        let robot = nervros_ros::fake::FakeRobot::new()
            .with_topic("/map", map)
            .with_transform("map", "base_footprint", nervros_ros::Transform::IDENTITY);
        let zones = Zones::new(&profile, None);
        let places = Places::new(&profile, None);
        let robot = Arc::new(robot);
        let tool = GeofenceTool::new(&profile, Arc::clone(&zones), places, robot.clone());
        let early = tool.call(json!({"action": "approve"})).await;
        assert!(early.message.contains("propose first"), "{}", early.message);
        let proposed = tool.call(json!({"action": "propose"})).await;
        assert!(proposed.message.starts_with("drew"), "{}", proposed.message);
        let area = proposed.data["area_m2"].as_f64().unwrap();
        assert!(
            (100.0..=140.0).contains(&area),
            "{area} m² round an 11.6 x 9.6 m floor"
        );
        assert!(tool.always_asks(&json!({"action": "approve"})));
        assert!(
            tool.assess(&json!({"action": "approve"}))
                .await
                .unwrap()
                .is_ok()
        );
        // A map that has changed since the proposal is not what the operator saw.
        let mut changed = robot
            .latest("/map", "nav_msgs/msg/OccupancyGrid", WORLD_WAIT)
            .await
            .unwrap();
        changed["data"][5000] = json!(100);
        robot.set_topic("/map", changed);
        let stale = tool.call(json!({"action": "approve"})).await;
        assert!(stale.message.contains("map changed"), "{}", stale.message);
        assert!(zones.all().is_empty());
        let again = tool.call(json!({"action": "approve"})).await;
        assert!(again.message.contains("propose first"), "{}", again.message);
        tool.call(json!({"action": "propose"})).await;
        let approved = tool.call(json!({"action": "approve"})).await;
        assert_eq!(
            approved.message,
            "added the keep-in zone `site`: the robot stays inside it"
        );
        assert!(zones.at(0.0, 0.0).is_none());
        assert!(zones.at(8.0, 0.0).is_some(), "beyond the walls is kept out");
    }

    #[tokio::test]
    async fn a_zone_around_the_robot_is_refused_and_removing_one_needs_approval() {
        let (tool, zones) = tool_on(flat());
        // The robot stands at the origin, in the living room.
        let refused = tool.call(json!({"action": "add", "room": "R1"})).await;
        assert!(
            refused.message.contains("stands inside"),
            "{}",
            refused.message
        );
        assert!(zones.all().is_empty());
        // A zone that is not there is refused before the operator is asked anything.
        let missing = tool
            .assess(&json!({"action": "remove", "name": "kitchen"}))
            .await
            .unwrap()
            .unwrap_err();
        assert!(
            missing.message.contains("no zone called `kitchen`"),
            "{}",
            missing.message
        );
        tool.call(json!({"action": "add", "room": "kitchen"})).await;
        let assessed = tool
            .assess(&json!({"action": "remove", "name": "kitchen"}))
            .await
            .unwrap()
            .unwrap();
        assert_eq!(assessed.risk, Risk::Annotate);
        assert!(tool.always_asks(&json!({"action": "remove", "name": "kitchen"})));
        assert!(
            tool.assess(&json!({"action": "add", "room": "R2"}))
                .await
                .is_none()
        );
        assert!(!tool.always_asks(&json!({"action": "add", "room": "R2"})));
    }

    #[tokio::test]
    async fn a_type_several_rooms_share_is_refused_until_each_is_named() {
        let square = |x: f64| json!([{"x": x, "y": 10.0}, {"x": x + 4.0, "y": 10.0}, {"x": x + 4.0, "y": 14.0}, {"x": x, "y": 14.0}]);
        let robot = nervros_ros::fake::FakeRobot::new()
            .with_topic(
                "/rooms",
                json!({"rooms": [
                    {"id": "R3", "name": "room C", "type": "bedroom", "outline": {"points": square(0.0)}},
                    {"id": "R4", "name": "room D", "type": "bedroom", "outline": {"points": square(5.0)}},
                ]}),
            )
            .with_transform("map", "base_footprint", nervros_ros::Transform::IDENTITY);
        let (tool, zones) = tool_on(robot);
        let both = tool.call(json!({"action": "add", "room": "bedroom"})).await;
        assert!(
            both.message.contains("2 rooms (R3, R4)"),
            "{}",
            both.message
        );
        assert!(zones.all().is_empty());
        let one = tool
            .call(json!({"action": "add", "room": "R4", "name": "guest bedroom"}))
            .await;
        assert_eq!(one.data["added"], "guest bedroom", "{}", one.message);
    }

    #[test]
    fn zones_are_kept_and_only_the_operators_removed() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("zones.json");
        let profile: Profile = toml::from_str(
            "[robot]\nname = \"x\"\n[models]\nfile = \"m.toml\"\n\
             [[geofence.zone]]\nname = \"stairs\"\npolygon = [[0, 0], [1, 0], [1, 1], [0, 1]]\n",
        )
        .unwrap();
        let zones = Zones::new(&profile, Some(file.clone()));
        let seen = zones.changes();
        zones
            .add(zone("kitchen", &[[5.0, 5.0], [6.0, 5.0], [6.0, 6.0]]))
            .unwrap();
        assert!(seen.has_changed().unwrap());
        assert!(
            zones
                .add(zone("Kitchen", &[[7.0, 7.0], [8.0, 7.0], [8.0, 8.0]]))
                .is_err()
        );
        assert!(
            zones
                .add(zone("tiny", &[[0.0, 0.0], [0.1, 0.0], [0.1, 0.1]]))
                .is_err()
        );
        assert!(zones.remove("stairs").unwrap_err().contains("profile"));
        // A change that cannot be kept is not made.
        let unkept = Zones::new(
            &profile,
            Some(dir.path().join("missing").join("zones.json")),
        );
        std::fs::write(dir.path().join("missing"), b"a file, not a folder").unwrap();
        let before = unkept.changes();
        assert!(
            unkept
                .add(zone("hall", &[[5.0, 5.0], [6.0, 5.0], [6.0, 6.0]]))
                .is_err()
        );
        assert_eq!(unkept.all().len(), 1);
        assert!(!before.has_changed().unwrap());
        // A new session finds the operator's zone, and the profile's.
        let again = Zones::new(&profile, Some(file));
        let names: Vec<String> = again.all().into_iter().map(|z| z.name).collect();
        assert_eq!(names, ["stairs", "kitchen"]);
        again.remove("kitchen").unwrap();
        assert_eq!(again.all().len(), 1);
        assert_eq!(again.at(0.5, 0.5).map(|z| z.name), Some("stairs".into()));
        let (hit, d) = again.crossed((-1.0, 0.5), (3.0, 0.5)).unwrap();
        assert_eq!(hit.name, "stairs");
        assert!((d - 1.0).abs() < 1e-9);
    }
}
