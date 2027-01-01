//! Goal checks after a mission reports success: the executor says the tree finished, these say
//! whether the world agrees.

use std::collections::HashSet;
use std::fmt::Write as _;

use serde::Serialize;
use serde_json::Value;

use super::hands::{self, Hands};
use super::plan::{PlannedStep, predicate as predicate_of};
use crate::builtins::holds;
use crate::profile::PlaceConfig;
use crate::text;

/// How far from a place's pose still counts as there.
pub(super) const AT_PLACE_M: f64 = 0.5;
/// The spot before a room the robot cannot stand in moves a little as the map is filled in.
const BEFORE_ROOM_M: f64 = 0.8;
/// A walk to a room may end this far outside its outline, m, in its doorway.
const DOORWAY_M: f64 = 0.25;
/// How far from an object still counts as at it: arm's reach.
const AT_OBJECT_M: f64 = 1.2;
/// Slack around a container's footprint for `inside` and `on`.
const FOOTPRINT_SLACK_M: f64 = 0.05;
/// How much lower a support's middle is than what rests on it: a mug's box in a tray can share
/// the tray's height.
const SUPPORT_BELOW_M: f64 = 0.1;
/// The world model's state for an object it removed (`WorldObject.STATE_REMOVED`).
const REMOVED: u64 = 2;

/// One predicate's verdict.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Verdict {
    /// As the plan wrote it.
    pub predicate: String,
    /// `None` when it cannot be checked.
    pub ok: Option<bool>,
    /// Why.
    pub detail: String,
}

/// Whether a step did its work, as judged once its skill reported success.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Work {
    /// What it should have left holds.
    Done,
    /// It plainly does not hold.
    NotDone,
    /// Nobody could tell: not done, and not to be repeated blindly either.
    Unknown,
}

/// A step's work, judged.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Judged {
    /// The verdict.
    pub work: Work,
    /// What was found, in words.
    pub detail: String,
    /// The verdict waits only for a camera to look: another try a moment later may tell.
    #[serde(skip)]
    pub unseen: bool,
}

/// What the checks read, gathered once after the mission.
#[derive(Debug, Clone, Default)]
pub struct Observed {
    /// When it was gathered, seconds on the robot's clock: the one the world model stamps with.
    pub now_s: f64,
    /// The robot on the map, `(x, y)`.
    pub pose: Option<(f64, f64)>,
    /// The profile's places.
    pub places: Vec<PlaceConfig>,
    /// A `RoomArray` message, or null.
    pub rooms: Value,
    /// A `WorldObjectArray` message, or null.
    pub objects: Value,
    /// The executor's `RobotState`, or null.
    pub state: Value,
    /// The robot's hands, for what the state says each holds.
    pub hands: Hands,
    /// The named pose each arm is at, from the robot's arm stack; empty when it has none.
    pub arms: std::collections::BTreeMap<String, String>,
    /// By a room's id, the spot outside it from which the world model has a robot look into it, for
    /// one it cannot stand in.
    pub before: std::collections::BTreeMap<String, (f64, f64)>,
}

pub(crate) fn object<'v>(objects: &'v Value, id: &str) -> Option<&'v Value> {
    objects["objects"]
        .as_array()?
        .iter()
        .find(|o| o["id"] == id)
}

/// Whether `arm`, a group or its side, is at the named `pose`.
fn arm_at(
    arm: &str,
    pose: &str,
    seen: &Observed,
    out: impl Fn(Option<bool>, String) -> Verdict,
) -> Verdict {
    if seen.arms.is_empty() {
        return out(None, "the arms' poses are not known".to_owned());
    }
    let side = |group: &str| {
        group
            .split(|c: char| !c.is_ascii_alphanumeric())
            .any(|w| w == arm)
    };
    match seen.arms.iter().find(|(g, _)| *g == arm || side(g)) {
        Some((group, at)) => out(Some(at == pose), format!("{group} is at `{at}`")),
        None => out(Some(false), format!("{arm} is between named poses")),
    }
}

fn xy(v: &Value) -> (f64, f64) {
    (
        v["x"].as_f64().unwrap_or(0.0),
        v["y"].as_f64().unwrap_or(0.0),
    )
}

/// Whether [`check`] can judge `predicate` for a robot with `hands`: `at` of one thing, or
/// `holding`, `inside` or `on` of two.
#[must_use]
pub fn checkable(predicate: &str, hands: &Hands) -> bool {
    let Some((name, args)) = predicate_of(predicate) else {
        return false;
    };
    let arity = match name {
        "at" => 1,
        "holding" | "inside" | "on" | "arm_at" => 2,
        _ => return false,
    };
    args.len() == arity
        && args.iter().all(|a| !a.is_empty())
        && (name != "holding" || hands.names().any(|hand| hand == args[0]))
}

/// Checks each predicate. The world model gives an object it saw moved another id, a new one or
/// that of an old entry where it now stands, so an `inside` or `on` whose object is not there also
/// holds when an object of its label is, seen there after the object itself was last seen: once
/// the object is gone from where it was, or when the one there was seen at `since_s` or later on
/// the robot's clock, as after the mission or the goal that put it there.
#[must_use]
pub fn check(goal: &[String], seen: &Observed, since_s: f64) -> Vec<Verdict> {
    goal.iter().map(|p| verdict(p, seen, since_s)).collect()
}

/// The ids of the rooms `predicates` want the robot at while it stands outside them.
pub(super) fn rooms_missed(predicates: &[String], seen: &Observed) -> Vec<String> {
    let Some((x, y)) = seen.pose else {
        return Vec::new();
    };
    predicates
        .iter()
        .filter_map(|p| predicate_of(p))
        .filter(|(name, _)| *name == "at")
        .filter_map(|(_, args)| args.first().and_then(|target| room(seen, target)))
        .filter(|room| !holds(&room["outline"], x, y))
        .map(|room| text(room, "id").to_owned())
        .collect()
}

/// Whether [`judge`] judges a step by `predicate`: not by an arm's pose, since one at rest hangs a
/// little below the pose it was sent to.
#[must_use]
pub fn judged(predicate: &str) -> bool {
    predicate_of(predicate).is_some_and(|(name, _)| name != "arm_at")
}

/// Judges a step by what it should have left: `expect`, with what earlier steps and it handed on
/// in `outputs` filled in. It began at `since_s` on the robot's clock.
///
/// Stricter than [`check`] about a predicate that does not hold: it ends a running mission, so it
/// counts only when it was read since the step began, and by more than a tolerance.
#[must_use]
pub fn judge(
    expect: &[String],
    outputs: &serde_json::Map<String, Value>,
    seen: &Observed,
    since_s: f64,
) -> Judged {
    let (mut wrong, mut unsure, mut held) = (Vec::new(), Vec::new(), Vec::new());
    let mut unseen = false;
    for predicate in expect {
        let predicate = filled(predicate, outputs);
        if !judged(&predicate) || !checkable(&predicate, &seen.hands) || predicate.contains('{') {
            continue;
        }
        let verdict = verdict(&predicate, seen, since_s);
        match (verdict.ok, doubt(&predicate, verdict.ok, seen, since_s)) {
            (Some(true), None) => held.push(verdict.detail),
            (Some(false), None) => wrong.push(verdict.detail),
            (None, _) => unsure.push(verdict.detail),
            (Some(_), Some(doubt)) => {
                unseen |= doubt.unseen;
                unsure.push(doubt.why);
            }
        }
    }
    let (work, said) = if !wrong.is_empty() {
        (Work::NotDone, wrong)
    } else if !unsure.is_empty() || held.is_empty() {
        (Work::Unknown, unsure)
    } else {
        (Work::Done, held)
    };
    Judged {
        work,
        detail: said.join("; "),
        unseen: unseen && work == Work::Unknown,
    }
}

/// `predicate` with each `{key}` of `outputs` as its value.
fn filled(predicate: &str, outputs: &serde_json::Map<String, Value>) -> String {
    outputs
        .iter()
        .filter_map(|(key, value)| Some((key, value.as_str()?)))
        .fold(predicate.to_owned(), |p, (key, value)| {
            p.replace(&format!("{{{key}}}"), value)
        })
}

/// Why a verdict of [`check`] says less than it seems right after a step.
struct Doubt {
    why: String,
    /// A camera has only to look.
    unseen: bool,
}

fn doubt(predicate: &str, ok: Option<bool>, seen: &Observed, since_s: f64) -> Option<Doubt> {
    match predicate_of(predicate)? {
        ("at", args) if ok == Some(false) => {
            let target = args.first()?;
            let (off, tolerance, what) = how_far(target, seen).or_else(|| outside(target, seen))?;
            (off <= 2.0 * tolerance).then(|| Doubt {
                why: format!("{off:.2} m from {what}: near it, not at it"),
                unseen: false,
            })
        }
        ("inside" | "on", args) => {
            let object = object(&seen.objects, args.first()?)?;
            let id = text(object, "id");
            // Taken to be there on the word of the hand that let go of it.
            if placed_unseen(object) {
                return Some(Doubt {
                    why: format!("{id} was put down there, and no camera has seen it there yet"),
                    unseen: true,
                });
            }
            (ok == Some(false) && seen_at(object) < since_s).then(|| Doubt {
                why: format!("no camera has seen {id} since"),
                unseen: true,
            })
        }
        _ => None,
    }
}

fn verdict(predicate: &str, seen: &Observed, since_s: f64) -> Verdict {
    let out = |ok: Option<bool>, detail: String| Verdict {
        predicate: predicate.to_owned(),
        ok,
        detail,
    };
    match predicate_of(predicate) {
        Some(("at", args)) if args.len() == 1 => at(args[0], seen, out),
        Some(("holding", args)) if args.len() == 2 => {
            let Some(held) = seen.hands.held(&seen.state, args[0]) else {
                return out(None, "the executor's state is not available".to_owned());
            };
            let hand = hands::in_words(args[0]);
            // A hand the executor cannot account for is no empty hand.
            if held == hands::UNKNOWN_HELD {
                return out(None, format!("what the {hand} holds is not known"));
            }
            out(
                Some(held == args[1]),
                format!(
                    "the {hand} holds {}",
                    if held.is_empty() {
                        "nothing"
                    } else {
                        held.as_str()
                    }
                ),
            )
        }
        Some(("arm_at", args)) if args.len() == 2 => arm_at(args[0], args[1], seen, out),
        Some(("inside" | "on", args)) if args.len() == 2 => {
            let (Some(obj), Some(host)) = (
                object(&seen.objects, args[0]),
                object(&seen.objects, args[1]),
            ) else {
                return out(
                    None,
                    format!("{} or {} is not in the world model", args[0], args[1]),
                );
            };
            // A stale or removed object's pose is where it was, not where it is.
            let state = obj["state"].as_u64().unwrap_or(0);
            if state == 0
                && let Some(how) = placed(obj, host)
            {
                return out(Some(true), how.said(args[0], args[1]));
            }
            if let Some((moved, how)) = moved_as(&seen.objects, obj, host, since_s) {
                let moved = format!(
                    "{}, a {} seen there after {} was,",
                    text(moved, "id"),
                    text(obj, "label"),
                    args[0]
                );
                return out(
                    Some(true),
                    format!(
                        "{}: the world model gives a moved object another id",
                        how.said(&moved, args[1])
                    ),
                );
            }
            match state {
                0 => out(
                    Some(false),
                    format!("{} is not within {}'s footprint", args[0], args[1]),
                ),
                REMOVED => out(
                    Some(false),
                    format!("the world model removed {}: it is no longer there", args[0]),
                ),
                _ => out(
                    None,
                    format!(
                        "{} was looked for where it was last seen and not found",
                        args[0]
                    ),
                ),
            }
        }
        _ => out(None, "not a predicate NervROS can check".to_owned()),
    }
}

/// How an object is in or on another.
#[derive(Debug, Clone, Copy)]
enum Placed {
    /// The world model says it rests on it.
    On,
    /// It stands within its footprint.
    Within,
}

impl Placed {
    fn said(self, thing: &str, host: &str) -> String {
        match self {
            Self::On => format!("{thing} rests on {host}"),
            Self::Within => format!("{thing} is within {host}'s footprint"),
        }
    }
}

/// How `obj` is in or on `host`; none when it is not.
fn placed(obj: &Value, host: &Value) -> Option<Placed> {
    if obj["support_id"] == host["id"] {
        return Some(Placed::On);
    }
    let (ox, oy) = xy(&obj["pose"]["position"]);
    let (hx, hy) = xy(&host["pose"]["position"]);
    let (sx, sy) = xy(&host["size"]);
    ((ox - hx).abs() <= sx / 2.0 + FOOTPRINT_SLACK_M
        && (oy - hy).abs() <= sy / 2.0 + FOOTPRINT_SLACK_M)
        .then_some(Placed::Within)
}

/// The object of `obj`'s label in or on `host`, seen there after `obj` was last seen, the latest
/// seen: `obj` moved, under the id the world model gave it there. It counts once `obj` is gone
/// from where it was, or when it was seen there at `since_s` or later; while `obj` is still seen
/// where it was, the one in `host` is another object.
fn moved_as<'v>(
    objects: &'v Value,
    obj: &Value,
    host: &Value,
    since_s: f64,
) -> Option<(&'v Value, Placed)> {
    let label = text(obj, "label");
    if label.is_empty() {
        return None;
    }
    let gone = obj["state"].as_u64().unwrap_or(0) != 0;
    objects["objects"]
        .as_array()?
        .iter()
        .filter(|o| {
            text(o, "label").eq_ignore_ascii_case(label)
                && o["id"] != obj["id"]
                && o["state"].as_u64() == Some(0)
                && seen_at(o) > seen_at(obj)
                && (gone || seen_at(o) >= since_s)
        })
        .filter_map(|o| Some((o, placed(o, host)?)))
        .max_by(|(a, _), (b, _)| seen_at(a).total_cmp(&seen_at(b)))
}

/// The profile's place called `target`, by its name or an alias.
fn place<'s>(seen: &'s Observed, target: &str) -> Option<&'s PlaceConfig> {
    crate::places::find(&seen.places, target)
}

/// The world model's room `target`, by its id or name.
fn room<'s>(seen: &'s Observed, target: &str) -> Option<&'s Value> {
    seen.rooms["rooms"].as_array()?.iter().find(|r| {
        r["id"] == target
            || r["name"]
                .as_str()
                .is_some_and(|n| n.eq_ignore_ascii_case(target))
    })
}

/// The arguments of `predicate` that [`check`] cannot find in what is `seen`: objects the world
/// model does not know, or for `at` a place, room or object; none when it finds them all.
#[must_use]
pub fn unknown_in<'p>(predicate: &'p str, seen: &Observed) -> Vec<&'p str> {
    let Some((name, args)) = predicate_of(predicate) else {
        return Vec::new();
    };
    let known = |id: &str| object(&seen.objects, id).is_some();
    match (name, args.as_slice()) {
        ("at", [t]) if place(seen, t).is_none() && room(seen, t).is_none() && !known(t) => {
            vec![*t]
        }
        ("inside" | "on", [o, h]) => [*o, *h].into_iter().filter(|id| !known(id)).collect(),
        _ => Vec::new(),
    }
}

/// `predicate` with each argument `names` maps renamed: `inside(mug_4, tray_1)` as the world
/// model's `inside(O27, O261)`.
#[must_use]
pub fn renamed(predicate: &str, names: &[(&str, String)]) -> String {
    let Some((name, args)) = predicate_of(predicate) else {
        return predicate.to_owned();
    };
    let args: Vec<&str> = args
        .iter()
        .map(|a| {
            names
                .iter()
                .find(|(from, _)| from == a)
                .map_or(*a, |(_, to)| to.as_str())
        })
        .collect();
    format!("{name}({})", args.join(", "))
}

/// The world model's object that `id`'s words name, by its id and as `O27 (mug, last seen 2 min
/// ago in the office, on desk O47)`: what a detector's own name, such as `mug_4`, is called there.
/// Only the one live object whose label holds every word of the name: with two mugs in view,
/// `mug_4` is not whichever was seen last, and a red mug is not `red_block`.
#[must_use]
pub fn likeliest(seen: &Observed, id: &str) -> Option<(String, String)> {
    let words: Vec<String> = words_of(id)
        .split_whitespace()
        .filter(|w| w.len() > 2)
        .map(str::to_ascii_lowercase)
        .collect();
    if words.is_empty() {
        return None;
    }
    let mut matching = seen.objects["objects"].as_array()?.iter().filter(|o| {
        let label = text(o, "label").to_ascii_lowercase();
        let label: Vec<&str> = label.split_whitespace().collect();
        o["state"].as_u64() == Some(0) && words.iter().all(|w| label.contains(&w.as_str()))
    });
    let best = matching.next()?;
    if matching.next().is_some() {
        return None;
    }
    let described = describe_seen(best, seen);
    let (what, when) = described
        .split_once(": last seen")
        .unwrap_or((&described, ""));
    let what = what.rsplit_once(' ').map_or(what, |(w, _)| w);
    let id = text(best, "id");
    let said = match when.trim() {
        "" => format!("{id} ({what})"),
        when => format!("{id} ({what}, last seen {when})"),
    };
    Some((id.to_owned(), said))
}

/// How far the robot is from a place or an object, m, how near counts as there, and what it is
/// that far from.
fn how_far(target: &str, seen: &Observed) -> Option<(f64, f64, String)> {
    let (x, y) = seen.pose?;
    if let Some(p) = place(seen, target) {
        let d = (p.pose.x - x).hypot(p.pose.y - y);
        return Some((d, AT_PLACE_M, p.name.clone()));
    }
    let o = object(&seen.objects, target).filter(|_| room(seen, target).is_none())?;
    let (ox, oy) = xy(&o["pose"]["position"]);
    // From its edge: a walk up to a sofa stops beside it, two metres from its middle.
    let (sx, sy) = xy(&o["size"]);
    let d = ((ox - x).hypot(oy - y) - sx.max(sy) / 2.0).max(0.0);
    Some((d, AT_OBJECT_M, format!("{target}'s edge")))
}

/// How far the robot is outside a room it is not in, m, as [`how_far`] says it of a place: a walk
/// may end in the doorway.
fn outside(target: &str, seen: &Observed) -> Option<(f64, f64, String)> {
    let (x, y) = seen.pose?;
    let points = room(seen, target)?["outline"]["points"].as_array()?;
    let corners: Vec<(f64, f64)> = points.iter().map(xy).collect();
    let edges = corners.iter().zip(corners.iter().cycle().skip(1));
    let off = edges.map(|(a, b)| {
        let (ex, ey) = (b.0 - a.0, b.1 - a.1);
        let along = ((x - a.0) * ex + (y - a.1) * ey) / (ex * ex + ey * ey).max(f64::EPSILON);
        let along = along.clamp(0.0, 1.0);
        (a.0 + along * ex - x).hypot(a.1 + along * ey - y)
    });
    let off = off.min_by(f64::total_cmp)?;
    Some((off, DOORWAY_M, target.to_owned()))
}

fn at(target: &str, seen: &Observed, out: impl Fn(Option<bool>, String) -> Verdict) -> Verdict {
    let Some((x, y)) = seen.pose else {
        return out(None, "the robot's pose is not available".to_owned());
    };
    if let Some((off, near, what)) = how_far(target, seen) {
        return out(Some(off <= near), format!("{off:.2} m from {what}"));
    }
    if let Some(room) = room(seen, target) {
        let ok = holds(&room["outline"], x, y);
        if let Some((bx, by)) = seen.before.get(text(room, "id")).filter(|_| !ok) {
            let off = (bx - x).hypot(by - y);
            return out(
                Some(off <= BEFORE_ROOM_M),
                format!("{off:.2} m from the spot before {target}, too narrow to stand in"),
            );
        }
        return out(
            Some(ok),
            format!("the robot is {}in {target}", if ok { "" } else { "not " }),
        );
    }
    out(
        None,
        format!("{target} is not a known place, room or object"),
    )
}

/// Where and when the world model last saw what a failed step was about, such as "small white
/// mug O244: last seen 3 min ago in the office, on wooden tray O31". The model reads it before
/// it replans: a pick that found nothing is often a pick of something already moved.
#[must_use]
pub fn last_seen(step: &PlannedStep, seen: &Observed) -> Option<String> {
    Some(describe_seen(step_object(step, seen)?, seen))
}

/// The world model's object a step is about, by its id, name or phrase arguments.
#[must_use]
pub fn step_object<'a>(step: &PlannedStep, seen: &'a Observed) -> Option<&'a Value> {
    let arg = |name: &str| super::plan::arg(&step.args, name);
    let keys: Vec<&str> = ["object_id", "container_id", "target", "place"]
        .iter()
        .filter_map(|k| arg(k))
        .collect();
    find_object(seen, &keys, arg("phrase"))
}

/// What an `ObjectEvent` says happened to its object: "moved", "found to be part of O7".
pub(crate) fn event_verb(e: &Value) -> String {
    let other = text(e, "other_id");
    match text(e, "kind") {
        "missing" => "went missing".to_owned(),
        "seen_again" => "seen again".to_owned(),
        "merged" => format!("found to be part of {other}"),
        "rode_along" => format!("moved along with {other}"),
        "picked" => "picked up".to_owned(),
        "placed" => "put down".to_owned(),
        "told" => format!("said to be there by {}", text(e, "detail")),
        kind => kind.replace('_', " "),
    }
}

/// Whether an `ObjectEvent` says that its object stood in its room from then on.
pub(crate) fn event_says_where(e: &Value) -> bool {
    matches!(
        text(e, "kind"),
        "appeared" | "moved" | "placed" | "rode_along" | "seen_again" | "told"
    )
}

/// What else an `ObjectEvent` says: which object this may be after a move, and why it was so.
pub(crate) fn event_doubts(e: &Value) -> String {
    let (other, detail) = (text(e, "other_id"), text(e, "detail"));
    let mut doubts = String::new();
    if text(e, "kind") == "appeared" && !other.is_empty() {
        let _ = write!(doubts, ", maybe {other} moved there");
    }
    if !detail.is_empty() && text(e, "kind") != "told" {
        let _ = write!(doubts, " ({detail})");
    }
    doubts
}

/// The moves and disappearances of `events` (`ObjectEvent`s of a time, oldest first) that still
/// hold at their end: not of a thing found again since, nor of one that only turned up in that time.
pub(crate) fn lasting(events: Vec<Value>) -> Vec<Value> {
    let newcomers: HashSet<String> = events
        .iter()
        .filter(|e| text(e, "kind") == "appeared")
        .map(|e| text(e, "id").to_owned())
        .collect();
    let mut found = HashSet::new();
    let mut kept: Vec<Value> = events
        .into_iter()
        .rev()
        .filter(|e| {
            let id = text(e, "id");
            let holds = match text(e, "kind") {
                "removed" => return false,
                "missing" => !found.contains(id),
                kind => {
                    found.insert(id.to_owned());
                    kind == "moved"
                }
            };
            holds && !newcomers.contains(id)
        })
        .collect();
    kept.reverse();
    kept
}

/// canopy's object history (`ObjectEvent`s, oldest first) as a line per object: "O12 mug:
/// appeared 2 h ago in the kitchen (R2); went missing 1 h ago; removed 58 min ago", as of `seen`.
#[must_use]
pub fn story(events: &[Value], seen: &Observed) -> Vec<String> {
    let mut lines: Vec<(String, String)> = Vec::new();
    for e in events {
        let id = text(e, "id");
        let ago = how_long(seen.now_s - crate::stamp_s(&e["stamp"]));
        let mut phrase = format!("{} {ago} ago", event_verb(e));
        let room = text(e, "room_id");
        if !room.is_empty() && event_says_where(e) {
            let _ = write!(phrase, " in {}", room_said(seen, room));
        }
        phrase.push_str(&event_doubts(e));
        match lines.iter_mut().find(|(i, _)| i == id) {
            Some((_, line)) => {
                let _ = write!(line, "; {phrase}");
            }
            None => lines.push((
                id.to_owned(),
                format!("{id} {}: {phrase}", text(e, "label")),
            )),
        }
    }
    lines.into_iter().map(|(_, line)| line).collect()
}

/// The world model's object that `keys` (ids or names such as `mug_4`) or `phrase` (the
/// operator's words) refer to: an exact id first, then the phrase in a label or name, the most
/// recently seen winning, then a key's words only when they name one object: `mug_4` is not
/// whichever mug the camera saw last.
#[must_use]
pub fn find_object<'a>(
    seen: &'a Observed,
    keys: &[&str],
    phrase: Option<&str>,
) -> Option<&'a Value> {
    let objects = seen.objects["objects"].as_array()?;
    keys.iter()
        .find_map(|k| {
            objects
                .iter()
                .find(|o| text(o, "id").eq_ignore_ascii_case(k))
        })
        .or_else(|| {
            let phrase = phrase.filter(|p| !p.is_empty())?;
            objects
                .iter()
                .filter(|o| named(o, phrase))
                .max_by(|a, b| seen_at(a).total_cmp(&seen_at(b)))
        })
        .or_else(|| {
            keys.iter()
                .map(|k| words_of(k))
                .filter(|w| !w.is_empty())
                .find_map(|w| {
                    let mut found = objects.iter().filter(|o| named(o, &w));
                    let first = found.next()?;
                    found.next().is_none().then_some(first)
                })
        })
}

/// The objects `phrase` names that were seen in the last `within_s` seconds.
pub(crate) fn just_seen<'a>(seen: &'a Observed, phrase: &str, within_s: f64) -> Vec<&'a Value> {
    let objects = seen.objects["objects"].as_array();
    let fresh = |o: &&Value| named(o, phrase) && seen.now_s - seen_at(o) <= within_s;
    objects.into_iter().flatten().filter(fresh).collect()
}

/// Where and when the world model last saw `found`: "small white mug O244: last seen 3 min ago
/// in the office, on wooden tray O31".
#[must_use]
pub fn describe_seen(found: &Value, seen: &Observed) -> String {
    let label = [text(found, "name"), text(found, "label")]
        .into_iter()
        .find(|n| !n.is_empty())
        .unwrap_or("object");
    let held = !text(found, "held_by").is_empty();
    let mut line = format!(
        "{label} {}: {}last seen",
        text(found, "id"),
        if held { "in a robot's hand, " } else { "" }
    );
    let age = seen.now_s - seen_at(found);
    if seen_at(found) > 0.0 && (0.0..86_400.0).contains(&age) {
        let _ = write!(line, " {} ago", how_long(age));
    }
    let room_id = text(found, "room_id");
    if !room_id.is_empty() {
        let _ = write!(line, " in {}", room_said(seen, room_id));
    }
    if let Some(support) = support_of(found, seen) {
        let _ = write!(
            line,
            ", on {} {}",
            text(support, "label"),
            text(support, "id")
        );
    }
    match found["state"].as_u64() {
        Some(1) => line.push_str("; looked for there since and not found"),
        Some(2) => line.push_str("; no longer there"),
        _ => {}
    }
    line
}

/// Room `room_id` as the operator reads it: "the living room (R1)", or its name when it has no
/// type, as its name is often a letter ("room C").
#[must_use]
pub fn room_said(seen: &Observed, room_id: &str) -> String {
    let room = seen.rooms["rooms"]
        .as_array()
        .and_then(|rooms| rooms.iter().find(|r| text(r, "id") == room_id));
    room.map_or_else(
        || room_id.to_owned(),
        |r| match (text(r, "type"), text(r, "name")) {
            ("", name) if name.starts_with("room ") => name.to_owned(),
            ("", name) => format!("the {name}"),
            (kind, _) => format!("the {} ({room_id})", kind.replace('_', " ")),
        },
    )
}

/// Whether no camera has seen `object` where the world model has it: a hand let go of it there, or
/// what it stood on was moved there.
pub(super) fn placed_unseen(object: &Value) -> bool {
    let mut places = object["expected"].as_array().into_iter().flatten();
    places.any(|p| matches!(p["why"].as_str(), Some("put_down" | "rode_along")))
}

/// Whether `name` is a room's id, or what it is called.
pub(super) fn room_named(seen: &Observed, name: &str) -> bool {
    let mut rooms = seen.rooms["rooms"].as_array().into_iter().flatten();
    rooms.any(|r| {
        text(r, "id") == name
            || crate::places::room_label(r).is_some_and(|l| crate::places::same_words(l, name))
    })
}

/// The id of the room the robot stands in, by the rooms' outlines; none off them or unknown.
#[must_use]
pub fn room_of_robot(seen: &Observed) -> Option<&str> {
    room_at(seen, seen.pose?)
}

/// The id of the room that point of the map lies in, by the rooms' outlines.
pub(super) fn room_at(seen: &Observed, (x, y): (f64, f64)) -> Option<&str> {
    seen.rooms["rooms"]
        .as_array()?
        .iter()
        .find_map(|r| holds(&r["outline"], x, y).then(|| text(r, "id")))
}

/// What `found` rests on: the world model's support, else the smallest object whose footprint holds
/// it and whose middle is [`SUPPORT_BELOW_M`] lower, as a table under a mug: which of three mugs
/// is the one on the dining table is how a model tells them apart.
fn support_of<'a>(found: &Value, seen: &'a Observed) -> Option<&'a Value> {
    let objects = seen.objects["objects"].as_array()?;
    let support_id = text(found, "support_id");
    if !support_id.is_empty() {
        return objects.iter().find(|o| text(o, "id") == support_id);
    }
    let (x, y) = xy(&found["pose"]["position"]);
    let z = found["pose"]["position"]["z"].as_f64()?;
    let area = |o: &Value| {
        let (sx, sy) = xy(&o["size"]);
        sx * sy
    };
    objects
        .iter()
        .filter(|o| o["id"] != found["id"] && o["state"].as_u64().unwrap_or(0) == 0)
        .filter(|o| {
            let (hx, hy) = xy(&o["pose"]["position"]);
            let (sx, sy) = xy(&o["size"]);
            o["pose"]["position"]["z"]
                .as_f64()
                .is_some_and(|hz| hz <= z - SUPPORT_BELOW_M)
                && (x - hx).abs() <= sx / 2.0
                && (y - hy).abs() <= sy / 2.0
        })
        .min_by(|a, b| area(a).total_cmp(&area(b)))
}

/// When an object was last seen, in seconds since the epoch; 0 when it never was.
fn seen_at(o: &Value) -> f64 {
    crate::stamp_s(&o["last_seen"])
}

/// Whether an object's label or name is, or holds, `words`.
pub(crate) fn named(o: &Value, words: &str) -> bool {
    // Whole words: a "cup" is not the "cupboard", nor a "pen" the "pencil".
    let wanted = word_list(words);
    !wanted.is_empty()
        && [text(o, "label"), text(o, "name")].iter().any(|n| {
            word_list(n)
                .windows(wanted.len())
                .any(|w| w == wanted.as_slice())
        })
}

/// The words of `text`, lowercase, without what lies between them.
fn word_list(text: &str) -> Vec<String> {
    text.split(|c: char| !c.is_alphanumeric())
        .filter(|w| !w.is_empty())
        .map(str::to_lowercase)
        .collect()
}

/// `word` without its plural ending: "mugs" is a mug, "glasses" a glass, and "glass" stays one.
pub(crate) fn singular(word: &str) -> &str {
    // "glasses", "boxes", "benches", "dishes".
    const HISSED: [&str; 4] = ["ss", "x", "ch", "sh"];
    if let Some(one) = word.strip_suffix("es")
        && HISSED.iter().any(|end| one.ends_with(end))
    {
        return one;
    }
    if word.ends_with("ss") {
        word
    } else {
        word.strip_suffix('s').unwrap_or(word)
    }
}

/// The words of `text` that say what it is about, for matching it against another: lower case,
/// "published" and "publishing" one word, and none of the small ones that any text has.
pub(crate) fn content_words(text: &str) -> Vec<String> {
    words_but(text, true)
}

/// All words of `text`, each as [`content_words`] has it.
pub(crate) fn all_words(text: &str) -> Vec<String> {
    words_but(text, false)
}

/// The words of `text`, without the small ones when it is to be `brief`.
fn words_but(text: &str, brief: bool) -> Vec<String> {
    const SMALL: [&str; 118] = [
        "a", "about", "after", "again", "all", "also", "am", "an", "and", "any", "are", "as",
        "ask", "asked", "at", "be", "been", "before", "but", "by", "can", "could", "did", "do",
        "does", "each", "every", "for", "from", "get", "give", "go", "had", "has", "have", "he",
        "her", "here", "his", "how", "if", "in", "into", "is", "it", "its", "just", "let", "make",
        "many", "may", "me", "more", "most", "much", "must", "my", "no", "not", "now", "of", "off",
        "on", "one", "only", "onto", "or", "other", "our", "out", "own", "please", "robot", "said",
        "same", "say", "she", "should", "show", "so", "some", "such", "tell", "than", "that",
        "the", "their", "them", "then", "there", "these", "they", "thing", "things", "this",
        "those", "to", "told", "tool", "up", "use", "very", "want", "was", "we", "were", "what",
        "when", "where", "which", "while", "who", "why", "will", "with", "would", "you", "your",
    ];
    text.split(|c: char| !c.is_alphanumeric())
        .map(str::to_lowercase)
        .filter(|w| w.len() > 1 && !(brief && SMALL.contains(&w.as_str())))
        .map(|w| stem(&w).to_owned())
        .collect()
}

/// `word` without its ending: "publishes", "published" and "publishing" are all "publish".
fn stem(word: &str) -> &str {
    let word = singular(word);
    let short = ["ing", "ed"]
        .iter()
        .find_map(|ending| word.strip_suffix(ending))
        .filter(|rest| rest.len() > 2)
        .unwrap_or(word);
    // "move" and "moved", "stop" and "stopped".
    let mut last = short.chars().rev();
    match (last.next(), last.next()) {
        (Some('e'), Some(_)) if short.len() > 3 => &short[..short.len() - 1],
        (Some(a), Some(b)) if a == b && short.len() < word.len() && !matches!(a, 'l' | 's') => {
            &short[..short.len() - a.len_utf8()]
        }
        _ => short,
    }
}

/// The words of a name such as `mug_4` or `small_white_mug`, without its number.
pub(crate) fn words_of(name: &str) -> String {
    name.split(['_', ' '])
        .filter(|p| !p.is_empty() && !p.chars().all(|c| c.is_ascii_digit()))
        .collect::<Vec<_>>()
        .join(" ")
}

/// How long ago, for people: "just now" under a minute (or for a time in the future), then
/// "75 s ago", "12 min ago", "3 h ago", "5 days ago".
#[must_use]
pub fn ago(seconds: f64) -> String {
    if seconds >= 60.0 {
        format!("{} ago", how_long(seconds))
    } else {
        "just now".to_owned()
    }
}

/// A duration for people: "40 s", "12 min", "3 h", "5 days".
#[must_use]
pub fn how_long(seconds: f64) -> String {
    match seconds {
        s if s < 90.0 => format!("{s:.0} s"),
        s if s < 90.0 * 60.0 => format!("{:.0} min", s / 60.0),
        s if s < 48.0 * 3600.0 => format!("{:.0} h", s / 3600.0),
        s => format!("{:.0} days", s / 86_400.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::plan::StepArg;
    use crate::profile::PlacePose;
    use serde_json::json;

    fn seen() -> Observed {
        Observed {
            now_s: 1000.0,
            pose: Some((1.0, 1.0)),
            places: vec![PlaceConfig {
                near: Vec::new(),
                name: "dock".to_owned(),
                aliases: vec![],
                frame: "map".to_owned(),
                pose: PlacePose {
                    x: 1.2,
                    y: 1.1,
                    yaw: 0.0,
                },
            }],
            rooms: json!({"rooms": [{"id": "R1", "name": "kitchen", "outline": {"points": [
                {"x": 0.0, "y": 0.0}, {"x": 4.0, "y": 0.0}, {"x": 4.0, "y": 4.0}, {"x": 0.0, "y": 4.0}]}}]}),
            objects: json!({"objects": [
                {"id": "O17", "support_id": "", "pose": {"position": {"x": 3.15, "y": 3.02}}, "size": {"x": 0.1, "y": 0.1}},
                {"id": "O31", "support_id": "", "pose": {"position": {"x": 3.0, "y": 3.0}}, "size": {"x": 0.4, "y": 0.3}}]}),
            state: json!({"holding_left": "", "holding_right": "O17"}),
            hands: Hands::default(),
            arms: [("right_arm".to_owned(), "ready".to_owned())].into(),
            before: std::collections::BTreeMap::new(),
        }
    }

    #[test]
    fn text_keeps_the_words_that_say_what_it_is_about() {
        assert_eq!(
            content_words("Please bring the small white mugs to the tray!"),
            ["bring", "small", "whit", "mug", "tray"]
        );
        for same in ["publish", "publishes", "Published", "publishing"] {
            assert_eq!(content_words(same), ["publish"], "{same}");
        }
        assert_eq!(content_words("stop stopped stopping"), ["stop"; 3]);
        assert_eq!(content_words("move, moved, moving"), ["mov"; 3]);
        assert_eq!(
            content_words("the red bed, a glass"),
            ["red", "bed", "glass"]
        );
    }

    #[test]
    fn what_came_and_went_or_was_found_again_is_no_change() {
        let event = |id: &str, kind: &str| json!({"id": id, "label": "mug", "kind": kind});
        let kept = lasting(vec![
            event("O16", "missing"), // A chair somebody took.
            event("O16", "removed"),
            event("O20", "missing"),  // Found at its new place.
            event("O61", "appeared"), // A glimpse no second look found.
            event("O26", "missing"),  // Overlooked, then seen where it always stood.
            event("O20", "moved"),
            event("O61", "missing"),
            event("O26", "seen_again"),
        ]);
        let told: Vec<_> = kept
            .iter()
            .map(|e| (text(e, "id"), text(e, "kind")))
            .collect();
        assert_eq!(told, [("O16", "missing"), ("O20", "moved")]);
    }

    #[test]
    fn an_objects_story_reads_as_a_line_per_object_and_a_move_links_them() {
        let event = |id: &str, kind: &str, ago: f64, room: &str, other: &str| {
            json!({"id": id, "label": "mug", "kind": kind, "stamp": {"sec": 10_000.0 - ago, "nanosec": 0},
                   "room_id": room, "other_id": other, "detail": ""})
        };
        let events = [
            event("O12", "appeared", 7200.0, "R2", ""),
            event("O12", "missing", 3600.0, "R2", ""),
            event("O31", "appeared", 2400.0, "R3", "O12"),
            event("O12", "removed", 1800.0, "R2", ""),
        ];
        let seen = Observed {
            now_s: 10_000.0,
            rooms: json!({"rooms": [{"id": "R2", "type": "living room", "name": "room B"}]}),
            ..Observed::default()
        };
        assert_eq!(
            story(&events, &seen),
            [
                "O12 mug: appeared 2 h ago in the living room (R2); went missing 60 min ago; \
                 removed 30 min ago",
                "O31 mug: appeared 40 min ago in R3, maybe O12 moved there",
            ]
        );
        let carried = [
            event("O12", "picked", 120.0, "R2", ""),
            event("O12", "placed", 60.0, "R3", ""),
        ];
        assert_eq!(
            story(&carried, &seen),
            ["O12 mug: picked up 2 min ago; put down 60 s ago in R3"]
        );
    }

    #[test]
    fn an_arm_is_checked_at_its_named_pose_by_group_or_side() {
        let goal: Vec<String> = [
            "arm_at(right_arm, ready)",
            "arm_at(right, ready)",
            "arm_at(right_arm, home)",
            "arm_at(left_arm, home)",
        ]
        .map(str::to_owned)
        .to_vec();
        let oks: Vec<Option<bool>> = check(&goal, &seen(), 0.0).iter().map(|v| v.ok).collect();
        assert_eq!(oks, [Some(true), Some(true), Some(false), Some(false)]);
        assert!(checkable("arm_at(right_arm, ready)", &Hands::default()));
        let unknown = Observed {
            arms: std::collections::BTreeMap::new(),
            ..seen()
        };
        assert_eq!(check(&goal[..1], &unknown, 0.0)[0].ok, None);
    }

    #[test]
    fn predicates_are_checked_against_the_world() {
        let goal: Vec<String> = [
            "at(dock)",
            "at(kitchen)",
            "at(O31)",
            "holding(right, O17)",
            "holding(left, O17)",
            "inside(O17, O31)",
            "on(O31, O17)",
            "near(O31)",
        ]
        .map(str::to_owned)
        .to_vec();
        let v = check(&goal, &seen(), 0.0);
        let oks: Vec<Option<bool>> = v.iter().map(|v| v.ok).collect();
        assert_eq!(
            oks,
            [
                Some(true),
                Some(true),
                Some(false),
                Some(true),
                Some(false),
                Some(true),
                Some(false),
                None
            ]
        );
    }

    #[test]
    fn a_hand_is_checked_by_the_name_the_robot_gives_it() {
        let hands: Hands = serde_json::from_value(json!({"gripper": "right"})).unwrap();
        assert!(checkable("holding(gripper, O17)", &hands));
        assert!(!checkable("holding(right, O17)", &hands));
        let seen = Observed { hands, ..seen() };
        let goal = ["holding(gripper, O17)", "holding(gripper, O31)"].map(str::to_owned);
        let verdicts = check(&goal, &seen, 0.0);
        assert_eq!((verdicts[0].ok, verdicts[1].ok), (Some(true), Some(false)));
        assert_eq!(verdicts[1].detail, "the gripper holds O17");
    }

    #[test]
    fn an_object_seen_again_under_another_id_stands_in_for_the_one_moved() {
        let mug = |id: &str, x: f64, last: f64, state: u64| {
            json!({"id": id, "label": "mug", "state": state, "support_id": "",
                   "pose": {"position": {"x": x, "y": 3.0}}, "size": {"x": 0.1, "y": 0.1},
                   "last_seen": {"sec": last, "nanosec": 0}})
        };
        let mut seen = seen();
        seen.objects = json!({"objects": [
            {"id": "O31", "label": "tray", "pose": {"position": {"x": 3.0, "y": 3.0}},
             "size": {"x": 0.4, "y": 0.3}},
            mug("O17", 0.0, 550.0, 0),
            mug("O90", 3.05, 600.0, 0)]});
        let goal = ["inside(O17, O31)".to_owned()];
        let moved = &check(&goal, &seen, 500.0)[0];
        assert_eq!(
            moved.ok,
            Some(true),
            "seen there since the goal was set: {}",
            moved.detail
        );
        assert!(
            moved
                .detail
                .starts_with("O90, a mug seen there after O17 was, is within O31's footprint"),
            "{}",
            moved.detail
        );
        assert_eq!(
            check(&goal, &seen, 700.0)[0].ok,
            Some(false),
            "seen there only before the goal was set, with O17 not known to be gone"
        );
        seen.objects["objects"][1]["state"] = json!(1);
        assert_eq!(
            check(&goal, &seen, 700.0)[0].ok,
            Some(true),
            "O17 gone from where it was: the goal set after the move holds at once"
        );
        seen.objects["objects"][1]["last_seen"]["sec"] = json!(650.0);
        assert_eq!(
            check(&goal, &seen, 500.0)[0].ok,
            None,
            "O17 seen elsewhere after the one in the tray: that one is another mug, and where \
             O17 is now is not known"
        );
        seen.objects["objects"][1]["last_seen"]["sec"] = json!(550.0);
        seen.objects["objects"][2]["state"] = json!(1);
        assert_eq!(
            check(&goal, &seen, 500.0)[0].ok,
            None,
            "one gone from the tray too: where O17 is now is not known"
        );
    }

    #[test]
    fn a_stale_or_removed_object_is_not_judged_where_it_was() {
        let goal = ["inside(O17, O31)".to_owned()];
        let mut seen = seen();
        assert_eq!(check(&goal, &seen, 0.0)[0].ok, Some(true));
        seen.objects["objects"][0]["state"] = json!(1);
        assert_eq!(
            check(&goal, &seen, 0.0)[0].ok,
            None,
            "looked for, not found"
        );
        seen.objects["objects"][0]["state"] = json!(2);
        let removed = &check(&goal, &seen, 0.0)[0];
        assert_eq!(removed.ok, Some(false), "{}", removed.detail);
        assert!(removed.detail.contains("removed O17"), "{}", removed.detail);
    }

    #[test]
    fn an_object_with_no_support_known_is_on_the_smallest_thing_under_it() {
        let mut seen = seen();
        seen.objects = json!({"objects": [
            {"id": "O9", "label": "dining table", "state": 0,
             "pose": {"position": {"x": 0.0, "y": 0.0, "z": 0.4}}, "size": {"x": 2.0, "y": 1.2}},
            {"id": "O3", "label": "rug", "state": 0,
             "pose": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}}, "size": {"x": 4.0, "y": 3.0}},
            {"id": "O244", "label": "mug", "state": 0, "support_id": "",
             "pose": {"position": {"x": 0.5, "y": 0.2, "z": 0.76}}, "size": {"x": 0.1, "y": 0.1}},
            {"id": "O27", "label": "mug", "state": 0, "support_id": "",
             "pose": {"position": {"x": 1.8, "y": 1.0, "z": 0.44}},
             "size": {"x": 0.1, "y": 0.1}}]});
        let objects = seen.objects["objects"].as_array().unwrap().clone();
        let on = |id: &str| {
            let found = objects.iter().find(|o| o["id"] == id).unwrap();
            support_of(found, &seen).map(|s| s["id"].as_str().unwrap().to_owned())
        };
        assert_eq!(
            on("O244").as_deref(),
            Some("O9"),
            "the table, not the rug under both"
        );
        assert_eq!(
            on("O27").as_deref(),
            Some("O3"),
            "off the table: only the rug holds it"
        );
        assert_eq!(on("O9").as_deref(), Some("O3"));
        let mut level = seen.clone();
        level.objects["objects"][0]["pose"]["position"]["z"] = json!(0.72);
        let found = &objects[2];
        assert_eq!(
            support_of(found, &level).map(|s| s["id"].clone()),
            Some(json!("O3")),
            "a box at about its height is no support"
        );
    }

    #[test]
    fn a_detectors_name_is_the_one_live_object_with_all_its_words() {
        let mut seen = seen();
        seen.objects = json!({"objects": [
            {"id": "O27", "label": "mug", "state": 2, "last_seen": {"sec": 100, "nanosec": 0}},
            {"id": "O46", "label": "mug", "state": 1, "last_seen": {"sec": 990, "nanosec": 0}},
            {"id": "O818", "label": "mug", "state": 0, "last_seen": {"sec": 880, "nanosec": 0}},
            {"id": "O5", "label": "red mug", "state": 1},
            {"id": "O6", "label": "cupboard", "state": 0},
            {"id": "O9", "label": "dining table"}]});
        assert_eq!(
            likeliest(&seen, "mug_4"),
            Some((
                "O818".to_owned(),
                "O818 (mug, last seen 2 min ago)".to_owned()
            )),
            "not O46, seen later but looked for there since and not found"
        );
        assert_eq!(likeliest(&seen, "kettle_2"), None);
        assert_eq!(likeliest(&seen, "red_block"), None, "one word is not all");
        assert_eq!(likeliest(&seen, "cup_2"), None, "whole words only");
        seen.objects["objects"][0]["state"] = json!(0);
        assert_eq!(
            likeliest(&seen, "mug_4"),
            None,
            "two live mugs: which is not guessed"
        );
        assert_eq!(
            renamed("inside(mug_4, O31)", &[("mug_4", "O818".to_owned())]),
            "inside(O818, O31)"
        );
    }

    #[test]
    fn a_step_fails_only_on_what_is_plain_and_fresh() {
        let seen = |objects: Value, pose: (f64, f64)| Observed {
            pose: Some(pose),
            objects: json!({"objects": objects}),
            state: json!({"holding_right": "O17", "holding_left": ""}),
            places: vec![
                serde_json::from_value(json!({"name": "dock", "pose": {"x": 0.0, "y": 0.0}}))
                    .unwrap(),
            ],
            ..Observed::default()
        };
        let work = |expect: &str, seen: &Observed| {
            let outputs = json!({"s1_object_id": "O17"}).as_object().cloned().unwrap();
            judge(&[expect.to_owned()], &outputs, seen, 100.0)
        };
        let at = |id: &str, x: f64, seen_s: u32| {
            json!({"id": id, "label": id, "state": 0, "size": {"x": 0.2, "y": 0.2, "z": 0.1},
                   "pose": {"position": {"x": x, "y": 0.0, "z": 0.0}},
                   "last_seen": {"sec": seen_s, "nanosec": 0}})
        };
        let nothing = seen(json!([]), (0.0, 0.0));
        assert_eq!(work("at(dock)", &nothing).work, Work::Done);
        // Past the tolerance but near: the walk ended short, and nothing says it failed.
        let short = seen(json!([]), (0.8, 0.0));
        assert_eq!(work("at(dock)", &short).work, Work::Unknown);
        let far = seen(json!([]), (3.0, 0.0));
        assert_eq!(work("at(dock)", &far).work, Work::NotDone);
        // What a step before it handed on is filled in.
        let taken = work("holding(right, {s1_object_id})", &nothing);
        assert_eq!(taken.work, Work::Done, "{taken:?}");
        let empty = work("holding(left, {s1_object_id})", &nothing);
        assert_eq!(empty.work, Work::NotDone, "{empty:?}");
        let open = work("holding(left, {s9_object_id})", &nothing);
        assert_eq!(open.work, Work::Unknown, "{open:?}");
        // Off the table in a picture taken since, it is off; in an older one nobody knows.
        let off = |seen_s| {
            let objects = json!([at("O17", 2.0, seen_s), at("O31", 0.0, 50)]);
            work("on(O17, O31)", &seen(objects, (0.0, 0.0)))
        };
        assert_eq!(off(130).work, Work::NotDone);
        assert_eq!((off(50).work, off(50).unseen), (Work::Unknown, true));
        // On it by the word of the hand that let go: a camera has to see it first.
        let mut put = at("O17", 0.0, 50);
        put["expected"] = json!([{"why": "put_down", "share": 0.9}]);
        let told = work(
            "on(O17, O31)",
            &seen(json!([put, at("O31", 0.0, 50)]), (0.0, 0.0)),
        );
        assert_eq!((told.work, told.unseen), (Work::Unknown, true), "{told:?}");
        let there = seen(json!([at("O17", 0.0, 130), at("O31", 0.0, 50)]), (0.0, 0.0));
        assert_eq!(work("on(O17, O31)", &there).work, Work::Done);
    }

    #[test]
    fn a_room_too_narrow_to_stand_in_is_reached_at_the_spot_before_it() {
        let goal = ["at(R1)".to_owned()];
        let mut seen = seen();
        seen.pose = Some((40.0, 40.0));
        assert_eq!(rooms_missed(&goal, &seen), ["R1"]);
        assert_eq!(check(&goal, &seen, 0.0)[0].ok, Some(false));
        seen.before.insert("R1".to_owned(), (40.3, 40.4));
        let there = &check(&goal, &seen, 0.0)[0];
        assert_eq!(there.ok, Some(true), "{}", there.detail);
        assert!(there.detail.contains("before R1"), "{}", there.detail);
        seen.pose = Some((42.0, 40.0));
        assert_eq!(check(&goal, &seen, 0.0)[0].ok, Some(false));
    }

    #[test]
    fn a_walk_to_a_room_may_end_in_its_doorway() {
        let goal = ["at(R1)".to_owned()];
        let mut seen = seen();
        // The kitchen reaches from 0 to 4 m.
        for (x, work) in [
            (3.9, Work::Done),
            (4.2, Work::Unknown),
            (4.6, Work::NotDone),
        ] {
            seen.pose = Some((x, 2.0));
            let judged = judge(&goal, &serde_json::Map::new(), &seen, 0.0);
            assert_eq!(judged.work, work, "at {x}: {}", judged.detail);
        }
    }

    #[test]
    fn one_of_many_is_said_in_the_singular() {
        for (many, one) in [
            ("mugs", "mug"),
            ("glasses", "glass"),
            ("glass", "glass"),
            ("boxes", "box"),
            ("benches", "bench"),
            ("dishes", "dish"),
            ("tables", "table"),
        ] {
            assert_eq!(singular(many), one);
        }
    }

    #[test]
    fn what_was_just_seen_is_told_by_its_name_and_when() {
        let mug = |id: &str, sec: u64| json!({"id": id, "label": "mug", "last_seen": {"sec": sec}});
        let mut seen = seen();
        seen.objects = json!({"objects": [mug("O1", 998), mug("O2", 900)]});
        let fresh = just_seen(&seen, "mug", 10.0);
        assert_eq!((fresh.len(), &fresh[0]["id"]), (1, &json!("O1")));
        assert!(just_seen(&seen, "cup", 10.0).is_empty());
        seen.objects = Value::Null;
        assert!(just_seen(&seen, "mug", 10.0).is_empty());
    }

    #[test]
    fn a_failed_pick_says_where_the_object_was_last_seen_and_on_what() {
        let mut seen = seen();
        seen.rooms = json!({"rooms": [{"id": "R3", "name": "office"}]});
        seen.objects = json!({"objects": [
            {"id": "O31", "label": "wooden tray", "room_id": "R3", "last_seen": {"sec": 1000, "nanosec": 0}},
            {"id": "O244", "label": "small white mug", "room_id": "R3", "support_id": "O31",
             "state": 0, "last_seen": {"sec": 880, "nanosec": 0}},
            {"id": "O9", "label": "mug", "last_seen": {"sec": 100, "nanosec": 0}}]});
        let step = PlannedStep {
            id: "s2".to_owned(),
            skill: "PickObject".to_owned(),
            summary: String::new(),
            args: vec![
                StepArg {
                    name: "object_id".to_owned(),
                    value: "mug_4".to_owned(),
                },
                StepArg {
                    name: "phrase".to_owned(),
                    value: "small white mug".to_owned(),
                },
            ],
            ..PlannedStep::default()
        };
        assert_eq!(
            last_seen(&step, &seen).as_deref(),
            Some("small white mug O244: last seen 2 min ago in the office, on wooden tray O31")
        );
        seen.rooms = json!({"rooms": [{"id": "R3", "name": "room A", "type": "living_room"}]});
        let typed = last_seen(&step, &seen).unwrap_or_default();
        assert!(typed.contains(" in the living room (R3),"), "{typed}");

        let by_id = PlannedStep {
            args: vec![StepArg {
                name: "container_id".to_owned(),
                value: "o31".to_owned(),
            }],
            ..step.clone()
        };
        assert!(
            last_seen(&by_id, &seen)
                .unwrap()
                .starts_with("wooden tray O31")
        );

        let unknown = PlannedStep {
            args: vec![StepArg {
                name: "object_id".to_owned(),
                value: "kettle_2".to_owned(),
            }],
            ..step.clone()
        };
        assert_eq!(last_seen(&unknown, &seen), None);

        // A phrase no label holds leaves the id's kind: naming one of two mugs would be a guess.
        let mut red = step;
        red.args[1].value = "red mug".to_owned();
        assert_eq!(last_seen(&red, &seen), None);
        seen.objects["objects"].as_array_mut().unwrap().truncate(2);
        assert!(
            last_seen(&red, &seen)
                .unwrap()
                .starts_with("small white mug O244")
        );
    }
}
