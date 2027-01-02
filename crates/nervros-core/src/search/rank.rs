//! Where to look for something, best first: where the operator said it is, where the world model saw
//! it, where it stood before or went after, then the rooms such things are usually in, the less seen
//! of them first, and the rest. Pure, so the order can be tested without a robot.

use serde::Serialize;
use serde_json::Value;

use super::priors::{is_surface, room_type, rooms_for, stands_on_floor};
use crate::builtins::holds;
use crate::mission::check::named;
use crate::profile::PlaceConfig;
use crate::text;

/// How fast what the world model saw goes stale: an hour old counts about 0.96 of new, a day 0.37.
const DAY_S: f64 = 86_400.0;
/// What each metre to walk takes off a lookout's score: a near room beats a far one of the same
/// odds, a far sighting still beats a near guess.
const PER_METRE: f64 = 0.01;
/// A place the world model holds likelier than this is worth the walk by itself; under it, the
/// room's turn comes.
const WORTH_A_LOOK: f64 = 0.05;
/// How near a table or shelf a named place that faces it is for the robot to see it from there, m.
const FROM_PLACE_M: f64 = 1.0;
/// What each further table or shelf of a room counts of the one before it: the thing lies on one
/// of them, and the next room should not wait for all.
const FURTHER: f64 = 0.9;

/// A place to look.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Lookout {
    /// What to walk to: an object's or a room's id, as `GoToPlace` takes it.
    pub target: String,
    /// What the target is, for a table or shelf to look at: "coffee table".
    #[serde(skip_serializing_if = "String::is_empty")]
    pub label: String,
    /// Why look there, for the operator: "a mug was seen there 3 h ago".
    pub why: String,
    /// The room it is in, when known.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub room: String,
    /// Higher is likelier.
    pub score: f64,
    /// Where it is on the map, when known.
    #[serde(skip)]
    pub xy: Option<(f64, f64)>,
}

impl Lookout {
    /// The target as the operator reads it: "coffee table O12".
    pub(super) fn at(&self) -> String {
        format!("{} {}", self.label, self.target).trim().to_owned()
    }
}

/// What a search is ranked from.
#[derive(Debug, Clone, Copy)]
pub struct Seen<'a> {
    /// The thing, in the operator's words.
    pub words: &'a str,
    /// A `WorldObjectArray`, or null.
    pub objects: &'a Value,
    /// A `RoomArray`, or null.
    pub rooms: &'a Value,
    /// The world model's events for the thing, oldest first (`ObjectEvent`s).
    pub events: &'a [Value],
    /// The robot on the map.
    pub robot: Option<(f64, f64)>,
    /// Unix seconds now.
    pub now_s: f64,
    /// The named places, on the map: a room with some in it is looked at from them.
    pub places: &'a [PlaceConfig],
}

/// The places to look, best first, one per target.
#[must_use]
pub fn rank(seen: &Seen<'_>) -> Vec<Lookout> {
    let mut out: Vec<Lookout> = sightings(seen)
        .into_iter()
        .chain(expected(seen))
        .chain(moves(seen))
        .chain(rooms(seen))
        .collect();
    for l in &mut out {
        if let (Some((x, y)), Some((rx, ry))) = (l.xy, seen.robot) {
            l.score -= PER_METRE * (x - rx).hypot(y - ry);
        }
    }
    out.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut seen_targets = std::collections::BTreeSet::new();
    out.retain(|l| seen_targets.insert(l.target.clone()));
    out
}

/// How much what was seen `at` still counts, now.
fn fresh(at: f64, now_s: f64) -> f64 {
    if at <= 0.0 {
        return 0.3;
    }
    (-(now_s - at).max(0.0) / DAY_S).exp().max(0.1)
}

fn ago(at: f64, now_s: f64) -> String {
    if at <= 0.0 {
        "some time ago".to_owned()
    } else {
        crate::ago(now_s - at)
    }
}

/// The operator's words without the article or owner they start with: "my keys" is "keys".
pub(crate) fn bare(words: &str) -> String {
    const LEADING: [&str; 9] = ["the", "a", "an", "my", "our", "your", "his", "her", "some"];
    let mut rest: Vec<&str> = words.split_whitespace().collect();
    while rest
        .first()
        .is_some_and(|w| LEADING.contains(&w.to_lowercase().as_str()))
    {
        rest.remove(0);
    }
    rest.join(" ")
}

/// The word the world model's labels hold a thing by: the last of `phrase`, without a plural
/// `s`, so "red mugs" is looked up under every label holding "mug".
pub(super) fn label_word(phrase: &str) -> &str {
    crate::mission::check::singular(phrase.split_whitespace().last().unwrap_or(phrase))
}

/// Whether an object is the thing: its label or name holds the words, or, less surely, the
/// last of them, as a plain "mug" may be the "red mug" asked for.
fn matches(o: &Value, words: &str) -> Option<bool> {
    if named(o, words) {
        return Some(true);
    }
    let head = words.split_whitespace().last()?;
    named(o, crate::mission::check::singular(head)).then_some(false)
}

/// Each object the world model has under these words, where it stood; one in a robot's hand stands
/// nowhere to go and look.
fn sightings(seen: &Seen<'_>) -> Vec<Lookout> {
    let words = bare(seen.words);
    seen.objects["objects"]
        .as_array()
        .map_or(&[][..], Vec::as_slice)
        .iter()
        .filter(|o| text(o, "held_by").is_empty())
        .filter_map(|o| matches(o, &words).map(|exact| (o, exact)))
        .map(|(o, exact)| {
            let at = crate::stamp_s(&o["last_seen"]);
            let name = [text(o, "name"), text(o, "label")]
                .into_iter()
                .find(|n| !n.is_empty())
                .unwrap_or("it");
            let label = if exact {
                name.to_owned()
            } else {
                format!("a {name}")
            };
            // Only a sighting that still stands outranks every room; one looked at since and
            // not found, long gone, or said to be elsewhere since, ranks with them.
            let places = places_of(o);
            let told = places.iter().any(|p| text(p, "why") == "told");
            let live = !told && !matches!(o["state"].as_u64(), Some(1 | 2));
            let (weight, why) = match o["state"].as_u64() {
                Some(1) => (
                    0.5,
                    format!(
                        "{label} was seen there {}, and not found there when looked at since",
                        ago(at, seen.now_s)
                    ),
                ),
                Some(2) => (
                    0.25,
                    format!("{label} used to be there, {}", ago(at, seen.now_s)),
                ),
                _ if told => (
                    0.5,
                    format!(
                        "{label} was seen there {}, before it was said to be elsewhere",
                        ago(at, seen.now_s)
                    ),
                ),
                _ if let Some(guess) = places.iter().find(|p| is_guess(p)) => (
                    0.9,
                    format!("{label} {}", went_there(guess, "there", seen.now_s)),
                ),
                _ => (
                    1.0,
                    format!("{label} was seen there {}", ago(at, seen.now_s)),
                ),
            };
            let p = &o["pose"]["position"];
            let sure = if exact { 1.0 } else { 0.6 };
            Lookout {
                target: text(o, "id").to_owned(),
                label: String::new(),
                why,
                room: text(o, "room_id").to_owned(),
                score: f64::from(u8::from(live)) + sure * weight * fresh(at, seen.now_s),
                xy: p["x"].as_f64().zip(p["y"].as_f64()),
            }
        })
        .collect()
}

/// The places the world model says an object may be at (`ExpectedPlace`s), likeliest first.
fn places_of(o: &Value) -> &[Value] {
    o["expected"].as_array().map_or(&[][..], Vec::as_slice)
}

/// Whether an expected place is the object's own, where the world model takes it to be unseen.
fn is_guess(place: &Value) -> bool {
    matches!(text(place, "why"), "put_down" | "rode_along")
}

/// How the world model comes to hold that something is at `place`, after its name: "was put down
/// there by the robot 5 min ago", with `there` for where it is.
fn went_there(place: &Value, there: &str, now_s: f64) -> String {
    let when = ago(crate::stamp_s(&place["since"]), now_s);
    let on = text(place, "support_id");
    match text(place, "why") {
        "put_down" => format!("was put down {there} by the robot {when}, and not seen since"),
        "rode_along" => format!("stood on {on}, which was moved {there}, {when}"),
        "stood_here" if on.is_empty() => format!("stood {there} before, until {when}"),
        "stood_here" => format!("stood {there}, on {on}, before, until {when}"),
        "seen_then" => format!("shows {there} in an old picture, {when}"),
        _ => match text(place, "detail") {
            "" | "operator" => format!("is {there}, you said {when}"),
            who => format!("is {there}, {who} said {when}"),
        },
    }
}

/// Where the thing may be besides where it was last seen: the places the operator told the world
/// model of, before everything else, and those it stood at before or an old picture shows it at,
/// after a sighting that still stands.
fn expected(seen: &Seen<'_>) -> Vec<Lookout> {
    let words = bare(seen.words);
    let known = seen.objects["objects"].as_array().into_iter().flatten();
    let of_known = known
        .filter(|o| text(o, "held_by").is_empty() && matches(o, &words).is_some())
        .flat_map(|o| {
            places_of(o)
                .iter()
                .map(move |place| (text(o, "label"), place))
        });
    let unmapped = seen.objects["told"].as_array().into_iter().flatten();
    let of_unmapped = unmapped
        .map(|t| (text(t, "words"), t["places"].as_array()))
        .filter(|(said, _)| holds_words(said, &words) || holds_words(&words, said))
        .flat_map(|(said, places)| places.into_iter().flatten().map(move |place| (said, place)));
    let surfaces = surfaces(seen);
    of_known
        .chain(of_unmapped)
        .filter(|(_, place)| !is_guess(place))
        .filter_map(|(name, place)| Some((name, place, place["share"].as_f64()?)))
        .filter(|(_, _, share)| *share >= WORTH_A_LOOK)
        .flat_map(|(name, place, share)| {
            let p = &place["pose"]["position"];
            let xy = p["x"].as_f64().zip(p["y"].as_f64());
            let room = text(place, "room_id");
            // What it would stand on is walked to, or what the map has where a picture shows it, or
            // else the room it is in is looked through.
            let pictured = || {
                let at = xy.filter(|_| text(place, "why") == "seen_then")?;
                Some(text(crate::mission::thing_at(seen.objects, at)?, "id"))
            };
            let stands = Some(text(place, "support_id"))
                .filter(|id| !id.is_empty())
                .or_else(pictured)
                .map_or_else(
                    || stands_in(seen, &surfaces, room, xy),
                    |on| vec![Stand::at(on, xy)],
                );
            let first = if text(place, "why") == "told" {
                2.0
            } else {
                1.0
            };
            stands.into_iter().map(move |stand| Lookout {
                why: format!("{name} {}", went_there(place, stand.there, seen.now_s)),
                score: first + share * stand.share,
                target: stand.target,
                label: stand.label,
                room: room.to_owned(),
                xy: stand.xy,
            })
        })
        .collect()
}

/// Whether every word of `needle` is one of `text`'s, whatever the case, and one or many.
fn holds_words(text: &str, needle: &str) -> bool {
    let (text, needle) = (text.to_lowercase(), needle.to_lowercase());
    let singular = crate::mission::check::singular;
    let words: Vec<&str> = text.split_whitespace().map(singular).collect();
    !needle.is_empty()
        && needle
            .split_whitespace()
            .all(|w| words.contains(&singular(w)))
}

/// Where the world model saw it go, or a robot put it: the room of each move, newest counting
/// most.
fn moves(seen: &Seen<'_>) -> Vec<Lookout> {
    let surfaces = surfaces(seen);
    seen.events
        .iter()
        .filter(|e| {
            matches!(
                text(e, "kind"),
                "moved" | "appeared" | "seen_again" | "placed"
            )
        })
        .flat_map(|e| {
            let at = crate::stamp_s(&e["stamp"]);
            let p = &e["position"];
            let room = text(e, "room_id");
            let went = match text(e, "kind") {
                "moved" => "was moved",
                "placed" => "was put down",
                _ => "turned up",
            };
            let xy = p["x"].as_f64().zip(p["y"].as_f64());
            stands_in(seen, &surfaces, room, xy)
                .into_iter()
                .map(move |stand| Lookout {
                    why: format!(
                        "{} {went} {} {}",
                        text(e, "label"),
                        stand.there,
                        ago(at, seen.now_s)
                    ),
                    score: (0.9 + 0.5 * fresh(at, seen.now_s)) * stand.share,
                    target: stand.target,
                    label: stand.label,
                    room: room.to_owned(),
                    xy: stand.xy,
                })
        })
        .collect()
}

/// Where to look from.
struct Stand {
    /// What to walk to, and what that is, as a [`Lookout`] has them.
    target: String,
    label: String,
    xy: Option<(f64, f64)>,
    /// What it counts of the first one.
    share: f64,
    /// Where the thing is taken to be, as seen from here.
    there: &'static str,
}

impl Stand {
    /// The very place.
    fn at(target: &str, xy: Option<(f64, f64)>) -> Self {
        Self {
            target: target.to_owned(),
            label: String::new(),
            xy,
            share: 1.0,
            there: "there",
        }
    }
}

/// Where to look at the room called `id` from, the likeliest first; from `xy`, where the thing is
/// taken to be in it, when nobody knows more of the room. None without an id.
fn stands_in(
    seen: &Seen<'_>,
    surfaces: &[Surface<'_>],
    id: &str,
    xy: Option<(f64, f64)>,
) -> Vec<Stand> {
    let rooms = seen.rooms["rooms"].as_array().into_iter().flatten();
    match rooms.into_iter().find(|r| text(r, "id") == id) {
        _ if id.is_empty() => Vec::new(),
        Some(room) => stands(seen, surfaces, room),
        None => vec![Stand::at(id, xy)],
    }
}

/// Where to look at `room` from. From its middle the cameras see little of what is on a table, so
/// it is looked at from each named place in it and from before each other table and shelf, and from
/// its middle only when it has none of them or the thing stands on the floor.
fn stands(seen: &Seen<'_>, surfaces: &[Surface<'_>], room: &Value) -> Vec<Stand> {
    let mut out: Vec<Stand> = seen
        .places
        .iter()
        .filter(|p| holds(&room["outline"], p.pose.x, p.pose.y))
        .map(|p| Stand {
            there: "in that room",
            ..Stand::at(&p.name, Some((p.pose.x, p.pose.y)))
        })
        .collect();
    let id = text(room, "id");
    let first = i32::from(!out.is_empty());
    let others = surfaces.iter().filter(|s| s.room == id);
    out.extend((first..).zip(others).map(|(n, s)| Stand {
        label: s.label.to_owned(),
        share: FURTHER.powi(n),
        there: "in that room",
        ..Stand::at(s.id, Some(s.xy))
    }));
    if out.is_empty() {
        let c = &room["centroid"];
        out.push(Stand::at(id, c["x"].as_f64().zip(c["y"].as_f64())));
    }
    out
}

/// Every room: those such things are usually in first, each counting more the less of it the
/// camera has seen, since a seen room would have shown the thing.
fn rooms(seen: &Seen<'_>) -> Vec<Lookout> {
    let usual = rooms_for(seen.words);
    let surfaces = surfaces(seen);
    seen.rooms["rooms"]
        .as_array()
        .map_or(&[][..], Vec::as_slice)
        .iter()
        .filter(|r| !text(r, "id").is_empty())
        .flat_map(|r| {
            let kind = room_type(text(r, "type"));
            let rank = usual.iter().position(|u| *u == kind);
            let seen_share = r["floor_coverage"].as_f64().unwrap_or(0.0).clamp(0.0, 1.0);
            let unseen = 0.5 + 0.5 * (1.0 - seen_share);
            let (odds, why) = match rank {
                Some(i) => {
                    let place = if kind.is_empty() {
                        "room"
                    } else {
                        kind.as_str()
                    };
                    (
                        0.8 - 0.1 * f64::from(u32::try_from(i).unwrap_or(4).min(4)),
                        format!("such things are often in the {}", place.replace('_', " ")),
                    )
                }
                None => (0.2, "not looked at for it yet".to_owned()),
            };
            let why = if seen_share < 0.5 {
                format!(
                    "{why}; the camera has seen {:.0}% of it",
                    seen_share * 100.0
                )
            } else {
                why
            };
            stands(seen, &surfaces, r)
                .into_iter()
                .map(move |stand| Lookout {
                    target: stand.target,
                    label: stand.label,
                    why: why.clone(),
                    room: text(r, "id").to_owned(),
                    score: odds * unseen * stand.share,
                    xy: stand.xy,
                })
        })
        .collect()
}

/// Something in a room that things lie on.
struct Surface<'a> {
    id: &'a str,
    label: &'a str,
    room: &'a str,
    xy: (f64, f64),
    size: (f64, f64),
}

/// The tables and shelves no named place looks at, and what else the world model has seen things
/// lie on, the largest first; none for a thing that stands on the floor. A tray on a table is looked
/// at with the table.
fn surfaces<'a>(seen: &Seen<'a>) -> Vec<Surface<'a>> {
    if stands_on_floor(seen.words) {
        return Vec::new();
    }
    let objects = seen.objects["objects"]
        .as_array()
        .map_or(&[][..], Vec::as_slice);
    let holding: std::collections::BTreeSet<&str> =
        objects.iter().map(|o| text(o, "support_id")).collect();
    let mut out: Vec<Surface<'a>> = objects
        .iter()
        .filter(|o| o["state"].as_u64().unwrap_or(0) == 0)
        .filter(|o| text(o, "support_id").is_empty() && text(o, "held_by").is_empty())
        .filter(|o| is_surface(text(o, "label")) || holding.contains(text(o, "id")))
        .filter_map(|o| {
            let (p, size) = (&o["pose"]["position"], &o["size"]);
            Some(Surface {
                id: Some(text(o, "id")).filter(|id| !id.is_empty())?,
                label: text(o, "label"),
                room: text(o, "room_id"),
                xy: p["x"].as_f64().zip(p["y"].as_f64())?,
                size: size["x"]
                    .as_f64()
                    .zip(size["y"].as_f64())
                    .unwrap_or_default(),
            })
        })
        .filter(|s| !seen.places.iter().any(|p| looks_at(p, s)))
        .collect();
    out.sort_by(|a, b| (b.size.0 * b.size.1).total_cmp(&(a.size.0 * a.size.1)));
    out
}

/// Whether a robot at `place` has `surface` before it.
fn looks_at(place: &PlaceConfig, surface: &Surface<'_>) -> bool {
    let (dx, dy) = (surface.xy.0 - place.pose.x, surface.xy.1 - place.pose.y);
    let away = dx.hypot(dy);
    let ahead = dx * place.pose.yaw.cos() + dy * place.pose.yaw.sin();
    away < surface.size.0.hypot(surface.size.1) / 2.0 + FROM_PLACE_M && ahead > 0.5 * away
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    const NOW: f64 = 1_000_000.0;

    fn rooms() -> Value {
        json!({"rooms": [
            {"id": "R1", "type": "kitchen", "centroid": {"x": 0.0, "y": 0.0}, "floor_coverage": 0.9},
            {"id": "R2", "type": "office", "centroid": {"x": 8.0, "y": 0.0}, "floor_coverage": 0.2},
            {"id": "R3", "type": "bathroom", "centroid": {"x": 2.0, "y": 0.0}, "floor_coverage": 1.0}]})
    }

    fn order(seen: &Seen<'_>) -> Vec<String> {
        rank(seen).into_iter().map(|l| l.target).collect()
    }

    #[test]
    fn a_sighting_comes_first_and_a_stale_one_after_a_fresh_one() {
        let objects = json!({"objects": [
            {"id": "O1", "label": "mug", "room_id": "R1", "state": 1,
             "pose": {"position": {"x": 0.5, "y": 0.0}}, "last_seen": {"sec": NOW - 600.0}},
            {"id": "O2", "label": "mug", "room_id": "R2", "state": 0,
             "pose": {"position": {"x": 8.5, "y": 0.0}}, "last_seen": {"sec": NOW - 3600.0}}]});
        let rooms = rooms();
        let seen = Seen {
            words: "mug",
            objects: &objects,
            rooms: &rooms,
            events: &[],
            robot: Some((0.0, 0.0)),
            now_s: NOW,
            places: &[],
        };
        let ranked = rank(&seen);
        assert_eq!(
            ranked.iter().map(|l| l.target.as_str()).collect::<Vec<_>>(),
            ["O2", "O1", "R2", "R1", "R3"],
            "the office, a fifth seen, can hide another mug more than the kitchen, nine tenths seen"
        );
        assert_eq!(ranked[0].why, "mug was seen there 60 min ago");
        assert!(
            ranked[1]
                .why
                .contains("not found there when looked at since")
        );
    }

    #[test]
    fn a_sighting_not_found_since_ranks_with_the_rooms_not_above_them() {
        let objects = json!({"objects": [
            {"id": "O1", "label": "mug", "room_id": "R3", "state": 1,
             "pose": {"position": {"x": 2.0, "y": 0.0}}, "last_seen": {"sec": NOW - 86_400.0}}]});
        let rooms = rooms();
        let seen = Seen {
            words: "mug",
            objects: &objects,
            rooms: &rooms,
            events: &[],
            robot: Some((0.0, 0.0)),
            now_s: NOW,
            places: &[],
        };
        let order = order(&seen);
        let at = |t: &str| order.iter().position(|o| o == t);
        assert!(at("R1") < at("O1") && at("R2") < at("O1"), "{order:?}");
    }

    #[test]
    fn with_no_sighting_the_usual_rooms_come_first_the_least_seen_most() {
        let objects = json!({"objects": []});
        let rooms = rooms();
        let seen = Seen {
            words: "my keys",
            objects: &objects,
            rooms: &rooms,
            events: &[],
            robot: Some((0.0, 0.0)),
            now_s: NOW,
            places: &[],
        };
        // The kitchen is one of the rooms keys are in; then the less seen of the others.
        assert_eq!(order(&seen), ["R1", "R2", "R3"]);

        let seen = Seen {
            words: "cup",
            ..seen
        };
        let ranked = rank(&seen);
        assert_eq!(ranked[0].target, "R1", "cups are kitchen things");
        assert_eq!(ranked[1].target, "R2", "then the office, little of it seen");
        assert!(
            ranked[1].why.ends_with("the camera has seen 20% of it"),
            "{}",
            ranked[1].why
        );
    }

    #[test]
    fn a_thing_asked_for_with_more_words_still_finds_a_plainer_one_after_an_exact_one() {
        let objects = json!({"objects": [
            {"id": "O1", "label": "mug", "room_id": "R1", "state": 0, "last_seen": {"sec": NOW}},
            {"id": "O2", "label": "mug", "name": "red mug", "room_id": "R2", "state": 0,
             "last_seen": {"sec": NOW}}]});
        let rooms = rooms();
        let seen = Seen {
            words: "my red mug",
            objects: &objects,
            rooms: &rooms,
            events: &[],
            robot: None,
            now_s: NOW,
            places: &[],
        };
        let ranked = rank(&seen);
        assert_eq!(
            (ranked[0].target.as_str(), ranked[1].target.as_str()),
            ("O2", "O1")
        );
        assert_eq!(ranked[1].why, "a mug was seen there just now");
        assert_eq!(bare("The keys"), "keys");
        assert_eq!(
            [
                label_word("red mugs"),
                label_word("keys"),
                label_word("glass")
            ],
            ["mug", "key", "glass"]
        );
        let keyboard = json!({"label": "keyboard", "name": ""});
        assert_eq!(matches(&keyboard, "keys"), None, "keys are not a keyboard");
        assert_eq!(
            matches(&json!({"label": "mug", "name": ""}), "red mugs"),
            Some(false)
        );
    }

    #[test]
    fn a_move_points_at_the_room_it_went_to_and_each_target_comes_once() {
        let objects = json!({"objects": []});
        let rooms = rooms();
        let events = [json!({"kind": "moved", "label": "mug", "room_id": "R3",
                             "position": {"x": 2.0, "y": 0.0}, "stamp": {"sec": NOW - 60.0}})];
        let seen = Seen {
            words: "mug",
            objects: &objects,
            rooms: &rooms,
            events: &events,
            robot: None,
            now_s: NOW,
            places: &[],
        };
        let ranked = rank(&seen);
        assert_eq!(ranked[0].target, "R3");
        assert_eq!(ranked[0].why, "mug was moved there 60 s ago");
        assert_eq!(ranked.iter().filter(|l| l.target == "R3").count(), 1);
    }

    #[test]
    fn what_an_old_picture_shows_is_looked_for_at_what_stands_there() {
        let object = |id: &str, label: &str, x: f64, side: f64| {
            json!({"id": id, "label": label, "room_id": "R1", "state": 0,
                   "size": {"x": side, "y": side, "z": 0.7},
                   "pose": {"position": {"x": x, "y": 0.0, "z": 0.4},
                            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}})
        };
        let mut told = vec![
            object("O5", "table", 3.3, 1.2),
            object("O6", "bowl", 3.0, 0.2),
        ];
        let rooms = rooms();
        let target = |objects: Vec<Value>| {
            let objects = json!({"objects": objects, "told": [{"words": "tablecloth",
                "places": [place("seen_then", 0.4, "R1", "", 600.0, "v7")]}]});
            let ranked = rank(&Seen {
                words: "tablecloth",
                objects: &objects,
                rooms: &rooms,
                events: &[],
                robot: None,
                now_s: NOW,
                places: &[],
            });
            let pictured = ranked.iter().find(|l| l.why.contains("old picture"));
            pictured.map(|l| l.target.clone())
        };
        assert_eq!(
            target(told.clone()).as_deref(),
            Some("O5"),
            "not the bowl on it"
        );
        told[0]["state"] = json!(2);
        told.pop();
        assert_eq!(
            target(told).as_deref(),
            Some("R1"),
            "the table is gone: its room"
        );
    }

    #[test]
    fn a_word_is_held_in_one_or_many() {
        assert!(holds_words("my keys", "key"));
        assert!(holds_words("Red Mug", "mugs"));
        assert!(!holds_words("keyboard", "key"));
        assert!(!holds_words("red mug", ""));
    }

    /// An `ExpectedPlace` as canopy publishes it.
    fn place(why: &str, share: f64, room: &str, support: &str, ago_s: f64, by: &str) -> Value {
        json!({"why": why, "share": share, "room_id": room, "support_id": support, "detail": by,
               "pose": {"position": {"x": 3.0, "y": 0.0}}, "since": {"sec": NOW - ago_s}})
    }

    #[test]
    fn what_the_operator_said_goes_before_a_sighting_and_an_earlier_stand_after_one() {
        let objects = json!({"objects": [
            {"id": "O1", "label": "mug", "room_id": "R1", "state": 0, "existence": 0.1,
             "last_seen": {"sec": NOW - 3600.0}, "pose": {"position": {"x": 0.5, "y": 0.0}},
             "expected": [place("told", 0.6, "R3", "", 60.0, "operator"),
                          place("stood_here", 0.2, "R2", "O9", 7200.0, ""),
                          place("stood_here", 0.03, "R2", "O8", 7200.0, "")]},
            {"id": "O2", "label": "mug", "room_id": "R2", "state": 0, "existence": 0.9,
             "last_seen": {"sec": NOW - 60.0}, "pose": {"position": {"x": 8.5, "y": 0.0}}}],
            "told": [{"words": "red mug", "places": [
                         place("told", 0.7, "R1", "O5", 300.0, "Ana"),
                         place("seen_then", 0.4, "R4", "", 600.0, "1735412345678_head")]},
                     {"words": "keys", "places": [place("told", 0.7, "R2", "", 30.0, "")]}]});
        let rooms = rooms();
        let ranked = rank(&Seen {
            words: "my mug",
            objects: &objects,
            rooms: &rooms,
            events: &[],
            robot: None,
            now_s: NOW,
            places: &[],
        });
        let targets: Vec<&str> = ranked.iter().map(|l| l.target.as_str()).collect();
        assert_eq!(targets[..5], ["O5", "R3", "O2", "R4", "O9"], "{ranked:?}");
        assert!(
            !targets.contains(&"O8"),
            "too unlikely for a walk of its own"
        );
        assert_eq!(ranked[0].why, "red mug is there, Ana said 5 min ago");
        assert_eq!(ranked[1].why, "mug is there, you said 60 s ago");
        assert_eq!(
            ranked[3].why,
            "red mug shows there in an old picture, 10 min ago"
        );
        assert_eq!(
            ranked[4].why,
            "mug stood there, on O9, before, until 2 h ago"
        );
        let doubted = ranked.iter().find(|l| l.target == "O1").unwrap();
        assert!(doubted.why.ends_with("before it was said to be elsewhere"));
    }

    #[test]
    fn a_told_room_is_looked_through_from_its_tables_before_any_other() {
        let (mut objects, rooms) = furnished();
        let said = [place("told", 0.7, "R1", "", 60.0, "operator")];
        objects["told"] = json!([{"words": "yellow block", "places": said},
                                 {"words": "suitcase", "places": said}]);
        let seen = Seen {
            words: "the yellow block",
            objects: &objects,
            rooms: &rooms,
            events: &[],
            robot: None,
            now_s: NOW,
            places: &[],
        };
        let ranked = rank(&seen);
        let targets: Vec<&str> = ranked.iter().map(|l| l.target.as_str()).collect();
        assert_eq!(targets, ["O2", "O5", "O1", "R2"], "{ranked:?}");
        assert_eq!(ranked[0].label, "coffee table");
        assert_eq!(
            ranked[0].why,
            "yellow block is in that room, you said 60 s ago"
        );
        assert!(ranked[2].score > 2.0, "all of them before the office");
        // Something that stands on the floor shows from the middle of the room.
        let ranked = rank(&Seen {
            words: "suitcase",
            ..seen
        });
        assert_eq!(ranked[0].target, "R1");
        assert_eq!(ranked[0].why, "suitcase is there, you said 60 s ago");
        // And one seen to go into a room is looked for there the same way.
        let moved = [json!({"kind": "moved", "label": "wallet", "room_id": "R1",
                            "position": {"x": 2.0, "y": 0.0}, "stamp": {"sec": NOW - 60.0}})];
        let ranked = rank(&Seen {
            words: "wallet",
            events: &moved,
            ..seen
        });
        assert_eq!(ranked[0].target, "O2", "{ranked:?}");
        assert_eq!(ranked[0].why, "wallet was moved in that room 60 s ago");
    }

    #[test]
    fn an_unseen_place_of_its_own_says_how_the_thing_got_there() {
        let objects = json!({"objects": [
            {"id": "O1", "label": "mug", "room_id": "R1", "state": 0, "last_seen": {"sec": NOW},
             "expected": [place("rode_along", 0.6, "R1", "O5", 60.0, "")]},
            {"id": "O2", "label": "mug", "room_id": "R2", "state": 0, "last_seen": {"sec": NOW},
             "expected": [place("put_down", 0.6, "R2", "", 300.0, "robot")]}]});
        let rooms = rooms();
        let ranked = rank(&Seen {
            words: "mug",
            objects: &objects,
            rooms: &rooms,
            events: &[],
            robot: None,
            now_s: NOW,
            places: &[],
        });
        assert_eq!(ranked[0].target, "O1");
        assert_eq!(
            ranked[0].why,
            "mug stood on O5, which was moved there, 60 s ago"
        );
        assert_eq!(
            ranked[1].why,
            "mug was put down there by the robot 5 min ago, and not seen since"
        );
    }

    #[test]
    fn a_thing_a_robot_put_down_is_looked_for_there_and_one_in_its_hand_nowhere() {
        let objects = json!({"objects": [
            {"id": "O7", "label": "mug", "held_by": "robot", "state": 0, "room_id": "R1",
             "last_seen": {"sec": NOW - 5.0}, "pose": {"position": {"x": 0.0, "y": 0.0}}}]});
        let rooms = rooms();
        let events = [json!({"kind": "placed", "label": "mug", "room_id": "R3",
                             "position": {"x": 2.0, "y": 0.0}, "stamp": {"sec": NOW - 60.0}})];
        let ranked = rank(&Seen {
            words: "mug",
            objects: &objects,
            rooms: &rooms,
            events: &events,
            robot: None,
            now_s: NOW,
            places: &[],
        });
        assert_eq!(ranked[0].why, "mug was put down there 60 s ago");
        assert!(ranked.iter().all(|l| l.target != "O7"));
    }

    /// A living room with a bookshelf, a coffee table that holds a tray and a vase, an armchair a
    /// book was seen on, a table long gone, and an office with nothing in it.
    fn furnished() -> (Value, Value) {
        let object = |id: &str, label: &str, x: f64, side: f64, on: &str| {
            json!({"id": id, "label": label, "room_id": "R1", "state": 0, "support_id": on,
                   "pose": {"position": {"x": x, "y": 0.0}}, "size": {"x": side, "y": side}})
        };
        let mut gone = object("O7", "dining table", 3.0, 2.0, "");
        gone["state"] = json!(1);
        let objects = json!({"objects": [
            object("O1", "bookshelf", 1.0, 0.5, ""),
            object("O2", "coffee table", 3.0, 1.0, ""),
            object("O3", "tray", 3.0, 0.4, "O2"),
            object("O4", "vase", 3.0, 0.1, "O3"),
            object("O5", "armchair", 2.0, 0.8, ""),
            object("O6", "book", 2.0, 0.2, "O5"),
            gone]});
        let square = json!({"points": [{"x": 0.0, "y": -2.0}, {"x": 4.0, "y": -2.0},
                                       {"x": 4.0, "y": 2.0}, {"x": 0.0, "y": 2.0}]});
        let rooms = json!({"rooms": [
            {"id": "R1", "type": "living_room", "outline": square, "floor_coverage": 0.5,
             "centroid": {"x": 2.0, "y": 0.0}},
            {"id": "R2", "type": "office", "centroid": {"x": 8.0, "y": 0.0},
             "floor_coverage": 0.5}]});
        (objects, rooms)
    }

    #[test]
    fn a_small_thing_is_looked_for_at_a_rooms_tables_and_shelves_the_largest_first() {
        let (objects, rooms) = furnished();
        let seen = Seen {
            words: "my wallet",
            objects: &objects,
            rooms: &rooms,
            events: &[],
            robot: None,
            now_s: NOW,
            places: &[],
        };
        let ranked = rank(&seen);
        let at: Vec<String> = ranked.iter().map(Lookout::at).collect();
        assert_eq!(at, ["coffee table O2", "armchair O5", "bookshelf O1", "R2"]);
        assert!(
            ranked[0].why.contains("the living room"),
            "{}",
            ranked[0].why
        );
        // A dog is on none of them.
        let dog = Seen {
            words: "the dog",
            ..seen
        };
        assert_eq!(order(&dog), ["R1", "R2"]);
    }

    #[test]
    fn a_table_a_named_place_faces_is_looked_at_from_that_place() {
        let (objects, rooms) = furnished();
        let place = |x: f64, yaw: f64| PlaceConfig {
            name: "table_side".to_owned(),
            aliases: Vec::new(),
            frame: "map".to_owned(),
            pose: crate::profile::PlacePose { x, y: 0.0, yaw },
            near: Vec::new(),
        };
        // At the coffee table and too far from the armchair behind it, first facing them, then
        // turned away.
        let places = [place(3.9, std::f64::consts::PI)];
        let seen = Seen {
            words: "wallet",
            objects: &objects,
            rooms: &rooms,
            events: &[],
            robot: None,
            now_s: NOW,
            places: &places,
        };
        assert_eq!(order(&seen), ["table_side", "O5", "O1", "R2"]);
        let turned = [place(3.9, 0.0)];
        let seen = Seen {
            places: &turned,
            ..seen
        };
        assert_eq!(order(&seen), ["table_side", "O2", "O5", "O1", "R2"]);
    }

    #[test]
    fn a_room_with_named_places_in_it_is_looked_at_from_them_the_nearest_first() {
        let objects = json!({"objects": []});
        let square = |x0: f64, x1: f64| {
            json!({"points": [{"x": x0, "y": -1.0}, {"x": x1, "y": -1.0}, {"x": x1, "y": 1.0},
                              {"x": x0, "y": 1.0}]})
        };
        let rooms = json!({"rooms": [
            {"id": "R1", "type": "bedroom", "outline": square(0.0, 4.0),
             "centroid": {"x": 2.0, "y": 0.0}, "floor_coverage": 0.5},
            {"id": "R2", "type": "office", "outline": square(4.0, 8.0),
             "centroid": {"x": 6.0, "y": 0.0}, "floor_coverage": 0.5}]});
        let place = |name: &str, x: f64| PlaceConfig {
            name: name.to_owned(),
            aliases: Vec::new(),
            frame: "map".to_owned(),
            pose: crate::profile::PlacePose {
                x,
                y: 0.5,
                yaw: 0.0,
            },
            near: Vec::new(),
        };
        let places = [place("far_nightstand", 3.5), place("near_nightstand", 0.5)];
        let seen = Seen {
            words: "toy",
            objects: &objects,
            rooms: &rooms,
            events: &[],
            robot: Some((0.0, 0.0)),
            now_s: NOW,
            places: &places,
        };
        assert_eq!(
            order(&seen),
            ["near_nightstand", "far_nightstand", "R2"],
            "toys are bedroom things; the office has no place named in it"
        );
        assert!(!holds(&json!({"points": []}), 0.0, 0.0));
    }
}
