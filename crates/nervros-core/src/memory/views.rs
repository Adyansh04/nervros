//! `search_views`, `changes` and `tell_place`: what the world model can say of the past beyond
//! its map. Something nobody asked its detector for is looked for in the pictures it kept; what is
//! different since a time is reported with pictures from before and after, and the operator says
//! whether it is so; and what a person says of where a thing is becomes a place to look at.

use std::borrow::Cow;
use std::fmt::Write as _;
use std::sync::Arc;

use async_trait::async_trait;
use serde_json::{Value, json};

use super::Records;
use super::clock::{self, Period};
use super::recall::{room_name, rooms_of};
use super::world::{SEARCH_WAIT, Verdict, View};
use crate::mission::check::{Observed, object};
use crate::mission::thing_at;
use crate::profile::WorldConfig;
use crate::tools::{
    Assessment, Risk, SchemaPart, SchemaSource, Tool, ToolOutcome, ToolSpec, world_label,
};
use crate::vision::{Instance, SnapshotStore};
use crate::{given, text};

/// What a find in an old picture is worth.
const SEEN_THEN: &str = "it stood there when the picture was taken; only a look says whether it \
                         still does, from where `walk_to` takes the robot";
/// The most finds and changes one answer names.
const MOST_LINES: usize = 12;
/// The most finds or changes that come with pictures.
const MOST_PICTURED: usize = 2;

/// The tools over the world model's memory that its services allow, with what the installed
/// interfaces have.
pub(crate) fn tools(
    records: &Arc<Records>,
    snapshots: &Arc<SnapshotStore>,
    schemas: &dyn SchemaSource,
) -> Vec<Arc<dyn Tool>> {
    let world = &records.world;
    let mut tools: Vec<Arc<dyn Tool>> = Vec::new();
    if world.has(|w| w.search_views.as_ref()) {
        tools.push(Arc::new(SearchViews {
            spec: search_spec(),
            records: Arc::clone(records),
            snapshots: Arc::clone(snapshots),
        }));
    }
    if world.has(|w| w.change_report.as_ref()) {
        tools.push(Arc::new(Changes {
            spec: changes_spec(world.has(|w| w.judge_change.as_ref())),
            records: Arc::clone(records),
            snapshots: Arc::clone(snapshots),
        }));
    }
    if world.has(|w| w.tell_place.as_ref()) {
        // An older canopy would drop the word unsaid, and take the thing for the one it knows.
        let request = schemas.schema(WorldConfig::TELL_TYPE, SchemaPart::Request, &[]);
        let only_known = request.is_ok_and(|r| r["properties"]["another"].is_null());
        tools.push(Arc::new(TellPlace {
            spec: tell_spec(!only_known),
            records: Arc::clone(records),
        }));
    }
    tools
}

/// The one room `place` names, by its id.
fn one_room(place: &str, records: &Records, seen: &Observed) -> Result<String, String> {
    let mut ids = rooms_of(place, records, seen)?.into_iter();
    let first = ids.next().unwrap_or_default();
    match ids.next() {
        None => Ok(first),
        Some(other) => Err(format!(
            "several rooms are called \"{place}\", such as {first} and {other}: say which by its id"
        )),
    }
}

/// Where the world model puts something, as "in the kitchen, on table O5".
fn place_said(seen: &Observed, room: &str, support: &str) -> String {
    let mut said = String::new();
    if !room.is_empty() {
        let _ = write!(said, "in the {}", room_name(seen, room));
    }
    if let Some(on) = object(&seen.objects, support) {
        let comma = if said.is_empty() { "" } else { ", " };
        let _ = write!(said, "{comma}on {} {support}", text(on, "label"));
    }
    said
}

/// Where a find in an old picture stood, and what to walk to for a look at it: what it stood on, else
/// the thing the map has there, else the room.
fn stood_at<'s>(seen: &'s Observed, find: &'s Value) -> (String, &'s str) {
    let (room, support) = (text(find, "room_id"), text(find, "support_id"));
    let mut said = place_said(seen, room, support);
    if !support.is_empty() {
        return (said, support);
    }
    let (x, y) = (&find["position"]["x"], &find["position"]["y"]);
    let point = x.as_f64().zip(y.as_f64());
    let Some(thing) = point.and_then(|at| thing_at(&seen.objects, at)) else {
        return (said, room);
    };
    let comma = if said.is_empty() { "" } else { ", " };
    let _ = write!(
        said,
        "{comma}at {} {}",
        text(thing, "label"),
        text(thing, "id")
    );
    (said, text(thing, "id"))
}

/// Shows a kept view with `label` marked at `roi` on it, to the operator and the model.
async fn picture(
    snapshots: &SnapshotStore,
    view: View,
    label: &str,
    out: &mut ToolOutcome,
) -> Option<Value> {
    let marks = view.roi.map(|bbox| Instance {
        label: label.to_owned(),
        score: 1.0,
        bbox,
        mask: None,
    });
    let kept = snapshots.keep(view.jpeg, view.at_s, marks.into_iter().collect());
    let snapshot = kept
        .await
        .map_err(|e| tracing::warn!(error = %e, "a kept view does not open"))
        .ok()?;
    out.images.push(snapshot.image.clone());
    Some(json!({
        "snapshot": snapshot.id,
        "camera": view.camera,
        "taken": clock::said(view.at_s, crate::now_s()),
    }))
}

fn search_spec() -> ToolSpec {
    let mut spec = ToolSpec::new(
        "search_views",
        "Looks through the pictures the robot kept for something its map does not hold, such as \
         \"fire extinguisher\" or \"umbrella\", without moving: for a thing `find_objects` does not \
         know. It takes up to a minute or two. What it finds stood there when the picture was \
         taken, which is no proof that it still does; the robot takes it as a place to look at. \
         With nothing found, say so: the robot has not seen one, or did not keep a picture of it.",
        json!({"type": "object", "properties": {
            "query": {"type": "string", "description": "The thing in a few words, as one would see it."},
            "place": {"type": "string", "description": "Only pictures of this room, by its id or name."},
            "when": {"type": "string", "description": "Only pictures from then, such as \"yesterday\" or \"last 3 h\"."}
        }, "required": ["query"], "additionalProperties": false}),
        Risk::Observe,
    );
    spec.timeout = SEARCH_WAIT;
    spec
}

/// `search_views`.
struct SearchViews {
    spec: ToolSpec,
    records: Arc<Records>,
    snapshots: Arc<SnapshotStore>,
}

impl SearchViews {
    async fn search(&self, args: &Value) -> Result<ToolOutcome, String> {
        let query = given(args, "query").ok_or("`query` is what to look for")?;
        let period = match given(args, "when") {
            Some(when) => clock::period(when, crate::now_s())?,
            None => Period::ALWAYS,
        };
        let world = &self.records.world;
        let seen = world.now().await;
        let room = match given(args, "place") {
            Some(place) => one_room(place, &self.records, &seen)?,
            None => String::new(),
        };
        let reply = world.search_views(query, &room, period).await?;
        let finds = reply["finds"].as_array().cloned().unwrap_or_default();
        let looked = json!({"looked_through": reply["views_searched"],
                            "of_pictures": reply["views_kept"]});
        let mut out = ToolOutcome::ok(json!({"found": finds.len(), "searched": looked}));
        if finds.is_empty() {
            out.message = format!("no kept picture shows a {query}");
            return Ok(out);
        }
        let mut lines = Vec::new();
        for (i, find) in finds.iter().take(MOST_LINES).enumerate() {
            let at_s = world.unix_s(&find["view"]["stamp"]);
            let (stood, walk_to) = stood_at(&seen, find);
            let mut line = json!({
                "stood": stood,
                "walk_to": walk_to,
                "seen": clock::said(at_s, crate::now_s()),
                "in_pictures": find["views"],
                "sure": rounded(&find["score"]),
            });
            if let Some(known) = object(&seen.objects, text(find, "object_id")) {
                line["the_map_has"] =
                    json!(format!("{} {}", text(known, "label"), text(known, "id")));
            }
            if i < MOST_PICTURED {
                let id = text(&find["view"], "id");
                match world.view_named(id).await {
                    Ok(view) => {
                        let view = View {
                            roi: super::world::roi(&find["roi"]),
                            ..view
                        };
                        if let Some(shown) = picture(&self.snapshots, view, query, &mut out).await {
                            line["picture"] = shown;
                        }
                    }
                    Err(e) => tracing::info!(error = %e, view = id, "no picture of a find"),
                }
            }
            lines.push(line);
        }
        out.data["finds"] = json!(lines);
        SEEN_THEN.clone_into(&mut out.message);
        Ok(out)
    }
}

fn rounded(value: &Value) -> Value {
    value
        .as_f64()
        .map_or(Value::Null, |v| json!((v * 100.0).round() / 100.0))
}

#[async_trait]
impl Tool for SearchViews {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        self.search(&args).await.unwrap_or_else(ToolOutcome::failed)
    }
}

fn changes_spec(judged: bool) -> ToolSpec {
    let mut properties = json!({
        "since": {"type": "string", "description": "Since when, such as \"yesterday 18:00\" or \"this morning\". Leave it out for since the robot last started here."},
        "place": {"type": "string", "description": "Only this room, by its id or name."}
    });
    let verdict = if judged {
        properties["object_id"] = json!({"type": "string", "description": "To pass on the operator's word on one change: its object."});
        properties["kind"] = json!({"type": "string", "enum": KINDS, "description": "With object_id: the kind reported."});
        properties["right"] = json!({"type": "boolean", "description": "With object_id: whether the operator says it is so."});
        properties["same_as"] = json!({"type": "string", "description": "With kind `new` and right false, when the operator says the new thing is an old one that was moved: the old one's id."});
        " When the operator says that a change is so or is not, pass it on with `object_id`, `kind` \
         and `right`, and with `same_as` when a new thing is an old one."
    } else {
        ""
    };
    let mut spec = ToolSpec::new(
        "changes",
        &format!(
            "What is different in the building since a time: things moved, missing, replaced or \
             new, with pictures from before and after; and what the robot could not check, which \
             is not the same as unchanged. It moves nothing.{verdict}"
        ),
        json!({"type": "object", "properties": properties, "additionalProperties": false}),
        Risk::Observe,
    );
    spec.timeout = std::time::Duration::from_mins(1);
    spec
}

/// The kinds of `WorldChange`.
const KINDS: [&str; 5] = ["moved", "missing", "replaced", "new", "unseen"];

/// `changes`.
struct Changes {
    spec: ToolSpec,
    records: Arc<Records>,
    snapshots: Arc<SnapshotStore>,
}

impl Changes {
    async fn report(&self, args: &Value) -> Result<ToolOutcome, String> {
        let now_s = crate::now_s();
        let since = given(args, "since")
            .map(|since| clock::since(since, now_s))
            .transpose()?;
        let world = &self.records.world;
        let seen = world.now().await;
        let room = match given(args, "place") {
            Some(place) => one_room(place, &self.records, &seen)?,
            None => String::new(),
        };
        let reply = world.changes(since, &room, true).await?;
        let changes = reply["changes"].as_array().cloned().unwrap_or_default();
        let (unknown, known): (Vec<&Value>, Vec<&Value>) =
            changes.iter().partition(|c| c["kind"] == "unseen");
        let mut out = ToolOutcome::ok(json!({
            "since": clock::said(world.unix_s(&reply["since"]), now_s),
            "rooms": checked_rooms(&reply, &seen),
        }));
        let mut lines = Vec::new();
        for (i, change) in known.iter().take(MOST_LINES).enumerate() {
            let mut line = json!({"change": change_said(change, &seen),
                                  "sure": rounded(&change["belief"])});
            if i < MOST_PICTURED {
                for (key, roi) in [("before", "before_roi"), ("after", "after_roi")] {
                    let Some(id) = given(&change[key], "id") else {
                        continue;
                    };
                    let Ok(view) = world.view_named(id).await else {
                        continue;
                    };
                    let view = View {
                        roi: super::world::roi(&change[roi]),
                        ..view
                    };
                    let label = format!("{key}: {}", text(&change["object"], "label"));
                    if let Some(shown) = picture(&self.snapshots, view, &label, &mut out).await {
                        line[key] = shown;
                    }
                }
            }
            lines.push(line);
        }
        out.data["changed"] = json!(lines);
        if !unknown.is_empty() {
            let named = unknown.iter().take(MOST_LINES);
            let said: Vec<String> = named.map(|c| change_said(c, &seen)).collect();
            out.data["not_checked"] = json!(said);
        }
        let more = |n: usize| n.saturating_sub(MOST_LINES);
        let left_out = more(known.len()) + more(unknown.len());
        if left_out > 0 {
            out.data["more"] = json!(left_out);
        }
        out.message = format!(
            "{} and {} not checked",
            crate::counted(known.len(), "change"),
            crate::counted(unknown.len(), "thing")
        );
        Ok(out)
    }

    /// The operator's verdict on one change, or none when a report is asked for.
    fn verdict(args: &Value) -> Option<Result<Verdict<'_>, String>> {
        let object = given(args, "object_id")?;
        let same_as = given(args, "same_as");
        let kind = given(args, "kind").filter(|k| KINDS.contains(k));
        Some(match (kind, args["right"].as_bool()) {
            (Some(kind), Some(right)) if same_as.is_some() && (right || kind != "new") => {
                Err(format!(
                    "`same_as` goes with kind `new` and `right` false, not with {kind} and {right}: \
                     name the new thing in `object_id` and the old one in `same_as`"
                ))
            }
            (Some(kind), Some(right)) => Ok(Verdict {
                object,
                kind,
                right,
                same_as,
            }),
            _ => Err(format!(
                "a verdict on {object} takes `kind`, as reported ({}), and `right`",
                KINDS.join(", ")
            )),
        })
    }
}

/// How many of each room's things were looked at since, as "kitchen: 5 of 8".
fn checked_rooms(reply: &Value, seen: &Observed) -> Vec<String> {
    let list = |key: &str| reply[key].as_array().cloned().unwrap_or_default();
    let (things, checked) = (list("things"), list("checked"));
    list("room_ids")
        .iter()
        .enumerate()
        .filter_map(|(i, id)| {
            let count = |of: &[Value]| of.get(i).and_then(Value::as_u64);
            Some(format!(
                "{}: {} of {} things checked",
                room_name(seen, id.as_str()?),
                count(&checked)?,
                count(&things)?
            ))
        })
        .collect()
}

/// A `WorldChange` in a sentence.
fn change_said(change: &Value, seen: &Observed) -> String {
    let thing = &change["object"];
    let named = [text(thing, "name"), text(thing, "label")]
        .into_iter()
        .find(|n| !n.is_empty())
        .unwrap_or("object");
    let mut said = format!("{} {}", world_label(named), text(thing, "id"));
    let here = place_said(seen, text(thing, "room_id"), text(thing, "support_id"));
    let (other, detail) = (text(change, "other_id"), text(change, "detail"));
    let other_said = object(&seen.objects, other).map_or_else(
        || other.to_owned(),
        |o| format!("{} {other}", text(o, "label")),
    );
    let _ = match text(change, "kind") {
        "moved" => {
            let from = text(change, "from_room_id");
            let _ = write!(said, " moved");
            if !from.is_empty() && from != text(thing, "room_id") {
                let _ = write!(said, " from the {}", room_name(seen, from));
            }
            match detail {
                "in_hand" => write!(said, ": a robot holds it"),
                "with_support" => write!(
                    said,
                    ": taken to stand {here}, moved with what it stands on and not seen there yet"
                ),
                _ => write!(said, ": it stands {here}"),
            }
        }
        "missing" => write!(said, " is missing: it stood {here}"),
        "replaced" => write!(said, " is gone from {here}: {other_said} stands there"),
        "new" if other.is_empty() => write!(said, " is new {here}"),
        "new" => write!(said, " is new {here}, maybe {other_said} moved there"),
        _ => {
            let why = match detail {
                "hidden" if other.is_empty() => "something hides its place".to_owned(),
                "hidden" => format!("{other_said} hides its place"),
                "not_recognised" => {
                    "something stands there that was not recognised as it".to_owned()
                }
                "unsure" => "one look saw past it, too little to call it gone".to_owned(),
                _ => "nobody looked".to_owned(),
            };
            write!(said, ", last seen {here}: {why}")
        }
    };
    said
}

#[async_trait]
impl Tool for Changes {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    async fn assess(&self, args: &Value) -> Option<Result<Assessment, ToolOutcome>> {
        let verdict = match Self::verdict(args)? {
            Ok(verdict) => verdict,
            Err(e) => return Some(Err(ToolOutcome::failed(e))),
        };
        let is = match verdict.same_as {
            Some(old) => format!("{old}, moved there"),
            None if verdict.right => verdict.kind.to_owned(),
            None => format!("not {}", verdict.kind),
        };
        Some(Ok(Assessment {
            risk: Risk::Annotate,
            resources: Vec::new(),
            reason: format!("tells the world model that {} is {is}", verdict.object),
            args: None,
        }))
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        match Self::verdict(&args) {
            None => self.report(&args).await,
            Some(Err(e)) => Err(e),
            Some(Ok(verdict)) => {
                let judged = self.records.world.judge(verdict).await;
                judged.map(|reply| {
                    let mut out = ToolOutcome::ok(json!({"taken": text(&reply, "message")}));
                    if let Some(id) = given(&reply, "new_id") {
                        out.data["the_other_is_now"] = json!(id);
                    }
                    out
                })
            }
        }
        .unwrap_or_else(ToolOutcome::failed)
    }
}

fn tell_spec(another: bool) -> ToolSpec {
    let mut properties = json!({
        "thing": {"type": "string", "description": "What: its id, or the operator's words for it."},
        "place": {"type": "string", "description": "The room it is in, by its id or name."},
        "on": {"type": "string", "description": "Instead of place, or with it: the id of the furniture it stands on."}
    });
    if another {
        properties["another"] = json!({"type": "boolean", "description": "True for one more than the map has, as in \"another mug\", \"a second mug\" or \"a new one\"."});
    }
    ToolSpec::new(
        "tell_place",
        "Passes on where the operator says a thing is, in the same turn as they say it: \"the mug is \
         in the kitchen\", \"I put my keys on the desk\", \"there is another mug in the office\". A \
         search for it starts there, and the next look settles it. Such a word asks for nothing \
         more, also of a thing the map does not have: no look, no mission, no edit of the map. Not \
         for what you think or saw yourself.",
        json!({"type": "object", "properties": properties, "required": ["thing"], "additionalProperties": false}),
        Risk::Observe,
    )
}

/// `tell_place`.
struct TellPlace {
    spec: ToolSpec,
    records: Arc<Records>,
}

impl TellPlace {
    async fn tell(&self, args: &Value) -> Result<ToolOutcome, String> {
        let thing = given(args, "thing").ok_or("`thing` is what the operator speaks of")?;
        let world = &self.records.world;
        let seen = world.now().await;
        let support = match given(args, "on") {
            Some(id) => {
                let on = object(&seen.objects, id)
                    .ok_or_else(|| format!("the map has no {id}: find the furniture first"))?;
                text(on, "id").to_owned()
            }
            None => String::new(),
        };
        let room = match given(args, "place") {
            Some(place) => one_room(place, &self.records, &seen)?,
            None if support.is_empty() => {
                return Err("say where: `place` is a room, `on` a piece of furniture".to_owned());
            }
            None => String::new(),
        };
        // The id they said or picked is their word for it, and so is what the map calls it, or what
        // the model gives with the id, as in "screwdriver O628".
        let known = thing
            .split_whitespace()
            .find_map(|word| object(&seen.objects, word));
        let id = known.map_or("", |o| text(o, "id"));
        let another = args["another"] == true;
        if another && known.is_some() {
            return Err(format!(
                "{id} is on the map: for another one, give the operator's words for it alone"
            ));
        }
        let rest = thing.split_whitespace().filter(|word| *word != id);
        let mut names = vec![id.to_owned(), rest.collect::<Vec<_>>().join(" ")];
        names.extend(known.map(|o| text(o, "label").to_owned()));
        if !self.records.operator_said(names).await? {
            let what = known.map_or_else(
                || thing.to_owned(),
                |o| format!("{} {id}", world_label(text(o, "label"))),
            );
            return Err(format!(
                "the operator has said nothing of {what}: give their own word for it as `thing`, or \
                 ask them which one they mean"
            ));
        }
        // Where it is must be their word too: a question about it, or a guess, is none.
        let rooms = seen.rooms["rooms"].as_array().into_iter().flatten();
        let mut there: Vec<[String; 2]> = rooms
            .filter(|r| !room.is_empty() && text(r, "id") == room)
            .map(|r| {
                [
                    room.clone(),
                    crate::room_label(r).unwrap_or_default().to_owned(),
                ]
            })
            .collect();
        if let Some(on) = object(&seen.objects, &support) {
            there.push([support.clone(), text(on, "label").to_owned()]);
        }
        for names in there {
            let place = names.join(" ");
            if !self.records.operator_said(names.into()).await? {
                return Err(format!(
                    "the operator has not said that it is at {place}: only their own word is passed on"
                ));
            }
        }
        let mut told = json!({
            "object_id": id,
            "words": if known.is_some() { "" } else { thing },
            "support_id": support,
            "room": room,
            "said_by": "operator",
        });
        if another {
            told["another"] = json!(true);
        }
        let reply = world.tell_place(told).await?;
        let mut out = ToolOutcome::ok(json!({"taken": text(&reply, "message")}));
        if let Some(id) = given(&reply, "object_id") {
            out.data["object_id"] = json!(id);
            // By its name the operator notices a thing taken for another.
            if let Some(o) = object(&seen.objects, id) {
                out.data["object"] = json!(world_label(text(o, "label")));
            }
        }
        Ok(out)
    }
}

#[async_trait]
impl Tool for TellPlace {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        self.tell(&args).await.unwrap_or_else(ToolOutcome::failed)
    }
}
