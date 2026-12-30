//! `recall`: what happened before now, by time, place and thing, from every record the robot
//! keeps, in one order: what was said and seen (the journal), the missions it ran (the ledger),
//! where things were (the world model), what went wrong (the incidents) and what the operator had
//! kept (the notes). How things stand now is told apart from it, so what held once never passes
//! for what holds.

use std::borrow::Cow;
use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::sync::Arc;

use async_trait::async_trait;
use serde_json::{Value, json};

use super::Records;
use super::clock::{self, Period};
use super::journal::{Entry, Stand, Who, stand_at};
use super::notes::Note;
use crate::incident::Incident;
use crate::mission::check::{
    Observed, content_words, describe_seen, event_doubts, event_says_where, event_verb,
    find_object, object,
};
use crate::mission::history::step_text;
use crate::mission::ledger::MissionRecord;
use crate::places::same_words;
use crate::tools::{Risk, Tool, ToolOutcome, ToolSpec, from_world};
use crate::vision::{Instance, Keyframe, SnapshotStore, millis};
use crate::{given, text};

/// What the operator said within this time may be what is being answered, s.
const TURN_S: f64 = 600.0;
/// The most lines one answer has: the newest.
const MOST_LINES: usize = 24;
/// The most of the world model's events read for one.
const MOST_EVENTS: u32 = 300;
/// The most things whose state now is told.
const MOST_NOW: usize = 4;
/// The most pictures that come with one.
const MOST_PICTURES: usize = 3;
/// The most rooms the robot was in that one names.
const MOST_ROOMS: usize = 8;
/// A picture this far from a moment still shows it, ms.
const SHOWS_WITHIN_MS: u64 = 20_000;
/// How far back a question with no time, place or thing goes, s.
const LATELY_S: f64 = 24.0 * 3600.0;

/// One thing that happened.
#[derive(Debug, Clone, PartialEq)]
struct Moment {
    /// Unix seconds.
    at_s: f64,
    /// The room's id where the record says it itself; else it was where the robot stood.
    room: Option<String>,
    /// What happened, as the model reads it.
    line: String,
    /// The objects it is about, by id.
    things: Vec<String>,
    /// Words it is found by beside the line: a mission's request.
    also: String,
    /// The agent's own words, which are worth less than what they were drawn from.
    own: bool,
}

/// What is asked about.
struct Question<'a> {
    /// What it is about, as `content_words` gives it; none for everything.
    words: Vec<String>,
    /// The objects those name, by id.
    things: BTreeSet<String>,
    period: Period,
    /// The rooms that hold the place asked about, by id; `None` for everywhere.
    rooms: Option<BTreeSet<String>>,
    seen: &'a Observed,
}

impl Question<'_> {
    /// Whether `words` or the things it is `about` have to do with the question: half of what it
    /// says or more, so "the red mug" finds "a red cup" and not every red thing of four words.
    fn is_about(&self, said: &str, about: &[String]) -> bool {
        if self.words.is_empty() || about.iter().any(|id| self.things.contains(id)) {
            return true;
        }
        let said = content_words(said);
        let found = self.words.iter().filter(|w| said.contains(w)).count();
        found * 2 >= self.words.len()
    }

    /// Whether something happened where it is asked about.
    fn is_there(&self, moment: &Moment, stands: &[Stand]) -> bool {
        self.rooms.as_ref().is_none_or(|rooms| {
            moment.room.as_ref().map_or_else(
                || stand_at(stands, moment.at_s).is_some_and(|s| rooms.contains(&s.room)),
                |room| rooms.contains(room),
            )
        })
    }
}

/// The rooms `place` names: by id, name or kind, or the one that holds a named place.
pub(super) fn rooms_of(
    place: &str,
    records: &Records,
    seen: &Observed,
) -> Result<BTreeSet<String>, String> {
    let rooms: &[Value] = seen.rooms["rooms"].as_array().map_or(&[], Vec::as_slice);
    let mut found: BTreeSet<String> = rooms
        .iter()
        .filter(|r| {
            text(r, "id").eq_ignore_ascii_case(place)
                || [text(r, "name"), text(r, "type")]
                    .iter()
                    .any(|n| !n.is_empty() && same_words(n, place))
        })
        .map(|r| text(r, "id").to_owned())
        .collect();
    let places = records.places.all();
    if found.is_empty()
        && let Some(named) = crate::places::find(&places, place)
    {
        let (x, y) = (named.pose.x, named.pose.y);
        found.extend(
            rooms
                .iter()
                .filter(|r| crate::builtins::holds(&r["outline"], x, y))
                .map(|r| text(r, "id").to_owned()),
        );
    }
    if found.is_empty() {
        let known: Vec<&str> = rooms.iter().filter_map(crate::room_label).collect();
        return Err(format!(
            "no room is called \"{place}\"; the rooms are {}",
            if known.is_empty() {
                "not known: the world model says none".to_owned()
            } else {
                known.join(", ")
            }
        ));
    }
    Ok(found)
}

/// What a room is called now, or its id.
pub(super) fn room_name<'a>(seen: &'a Observed, id: &'a str) -> &'a str {
    seen.rooms["rooms"]
        .as_array()
        .into_iter()
        .flatten()
        .find(|r| r["id"] == id)
        .and_then(crate::room_label)
        .unwrap_or(id)
}

/// The id of the room that holds a point of the map.
fn room_holding<'a>(seen: &'a Observed, point: &Value) -> Option<&'a str> {
    let (x, y) = (point["x"].as_f64()?, point["y"].as_f64()?);
    seen.rooms["rooms"]
        .as_array()?
        .iter()
        .find(|r| crate::builtins::holds(&r["outline"], x, y))
        .map(|r| text(r, "id"))
}

fn spoken(entry: &Entry) -> Moment {
    let line = match &entry.who {
        Who::Operator => format!("the operator said: \"{}\"", entry.text),
        Who::Agent => format!("you answered: \"{}\"", entry.text),
        Who::Camera(name) => format!("through the {name} camera: {}", from_world(&entry.text)),
    };
    Moment {
        at_s: entry.at_s,
        room: None,
        line,
        things: Vec::new(),
        also: String::new(),
        own: entry.who == Who::Agent,
    }
}

fn ran(m: &MissionRecord) -> Moment {
    let steps: Vec<String> = m
        .steps
        .iter()
        .map(|s| step_text(&s.skill, &s.args))
        .collect();
    let mut line = format!("mission \"{}\": {}", m.intent, m.outcome);
    if !m.failed_step.is_empty() {
        let _ = write!(line, " at {}: {}", m.failed_step, m.reason);
    }
    if !steps.is_empty() {
        let _ = write!(line, " [{}]", steps.join(", "));
    }
    let things = m
        .steps
        .iter()
        .filter_map(|s| s.args.as_object())
        .flat_map(|args| args.values().filter_map(Value::as_str))
        .map(str::to_owned)
        .collect();
    Moment {
        at_s: m.started,
        room: None,
        line,
        things,
        also: m.request.clone(),
        own: false,
    }
}

fn went_wrong(i: &Incident) -> Moment {
    Moment {
        at_s: i.opened_s,
        room: None,
        line: format!("incident {}: {}", i.id, i.headline()),
        things: Vec::new(),
        also: String::new(),
        own: false,
    }
}

fn noted(note: &Note, now_s: f64) -> Moment {
    let mut line = format!("the operator had you remember: \"{}\"", note.said(now_s));
    if let Some((at, by)) = note.replaced {
        let _ = write!(
            line,
            " (no more: note {by} took its place {})",
            clock::said(at, now_s)
        );
    } else if !note.holds(now_s) {
        line.push_str(" (no more: it ran out)");
    }
    Moment {
        at_s: note.at,
        room: None,
        line,
        things: Vec::new(),
        also: String::new(),
        own: false,
    }
}

/// An `ObjectEvent` of the world model. What stood somewhere it is not any more says so.
fn happened(event: &Value, at_s: f64, seen: &Observed) -> Moment {
    let (id, room) = (text(event, "id"), text(event, "room_id"));
    let mut line = format!("{} {id} {}", text(event, "label"), event_verb(event));
    let from = &event["from_position"];
    let left = room_holding(seen, from).filter(|r| *r != room);
    if let Some(left) = left.filter(|_| matches!(text(event, "kind"), "moved" | "rode_along")) {
        let _ = write!(line, " from the {}", room_name(seen, left));
    }
    line.push_str(&event_doubts(event));
    let now = object(&seen.objects, id);
    let stands = now.map(|o| text(o, "room_id")).unwrap_or_default();
    if event_says_where(event) && !room.is_empty() && stands != room {
        line.push_str(match now {
            Some(_) if !stands.is_empty() => " (not there any more)",
            _ => " (gone since)",
        });
    }
    Moment {
        at_s,
        room: (!room.is_empty()).then(|| room.to_owned()),
        line,
        things: vec![id.to_owned()],
        also: String::new(),
        own: false,
    }
}

/// The lines of an answer: each moment with its time and place, oldest first, at most
/// [`MOST_LINES`]; and how many they leave out, the agent's own words first, then the oldest.
fn told(moments: &[Moment], stands: &[Stand], seen: &Observed, now_s: f64) -> (Vec<String>, usize) {
    let left_out = moments.len().saturating_sub(MOST_LINES);
    let own = moments.iter().filter(|m| m.own).count().min(left_out);
    let (mut skip_own, mut skip_old) = (own, left_out - own);
    let lines = moments
        .iter()
        .filter(|m| {
            let skip = if m.own { &mut skip_own } else { &mut skip_old };
            let leave = *skip > 0;
            *skip = skip.saturating_sub(1);
            !leave
        })
        .map(|m| {
            let place = place_of(m, stands, seen);
            let when = clock::said(m.at_s, now_s);
            if place.is_empty() {
                format!("{when}: {}", m.line)
            } else {
                format!("{when}, {place}: {}", m.line)
            }
        })
        .collect();
    (lines, left_out)
}

/// Where a moment happened: the room its record names, or the one the robot stood in.
fn place_of(moment: &Moment, stands: &[Stand], seen: &Observed) -> String {
    if let Some(room) = &moment.room {
        return room_name(seen, room).to_owned();
    }
    stand_at(stands, moment.at_s).map_or_else(String::new, |s| {
        // What the room is called now, as the rest of the answer says it; else what it was.
        match room_name(seen, &s.room) {
            name if name == s.room => s.name.clone(),
            name => name.to_owned(),
        }
    })
}

/// The rooms the robot was in, in turn, each from when to when: the newest [`MOST_ROOMS`].
fn rooms_in_turn(stands: &[Stand], question: &Question<'_>, now_s: f64) -> Vec<String> {
    let mut turns: Vec<(&Stand, f64)> = Vec::new();
    for stand in stands {
        match turns.last_mut() {
            Some((first, until_s)) if first.room == stand.room => *until_s = stand.until_s,
            _ => turns.push((stand, stand.until_s)),
        }
    }
    // Filtered after merging: two visits stay apart when another room lies between them.
    turns.retain(|(s, _)| question.rooms.as_ref().is_none_or(|r| r.contains(&s.room)));
    let left_out = turns.len().saturating_sub(MOST_ROOMS);
    turns[left_out..]
        .iter()
        .map(|(stand, until_s)| {
            let name = match room_name(question.seen, &stand.room) {
                "" => "outside every room",
                name if name == stand.room && !stand.name.is_empty() => &stand.name,
                name => name,
            };
            format!(
                "{name}, {} to {}",
                clock::said(stand.since_s, now_s),
                clock::said(until_s.min(now_s), now_s)
            )
        })
        .collect()
}

/// Which kept frames show the `moments`: for each, newest first, the nearest frame, no two the
/// same. With `spread`, for a time or a place asked about, others from it make up the number.
fn frames_for(moments: &[Moment], frames: &[Keyframe], spread: bool, most: usize) -> Vec<Keyframe> {
    let mut picked: Vec<Keyframe> = Vec::new();
    for m in moments.iter().rev() {
        let at = millis(m.at_s);
        let nearest = frames
            .iter()
            .min_by_key(|k| k.at_ms.abs_diff(at))
            .filter(|k| k.at_ms.abs_diff(at) <= SHOWS_WITHIN_MS);
        if let Some(k) = nearest.filter(|k| !picked.contains(k)) {
            picked.push(k.clone());
        }
        if picked.len() == most {
            break;
        }
    }
    let missing = most - picked.len();
    if spread && missing > 0 && !frames.is_empty() {
        let step = frames.len().div_ceil(missing);
        let others = frames.iter().skip(step / 2).step_by(step);
        let new: Vec<Keyframe> = others.filter(|k| !picked.contains(k)).cloned().collect();
        picked.extend(new.into_iter().take(missing));
    }
    picked.sort_by_key(|k| k.at_ms);
    picked
}

/// The `recall` tool.
pub(crate) struct Recall {
    spec: ToolSpec,
    records: Arc<Records>,
    snapshots: Arc<SnapshotStore>,
}

impl Recall {
    /// Over the robot's `records`; the pictures an answer shows go to `snapshots`.
    #[must_use]
    pub(crate) fn new(records: Arc<Records>, snapshots: Arc<SnapshotStore>) -> Self {
        let mut spec = ToolSpec::new(
            "recall",
            "What happened before now, from the robot's memory: what was said, the missions it \
             ran, where things were and when they moved, what a camera saw, what went wrong. Give \
             what the operator asks by: `query` (words, or a thing's name or id), `when` in their \
             words, `place` (a room). `then` lists it oldest first, each with its time and place: \
             that is the past, and a later line replaces an earlier one about the same. `now` is \
             how the things asked about stand now, and `you_were` the rooms the robot was in. \
             Pictures from then come with it; to ask more of one, `look` with its snapshot. With \
             neither words, time nor place it is the last day.",
            json!({"type": "object", "properties": {
                "query": {"type": "string", "description": "What it is about, such as \"red mug\", \"O12\" or \"plumber\". Leave it out for everything."},
                "when": {"type": "string", "description": "Such as \"yesterday afternoon\", \"last 3 h\", \"monday\", \"today 14:00 to 16:00\". Leave it out for any time."},
                "place": {"type": "string", "description": "A room, by its id or name. Leave it out for everywhere."},
                "pictures": {"type": "boolean", "description": "false for none."}
            }, "additionalProperties": false}),
            Risk::Observe,
        );
        spec.timeout = std::time::Duration::from_secs(40);
        Self {
            spec,
            records,
            snapshots,
        }
    }

    async fn answer(&self, args: &Value) -> Result<ToolOutcome, String> {
        let now_s = crate::now_s();
        let (query, when, place) = (
            given(args, "query"),
            given(args, "when"),
            given(args, "place"),
        );
        let period = match when {
            Some(when) => clock::period(when, now_s)?,
            None if query.is_none() && place.is_none() => Period {
                from_s: now_s - LATELY_S,
                to_s: now_s,
            },
            None => Period::ALWAYS,
        };
        let seen = self.records.world.now().await;
        let rooms = place
            .map(|p| rooms_of(p, &self.records, &seen))
            .transpose()?;
        let mut question = Question {
            words: query.map(content_words).unwrap_or_default(),
            things: BTreeSet::new(),
            period,
            rooms,
            seen: &seen,
        };
        let events = self.world_events(query, &mut question).await;
        let unheard = events.is_none() && self.records.world.has(|w| w.history.as_ref());
        let events = events.unwrap_or_default();
        let stands = self
            .records
            .read(move |kept| kept.journal.stands(period))
            .await?;
        let mut moments = self.own_moments(&question, now_s).await?;
        moments.extend(events);
        moments.retain(|m| question.is_there(m, &stands));
        moments.sort_by(|a, b| a.at_s.total_cmp(&b.at_s));
        let (then, left_out) = told(&moments, &stands, &seen, now_s);
        let now: Vec<String> = question
            .things
            .iter()
            .filter_map(|id| object(&seen.objects, id))
            .take(MOST_NOW)
            .map(|o| describe_seen(o, &seen))
            .collect();
        let mut out = ToolOutcome::ok(json!({
            "then": then,
            "time_now": clock::written(now_s),
        }));
        if !now.is_empty() {
            out.data["now"] = json!(now);
        }
        if left_out > 0 {
            out.data["left_out"] = json!(left_out);
        }
        if unheard {
            out.data["not_asked"] =
                json!("the world model did not answer: when things moved is missing here");
        }
        // Asked by the time alone, where the robot was is part of the answer.
        if when.is_some() && query.is_none() {
            out.data["you_were"] = json!(rooms_in_turn(&stands, &question, now_s));
        }
        if args["pictures"].as_bool() != Some(false) {
            self.show(&mut out, &question, &moments, &stands).await;
        }
        if then.is_empty() && out.images.is_empty() {
            let since = self.records.read(super::Kept::since).await?;
            out.message = match since {
                Some(s) => format!(
                    "nothing kept matches; the memory goes back to {}",
                    clock::said(s, now_s)
                ),
                None => "nothing has been kept yet".to_owned(),
            };
            if let Some(query) = query
                && self.records.world.has(|w| w.search_views.as_ref())
            {
                let _ = write!(
                    out.message,
                    "; a picture the robot kept may still show it: ask `search_views` for \"{query}\""
                );
            }
        }
        Ok(out)
    }

    /// What the world model saw happen to the things asked about, or to anything in the place or
    /// time; the things `query` names go into the question. Of something asked about by time,
    /// where it was before then too.
    /// None when the world model did not answer.
    async fn world_events(
        &self,
        query: Option<&str>,
        question: &mut Question<'_>,
    ) -> Option<Vec<Moment>> {
        let world = &self.records.world;
        if let Some(found) = query.and_then(|q| find_object(question.seen, &[q], Some(q))) {
            question.things.insert(text(found, "id").to_owned());
        }
        let since = if query.is_some() {
            0.0
        } else {
            world.robot_s(question.period.from_s).max(0.0)
        };
        let events = world
            .events(query.unwrap_or_default(), since, MOST_EVENTS)
            .await
            .inspect_err(|e| tracing::info!(error = %e, "no object history"))
            .ok()?;
        if query.is_some() {
            let ids = events.iter().map(|e| text(e, "id").to_owned());
            question.things.extend(ids);
        }
        let mut before: Vec<Moment> = Vec::new();
        let mut within: Vec<Moment> = Vec::new();
        for event in &events {
            let at_s = world.unix_s(&event["stamp"]);
            let moment = happened(event, at_s, question.seen);
            if question.period.holds(at_s) {
                within.push(moment);
            } else if at_s < question.period.from_s && query.is_some() {
                before.retain(|m| m.things != moment.things);
                before.push(moment);
            }
        }
        before.append(&mut within);
        Some(before)
    }

    /// What NervROS keeps itself of the question's time and thing.
    async fn own_moments(
        &self,
        question: &Question<'_>,
        now_s: f64,
    ) -> Result<Vec<Moment>, String> {
        let period = question.period;
        let (entries, missions, asked_s) = self
            .records
            .read(move |kept| {
                Ok((
                    kept.journal.entries(period)?,
                    kept.ledger.since(period.from_s)?,
                    kept.journal.last_spoken()?,
                ))
            })
            .await?;
        // What is asked now is no memory of it.
        let asked_s = asked_s.filter(|asked_s| now_s - asked_s < TURN_S);
        let before = |e: &&Entry| asked_s.is_none_or(|asked_s| e.at_s < asked_s);
        let mut all: Vec<Moment> = entries.iter().filter(before).map(spoken).collect();
        all.extend(missions.iter().map(ran));
        all.extend(self.records.incidents.list().iter().map(went_wrong));
        let notes = self.records.kept.notebook.all();
        all.extend(notes.iter().map(|n| noted(n, now_s)));
        all.retain(|m| {
            let said = format!("{} {}", m.line, m.also);
            period.holds(m.at_s) && question.is_about(&said, &m.things)
        });
        Ok(all)
    }

    /// Adds pictures to an answer: of the thing asked about, the world model's best from the
    /// time; else, or beside them, the frames the cameras kept nearest to what happened. With
    /// neither, as when asked about a place long ago, the world model's of what was there last.
    async fn show(
        &self,
        out: &mut ToolOutcome,
        question: &Question<'_>,
        moments: &[Moment],
        stands: &[Stand],
    ) {
        let now_s = crate::now_s();
        let mut shown: Vec<Value> = Vec::new();
        for id in question.things.iter().take(MOST_PICTURES) {
            shown.extend(self.show_thing(id, question, out).await);
        }
        let left = MOST_PICTURES - shown.len();
        if let Some(keyframes) = self.records.keyframes.clone().filter(|_| left > 0) {
            let period = question.period;
            let kept = crate::contain::blocking(move || {
                keyframes.between(None, millis(period.from_s), millis(period.to_s.min(1e12)))
            })
            .await
            .unwrap_or_default();
            let there: Vec<Keyframe> = kept
                .into_iter()
                .filter(|k| {
                    question.rooms.as_ref().is_none_or(|rooms| {
                        stand_at(stands, seconds(k.at_ms)).is_some_and(|s| rooms.contains(&s.room))
                    })
                })
                .collect();
            let spread = question.rooms.is_some() || period.from_s > 0.0;
            for frame in frames_for(moments, &there, spread, left) {
                let at_s = seconds(frame.at_ms);
                let Ok(jpeg) = tokio::fs::read(&frame.path).await else {
                    continue;
                };
                let Ok(snapshot) = self.snapshots.keep(jpeg, at_s, Vec::new()).await else {
                    continue;
                };
                let place = stand_at(stands, at_s)
                    .map(|s| s.name.clone())
                    .unwrap_or_default();
                shown.push(json!({"snapshot": snapshot.id, "camera": frame.camera,
                                  "taken": clock::said(at_s, now_s), "in": place}));
                out.images.push(snapshot.image.clone());
            }
        }
        if shown.is_empty() && question.things.is_empty() {
            let mut last: Vec<&String> = Vec::new();
            for id in moments.iter().rev().flat_map(|m| &m.things) {
                if last.len() < MOST_PICTURES && !last.contains(&id) {
                    last.push(id);
                }
            }
            for id in last {
                shown.extend(self.show_thing(id, question, out).await);
            }
        }
        if !shown.is_empty() {
            out.data["pictures"] = json!(shown);
        }
    }

    /// Adds the world model's best picture of object `id` from the question's time to an answer;
    /// what to say of it, none when it kept none.
    async fn show_thing(
        &self,
        id: &str,
        question: &Question<'_>,
        out: &mut ToolOutcome,
    ) -> Option<Value> {
        let view = self.records.world.view_of(id, question.period).await.ok()?;
        let label = object(&question.seen.objects, id).map_or("", |o| text(o, "label"));
        let what = format!("{label} {id}").trim().to_owned();
        let marks: Vec<Instance> = view
            .roi
            .map(|bbox| Instance {
                label: what.clone(),
                score: 1.0,
                bbox,
                mask: None,
            })
            .into_iter()
            .collect();
        let (jpeg, at_s) = (view.jpeg, view.at_s);
        let snapshot = self.snapshots.keep(jpeg, at_s, marks).await.ok()?;
        out.images.push(snapshot.image.clone());
        Some(
            json!({"snapshot": snapshot.id, "shows": what, "camera": view.camera,
                   "taken": clock::said(at_s, crate::now_s())}),
        )
    }
}

#[expect(clippy::cast_precision_loss, reason = "milliseconds since 1970")]
pub(super) fn seconds(at_ms: u64) -> f64 {
    at_ms as f64 / 1000.0
}

#[async_trait]
impl Tool for Recall {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        self.answer(&args).await.unwrap_or_else(ToolOutcome::failed)
    }
}
