//! What a review call sends and what it must get back: the prompt from the profile's prompt files
//! and the checklist, the reply's JSON schema, and the checks a reply must pass before it counts.

use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::path::Path;

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use super::checklist::{Checklist, Item};
use super::rules::{Confidence, Status};
use super::{ReviewError, read};

/// What a model may say of an item.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Said {
    /// Present and sound.
    Ok,
    /// Defective or missing.
    Defect,
    /// Hidden, cut off, blurred, too dark or too small to judge.
    CannotSee,
    /// This kind of object has no such part.
    NotApplicable,
}

impl From<Said> for Status {
    fn from(said: Said) -> Self {
        match said {
            Said::Ok => Self::Ok,
            Said::Defect => Self::Defect,
            Said::CannotSee => Self::CannotSee,
            Said::NotApplicable => Self::NotApplicable,
        }
    }
}

/// What kind of defect, when there is one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum DefectKind {
    /// No defect.
    None,
    /// A part is missing.
    Missing,
    /// Bent or twisted.
    Bent,
    /// Cracked.
    Cracked,
    /// Broken off or snapped.
    Broken,
    /// Loose or not seated.
    Loose,
    /// Worn through.
    Worn,
    /// Corroded.
    Corroded,
    /// Paint, oil, grease or dirt.
    Contaminated,
    /// Something else, said in the observation.
    Other,
}

/// A box in 0 to 1000 units of an image: x0, y0, x1, y1.
pub type Box1000 = [u32; 4];

/// One line on one image sent.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ImageNote {
    /// The image's letter.
    pub image: String,
    /// Whether it shows the object well enough to judge anything.
    pub usable: bool,
    /// What it shows, in one line.
    pub shows: String,
}

/// Where in an image something is.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Region {
    /// The image's letter.
    pub image: String,
    /// The box.
    #[serde(rename = "box")]
    pub bbox: Box1000,
}

/// One item's answer.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ItemAnswer {
    /// The item's id.
    pub item: String,
    /// What the images show of it, before the verdict.
    pub observation: String,
    /// What it says.
    pub status: Said,
    /// The kind of defect; `none` unless the status is `defect`.
    pub defect_kind: DefectKind,
    /// How sure.
    pub confidence: Confidence,
    /// The letters of the images it is judged from.
    pub images: Vec<String>,
    /// Where the defect or the doubt is, if somewhere.
    pub region: Option<Region>,
}

/// A request to look closer.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LookCloser {
    /// The image's letter.
    pub image: String,
    /// The region.
    #[serde(rename = "box")]
    pub bbox: Box1000,
    /// Why, in a few words.
    pub why: String,
}

/// Writing the model could read on the object.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TextSeen {
    /// The image's letter.
    pub image: String,
    /// The writing, as it reads.
    pub text: String,
}

/// A model's reply to one review call.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Reply {
    /// One line per image sent.
    pub images: Vec<ImageNote>,
    /// One answer per item asked.
    pub items: Vec<ItemAnswer>,
    /// Regions to see closer before deciding; empty when none, or left out by a model that
    /// writes the shape from the prompt rather than a bound schema.
    #[serde(default)]
    pub look_closer: Vec<LookCloser>,
    /// The object's type id, `unknown`, or empty when not asked.
    pub kind: String,
    /// Writing on the object itself (labels, plates, stickers, tags), as it reads; empty when none.
    #[serde(default)]
    pub text: Vec<TextSeen>,
}

/// The reply's JSON schema, sent with every call where the provider enforces one.
#[must_use]
pub fn schema() -> schemars::Schema {
    let mut value = schemars::schema_for!(Reply).to_value();
    unconstrained(&mut value);
    schemars::Schema::try_from(value).unwrap_or_default()
}

/// Drops the numeric, length and format constraints from a schema: Anthropic refuses array
/// lengths other than 0 or 1 and numeric bounds, and [`validate`] checks them anyway.
fn unconstrained(schema: &mut serde_json::Value) {
    match schema {
        serde_json::Value::Object(map) => {
            for key in ["minItems", "maxItems", "minimum", "maximum", "format"] {
                map.remove(key);
            }
            for (key, child) in map.iter_mut() {
                // A map of property names to schemas: its keys are names, not constraints.
                match (key.as_str(), child) {
                    ("properties" | "$defs" | "definitions", serde_json::Value::Object(named)) => {
                        named.values_mut().for_each(unconstrained);
                    }
                    (_, child) => unconstrained(child),
                }
            }
        }
        serde_json::Value::Array(items) => items.iter_mut().for_each(unconstrained),
        _ => {}
    }
}

/// The reply's shape in words, after the profile's system prompt: a provider that does not
/// enforce the schema still gets the format.
const REPLY_SHAPE: &str = r#"

Reply with one JSON object and nothing else, in this shape:
{"images": [{"image": "A", "usable": true, "shows": "one line"}],
 "items": [{"item": "<check id>", "observation": "what the photos show of it",
            "status": "ok | defect | cannot_see | not_applicable",
            "defect_kind": "none | missing | bent | cracked | broken | loose | worn | corroded | contaminated | other",
            "confidence": "low | medium | high", "images": ["A"],
            "region": null or {"image": "A", "box": [x0, y0, x1, y1]}}],
 "look_closer": [] or [{"image": "A", "box": [x0, y0, x1, y1], "why": "a few words"}],
 "kind": "<type id>, unknown, or empty when not asked",
 "text": [] or [{"image": "A", "text": "the writing, as it reads"}]}
"images" has one entry per photo, "items" one per check. "text" copies any writing you can read
on the object itself (an inspection label, a type plate, a sticker, a tag), exactly as written;
leave out what you cannot read with certainty."#;

/// The profile's prompt files.
#[derive(Debug, Clone)]
pub struct Prompts {
    system: String,
    task: String,
}

impl Prompts {
    /// Reads `system.md` and `task.md` from a folder.
    ///
    /// # Errors
    ///
    /// [`ReviewError::Read`] when either is missing.
    pub fn load(dir: &Path) -> Result<Self, ReviewError> {
        Ok(Self {
            system: read(&dir.join("system.md"))?,
            task: read(&dir.join("task.md"))?,
        })
    }

    /// The system prompt for a call asking about `items` (rendered by [`items_text`]), with the
    /// reply's shape after it.
    #[must_use]
    pub fn preamble(&self, noun: &str, items: &str) -> String {
        self.system
            .replace("{noun}", noun)
            .replace("{items}", items)
            + REPLY_SHAPE
    }

    /// The text after the images.
    #[must_use]
    pub fn task(&self, noun: &str, object: &str, pass: &str, band: &str) -> String {
        self.task
            .replace("{noun}", noun)
            .replace("{object}", object)
            .replace("{pass}", pass)
            .replace("{band}", band)
    }
}

/// The checks a call asks, as the system prompt lists them.
#[must_use]
pub fn items_text(items: &[&Item]) -> String {
    let mut out = String::new();
    for item in items {
        let _ = write!(
            out,
            "- {}: {} ({})\n  Question: {}\n",
            item.id, item.en, item.de, item.question
        );
        if !item.defect_looks_like.is_empty() {
            let _ = writeln!(
                out,
                "  A defect looks like: {}.",
                item.defect_looks_like.join("; ")
            );
        }
        if !item.ok_looks_like.is_empty() {
            let _ = writeln!(
                out,
                "  Sound looks like: {}.",
                item.ok_looks_like.join("; ")
            );
        }
    }
    out
}

/// The type question, as the system prompt adds it for the overview and confirming calls.
#[must_use]
pub fn types_text(checklist: &Checklist) -> String {
    let mut out = String::from(
        "- kind: which type it is. Put one of these ids in `kind`, or \
         \"unknown\" when the photos do not show which:\n",
    );
    for t in &checklist.types {
        let _ = writeln!(out, "  {}: {}", t.id, t.description);
    }
    out
}

/// The reply in a model's text: the JSON object, with any code fence or text round it dropped, and
/// without an answer to `kind` among its checks.
///
/// # Errors
///
/// The parser's message when there is no reply object.
pub fn parse(text: &str) -> Result<Reply, String> {
    let start = text.find('{').ok_or("the answer holds no JSON object")?;
    let end = text.rfind('}').ok_or("the answer holds no JSON object")?;
    let mut reply: Reply = serde_json::from_str(text.get(start..=end).unwrap_or_default())
        .map_err(|e| e.to_string())?;
    // The type question is listed like a check (types_text), and a model at times answers it among
    // the checks as well as in `kind`, which holds the answer.
    reply.items.retain(|a| a.item != "kind");
    Ok(reply)
}

/// Checks a reply against what was asked: every item once, no other, letters that were sent,
/// boxes inside 0 to 1000, a defect kind only on a defect, and a known type when one was asked.
///
/// # Errors
///
/// What is wrong, in words a retry can be given.
pub fn validate(
    reply: &Reply,
    items: &[&str],
    letters: &[String],
    kinds: Option<&[&str]>,
) -> Result<(), String> {
    let asked: BTreeSet<&str> = items.iter().copied().collect();
    let mut seen = BTreeSet::new();
    let known = |l: &str| letters.iter().any(|s| s == l);
    let in_range = |b: &Box1000| b.iter().all(|v| *v <= 1000) && b[0] < b[2] && b[1] < b[3];
    for a in &reply.items {
        if !asked.contains(a.item.as_str()) {
            return Err(format!("`{}` was not asked", a.item));
        }
        if !seen.insert(a.item.as_str()) {
            return Err(format!("`{}` is answered twice", a.item));
        }
        if let Some(bad) = a.images.iter().find(|l| !known(l)) {
            return Err(format!(
                "`{}` cites image {bad}, which was not sent",
                a.item
            ));
        }
        if let Some(r) = &a.region
            && (!known(&r.image) || !in_range(&r.bbox))
        {
            return Err(format!("`{}` has a region outside the images sent", a.item));
        }
        if (a.status == Said::Defect) == (a.defect_kind == DefectKind::None) {
            return Err(format!(
                "`{}`: defect_kind must be none exactly when the status is not defect",
                a.item
            ));
        }
        if !described(a) {
            return Err(format!("`{}`: say what the photos show of it", a.item));
        }
    }
    if let Some(missing) = asked.iter().find(|i| !seen.contains(*i)) {
        return Err(format!("`{missing}` is not answered"));
    }
    if reply
        .look_closer
        .iter()
        .any(|l| !known(&l.image) || !in_range(&l.bbox))
    {
        return Err("a look_closer box is outside the images sent or 0 to 1000".to_owned());
    }
    if let Some(kinds) = kinds
        && reply.kind != "unknown"
        && !kinds.contains(&reply.kind.as_str())
    {
        return Err(format!(
            "`kind` must be one of {kinds:?} or unknown, not `{}`",
            reply.kind
        ));
    }
    Ok(())
}

/// Whether an answer says what the photos show before its status: an ok takes a few words (an
/// "ok" over "x" is no observation); "cannot see" needs none, and a defect claim, however short,
/// is never thrown away for its wording.
fn described(a: &ItemAnswer) -> bool {
    a.status != Said::Ok || a.observation.split_whitespace().count() >= 3
}

/// The usable part of a reply that failed [`validate`]: its defect and cannot-see answers to items
/// asked, once each, citing only images sent and consistent in themselves; regions and closer
/// looks inside the images; an unknown type for one not listed. A reply that failed is not
/// trusted to say a part is sound or absent, so its oks and not-applicables go: items left out
/// count as unanswered, and keeping the rest can only add evidence, never a pass. None when no
/// answer is left.
#[must_use]
pub fn salvage(
    mut reply: Reply,
    items: &[&str],
    letters: &[String],
    kinds: Option<&[&str]>,
) -> Option<Reply> {
    let known = |l: &str| letters.iter().any(|s| s == l);
    let in_range = |b: &Box1000| b.iter().all(|v| *v <= 1000) && b[0] < b[2] && b[1] < b[3];
    // A defect claim is kept even without its kind, and wins over another answer to its item.
    for a in &mut reply.items {
        if a.status == Said::Defect && a.defect_kind == DefectKind::None {
            a.defect_kind = DefectKind::Other;
        }
    }
    reply.items.sort_by_key(|a| a.status != Said::Defect);
    let mut seen = BTreeSet::new();
    reply.items.retain(|a| {
        matches!(a.status, Said::Defect | Said::CannotSee)
            && items.contains(&a.item.as_str())
            && described(a)
            && a.images.iter().all(|l| known(l))
            && (a.status == Said::Defect) != (a.defect_kind == DefectKind::None)
            && seen.insert(a.item.clone())
    });
    for a in &mut reply.items {
        if a.region
            .as_ref()
            .is_some_and(|r| !known(&r.image) || !in_range(&r.bbox))
        {
            a.region = None;
        }
    }
    reply
        .look_closer
        .retain(|l| known(&l.image) && in_range(&l.bbox));
    reply
        .text
        .retain(|t| known(&t.image) && !t.text.trim().is_empty());
    if kinds.is_some_and(|k| reply.kind != "unknown" && !k.contains(&reply.kind.as_str())) {
        "unknown".clone_into(&mut reply.kind);
    }
    (!reply.items.is_empty()).then_some(reply)
}

#[cfg(test)]
mod tests {
    use super::super::checklist::tests::small;
    use super::*;

    const GOOD: &str = r#"Here you are:
```json
{"images": [{"image": "A", "usable": true, "shows": "the front, feet"}],
 "items": [{"item": "feet", "observation": "four caps fitted", "status": "ok", "defect_kind": "none",
            "confidence": "high", "images": ["A"], "region": null}],
 "look_closer": [], "kind": "step"}
```"#;

    #[test]
    fn a_fenced_reply_parses_and_passes_its_checks() {
        let reply = parse(GOOD).unwrap();
        let letters = vec!["A".to_owned()];
        validate(&reply, &["feet"], &letters, Some(&["step", "lean"])).unwrap();
        assert!(
            validate(&reply, &["feet", "spreaders"], &letters, None)
                .unwrap_err()
                .contains("`spreaders` is not answered")
        );
        assert!(
            validate(&reply, &["feet"], &[], None)
                .unwrap_err()
                .contains("image A")
        );
        assert!(validate(&reply, &["feet"], &letters, Some(&["lean"])).is_err());
    }

    #[test]
    fn a_type_answered_among_the_checks_too_is_dropped_from_them() {
        let echoed = GOOD.replace(
            r#""region": null}],"#,
            r#""region": null}, {"item": "kind", "observation": "a stepladder", "status": "ok",
               "defect_kind": "none", "confidence": "high", "images": ["A"], "region": null}],"#,
        );
        let reply = parse(&echoed).unwrap();
        assert_eq!(reply.items.len(), 1);
        assert_eq!(reply.kind, "step");
        validate(&reply, &["feet"], &["A".to_owned()], Some(&["step"])).unwrap();
    }

    #[test]
    fn a_reply_without_regions_to_look_closer_at_parses() {
        let reply = parse(&GOOD.replace(r#""look_closer": [], "#, "")).unwrap();
        assert!(reply.look_closer.is_empty());
        assert_eq!(reply.items.len(), 1);
    }

    #[test]
    fn a_failed_reply_keeps_only_its_sound_answers() {
        let mut reply = parse(GOOD).unwrap();
        let letters = vec!["A".to_owned()];
        // A failed reply's ok is not trusted: the feet are unseen, not sound.
        reply.items[0].status = Said::CannotSee;
        let mut extra = reply.items[0].clone();
        "x".clone_into(&mut extra.item);
        let mut twice = reply.items[0].clone();
        "twice".clone_into(&mut twice.observation);
        reply.items.extend([extra, twice]);
        reply.look_closer.push(LookCloser {
            image: "B".to_owned(),
            bbox: [0, 0, 10, 10],
            why: "not sent".to_owned(),
        });
        "ladder".clone_into(&mut reply.kind);
        assert!(validate(&reply, &["feet", "rungs"], &letters, Some(&["step"])).is_err());
        let kept = salvage(reply.clone(), &["feet", "rungs"], &letters, Some(&["step"])).unwrap();
        assert_eq!(kept.items.len(), 1, "the extra and the second answer go");
        assert_eq!(kept.items[0].observation, "four caps fitted");
        assert!(kept.look_closer.is_empty());
        assert_eq!(kept.kind, "unknown");
        assert!(
            salvage(reply, &["rungs"], &letters, None).is_none(),
            "nothing asked is left"
        );
        let mut bare = parse(GOOD).unwrap();
        "x".clone_into(&mut bare.items[0].observation);
        assert!(
            validate(&bare, &["feet"], &letters, None)
                .unwrap_err()
                .contains("say what")
        );
        assert!(salvage(bare, &["feet"], &letters, None).is_none());
        let only_ok = parse(GOOD).unwrap();
        assert!(
            salvage(only_ok, &["feet"], &letters, None).is_none(),
            "an ok alone is not salvaged"
        );
    }

    #[test]
    fn a_defect_claim_survives_salvage_short_kindless_or_answered_twice() {
        let letters = vec!["A".to_owned()];
        let mut reply = parse(GOOD).unwrap();
        let mut defect = reply.items[0].clone();
        defect.status = Said::Defect;
        defect.defect_kind = DefectKind::None;
        "no cap".clone_into(&mut defect.observation);
        reply.items.push(defect);
        assert!(validate(&reply, &["feet"], &letters, None).is_err());
        // The ok comes first and the short defect without a kind second: the defect is kept.
        let kept = salvage(reply, &["feet"], &letters, None).unwrap();
        assert_eq!(kept.items.len(), 1);
        assert_eq!(kept.items[0].status, Said::Defect);
        assert_eq!(kept.items[0].defect_kind, DefectKind::Other);
    }

    #[test]
    fn a_defect_needs_its_kind_and_boxes_stay_in_range() {
        let mut reply = parse(GOOD).unwrap();
        reply.items[0].status = Said::Defect;
        let letters = vec!["A".to_owned()];
        assert!(validate(&reply, &["feet"], &letters, None).is_err());
        reply.items[0].defect_kind = DefectKind::Missing;
        validate(&reply, &["feet"], &letters, None).unwrap();
        reply.look_closer.push(LookCloser {
            image: "A".to_owned(),
            bbox: [10, 10, 2000, 50],
            why: "dark".to_owned(),
        });
        assert!(validate(&reply, &["feet"], &letters, None).is_err());
        assert!(parse("no json here").is_err());
    }

    #[test]
    fn the_prompt_lists_items_and_types_and_the_schema_names_the_fields() {
        let c = small();
        let items: Vec<&Item> = c.items.iter().filter(|i| i.asked()).collect();
        let text = items_text(&items);
        assert!(
            text.contains("- feet: Feet present (Füße da)")
                && text.contains("Question: Are the feet there?")
        );
        assert!(types_text(&c).contains("step: an A-frame"));
        let schema = serde_json::to_string(&schema()).unwrap();
        for field in ["look_closer", "defect_kind", "cannot_see", "observation"] {
            assert!(schema.contains(field), "{field}");
            assert!(!schema.contains("minItems") && !schema.contains("\"minimum\""));
        }
    }
}
