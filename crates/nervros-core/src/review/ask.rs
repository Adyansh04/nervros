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

/// A model's reply to one review call.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Reply {
    /// One line per image sent.
    pub images: Vec<ImageNote>,
    /// One answer per item asked.
    pub items: Vec<ItemAnswer>,
    /// Regions to see closer before deciding; empty when none.
    pub look_closer: Vec<LookCloser>,
    /// The object's type id, `unknown`, or empty when not asked.
    pub kind: String,
}

/// The reply's JSON schema, sent with every call where the provider enforces one.
#[must_use]
pub fn schema() -> schemars::Schema {
    schemars::schema_for!(Reply)
}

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

    /// The system prompt for a call asking about `items` (rendered by [`items_text`]).
    #[must_use]
    pub fn preamble(&self, noun: &str, items: &str) -> String {
        self.system
            .replace("{noun}", noun)
            .replace("{items}", items)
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

/// The reply in a model's text: the JSON object, with any code fence or text round it dropped.
///
/// # Errors
///
/// The parser's message when there is no reply object.
pub fn parse(text: &str) -> Result<Reply, String> {
    let start = text.find('{').ok_or("the answer holds no JSON object")?;
    let end = text.rfind('}').ok_or("the answer holds no JSON object")?;
    serde_json::from_str(text.get(start..=end).unwrap_or_default()).map_err(|e| e.to_string())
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

#[cfg(test)]
mod tests {
    use super::super::checklist::tests::small;
    use super::*;

    const GOOD: &str = r#"Here you are:
```json
{"images": [{"image": "A", "usable": true, "shows": "the front, feet"}],
 "items": [{"item": "feet", "observation": "four caps", "status": "ok", "defect_kind": "none",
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
        }
    }
}
