//! The verdict rules: one pure function from the models' answers, the image index's flags, the
//! label codes, the register and the operator's decisions to a verdict, its criteria, its reasons
//! and the conditions a pass still lacks. No clock, file or model inside: the caller passes the
//! date. The models never decide; a single answer never passes anything.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use super::checklist::{Band, Checklist, Item};
use super::index::{Code, Side};
use super::register::{Register, code_key};

/// The rules file.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RulesConfig {
    /// Independent defect answers that make a criterion DEFECT, one of them medium or high.
    pub min_defect_votes: usize,
    /// Independent screening answers (image sets) that must say ok.
    pub min_ok_answers: usize,
    /// The share of a criterion's answers that must say defect for it to be DEFECT even when the
    /// votes and confidence are met; below it the criterion is uncertain (`NEEDS_REVIEW` at most),
    /// never ok. 0 turns it off.
    #[serde(default)]
    pub min_defect_share: f64,
    /// Checklist items a matched library model without that part makes not applicable.
    #[serde(default)]
    pub model_part_items: Vec<String>,
    /// The worst fit error of a matched model, m, that still counts as a good fit for
    /// `model_part_items`; none leaves the model-based rule off.
    #[serde(default)]
    pub model_fit_max_error_m: Option<f64>,
    /// The confidence an ok needs.
    pub ok_confidence: Confidence,
    /// Whether every pass needs the confirming model's ok.
    pub confirm_required: bool,
    /// Types whose fourth side may stay unseen (a leaning ladder's back).
    #[serde(default)]
    pub leaning_types: Vec<String>,
    /// Index flags that fail the object.
    #[serde(default)]
    pub fail_flags: Vec<String>,
    /// Index flags that keep it from passing.
    #[serde(default)]
    pub review_flags: Vec<String>,
    /// Index flags that are only reported and change nothing. A flag in none of the three lists
    /// keeps the object from passing, as a new flag may carry a doubt these rules do not know.
    #[serde(default)]
    pub info_flags: Vec<String>,
    /// Whether the operator's ok may clear what keeps an object from passing.
    pub operator_may_pass: bool,
    /// Zoom turns a call may take.
    pub max_zoom_turns: u32,
    /// Zoom turns an object may take.
    pub max_zoom_per_object: u32,
    /// Model calls an object may take.
    pub max_calls_per_object: u32,
    /// Dollars an object may cost.
    pub max_usd_per_object: f64,
    /// Seconds a call may take.
    pub call_timeout_s: u64,
    /// Seconds an object's review may take.
    pub object_timeout_s: u64,
    /// Frames left out of the review.
    #[serde(default)]
    pub skip_frames: Vec<SkipFrame>,
    /// Whether a defect only the confirming model saw is looked at again by it, on each image set
    /// alone, each look a vote of its own.
    #[serde(default)]
    pub recheck_lone_defects: bool,
    /// How a decision model's probabilities count; none leaves a decision model out.
    #[serde(default)]
    pub decide: Option<DecideRule>,
    /// What the label's code and date do to the verdict.
    #[serde(default)]
    pub label: LabelRole,
}

/// What an object's label does to its verdict.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum LabelRole {
    /// An expired label fails the object; an unread or undated one keeps it from passing.
    #[default]
    Decides,
    /// Its code and date are reported and decide nothing.
    Informs,
}

/// How a decision model's P(defect) becomes an answer: a defect vote at or above `defect_p`, an
/// ok at or below `ok_p`, nothing between. Its oks never count toward a pass (they are not
/// screening answers); its defect votes count like any other.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DecideRule {
    /// P(defect) from which an answer says defect.
    pub defect_p: f64,
    /// P(defect) up to which an answer says ok.
    pub ok_p: f64,
}

/// A kind of frame the review leaves out.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SkipFrame {
    /// The camera.
    pub camera: String,
    /// The posture.
    pub posture: String,
}

/// What an answer says of an item.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    /// The part is there and sound.
    Ok,
    /// The part is defective or missing.
    Defect,
    /// The images do not show it well enough.
    CannotSee,
    /// This kind of object has no such part.
    NotApplicable,
    /// No usable answer came (failed, invalid, cut off by a limit).
    NoAnswer,
}

/// How sure an answer is.
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    Deserialize,
    Serialize,
    schemars::JsonSchema,
)]
#[serde(rename_all = "snake_case")]
pub enum Confidence {
    /// Low.
    Low,
    /// Medium.
    Medium,
    /// High.
    High,
}

/// Which pass of the review an answer comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Pass {
    /// Type, parts, anything grossly wrong.
    Overview,
    /// Every item of a band.
    Screening,
    /// A closer look at a region.
    Zoom,
    /// The second model, before a pass.
    Confirm,
    /// The second model again, on one image set, after it alone saw a defect.
    Recheck,
    /// A decision model's probabilities, item by item.
    Decide,
}

/// Which disjoint image set an answer saw.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Deserialize, Serialize)]
pub enum ImageSet {
    /// The first set.
    A,
    /// The second set, sharing no frame with A.
    B,
    /// Both sets (the confirming pass).
    All,
}

/// One answer about one item.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct Finding {
    /// The item's id.
    pub item: String,
    /// What it says.
    pub status: Status,
    /// How sure.
    pub confidence: Confidence,
    /// The pass.
    pub pass: Pass,
    /// The image set.
    pub set: ImageSet,
    /// The model that answered.
    pub model: String,
    /// The sides of the frames it saw.
    pub sides: BTreeSet<Side>,
    /// The evidence ids it cites.
    #[serde(default)]
    pub evidence: Vec<String>,
    /// What it saw, in its words.
    #[serde(default)]
    pub observation: String,
    /// The height band the call asked about; none for a call over the whole object.
    #[serde(default)]
    pub band: Option<Band>,
}

/// A model's answer to "what type is it".
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
pub struct TypeAnswer {
    /// The pass (overview or confirm).
    pub pass: Pass,
    /// The image set.
    pub set: ImageSet,
    /// The type id, or `unknown`.
    pub kind: String,
}

/// What an operator decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DecisionKind {
    /// The condition holds (an item is sound, the label is in date).
    Ok,
    /// It does not: a defect.
    Defect,
    /// Withdraws the earlier decision on the same key.
    Retract,
}

/// One operator decision, as the review queue appends it.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
pub struct Decision {
    /// The unmet condition's key (an item id, `label_in_date`, ...).
    pub key: String,
    /// The decision.
    pub decision: DecisionKind,
    /// Who decided.
    pub by: String,
    /// When, as the queue wrote it.
    pub at: String,
    /// What they noted.
    #[serde(default)]
    pub note: String,
}

/// A criterion's state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Deserialize, Serialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum State {
    /// It holds.
    Ok,
    /// It does not.
    Defect,
    /// Not settled.
    Uncertain,
    /// The object's type has no such part.
    NotApplicable,
    /// The robot does not inspect it.
    NotInspected,
}

/// An object's verdict.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Deserialize, Serialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum Verdict {
    /// Every condition holds.
    Pass,
    /// A defect, a failing flag or an expired label.
    Fail,
    /// Anything else.
    NeedsReview,
}

/// One criterion's result.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct Criterion {
    /// The item id, or `label_present` / `label_in_date`.
    pub item: String,
    /// Its state.
    pub state: State,
    /// Agreeing answers over answers given, 0 to 1.
    pub confidence: f64,
    /// The evidence ids the answers cite.
    pub evidence: Vec<String>,
    /// The models that answered.
    pub models: Vec<String>,
    /// Why, in one line.
    pub reason: String,
    /// The operator whose decision settled it, if one did.
    #[serde(default)]
    pub decided_by: Option<String>,
}

/// A condition of a pass that does not hold.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
pub struct Unmet {
    /// Its key: an item id, `label_present`, `label_in_date`, `type`, `complete` or `flag:<word>`.
    pub key: String,
    /// What is missing, in a sentence.
    pub sentence: String,
}

/// The rules' result for one object.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct Outcome {
    /// The robot's verdict.
    pub verdict: Verdict,
    /// With the operator's decisions.
    #[serde(rename = "final")]
    pub final_verdict: Verdict,
    /// Who turned `verdict` into `final_verdict`, when the operator did.
    pub decided_by: Option<String>,
    /// The type both overview answers named.
    pub agreed_type: Option<String>,
    /// One per checklist item, in its order.
    pub criteria: Vec<Criterion>,
    /// Whether a label code was read.
    pub label_present: Criterion,
    /// Whether the label is in date.
    pub label_in_date: Criterion,
    /// Why it fails, when it does.
    pub reasons: Vec<String>,
    /// What a pass still lacks (empty for a pass, and the defects come first for a fail).
    pub unmet: Vec<Unmet>,
}

/// Everything the rules read.
#[derive(Debug, Clone, Copy)]
pub struct Inputs<'a> {
    /// The checklist.
    pub checklist: &'a Checklist,
    /// The rules.
    pub rules: &'a RulesConfig,
    /// The image index's flags.
    pub flags: &'a [String],
    /// The index's type hint; empty when it has none.
    pub type_hint: &'a str,
    /// The models' type answers.
    pub types: &'a [TypeAnswer],
    /// The models' item answers.
    pub findings: &'a [Finding],
    /// The label codes the index lists.
    pub codes: &'a [Code],
    /// The parts (checklist item ids) of the library model matched with a good fit; none when no
    /// model was matched well, and the type-based rule alone applies.
    pub model_parts: Option<&'a BTreeSet<String>>,
    /// The register, if the site gave one.
    pub register: Option<&'a Register>,
    /// The operator's decisions, oldest first.
    pub decisions: &'a [Decision],
    /// Today, `YYYY-MM-DD`.
    pub today: &'a str,
    /// Whether the review ran to its end (no limit cut it short).
    pub complete: bool,
}

/// Applies the rules.
#[must_use]
pub fn evaluate(i: &Inputs) -> Outcome {
    let agreed_type = agreed_type(i);
    let confirmed_type = agreed_type.as_deref().is_some_and(|t| type_confirmed(i, t));
    // A leaning type's fourth side is against its support; only when the second model agrees.
    let max_sides = if confirmed_type
        && agreed_type
            .as_deref()
            .is_some_and(|t| i.rules.leaning_types.iter().any(|l| l == t))
    {
        3
    } else {
        4
    };
    let criteria: Vec<Criterion> = i
        .checklist
        .items
        .iter()
        .map(|item| criterion(i, item, agreed_type.as_deref(), max_sides))
        .collect();
    let (label_present, label_in_date) = label(i);

    let mut reasons: Vec<String> = i
        .flags
        .iter()
        .filter(|f| i.rules.fail_flags.contains(f))
        .cloned()
        .collect();
    for c in criteria.iter().filter(|c| c.state == State::Defect) {
        let en = i
            .checklist
            .item(&c.item)
            .map_or(c.item.as_str(), |it| it.en.as_str());
        reasons.push(format!("{en}: {}", c.reason));
    }
    if label_in_date.state == State::Defect && i.rules.label == LabelRole::Decides {
        reasons.push(label_in_date.reason.clone());
    }

    let mut unmet: Vec<Unmet> = flag_doubts(i).collect();
    if !confirmed_type {
        unmet.push(Unmet {
            key: "type".to_owned(),
            sentence: match &agreed_type {
                Some(t) => format!("The second model did not confirm the type ({t})."),
                None => "The models did not agree on the type.".to_owned(),
            },
        });
    }
    for c in &criteria {
        let Some(item) = i.checklist.item(&c.item) else {
            continue;
        };
        let claimed = i
            .findings
            .iter()
            .any(|f| f.item == c.item && f.status == Status::Defect);
        if matches!(c.state, State::Uncertain) && (item.mandatory || claimed) {
            unmet.push(Unmet {
                key: c.item.clone(),
                sentence: format!("{}: {}", item.en, c.reason),
            });
        }
    }
    for c in [&label_present, &label_in_date] {
        if c.state == State::Uncertain && i.rules.label == LabelRole::Decides {
            unmet.push(Unmet {
                key: c.item.clone(),
                sentence: c.reason.clone(),
            });
        }
    }
    if !i.complete {
        unmet.push(Unmet {
            key: "complete".to_owned(),
            sentence: "The review did not finish (a limit or a failure cut it short).".to_owned(),
        });
    }

    let verdict = if !reasons.is_empty() {
        Verdict::Fail
    } else if unmet.is_empty() {
        Verdict::Pass
    } else {
        Verdict::NeedsReview
    };
    let mut outcome = Outcome {
        verdict,
        final_verdict: verdict,
        decided_by: None,
        agreed_type,
        criteria,
        label_present,
        label_in_date,
        reasons,
        unmet,
    };
    apply_decisions(i, &mut outcome);
    outcome
}

/// The type both overview answers (one per image set) name, when the index's hint does not
/// contradict it.
fn agreed_type(i: &Inputs) -> Option<String> {
    let named = |set| {
        i.types
            .iter()
            .find(|a| a.pass == Pass::Overview && a.set == set)
            .map(|a| a.kind.as_str())
    };
    match (named(ImageSet::A), named(ImageSet::B)) {
        (Some(a), Some(b))
            if a == b
                && a != "unknown"
                && i.checklist.types.iter().any(|t| t.id == a)
                && (i.type_hint.is_empty() || i.type_hint == a) =>
        {
            Some(a.to_owned())
        }
        _ => None,
    }
}

/// Whether the second model confirms the agreed type: every confirming answer must name it, as
/// one that disagrees is a doubt.
fn type_confirmed(i: &Inputs, agreed: &str) -> bool {
    let confirms: Vec<&TypeAnswer> = i.types.iter().filter(|a| a.pass == Pass::Confirm).collect();
    !i.rules.confirm_required || (!confirms.is_empty() && confirms.iter().all(|a| a.kind == agreed))
}

/// Why oks without a defect claim, a missing or a weak answer still do not make an item sound;
/// none when they do. Each band the item lives in is judged on its own: an ok in one band says
/// nothing of another, and a band no photo showed is not seen.
fn ok_shortfall(
    i: &Inputs,
    item: &Item,
    answers: &[&Finding],
    oks: &[&&Finding],
    max_sides: usize,
) -> Option<String> {
    let sets_in = |band: Band| -> BTreeSet<ImageSet> {
        oks.iter()
            .filter(|f| matches!(f.pass, Pass::Screening | Pass::Zoom) && f.band == Some(band))
            .map(|f| f.set)
            .collect()
    };
    let short = item
        .bands
        .iter()
        .copied()
        .map(|b| (b, sets_in(b).len()))
        .find(|(_, n)| *n < i.rules.min_ok_answers);
    let unconfirmed = item.bands.iter().copied().find(|&b| {
        !oks.iter()
            .any(|f| f.pass == Pass::Confirm && f.band == Some(b))
    });
    // Sides count only from looks at the parts, not from a decision model's batch, and per band:
    // the front of the top says nothing of the back of the bottom.
    let sides_in = |band: Band| -> BTreeSet<Side> {
        oks.iter()
            .filter(|f| {
                matches!(f.pass, Pass::Screening | Pass::Zoom | Pass::Confirm)
                    && f.band == Some(band)
            })
            .flat_map(|f| f.sides.iter().copied())
            .collect()
    };
    let needed = usize::from(item.sides_required).min(max_sides);
    let few_sides = item
        .bands
        .iter()
        .copied()
        .map(|b| (b, sides_in(b).len()))
        .find(|(_, n)| *n < needed);
    let cannot_see = answers.iter().any(|f| f.status == Status::CannotSee);
    // A closer look or the second model not seeing a band is a doubt the oks do not answer.
    let unseen = item.bands.iter().copied().find(|&b| {
        answers.iter().any(|f| {
            f.status == Status::CannotSee
                && matches!(f.pass, Pass::Zoom | Pass::Confirm)
                && f.band == Some(b)
        })
    });
    if let Some(band) = unseen {
        Some(format!(
            "a closer look could not see its {} part",
            band.name()
        ))
    } else if let Some((band, n)) = short {
        Some(if cannot_see {
            format!(
                "its {} part could not be seen in every image set",
                band.name()
            )
        } else {
            format!(
                "its {} part was seen ok in {n} of {} image sets",
                band.name(),
                i.rules.min_ok_answers
            )
        })
    } else if let Some(band) = unconfirmed.filter(|_| i.rules.confirm_required) {
        Some(format!(
            "the second model did not confirm its {} part",
            band.name()
        ))
    } else if let Some((band, n)) = few_sides {
        Some(format!(
            "its {} part was seen from {n} of {needed} sides",
            band.name()
        ))
    } else {
        None
    }
}

/// One item's criterion.
fn criterion(i: &Inputs, item: &Item, kind: Option<&str>, max_sides: usize) -> Criterion {
    let answers: Vec<&Finding> = i.findings.iter().filter(|f| f.item == item.id).collect();
    let mut evidence: Vec<String> = answers.iter().flat_map(|f| f.evidence.clone()).collect();
    evidence.sort();
    evidence.dedup();
    let mut models: Vec<String> = answers.iter().map(|f| f.model.clone()).collect();
    models.sort();
    models.dedup();
    let total = answers.len().max(1);
    #[expect(clippy::cast_precision_loss, reason = "answer counts are small")]
    let share = |n: usize| n as f64 / total as f64;
    let make = |state, confidence, reason: String| Criterion {
        item: item.id.clone(),
        state,
        confidence,
        evidence: evidence.clone(),
        models: models.clone(),
        reason,
        decided_by: None,
    };
    if !item.asked() {
        return make(
            State::NotInspected,
            0.0,
            "not inspected by the robot".to_owned(),
        );
    }

    let defects: Vec<&&Finding> = answers
        .iter()
        .filter(|f| f.status == Status::Defect)
        .collect();
    let votes: BTreeSet<(Pass, ImageSet)> = defects.iter().map(|f| (f.pass, f.set)).collect();
    let sure = defects.iter().any(|f| f.confidence >= Confidence::Medium);
    if votes.len() >= i.rules.min_defect_votes
        && sure
        && share(defects.len()) >= i.rules.min_defect_share
    {
        let said = defects
            .iter()
            .find(|f| !f.observation.is_empty())
            .map_or_else(|| "defect".to_owned(), |f| f.observation.clone());
        return make(State::Defect, share(defects.len()), said);
    }
    // A part the matched model lacks is not there to inspect, but only when no defect was voted:
    // a vote for a missing part is a finding the model's part list cannot overrule.
    if defects.is_empty()
        && i.model_parts.is_some_and(|parts| !parts.contains(&item.id))
        && i.rules.model_part_items.contains(&item.id)
    {
        return make(
            State::NotApplicable,
            1.0,
            "the matched model has no such part".to_owned(),
        );
    }
    if kind.is_some() && !item.applies(kind) && defects.is_empty() {
        return make(
            State::NotApplicable,
            1.0,
            "this type has no such part".to_owned(),
        );
    }

    let oks: Vec<&&Finding> = answers.iter().filter(|f| f.status == Status::Ok).collect();
    let reason = if answers.is_empty() {
        "no answer".to_owned()
    } else if !defects.is_empty() {
        format!(
            "{} of {} answer(s) saw a defect the others did not confirm",
            defects.len(),
            answers.len()
        )
    } else if answers.iter().any(|f| f.status == Status::NoAnswer) {
        "a model gave no usable answer".to_owned()
    } else if answers.iter().any(|f| f.status == Status::NotApplicable) {
        "a model called the part not applicable, though this object has it".to_owned()
    } else if let Some(weak) = oks.iter().find(|f| f.confidence < i.rules.ok_confidence) {
        format!("{} was only {:?} sure", weak.model, weak.confidence).to_lowercase()
    } else if let Some(short) = ok_shortfall(i, item, &answers, &oks, max_sides) {
        short
    } else {
        return make(State::Ok, share(oks.len()), "seen sound".to_owned());
    };
    make(State::Uncertain, share(oks.len()), reason)
}

/// The flags that keep an object from passing: the configured review flags and any the rules
/// do not know, which may carry a doubt they cannot judge.
fn flag_doubts<'a>(i: &'a Inputs) -> impl Iterator<Item = Unmet> + 'a {
    i.flags
        .iter()
        .filter(|f| !i.rules.fail_flags.contains(f) && !i.rules.info_flags.contains(f))
        .map(|f| Unmet {
            key: format!("flag:{f}"),
            sentence: if i.rules.review_flags.contains(f) {
                format!("Flagged \"{}\" when it was mapped.", f.replace('_', " "))
            } else {
                format!("Unknown flag \"{f}\" when it was mapped; the rules cannot judge it.")
            },
        })
}

/// Whether the review ran to its end: no asked item was left without a usable answer. Live and
/// re-evaluated verdicts both take it from the findings, so an operator's decision weighs the same
/// in both.
#[must_use]
pub fn is_complete(findings: &[Finding]) -> bool {
    !findings.iter().any(|f| f.status == Status::NoAnswer)
}

/// The label's two criteria from the codes read and the register.
fn label(i: &Inputs) -> (Criterion, Criterion) {
    let readable: Vec<&Code> = i.codes.iter().filter(|c| c.readable).collect();
    let keys: BTreeSet<String> = readable
        .iter()
        .map(|c| code_key(&c.kind, c.id, &c.payload))
        .collect();
    let mut frames: Vec<String> = readable.iter().map(|c| c.frame.clone()).collect();
    frames.sort();
    frames.dedup();
    let make = |item: &str, state, reason: String| Criterion {
        item: item.to_owned(),
        state,
        confidence: if state == State::Ok { 1.0 } else { 0.0 },
        evidence: frames.clone(),
        models: Vec::new(),
        reason,
        decided_by: None,
    };
    let present = |state, reason| make("label_present", state, reason);
    let in_date = |state, reason| make("label_in_date", state, reason);
    match keys.len() {
        0 => (
            present(State::Uncertain, "No label code was read.".to_owned()),
            in_date(
                State::Uncertain,
                "No label code was read, so no date is known.".to_owned(),
            ),
        ),
        1 => {
            let key = keys.iter().next().map_or("", String::as_str);
            let entry = i.register.and_then(|r| r.lookup(key));
            let due = entry.and_then(|e| e.next_inspection.as_deref());
            let date = match due {
                Some(next) if next > i.today => in_date(State::Ok, format!("Valid until {next}.")),
                Some(next) => in_date(State::Defect, format!("Inspection expired on {next}.")),
                None => in_date(State::Uncertain, format!("No date is known for {key}.")),
            };
            (present(State::Ok, format!("Read {key}.")), date)
        }
        _ => {
            let all = keys.iter().cloned().collect::<Vec<_>>().join(", ");
            (
                present(
                    State::Uncertain,
                    format!("Two different codes were read: {all}."),
                ),
                in_date(
                    State::Uncertain,
                    format!("Two different codes were read: {all}."),
                ),
            )
        }
    }
}

/// The decision that stands for each key: the newest, unless a retract withdrew it.
pub(crate) fn standing(decisions: &[Decision]) -> BTreeMap<&str, &Decision> {
    let mut latest: BTreeMap<&str, &Decision> = BTreeMap::new();
    for d in decisions {
        if d.decision == DecisionKind::Retract {
            latest.remove(d.key.as_str());
        } else {
            latest.insert(d.key.as_str(), d);
        }
    }
    latest
}

fn apply_decisions(i: &Inputs, outcome: &mut Outcome) {
    let latest = standing(i.decisions);
    let defects: Vec<&Decision> = latest
        .values()
        .copied()
        .filter(|d| d.decision == DecisionKind::Defect)
        .collect();
    if let Some(first) = defects.first() {
        outcome.final_verdict = Verdict::Fail;
        outcome.decided_by = Some(first.by.clone());
        // Why it fails, first: the operator's findings, not the robot's doubts beside them.
        for (n, d) in defects.iter().enumerate() {
            let note = if d.note.is_empty() {
                String::new()
            } else {
                format!(" ({})", d.note)
            };
            outcome
                .reasons
                .insert(n, format!("{}: defect, decided by {}{note}", d.key, d.by));
            if let Some(c) = outcome.criteria.iter_mut().find(|c| c.item == d.key) {
                c.state = State::Defect;
                c.reason = format!("defect, decided by {}", d.by);
                c.decided_by = Some(d.by.clone());
            }
        }
        return;
    }
    if outcome.verdict != Verdict::NeedsReview || !i.rules.operator_may_pass {
        return;
    }
    // An unfinished review and an unsettled type are not the operator's to clear.
    let cleared = outcome.unmet.iter().all(|u| {
        u.key != "complete"
            && u.key != "type"
            && latest
                .get(u.key.as_str())
                .is_some_and(|d| d.decision == DecisionKind::Ok)
    });
    if !cleared {
        return;
    }
    outcome.final_verdict = Verdict::Pass;
    let mut by: Vec<&str> = outcome
        .unmet
        .iter()
        .filter_map(|u| latest.get(u.key.as_str()).map(|d| d.by.as_str()))
        .collect();
    by.sort_unstable();
    by.dedup();
    outcome.decided_by = Some(by.join(", "));
    for c in outcome
        .criteria
        .iter_mut()
        .chain([&mut outcome.label_present, &mut outcome.label_in_date])
    {
        if let Some(d) = latest.get(c.item.as_str()) {
            c.decided_by = Some(d.by.clone());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::checklist::tests::small;
    use super::super::register::Entry;
    use super::*;

    fn rules() -> RulesConfig {
        toml::from_str(
            r#"
            min_defect_votes = 2
            min_ok_answers = 2
            ok_confidence = "high"
            confirm_required = true
            leaning_types = ["lean"]
            fail_flags = ["lying"]
            review_flags = ["possibly_two"]
            operator_may_pass = true
            max_zoom_turns = 3
            max_zoom_per_object = 8
            max_calls_per_object = 20
            max_usd_per_object = 0.5
            call_timeout_s = 60
            object_timeout_s = 300
            "#,
        )
        .unwrap()
    }

    fn all_sides() -> BTreeSet<Side> {
        [Side::Front, Side::Left, Side::Back, Side::Right].into()
    }

    fn answer(item: &str, status: Status, pass: Pass, set: ImageSet) -> Finding {
        let band = small().item(item).and_then(|it| it.bands.first().copied());
        Finding {
            band,
            item: item.to_owned(),
            status,
            confidence: Confidence::High,
            pass,
            set,
            model: format!("{pass:?}-{set:?}").to_lowercase(),
            sides: all_sides(),
            evidence: vec![format!("L1-{set:?}")],
            observation: String::new(),
        }
    }

    /// Sound answers for both asked items from both sets and the confirming model.
    fn sound() -> Vec<Finding> {
        let mut f = Vec::new();
        for item in ["feet", "spreaders"] {
            f.push(answer(item, Status::Ok, Pass::Screening, ImageSet::A));
            f.push(answer(item, Status::Ok, Pass::Screening, ImageSet::B));
            f.push(answer(item, Status::Ok, Pass::Confirm, ImageSet::All));
        }
        f
    }

    fn types(kind: &str) -> Vec<TypeAnswer> {
        [
            (Pass::Overview, ImageSet::A),
            (Pass::Overview, ImageSet::B),
            (Pass::Confirm, ImageSet::All),
        ]
        .into_iter()
        .map(|(pass, set)| TypeAnswer {
            pass,
            set,
            kind: kind.to_owned(),
        })
        .collect()
    }

    fn tag() -> Vec<Code> {
        vec![Code {
            kind: "apriltag".to_owned(),
            id: 17,
            payload: String::new(),
            readable: true,
            frame: "L1-004".to_owned(),
            corners_px: None,
            position_map: None,
        }]
    }

    fn register(next: &str) -> Register {
        Register {
            entries: vec![Entry {
                code: "apriltag:17".to_owned(),
                id: "LTR-17".to_owned(),
                kind: "step".to_owned(),
                last_inspection: None,
                next_inspection: Some(next.to_owned()),
                model: None,
            }],
        }
    }

    struct Case {
        findings: Vec<Finding>,
        types: Vec<TypeAnswer>,
        flags: Vec<String>,
        codes: Vec<Code>,
        register: Option<Register>,
        decisions: Vec<Decision>,
        complete: bool,
        model_parts: Option<BTreeSet<String>>,
        rules: RulesConfig,
    }

    impl Case {
        fn sound() -> Self {
            Self {
                findings: sound(),
                types: types("step"),
                flags: Vec::new(),
                codes: tag(),
                register: Some(register("2027-05-02")),
                decisions: Vec::new(),
                complete: true,
                model_parts: None,
                rules: rules(),
            }
        }

        fn run(&self) -> Outcome {
            self.run_with(&small())
        }

        fn run_with(&self, checklist: &Checklist) -> Outcome {
            evaluate(&Inputs {
                checklist,
                rules: &self.rules,
                flags: &self.flags,
                type_hint: "",
                types: &self.types,
                findings: &self.findings,
                codes: &self.codes,
                model_parts: self.model_parts.as_ref(),
                register: self.register.as_ref(),
                decisions: &self.decisions,
                today: "2026-11-18",
                complete: self.complete,
            })
        }
    }

    fn state(o: &Outcome, item: &str) -> State {
        o.criteria.iter().find(|c| c.item == item).unwrap().state
    }

    fn keys(o: &Outcome) -> Vec<&str> {
        o.unmet.iter().map(|u| u.key.as_str()).collect()
    }

    fn decide(key: &str, decision: DecisionKind) -> Decision {
        Decision {
            key: key.to_owned(),
            decision,
            by: "Ana".to_owned(),
            at: "14:02".to_owned(),
            note: String::new(),
        }
    }

    #[test]
    fn a_sound_object_with_a_dated_label_passes() {
        let o = Case::sound().run();
        assert_eq!(o.verdict, Verdict::Pass);
        assert_eq!(o.final_verdict, Verdict::Pass);
        assert_eq!(state(&o, "feet"), State::Ok);
        assert_eq!(state(&o, "edges"), State::NotInspected);
        assert_eq!(o.agreed_type.as_deref(), Some("step"));
        assert!(o.unmet.is_empty() && o.reasons.is_empty());
    }

    #[test]
    fn one_image_set_or_no_confirmation_is_not_enough() {
        let mut case = Case::sound();
        case.findings
            .retain(|f| !(f.item == "feet" && f.set == ImageSet::B));
        let o = case.run();
        assert_eq!(state(&o, "feet"), State::Uncertain);
        assert_eq!(o.verdict, Verdict::NeedsReview);
        assert_eq!(keys(&o), ["feet"]);

        let mut case = Case::sound();
        case.findings
            .retain(|f| !(f.item == "feet" && f.pass == Pass::Confirm));
        let o = case.run();
        assert!(o.unmet[0].sentence.contains("second model"));
        assert_eq!(o.verdict, Verdict::NeedsReview);
    }

    #[test]
    fn two_independent_defect_answers_fail_one_alone_does_not_pass() {
        let mut case = Case::sound();
        for f in case
            .findings
            .iter_mut()
            .filter(|f| f.item == "feet" && f.pass == Pass::Screening)
        {
            f.status = Status::Defect;
            f.observation = "the right front foot has no cap".to_owned();
        }
        let o = case.run();
        assert_eq!(state(&o, "feet"), State::Defect);
        assert_eq!(o.verdict, Verdict::Fail);
        assert!(o.reasons[0].contains("no cap"));

        let mut case = Case::sound();
        case.findings[0].status = Status::Defect;
        let o = case.run();
        assert_eq!(state(&o, "feet"), State::Uncertain);
        assert_eq!(o.verdict, Verdict::NeedsReview);

        // A claim and its own zoom are two answers; two low-confidence claims are not enough.
        let mut case = Case::sound();
        case.findings[0].status = Status::Defect;
        let mut zoom = answer("feet", Status::Defect, Pass::Zoom, ImageSet::A);
        zoom.confidence = Confidence::Medium;
        case.findings.push(zoom);
        assert_eq!(state(&case.run(), "feet"), State::Defect);
        for f in case
            .findings
            .iter_mut()
            .filter(|f| f.status == Status::Defect)
        {
            f.confidence = Confidence::Low;
        }
        assert_eq!(state(&case.run(), "feet"), State::Uncertain);
    }

    #[test]
    fn a_weak_defect_share_is_not_a_fail_and_never_a_pass() {
        // 2 defects among 6 answers (0.33), as a Layher's feet were: below the share it is open.
        let mut case = Case::sound();
        case.rules.min_defect_share = 0.5;
        case.findings
            .push(answer("feet", Status::Defect, Pass::Screening, ImageSet::A));
        case.findings
            .push(answer("feet", Status::Defect, Pass::Zoom, ImageSet::A));
        case.findings
            .push(answer("feet", Status::Ok, Pass::Zoom, ImageSet::B));
        case.findings
            .push(answer("feet", Status::Ok, Pass::Recheck, ImageSet::B));
        let o = case.run();
        assert_eq!(state(&o, "feet"), State::Uncertain);
        assert_eq!(o.verdict, Verdict::NeedsReview);
        assert!(keys(&o).contains(&"feet"));
        // The same answers with the share off fail, as before.
        case.rules.min_defect_share = 0.0;
        assert_eq!(case.run().verdict, Verdict::Fail);
        // A clear defect (3 of 4) stays a fail.
        let mut case = Case::sound();
        case.rules.min_defect_share = 0.5;
        case.findings.retain(|f| f.item != "feet");
        for (p, s) in [
            (Pass::Screening, ImageSet::A),
            (Pass::Screening, ImageSet::B),
            (Pass::Zoom, ImageSet::A),
        ] {
            case.findings.push(answer("feet", Status::Defect, p, s));
        }
        case.findings
            .push(answer("feet", Status::Ok, Pass::Confirm, ImageSet::All));
        assert_eq!(case.run().verdict, Verdict::Fail);
    }

    #[test]
    fn a_matched_model_without_the_part_makes_its_item_not_applicable() {
        let mut case = Case::sound();
        case.rules.model_part_items = vec!["spreaders".to_owned()];
        case.findings.retain(|f| f.item != "spreaders");
        case.model_parts = Some(["feet".to_owned()].into());
        let o = case.run();
        assert_eq!(state(&o, "spreaders"), State::NotApplicable);
        assert_eq!(o.verdict, Verdict::Pass);
        // Without a good match the type-based rule alone applies: a step ladder has spreaders.
        case.model_parts = None;
        assert_eq!(state(&case.run(), "spreaders"), State::Uncertain);
        // A model having the part, or an item not listed, changes nothing.
        case.model_parts = Some(["feet".to_owned(), "spreaders".to_owned()].into());
        assert_eq!(state(&case.run(), "spreaders"), State::Uncertain);
        case.model_parts = Some(BTreeSet::new());
        case.rules.model_part_items.clear();
        assert_eq!(state(&case.run(), "spreaders"), State::Uncertain);
        // A defect vote on a part the model lacks still counts: a model's part list never
        // overrules what the photos showed.
        case.rules.model_part_items = vec!["spreaders".to_owned()];
        case.findings.push(answer(
            "spreaders",
            Status::Defect,
            Pass::Screening,
            ImageSet::A,
        ));
        case.findings
            .push(answer("spreaders", Status::Defect, Pass::Zoom, ImageSet::A));
        let o = case.run();
        assert_eq!(state(&o, "spreaders"), State::Defect);
        assert_eq!(o.verdict, Verdict::Fail);
    }

    #[test]
    fn not_applicable_on_an_applicable_item_is_a_doubt() {
        let mut case = Case::sound();
        case.findings.push(answer(
            "spreaders",
            Status::NotApplicable,
            Pass::Zoom,
            ImageSet::A,
        ));
        let o = case.run();
        assert_eq!(state(&o, "spreaders"), State::Uncertain);
        assert_eq!(o.verdict, Verdict::NeedsReview);
    }

    #[test]
    fn sides_count_and_a_confirmed_leaning_type_may_miss_one() {
        let three: BTreeSet<Side> = [Side::Front, Side::Left, Side::Right].into();
        let mut case = Case::sound();
        for f in &mut case.findings {
            f.sides.clone_from(&three);
        }
        let o = case.run();
        assert_eq!(state(&o, "feet"), State::Uncertain);
        assert!(o.unmet[0].sentence.contains("3 of 4 sides"));

        case.types = types("lean");
        let o = case.run();
        assert_eq!(state(&o, "feet"), State::Ok);
        assert_eq!(state(&o, "spreaders"), State::NotApplicable);
        assert_eq!(o.verdict, Verdict::Pass);

        // Without the confirming model's type the waiver does not apply.
        case.types.retain(|t| t.pass != Pass::Confirm);
        let o = case.run();
        assert_eq!(state(&o, "feet"), State::Uncertain);
        assert!(keys(&o).contains(&"type"));
    }

    #[test]
    fn flags_fail_or_hold_back() {
        let mut case = Case::sound();
        case.flags = vec!["lying".to_owned()];
        let o = case.run();
        assert_eq!(o.verdict, Verdict::Fail);
        assert_eq!(o.reasons, ["lying"]);

        case.flags = vec!["possibly_two".to_owned()];
        let o = case.run();
        assert_eq!(o.verdict, Verdict::NeedsReview);
        assert_eq!(keys(&o), ["flag:possibly_two"]);
    }

    #[test]
    fn an_unknown_flag_keeps_the_object_from_passing_unless_listed_as_info() {
        let mut case = Case::sound();
        case.flags = vec!["brand_new".to_owned()];
        let o = case.run();
        assert_eq!(o.verdict, Verdict::NeedsReview);
        assert_eq!(keys(&o), ["flag:brand_new"]);
        assert!(o.unmet[0].sentence.contains("brand_new"));

        case.rules.info_flags = vec!["brand_new".to_owned()];
        assert_eq!(case.run().verdict, Verdict::Pass);
    }

    #[test]
    fn the_label_decides_by_the_register_and_never_fails_for_an_unread_code() {
        let mut case = Case::sound();
        case.register = Some(register("2026-03-01"));
        let o = case.run();
        assert_eq!(o.verdict, Verdict::Fail);
        assert_eq!(o.label_in_date.state, State::Defect);

        case.register = None;
        let o = case.run();
        assert_eq!(o.verdict, Verdict::NeedsReview);
        assert_eq!(keys(&o), ["label_in_date"]);

        case.codes.clear();
        let o = case.run();
        assert_eq!(o.label_present.state, State::Uncertain);
        assert_eq!(o.verdict, Verdict::NeedsReview);

        // An informational label is reported, and the verdict comes from the parts alone.
        case.rules.label = LabelRole::Informs;
        let o = case.run();
        assert_eq!(o.label_present.state, State::Uncertain);
        assert_eq!(o.verdict, Verdict::Pass);
        case.codes = Case::sound().codes;
        case.register = Some(register("2026-03-01"));
        let o = case.run();
        assert_eq!(o.label_in_date.state, State::Defect);
        assert_eq!(o.verdict, Verdict::Pass);
        assert!(o.reasons.is_empty());

        case.codes = tag();
        case.codes.push(Code {
            id: 18,
            ..tag().remove(0)
        });
        case.register = Some(register("2027-05-02"));
        let o = case.run();
        assert_eq!(o.label_present.state, State::Uncertain);
        assert!(o.label_present.reason.contains("apriltag:18"));
    }

    #[test]
    fn an_unfinished_review_or_an_unknown_type_cannot_pass() {
        let mut case = Case::sound();
        case.complete = false;
        assert_eq!(keys(&case.run()), ["complete"]);

        let mut case = Case::sound();
        case.types[1].kind = "lean".to_owned();
        let o = case.run();
        assert_eq!(o.agreed_type, None);
        assert_eq!(o.verdict, Verdict::NeedsReview);
        // Every typed item counts as applicable for an unknown type.
        assert_eq!(state(&o, "spreaders"), State::Ok);
    }

    #[test]
    fn the_operator_clears_what_is_uncertain_but_never_a_fail() {
        let mut case = Case::sound();
        case.register = None;
        case.decisions = vec![decide("label_in_date", DecisionKind::Ok)];
        let o = case.run();
        assert_eq!(
            (o.verdict, o.final_verdict),
            (Verdict::NeedsReview, Verdict::Pass)
        );
        assert_eq!(o.decided_by.as_deref(), Some("Ana"));
        assert_eq!(o.label_in_date.decided_by.as_deref(), Some("Ana"));

        case.rules.operator_may_pass = false;
        assert_eq!(case.run().final_verdict, Verdict::NeedsReview);

        case.rules.operator_may_pass = true;
        case.decisions
            .push(decide("label_in_date", DecisionKind::Retract));
        assert_eq!(case.run().final_verdict, Verdict::NeedsReview);

        case.decisions = vec![decide("feet", DecisionKind::Defect)];
        let o = case.run();
        assert_eq!(o.final_verdict, Verdict::Fail);
        assert_eq!(state(&o, "feet"), State::Defect);
        assert_eq!(o.reasons[0], "feet: defect, decided by Ana");

        // Every defect the operator names counts, not only the first.
        case.decisions
            .push(decide("spreaders", DecisionKind::Defect));
        let o = case.run();
        assert_eq!(
            (state(&o, "feet"), state(&o, "spreaders")),
            (State::Defect, State::Defect)
        );
        assert_eq!(
            o.reasons[..2],
            [
                "feet: defect, decided by Ana",
                "spreaders: defect, decided by Ana"
            ]
        );

        let mut case = Case::sound();
        case.register = Some(register("2026-03-01"));
        case.decisions = vec![decide("label_in_date", DecisionKind::Ok)];
        assert_eq!(case.run().final_verdict, Verdict::Fail);
    }

    #[test]
    fn a_closer_look_that_cannot_see_a_part_is_a_doubt() {
        let mut case = Case::sound();
        // A screening set that could not see it leaves the other sets' oks standing.
        case.findings.push(answer(
            "feet",
            Status::CannotSee,
            Pass::Screening,
            ImageSet::A,
        ));
        assert_eq!(state(&case.run(), "feet"), State::Ok);
        case.findings
            .push(answer("feet", Status::CannotSee, Pass::Zoom, ImageSet::A));
        let o = case.run();
        assert_eq!(state(&o, "feet"), State::Uncertain);
        assert_eq!(o.verdict, Verdict::NeedsReview);
    }

    #[test]
    fn sides_count_per_band() {
        let mut checklist = small();
        let feet = checklist.items.iter_mut().find(|i| i.id == "feet").unwrap();
        feet.bands = vec![Band::Bottom, Band::Middle];
        let mut case = Case::sound();
        let feet: Vec<Finding> = case
            .findings
            .iter()
            .filter(|f| f.item == "feet")
            .cloned()
            .collect();
        case.findings.retain(|f| f.item != "feet");
        // Four sides in all, but each band from two.
        for (band, sides) in [
            (Band::Bottom, [Side::Front, Side::Left]),
            (Band::Middle, [Side::Back, Side::Right]),
        ] {
            for f in &feet {
                let mut f = f.clone();
                f.band = Some(band);
                f.sides = sides.into();
                case.findings.push(f);
            }
        }
        let o = case.run_with(&checklist);
        assert_eq!(state(&o, "feet"), State::Uncertain);
        assert!(o.unmet[0].sentence.contains("2 of 4 sides"), "{o:#?}");
    }

    #[test]
    fn a_band_no_answer_looked_at_is_not_seen() {
        let mut case = Case::sound();
        for f in case.findings.iter_mut().filter(|f| f.item == "feet") {
            f.band = Some(Band::Middle);
        }
        let o = case.run();
        assert_eq!(state(&o, "feet"), State::Uncertain);
        assert_eq!(o.verdict, Verdict::NeedsReview);
    }

    #[test]
    fn a_defect_claim_keeps_even_an_optional_item_from_passing() {
        let mut case = Case::sound();
        case.findings.push(answer(
            "spreaders",
            Status::Defect,
            Pass::Screening,
            ImageSet::A,
        ));
        let checklist: Checklist = toml::from_str(&crate::review::checklist::tests::SMALL.replace(
            "sides_required = 2\n        photo = \"yes\"\n        mandatory = true",
            "sides_required = 2\n        photo = \"yes\"\n        mandatory = false",
        ))
        .unwrap();
        assert!(!checklist.item("spreaders").unwrap().mandatory);
        let o = case.run_with(&checklist);
        assert_eq!(o.verdict, Verdict::NeedsReview);
        assert!(keys(&o).contains(&"spreaders"));
    }

    #[test]
    fn a_confirming_answer_that_disagrees_on_the_type_is_a_doubt() {
        let mut case = Case::sound();
        case.types.push(TypeAnswer {
            pass: Pass::Confirm,
            set: ImageSet::All,
            kind: "lean".to_owned(),
        });
        let o = case.run();
        assert!(keys(&o).contains(&"type"));
    }

    #[test]
    fn the_operator_cannot_clear_an_unfinished_review() {
        let mut case = Case::sound();
        case.complete = false;
        case.decisions = vec![decide("complete", DecisionKind::Ok)];
        let o = case.run();
        assert_eq!(o.final_verdict, Verdict::NeedsReview);
    }
}
