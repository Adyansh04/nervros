//! An optional printed form the protocol fills ([`super::ReviewConfig::form`]): the object's data,
//! then groups of rows that each rest on checklist items and show the worst of their states, and a
//! result chosen by the failed items' severity, each text in German and English. The verdict rules
//! stay as they are: the form only presents their outcome.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use serde::{Deserialize, Serialize};

use super::protocol::Lang;
use super::rules::{Criterion, Outcome, State, Verdict};
use super::{ReviewError, read_toml};

/// A text in both languages.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Text {
    /// German.
    pub de: String,
    /// English.
    pub en: String,
}

impl Text {
    /// The text in `lang`.
    #[must_use]
    pub fn get(&self, lang: Lang) -> &str {
        match lang {
            Lang::De => &self.de,
            Lang::En => &self.en,
        }
    }
}

/// One box of a field that is ticked rather than written.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Choice {
    /// The value it stands for: a type id of the checklist, a material.
    pub id: String,
    /// German.
    pub de: String,
    /// English.
    pub en: String,
}

/// A field of the object's data.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Field {
    /// Its id.
    pub id: String,
    /// German.
    pub de: String,
    /// English.
    pub en: String,
    /// Where its value comes from: `label.<key>` (the label reading), `type`, `material`, `place`
    /// (the map), `operator`, `next_due` (the label reading or the register) or `none`.
    pub from: String,
    /// Its boxes, when it is ticked rather than written.
    #[serde(default)]
    pub choices: Vec<Choice>,
}

/// A row of the criteria.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Row {
    /// German.
    pub de: String,
    /// English.
    pub en: String,
    /// The checklist items it rests on.
    #[serde(default)]
    pub items: Vec<String>,
    /// A function no photo shows: it is always checked by hand.
    #[serde(default)]
    pub by_hand: bool,
    /// The only material it applies to: it does not apply to another known material.
    #[serde(default)]
    pub material: Option<String>,
}

/// A group of rows under a heading.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Group {
    /// German.
    pub de: String,
    /// English.
    pub en: String,
    /// Its rows.
    pub rows: Vec<Row>,
}

/// The result's texts, and the items whose defect takes the object out of use now.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OutcomeTexts {
    /// Items whose defect means "out of use now"; any other defect means a repair.
    pub take_out: Vec<String>,
    /// The section's heading.
    pub heading: Text,
    /// A pass.
    pub ok: Text,
    /// A defect to repair.
    pub repair: Text,
    /// A defect that takes it out of use now.
    pub take_out_now: Text,
    /// Left for a person: none of the three above.
    pub needs_review: Text,
    /// The remarks' heading.
    pub remarks: Text,
    /// The next inspection's heading.
    pub next_due: Text,
    /// The date's heading.
    pub checked_on: Text,
    /// The remark when any row is checked by hand.
    pub by_hand_note: Text,
    /// The remark counting the rows not judged; `{}` is the count.
    pub open_rows: Text,
}

/// A row mark and what it means.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Mark {
    /// The mark printed in the row.
    pub mark: String,
    /// German.
    pub de: String,
    /// English.
    pub en: String,
}

/// The marks of the five row states.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Marks {
    /// In order.
    pub ok: Mark,
    /// A defect.
    pub defect: Mark,
    /// Not settled.
    pub uncertain: Mark,
    /// Checked by hand.
    pub by_hand: Mark,
    /// Does not apply.
    pub not_applicable: Mark,
}

impl Marks {
    /// The mark of `state`.
    #[must_use]
    pub fn of(&self, state: RowState) -> &Mark {
        match state {
            RowState::Ok => &self.ok,
            RowState::Defect => &self.defect,
            RowState::Uncertain => &self.uncertain,
            RowState::ByHand => &self.by_hand,
            RowState::NotApplicable => &self.not_applicable,
        }
    }
}

/// The form, read from TOML.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Form {
    /// The title.
    pub title: Text,
    /// The line under it: what the form follows and what the robot checks.
    pub basis: Text,
    /// The object's data, in order.
    pub field: Vec<Field>,
    /// The criteria, in order.
    pub group: Vec<Group>,
    /// The result.
    pub outcome: OutcomeTexts,
    /// The row marks.
    pub marks: Marks,
}

impl Form {
    /// Reads a form and checks that every item it names is one of `items`.
    ///
    /// # Errors
    ///
    /// When the file is missing or does not parse, or names an item `items` lacks.
    pub fn load(path: &Path, items: &[&str]) -> Result<Self, ReviewError> {
        let form: Self = read_toml(path)?;
        let known: BTreeSet<&str> = items.iter().copied().collect();
        let named = form
            .group
            .iter()
            .flat_map(|g| g.rows.iter().flat_map(|r| r.items.iter()))
            .chain(&form.outcome.take_out);
        if let Some(unknown) = named.into_iter().find(|i| !known.contains(i.as_str())) {
            return Err(ReviewError::Parse {
                path: path.display().to_string(),
                message: format!("`{unknown}` is no item of the checklist"),
            });
        }
        Ok(form)
    }

    /// The items some row that applies to `material` rests on.
    fn covered(&self, material: Option<&str>) -> BTreeSet<&str> {
        self.group
            .iter()
            .flat_map(|g| g.rows.iter())
            .filter(|r| !r.excludes(material))
            .flat_map(|r| r.items.iter().map(String::as_str))
            .collect()
    }
}

impl Row {
    /// Whether the row does not apply to the known `material`.
    fn excludes(&self, material: Option<&str>) -> bool {
        self.material.is_some() && material.is_some() && self.material.as_deref() != material
    }
}

/// A row's state on the form.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum RowState {
    /// Every item it rests on holds.
    Ok,
    /// One of them does not.
    Defect,
    /// One of them is not settled.
    Uncertain,
    /// A person checks it.
    ByHand,
    /// It does not apply to this object.
    NotApplicable,
}

/// A row as filled.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct FilledRow {
    /// Its state.
    pub state: RowState,
    /// The items that gave the state, with their reasons.
    pub reasons: Vec<(String, String)>,
    /// The evidence ids those items cite.
    pub evidence: Vec<String>,
}

/// The result the form ticks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FormResult {
    /// In order and fit for use (a pass).
    Ok,
    /// A defect to repair.
    Repair,
    /// A defect that takes it out of use now.
    TakeOut,
    /// Left for a person: no box ticked.
    NeedsReview,
}

/// The form as filled for one object.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Filled {
    /// Per group, its rows.
    pub groups: Vec<Vec<FilledRow>>,
    /// The result.
    pub result: FormResult,
    /// Items on no row that did not hold or were not settled: item id and reason.
    pub uncovered: Vec<(String, String)>,
    /// Whether any row is checked by hand.
    pub by_hand: bool,
}

/// How bad a criterion state is for a row: higher is worse.
fn rank(state: State) -> u8 {
    match state {
        State::NotApplicable => 0,
        State::Ok => 1,
        State::NotInspected => 2,
        State::Uncertain => 3,
        State::Defect => 4,
    }
}

fn row_state(state: State) -> RowState {
    match state {
        State::NotApplicable => RowState::NotApplicable,
        State::Ok => RowState::Ok,
        State::NotInspected => RowState::ByHand,
        State::Uncertain => RowState::Uncertain,
        State::Defect => RowState::Defect,
    }
}

/// The object's material, lowercase, when the label reading has one confirmed value for it: a
/// single reading, a conflict or a model's guess would hide rows on a guess.
#[must_use]
pub fn known_material(label: &BTreeMap<String, LabelValue>) -> Option<String> {
    label
        .get("material")
        .filter(|l| l.status == "confirmed")
        .map(|l| l.value.to_lowercase())
}

/// Fills `form` from an object's `outcome`; `material` is the object's material when it is known
/// ([`known_material`]).
#[must_use]
pub fn fill(form: &Form, outcome: &Outcome, material: Option<&str>) -> Filled {
    let by_item: BTreeMap<&str, &Criterion> = outcome
        .criteria
        .iter()
        .map(|c| (c.item.as_str(), c))
        .collect();
    let row = |r: &Row| -> FilledRow {
        if r.excludes(material) {
            return FilledRow {
                state: RowState::NotApplicable,
                reasons: Vec::new(),
                evidence: Vec::new(),
            };
        }
        if r.by_hand || r.items.is_empty() {
            return FilledRow {
                state: RowState::ByHand,
                reasons: Vec::new(),
                evidence: Vec::new(),
            };
        }
        let criteria: Vec<&Criterion> = r
            .items
            .iter()
            .filter_map(|i| by_item.get(i.as_str()).copied())
            .collect();
        let Some(worst) = criteria.iter().map(|c| c.state).max_by_key(|s| rank(*s)) else {
            // No item of the row was reviewed for this object: nothing to show.
            return FilledRow {
                state: RowState::NotApplicable,
                reasons: Vec::new(),
                evidence: Vec::new(),
            };
        };
        let worst_of: Vec<&&Criterion> = criteria.iter().filter(|c| c.state == worst).collect();
        let mut evidence: Vec<String> = Vec::new();
        for c in &worst_of {
            for id in &c.evidence {
                if !evidence.contains(id) {
                    evidence.push(id.clone());
                }
            }
        }
        FilledRow {
            state: row_state(worst),
            reasons: worst_of
                .iter()
                .map(|c| (c.item.clone(), c.reason.clone()))
                .collect(),
            evidence,
        }
    };
    let groups: Vec<Vec<FilledRow>> = form
        .group
        .iter()
        .map(|g| g.rows.iter().map(row).collect())
        .collect();
    let by_hand = groups.iter().flatten().any(|r| r.state == RowState::ByHand);
    let covered = form.covered(material);
    let uncovered = outcome
        .criteria
        .iter()
        .filter(|c| !covered.contains(c.item.as_str()))
        .filter(|c| matches!(c.state, State::Defect | State::Uncertain))
        .map(|c| (c.item.clone(), c.reason.clone()))
        .collect();
    let result = match outcome.final_verdict {
        Verdict::Pass => FormResult::Ok,
        Verdict::NeedsReview => FormResult::NeedsReview,
        Verdict::Fail => {
            let repair_only = outcome
                .criteria
                .iter()
                .filter(|c| c.state == State::Defect)
                .all(|c| !form.outcome.take_out.contains(&c.item));
            let defects = outcome
                .criteria
                .iter()
                .filter(|c| c.state == State::Defect)
                .count();
            // A fail without a defective item (a flag, an expired label), or with a cause beside
            // the items (one reason more than defective items), takes it out too.
            if defects > 0 && repair_only && outcome.reasons.len() <= defects {
                FormResult::Repair
            } else {
                FormResult::TakeOut
            }
        }
    };
    Filled {
        groups,
        result,
        uncovered,
        by_hand,
    }
}

/// One field the label reading found, as `<object>/label.json` holds it (field id to value).
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct LabelValue {
    /// The value as printed or written.
    pub value: String,
    /// `confirmed` (two sources agree), `single` (one source), `conflict` (they disagree: both
    /// values are in `value` for a person).
    pub status: String,
    /// What read it: `ocr`, `barcode`, `model`, `count`.
    #[serde(default)]
    pub sources: Vec<String>,
    /// The evidence ids it was read in.
    #[serde(default)]
    pub evidence: Vec<String>,
}

/// The label reading with a matched model's facts added (the form's field ids; `length_m` as
/// `length`, written as the parser writes it): a fact the label did not read comes in `matched`,
/// its source `model <name>`; one it read alike turns `confirmed`; one it read otherwise turns a
/// `conflict` holding both values.
#[must_use]
pub fn with_model(
    mut label: BTreeMap<String, LabelValue>,
    matched: Option<&super::models::MatchedFacts>,
) -> BTreeMap<String, LabelValue> {
    let Some(m) = matched else {
        return label;
    };
    for (key, fact) in &m.facts {
        let (field, value) = match (key.as_str(), fact) {
            ("length_m", serde_json::Value::Number(n)) => (
                "length".to_owned(),
                format!("{:.2} m", n.as_f64().unwrap_or_default()),
            ),
            (k, serde_json::Value::String(text)) => (k.to_owned(), text.clone()),
            (k, serde_json::Value::Number(n)) => (k.to_owned(), n.to_string()),
            _ => continue,
        };
        let source = format!("model {}", m.source);
        match label.get_mut(&field) {
            None => {
                label.insert(
                    field,
                    LabelValue {
                        value,
                        status: "matched".to_owned(),
                        sources: vec![source],
                        evidence: Vec::new(),
                    },
                );
            }
            Some(read) => {
                if read.status != "conflict" && read.value.eq_ignore_ascii_case(&value) {
                    "confirmed".clone_into(&mut read.status);
                } else if !read
                    .value
                    .split(" / ")
                    .any(|v| v.eq_ignore_ascii_case(&value))
                {
                    read.value = format!("{} / {value}", read.value);
                    "conflict".clone_into(&mut read.status);
                }
                read.sources.push(source);
            }
        }
    }
    label
}

/// Reads an object's label reading; none when the file is missing or does not parse.
#[must_use]
pub fn label_reading(path: &Path) -> BTreeMap<String, LabelValue> {
    std::fs::read_to_string(path)
        .ok()
        .and_then(|text| serde_json::from_str(&text).ok())
        .unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_matched_models_facts_fill_confirm_or_contradict_the_label() {
        let read = |value: &str| LabelValue {
            value: value.to_owned(),
            status: "single".to_owned(),
            sources: vec!["rapidocr".to_owned()],
            evidence: Vec::new(),
        };
        let label = BTreeMap::from([
            ("maker".to_owned(), read("Layher")),
            ("steps".to_owned(), read("6")),
        ]);
        let model = super::super::models::MatchedFacts {
            source: "step_7".to_owned(),
            facts: serde_json::from_str(
                r#"{"maker": "Layher", "steps": 7, "material": "aluminium", "length_m": 1.95}"#,
            )
            .unwrap(),
        };
        let merged = with_model(label.clone(), Some(&model));
        assert_eq!(merged["maker"].status, "confirmed");
        assert_eq!(
            (
                merged["steps"].value.as_str(),
                merged["steps"].status.as_str()
            ),
            ("6 / 7", "conflict")
        );
        assert_eq!(merged["material"].status, "matched");
        assert_eq!(merged["length"].value, "1.95 m");
        assert_eq!(merged["material"].sources, ["model step_7"]);
        assert_eq!(with_model(label.clone(), None), label);
    }

    fn criterion(item: &str, state: State, evidence: &[&str]) -> Criterion {
        Criterion {
            item: item.to_owned(),
            state,
            confidence: 1.0,
            evidence: evidence.iter().map(|&e| e.to_owned()).collect(),
            models: Vec::new(),
            reason: format!("{item} reason"),
            decided_by: None,
        }
    }

    fn outcome(verdict: Verdict, criteria: Vec<Criterion>) -> Outcome {
        Outcome {
            verdict,
            final_verdict: verdict,
            decided_by: None,
            agreed_type: Some("stehleiter".to_owned()),
            criteria,
            label_present: criterion("label_present", State::Ok, &[]),
            label_in_date: criterion("label_in_date", State::Ok, &[]),
            reasons: Vec::new(),
            unmet: Vec::new(),
        }
    }

    fn form() -> Form {
        let text = r#"
            title = { de = "T", en = "T" }
            basis = { de = "B", en = "B" }
            [[field]]
            id = "type"
            de = "Aufstiegsart"
            en = "Type"
            from = "type"
            choices = [{ id = "stehleiter", de = "Stehleiter", en = "Stepladder" }]
            [[group]]
            de = "1. Holme"
            en = "1. Rails"
            rows = [
                { de = "Verformung", en = "Deformation", items = ["stiles"] },
                { de = "Beschädigung", en = "Damage", items = ["stiles", "joints"] },
                { de = "Schutzbehandlung (bei Holz)", en = "Treatment (wood)", by_hand = true, material = "holz" },
            ]
            [[group]]
            de = "3. Spreizsicherung"
            en = "3. Spreader"
            rows = [
                { de = "Vollständigkeit", en = "Complete", items = ["spreaders"] },
                { de = "Funktionsfähigkeit", en = "Works", by_hand = true },
            ]
            [[group]]
            de = "7. Kennzeichnung"
            en = "7. Marking"
            rows = [{ de = "Piktogramm", en = "Pictograms", items = ["marking"] }]
            [outcome]
            take_out = ["stiles", "joints", "spreaders"]
            heading = { de = "8.", en = "8." }
            ok = { de = "i. O.", en = "ok" }
            repair = { de = "Reparatur", en = "repair" }
            take_out_now = { de = "aussondern", en = "take out" }
            needs_review = { de = "Person", en = "person" }
            remarks = { de = "Bemerkungen", en = "Remarks" }
            next_due = { de = "Nächste", en = "Next" }
            checked_on = { de = "Datum", en = "Date" }
            by_hand_note = { de = "von Hand", en = "by hand" }
            open_rows = { de = "{} offen", en = "{} open" }
            [marks]
            ok = { mark = "✓", de = "i. O.", en = "ok" }
            defect = { mark = "✗", de = "Mangel", en = "defect" }
            uncertain = { mark = "?", de = "unklar", en = "unclear" }
            by_hand = { mark = "H", de = "von Hand", en = "by hand" }
            not_applicable = { mark = "–", de = "entfällt", en = "n/a" }
        "#;
        toml::from_str(text).expect("the test form parses")
    }

    #[test]
    fn a_row_shows_the_worst_state_of_its_items_with_their_evidence() {
        let o = outcome(
            Verdict::NeedsReview,
            vec![
                criterion("stiles", State::Ok, &["L1-001"]),
                criterion("joints", State::Uncertain, &["L1-002", "L1-003"]),
                criterion("spreaders", State::NotApplicable, &[]),
                criterion("marking", State::Ok, &["L1-004"]),
            ],
        );
        let f = fill(&form(), &o, Some("aluminium"));
        assert_eq!(f.groups[0][0].state, RowState::Ok);
        assert_eq!(f.groups[0][1].state, RowState::Uncertain);
        assert_eq!(f.groups[0][1].evidence, ["L1-002", "L1-003"]);
        assert_eq!(
            f.groups[0][1].reasons,
            [("joints".to_owned(), "joints reason".to_owned())]
        );
        // Wood only, and the ladder is aluminium.
        assert_eq!(f.groups[0][2].state, RowState::NotApplicable);
        assert_eq!(f.groups[1][0].state, RowState::NotApplicable);
        assert_eq!(f.groups[1][1].state, RowState::ByHand);
        assert!(f.by_hand);
        assert_eq!(f.result, FormResult::NeedsReview);
    }

    #[test]
    fn an_unknown_material_keeps_a_material_row_for_a_person() {
        let o = outcome(Verdict::Pass, vec![criterion("stiles", State::Ok, &[])]);
        let f = fill(&form(), &o, None);
        assert_eq!(f.groups[0][2].state, RowState::ByHand);
        assert_eq!(f.result, FormResult::Ok);
    }

    #[test]
    fn a_structural_defect_takes_the_ladder_out_and_a_marking_one_asks_for_a_repair() {
        let structural = outcome(
            Verdict::Fail,
            vec![
                criterion("stiles", State::Defect, &["L1-001"]),
                criterion("marking", State::Defect, &["L1-002"]),
            ],
        );
        assert_eq!(fill(&form(), &structural, None).result, FormResult::TakeOut);
        let marking = outcome(
            Verdict::Fail,
            vec![
                criterion("stiles", State::Ok, &[]),
                criterion("marking", State::Defect, &["L1-002"]),
            ],
        );
        assert_eq!(fill(&form(), &marking, None).result, FormResult::Repair);
        // A fail without a defective item (a flag) takes it out too.
        let flagged = outcome(Verdict::Fail, vec![criterion("stiles", State::Ok, &[])]);
        assert_eq!(fill(&form(), &flagged, None).result, FormResult::TakeOut);
    }

    #[test]
    fn a_repairable_defect_beside_another_cause_of_the_fail_takes_it_out() {
        let mut o = outcome(
            Verdict::Fail,
            vec![criterion("marking", State::Defect, &["L1-002"])],
        );
        o.reasons = vec!["Pictograms: worn".to_owned()];
        assert_eq!(fill(&form(), &o, None).result, FormResult::Repair);
        // A fail flag, an expired label or the operator add a reason no item explains.
        o.reasons.push("lying".to_owned());
        assert_eq!(fill(&form(), &o, None).result, FormResult::TakeOut);
    }

    #[test]
    fn only_a_confirmed_material_hides_rows_and_their_defects_still_count() {
        let value = |text: &str, status: &str| LabelValue {
            value: text.to_owned(),
            status: status.to_owned(),
            sources: Vec::new(),
            evidence: Vec::new(),
        };
        let label = |status: &str, text: &str| {
            BTreeMap::from([("material".to_owned(), value(text, status))])
        };
        assert_eq!(
            known_material(&label("confirmed", "Aluminium")).as_deref(),
            Some("aluminium")
        );
        for status in ["single", "matched", "conflict"] {
            assert_eq!(known_material(&label(status, "holz / aluminium")), None);
        }
        // The only row of `wood_item` is for wood: on an aluminium ladder its defect is a remark.
        let mut f = form();
        f.group[0].rows[2].items = vec!["wood_item".to_owned()];
        f.group[0].rows[2].by_hand = false;
        let o = outcome(
            Verdict::Fail,
            vec![criterion("wood_item", State::Defect, &["L1-005"])],
        );
        let aluminium = fill(&f, &o, Some("aluminium"));
        assert_eq!(aluminium.groups[0][2].state, RowState::NotApplicable);
        assert_eq!(aluminium.uncovered.len(), 1);
        let unknown = fill(
            &f,
            &o,
            known_material(&label("conflict", "holz / aluminium")).as_deref(),
        );
        assert_eq!(unknown.groups[0][2].state, RowState::Defect);
        assert!(unknown.uncovered.is_empty());
    }

    #[test]
    fn items_on_no_row_that_did_not_hold_become_remarks() {
        let o = outcome(
            Verdict::Fail,
            vec![
                criterion("stiles", State::Ok, &[]),
                criterion("tagged_out", State::Defect, &["L1-009"]),
                criterion("contamination", State::Ok, &[]),
            ],
        );
        let f = fill(&form(), &o, None);
        assert_eq!(
            f.uncovered,
            [("tagged_out".to_owned(), "tagged_out reason".to_owned())]
        );
    }

    #[test]
    fn a_form_naming_an_item_the_checklist_lacks_is_refused() {
        let dir = tempfile::tempdir().expect("a temporary folder");
        let path = dir.path().join("form.toml");
        let text = std::fs::read_to_string(
            Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../../sighthound_bringup/config/nervros/review/form.toml"),
        );
        // Outside the Sighthound workspace the profile's form is not there to check.
        let Ok(text) = text else { return };
        std::fs::write(&path, text).expect("the form is written");
        let checklist = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../sighthound_bringup/config/nervros/review/checklist.toml");
        let items = super::super::checklist::Checklist::load(&checklist).expect("the checklist");
        let ids: Vec<&str> = items.items.iter().map(|i| i.id.as_str()).collect();
        assert!(Form::load(&path, &ids).is_ok());
        assert!(Form::load(&path, &ids[1..]).is_err());
    }
}
