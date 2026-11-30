//! The profile's inspection form on an object's page: the object's data, the criteria with a mark,
//! the reason and a photo per row, and the result, in German or English. It mirrors the printed
//! protocol (`nervros_core::review::protocol`) with the same fill and texts.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use nervros_core::review::ReviewFiles;
use nervros_core::review::form::{
    self, Filled, Form, FormResult, LabelValue, RowState, label_reading,
};
use nervros_core::review::index::ImageIndex;
use nervros_core::review::protocol::{Lang, Texts, register_entry};
use nervros_core::review::store::VerdictFile;
use rerun::external::egui;
use rerun::external::egui::{Color32, RichText};

use super::{Thumbs, chip, thumb};
use crate::theme;

/// What the form needs of an object that does not change while its page is open.
pub(super) struct FormData {
    /// The label reading, `label.json` of the object's evidence folder.
    label: BTreeMap<String, LabelValue>,
    /// The protocol's texts, German then English.
    texts: Option<(Texts, Texts)>,
}

impl FormData {
    /// Reads the label reading in `folder`, with the facts of the library model the object matches
    /// where it gives them, and the protocol texts of `config`.
    pub(super) fn load(
        folder: &Path,
        config: &nervros_core::review::ReviewConfig,
        matched: Option<&nervros_core::review::models::MatchedFacts>,
    ) -> Self {
        let texts = Texts::load(config, Lang::De)
            .and_then(|de| Texts::load(config, Lang::En).map(|en| (de, en)))
            .ok();
        Self {
            label: form::with_model(label_reading(&folder.join("label.json")), matched),
            texts,
        }
    }
}

/// The inputs of one drawing of the form.
pub(super) struct FormView<'a> {
    pub form: &'a Form,
    pub files: &'a ReviewFiles,
    pub verdict: &'a VerdictFile,
    pub index: Option<&'a ImageIndex>,
    pub data: &'a FormData,
    pub folder: &'a Path,
}

fn state_colour(state: RowState) -> Color32 {
    match state {
        RowState::Ok => theme::SUCCESS,
        RowState::Defect => theme::ERROR,
        RowState::Uncertain => theme::WARN,
        RowState::ByHand | RowState::NotApplicable => theme::FAINT,
    }
}

/// A box, ticked or empty.
fn tick(on: bool) -> &'static str {
    if on { "[x]" } else { "[ ]" }
}

/// The text of a field that is written rather than ticked, with how sure the reading is.
fn written(f: &form::Field, v: &FormView<'_>, texts: &Texts) -> String {
    let label = &v.data.label;
    let entry = register_entry(v.index, v.files);
    let read = |key: &str| -> Option<String> {
        let l = label.get(key)?;
        let note = match l.status.as_str() {
            "confirmed" => String::new(),
            "conflict" => format!(" ({})", texts.conflict),
            "matched" => format!(" ({})", texts.matched_model),
            _ => format!(" ({})", texts.one_source),
        };
        Some(format!("{}{note}", l.value))
    };
    let value = match f.from.as_str() {
        "place" => v
            .index
            .and_then(|i| i.pose)
            .map(|[x, y, _, _]| format!("x {x:.2} m, y {y:.2} m ({})", texts.place)),
        "operator" => Some(v.verdict.outcome.decided_by.as_ref().map_or_else(
            || texts.robot.clone(),
            |by| format!("{}, {by}", texts.robot),
        )),
        "next_due" => {
            read("next_due").or_else(|| entry.as_ref().and_then(|(_, e)| e.next_inspection.clone()))
        }
        "none" => Some(String::new()),
        from => from.strip_prefix("label.").and_then(|key| {
            read(key).or_else(|| {
                // The site's own number from the register, when a code named the object.
                (key == "inventory")
                    .then(|| entry.as_ref().map(|(code, e)| format!("{} ({code})", e.id)))
                    .flatten()
            })
        }),
    };
    value.unwrap_or_else(|| texts.not_read.clone())
}

/// The object's data: a grid of label and value, or label and boxes.
fn data(ui: &mut egui::Ui, v: &FormView<'_>, texts: &Texts, lang: Lang) {
    let material = v.data.label.get("material").map(|l| l.value.to_lowercase());
    egui::Grid::new("form-data")
        .num_columns(2)
        .spacing(egui::vec2(14.0, 6.0))
        .striped(true)
        .show(ui, |ui| {
            for f in &v.form.field {
                ui.label(RichText::new(if lang == Lang::De { &f.de } else { &f.en }).strong());
                if f.choices.is_empty() {
                    ui.add(egui::Label::new(written(f, v, texts)).wrap());
                } else {
                    let chosen = match f.from.as_str() {
                        "type" => v.verdict.outcome.agreed_type.clone(),
                        "material" => material.clone(),
                        _ => None,
                    };
                    ui.horizontal_wrapped(|ui| {
                        for c in &f.choices {
                            let on = chosen.as_deref() == Some(c.id.as_str());
                            let name = if lang == Lang::De { &c.de } else { &c.en };
                            let text = RichText::new(format!("{} {name}", tick(on)));
                            ui.label(if on {
                                text.strong()
                            } else {
                                text.color(theme::DIM)
                            });
                        }
                    });
                }
                ui.end_row();
            }
        });
}

/// Draws `add` in a column `width` wide, so its wrapped text keeps that width.
fn cell(ui: &mut egui::Ui, width: f32, add: impl FnOnce(&mut egui::Ui)) {
    ui.allocate_ui(egui::vec2(width, 0.0), |ui| {
        ui.set_width(width);
        add(ui);
    });
}

/// The criteria by group: the row's text, its mark, the reason and the first photo.
fn criteria(
    ui: &mut egui::Ui,
    v: &FormView<'_>,
    filled: &Filled,
    (texts, lang): (&Texts, Lang),
    (thumbs, enlarged): (&mut Thumbs, &mut Option<(PathBuf, String)>),
) {
    let items = &v.files.checklist.items;
    // Fixed widths for the two text columns: a wrapped label in a grid shrinks to its least.
    let text_w = 300.0;
    let reason_w = (ui.available_width() - text_w - 200.0).max(220.0);
    for (g, (group, rows)) in v.form.group.iter().zip(&filled.groups).enumerate() {
        ui.add_space(6.0);
        ui.label(
            RichText::new(if lang == Lang::De {
                &group.de
            } else {
                &group.en
            })
            .strong(),
        );
        egui::Grid::new(("form-group", g))
            .num_columns(4)
            .spacing(egui::vec2(14.0, 8.0))
            .striped(true)
            .show(ui, |ui| {
                for (row, filled) in group.rows.iter().zip(rows) {
                    cell(ui, text_w, |ui| {
                        ui.add(
                            egui::Label::new(if lang == Lang::De { &row.de } else { &row.en })
                                .wrap(),
                        );
                    });
                    let mark = v.form.marks.of(filled.state);
                    chip(
                        ui,
                        &mark.mark,
                        state_colour(filled.state),
                        matches!(
                            filled.state,
                            RowState::Ok | RowState::Defect | RowState::Uncertain
                        ),
                    )
                    .on_hover_text(if lang == Lang::De {
                        &mark.de
                    } else {
                        &mark.en
                    });
                    let mut reasons: Vec<String> = Vec::new();
                    if filled.state != RowState::Ok {
                        for (_, reason) in &filled.reasons {
                            let said = texts.say(reason, items, lang);
                            if !reasons.contains(&said) {
                                reasons.push(said);
                            }
                        }
                    }
                    cell(ui, reason_w, |ui| {
                        ui.add(
                            egui::Label::new(
                                RichText::new(reasons.join("; "))
                                    .size(12.5)
                                    .color(theme::DIM),
                            )
                            .wrap(),
                        );
                    });
                    let frame = filled
                        .evidence
                        .first()
                        .and_then(|id| v.index.and_then(|i| i.frame(id)));
                    match frame {
                        Some(f) => thumb(ui, f, v.folder, thumbs, 48.0, enlarged),
                        None => {
                            ui.label("");
                        }
                    }
                    ui.end_row();
                }
            });
    }
    ui.add_space(6.0);
    let legend: Vec<String> = [
        RowState::Ok,
        RowState::Defect,
        RowState::Uncertain,
        RowState::ByHand,
        RowState::NotApplicable,
    ]
    .into_iter()
    .map(|s| {
        let m = v.form.marks.of(s);
        format!(
            "{} {}",
            m.mark,
            if lang == Lang::De { &m.de } else { &m.en }
        )
    })
    .collect();
    ui.label(
        RichText::new(format!("{}: {}", texts.legend, legend.join(" · ")))
            .size(12.0)
            .color(theme::FAINT),
    );
}

/// The result: three boxes and the fourth line, the remarks, the next inspection and the date.
fn result(ui: &mut egui::Ui, v: &FormView<'_>, filled: &Filled, (texts, lang): (&Texts, Lang)) {
    let out = &v.form.outcome;
    ui.label(RichText::new(out.heading.get(lang)).strong());
    for (r, text, bold) in [
        (FormResult::Ok, &out.ok, false),
        (FormResult::Repair, &out.repair, false),
        (FormResult::TakeOut, &out.take_out_now, false),
        (FormResult::NeedsReview, &out.needs_review, true),
    ] {
        let line = RichText::new(format!("{} {}", tick(filled.result == r), text.get(lang)));
        ui.label(if bold || filled.result == r {
            line.strong()
        } else {
            line
        });
    }
    let items = &v.files.checklist.items;
    let mut remarks: Vec<String> = filled
        .uncovered
        .iter()
        .map(|(item, reason)| texts.say(&format!("{item}: {reason}"), items, lang))
        .collect();
    remarks.extend(
        v.verdict
            .outcome
            .reasons
            .iter()
            .map(|line| texts.say(line, items, lang)),
    );
    let open = filled
        .groups
        .iter()
        .flatten()
        .filter(|r| r.state == RowState::Uncertain)
        .count();
    if open > 0 {
        remarks.push(out.open_rows.get(lang).replace("{}", &open.to_string()));
    }
    if filled.by_hand {
        remarks.push(out.by_hand_note.get(lang).to_owned());
    }
    ui.add_space(6.0);
    ui.label(RichText::new(out.remarks.get(lang)).strong());
    for r in &remarks {
        ui.add(egui::Label::new(format!("• {r}")).wrap());
    }
    ui.add_space(6.0);
    let next_due = v
        .form
        .field
        .iter()
        .find(|f| f.from == "next_due")
        .map_or_else(String::new, |f| written(f, v, texts));
    egui::Grid::new("form-result")
        .num_columns(2)
        .spacing(egui::vec2(14.0, 6.0))
        .show(ui, |ui| {
            ui.label(RichText::new(out.next_due.get(lang)).strong());
            ui.label(next_due);
            ui.end_row();
            ui.label(RichText::new(out.checked_on.get(lang)).strong());
            ui.label(&v.verdict.today);
            ui.end_row();
        });
}

/// The form's section: a language switch, then the data, the criteria and the result. A verdict
/// that has no texts for the form (the protocol file unreadable) shows nothing.
pub(super) fn show(
    ui: &mut egui::Ui,
    v: &FormView<'_>,
    lang: &mut Lang,
    (thumbs, enlarged): (&mut Thumbs, &mut Option<(PathBuf, String)>),
) {
    let Some((de, en)) = &v.data.texts else {
        return;
    };
    ui.horizontal(|ui| {
        theme::section(ui, "Inspection form");
        for (name, l) in [("Deutsch", Lang::De), ("English", Lang::En)] {
            if ui.selectable_label(*lang == l, name).clicked() {
                *lang = l;
            }
        }
    });
    let texts = if *lang == Lang::De { de } else { en };
    let material = v.data.label.get("material").map(|l| l.value.to_lowercase());
    let filled = form::fill(v.form, &v.verdict.outcome, material.as_deref());
    ui.add_space(4.0);
    ui.label(RichText::new(v.form.title.get(*lang)).size(15.0).strong());
    ui.label(
        RichText::new(v.form.basis.get(*lang))
            .size(12.0)
            .color(theme::DIM),
    );
    ui.add_space(6.0);
    data(ui, v, texts, *lang);
    criteria(ui, v, &filled, (texts, *lang), (thumbs, enlarged));
    ui.add_space(8.0);
    result(ui, v, &filled, (texts, *lang));
}
