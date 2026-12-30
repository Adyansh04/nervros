//! Reviews: one object's review as it runs, a row per model call (the crops it sent and
//! what the model saw), then the verdict and why, with a button to the object's page.

use std::cell::RefCell;
use std::collections::HashMap;
use std::path::PathBuf;

use nervros_core::review::rules::{ImageSet, Outcome, Pass};
use nervros_core::review::store::{ReviewEvent, StepImage, StepState};
use rerun::external::egui::{self, CornerRadius, RichText};

use super::Action;
use crate::kit::{self, Boxed, Head, Lead, Row, Tone};
use crate::{icons, theme};

/// Calls shown open with their crops and lines; older ones keep one line each.
const OPEN: usize = 3;
/// Reasons the finished card lists before "and N more".
const REASONS: usize = 3;

/// One model call.
#[derive(Debug, Clone)]
struct Step {
    n: usize,
    event: ReviewEvent,
    images: Vec<StepImage>,
    state: StepState,
    lines: Vec<String>,
}

/// An object's review, updated as it runs.
#[derive(Clone)]
pub struct ReviewCard {
    pub(super) object: String,
    folder: PathBuf,
    steps: Vec<Step>,
    outcome: Option<Box<Outcome>>,
    /// Calls, dollars and seconds, once it ended.
    finished: Option<(usize, f64, f64)>,
    thumbs: RefCell<HashMap<String, Option<egui::TextureHandle>>>,
}

impl std::fmt::Debug for ReviewCard {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ReviewCard")
            .field("object", &self.object)
            .field("steps", &self.steps.len())
            .finish_non_exhaustive()
    }
}

impl ReviewCard {
    pub(super) fn new(object: &str, run: &std::path::Path) -> Self {
        Self {
            object: object.to_owned(),
            folder: run.join("review").join(object),
            steps: Vec::new(),
            outcome: None,
            finished: None,
            thumbs: RefCell::new(HashMap::new()),
        }
    }

    /// Whether it has ended.
    pub(super) fn done(&self) -> bool {
        self.finished.is_some()
    }

    /// Takes the review's next event.
    pub(super) fn apply(&mut self, event: &ReviewEvent) {
        match event {
            ReviewEvent::Step {
                n,
                images,
                state,
                lines,
                ..
            } => {
                let step = Step {
                    n: *n,
                    event: event.clone(),
                    images: images.clone(),
                    state: *state,
                    lines: lines.clone(),
                };
                match self.steps.iter_mut().find(|s| s.n == *n) {
                    Some(s) => *s = step,
                    None => self.steps.push(step),
                }
            }
            ReviewEvent::Verdict { outcome, .. } => self.outcome = Some(outcome.clone()),
            ReviewEvent::Finished {
                calls,
                usd,
                seconds,
                ..
            } => self.finished = Some((*calls, *usd, *seconds)),
            ReviewEvent::Started { .. } | ReviewEvent::Zoom { .. } => {}
        }
    }
}

/// A call in words: "Overview, set A", "Bottom, set B", "Closer look at the top, set A",
/// "Second model confirms the middle".
pub(crate) fn step_words(event: &ReviewEvent) -> String {
    let ReviewEvent::Step {
        pass, band, set, ..
    } = event
    else {
        return String::new();
    };
    let band = band.as_deref().unwrap_or("whole");
    let set = match set {
        ImageSet::A => "set A",
        ImageSet::B => "set B",
        ImageSet::All => "all images",
    };
    let mut band_title = band.to_owned();
    if let Some(first) = band_title.get_mut(..1) {
        first.make_ascii_uppercase();
    }
    match pass {
        Pass::Overview => format!("Overview, {set}"),
        Pass::Screening => format!("{band_title}, {set}"),
        Pass::Zoom => format!("Closer look at the {band}, {set}"),
        Pass::Confirm => format!("Second model confirms the {band}"),
        Pass::Recheck => format!("Second model looks again at the {band}, {set}"),
        Pass::Decide => format!("Decision model, {band}, {set}"),
    }
}

fn calls_text(n: usize) -> String {
    if n == 1 {
        "1 model call".to_owned()
    } else {
        format!("{n} model calls")
    }
}

/// The box: how the review stands, its calls, and why it came out as it did.
pub(super) fn review_card(ui: &mut egui::Ui, card: &ReviewCard, actions: &mut Vec<Action>) {
    let verdict = card.outcome.as_ref().map(|o| o.final_verdict);
    let tone = verdict.map_or(Tone::Info, crate::review::tone);
    let title = format!("Review of {}", card.object);
    let about = match card.finished {
        Some((calls, usd, seconds)) => {
            format!("{}, ${usd:.3}, {seconds:.0} s", calls_text(calls))
        }
        None => format!("{} so far", calls_text(card.steps.len())),
    };
    let decided = card.outcome.as_ref().and_then(|o| o.decided_by.clone());
    let word = verdict.map_or_else(|| "at work".to_owned(), |v| crate::review::word(v).to_owned());
    Boxed::new(("review", &card.object, &card.folder), tone, &icons::REVIEW, &title)
        .head(|h| {
            h.about(about)
                .right(decided.map_or_else(String::new, |by| format!("by {by}")))
                .chip(word, tone)
        })
        .show(ui, |b| {
            b.body(|ui| {
                let open_from = card.steps.len().saturating_sub(OPEN);
                for (k, step) in card.steps.iter().enumerate() {
                    step_row(ui, card, step, k >= open_from && !card.done());
                }
                if let Some(o) = &card.outcome {
                    reasons(ui, o);
                }
            });
            if card.outcome.is_some() {
                b.foot(|ui| {
                    if ui.add(kit::quiet("Open its page")).clicked() {
                        let run = card.folder.parent().and_then(std::path::Path::parent);
                        actions.push(Action::OpenReview(
                            run.map(PathBuf::from).unwrap_or_default(),
                            card.object.clone(),
                        ));
                    }
                });
            }
        });
    if !card.done() {
        // Only while it runs, so an idle window does not redraw.
        ui.ctx()
            .request_repaint_after(std::time::Duration::from_millis(500));
    }
}

/// Why it came out as it did, the first few reasons.
fn reasons(ui: &mut egui::Ui, o: &Outcome) {
    let lines: Vec<&str> = o
        .reasons
        .iter()
        .map(String::as_str)
        .chain(o.unmet.iter().map(|u| u.sentence.as_str()))
        .collect();
    if lines.is_empty() {
        return;
    }
    kit::well(ui, |ui| {
        ui.spacing_mut().item_spacing.y = 4.0;
        for line in lines.iter().take(REASONS) {
            ui.add(egui::Label::new(RichText::new(*line).size(13.0)).wrap());
        }
        if lines.len() > REASONS {
            let more = format!("and {} more", lines.len() - REASONS);
            ui.label(RichText::new(more).size(12.5).color(theme::dim()));
        }
    });
}

/// One call: how it stands, what it was and the model; open, its crops and lines.
fn step_row(ui: &mut egui::Ui, card: &ReviewCard, step: &Step, open: bool) {
    let tone = match step.state {
        StepState::Running => Tone::Info,
        StepState::Done => Tone::Good,
        StepState::Failed => Tone::Bad,
    };
    let lead = if step.state == StepState::Running {
        Lead::Busy
    } else {
        Lead::Swatch(tone.colour())
    };
    let model = match &step.event {
        ReviewEvent::Step { model, .. } => model.clone().unwrap_or_default(),
        _ => String::new(),
    };
    let title = step_words(&step.event);
    let head = Head::new(lead, &title).size(13.0).one_row().right(model);
    let id = ("review step", &card.object, step.n, open);
    kit::fold(ui, id, head, Row::Own(None), open, |ui| {
        ui.horizontal_wrapped(|ui| {
            for image in &step.images {
                let mut thumbs = card.thumbs.borrow_mut();
                let texture = thumbs
                    .entry(image.file.clone())
                    .or_insert_with(|| {
                        crate::review::thumbnail(ui.ctx(), &card.folder.join(&image.file), 200)
                    })
                    .clone();
                if let Some(texture) = texture {
                    ui.add(
                        egui::Image::new(&texture)
                            .max_height(72.0)
                            .corner_radius(CornerRadius::same(5)),
                    )
                    .on_hover_text(&image.label);
                }
            }
        });
        let ink = if step.state == StepState::Failed {
            theme::bad()
        } else {
            theme::dim()
        };
        for line in &step.lines {
            ui.add(egui::Label::new(RichText::new(line).size(12.5).color(ink)).wrap());
        }
    });
}
