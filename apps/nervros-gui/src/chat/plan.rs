//! Plan cards: a plan's steps with their live state, its behaviour tree, and how each step went before.

use std::fmt::Write as _;
use std::time::Duration;

use nervros_core::duration_words;
use nervros_core::mission::check::Work;
use nervros_core::mission::plan::PlannedStep;
use nervros_core::mission::{Outcome, Reached};
use nervros_core::session::Command;
use nervros_core::tools::unfenced;
use rerun::external::egui;
use rerun::external::egui::{Align, Color32, Layout, RichText};
use rerun::external::re_ui::{ReButton, UiExt as _, icons};

use super::{Action, PlanCard};
use crate::theme;

/// The width of what was measured, beside its value.
const MEASURED_WHAT: f32 = 150.0;

/// The plan's steps with each one's state, how it has gone before, and what the preview warns of:
/// the mark and the step's id in narrow columns, the step itself wrapping in the rest. A grid's
/// columns shrink to the letter where its text wraps.
fn steps_table(ui: &mut egui::Ui, p: &PlanCard) {
    for s in &p.steps {
        let (status, node) = p.progress.get(&s.id).cloned().unwrap_or_default();
        // The step a stop landed in was stopped, not failed.
        let (color, mark) = match &p.finished {
            Some((Outcome::Canceled, step, ..)) if *step == s.id => (theme::WARN, "■"),
            Some((_, step, ..)) if *step == s.id => (theme::ERROR, "✗"),
            _ => node_look(&status),
        };
        // The plan's own id names the step later steps take what it found from.
        let named = s
            .name
            .as_ref()
            .map_or_else(|| s.summary.clone(), |n| format!("{n}: {}", s.summary));
        let text = if status == "running" && !node.is_empty() {
            format!("{named} · {node}")
        } else {
            named
        };
        let preview_note = p
            .preview
            .iter()
            .find(|v| v.id == s.id)
            .map(|v| v.note.as_str())
            .filter(|n| !n.is_empty());
        ui.horizontal_top(|ui| {
            ui.add_sized(
                [14.0, 18.0],
                egui::Label::new(RichText::new(mark).color(color)),
            );
            let id = RichText::new(&s.id).monospace().color(theme::FAINT);
            ui.add_sized([26.0, 18.0], egui::Label::new(id));
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 2.0;
                let summary = ui.add(egui::Label::new(RichText::new(text).monospace()).wrap());
                if let Some(note) = preview_note {
                    summary.on_hover_text(note);
                }
                // What is approved with the step: a retried pick or an ignored failure shows here.
                let mut wrappers = super::tree::wrappers(s);
                if s.reach.as_ref().is_some_and(|r| r.how == Reached::Well) {
                    wrappers.push("in reach".to_owned());
                }
                let judged = p.judged.get(&s.id).filter(|_| status == "success");
                if judged.is_some_and(|j| j.work == Work::Done) {
                    wrappers.push("checked".to_owned());
                }
                let quiet = ui.label(
                    RichText::new(wrappers.join(" · "))
                        .small()
                        .color(theme::FAINT),
                );
                match judged {
                    Some(j) if j.work == Work::Done => {
                        quiet
                            .on_hover_text(format!("Checked as it ended: {}", unfenced(&j.detail)));
                    }
                    Some(j) if j.work == Work::Unknown => {
                        let text = format!("Could not be checked: {}", unfenced(&j.detail));
                        let text = RichText::new(text).size(12.5).color(theme::DIM);
                        ui.add(egui::Label::new(text).wrap());
                    }
                    _ => {}
                }
                track_label(ui, s);
                if !s.native.is_empty() {
                    let text = format!("NervROS runs it through {}", s.native);
                    ui.label(RichText::new(text).size(12.5).color(theme::DIM));
                }
                match s.learned.as_str() {
                    "draft" => {
                        let text = "a skill the agent taught: its first try";
                        ui.label(RichText::new(text).size(12.5).color(theme::WARN));
                    }
                    "kept" => {
                        let text = "a skill the agent taught";
                        ui.label(RichText::new(text).size(12.5).color(theme::DIM));
                    }
                    _ => {}
                }
                // Only a warning earns a line of its own; the rest is in the hover.
                let barely = s.reach.as_ref().filter(|r| r.how == Reached::Barely);
                let warnings = preview_note
                    .filter(|n| n.starts_with("no path"))
                    .into_iter()
                    .chain(barely.map(|r| r.said.as_str()))
                    .chain(
                        p.concerns
                            .iter()
                            .filter(|c| c.step == s.id)
                            .map(|c| c.message.as_str()),
                    );
                for warning in warnings {
                    let text = RichText::new(unfenced(warning))
                        .size(13.0)
                        .color(theme::WARN);
                    ui.add(egui::Label::new(text).wrap());
                }
            });
        });
    }
}

/// A step's or node's status as a coloured mark.
fn node_look(status: &str) -> (Color32, &'static str) {
    match status {
        "failure" => (theme::ERROR, "✗"),
        "success" => (theme::SUCCESS, "✓"),
        "running" => (theme::INFO, "●"),
        "skipped" | "stopped" => (theme::FAINT, "–"),
        _ => (theme::FAINT, "○"),
    }
}

/// How a step has gone before, small and quiet, with the details in its hover.
fn track_label(ui: &mut egui::Ui, s: &PlannedStep) {
    let Some(track) = &s.track else {
        return;
    };
    let mut text = format!("{} of {}", track.succeeded, track.runs);
    if let Some(typical) = track.typical_s {
        let _ = write!(text, " · {}", duration_words(typical));
    }
    // Under three in four is worth a second look before approving.
    let color = if track.succeeded * 4 < track.runs * 3 {
        theme::WARN
    } else {
        theme::FAINT
    };
    let mut hover = format!(
        "{} succeeded {} of its last {} runs",
        s.summary, track.succeeded, track.runs
    );
    if let Some(why) = &track.last_failure {
        let _ = write!(hover, "; it last failed because {why}");
    }
    ui.label(RichText::new(text).small().color(color))
        .on_hover_text(hover);
}

/// A plan and its mission: steps with live state, and one action while it runs.
pub fn plan_card(ui: &mut egui::Ui, p: &PlanCard, can_pause: bool, actions: &mut Vec<Action>) {
    let colour = match &p.finished {
        Some((Outcome::Success, ..)) => theme::SUCCESS,
        Some((Outcome::Canceled, ..)) => theme::WARN,
        Some(_) => theme::ERROR,
        None if p.mission.is_some() => theme::INFO,
        None => theme::FAINT,
    };
    theme::status_card(ui, colour, |ui| {
        ui.set_width(ui.available_width());
        ui.horizontal(|ui| {
            ui.label(RichText::new("Plan").small().color(theme::FAINT));
            ui.add(egui::Label::new(RichText::new(&p.intent).strong().size(14.5)).wrap());
        });
        ui.add_space(2.0);
        steps_table(ui, p);
        for c in p.concerns.iter().filter(|c| c.step.is_empty()) {
            ui.horizontal(|ui| {
                ui.small_icon(&icons::WARNING, Some(theme::WARN));
                ui.add(
                    egui::Label::new(
                        RichText::new(unfenced(&c.message))
                            .size(13.0)
                            .color(theme::WARN),
                    )
                    .wrap(),
                );
            });
        }
        ui.add_space(2.0);
        ui.horizontal(|ui| {
            let state = match (&p.finished, p.started) {
                (Some((Outcome::Success, .., secs)), _) => {
                    RichText::new(format!("Done in {}", duration_words(*secs)))
                        .color(theme::SUCCESS)
                }
                (Some((outcome, step, reason, _)), _) => {
                    let at = if step.is_empty() {
                        String::new()
                    } else {
                        format!(" at {step}")
                    };
                    RichText::new(format!("{}{at}: {reason}", capitalise(outcome.as_str()))).color(
                        if *outcome == Outcome::Canceled {
                            theme::WARN
                        } else {
                            theme::ERROR
                        },
                    )
                }
                (None, Some(since)) => {
                    ui.ctx().request_repaint_after(Duration::from_secs(1));
                    let elapsed = duration_words(since.elapsed().as_secs_f64());
                    if p.paused {
                        RichText::new(format!("Paused · started {elapsed} ago")).color(theme::WARN)
                    } else {
                        RichText::new(format!("Running {elapsed}")).color(theme::INFO)
                    }
                }
                (None, None) if p.replaced => {
                    RichText::new("Replaced by an edited plan").color(theme::FAINT)
                }
                (None, None) if p.not_run.is_some() => RichText::new(format!(
                    "Did not run: {}",
                    p.not_run.as_deref().unwrap_or_default()
                ))
                .color(theme::FAINT),
                (None, None) => RichText::new(format!(
                    "Checked · at most {} · waiting to run",
                    duration_words(p.worst_case_s)
                ))
                .color(theme::DIM),
            };
            ui.add(egui::Label::new(state.size(13.0)).wrap());
            if p.mission.is_some() && p.finished.is_none() {
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.add(ReButton::new("Stop").small().secondary()).clicked() {
                        actions.push(Action::Send(Command::StopMission));
                    }
                    let label = if p.paused { "Resume" } else { "Pause" };
                    if can_pause && ui.add(ReButton::new(label).small().secondary()).clicked() {
                        actions.push(Action::Pause(!p.paused));
                    }
                });
            }
        });
        measured_table(ui, &p.measured);
    });
}

/// What was measured over the step that failed: each `what: value` line in two columns, the value
/// wrapping in the rest.
fn measured_table(ui: &mut egui::Ui, lines: &[String]) {
    if lines.is_empty() {
        return;
    }
    ui.add_space(4.0);
    ui.label(RichText::new("Measured").small().color(theme::FAINT));
    for line in lines {
        let line = unfenced(line);
        let (what, value) = line.split_once(": ").unwrap_or(("", &line));
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(
                egui::vec2(MEASURED_WHAT, 0.0),
                Layout::left_to_right(Align::Min).with_main_wrap(true),
                |ui| {
                    ui.set_width(MEASURED_WHAT);
                    let what = RichText::new(capitalise(what)).size(12.5).color(theme::DIM);
                    ui.add(egui::Label::new(what).wrap());
                },
            );
            ui.add(egui::Label::new(RichText::new(value).size(12.5)).wrap());
        });
    }
}

/// `word` with its first letter in capitals, unless it begins with a name such as a model's id,
/// `gemini-3.1-flash-lite`, which is written as it is.
pub fn capitalise(word: &str) -> String {
    let first = word.split_whitespace().next().unwrap_or_default();
    if first
        .chars()
        .any(|c| c.is_ascii_digit() || matches!(c, '-' | '_' | '/' | '.'))
    {
        return word.to_owned();
    }
    let mut c = word.chars();
    c.next()
        .map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}
