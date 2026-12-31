//! Jobs: a robot program, a search or a patrol the operator approved once, with what it may
//! do, its latest lines and how it ended.

use std::collections::VecDeque;

use nervros_core::job::{JobInfo, JobKind, JobState};
use rerun::external::egui::{self, RichText};
use serde_json::Value;

use super::Action;
use crate::kit::{self, Boxed, Tone};
use crate::{icons, theme};

/// Lines of its log a card keeps; the rest are in the session log.
const LINES: usize = 8;

/// A job, updated as it runs.
#[derive(Debug, Clone)]
pub struct JobCard {
    pub(super) job: JobInfo,
    lines: VecDeque<String>,
}

impl JobCard {
    pub(super) fn new(job: JobInfo) -> Self {
        Self {
            job,
            lines: VecDeque::new(),
        }
    }

    /// Notes a line of what it did.
    pub(super) fn log(&mut self, line: &str) {
        if self.lines.len() == LINES {
            self.lines.pop_front();
        }
        self.lines.push_back(line.to_owned());
    }

    /// Whether the job still runs.
    pub(super) fn running(&self) -> bool {
        self.job.state == JobState::Running
    }

    /// Takes the job as it ended.
    pub(super) fn ended(&mut self, job: &JobInfo) {
        self.job = job.clone();
    }
}

/// The box: what kind of job, what for, what it may do, its latest lines, and Stop while it runs.
pub(super) fn job_card(ui: &mut egui::Ui, card: &JobCard, actions: &mut Vec<Action>) {
    let job = &card.job;
    let (tone, state) = match job.state {
        JobState::Running => (Tone::Info, "running"),
        JobState::Done => (Tone::Good, "done"),
        JobState::Failed => (Tone::Bad, "failed"),
        JobState::Stopped => (Tone::Plain, "stopped"),
        JobState::TimedOut => (Tone::Warn, "out of time"),
    };
    let (kind, icon) = match job.kind {
        JobKind::Program => ("Program", &icons::PROGRAM),
        JobKind::Search => ("Search", &icons::SEARCH),
        JobKind::Patrol => ("Patrol", &icons::WALK),
    };
    let title = format!("{kind}: {}", job.name);
    let allows = if job.allows.is_empty() {
        String::new()
    } else {
        format!("It {}", job.allows)
    };
    Boxed::new(("job", &job.id), tone, icon, &title)
        .head(|h| h.about(allows).right(&job.id).chip(state, tone))
        .show(ui, |b| {
            if !card.lines.is_empty() || !job.summary.is_empty() {
                b.body(|ui| {
                    if !card.lines.is_empty() {
                        kit::well(ui, |ui| {
                            ui.spacing_mut().item_spacing.y = 4.0;
                            for line in &card.lines {
                                let line = crate::audience::words(line);
                                let text = RichText::new(line).monospace().color(theme::dim());
                                ui.add(egui::Label::new(text).wrap());
                            }
                        });
                    }
                    if !job.summary.is_empty() {
                        // The result is what the box is for.
                        let result = readable(&job.summary);
                        let result = theme::title(crate::audience::words(&result), 13.5);
                        ui.add(egui::Label::new(result).wrap());
                    }
                });
            }
            if job.state == JobState::Running {
                b.foot(|ui| {
                    let stop = kit::quiet("Stop");
                    if ui.add(stop).on_hover_text("End this job").clicked() {
                        actions.push(Action::StopJob(job.id.clone()));
                    }
                });
            }
        });
}

/// A job's result as the operator reads it: a program's counts by room read "bedroom 2 ·
/// kitchen 4", a list its items; anything else as the job said it.
pub(crate) fn readable(summary: &str) -> String {
    let flat = |v: &Value| !v.is_object() && !v.is_array();
    let text = |v: &Value| v.as_str().map_or_else(|| v.to_string(), str::to_owned);
    match serde_json::from_str::<Value>(summary) {
        Ok(Value::Object(map)) if !map.is_empty() && map.values().all(flat) => map
            .iter()
            .map(|(k, v)| format!("{k} {}", text(v)))
            .collect::<Vec<_>>()
            .join(" · "),
        Ok(Value::Array(items)) if !items.is_empty() && items.iter().all(flat) => {
            items.iter().map(text).collect::<Vec<_>>().join(", ")
        }
        _ => summary.to_owned(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_programs_counts_read_as_words() {
        assert_eq!(
            readable(r#"{"bedroom":2,"living room":3}"#),
            "bedroom 2 · living room 3"
        );
        assert_eq!(readable(r#"["O1","O7"]"#), "O1, O7");
        assert_eq!(readable("found keys at R2"), "found keys at R2");
        assert_eq!(
            readable(r#"[{"id":"O1"}]"#),
            r#"[{"id":"O1"}]"#,
            "nested stays as it is"
        );
    }
}
