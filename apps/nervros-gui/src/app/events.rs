//! The Events tab: the session's events as a timeline to read, each a line in words with its kind,
//! the raw event in its hover.

use std::time::SystemTime;

use nervros_core::session::Event;
use rerun::external::egui::{self, Color32, CornerRadius, RichText, Stroke};
use serde_json::Value;

use crate::kit::{self, Head, Lead};
use crate::{clock, theme};

/// What a line is about, for the filter and its colour.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Group {
    #[default]
    All,
    Missions,
    Tools,
    Model,
    Problems,
}

impl Group {
    const SHOWN: [(Self, &'static str); 5] = [
        (Self::All, "All"),
        (Self::Missions, "Missions"),
        (Self::Tools, "Tools"),
        (Self::Model, "Model"),
        (Self::Problems, "Problems"),
    ];
}

/// The events the time bar marks, by kind, besides every problem.
const MARKED: [&str; 7] = [
    "user",
    "mission planned",
    "mission started",
    "mission finished",
    "approval requested",
    "job started",
    "job finished",
];
/// How many events the tab keeps.
const KEPT: usize = 500;
/// How many of the latest minutes show open.
const OPEN: usize = 3;
/// How many of a minute's events show as dots in its header.
const DOTS: usize = 8;
/// The width the kinds of events take.
const KINDS: f32 = 118.0;

/// The tab's state: the lines, newest first, which of them show, and each checked plan's name
/// by its hash, for the line its mission starts.
#[derive(Debug, Default)]
pub struct Events {
    lines: std::collections::VecDeque<Logged>,
    filter: Group,
    plans: std::collections::HashMap<String, String>,
}

impl Events {
    /// Keeps `event`'s line, if it has one.
    pub fn push(&mut self, event: &Event) {
        let Some(mut line) = Logged::of(event) else {
            return;
        };
        match event {
            Event::MissionPlanned { hash, intent, .. } => {
                self.plans.insert(hash.clone(), intent.clone());
            }
            Event::MissionStarted { hash, .. } => {
                if let Some(intent) = self.plans.get(hash) {
                    line.summary = format!("started \"{intent}\"");
                }
            }
            _ => {}
        }
        if self.lines.len() == KEPT {
            self.lines.pop_back();
        }
        self.lines.push_front(line);
    }

    /// What the time bar marks: missions, problems and what the operator said, as their time and
    /// colour.
    pub fn marks(&self) -> impl Iterator<Item = (f64, Color32)> + '_ {
        let marked = |l: &&Logged| l.problem || MARKED.contains(&l.kind.as_str());
        self.lines.iter().filter(marked).map(|l| {
            (
                l.at_s,
                if l.kind == "user" {
                    theme::accent()
                } else {
                    l.colour()
                },
            )
        })
    }

    /// What happened nearest to `at_s`, no more than `within` seconds away.
    pub fn near(&self, at_s: f64, within: f64) -> Option<String> {
        let away = |l: &&Logged| (l.at_s - at_s).abs();
        let nearest = self
            .lines
            .iter()
            .filter(|l| away(l) <= within && (l.problem || MARKED.contains(&l.kind.as_str())))
            .min_by(|a, b| away(a).total_cmp(&away(b)))?;
        Some(format!("{}: {}", nearest.kind, short(&nearest.summary, 90)))
    }

    /// Every event in one line, for the strip: only those on screen are laid out.
    pub fn slim(&self, ui: &mut egui::Ui) {
        if self.lines.is_empty() {
            kit::empty(
                ui,
                "What the agent calls and what comes of it shows here, newest first.",
            );
            return;
        }
        let height = 24.0;
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_rows(ui, height, self.lines.len(), |ui, rows| {
                ui.spacing_mut().item_spacing.y = 0.0;
                for line in self.lines.range(rows) {
                    slim_line(ui, height, line);
                }
            });
    }

    /// The tab: the filter, then the events.
    pub fn show(&mut self, ui: &mut egui::Ui) {
        tab(ui, self.lines.iter(), &mut self.filter);
    }
}

/// One event as the timeline shows it.
#[derive(Debug, Clone)]
pub struct Logged {
    /// When it arrived, seconds since 1970.
    at_s: f64,
    /// When it arrived, `HH:MM:SS` on the operator's clock.
    at: String,
    kind: String,
    summary: String,
    group: Group,
    problem: bool,
    raw: String,
}

impl Logged {
    /// The line for `event`, or none for one too frequent to read, as a streamed reply's pieces.
    pub fn of(event: &Event) -> Option<Self> {
        let value = serde_json::to_value(event).ok()?;
        let kind = value["kind"].as_str().unwrap_or_default().to_owned();
        // Too frequent, or pictures and drawings the views show: nothing to read.
        if matches!(
            kind.as_str(),
            "reply_delta"
                | "context"
                | "plot"
                | "job_log"
                | "turn_started"
                | "turn_finished"
                | "snapshot"
                | "drawn"
                | "restored"
                | "mission_preview"
        ) {
            return None;
        }
        let (summary, group, problem) = summarise(&kind, &value);
        Some(Self {
            at_s: nervros_core::now_s(),
            at: clock::second(SystemTime::now()),
            kind: kind.replace('_', " "),
            summary,
            group,
            problem,
            raw: serde_json::to_string_pretty(&value).unwrap_or_default(),
        })
    }

    /// The minute it came in, `HH:MM`.
    fn minute(&self) -> &str {
        self.at.get(..5).unwrap_or(&self.at)
    }

    fn shown_in(&self, filter: Group) -> bool {
        match filter {
            Group::All => true,
            Group::Problems => self.problem,
            group => self.group == group,
        }
    }

    fn colour(&self) -> Color32 {
        if self.problem {
            return theme::bad();
        }
        match self.group {
            Group::Missions => theme::info(),
            Group::Tools => theme::robot(),
            Group::Model => theme::dim(),
            Group::All | Group::Problems => theme::faint(),
        }
    }
}

/// An event in words, what it is about, and whether it is a problem.
fn summarise(kind: &str, value: &Value) -> (String, Group, bool) {
    if let Some(words) = mission_words(kind, value).or_else(|| problem_words(kind, value)) {
        return words;
    }
    let text = |k: &str| value[k].as_str().unwrap_or_default().to_owned();
    match kind {
        "user" | "notice" => (text("text"), Group::All, false),
        "steer" => (format!("steer: {}", text("text")), Group::All, false),
        "reply" => (text("text"), Group::Model, false),
        "report" => (text("text"), Group::Missions, false),
        "tool_started" => (
            format!(
                "{} {}",
                text("tool"),
                short(&arguments(&value["args"]), 120)
            ),
            Group::Tools,
            false,
        ),
        "tool_finished" => {
            let status = text("status");
            let message = text("message");
            let failed = matches!(status.as_str(), "failed" | "refused");
            let tail = if message.is_empty() {
                String::new()
            } else {
                format!(": {message}")
            };
            (
                format!("{} {status} in {} ms{tail}", text("tool"), value["ms"]),
                Group::Tools,
                failed,
            )
        }
        "model_call" => (
            format!(
                "{} · {} in, {} out · {} ms",
                text("model"),
                value["input_tokens"],
                value["output_tokens"],
                value["ms"]
            ),
            Group::Model,
            false,
        ),
        "approval_requested" => (
            format!("{} asks: {}", text("tool"), text("reason")),
            Group::All,
            false,
        ),
        "approval_edited" => (format!("edited: {}", text("reason")), Group::All, false),
        "edit_rejected" => (
            format!("edit refused: {}", text("message")),
            Group::All,
            true,
        ),
        "approval_resolved" => (
            if value["approved"].as_bool() == Some(true) {
                "approved".to_owned()
            } else {
                "not approved".to_owned()
            },
            Group::All,
            false,
        ),
        "compacted" => (
            format!(
                "context compacted: {} → {} tokens",
                value["before"], value["after"]
            ),
            Group::Model,
            false,
        ),
        "armed" => (
            if value["armed"].as_bool() == Some(true) {
                "the agent may act".to_owned()
            } else {
                "observe only: the agent may not act".to_owned()
            },
            Group::All,
            false,
        ),
        _ => (String::new(), Group::All, false),
    }
}

/// A mission's or a job's event in words.
fn mission_words(kind: &str, value: &Value) -> Option<(String, Group, bool)> {
    let text = |k: &str| value[k].as_str().unwrap_or_default().to_owned();
    Some(match kind {
        "mission_planned" => (
            format!(
                "planned \"{}\": {} steps",
                text("intent"),
                value["steps"].as_array().map_or(0, Vec::len)
            ),
            Group::Missions,
            false,
        ),
        "mission_started" => (format!("started {}", text("id")), Group::Missions, false),
        "mission_paused" => (
            if value["paused"].as_bool() == Some(true) {
                "paused"
            } else {
                "resumed"
            }
            .to_owned(),
            Group::Missions,
            false,
        ),
        "mission_progress" => (
            format!(
                "{} {} {}",
                text("step"),
                if text("node").is_empty() {
                    String::new()
                } else {
                    format!("· {}", text("node"))
                },
                text("status")
            ),
            Group::Missions,
            text("status") == "failure",
        ),
        "mission_finished" => {
            let outcome = text("outcome");
            let step = text("failed_step");
            let at = if step.is_empty() {
                String::new()
            } else {
                format!(" at {step}")
            };
            (
                format!(
                    "{outcome}{at} after {:.0} s {}",
                    value["elapsed_s"].as_f64().unwrap_or(0.0),
                    text("reason")
                ),
                Group::Missions,
                // A stop is the operator's call, not a problem.
                !matches!(outcome.as_str(), "success" | "canceled"),
            )
        }
        "job_started" | "job_finished" => {
            let job = &value["job"];
            let state = job["state"].as_str().unwrap_or_default();
            (
                format!(
                    "{} {}",
                    job["name"].as_str().unwrap_or_default(),
                    state.replace('_', " ")
                ),
                Group::Tools,
                matches!(state, "failed" | "timed_out"),
            )
        }
        _ => return None,
    })
}

/// An error, an incident or a stop in words.
fn problem_words(kind: &str, value: &Value) -> Option<(String, Group, bool)> {
    let text = |k: &str| value[k].as_str().unwrap_or_default().to_owned();
    Some(match kind {
        "error" => (text("text"), Group::Problems, true),
        "incident" => {
            let i = &value["incident"];
            (
                format!(
                    "{}: {}",
                    i["kind"].as_str().unwrap_or("incident").replace('_', " "),
                    i["trigger"].as_str().unwrap_or_default()
                ),
                Group::Problems,
                true,
            )
        }
        "halted" => (format!("halted: {}", text("reason")), Group::All, false),
        "stopped" => {
            let ok = value["ok"].as_bool() == Some(true);
            (format!("stopped: {}", text("detail")), Group::All, !ok)
        }
        _ => return None,
    })
}

/// A tool's arguments as words: `action: path · place: office_desk_tray`; a plan's hash by its
/// first eight digits.
fn arguments(args: &Value) -> String {
    let hash = |t: &str| t.len() >= 32 && t.chars().all(|c| c.is_ascii_hexdigit());
    match args.as_object() {
        Some(map) => map
            .iter()
            .map(|(k, v)| match v.as_str() {
                Some(text) if hash(text) => format!("{k}: {}…", &text[..8]),
                Some(text) => format!("{k}: {text}"),
                None => format!("{k}: {v}"),
            })
            .collect::<Vec<_>>()
            .join(" · "),
        None => args.to_string(),
    }
}

fn short(text: &str, max: usize) -> String {
    if text.chars().count() <= max {
        return text.to_owned();
    }
    let cut: String = text.chars().take(max).collect();
    format!("{cut}…")
}

/// The tab: the filter, then the events, newest first and a box for each minute.
pub fn tab<'a>(ui: &mut egui::Ui, log: impl Iterator<Item = &'a Logged>, filter: &mut Group) {
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
        ui.spacing_mut().button_padding = egui::vec2(11.0, 3.0);
        for (group, name) in Group::SHOWN {
            let on = *filter == group;
            let ink = if on { theme::text() } else { theme::dim() };
            let (fill, edge) = if on {
                let fill = theme::mix(theme::accent(), theme::card(), 0.3);
                (fill, theme::accent())
            } else {
                (theme::card(), theme::line())
            };
            let chip = egui::Button::new(RichText::new(name).size(12.5).color(ink))
                .fill(fill)
                .stroke(Stroke::new(1.0, edge))
                .corner_radius(CornerRadius::same(13))
                .min_size(egui::vec2(0.0, 26.0));
            if ui.add(chip).clicked() {
                *filter = group;
            }
        }
    });
    let shown: Vec<&Logged> = log.filter(|l| l.shown_in(*filter)).collect();
    if shown.is_empty() {
        kit::empty(
            ui,
            "Nothing here yet: the session's events show as they happen, newest first.",
        );
    }
    for (n, minute) in shown.chunk_by(|a, b| a.minute() == b.minute()).enumerate() {
        minute_box(ui, minute, n);
    }
}

/// The events of one minute: how many, their kinds as dots, and under it each in a line.
fn minute_box(ui: &mut egui::Ui, events: &[&Logged], n: usize) {
    let Some(first) = events.first() else {
        return;
    };
    let head = Head::new(Lead::None, first.minute())
        .size(13.5)
        .count(events.len())
        .dots(events.iter().map(|e| e.colour()).take(DOTS).collect());
    // The latest few open, the rest a click away.
    kit::list_box(
        ui,
        ("minute", first.minute(), events.len() == 1),
        head,
        n < OPEN,
        |ui| {
            for event in events {
                kit::divider(ui, theme::line());
                line(ui, event);
            }
        },
    );
}

/// One event in one row: when, what kind, what it says, the rest on hover.
fn slim_line(ui: &mut egui::Ui, height: f32, event: &Logged) {
    let size = egui::vec2(ui.available_width(), height);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::hover());
    let painter = ui.painter();
    if response.hovered() {
        painter.rect_filled(rect, 4, theme::card());
    }
    let y = rect.center().y;
    let left = egui::Align2::LEFT_CENTER;
    let at = |x: f32| egui::pos2(rect.left() + x, y);
    painter.text(at(4.0), left, &event.at, theme::mono(12.0), theme::faint());
    let colour = event.colour();
    painter.circle_filled(at(78.0), 3.5, colour);
    painter.text(at(88.0), left, &event.kind, theme::bold(12.5), colour);
    let ink = theme::text();
    let said = event.summary.replace('\n', " ");
    let said = kit::job(&[(&said, theme::body(12.5), ink)]);
    let said = kit::cut(ui, said, rect.width() - 216.0, 1);
    painter.galley(at(212.0) - egui::vec2(0.0, said.size().y / 2.0), said, ink);
    response.on_hover_ui(|ui| {
        ui.label(RichText::new(event.raw.as_str()).monospace().size(11.0));
    });
}

/// One event: its kind in its colour, then what it says, and the raw event on hover.
fn line(ui: &mut egui::Ui, event: &Logged) {
    let width = ui.available_width();
    let colour = event.colour();
    let kinds = KINDS.min(width * 0.36);
    let kind = ui
        .painter()
        .layout(event.kind.clone(), theme::bold(12.5), colour, kinds - 22.0);
    let said = short(&event.summary, 280);
    let ink = theme::text();
    let said = ui
        .painter()
        .layout(said, theme::body(12.5), ink, width - kinds - 22.0);
    let height = kind.size().y.max(said.size().y) + 12.0;
    let (rect, response) = ui.allocate_exact_size(egui::vec2(width, height), egui::Sense::hover());
    if !ui.is_rect_visible(rect) {
        return;
    }
    let label = format!("{} {} {}", event.at, event.kind, event.summary);
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Label, true, &label));
    let painter = ui.painter();
    if response.hovered() {
        painter.rect_filled(rect, 0, theme::mix(theme::text(), theme::card(), 0.04));
    }
    let top = rect.min + egui::vec2(11.0, 6.0);
    painter.circle_filled(top + egui::vec2(3.0, 8.0), 3.5, colour);
    painter.galley(top + egui::vec2(13.0, 0.0), kind, colour);
    painter.galley(top + egui::vec2(kinds, 0.0), said, ink);
    response.on_hover_ui(|ui| {
        ui.label(RichText::new(&event.at).size(12.0).color(theme::dim()));
        ui.label(RichText::new(event.raw.as_str()).monospace().size(11.0));
    });
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use rerun::external::egui::{Frame, Margin};

    #[test]
    fn events_read_as_words_and_filter_by_group() {
        let failed = Logged::of(&Event::ToolFinished {
            turn: 1,
            call: 2,
            tool: "nav_check".into(),
            status: nervros_core::tools::Status::Failed,
            message: "no path".into(),
            data: Arc::default(),
            ms: 12,
        })
        .unwrap();
        assert!(
            failed
                .summary
                .starts_with("nav_check failed in 12 ms: no path"),
            "{}",
            failed.summary
        );
        assert!(failed.shown_in(Group::Problems) && failed.shown_in(Group::Tools));
        assert!(!failed.shown_in(Group::Missions));
        assert!(
            Logged::of(&Event::ReplyDelta {
                turn: 1,
                text: "a".into()
            })
            .is_none()
        );
        let error = Logged::of(&Event::Error {
            turn: 1,
            text: "the model did not answer".into(),
        })
        .unwrap();
        assert_eq!(error.summary, "the model did not answer");
        assert!(error.shown_in(Group::Problems));
    }

    #[test]
    fn snapshot_events_tab() {
        let mut events = Events::default();
        for e in [
            Event::User {
                turn: 1,
                text: "Walk through the hallway to the office desk tray".into(),
            },
            Event::ToolStarted {
                turn: 1,
                call: 1,
                tool: "nav_check".into(),
                args: serde_json::json!({"action": "path", "place": "office_desk_tray"}),
            },
            Event::ToolFinished {
                turn: 1,
                call: 1,
                tool: "nav_check".into(),
                status: nervros_core::tools::Status::Succeeded,
                message: String::new(),
                data: Arc::default(),
                ms: 412,
            },
            Event::ToolFinished {
                turn: 1,
                call: 2,
                tool: "geofence".into(),
                status: nervros_core::tools::Status::Failed,
                message: "there is no zone called `hallway`".into(),
                data: Arc::default(),
                ms: 0,
            },
            Event::Notice {
                text: "Armed: the agent may now act".into(),
            },
        ] {
            events.push(&e);
        }
        // The clock's time would differ on every run.
        for line in &mut events.lines {
            line.at = "09:41:07".to_owned();
        }
        let mut harness = crate::testkit::harness(egui::vec2(340.0, 520.0), move |ui| {
            Frame::new()
                .fill(theme::pan())
                .inner_margin(Margin::same(12))
                .show(ui, |ui| events.show(ui));
        });
        harness.run_steps(2);
        harness.fit_contents();
        crate::testkit::compare(
            &mut harness,
            "events_tab",
            &egui_kittest::SnapshotOptions::new(),
        );
    }
}
