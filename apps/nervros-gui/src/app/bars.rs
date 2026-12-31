//! The bars above and below: what the robot does now, how it and what it needs are, arming, the
//! view menu, pause and stop; and under the window the session's numbers.

use std::fmt::Write as _;
use std::time::{Duration, SystemTime};

use nervros_core::mission::plan::PlannedStep;
use nervros_core::providers::router::{Need, Router};
use nervros_core::providers::{ModelConfig, Role};
use nervros_core::session::Command;
use rerun::external::egui::{
    self, Align, Color32, CornerRadius, Layout, Rect, RichText, Sense, Stroke, StrokeKind,
    WidgetInfo, WidgetType, pos2, vec2,
};
use rerun::external::re_memory;
use rerun::external::re_ui::UiExt as _;

use super::{Gui, PAUSE_HINT, STOP_HINT, Tab};
use crate::kit::{self, Tone};
use crate::theme;

/// The height of the boxes in the top bar.
const MODULE: f32 = 46.0;
/// How wide the box that says what the robot does may grow.
const DOING: f32 = 340.0;

/// What the robot does now, for the top bar.
pub(super) struct Doing {
    pub(super) tone: Tone,
    pub(super) title: String,
    pub(super) about: String,
    /// The plan's steps as one bar, while there is a plan.
    bar: Vec<(f32, Tone, f32)>,
}

/// One fact about what the robot needs: its name, its value, how it stands, and the tab that
/// says more.
struct Cell {
    name: &'static str,
    value: String,
    tone: Tone,
    tab: Tab,
    hover: String,
}

impl Gui {
    pub(super) fn top_bar(&mut self, ui: &mut egui::Ui) {
        // With the viewer drawing the window's decorations, its top bar is hidden and its window
        // buttons and drag handle with it; ours has them instead.
        let window_chrome = self.viewer.app_options().custom_window_decorations;
        let all = ui.max_rect();
        if window_chrome {
            let bar = ui.interact(all, ui.id().with("drag"), Sense::click());
            if bar.double_clicked() {
                let maximized = ui.input(|i| i.viewport().maximized.unwrap_or(false));
                ui.send_viewport_cmd(egui::ViewportCommand::Maximized(!maximized));
            } else if bar.is_pointer_button_down_on() {
                ui.send_viewport_cmd(egui::ViewportCommand::StartDrag);
            }
        }
        // The controls first, from the right: what is left of the width is for the rest.
        let place = egui::UiBuilder::new()
            .id_salt("controls")
            .max_rect(all)
            .layout(Layout::right_to_left(Align::Center));
        let mut right = ui.new_child(place);
        if window_chrome {
            right.native_window_buttons_ui();
        }
        self.controls(&mut right);
        let end = right.min_rect().left() - 12.0;
        let mut x = all.left();
        let mut take = |width: f32| {
            let min = pos2(x, all.center().y - MODULE / 2.0);
            let rect = Rect::from_min_size(min, vec2(width.min(end - x).max(0.0), MODULE));
            x = rect.right() + 9.0;
            rect
        };
        self.name_module(ui, take(178.0));
        let doing = self.doing();
        let room = end - all.left() - 178.0 - 18.0;
        // The state gives way last: a narrow window drops facts before words.
        let state = take(DOING.min(room));
        self.doing_module(ui, state, &doing);
        let rest = room - state.width();
        // Before an audience the graph, the model and what it costs are nobody's concern.
        if rest > 90.0 && !self.presenting {
            self.facts_module(ui, take(rest));
        }
    }

    /// The robot's name under the app's.
    fn name_module(&self, ui: &egui::Ui, rect: Rect) {
        module(ui, rect, None);
        let name = &self.agent.profile.robot.name;
        let at = rect.min + vec2(12.0, 5.0);
        let painter = ui.painter().with_clip_rect(rect.shrink(4.0));
        let ink = theme::text();
        painter.text(
            at,
            egui::Align2::LEFT_TOP,
            "NervROS",
            theme::bold(16.0),
            ink,
        );
        let text = kit::job(&[(name, theme::body(12.0), theme::dim())]);
        let text = kit::cut(ui, text, rect.width() - 24.0, 1);
        painter.galley(at + vec2(0.0, 20.0), text, theme::dim());
        ui.interact(rect, ui.id().with("robot name"), Sense::hover())
            .on_hover_text(name);
    }

    /// What the robot does or waits for, first what wants the operator.
    pub(super) fn doing(&self) -> Doing {
        let plan = self.chat.latest_plan();
        let bar = plan.map(crate::chat::plan_bar).unwrap_or_default();
        let intent = plan.map_or_else(String::new, |p| crate::chat::capitalise(p.intent()));
        let now = |tone, title: &str, about: String, bar| Doing {
            tone,
            title: crate::audience::words(title).into_owned(),
            about: crate::audience::words(&about).into_owned(),
            bar,
        };
        if self.stopping() {
            return now(Tone::Warn, "Stopping", intent, bar);
        }
        if let Some(a) = self.chat.pending().next() {
            let what = if plan.is_some_and(|p| self.chat.asks_for(p).is_some()) {
                intent
            } else {
                crate::chat::capitalise(&a.tool().replace('_', " "))
            };
            return now(Tone::Warn, "Waits for your approval", what, bar);
        }
        if let Some(question) = self.chat.open_question() {
            let text = question.to_owned();
            return now(Tone::Info, "Waits for your answer", text, Vec::new());
        }
        if let Some(p) = plan.filter(|p| p.running()) {
            let title = p.step_now().map_or_else(
                || "At work".to_owned(),
                |s: &PlannedStep| crate::chat::step_title(s),
            );
            let (at, of) = p.place();
            let about = format!("Step {at} of {of}: {intent}");
            return if p.paused() {
                now(
                    Tone::Warn,
                    "Paused",
                    format!("{title}, step {at} of {of}"),
                    bar,
                )
            } else {
                now(Tone::Info, &title, about, bar)
            };
        }
        let jobs = self.agent.jobs.list();
        let running = nervros_core::job::JobState::Running;
        if let Some(job) = jobs.iter().find(|j| j.state == running) {
            let kind = crate::chat::capitalise(job.kind.as_str());
            return now(
                Tone::Info,
                &job.name,
                format!("{kind} {}", job.id),
                Vec::new(),
            );
        }
        if self.mission_running() {
            let about = "Started outside this window".to_owned();
            return now(Tone::Info, "A mission runs", about, Vec::new());
        }
        if self.chat.turn.is_some() {
            let about = "The agent is at work".to_owned();
            return now(Tone::Info, "Thinking", about, Vec::new());
        }
        match plan.and_then(|p| p.ended().map(|(tone, word)| (p, tone, word))) {
            Some((_, tone, word)) => now(tone, &word, intent, bar),
            None if self.agent.guard.armed() => {
                now(Tone::Good, "Ready", "Nothing runs".to_owned(), Vec::new())
            }
            None => {
                let about = "The agent looks and answers, and moves nothing".to_owned();
                now(Tone::Plain, "Observing", about, Vec::new())
            }
        }
    }

    fn doing_module(&mut self, ui: &egui::Ui, rect: Rect, doing: &Doing) {
        module(ui, rect, Some(doing.tone));
        let colour = doing.tone.colour();
        let y = rect.center().y;
        let painter = ui.painter();
        painter.circle_filled(pos2(rect.left() + 17.0, y), 5.0, colour);
        let bar = if doing.bar.is_empty() { 0.0 } else { 88.0 };
        let left = rect.left() + 32.0;
        let room = rect.right() - left - 12.0 - if bar > 0.0 { bar + 12.0 } else { 0.0 };
        let title = kit::job(&[(&doing.title, theme::bold(14.0), theme::text())]);
        let title = kit::cut(ui, title, room, 1);
        let about = kit::job(&[(&doing.about, theme::body(12.0), theme::dim())]);
        let about = kit::cut(ui, about, room, 1);
        painter.galley(pos2(left, rect.top() + 5.0), title, theme::text());
        painter.galley(pos2(left, rect.top() + 25.0), about, theme::dim());
        if bar > 0.0 {
            let at = Rect::from_min_size(pos2(rect.right() - bar - 12.0, y - 3.0), vec2(bar, 6.0));
            kit::segments_at(ui, at, &doing.bar);
        }
        let response = ui.interact(rect, ui.id().with("doing"), Sense::click());
        let name = format!("{}: {}", doing.title, doing.about);
        response.widget_info(|| WidgetInfo::labeled(WidgetType::Button, true, &name));
        let hover = if doing.about.is_empty() {
            "Open the mission"
        } else {
            &doing.about
        };
        if response.on_hover_text(hover).clicked() {
            let waits = self.chat.pending().count() > 0;
            self.open_tab(if waits { Tab::Approvals } else { Tab::Mission });
        }
    }

    /// What the robot and the agent need, and how each stands.
    fn facts(&self) -> Vec<Cell> {
        let (topics, executor, battery) = {
            let live = self.live();
            (
                live.topics,
                live.executor.is_some(),
                live.battery.as_deref().and_then(crate::robot::charge),
            )
        };
        let mut cells = Vec::with_capacity(5);
        let (value, tone) = match topics {
            Some(n) if n > 2 => (format!("{n} topics"), Tone::Good),
            Some(_) => ("empty graph".to_owned(), Tone::Bad),
            None => ("connecting".to_owned(), Tone::Warn),
        };
        cells.push(Cell {
            name: "ROS",
            value,
            tone,
            tab: Tab::Doctor,
            hover: "Topics in the robot's graph".to_owned(),
        });
        if self.agent.profile.mission.is_some() {
            let (value, tone) = if executor {
                ("online", Tone::Good)
            } else {
                ("offline", Tone::Warn)
            };
            cells.push(Cell {
                name: "Executor",
                value: value.to_owned(),
                tone,
                tab: Tab::Robot,
                hover: "What runs the robot's missions".to_owned(),
            });
        }
        let (model, quota) = self.model_status();
        cells.push(Cell {
            name: "Model",
            value: model.clone(),
            tone: Tone::Info,
            tab: Tab::Agent,
            hover: format!("{model}, {quota}"),
        });
        if let Some(percent) = battery {
            let tone = if percent < 20.0 {
                Tone::Bad
            } else if percent < 40.0 {
                Tone::Warn
            } else {
                Tone::Good
            };
            cells.push(Cell {
                name: "Battery",
                value: format!("{percent:.0} %"),
                tone,
                tab: Tab::Robot,
                hover: "The robot's battery".to_owned(),
            });
        }
        if let Some((text, warn)) = spend_chip(&self.agent.llm.router().spend()) {
            cells.push(Cell {
                name: "Spent",
                value: text,
                tone: if warn { Tone::Warn } else { Tone::Good },
                tab: Tab::Agent,
                hover: "Of the budgets in models.toml".to_owned(),
            });
        }
        cells
    }

    /// The facts side by side, as many as fit whole.
    fn facts_module(&mut self, ui: &egui::Ui, room: Rect) {
        let painter = ui.painter();
        let mut width = 0.0;
        let mut shown = Vec::new();
        for cell in self.facts() {
            let name =
                painter.layout_no_wrap(cell.name.to_owned(), theme::body(11.5), theme::dim());
            let value =
                painter.layout_no_wrap(cell.value.clone(), theme::bold(13.0), theme::text());
            let wide = name.size().x.max(value.size().x + 13.0) + 26.0;
            if width + wide > room.width() {
                break;
            }
            shown.push((width, wide, name, value, cell));
            width += wide;
        }
        if shown.is_empty() {
            return;
        }
        let rect = Rect::from_min_size(room.min, vec2(width, MODULE));
        module(ui, rect, None);
        let mut open = None;
        for (n, (at, wide, name, value, cell)) in shown.into_iter().enumerate() {
            let area = Rect::from_min_size(rect.min + vec2(at, 0.0), vec2(wide, MODULE));
            let response = ui.interact(area, ui.id().with(("fact", cell.name)), Sense::click());
            let said = format!("{}: {}", cell.name, cell.value);
            response.widget_info(|| WidgetInfo::labeled(WidgetType::Button, true, &said));
            if response.hovered() {
                painter.rect_filled(area.shrink(1.0), theme::RADIUS - 1, theme::head());
            }
            if n > 0 {
                let line = Stroke::new(1.0, theme::line());
                painter.vline(area.left(), area.y_range().shrink(1.0), line);
            }
            let left = area.left() + 13.0;
            painter.galley(pos2(left, area.top() + 7.0), name, theme::dim());
            let y = area.top() + 23.0;
            painter.circle_filled(pos2(left + 3.5, y + 8.0), 3.5, cell.tone.colour());
            painter.galley(pos2(left + 13.0, y), value, theme::text());
            if response.on_hover_text(&cell.hover).clicked() {
                open = Some(cell.tab);
            }
        }
        if let Some(tab) = open {
            self.open_tab(tab);
        }
    }

    /// Right to left: stop, pause, the view menu, arming, and the way back from an earlier moment
    /// or run.
    fn controls(&mut self, ui: &mut egui::Ui) {
        ui.spacing_mut().item_spacing.x = 8.0;
        let size = vec2(0.0, 36.0);
        let corners = CornerRadius::same(theme::RADIUS);
        let stop = RichText::new(self.stop_label())
            .font(theme::bold(13.5))
            .color(Color32::WHITE);
        let stop = egui::Button::new(stop)
            .fill(theme::STOP)
            .stroke(Stroke::NONE)
            .corner_radius(corners)
            .min_size(size);
        let stop = ui.add(stop);
        super::keys::mark(ui.ctx(), stop.rect, "Ctrl+Shift+S");
        if stop.on_hover_text(STOP_HINT).clicked() {
            self.send(Command::StopMission);
        }
        let can_pause = self
            .agent
            .profile
            .mission
            .as_ref()
            .is_some_and(|m| m.pause.is_some());
        if can_pause && self.mission_running() {
            let paused = self.mission_paused();
            let label = if paused { "Resume" } else { "Pause" };
            let pause = kit::quiet(label).corner_radius(corners).min_size(size);
            if ui.add(pause).on_hover_text(PAUSE_HINT).clicked() {
                self.pause(!paused, "button");
            }
        }
        self.view_menu(ui, size);
        self.arm_switch(ui);
        if let Some(review) = &mut self.review {
            let hint = format!(
                "The site report: every {}'s verdict, label and defects",
                review.noun()
            );
            if ui.add(kit::quiet("Report")).on_hover_text(hint).clicked() {
                review.open_report();
            }
            if let Some(name) = review.recorded() {
                let back = kit::primary(format!("Recorded run {name}, back to the newest"));
                if ui.add(back).clicked() {
                    review.follow_newest();
                }
            }
        }
        // The time bar has this button too, while the strip shows.
        if let Some(at) = self.viewing.filter(|_| !self.strip_open) {
            let ago = crate::sessions::ago(nervros_core::unix_secs(at));
            if ui
                .add(kit::primary("Back to live"))
                .on_hover_text(format!("The views show how it was {ago}"))
                .clicked()
            {
                self.follow_live();
            }
        }
    }

    fn arm_switch(&mut self, ui: &mut egui::Ui) {
        let armed = self.agent.guard.armed();
        let (label, ink) = if armed {
            ("Armed", theme::text())
        } else {
            ("Observing", theme::dim())
        };
        let text = ui
            .painter()
            .layout_no_wrap(label.to_owned(), theme::bold(13.5), ink);
        let size = vec2(text.size().x + 46.0, 36.0);
        let (rect, response) = ui.allocate_exact_size(size, Sense::click());
        response.widget_info(|| WidgetInfo::selected(WidgetType::Checkbox, true, armed, "Arm"));
        kit::lever_at(ui, pos2(rect.left() + 5.0, rect.center().y), armed);
        let at = pos2(rect.left() + 41.0, rect.center().y - text.size().y / 2.0);
        ui.painter().galley(at, text, ink);
        let hint = "Armed, the agent may move the robot once you approve; observing, it only looks";
        if response
            .on_hover_cursor(egui::CursorIcon::PointingHand)
            .on_hover_text(hint)
            .clicked()
        {
            self.send(if armed { Command::Disarm } else { Command::Arm });
        }
    }

    /// The model answering now, and its quota for today.
    fn model_status(&self) -> (String, String) {
        let router = self.agent.llm.router();
        let now = SystemTime::now();
        let need = Need {
            tools: true,
            ..Need::default()
        };
        let id = self.chat.model.clone().or_else(|| {
            let (take, _) = router.candidates(Role::Routine, need, now);
            take.first().map(|m| m.id.clone())
        });
        let Some(id) = id else {
            return ("no model".to_owned(), "none usable".to_owned());
        };
        let quota = router
            .config()
            .model(&id)
            .map(|m| quota(router, m, now))
            .unwrap_or_default();
        (id, quota)
    }

    /// The model that answers now, by its id.
    pub(super) fn model_name(&self) -> String {
        self.model_status().0
    }

    /// The line under the panels.
    pub(super) fn status(&self, ui: &mut egui::Ui) {
        egui::Panel::bottom("nervros_status")
            .show_separator_line(false)
            .frame(
                egui::Frame::new()
                    .fill(theme::gap())
                    .inner_margin(egui::Margin::symmetric(theme::GAP + 6, 5)),
            )
            .show(ui, |ui| {
                theme::apply(ui);
                self.status_bar(ui);
            });
    }

    /// What is written beside the robot on the map: how fast it goes, its charge, what it holds,
    /// and the values asked to be plotted.
    pub(super) fn words_beside(&self) {
        if !self.bridge.layers.shown(nervros_viz::BESIDE_LAYER) {
            return;
        }
        let mut words = Vec::new();
        self.bridge
            .signals
            .read(nervros_viz::signals::Group::Robot, |all| {
                let speed = all
                    .iter()
                    .find(|s| s.name == "Speed")
                    .and_then(|s| s.last());
                if let Some(speed) = speed.filter(|v| *v >= 0.05) {
                    words.push(format!("{speed:.1} m/s"));
                }
            });
        let live = self.live();
        if let Some(charge) = live.battery.as_deref().and_then(crate::robot::charge) {
            words.push(format!("{charge:.0} %"));
        }
        if let Some(state) = &live.executor {
            let hands = self.agent.profile.hands();
            let held = hands.all(state).filter(|(_, what)| !what.is_empty());
            words.extend(held.map(|(_, what)| format!("holds {}", live.held(&what))));
        }
        drop(live);
        self.bridge
            .signals
            .read(nervros_viz::signals::Group::Asked, |all| {
                let last = |s: &&nervros_viz::signals::Series| {
                    let value = s.last()?;
                    // One that is no longer read says nothing of now.
                    (s.since()? < 2.0).then(|| format!("{} {value:.1} {}", s.name, s.unit))
                };
                words.extend(all.iter().filter_map(last).map(|w| w.trim_end().to_owned()));
            });
        self.bridge.beside(&words.join("  "));
    }

    pub(super) fn status_bar(&self, ui: &mut egui::Ui) {
        let item = |s: String| RichText::new(s).small().color(theme::dim());
        ui.horizontal_centered(|ui| {
            ui.spacing_mut().item_spacing.x = 18.0;
            match self.chat.turn {
                Some(since) => {
                    let text = format!("Working {} s", since.elapsed().as_secs());
                    ui.label(RichText::new(text).small().color(theme::info()));
                }
                None if self.mission_running() => {
                    ui.label(
                        RichText::new("Mission running")
                            .small()
                            .color(theme::info()),
                    );
                }
                None => {
                    ui.label(item("Idle".to_owned()));
                }
            }
            ui.label(item(format!("{} tools", self.agent.tools.len())));
            if let Some((used, window)) = self.chat.context {
                let mut text = format!(
                    "Context {} / {}",
                    crate::chat::thousands(used),
                    crate::chat::thousands(window)
                );
                if self.chat.condensed > 0 {
                    let _ = write!(text, " · condensed {}×", self.chat.condensed);
                }
                // Past three quarters a compaction is near; past the window, a request fails.
                let full = used.saturating_mul(4) >= window.saturating_mul(3);
                let colour = if full { theme::warn() } else { theme::dim() };
                ui.label(RichText::new(text).small().color(colour))
                    .on_hover_text(
                        "Tokens the latest request took. As the model's window fills, older turns \
                         are condensed on their own; /compact condenses the conversation now",
                    );
            }
            let spent = self.chat.spent;
            if spent.calls > 0 {
                let cached = spent.cached_tokens * 100 / spent.input_tokens.max(1);
                ui.label(item(format!("{} calls · {cached}% cached", spent.calls)))
                    .on_hover_text(format!(
                        "Model calls this session: {} tokens in, {} of them read from the model's \
                         prompt cache, {} out, {:.0} s waiting",
                        crate::chat::thousands(spent.input_tokens),
                        crate::chat::thousands(spent.cached_tokens),
                        crate::chat::thousands(spent.output_tokens),
                        Duration::from_millis(spent.ms).as_secs_f64(),
                    ));
            }
            if let Some(bytes) = re_memory::MemoryUse::capture().counted {
                #[expect(clippy::cast_precision_loss, reason = "shown to one decimal")]
                let gb = bytes as f64 / 1e9;
                ui.label(item(format!("Memory {gb:.1} GB")));
            }
            if self.settings.now.meter {
                self.frames.show(ui);
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                // The file's name tells sessions apart; the hover says where it is.
                let name = self.log_path.file_name().map_or_else(
                    || self.log_path.display().to_string(),
                    |n| n.to_string_lossy().into_owned(),
                );
                ui.label(item(format!("Log {name}")))
                    .on_hover_text(self.log_path.display().to_string());
            });
        });
    }
}

/// How long frames take, for the frame meter.
#[derive(Debug, Default)]
pub(super) struct Meter {
    /// All of each of the last frames, ms: the window's, the viewer's and what egui makes of them.
    all: std::collections::VecDeque<f32>,
    began: Option<std::time::Instant>,
    viewer: f32,
    /// The window's own part of the last frame, ms.
    own: f32,
}

/// How many frames the meter's curve shows.
const FRAMES: usize = 120;

fn ms(d: Duration) -> f32 {
    d.as_secs_f32() * 1000.0
}

impl Meter {
    /// A frame begins; `last` is how long the one before took, seconds, with what egui made of it.
    pub(super) fn begin(&mut self, last: Option<f32>) {
        let last = last.map_or(self.own + self.viewer, |s| s * 1000.0);
        if last > 0.0 {
            if self.all.len() == FRAMES {
                self.all.pop_front();
            }
            self.all.push_back(last);
        }
        self.viewer = 0.0;
        self.began = Some(std::time::Instant::now());
    }

    pub(super) fn viewer(&mut self, took: Duration) {
        self.viewer = ms(took);
    }

    /// The window's own part of the last frame and the viewer's, ms.
    #[cfg(test)]
    pub(super) fn parts(&self) -> (f32, f32) {
        (self.own, self.viewer)
    }

    pub(super) fn end(&mut self) {
        if let Some(began) = self.began.take() {
            self.own = (ms(began.elapsed()) - self.viewer).max(0.0);
        }
    }

    fn show(&self, ui: &mut egui::Ui) {
        let Some(last) = self.all.back() else {
            return;
        };
        let (rect, _) = ui.allocate_exact_size(vec2(96.0, 16.0), Sense::hover());
        let curve: Vec<f32> = self.all.iter().copied().collect();
        let worst = curve.iter().copied().fold(0.0, f32::max);
        // The top is one frame of a 30 Hz picture, or the worst when that is slower.
        kit::curve_at(ui, rect, &curve, [0.0, worst.max(33.3)], theme::info());
        let text = format!(
            "Frame {last:.1} ms, window {:.1}, slowest {worst:.0}",
            self.own
        );
        let ink = if worst > 33.3 {
            theme::warn()
        } else {
            theme::dim()
        };
        ui.label(RichText::new(text).small().color(ink))
            .on_hover_text(
                "How long the last frame took, the part of it that is this window without the 3D \
             views, and the slowest of the last 120",
            );
    }
}

/// Today's use against the tightest daily limit: the shared pool's if the model is in one.
pub(super) fn quota(router: &Router, m: &ModelConfig, now: SystemTime) -> String {
    if m.privacy.local {
        return "local".to_owned();
    }
    if let Some(name) = m.limits.pool.as_deref()
        && let Some(pool) = router.config().pools.get(name)
    {
        return format!("{}/{} today", router.used_today(name, now), pool.rpd);
    }
    let used = router.used_today(&m.id, now);
    m.limits.rpd.map_or_else(
        || format!("{used} today"),
        |rpd| format!("{used}/{rpd} today"),
    )
}

/// The spend chip's text, every budget summed ("$4.55 of $30.00"), and whether it warns: once any
/// budget is 80 % spent. None without a budget.
fn spend_chip(budgets: &[(String, f64, f64)]) -> Option<(String, bool)> {
    if budgets.is_empty() {
        return None;
    }
    let (spent, budget) = budgets
        .iter()
        .fold((0.0, 0.0), |(s, b), (_, spent, usd)| (s + spent, b + usd));
    let warn = budgets
        .iter()
        .any(|(_, spent, usd)| *usd > 0.0 && *spent >= 0.8 * usd);
    Some((format!("${spent:.2} of ${budget:.2}"), warn))
}

/// A box of the top bar, tinted when it has a state.
fn module(ui: &egui::Ui, rect: Rect, tone: Option<Tone>) {
    let (fill, edge) = tone.map_or((theme::card(), theme::line()), |t| {
        (
            theme::mix(t.colour(), theme::card(), 0.12),
            theme::mix(t.colour(), theme::line(), 0.5),
        )
    });
    ui.painter().rect(
        rect,
        CornerRadius::same(theme::RADIUS),
        fill,
        Stroke::new(1.0, edge),
        StrokeKind::Inside,
    );
}

#[cfg(test)]
mod tests {
    use super::spend_chip;

    #[test]
    fn the_spend_chip_sums_the_budgets_and_warns_past_80_percent() {
        assert_eq!(spend_chip(&[]), None);
        let fine = [("a".to_owned(), 4.55, 15.0), ("b".to_owned(), 0.0, 15.0)];
        assert_eq!(
            spend_chip(&fine),
            Some(("$4.55 of $30.00".to_owned(), false))
        );
        let near = [("a".to_owned(), 12.0, 15.0), ("b".to_owned(), 0.0, 15.0)];
        assert_eq!(
            spend_chip(&near),
            Some(("$12.00 of $30.00".to_owned(), true))
        );
    }
}
