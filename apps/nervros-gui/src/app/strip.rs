//! The strip under the views: the mission over time, the agent's log, how the map grows, plots in
//! a box each, the robot's topics, and the last picture the agent looked at. Over it a bar of the
//! session's time, to look back at any moment of it.

use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use nervros_viz::signals::{Group as Of, Series};
use rerun::external::egui::{
    self, Align, Align2, Color32, CornerRadius, Layout, Pos2, Rect, RichText, Sense, Stroke,
    StrokeKind, WidgetInfo, WidgetType, pos2, vec2,
};

use super::Gui;
use crate::chat::Action;
use crate::kit::{self, Step, Tone};
use crate::{clock, icons, theme};

/// The strip's height: at first, and what it can be pulled to.
pub(super) const HEIGHT: f32 = 232.0;
pub(super) const HEIGHTS: std::ops::RangeInclusive<f32> = 130.0..=520.0;
const HEAD: f32 = 34.0;
/// The time bar's height, and how much of the session it shows at most, seconds.
const TIME_BAR: f32 = 28.0;
const SHOWN_S: f64 = 3600.0;
/// How much time a plot shows, seconds.
const PLOT_S: f64 = 120.0;
/// Points of a curve at most: about one for each two pixels.
const CURVE: usize = 240;

/// What the strip shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Tab {
    Mission,
    Agent,
    Exploring,
    Plots,
    Topics,
    Look,
}

impl Tab {
    pub(crate) const ALL: [(Self, &'static str); 6] = [
        (Self::Mission, "Steps in time"),
        (Self::Agent, "Agent log"),
        (Self::Exploring, "Exploring"),
        (Self::Plots, "Plots"),
        (Self::Topics, "Topics"),
        (Self::Look, "Pictures"),
    ];
}

/// Seconds since 1970.
fn secs(at: SystemTime) -> f64 {
    at.duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

fn time(at_s: f64) -> SystemTime {
    UNIX_EPOCH + Duration::try_from_secs_f64(at_s.max(0.0)).unwrap_or_default()
}

/// A colour for the `n`th curve, no two neighbours alike.
fn curve_colour(n: usize) -> Color32 {
    let all = [
        Tone::Info,
        Tone::Warn,
        Tone::Good,
        Tone::Mind,
        Tone::Robot,
        Tone::Kept,
        Tone::Bad,
    ];
    all[n % all.len()].colour()
}

/// A value as people read it, with as many digits as say something.
fn value(v: f32) -> String {
    let size = v.abs();
    // What rounds to nothing has no sign.
    let v = if size < 0.005 { 0.0 } else { v };
    if size >= 100.0 || (v.fract().abs() < 1e-4 && size >= 10.0) {
        format!("{v:.0}")
    } else if size >= 10.0 {
        format!("{v:.1}")
    } else {
        format!("{v:.2}")
    }
}

/// What the operator looks for among the topics.
#[derive(Debug, Default)]
pub(super) struct TopicSearch {
    words: String,
    /// The field gets the keyboard once it shows.
    starts: bool,
}

impl TopicSearch {
    pub(super) fn start(&mut self) {
        self.starts = true;
    }
}

impl Gui {
    /// Shows a tab of the strip, and the strip with it.
    pub(crate) fn open_strip(&mut self, tab: Tab) {
        self.strip = tab;
        self.strip_open = true;
    }

    /// A plot the agent started comes forward and keeps the strip while it draws; a mission that
    /// starts shows its steps, unless a plot was asked for.
    pub(super) fn strip_follows(&mut self, event: &nervros_core::session::Event) {
        use nervros_core::session::Event;
        match event {
            Event::Plot { for_s, .. } => {
                self.plots_until = Some(Instant::now() + Duration::from_secs(*for_s));
                self.open_strip(Tab::Plots);
            }
            Event::MissionStarted { .. } => {
                let plotting = self.plots_until.is_some_and(|until| Instant::now() < until);
                if !plotting {
                    self.strip = Tab::Mission;
                }
            }
            _ => {}
        }
    }

    pub(super) fn strip(&mut self, ui: &mut egui::Ui) {
        ui.spacing_mut().item_spacing.y = 0.0;
        self.time_bar(ui);
        kit::divider(ui, theme::line());
        self.strip_tabs(ui);
        kit::divider(ui, theme::line());
        // Only while it shows are the robot's topics read.
        self.bridge.topics.open(self.strip == Tab::Topics);
        kit::within(ui, |ui| {
            let inside = ui.max_rect().shrink2(vec2(11.0, 9.0));
            let ui = &mut ui.new_child(egui::UiBuilder::new().max_rect(inside));
            match self.strip {
                Tab::Mission => self.steps_in_time(ui),
                Tab::Agent => self.timeline.slim(ui),
                Tab::Exploring => self.plots(ui, &[Of::Exploring]),
                Tab::Plots => self.plots(ui, &[Of::Asked, Of::Robot]),
                Tab::Topics => self.topics(ui),
                Tab::Look => self.pictures(ui),
            }
        });
    }

    fn strip_tabs(&mut self, ui: &mut egui::Ui) {
        let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), HEAD), Sense::hover());
        let place = egui::UiBuilder::new()
            .max_rect(rect.shrink2(vec2(6.0, 0.0)))
            .layout(Layout::left_to_right(Align::Center));
        let mut ui = ui.new_child(place);
        ui.spacing_mut().item_spacing.x = 0.0;
        // What only an operator reads stays away from an audience.
        let hidden = |tab: Tab| theme::presenting() && matches!(tab, Tab::Agent | Tab::Topics);
        let tabs: Vec<_> = Tab::ALL
            .into_iter()
            .filter(|(tab, _)| !hidden(*tab))
            .collect();
        let names: Vec<_> = tabs
            .iter()
            .map(|(tab, name)| {
                let on = self.strip == *tab;
                let font = if on {
                    theme::bold(13.0)
                } else {
                    theme::body(13.0)
                };
                ui.painter()
                    .layout_no_wrap((*name).to_owned(), font, theme::text())
            })
            .collect();
        // Closer together in a narrow window, so that the last one is still whole.
        let taken: f32 = names.iter().map(|n| n.size().x).sum();
        #[expect(clippy::cast_precision_loss, reason = "six tabs")]
        let spare = (ui.available_width() - 34.0 - taken) / tabs.len().max(1) as f32;
        let apart = spare.clamp(6.0, 20.0);
        for ((tab, name), text) in tabs.into_iter().zip(names) {
            let on = self.strip == tab;
            let size = vec2(text.size().x + apart, HEAD);
            let (at, response) = ui.allocate_exact_size(size, Sense::click());
            response.widget_info(|| WidgetInfo::selected(WidgetType::Button, true, on, name));
            let ink = if on || response.hovered() {
                theme::text()
            } else {
                theme::dim()
            };
            let left = at.center() - text.size() / 2.0;
            ui.painter()
                .galley_with_override_text_color(left, text, ink);
            if on {
                let line = Rect::from_min_max(
                    pos2(at.left() + apart * 0.4, at.bottom() - 2.0),
                    pos2(at.right() - apart * 0.4, at.bottom()),
                );
                ui.painter().rect_filled(line, 1, theme::accent());
            }
            if response.clicked() {
                self.strip = tab;
                if tab == Tab::Topics {
                    self.topic_search.start();
                }
            }
        }
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let hide = kit::icon_button(ui, &icons::DOWN, "Hide the strip");
            super::keys::mark(ui.ctx(), hide.rect, "Ctrl+Shift+J");
            if hide.clicked() {
                self.strip_open = false;
            }
        });
    }

    /// The session's time from left to right with a mark for what happened; pressed or dragged,
    /// the views, the plots and the talk show that moment.
    fn time_bar(&mut self, ui: &mut egui::Ui) {
        let size = vec2(ui.available_width(), TIME_BAR);
        let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
        let now = nervros_core::now_s();
        let from = secs(self.began).max(now - SHOWN_S).min(now - 30.0);
        let live = self.viewing.is_none();
        let word = if live { "Live" } else { "Back to live" };
        let ink = if live { theme::good() } else { Color32::WHITE };
        let text = ui
            .painter()
            .layout_no_wrap(word.to_owned(), theme::bold(12.0), ink);
        let button = Rect::from_min_size(
            rect.min + vec2(7.0, 4.0),
            vec2(text.size().x + 26.0, TIME_BAR - 8.0),
        );
        let pressed = ui.interact(button, ui.id().with("live"), Sense::click());
        pressed.widget_info(|| WidgetInfo::labeled(WidgetType::Button, !live, word));
        let painter = ui.painter();
        let (fill, dot) = if live {
            (theme::card(), theme::good())
        } else {
            (theme::accent(), Color32::WHITE)
        };
        painter.rect_filled(button, 6, fill);
        painter.circle_filled(pos2(button.left() + 10.0, button.center().y), 3.5, dot);
        let at = pos2(
            button.left() + 18.0,
            button.center().y - text.size().y / 2.0,
        );
        painter.galley(at, text, ink);
        let track = Rect::from_min_max(
            pos2(button.right() + 14.0, rect.top()),
            pos2(rect.right() - 74.0, rect.bottom()),
        );
        let x = |at_s: f64| {
            #[expect(clippy::cast_possible_truncation, reason = "a share of 1")]
            let share = ((at_s - from) / (now - from)).clamp(0.0, 1.0) as f32;
            track.left() + share * track.width()
        };
        let y = track.center().y;
        painter.hline(track.x_range(), y, Stroke::new(3.0, theme::line()));
        let shown = self.viewing.map_or(now, secs);
        painter.hline(
            track.left()..=x(shown),
            y,
            Stroke::new(3.0, theme::mix(theme::accent(), theme::line(), 0.7)),
        );
        for (at_s, colour) in self.timeline.marks() {
            if at_s >= from {
                painter.vline(x(at_s), y - 6.0..=y + 6.0, Stroke::new(2.0, colour));
            }
        }
        painter.circle_filled(pos2(x(shown), y), 5.5, theme::text());
        let label = clock::second(time(shown));
        let right = pos2(rect.right() - 10.0, y);
        painter.text(
            right,
            Align2::RIGHT_CENTER,
            label,
            theme::body(12.0),
            theme::dim(),
        );
        let drag = ui.interact(track, ui.id().with("time"), Sense::click_and_drag());
        drag.widget_info(|| WidgetInfo::slider(true, shown, "Time"));
        let hovered = drag.hover_pos().or_else(|| drag.interact_pointer_pos());
        let at_s = |p: Pos2| {
            let share = ((p.x - track.left()) / track.width()).clamp(0.0, 1.0);
            from + f64::from(share) * (now - from)
        };
        if let Some(p) = hovered {
            let near = self.timeline.near(at_s(p), (now - from) / 80.0);
            let when = clock::second(time(at_s(p)));
            let text = near.map_or_else(|| when.clone(), |what| format!("{when}  {what}"));
            drag.clone().on_hover_text_at_pointer(text);
        }
        if (drag.clicked() || drag.dragged())
            && let Some(p) = drag.interact_pointer_pos()
        {
            // The right end is now, however long the session is.
            if p.x >= track.right() - 2.0 {
                self.follow_live();
            } else {
                self.show_at(time(at_s(p)));
            }
        }
        if pressed.clicked() && !live {
            self.follow_live();
        }
    }

    /// Each step of the newest plan as a bar where it ran, or where it would.
    fn steps_in_time(&mut self, ui: &mut egui::Ui) {
        let Some(p) = self.chat.latest_plan() else {
            kit::empty(
                ui,
                "A mission's steps show here in time, from when it is planned.",
            );
            return;
        };
        let rows = p.lanes();
        let total = rows.iter().map(|r| r.to_s).fold(1.0, f64::max);
        let names = 190.0_f32.min(ui.available_width() * 0.34);
        egui::ScrollArea::vertical().show(ui, |ui| {
            for (n, row) in rows.iter().enumerate() {
                let size = vec2(ui.available_width(), 31.0);
                let (rect, response) = ui.allocate_exact_size(size, Sense::hover());
                if !ui.is_rect_visible(rect) {
                    continue;
                }
                let y = rect.center().y;
                let colour = row.state.tone().colour();
                let painter = ui.painter();
                painter.circle_filled(pos2(rect.left() + 8.0, y), 4.5, colour);
                let name = kit::job(&[(&row.name, theme::body(13.0), theme::text())]);
                let name = kit::cut(ui, name, names - 26.0, 1);
                let at = pos2(rect.left() + 20.0, y - name.size().y / 2.0);
                painter.galley(at, name, theme::text());
                let track = Rect::from_min_max(
                    pos2(rect.left() + names, rect.top() + 4.0),
                    pos2(rect.right(), rect.bottom() - 4.0),
                );
                #[expect(clippy::cast_possible_truncation, reason = "a share of 1")]
                let x = |s: f64| track.left() + (s / total).clamp(0.0, 1.0) as f32 * track.width();
                let bar = Rect::from_min_max(
                    pos2(x(row.from_s), track.top()),
                    pos2(x(row.to_s).max(x(row.from_s) + 4.0), track.bottom()),
                );
                let (fill, edge) = match row.state {
                    Step::Waiting => (theme::card(), theme::line()),
                    _ => (theme::mix(colour, theme::card(), 0.32), colour),
                };
                let line = Stroke::new(1.0, edge);
                painter.rect(bar, CornerRadius::same(5), fill, line, StrokeKind::Inside);
                let took = nervros_core::duration_words(row.to_s - row.from_s);
                let text = painter.layout_no_wrap(took, theme::body(12.0), theme::text());
                if text.size().x + 14.0 < bar.width() {
                    let at = pos2(bar.left() + 8.0, y - text.size().y / 2.0);
                    painter.galley(at, text, theme::text());
                }
                if n + 1 < rows.len() {
                    painter.hline(
                        rect.x_range(),
                        rect.bottom(),
                        Stroke::new(1.0, theme::line()),
                    );
                }
                response.on_hover_text(&row.about);
            }
        });
    }

    /// The numbers of these groups, a box for each: its curve, what it is now or was at the moment
    /// looked at, and the range it had.
    fn plots(&self, ui: &mut egui::Ui, groups: &[Of]) {
        let now = nervros_core::now_s();
        let (to, cursor) = self.viewing.map_or((now, None), |at| {
            let at = secs(at);
            ((at + PLOT_S / 4.0).min(now), Some(at))
        });
        let from = to - PLOT_S;
        let mut any = false;
        egui::ScrollArea::vertical().show(ui, |ui| {
            for group in groups {
                self.bridge.signals.read(*group, |all| {
                    if all.is_empty() {
                        return;
                    }
                    any = true;
                    // What the robot does before how its cameras send.
                    let mut all = all.to_vec();
                    all.sort_by_key(|s| s.unit == "Hz");
                    plot_grid(ui, &all, (from, to), cursor);
                });
            }
        });
        if !any {
            let what = match groups.first() {
                Some(Of::Exploring) => {
                    "How much of the building was seen, its rooms and what is in them show here \
                     as the map grows."
                }
                _ => "Ask the agent to plot a value, such as \"plot the battery's voltage\".",
            };
            kit::empty(ui, what);
        }
        // Moving curves ten times a second would redraw the viewer as often.
        if self.viewing.is_none() {
            ui.ctx().request_repaint_after(Duration::from_millis(500));
        }
    }

    /// Every topic of the robot: what it carries, how often it comes, and one press to draw it.
    fn topics(&mut self, ui: &mut egui::Ui) {
        let all = self.bridge.topics.all();
        ui.horizontal(|ui| {
            let width = 260.0_f32.min(ui.available_width() * 0.5);
            ui.allocate_ui(vec2(width, 26.0), |ui| {
                let id = egui::Id::new("nervros_topic_search");
                let search = &mut self.topic_search;
                let field = kit::field(ui, id, "Find a topic or a type", &mut search.words);
                if std::mem::take(&mut search.starts) {
                    field.request_focus();
                }
            });
            let count = format!("{} topics", all.len());
            ui.label(RichText::new(count).size(12.5).color(theme::dim()));
        });
        ui.add_space(6.0);
        let words = self.topic_search.words.to_lowercase();
        let found: Vec<_> = all
            .iter()
            .filter(|t| {
                t.name.to_lowercase().contains(&words) || t.msg_type.to_lowercase().contains(&words)
            })
            .collect();
        if found.is_empty() {
            let text = if all.is_empty() {
                "Reading the robot's graph."
            } else {
                "No topic has these words in its name or type."
            };
            kit::empty(ui, text);
            return;
        }
        let mut pressed = None;
        let mut on_screen = Vec::new();
        egui::ScrollArea::vertical().show_rows(ui, 28.0, found.len(), |ui, rows| {
            ui.spacing_mut().item_spacing.y = 0.0;
            for topic in &found[rows] {
                on_screen.push(topic.name.clone());
                let rate = self.bridge.topics.rate(&topic.name);
                let drawn = self.bridge.layers.of_topic(&topic.name);
                let can = self.bridge.can_draw(&topic.msg_type);
                if topic_row(ui, topic, rate.as_ref(), (can, drawn)) {
                    pressed = Some((*topic).clone());
                }
            }
        });
        self.bridge.topics.want(on_screen);
        if let Some(topic) = pressed {
            self.draw_topic(&topic);
        }
    }

    /// The pictures the agent looked at this session, the newest large with what it said of it.
    fn pictures(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        self.looks.show(ui, &self.chat, &mut actions);
        for action in &actions {
            if let Action::ShowAt(at) = action {
                self.show_at(*at);
                return;
            }
        }
        self.act(ui.ctx(), actions);
    }
}

/// The boxes of `all`, as many side by side as fit.
fn plot_grid(ui: &mut egui::Ui, all: &[&Series], (from, to): (f64, f64), cursor: Option<f64>) {
    const GAP: f32 = 9.0;
    const LEAST: f32 = 190.0;
    let width = ui.available_width();
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "a handful of boxes"
    )]
    let fit = (((width + GAP) / (LEAST + GAP)) as usize).max(1);
    let across = fit.min(all.len());
    #[expect(clippy::cast_precision_loss, reason = "a handful of boxes")]
    let each = (width - GAP * (across as f32 - 1.0)) / across as f32;
    let one_row = all.len() <= across;
    let height = if one_row {
        ui.available_height().clamp(96.0, 260.0)
    } else {
        128.0
    };
    for (r, row) in all.chunks(across).enumerate() {
        let (rect, _) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
        let mut x = rect.left();
        for (c, series) in row.iter().enumerate() {
            let at = Rect::from_min_size(pos2(x, rect.top()), vec2(each, height));
            x += each + GAP;
            if ui.is_rect_visible(at) {
                plot_box(
                    ui,
                    at,
                    series,
                    curve_colour(r * across + c),
                    (from, to),
                    cursor,
                );
            }
        }
        ui.add_space(GAP);
    }
}

fn plot_box(
    ui: &egui::Ui,
    rect: Rect,
    series: &Series,
    colour: Color32,
    (from, to): (f64, f64),
    cursor: Option<f64>,
) {
    let painter = ui.painter();
    let line = Stroke::new(1.0, theme::line());
    let corners = CornerRadius::same(theme::RADIUS - 1);
    painter.rect(rect, corners, theme::card(), line, StrokeKind::Inside);
    let curve = series.between(from, to, CURVE);
    let (low, high) = curve
        .iter()
        .fold((f32::MAX, f32::MIN), |(l, h), p| (l.min(p.1), h.max(p.1)));
    let shown = cursor.map_or_else(|| series.last(), |at| series.at(at));
    let top = rect.top() + 16.0;
    let dot = Rect::from_center_size(pos2(rect.left() + 14.0, top), vec2(9.0, 9.0));
    painter.rect_filled(dot, 3, colour);
    let words = shown.map_or_else(|| "none".to_owned(), value);
    let unit = kit::job(&[
        (&words, theme::bold(17.0), theme::text()),
        (" ", theme::body(12.0), theme::dim()),
        (&series.unit, theme::body(12.0), theme::dim()),
    ]);
    let unit = kit::cut(ui, unit, rect.width() * 0.6, 1);
    let at = pos2(
        rect.right() - 10.0 - unit.size().x,
        top - unit.size().y / 2.0,
    );
    let room = at.x - rect.left() - 32.0;
    painter.galley(at, unit, theme::text());
    let name = kit::job(&[(&series.name, theme::body(12.5), theme::dim())]);
    let name = kit::cut(ui, name, room, 1);
    let at = pos2(rect.left() + 25.0, top - name.size().y / 2.0);
    painter.galley(at, name, theme::dim());
    let foot = rect.bottom() - 21.0;
    painter.hline(rect.x_range(), foot, line);
    let y = foot + 10.5;
    let small = theme::body(11.0);
    if low <= high {
        let range = format!("{} to {}", value(low), value(high));
        let left = pos2(rect.left() + 10.0, y);
        painter.text(
            left,
            Align2::LEFT_CENTER,
            range,
            small.clone(),
            theme::dim(),
        );
    }
    let right = pos2(rect.right() - 10.0, y);
    painter.text(right, Align2::RIGHT_CENTER, "2 min", small, theme::dim());
    let inside = Rect::from_min_max(
        pos2(rect.left() + 1.0, rect.top() + 33.0),
        pos2(rect.right() - 1.0, foot - 1.0),
    );
    let margin = room_about(low, high);
    kit::points_at(ui, inside, &curve, [low - margin, high + margin], colour);
    if let Some(cursor) = cursor {
        #[expect(clippy::cast_possible_truncation, reason = "a share of 1")]
        let share = ((cursor - from) / (to - from)).clamp(0.0, 1.0) as f32;
        let x = inside.left() + share * inside.width();
        painter.vline(x, inside.y_range(), Stroke::new(1.5, theme::text()));
    }
}

/// How much room a curve from `low` to `high` has under and over it. One that hardly moves, as the
/// noise of a robot that stands, stays a nearly flat line rather than fill its box.
fn room_about(low: f32, high: f32) -> f32 {
    /// The least a box spans: some twenty times the last digit it is told with.
    const SPAN: f32 = 0.2;
    let span = SPAN.max(high.abs().max(low.abs()) * 0.04);
    ((high - low) * 0.08).max((span - (high - low)) / 2.0)
}

/// One topic in a line: its name and type, how often it comes and how much, and whether it is
/// drawn. True when it was pressed.
fn topic_row(
    ui: &mut egui::Ui,
    topic: &nervros_viz::topics::Topic,
    rate: Option<&nervros_viz::topics::Rate>,
    (can, drawn): (bool, Option<bool>),
) -> bool {
    let size = vec2(ui.available_width(), 28.0);
    let (rect, response) = ui.allocate_exact_size(size, Sense::click());
    let state = match (can, drawn) {
        (false, _) => "no drawing",
        (true, Some(true)) => "drawn",
        (true, Some(false)) => "off",
        (true, None) => "draw it",
    };
    let name = format!("{}: {state}", topic.name);
    response.widget_info(|| WidgetInfo::labeled(WidgetType::Button, can, &name));
    let painter = ui.painter();
    if response.hovered() {
        painter.rect_filled(rect, 5, theme::card());
    }
    let y = rect.center().y;
    let left = |x: f32, text: &str, font, ink, room: f32| {
        let text = kit::cut(ui, kit::job(&[(text, font, ink)]), room, 1);
        painter.galley(pos2(x, y - text.size().y / 2.0), text, ink);
    };
    let width = rect.width();
    let names = width * 0.36;
    left(
        rect.left() + 8.0,
        &topic.name,
        theme::body(13.0),
        theme::text(),
        names - 16.0,
    );
    let types = (width - names - 300.0).max(60.0);
    let short = topic.msg_type.replace("/msg/", "/");
    left(
        rect.left() + names,
        &short,
        theme::mono(11.5),
        theme::dim(),
        types - 10.0,
    );
    let mut x = rect.left() + names + types;
    if let Some(rate) = rate {
        let hz = if rate.hz() > 0.0 {
            format!("{} Hz", value(rate.hz()))
        } else {
            "quiet".to_owned()
        };
        left(x, &hz, theme::bold(12.5), theme::text(), 62.0);
        let curve: Vec<f32> = rate.per_second.iter().copied().collect();
        let most = curve.iter().copied().fold(1.0, f32::max);
        let at = Rect::from_min_size(pos2(x + 66.0, rect.top() + 5.0), vec2(78.0, 18.0));
        kit::curve_at(ui, at, &curve, [0.0, most * 1.1], theme::info());
        #[expect(clippy::cast_precision_loss, reason = "shown to one decimal")]
        let kb = rate.bytes as f64 / 1000.0;
        let size = if kb >= 1000.0 {
            format!("{:.1} MB/s", kb / 1000.0)
        } else {
            format!("{kb:.1} kB/s")
        };
        left(x + 152.0, &size, theme::body(12.0), theme::dim(), 74.0);
    }
    x = rect.right() - 74.0;
    let (ink, font) = match (can, drawn) {
        (false, _) => (theme::faint(), theme::body(12.0)),
        (true, Some(true)) => (theme::good(), theme::bold(12.0)),
        (true, Some(false)) => (theme::dim(), theme::body(12.0)),
        (true, None) => (theme::info(), theme::bold(12.0)),
    };
    left(x, state, font, ink, 70.0);
    let hover = if can {
        "Draw it in the 3D view, or turn that off; the Layers tab lists it"
    } else {
        "Nothing in this type has a place on the map; ask the agent to plot one of its fields"
    };
    response.on_hover_text(hover).clicked() && can
}
