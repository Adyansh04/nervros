//! The chat column: the conversation, what is chosen on the map and what can be done with it, and
//! the message field.

use nervros_core::session::Command;
use rerun::external::egui::{
    self, Align, CornerRadius, Frame, Key, Layout, Margin, Modifiers, RichText, Stroke,
};
use serde_json::{Value, json};

use super::mention;
use super::{COMPOSER, Gui, Picked, Tab};
use crate::chat::Action;
use crate::kit::{self, Boxed, Tone};
use crate::talk::Phase;
use crate::{icons, theme};

/// How many saved plans the message field offers.
const SAVED: usize = 4;

impl Gui {
    pub(super) fn chat_panel(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        egui::Panel::bottom("nervros_composer_panel")
            .show_separator_line(false)
            .frame(Frame::new().inner_margin(Margin {
                left: 12,
                right: 12,
                top: 6,
                bottom: 12,
            }))
            .show(ui, |ui| {
                self.picked_box(ui, &mut actions);
                self.composer(ui, &mut actions);
            });
        egui::ScrollArea::vertical()
            .stick_to_bottom(true)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                Frame::new()
                    .inner_margin(Margin::symmetric(13, 12))
                    .show(ui, |ui| {
                        self.chat
                            .show(ui, self.agent.profile.policy.approval_ttl, &mut actions);
                    });
            });
        self.act(ui.ctx(), actions);
    }

    /// The name the world model has for what was picked, and whether it is a thing or a room.
    pub(super) fn picked_name(&self, picked: &Picked) -> (String, &'static str) {
        let live = self.live();
        match picked {
            Picked::Object(id) => {
                let name = live.object_names.get(id);
                let name = name.map_or_else(|| id.clone(), |n| format!("{id} ({n})"));
                (name, "a thing of the world model")
            }
            Picked::Room(id) => {
                let named = |k: &str| {
                    let rooms = live.rooms.as_ref()?["rooms"].as_array()?;
                    let room = rooms.iter().find(|r| r["id"] == id.as_str())?;
                    room[k]
                        .as_str()
                        .filter(|t| !t.is_empty())
                        .map(str::to_owned)
                };
                let name = named("type").or_else(|| named("name"));
                let name = name.map_or_else(|| id.clone(), |n| format!("{id} ({n})"));
                (name, "a room")
            }
            Picked::Point([x, y]) => (format!("the spot at x {x:.2}, y {y:.2}"), "on the map"),
        }
    }

    /// What was chosen, on the map or in a list, and what can be done with it: a walk there to
    /// approve at once, and messages about it filled in for the operator to read and send.
    fn picked_box(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        let Some(picked) = self.picked.borrow().clone() else {
            return;
        };
        let (what, kind) = self.picked_name(&picked);
        let (go, prompts): (Value, Vec<(&str, String)>) = match &picked {
            Picked::Object(id) => (
                walk_to_target(id, &what),
                vec![
                    ("Pick it up", format!("Pick up {what}.")),
                    ("Look at it", format!("Go to {what} and look at it.")),
                    ("What is it?", format!("Tell me about {what}.")),
                    (
                        "Its history",
                        format!("Where was {what} before, and what changed?"),
                    ),
                    (
                        "Keep away",
                        format!("Keep the robot out of the space around {what}."),
                    ),
                ],
            ),
            Picked::Room(id) => (
                walk_to_target(id, &what),
                vec![
                    ("What is in it?", format!("What objects are in {what}?")),
                    ("Look around", format!("Go to {what} and look around.")),
                    ("What changed?", format!("What changed in {what}?")),
                    ("Keep out", format!("Keep the robot out of {what}.")),
                ],
            ),
            Picked::Point([x, y]) => (
                walk_to_point(*x, *y, self.live().pose),
                vec![
                    (
                        "Look there",
                        format!("Turn towards x {x:.2}, y {y:.2} on the map and look."),
                    ),
                    (
                        "Remember it",
                        format!("Remember x {x:.2}, y {y:.2} on the map as the place "),
                    ),
                    (
                        "Keep out",
                        format!("Keep the robot out of 0.5 m around x {x:.2}, y {y:.2}."),
                    ),
                ],
            ),
        };
        let icon = match picked {
            Picked::Object(_) => &icons::MARK,
            Picked::Room(_) => &icons::ROOM,
            Picked::Point(_) => &icons::POINT,
        };
        let title = crate::chat::capitalise(&what);
        let mut clear = false;
        Boxed::new("picked", Tone::Robot, icon, &title)
            .head(|h| h.about(kind).one_row())
            .show(ui, |b| {
                b.body(|ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
                        if ui
                            .add(kit::primary("Go there"))
                            .on_hover_text("Plan the way; you approve it before the robot moves")
                            .clicked()
                        {
                            actions.push(Action::Send(Command::Run {
                                tool: "run_mission".to_owned(),
                                args: go,
                            }));
                        }
                        for (label, text) in prompts {
                            if ui.add(kit::quiet(label)).on_hover_text(&text).clicked() {
                                actions.push(Action::Prefill(text));
                            }
                        }
                        clear = ui.add(kit::quiet("Clear")).clicked();
                    });
                });
            });
        if clear {
            self.picked.replace(None);
        }
        ui.add_space(6.0);
    }

    /// Earlier messages with the arrow keys, Enter to send: what the field's keys do before it
    /// sees them. True when Enter was pressed.
    fn field_keys(&mut self, ui: &egui::Ui, focused: bool) -> bool {
        let browsing = self.input.is_empty() || self.history_pos.is_some();
        let (enter, up, down) = ui.input_mut(|i| {
            if !focused {
                return (false, false, false);
            }
            // consume_key matches an extra Shift too: Shift+Enter must reach the field as a
            // new line, and Shift+arrows select.
            let plain = i.modifiers.is_none();
            let enter = plain && i.consume_key(Modifiers::NONE, Key::Enter);
            let up = plain && browsing && i.consume_key(Modifiers::NONE, Key::ArrowUp);
            let down = plain && browsing && i.consume_key(Modifiers::NONE, Key::ArrowDown);
            (enter, up, down)
        });
        if up {
            let pos = self
                .history_pos
                .unwrap_or(self.history.len())
                .saturating_sub(1);
            if let Some(h) = self.history.get(pos) {
                self.input.clone_from(h);
                self.history_pos = Some(pos);
                cursor_to_end(ui.ctx(), &self.input);
            }
        }
        if down && let Some(pos) = self.history_pos {
            if let Some(h) = self.history.get(pos + 1) {
                self.input.clone_from(h);
                self.history_pos = Some(pos + 1);
                cursor_to_end(ui.ctx(), &self.input);
            } else {
                self.input.clear();
                self.history_pos = None;
            }
        }
        enter
    }

    /// Everything the operator can name with `@`: things, rooms and places.
    fn named(&self) -> Vec<mention::Named> {
        let live = self.live();
        let places = self.agent.places.all();
        mention::all(&live.things, live.rooms.as_deref(), &places)
    }

    fn composer(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        let id = egui::Id::new(COMPOSER);
        let focused = ui.memory(|m| m.has_focus(id));
        // The names first: while they show, the arrows and Enter are theirs.
        let naming = focused
            .then(|| mention::typing(ui.ctx(), id, &self.input))
            .flatten();
        let found = naming
            .as_ref()
            .map(|t| mention::matching(self.named(), &t.words));
        let mut list = found.unwrap_or_default();
        let chosen = kit::steer(ui, &mut self.naming, list.len());
        let mut chosen = chosen.map(|n| list.swap_remove(n));
        let enter = self.field_keys(ui, focused);
        let working = self.chat.turn.is_some();
        let sees = self.agent.tools.iter().any(|t| t == "look");
        let edge = if focused {
            theme::accent()
        } else {
            theme::line()
        };
        let outer = Frame::new()
            .fill(theme::card())
            .stroke(Stroke::new(1.0, edge))
            .corner_radius(CornerRadius::same(theme::RADIUS))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.spacing_mut().item_spacing.y = 0.0;
                if !working && self.input.is_empty() {
                    self.suggestions(ui, actions);
                    kit::divider(ui, theme::line());
                }
                let margin = Margin {
                    left: 12,
                    right: 8,
                    top: 9,
                    bottom: 8,
                };
                Frame::new().inner_margin(margin).show(ui, |ui| {
                    ui.spacing_mut().item_spacing.y = 6.0;
                    if sees {
                        self.attachments.show(ui);
                    }
                    let hint = if working {
                        "Say something while it works: it reads it at its next step"
                    } else {
                        "Message the robot; @ names a thing, a room or a place"
                    };
                    // What the microphone hears, as it is heard: it is sent at the release.
                    let said = self.talk.as_ref().map(crate::talk::Talk::so_far);
                    if let Some(said) = said.filter(|s| !s.is_empty()) {
                        let text = RichText::new(said).size(14.0).color(theme::info());
                        ui.add(egui::Label::new(text).wrap());
                    }
                    let edit = egui::TextEdit::multiline(&mut self.input)
                        .id(id)
                        .hint_text(RichText::new(hint).color(theme::faint()))
                        .desired_rows(2)
                        .desired_width(f32::INFINITY)
                        .frame(Frame::NONE)
                        .margin(Margin::ZERO);
                    ui.add(edit);
                    let picked = self.picked.borrow().clone();
                    if let Some(picked) = picked {
                        let what = self.picked_name(&picked).0;
                        if super::pointing::meant(&self.input, &what).is_some() {
                            super::pointing::meant_label(ui, &what);
                        }
                    }
                    self.composer_row(ui, (sees, working, enter), actions);
                });
            })
            .response;
        if chosen.is_none() {
            let pressed = mention::list(ui.ctx(), outer.rect, &list, self.naming);
            chosen = pressed.map(|n| list.swap_remove(n));
        }
        if let (Some(typed), Some(named)) = (naming, chosen) {
            self.input = mention::put(&self.input, &typed, &named);
            mention::cursor_after(ui.ctx(), id, &typed, &named);
            ui.memory_mut(|m| m.request_focus(id));
            self.light_up(&named);
        }
    }

    /// Ready to press while nothing is typed: the plans kept as buttons, then things to ask.
    fn suggestions(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        let ledger = self.agent.missions.as_ref().and_then(|m| m.ledger());
        let saved = self.records.saved(ledger);
        let saved: Vec<String> = saved.iter().take(SAVED).map(|p| p.name.clone()).collect();
        Frame::new()
            .inner_margin(Margin::symmetric(9, 8))
            .show(ui, |ui| {
                egui::ScrollArea::horizontal()
                    .id_salt("suggestions")
                    .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 6.0;
                            for name in &saved {
                                let text = format!("★ {name}");
                                let hint = "Run this plan; you approve it before the robot moves";
                                let button = kit::quiet(text).corner_radius(13);
                                if ui.add(button).on_hover_text(hint).clicked() {
                                    actions.push(crate::history::run(json!({"template": name})));
                                }
                            }
                            for ask in crate::chat::SUGGESTIONS {
                                if ui.add(kit::quiet(ask).corner_radius(13)).clicked() {
                                    actions.push(Action::Begin(ask.to_owned()));
                                }
                            }
                        });
                    });
            });
    }

    /// Under the field: a picture, talking, the model, how full its context is, and Send, or Stop
    /// while the agent answers.
    fn composer_row(
        &mut self,
        ui: &mut egui::Ui,
        (sees, working, enter): (bool, bool, bool),
        actions: &mut Vec<Action>,
    ) {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 5.0;
            if sees
                && kit::icon_button(ui, &icons::ADD, "Paste a picture")
                    .on_hover_text("From the clipboard, for the agent to look at; or drop one here")
                    .clicked()
            {
                self.attachments.paste(ui.ctx());
            }
            if sees {
                let point = kit::icon_button(ui, &icons::POINT, "Point at something");
                super::keys::mark(ui.ctx(), point.rect, "Ctrl+Shift+O");
                let hint = "Draw around something in a camera's picture and say \"this one\"";
                if point.on_hover_text(hint).clicked() {
                    self.point_at();
                }
            }
            self.talk_button(ui, actions);
            let model = self.model_name();
            let model = kit::quiet(model).fill(egui::Color32::TRANSPARENT);
            if ui.add(model).on_hover_text("Models and quotas").clicked() {
                self.open_tab(Tab::Agent);
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let has_text = !self.input.trim().is_empty();
                if working && !has_text {
                    if ui
                        .add(kit::quiet("Stop"))
                        .on_hover_text("Stops the reply (Esc)")
                        .clicked()
                    {
                        actions.push(Action::Send(Command::StopGeneration));
                    }
                } else {
                    let hint = "Enter sends; Shift+Enter adds a line";
                    let send = ui
                        .add_enabled(has_text, kit::primary("Send"))
                        .on_hover_text(hint);
                    super::keys::mark(ui.ctx(), send.rect, "Enter");
                    if has_text && (enter || send.clicked()) {
                        actions.push(Action::Say(
                            std::mem::take(&mut self.input).trim().to_owned(),
                        ));
                    }
                }
                if let Some((used, window)) = self.chat.context {
                    let full = used * 100 / window.max(1);
                    let ink = if full >= 75 {
                        theme::warn()
                    } else {
                        theme::dim()
                    };
                    let text = format!("{full} % of {}", crate::chat::thousands(window));
                    ui.add(egui::Label::new(RichText::new(text).size(12.0).color(ink)).truncate());
                }
            });
        });
    }

    /// Hold to talk, by the button or Ctrl+M, when the profile names a speech node: what it heard
    /// is sent as a typed message is.
    fn talk_button(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        let Some(talk) = &mut self.talk else {
            return;
        };
        let button = match talk.phase() {
            Phase::Idle => kit::quiet("Talk"),
            Phase::Listening => kit::primary("Listening"),
            Phase::Hearing => kit::quiet("Hearing"),
        };
        let button = ui
            .add(button)
            .on_hover_text("Hold to speak to the robot and release to send; or hold Ctrl+M");
        super::keys::mark(ui.ctx(), button.rect, "Ctrl+M");
        let held = button.is_pointer_button_down_on() || crate::talk::key_held(ui.ctx());
        match talk.follow(ui.ctx(), held) {
            Some(Ok(words)) => actions.push(Action::Say(words)),
            Some(Err(why)) => self
                .chat
                .items
                .push(crate::chat::Item::Notice(format!("Voice: {why}"))),
            None => {}
        }
    }
}

/// A plan that walks to a room or an object of the world model.
pub(super) fn walk_to_target(id: &str, what: &str) -> Value {
    serde_json::json!({
        "intent": format!("go to {what}"),
        "steps": [{"skill": "GoToPlace", "args": [{"name": "place", "value": id}]}]
    })
}

/// A plan that walks to a point on the map, facing the way it walked from where it stands.
pub(super) fn walk_to_point(x: f32, y: f32, from: Option<crate::robot::Pose>) -> Value {
    let (x, y) = (f64::from(x), f64::from(y));
    let yaw = from.map_or(0.0, |(fx, fy, heading)| {
        if (x - fx).hypot(y - fy) < 0.05 {
            heading
        } else {
            (y - fy).atan2(x - fx)
        }
    });
    serde_json::json!({
        "intent": format!("go to x {x:.2}, y {y:.2}"),
        "steps": [{"skill": "GoToPose", "args": [
            {"name": "station", "value": format!("{x:.2};{y:.2};{yaw:.3}")}
        ]}]
    })
}

/// Puts the composer's cursor after `text`, which was filled in for the operator to type onto:
/// left where it was, what they typed went in front of it.
pub(super) fn cursor_to_end(ctx: &egui::Context, text: &str) {
    let id = egui::Id::new(COMPOSER);
    let mut state = egui::TextEdit::load_state(ctx, id).unwrap_or_default();
    let end = egui::text::CCursor::new(text.chars().count());
    state
        .cursor
        .set_char_range(Some(egui::text::CCursorRange::one(end)));
    state.store(ctx, id);
}
