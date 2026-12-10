//! The chat column: the conversation, what is picked in the viewer, and the message box.

use nervros_core::session::Command;
use rerun::external::egui;
use rerun::external::egui::{Align, CornerRadius, Frame, Key, Layout, Margin, Modifiers, RichText};
use rerun::external::re_ui::{ReButton, UiExt as _, icons};
use serde_json::Value;

use super::{COMPOSER, Gui, Picked};
use crate::chat::Action;
use crate::talk::Phase;
use crate::theme;

impl Gui {
    pub(super) fn chat_panel(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        egui::Panel::bottom("nervros_composer_panel")
            .frame(Frame::new().inner_margin(Margin {
                left: 0,
                right: 0,
                top: 8,
                bottom: 14,
            }))
            .show(ui, |ui| {
                self.picked_bar(ui, &mut actions);
                self.composer(ui, &mut actions);
            });
        egui::ScrollArea::vertical()
            .stick_to_bottom(true)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.add_space(14.0);
                self.chat
                    .show(ui, self.agent.profile.policy.approval_ttl, &mut actions);
                ui.add_space(8.0);
            });
        self.act(ui.ctx(), actions);
    }

    /// What was clicked in the viewer: a walk there to approve at once, and messages about it
    /// filled in for the operator to read and send.
    fn picked_bar(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        let Some(picked) = self.picked.borrow().clone() else {
            return;
        };
        let (what, go, prompts) = {
            let live = self.live();
            match &picked {
                Picked::Object(id) => {
                    let what = live
                        .object_names
                        .get(id)
                        .map_or_else(|| id.clone(), |n| format!("{id} ({n})"));
                    let prompts = vec![
                        ("What is it?", format!("Tell me about {what}.")),
                        ("Pick it up", format!("Pick up {what}.")),
                    ];
                    (what.clone(), walk_to_target(id, &what), prompts)
                }
                Picked::Room(id) => {
                    let name = live.rooms.as_ref().and_then(|m| {
                        m["rooms"]
                            .as_array()?
                            .iter()
                            .find(|r| r["id"] == id.as_str())
                            .and_then(|r| {
                                r["type"]
                                    .as_str()
                                    .filter(|t| !t.is_empty())
                                    .or_else(|| r["name"].as_str())
                                    .filter(|n| !n.is_empty())
                                    .map(str::to_owned)
                            })
                    });
                    let what = name.map_or_else(|| id.clone(), |n| format!("{id} ({n})"));
                    let prompts = vec![("What is in it?", format!("What objects are in {what}?"))];
                    (what.clone(), walk_to_target(id, &what), prompts)
                }
                Picked::Point([x, y]) => {
                    let what = format!("x {x:.2}, y {y:.2} on the map");
                    (what, walk_to_point(*x, *y, live.pose), Vec::new())
                }
            }
        };
        theme::card()
            .inner_margin(Margin::symmetric(10, 6))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                // What is selected and its clear button on one line: wrapped in with the actions,
                // the button would end up alone on a second.
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Selected").small().color(theme::FAINT));
                    ui.label(RichText::new(what).strong());
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if ui
                            .small_icon_button(&icons::CLOSE_SMALL, "Clear the selection")
                            .on_hover_text("Clear the selection")
                            .clicked()
                        {
                            self.picked.replace(None);
                        }
                    });
                });
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add(ReButton::new("Go there").small().blue())
                        .on_hover_text("Plan the walk now; you approve it before the robot moves")
                        .clicked()
                    {
                        actions.push(Action::Send(Command::Run {
                            tool: "run_mission".to_owned(),
                            args: go,
                        }));
                    }
                    for (label, text) in prompts {
                        if ui.add(ReButton::new(label).small().secondary()).clicked() {
                            actions.push(Action::Prefill(text));
                        }
                    }
                });
            });
        ui.add_space(6.0);
    }

    fn composer(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        let id = egui::Id::new(COMPOSER);
        let focused = ui.memory(|m| m.has_focus(id));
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
        let working = self.chat.turn.is_some();
        let sees = self.agent.tools.iter().any(|t| t == "look");
        if sees {
            self.attachments.show(ui);
        }
        let edge = if focused {
            theme::ACCENT
        } else {
            theme::BORDER
        };
        Frame::new()
            .fill(theme::SURFACE)
            .stroke(egui::Stroke::new(1.0, edge))
            .corner_radius(CornerRadius::same(12))
            .inner_margin(Margin {
                left: 12,
                right: 8,
                top: 10,
                bottom: 8,
            })
            .show(ui, |ui| {
                let hint = if working {
                    "Say something while it works: it reads it at its next step"
                } else {
                    "Message the robot"
                };
                let edit = egui::TextEdit::multiline(&mut self.input)
                    .id(id)
                    .hint_text(RichText::new(hint).color(theme::FAINT))
                    .desired_rows(2)
                    .desired_width(f32::INFINITY)
                    .frame(Frame::NONE)
                    .margin(Margin::ZERO);
                ui.add(edit);
                self.composer_row(ui, (sees, working, enter), actions);
            });
    }

    /// Under the field: paste an image, the keys, and Send, or Stop while the agent answers.
    fn composer_row(
        &mut self,
        ui: &mut egui::Ui,
        (sees, working, enter): (bool, bool, bool),
        actions: &mut Vec<Action>,
    ) {
        // The buttons first, from the right, so a narrow column cuts the keys short, not them;
        // in one row, which the layouts centre in.
        ui.horizontal(|ui| {
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let has_text = !self.input.trim().is_empty();
                if working && !has_text {
                    if ui
                        .add(ReButton::new("Stop").small().secondary())
                        .on_hover_text("Stops the reply (Esc)")
                        .clicked()
                    {
                        actions.push(Action::Send(Command::StopGeneration));
                    }
                } else {
                    let send = ui.add_enabled(has_text, ReButton::new("Send").small().blue());
                    if has_text && (enter || send.clicked()) {
                        actions.push(Action::Say(
                            std::mem::take(&mut self.input).trim().to_owned(),
                        ));
                    }
                }
                self.talk_button(ui, actions);
                ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                    if sees
                        && ui
                            .small_icon_button(&icons::ADD, "Paste an image")
                            .on_hover_text(
                                "Paste an image from the clipboard for the agent to look at; or \
                                 drop one on the window",
                            )
                            .clicked()
                    {
                        self.attachments.paste(ui.ctx());
                    }
                    let keys = match (working, self.talk.is_some()) {
                        (true, _) => "Esc stops the reply",
                        (false, true) => "Enter sends · Shift+Enter adds a line · Ctrl+M talks",
                        (false, false) => "Enter sends · Shift+Enter adds a line",
                    };
                    ui.add(
                        egui::Label::new(RichText::new(keys).small().color(theme::FAINT))
                            .truncate(),
                    );
                });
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
            Phase::Idle => ReButton::new("Talk").small().secondary(),
            Phase::Listening => ReButton::new("Listening").small().blue(),
            Phase::Hearing => ReButton::new("Hearing").small().secondary(),
        };
        let button = ui
            .add(button)
            .on_hover_text("Hold to speak to the robot and release to send; or hold Ctrl+M");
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
        "intent": format!("walk to {what}"),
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
        "intent": format!("walk to x {x:.2}, y {y:.2}"),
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
