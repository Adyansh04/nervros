//! The side panel: the selected room or object, its fields and actions, and the review queue.

use rerun::external::egui::{self, RichText, Vec2};
use serde_json::json;

use super::geometry::Shape2;
use super::world::{Object, Room, Suggestion, World};
use super::{Call, Form, Mode, Picked, WorldEditor, lock};
use crate::kit::{self, Boxed, Group, Tile, Tone};
use crate::{icons, theme};

impl WorldEditor {
    /// The dock's side of the editor: the toolbar, the selection, the review and removed lists.
    pub(crate) fn panel(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let Some(world) = self.world() else {
            kit::empty(ui, "No world from the editor yet.");
            return;
        };
        let (busy, status) = {
            let s = lock(&self.shared);
            (s.busy, s.status.clone())
        };
        ui.horizontal_wrapped(|ui| {
            ui.add_enabled_ui(!busy, |ui| {
                if ui
                    .add_enabled(world.can_undo, kit::quiet("Undo"))
                    .clicked()
                {
                    self.call(&ctx, Call::Command("undo", "undone"));
                }
                if ui
                    .add_enabled(world.can_redo, kit::quiet("Redo"))
                    .clicked()
                {
                    self.call(&ctx, Call::Command("redo", "redone"));
                }
                if ui.add(kit::quiet("Add object")).clicked() {
                    self.start_mode(Mode::Add, &world);
                }
                let save = if world.unsaved > 0 {
                    format!("Save ({})", world.unsaved)
                } else {
                    "Save".to_owned()
                };
                if ui
                    .add_enabled(world.unsaved > 0, kit::primary(save))
                    .clicked()
                {
                    self.call(&ctx, Call::Save);
                }
                if ui
                    .add(kit::quiet("Reload"))
                    .on_hover_text("Read the saved world again, dropping edits not saved")
                    .clicked()
                {
                    // Edits not saved, the agent's too, would go with one click.
                    if world.unsaved > 0 {
                        self.confirm_reload = true;
                    } else {
                        self.call(
                            &ctx,
                            Call::Command("reload", "read the world from disk again"),
                        );
                    }
                }
            });
        });
        if self.confirm_reload {
            ui.label(format!(
                "Drop {} edits not saved, and read the saved world again?",
                world.unsaved
            ));
            ui.horizontal(|ui| {
                if ui.add(kit::primary("Reload")).clicked() {
                    self.confirm_reload = false;
                    self.call(
                        &ctx,
                        Call::Command("reload", "read the world from disk again"),
                    );
                }
                if ui.add(kit::quiet("Keep them")).clicked() {
                    self.confirm_reload = false;
                }
            });
        }
        if world.newer_saved {
            let text = "canopy has saved a newer world. Save puts these edits on it; Reload shows \
                        it without them.";
            ui.label(RichText::new(text).size(12.5).color(theme::warn()));
        }
        if let Some((text, error)) = status {
            let ink = if error { theme::bad() } else { theme::dim() };
            ui.label(RichText::new(text).size(12.5).color(ink));
        }
        self.card(ui, &world);
        self.review(ui, &world);
        self.removed(ui, &world);
    }

    fn card(&mut self, ui: &mut egui::Ui, world: &World) {
        if self.mode == Mode::Add
            && let Some(drawn) = self.drawn
        {
            self.new_object(ui, world, &drawn);
            return;
        }
        if self.mode == Mode::Split
            && let (Some(drawn), Some(object)) = (self.drawn, self.selected_object(world))
        {
            let id = object.id;
            self.split_off(ui, world, id, &drawn);
            return;
        }
        match self.selected.clone() {
            Some(Picked::Object(id)) => match world.objects.iter().find(|o| o.id == id) {
                Some(object) => self.object_card(ui, world, object),
                None => self.selected = None,
            },
            Some(Picked::Room(id)) => match world.rooms.iter().find(|r| r.id == id) {
                Some(room) => self.room_card(ui, world, room),
                None => self.selected = None,
            },
            None => kit::empty(
                ui,
                "Click an object or a room on the map. Drag to pan, scroll to zoom.",
            ),
        }
    }

    /// The object drawn on the map, before it is added.
    fn new_object(&mut self, ui: &mut egui::Ui, world: &World, drawn: &Shape2) {
        let ctx = ui.ctx().clone();
        Boxed::new("new object", Tone::Info, &icons::ADD, "New object")
            .head(|h| h.about("Saved as one the operator saw: canopy keeps its box"))
            .show(ui, |b| {
                b.body(|ui| {
                    text_field(ui, "What it is", &mut self.form.label, &world.labels);
                    text_field(ui, "Name", &mut self.form.name, &[]);
                    ui.horizontal(|ui| {
                        let metres = |v| {
                            egui::DragValue::new(v)
                                .speed(0.01)
                                .range(0.0..=3.0)
                                .suffix(" m")
                        };
                        ui.label("From");
                        ui.add(metres(&mut self.form.low));
                        ui.label("to");
                        ui.add(metres(&mut self.form.high));
                        ui.label("high");
                    });
                });
                b.foot(|ui| {
                    ui.horizontal(|ui| {
                        let named = !self.form.label.trim().is_empty();
                        let ok = named && self.form.high > self.form.low;
                        if ui.add_enabled(ok, kit::primary("Add")).clicked() {
                            let op = json!({
                                "op": "add", "label": self.form.label, "name": self.form.name,
                                "centre": drawn.centre, "size": drawn.size, "yaw": drawn.yaw,
                                "z_min": self.form.low, "z_max": self.form.high
                            });
                            let done = format!("added a {}", self.form.label.trim());
                            self.edit(&ctx, op, done);
                        }
                        if ui.add(kit::quiet("Cancel")).clicked() {
                            self.stop_mode();
                        }
                    });
                });
            });
    }

    /// The part of object `id` inside the drawn box, before it becomes an object of its own.
    fn split_off(&mut self, ui: &mut egui::Ui, world: &World, id: u64, drawn: &Shape2) {
        let ctx = ui.ctx().clone();
        let title = format!("Split off part of O{id}");
        Boxed::new("split", Tone::Info, &icons::MARK, &title)
            .head(|h| h.about("The voxels inside the drawn box become a new object"))
            .show(ui, |b| {
                b.body(|ui| {
                    text_field(ui, "What the part is", &mut self.form.label, &world.labels);
                    text_field(ui, "Name", &mut self.form.name, &[]);
                });
                b.foot(|ui| {
                    ui.horizontal(|ui| {
                        let named = !self.form.label.trim().is_empty();
                        if ui.add_enabled(named, kit::primary("Split")).clicked() {
                            let op = json!({
                                "op": "split", "id": id, "polygon": drawn.corners(),
                                "label": self.form.label, "name": self.form.name
                            });
                            let done = format!("split a {} off O{id}", self.form.label.trim());
                            self.edit(&ctx, op, done);
                        }
                        if ui.add(kit::quiet("Cancel")).clicked() {
                            self.stop_mode();
                        }
                    });
                });
            });
    }

    fn object_card(&mut self, ui: &mut egui::Ui, world: &World, object: &Object) {
        let ctx = ui.ctx().clone();
        let (id, picked) = (object.id, Picked::Object(object.id));
        if self.form.of.as_ref() != Some(&picked) {
            self.form = Form {
                label: object.label.clone(),
                name: object.name.clone(),
                of: Some(picked.clone()),
                ..Form::default()
            };
        }
        let title = format!("O{id} {}", object.label);
        let reasons = Self::suspicion(world, &picked).map_or(&[][..], |s| s.reasons.as_slice());
        let (tone, word) = if object.state != "active" {
            (Tone::Bad, object.state.as_str())
        } else if object.checked {
            (Tone::Good, "checked")
        } else if reasons.is_empty() {
            (Tone::Info, "chosen")
        } else {
            (Tone::Warn, "to review")
        };
        let about = if object.box_pinned {
            "Its box was set by hand"
        } else {
            ""
        };
        Boxed::new(("object", id), tone, &icons::MARK, &title)
            .head(|h| h.about(about).chip(word, tone))
            .show(ui, |b| {
                b.body(|ui| {
                    if object.crop
                        && let Some(texture) = self.crop(&ctx, id, object.observations)
                    {
                        let size = texture.size_vec2();
                        let width = size.x.min(ui.available_width()).min(300.0);
                        let fit = Vec2::new(width, size.y * width / size.x.max(1.0));
                        ui.add(
                            egui::Image::new(&texture)
                                .fit_to_exact_size(fit)
                                .corner_radius(6),
                        );
                    }
                    for reason in reasons {
                        ui.label(RichText::new(reason).size(12.5).color(theme::warn()));
                    }
                    if !object.removed_by.is_empty() {
                        let why = RichText::new(&object.removed_by);
                        ui.label(why.size(12.5).color(theme::bad()));
                    }
                    self.object_fields(ui, world, object);
                });
                b.foot(|ui| {
                    if !self.object_confirm(ui, world, object) {
                        self.object_actions(ui, world, object);
                    }
                });
            });
    }

    /// The label and name, with the facts behind them.
    fn object_fields(&mut self, ui: &mut egui::Ui, world: &World, object: &Object) {
        let (ctx, id) = (ui.ctx().clone(), object.id);
        text_field(ui, "What it is", &mut self.form.label, &world.labels);
        ui.horizontal(|ui| {
            // An empty label would put the object back to the detector's votes: that has its
            // own button.
            let label_given = !self.form.label.trim().is_empty();
            if ui
                .add_enabled(label_given, kit::quiet("Set label"))
                .clicked()
            {
                let label = self.form.label.trim().to_owned();
                let op = json!({"op": "label", "id": id, "label": label});
                self.edit(&ctx, op, format!("O{id} is now {label}"));
            }
            let votes = kit::quiet("Use the votes");
            if !object.operator_label.is_empty() && ui.add(votes).clicked() {
                let op = json!({"op": "label", "id": id, "label": ""});
                self.edit(&ctx, op, format!("O{id} goes back to the detector's label"));
            }
        });
        text_field(ui, "Name", &mut self.form.name, &[]);
        if ui
            .add_enabled(
                !self.form.name.trim().is_empty(),
                kit::quiet("Set name"),
            )
            .clicked()
        {
            let op = json!({"op": "name", "id": id, "name": self.form.name.trim()});
            self.edit(&ctx, op, format!("O{id} named"));
        }
        ui.add_space(4.0);
        let mut votes: Vec<(&String, f64)> = object
            .votes
            .iter()
            .map(|(k, v)| (k, v.as_f64().unwrap_or(0.0)))
            .collect();
        votes.sort_by(|a, b| b.1.total_cmp(&a.1));
        let votes: Vec<String> = votes
            .iter()
            .take(4)
            .map(|(k, v)| format!("{k} {v:.1}"))
            .collect();
        let or = |text: String, none: &str| {
            if text.is_empty() {
                none.to_owned()
            } else {
                text
            }
        };
        let facts = [
            ("Votes", or(votes.join(", "), "none")),
            ("Describer", or(object.caption.clone(), "no caption")),
            (
                "Sightings",
                format!("{}, vote weight {:.1}", object.observations, object.weight),
            ),
            (
                "Size",
                format!(
                    "{:.2} × {:.2} m, {:.2} to {:.2} m high",
                    object.size[0], object.size[1], object.z_min, object.z_max
                ),
            ),
            ("Voxels", object.voxels.to_string()),
        ];
        kit::well(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 4.0;
            kit::facts(ui, &facts);
        });
    }

    /// A merge or a delete waiting for the operator's word; `false` when there is none.
    fn object_confirm(&mut self, ui: &mut egui::Ui, world: &World, object: &Object) -> bool {
        let (ctx, id) = (ui.ctx().clone(), object.id);
        if let Some(other) = self.merge_with {
            let label = world
                .objects
                .iter()
                .find(|o| o.id == other)
                .map_or("?", |o| o.label.as_str());
            ui.label(format!("Merge O{other} ({label}) into O{id}?"));
            ui.horizontal(|ui| {
                if ui.add(kit::primary("Merge")).clicked() {
                    self.stop_mode();
                    let op = json!({"op": "merge", "into": id, "ids": [id, other]});
                    self.edit(&ctx, op, format!("O{other} merged into O{id}"));
                }
                if ui.add(kit::quiet("Cancel")).clicked() {
                    self.stop_mode();
                }
            });
            return true;
        }
        if !self.confirm_delete {
            return false;
        }
        ui.label(format!(
            "Delete O{id} ({}) for good? Remove keeps it, restorable.",
            object.label
        ));
        ui.horizontal(|ui| {
            if ui.add(kit::primary("Delete")).clicked() {
                self.confirm_delete = false;
                self.edit(
                    &ctx,
                    json!({"op": "delete", "id": id}),
                    format!("O{id} deleted"),
                );
            }
            if ui.add(kit::quiet("Remove instead")).clicked() {
                self.confirm_delete = false;
                let op = json!({"op": "remove", "ids": [id], "reason": "removed by hand"});
                self.edit(&ctx, op, format!("O{id} removed"));
            }
            if ui.add(kit::quiet("Cancel")).clicked() {
                self.confirm_delete = false;
            }
        });
        true
    }

    fn object_actions(&mut self, ui: &mut egui::Ui, world: &World, object: &Object) {
        let (ctx, id) = (ui.ctx().clone(), object.id);
        ui.horizontal_wrapped(|ui| {
            let restore = kit::primary("Restore");
            if object.state == "removed" && ui.add(restore).clicked() {
                let op = json!({"op": "restore", "ids": [id]});
                self.edit(&ctx, op, format!("O{id} restored, and checked"));
            }
            let (check, done) = if object.checked {
                ("Uncheck", "unchecked")
            } else {
                ("Mark checked", "checked")
            };
            if ui
                .add(kit::quiet(check))
                .on_hover_text("C")
                .clicked()
            {
                let op = json!({"op": "check", "id": id, "checked": !object.checked});
                self.edit(&ctx, op, format!("O{id} {done}"));
            }
            if ui.add(kit::quiet("Merge with…")).clicked() {
                self.start_mode(Mode::Merge, world);
            }
            if ui.add(kit::quiet("Split off…")).clicked() {
                self.start_mode(Mode::Split, world);
            }
            let delete = kit::quiet("Delete");
            if ui.add(delete).on_hover_text("Del").clicked() {
                self.confirm_delete = true;
            }
        });
    }

    fn room_card(&mut self, ui: &mut egui::Ui, world: &World, room: &Room) {
        let ctx = ui.ctx().clone();
        let (id, picked) = (room.id.clone(), Picked::Room(room.id.clone()));
        if self.form.of.as_ref() != Some(&picked) {
            self.form = Form {
                kind: room.kind.clone(),
                name: room.name.clone(),
                of: Some(picked.clone()),
                ..Form::default()
            };
        }
        let kind = if room.kind.is_empty() {
            &room.name
        } else {
            &room.kind
        };
        let title = format!("{id} {kind}");
        let suspicion = Self::suspicion(world, &picked);
        let (tone, word) = if room.checked {
            (Tone::Good, "checked")
        } else if suspicion.is_some() {
            (Tone::Warn, "to review")
        } else {
            (Tone::Info, "chosen")
        };
        let typed = if room.type_source.is_empty() {
            "Typed by nothing yet".to_owned()
        } else {
            format!("Typed by {}, {:.2}", room.type_source, room.type_confidence)
        };
        Boxed::new(("room", &id), tone, &icons::ROOM, &title)
            .head(|h| h.about(typed).chip(word, tone))
            .show(ui, |b| {
                b.body(|ui| {
                    for reason in suspicion.iter().flat_map(|s| &s.reasons) {
                        ui.label(RichText::new(reason).size(12.5).color(theme::warn()));
                    }
                    text_field(ui, "Type", &mut self.form.kind, &world.room_types);
                    if ui.add(kit::quiet("Set type")).clicked() {
                        let kind = self.form.kind.trim().to_owned();
                        let op = json!({"op": "room_type", "room": id, "type": kind});
                        self.edit(&ctx, op, format!("{id} is a {kind}"));
                    }
                    text_field(ui, "Name", &mut self.form.name, &[]);
                    if ui.add(kit::quiet("Set name")).clicked() {
                        let name = self.form.name.trim().to_owned();
                        let op = json!({"op": "room_name", "room": id, "name": name});
                        self.edit(&ctx, op, format!("{id} renamed"));
                    }
                });
                b.foot(|ui| {
                    let (check, done) = if room.checked {
                        ("Uncheck", "unchecked")
                    } else {
                        ("Mark checked", "checked")
                    };
                    if ui.add(kit::quiet(check)).on_hover_text("C").clicked() {
                        let op = json!({"op": "room_check", "room": id, "checked": !room.checked});
                        self.edit(&ctx, op, format!("{id} {done}"));
                    }
                });
            });
    }

    /// What the editor doubts, each to open; a button takes away all that look like no object.
    fn review(&mut self, ui: &mut egui::Ui, world: &World) {
        let ctx = ui.ctx().clone();
        let phantoms: Vec<u64> = world
            .suggestions
            .iter()
            .filter(|s| s.phantom)
            .filter_map(|s| s.id.as_u64())
            .collect();
        let clean = format!("Remove {} likely phantoms", phantoms.len());
        let mut group =
            Group::new(&icons::REVIEW, Tone::Warn, "To review").count(world.suggestions.len());
        if !phantoms.is_empty() {
            group = group.action(&clean, "Objects that look like no object at all", false);
        }
        let asked = group.show(ui, |ui| {
            if self.confirm_phantoms {
                let what = format!(
                    "{clean}? They stay in the file and each can be restored."
                );
                kit::empty(ui, &what);
                ui.horizontal(|ui| {
                    if ui.add(kit::primary("Remove them")).clicked() {
                        self.confirm_phantoms = false;
                        let why = "removed by hand: a likely phantom";
                        let op = json!({"op": "remove", "ids": phantoms, "reason": why});
                        let done = format!("{} likely phantoms removed", phantoms.len());
                        self.edit(&ctx, op, done);
                    }
                    if ui.add(kit::quiet("Cancel")).clicked() {
                        self.confirm_phantoms = false;
                    }
                });
            }
            if world.suggestions.is_empty() {
                kit::empty(ui, "Nothing to review.");
            }
            let listed: Vec<(&Suggestion, String)> = world
                .suggestions
                .iter()
                .filter_map(|item| Some((item, title_of(world, &item.picked()?))))
                .collect();
            let tiles: Vec<Tile<'_>> = listed
                .iter()
                .map(|(item, title)| {
                    let chosen = item.picked() == self.selected;
                    Tile {
                        name: title,
                        colour: Some(if chosen { Tone::Accent } else { Tone::Warn }.colour()),
                        kind: if chosen { "open" } else { "" },
                        about: item.reasons.first().cloned().unwrap_or_default(),
                        facts: item.reasons.iter().map(|r| ("Doubt", r.clone())).collect(),
                        actions: vec![("Check", "Show it on the map and open it above")],
                        ..Tile::default()
                    }
                })
                .collect();
            let pressed = kit::tiles(ui, "suggestions", &tiles).map(|(n, _)| n);
            drop(tiles);
            if let Some(n) = pressed {
                self.go_to(world, listed[n].0);
            }
        });
        if asked {
            self.confirm_phantoms = true;
        }
    }

    /// What was removed, each to open and restore.
    fn removed(&mut self, ui: &mut egui::Ui, world: &World) {
        let removed: Vec<&Object> = world
            .objects
            .iter()
            .filter(|o| o.state == "removed" && !o.removed_by.is_empty())
            .collect();
        if removed.is_empty() {
            return;
        }
        let group = Group::new(&icons::TRASH, Tone::Bad, "Removed").count(removed.len());
        group.folded().show(ui, |ui| {
            let names: Vec<String> = removed
                .iter()
                .map(|o| format!("O{} {}", o.id, o.label))
                .collect();
            let tiles: Vec<Tile<'_>> = removed
                .iter()
                .zip(&names)
                .map(|(o, name)| Tile {
                    name,
                    colour: Some(Tone::Bad.colour()),
                    about: o.removed_by.clone(),
                    actions: vec![("Open", "Show it above, with Restore")],
                    ..Tile::default()
                })
                .collect();
            if let Some((n, _)) = kit::tiles(ui, "removed", &tiles) {
                self.selected = Some(Picked::Object(removed[n].id));
            }
        });
    }
}

/// What a doubted thing is called: "O7 chair", "R2 kitchen".
fn title_of(world: &World, picked: &Picked) -> String {
    match picked {
        Picked::Object(id) => {
            let object = world.objects.iter().find(|o| o.id == *id);
            format!("O{id} {}", object.map_or("", |o| o.label.as_str()))
        }
        Picked::Room(id) => {
            let room = world.rooms.iter().find(|r| r.id == *id);
            format!("{id} {}", room.map_or("", |r| r.kind.as_str()))
        }
    }
}

/// A labelled text field with a menu of known words beside it.
fn text_field(ui: &mut egui::Ui, title: &str, value: &mut String, words: &[String]) {
    let label = ui.label(RichText::new(title).size(12.5).color(theme::dim()));
    ui.horizontal(|ui| {
        let width = if words.is_empty() {
            ui.available_width()
        } else {
            ui.available_width() - 36.0
        };
        // Named by its title, for screen readers and for the window's tests.
        let field = egui::TextEdit::singleline(value)
            .margin(egui::Margin::symmetric(9, 5))
            .desired_width(width.max(60.0));
        ui.add(field).labelled_by(label.id);
        if !words.is_empty() {
            ui.menu_button("…", |ui| {
                theme::apply(ui);
                egui::ScrollArea::vertical()
                    .max_height(260.0)
                    .show(ui, |ui| {
                        for word in words {
                            if ui.button(word).clicked() {
                                value.clone_from(word);
                                ui.close();
                            }
                        }
                    });
            });
        }
    });
}
