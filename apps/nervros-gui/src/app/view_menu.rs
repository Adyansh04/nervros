//! The View menu: what the middle of the window shows, how the window looks and calls, and the
//! arrangements kept on the F keys.

use rerun::external::egui::{
    self, Align, Button, CornerRadius, Key, Layout, Modifiers, RichText, Stroke, vec2,
};

use rerun::external::re_viewer::SystemCommandSender as _;

use super::{Gui, Tab, mention, strip};
use crate::settings::{Drawn, KEPT, SIZES, Workspace};
use crate::{icons, kit, theme};

/// A switch with its key at the right; true when it was turned.
fn turned(ui: &mut egui::Ui, name: &str, keys: &str, on: &mut bool) -> bool {
    let mut pressed = false;
    ui.horizontal(|ui| {
        ui.set_min_height(26.0);
        let width = ui.available_width() - 96.0;
        let (rect, response) = ui.allocate_exact_size(vec2(width, 24.0), egui::Sense::click());
        let state = *on;
        response.widget_info(|| {
            egui::WidgetInfo::selected(egui::WidgetType::Checkbox, true, state, name)
        });
        kit::lever_at(ui, rect.left_center(), *on);
        let at = rect.left_center() + vec2(38.0, 0.0);
        let left = egui::Align2::LEFT_CENTER;
        ui.painter()
            .text(at, left, name, theme::body(13.0), theme::text());
        if response
            .on_hover_cursor(egui::CursorIcon::PointingHand)
            .clicked()
        {
            *on = !*on;
            pressed = true;
        }
        hint(ui, keys);
    });
    pressed
}

/// The key of a thing, at the right of its line.
fn hint(ui: &mut egui::Ui, keys: &str) {
    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
        ui.label(
            RichText::new(keys)
                .font(theme::mono(11.0))
                .color(theme::faint()),
        );
    });
}

fn does(ui: &mut egui::Ui, name: &str, keys: &str) -> bool {
    let mut pressed = false;
    ui.horizontal(|ui| {
        pressed = ui.add(kit::quiet(name)).clicked();
        hint(ui, keys);
    });
    pressed
}

impl Gui {
    pub(super) fn view_menu(&mut self, ui: &mut egui::Ui, size: egui::Vec2) {
        let button = kit::quiet("View")
            .corner_radius(CornerRadius::same(theme::RADIUS))
            .min_size(size);
        let visuals = ui.visuals_mut();
        visuals.window_fill = theme::pan();
        visuals.window_stroke = Stroke::new(1.0, theme::line());
        visuals.menu_corner_radius = CornerRadius::same(theme::RADIUS);
        let config = egui::containers::menu::MenuConfig::new()
            .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside);
        egui::containers::menu::MenuButton::from_button(button)
            .config(config)
            .ui(ui, |ui| {
                theme::apply(ui);
                ui.set_width(330.0);
                ui.spacing_mut().item_spacing.y = 4.0;
                self.workspaces_row(ui);
                kit::divider(ui, theme::line());
                self.views_part(ui);
                kit::divider(ui, theme::line());
                self.looks_part(ui);
            });
    }

    /// The arrangements, a button each; the present one can be kept in any of them.
    fn workspaces_row(&mut self, ui: &mut egui::Ui) {
        ui.label(theme::title("Workspaces", 13.0));
        let mut go = None;
        let mut keep = None;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            let each = (ui.available_width() - 18.0) / 4.0;
            for (n, kept) in self.settings.now.workspaces.iter().enumerate() {
                let text = RichText::new(format!("{}\nF{}", kept.name, n + 1)).size(12.0);
                let button = Button::new(text)
                    .fill(theme::button())
                    .stroke(Stroke::new(1.0, theme::line()))
                    .corner_radius(8)
                    .min_size(vec2(each, 40.0));
                let response = ui.add(button).on_hover_text("Press to go there");
                if response.clicked() {
                    go = Some(n);
                }
                response.context_menu(|ui| {
                    if ui.button("Keep the window as it is now here").clicked() {
                        keep = Some(n);
                        ui.close();
                    }
                });
            }
        });
        ui.horizontal(|ui| {
            ui.label(
                RichText::new("Keep it as it is now in")
                    .size(12.0)
                    .color(theme::dim()),
            );
            for n in 0..KEPT {
                if ui.add(kit::quiet(format!("F{}", n + 1))).clicked() {
                    keep = Some(n);
                }
            }
        });
        if let Some(n) = keep {
            self.keep_workspace(n);
        }
        if let Some(n) = go {
            self.go_to_workspace(n);
        }
    }

    fn views_part(&mut self, ui: &mut egui::Ui) {
        let mut follow = self.bridge.following();
        if turned(ui, "Follow the robot in 3D", "Ctrl+Shift+F", &mut follow) {
            self.follow_robot(follow);
        }
        let mut wall = self.bridge.walled();
        if turned(ui, "Camera wall", "Ctrl+Shift+W", &mut wall) {
            self.bridge.wall(wall);
        }
        let mut strip = self.strip_open;
        if turned(ui, "The strip under the views", "Ctrl+Shift+J", &mut strip) {
            self.strip_open = strip;
        }
        let mut dock = self.dock_open;
        if turned(ui, "The right side", "Ctrl+Shift+D", &mut dock) {
            self.dock_open = dock;
        }
        let layers = &self.bridge.layers;
        let mut ghost = layers.shown(nervros_viz::GHOST_LAYER);
        if turned(ui, "Ghost robot plays a plan", "", &mut ghost) {
            layers.set(nervros_viz::GHOST_LAYER, ghost);
        }
        let mut beside = layers.shown(nervros_viz::BESIDE_LAYER);
        if turned(ui, "Values beside the robot", "", &mut beside) {
            layers.set(nervros_viz::BESIDE_LAYER, beside);
        }
        if does(ui, "Put the views back", "") {
            self.views_back();
        }
        self.screens_part(ui);
        if self.editor.is_some() && does(ui, "Edit the map", "") {
            self.open_tab(Tab::Editor);
            ui.close();
        }
    }

    fn looks_part(&mut self, ui: &mut egui::Ui) {
        let mut size = self.settings.now.size;
        ui.horizontal(|ui| {
            ui.label(theme::title("Size", 13.0));
            if kit::icon_button(ui, &icons::LESS, "Smaller").clicked() {
                size = self.settings.now.resized(-1);
            }
            let text = format!("{:.0} %", 100.0 * size);
            ui.label(RichText::new(text).font(theme::bold(13.0)));
            if kit::icon_button(ui, &icons::ADD, "Larger").clicked() {
                size = self.settings.now.resized(1);
            }
            hint(ui, "Ctrl + and -");
        });
        self.settings.now.size = size;
        let now = &mut self.settings.now;
        turned(ui, "High contrast", "Ctrl+Shift+H", &mut now.contrast);
        turned(ui, "Presenter mode", "Ctrl+Shift+P", &mut self.presenting);
        let now = &mut self.settings.now;
        turned(ui, "Frame meter", "Ctrl+Shift+U", &mut now.meter);
        turned(ui, "A sound when it needs you", "", &mut now.sound);
        turned(
            ui,
            "A desktop notice when it needs you",
            "",
            &mut now.notice,
        );
        ui.label(
            RichText::new("Hold ? and every button shows its key.")
                .size(12.0)
                .color(theme::dim()),
        );
    }

    /// Keeps the window as it is now as arrangement `n`, under the name it had.
    pub(super) fn keep_workspace(&mut self, n: usize) {
        let off = self.bridge.layers.list();
        let off = off.into_iter().filter(|(_, on)| !on).map(|(name, _)| name);
        let strip = strip::Tab::ALL.iter().find(|(t, _)| *t == self.strip);
        let name = self.settings.now.workspaces[n].name.clone();
        self.settings.now.workspaces[n] = Workspace {
            name,
            tab: self.dock_open.then(|| self.tab.look().0.to_owned()),
            strip: strip
                .filter(|_| self.strip_open)
                .map(|(_, name)| (*name).to_owned()),
            wall: self.bridge.walled(),
            follow: self.bridge.following(),
            off: off.collect(),
        };
        self.toasts
            .add(crate::toasts::Kind::Info, format!("Kept on F{}", n + 1));
    }

    pub(super) fn go_to_workspace(&mut self, n: usize) {
        let Some(to) = self.settings.now.workspaces.get(n).cloned() else {
            return;
        };
        let tab = to
            .tab
            .as_ref()
            .and_then(|t| self.tabs().find(|k| k.look().0 == t));
        self.dock_open = tab.is_some();
        if let Some(tab) = tab {
            self.tab = tab;
        }
        let strip = to.strip.as_ref();
        let strip = strip.and_then(|s| strip::Tab::ALL.iter().find(|(_, name)| name == s));
        self.strip_open = strip.is_some();
        if let Some((tab, _)) = strip {
            self.strip = *tab;
        }
        if self.bridge.walled() != to.wall {
            self.bridge.wall(to.wall);
        }
        if self.bridge.following() != to.follow {
            self.follow_robot(to.follow);
        }
        // The panes have their new sizes with the next frames; the map is framed in them then.
        self.reframe = 3;
        // One of the starting arrangements says nothing of the layers.
        if !to.off.is_empty() {
            for (name, on) in self.bridge.layers.list() {
                let wanted = !to.off.contains(&name);
                if on != wanted {
                    self.bridge.layers.set(&name, wanted);
                }
            }
        }
    }

    /// Puts the settings in force: what the window draws with, and what is kept of it.
    pub(super) fn apply_settings(&mut self, ctx: &egui::Context) {
        if self.reframe > 0 {
            self.reframe -= 1;
            ctx.request_repaint();
            if self.reframe == 0 {
                self.views_back();
            }
        }
        let size = self.settings.now.size * if self.presenting { 1.2 } else { 1.0 };
        if (ctx.zoom_factor() - size).abs() > 1e-3 {
            ctx.set_zoom_factor(size);
        }
        if theme::high_contrast() != self.settings.now.contrast {
            theme::set_high_contrast(self.settings.now.contrast);
        }
        let layers = &self.bridge.layers;
        self.settings.now.ghost = layers.shown(nervros_viz::GHOST_LAYER);
        self.settings.now.beside = layers.shown(nervros_viz::BESIDE_LAYER);
        for drawn in &mut self.settings.now.topics {
            if let Some(shown) = layers.of_topic(&drawn.topic) {
                drawn.shown = shown;
            }
        }
        self.settings.keep();
    }

    /// Draws a topic from the list in the 3D view, or turns it off again.
    pub(super) fn draw_topic(&mut self, topic: &nervros_viz::topics::Topic) {
        let known = self.bridge.layers.of_topic(&topic.name).is_some();
        if self.bridge.draw(&topic.name, &topic.msg_type) && !known {
            self.settings.now.topics.push(Drawn {
                topic: topic.name.clone(),
                msg_type: topic.msg_type.clone(),
                shown: true,
            });
        }
    }

    /// Selects in the 3D view what was just named, so that it lights up there.
    pub(super) fn light_up(&self, named: &mention::Named) {
        let path = match named.kind {
            mention::Kind::Thing => format!("/world/objects/{}", named.id),
            mention::Kind::Room => format!("/world/rooms/{}", named.id),
            mention::Kind::Place => return,
        };
        self.lit.set(true);
        self.viewer_commands
            .send_system(super::re_viewer::SystemCommand::set_selection(
                super::re_viewer_context::Item::from(
                    rerun::external::re_log_types::EntityPath::parse_forgiving(&path),
                ),
            ));
    }
}

/// The keys that turn something of the view: Ctrl+Shift and a letter, the F keys, and the size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Turn {
    Follow,
    Wall,
    Strip,
    Dock,
    Contrast,
    Presenter,
    Meter,
    Point,
    Live,
    Bigger,
    Smaller,
    Usual,
    Workspace(usize),
    Keep(usize),
}

/// Which of them was pressed.
pub(super) fn pressed(ctx: &egui::Context) -> Option<Turn> {
    const LETTERS: [(Key, Turn); 9] = [
        (Key::F, Turn::Follow),
        (Key::W, Turn::Wall),
        (Key::J, Turn::Strip),
        (Key::D, Turn::Dock),
        (Key::H, Turn::Contrast),
        (Key::P, Turn::Presenter),
        (Key::U, Turn::Meter),
        (Key::O, Turn::Point),
        (Key::L, Turn::Live),
    ];
    const F: [Key; KEPT] = [Key::F1, Key::F2, Key::F3, Key::F4];
    ctx.input_mut(|i| {
        let both = Modifiers::CTRL | Modifiers::SHIFT;
        if let Some((_, turn)) = LETTERS.iter().find(|(key, _)| i.consume_key(both, *key)) {
            return Some(*turn);
        }
        for (n, key) in F.iter().enumerate() {
            if i.consume_key(Modifiers::SHIFT, *key) {
                return Some(Turn::Keep(n));
            }
            if i.consume_key(Modifiers::NONE, *key) {
                return Some(Turn::Workspace(n));
            }
        }
        let up = [Key::Plus, Key::Equals]
            .iter()
            .any(|k| i.consume_key(Modifiers::CTRL, *k));
        if up {
            return Some(Turn::Bigger);
        }
        if i.consume_key(Modifiers::CTRL, Key::Minus) {
            return Some(Turn::Smaller);
        }
        i.consume_key(Modifiers::CTRL | Modifiers::SHIFT, Key::Num0)
            .then_some(Turn::Usual)
    })
}

impl Gui {
    pub(super) fn turn(&mut self, turn: Turn) {
        let now = &mut self.settings.now;
        match turn {
            Turn::Follow => self.follow_robot(!self.bridge.following()),
            Turn::Wall => self.bridge.wall(!self.bridge.walled()),
            Turn::Strip => self.strip_open = !self.strip_open,
            Turn::Dock => self.dock_open = !self.dock_open,
            Turn::Contrast => now.contrast = !now.contrast,
            Turn::Presenter => self.presenting = !self.presenting,
            Turn::Meter => now.meter = !now.meter,
            Turn::Point => self.point_at(),
            Turn::Live => self.follow_live(),
            Turn::Bigger => now.size = now.resized(1),
            Turn::Smaller => now.size = now.resized(-1),
            Turn::Usual => now.size = SIZES[2],
            Turn::Workspace(n) => self.go_to_workspace(n),
            Turn::Keep(n) => self.keep_workspace(n),
        }
    }
}
