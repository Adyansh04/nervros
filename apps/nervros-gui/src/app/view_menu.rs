//! The View menu: what the middle of the window shows and how the window is set up.

use rerun::external::egui::{self, CornerRadius};

use super::{Gui, Tab, mention};
use crate::{kit, theme};

impl Gui {
    pub(super) fn view_menu(&mut self, ui: &mut egui::Ui, size: egui::Vec2) {
        let button = kit::quiet("View")
            .corner_radius(CornerRadius::same(theme::RADIUS))
            .min_size(size);
        egui::containers::menu::MenuButton::from_button(button).ui(ui, |ui| {
            theme::apply(ui);
            ui.set_min_width(230.0);
            let mut following = self.bridge.following();
            if ui.checkbox(&mut following, "Follow the robot in 3D").changed() {
                self.bridge.follow(following);
            }
            if ui.button("Put the views back").clicked() {
                self.bridge.reset_layout();
            }
            let mut dock = self.dock_open;
            if ui.checkbox(&mut dock, "The right side").changed() {
                self.dock_open = dock;
            }
            if self.editor.is_some() && ui.button("Edit the map").clicked() {
                self.open_tab(Tab::Editor);
            }
        });
    }

    /// Draws a topic from the list in the 3D view, or turns it off again.
    pub(super) fn draw_topic(&mut self, topic: &nervros_viz::topics::Topic) {
        self.bridge.draw(&topic.name, &topic.msg_type);
    }

    /// Selects in the 3D view what was just named, so that it lights up there.
    pub(super) fn light_up(&self, _named: &mention::Named) {}
}
