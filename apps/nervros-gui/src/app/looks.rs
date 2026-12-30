//! The pictures the agent looked at this session: the newest large with what it said of it, the
//! earlier ones to open, and two of the same spot laid over each other, to see what changed.

use std::time::SystemTime;

use rerun::external::egui::{
    self, CursorIcon, Rect, RichText, Sense, Stroke, StrokeKind, WidgetInfo, WidgetType, pos2, vec2,
};

use crate::chat::{Action, Chat, Look};
use crate::robot::Pose;
use crate::{clock, kit, theme};

/// Two pictures are of the same spot when the robot stood this close, m and rad.
const SPOT: (f64, f64) = (0.6, 0.35);
const THUMB: egui::Vec2 = egui::Vec2::new(92.0, 58.0);

/// What the tab shows of them.
#[derive(Debug, Default)]
pub(super) struct Looks {
    /// The one opened, by its id; none follows the newest.
    chosen: Option<String>,
    /// The earlier one laid over it, and how far the seam is to the right, 0 to 1.
    over: Option<(String, f32)>,
    /// Where the robot stood at each, by its id.
    stood: std::collections::HashMap<String, Pose>,
}

impl Looks {
    /// Notes where the robot stood when picture `id` came.
    pub(super) fn came(&mut self, id: &str, pose: Option<Pose>) {
        if let Some(pose) = pose {
            self.stood.insert(id.to_owned(), pose);
        }
    }

    /// Whether the robot stood at the same spot for both.
    fn same_spot(&self, a: &str, b: &str) -> bool {
        let (Some(a), Some(b)) = (self.stood.get(a), self.stood.get(b)) else {
            return false;
        };
        let around = std::f64::consts::TAU;
        let turned = (a.2 - b.2 + std::f64::consts::PI).rem_euclid(around) - std::f64::consts::PI;
        (a.0 - b.0).hypot(a.1 - b.1) <= SPOT.0 && turned.abs() <= SPOT.1
    }

    pub(super) fn show(&mut self, ui: &mut egui::Ui, chat: &Chat, actions: &mut Vec<Action>) {
        let looks = chat.looks(ui.ctx());
        let newest = looks.last();
        let chosen = self
            .chosen
            .as_ref()
            .and_then(|id| looks.iter().find(|l| l.id == *id))
            .or(newest);
        let Some(look) = chosen else {
            kit::empty(
                ui,
                "What the agent looks at shows here, with what it saw. Ask: what do you see?",
            );
            return;
        };
        let before: Option<&Look<'_>> = looks
            .iter()
            .rev()
            .filter(|l| l.at < look.at && l.id != look.id)
            .find(|l| self.same_spot(l.id, look.id));
        let (mut choose, mut lay) = (None, None);
        ui.horizontal_top(|ui| {
            let height = ui.available_height();
            let size = look.texture.size_vec2();
            let width = (height * size.x / size.y.max(1.0)).min(ui.available_width() * 0.55);
            let (rect, response) = ui.allocate_exact_size(vec2(width, height), Sense::drag());
            kit::picture_at(ui, rect, look.texture, 6);
            if let Some((id, seam)) = &mut self.over
                && let Some(under) = looks.iter().find(|l| l.id == *id)
            {
                compare(ui, rect, under, look, seam, &response);
            }
            ui.add_space(4.0);
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 6.0;
                let title = if look.marks.is_empty() {
                    "Nothing marked".to_owned()
                } else {
                    look.marks.join(", ")
                };
                ui.add(egui::Label::new(theme::title(title, 14.0)).wrap());
                ui.horizontal_wrapped(|ui| {
                    if ui.add(kit::primary("Ask about it")).clicked() {
                        actions.push(Action::Prefill(format!("In snapshot {}, ", look.id)));
                    }
                    if ui.add(kit::quiet("Show in 3D")).clicked() {
                        actions.push(Action::ShowAt(look.at));
                    }
                    let laid = self.over.is_some();
                    if laid {
                        if ui.add(kit::quiet("Stop comparing")).clicked() {
                            lay = Some(None);
                        }
                    } else if let Some(before) = before {
                        let label = format!("Compare with {}", clock::minute(before.at));
                        let hint = "The robot stood at the same spot: drag the seam to see what \
                                    changed";
                        if ui.add(kit::quiet(label)).on_hover_text(hint).clicked() {
                            lay = Some(Some(before.id.to_owned()));
                        }
                    }
                });
                // The words take what the row of pictures at the foot leaves.
                let room = ui.available_height() - THUMB.y - 18.0;
                let words = egui::ScrollArea::vertical().max_height(room.max(40.0));
                words.show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    let mut when = clock::second(look.at);
                    if !crate::audience::hides(look.id) {
                        when = format!("{}, {when}", look.id);
                    }
                    ui.label(RichText::new(when).size(12.0).color(theme::dim()));
                    if let Some(said) = look.said {
                        let text = RichText::new(crate::audience::words(said)).size(13.0);
                        ui.add(egui::Label::new(text).wrap());
                    }
                });
                egui::ScrollArea::horizontal()
                    .id_salt("pictures")
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 6.0;
                            for l in looks.iter().rev() {
                                if thumb(ui, l, l.id == look.id) {
                                    choose = Some(l.id.to_owned());
                                }
                            }
                        });
                    });
            });
        });
        if let Some(over) = lay {
            self.over = over.map(|id| (id, 0.5));
        }
        if let Some(id) = choose {
            // The newest again: what comes next shows by itself.
            let follow = newest.is_some_and(|n| n.id == id);
            self.chosen = (!follow).then_some(id);
            self.over = None;
        }
    }
}

/// `before` left of the seam and `after` right of it, the seam following a drag.
fn compare(
    ui: &mut egui::Ui,
    rect: Rect,
    before: &Look<'_>,
    after: &Look<'_>,
    seam: &mut f32,
    drag: &egui::Response,
) {
    if let Some(p) = drag.interact_pointer_pos() {
        *seam = ((p.x - rect.left()) / rect.width()).clamp(0.02, 0.98);
    }
    let x = rect.left() + *seam * rect.width();
    let left = Rect::from_min_max(rect.min, pos2(x, rect.bottom()));
    let mut under = ui.new_child(egui::UiBuilder::new().max_rect(rect));
    under.set_clip_rect(left.intersect(ui.clip_rect()));
    kit::picture_at(&under, rect, before.texture, 6);
    let painter = ui.painter();
    painter.vline(x, rect.y_range(), Stroke::new(2.0, egui::Color32::WHITE));
    painter.circle_filled(pos2(x, rect.center().y), 7.0, egui::Color32::WHITE);
    for (at, align, look) in [
        (
            rect.left_bottom() + vec2(8.0, -8.0),
            egui::Align2::LEFT_BOTTOM,
            before,
        ),
        (
            rect.right_bottom() + vec2(-8.0, -8.0),
            egui::Align2::RIGHT_BOTTOM,
            after,
        ),
    ] {
        let text = painter.layout_no_wrap(minute(look.at), theme::bold(12.0), theme::text());
        let size = text.size() + vec2(12.0, 6.0);
        let back = align.anchor_size(at, size);
        painter.rect_filled(back, 5, theme::pan());
        painter.galley(back.min + vec2(6.0, 3.0), text, theme::text());
    }
    if drag.hovered() {
        ui.ctx().set_cursor_icon(CursorIcon::ResizeHorizontal);
    }
}

fn minute(at: SystemTime) -> String {
    clock::minute(at)
}

fn thumb(ui: &mut egui::Ui, look: &Look<'_>, on: bool) -> bool {
    let (rect, response) = ui.allocate_exact_size(THUMB, Sense::click());
    let name = format!("Picture {}", look.id);
    response.widget_info(|| WidgetInfo::selected(WidgetType::Button, true, on, &name));
    kit::picture_at(ui, rect, look.texture, 5);
    let edge = if on { theme::accent() } else { theme::line() };
    let line = Stroke::new(if on { 2.0 } else { 1.0 }, edge);
    ui.painter().rect_stroke(rect, 5, line, StrokeKind::Inside);
    response
        .on_hover_text(format!("{}, {}", look.id, clock::minute(look.at)))
        .clicked()
}
