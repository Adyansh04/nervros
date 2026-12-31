//! Pointing at something in a camera's picture: the operator draws around it, and the picture goes
//! with their next message, the drawing on it and where it is.

use rerun::external::egui::{
    self, CornerRadius, Pos2, Rect, RichText, Sense, Stroke, StrokeKind, pos2, vec2,
};

use super::{COMPOSER, Gui, composer};
use crate::kit;
use crate::theme;

/// How wide the drawing is on the picture itself, in shares of its width.
const PEN: f32 = 0.006;
/// Two points of a drawing closer than this on screen are one.
const APART: f32 = 2.0;

/// A picture held still to draw on.
pub(super) struct Pointing {
    cameras: Vec<(String, String)>,
    camera: usize,
    picture: image::RgbImage,
    texture: egui::TextureHandle,
    /// The drawing, in shares of the picture.
    drawn: Vec<Pos2>,
    done: bool,
}

/// The part of the picture drawn around, in shares of it.
fn bounds(drawn: &[Pos2]) -> Rect {
    drawn
        .iter()
        .fold(Rect::NOTHING, |r, p| r.union(Rect::from_min_max(*p, *p)))
}

/// Draws the closed line on the picture as thick as a marker's.
#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss,
    reason = "pixels of a picture"
)]
fn on_picture(picture: &mut image::RgbImage, drawn: &[Pos2], colour: image::Rgb<u8>) {
    let (width, height) = picture.dimensions();
    let on = |p: &Pos2| pos2(p.x * width as f32, p.y * height as f32);
    let pen = (PEN * width as f32).max(1.5);
    let pixel = |v: f32, most: u32| (v.max(0.0) as u32).min(most.saturating_sub(1));
    for (from, to) in drawn.iter().zip(drawn.iter().cycle().skip(1)) {
        let (from, to) = (on(from), on(to));
        let steps = (from.distance(to) / (pen * 0.5)).ceil().max(1.0);
        for i in 0..=steps as u32 {
            let dot = from.lerp(to, i as f32 / steps);
            for y in pixel(dot.y - pen, height)..=pixel(dot.y + pen, height) {
                for x in pixel(dot.x - pen, width)..=pixel(dot.x + pen, width) {
                    if pos2(x as f32 + 0.5, y as f32 + 0.5).distance(dot) <= pen {
                        picture.put_pixel(x, y, colour);
                    }
                }
            }
        }
    }
}

impl Gui {
    /// Holds the newest picture of a camera still, to draw around something on it.
    pub(super) fn point_at(&mut self) {
        let look = self.agent.profile.look.as_ref();
        let cameras: Vec<(String, String)> = look
            .map(nervros_core::profile::LookConfig::all_cameras)
            .unwrap_or_default()
            .into_iter()
            .map(|(name, camera)| (name, camera.image))
            .collect();
        self.point_with(cameras, 0);
    }

    fn point_with(&mut self, cameras: Vec<(String, String)>, camera: usize) {
        let Some((_, topic)) = cameras.get(camera) else {
            self.note("This robot's profile names no camera to point on");
            return;
        };
        let frame = self.agent.robot.frames(topic).ok();
        let frame = frame.and_then(|f| f.borrow().clone());
        let Some(picture) = frame.and_then(|f| f.to_rgb().ok()) else {
            self.note("No picture has come from the camera yet");
            return;
        };
        let size = [picture.width(), picture.height()].map(|v| usize::try_from(v).unwrap_or(0));
        let pixels = egui::ColorImage::from_rgb(size, picture.as_raw());
        let texture = self
            .ctx
            .load_texture("pointing", pixels, egui::TextureOptions::LINEAR);
        self.pointing = Some(Pointing {
            cameras,
            camera,
            picture,
            texture,
            drawn: Vec::new(),
            done: false,
        });
    }

    fn note(&mut self, why: &str) {
        let notice = crate::chat::Item::Notice(why.to_owned());
        self.chat.items.push(notice);
    }

    /// The picture over the views while something is pointed at.
    #[expect(
        clippy::too_many_lines,
        reason = "one view: its buttons, its picture and the pen"
    )]
    pub(super) fn pointing_view(&mut self, ui: &mut egui::Ui) {
        let Some(mut pointing) = self.pointing.take() else {
            return;
        };
        let (mut keep, mut other, mut take) = (true, None, false);
        let area = ui.max_rect();
        ui.painter().rect_filled(area, 0, theme::pan());
        let place = egui::UiBuilder::new().max_rect(area.shrink(14.0));
        let mut inner = ui.new_child(place);
        theme::apply(&mut inner);
        inner.horizontal(|ui| {
            ui.label(theme::title("Draw around it", 15.0));
            for (n, (name, _)) in pointing.cameras.iter().enumerate() {
                if pointing.cameras.len() < 2 {
                    break;
                }
                let name = crate::chat::capitalise(name);
                let button = if n == pointing.camera {
                    kit::primary(name)
                } else {
                    kit::quiet(name)
                };
                if ui.add(button).clicked() && n != pointing.camera {
                    other = Some(n);
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.add(kit::quiet("Close")).clicked() {
                    keep = false;
                }
                if ui.add(kit::quiet("New picture")).clicked() {
                    other = Some(pointing.camera);
                }
                take = ui
                    .add_enabled(pointing.done, kit::primary("This one"))
                    .on_hover_text("Puts the picture with your drawing in the message field")
                    .clicked();
            });
        });
        inner.add_space(8.0);
        let room = inner.available_rect_before_wrap();
        let size = pointing.texture.size_vec2();
        let fit = (room.width() / size.x).min(room.height() / size.y);
        let rect = Rect::from_center_size(room.center(), size * fit);
        kit::picture_at(&inner, rect, &pointing.texture, 8);
        let pen = inner.interact(rect, inner.id().with("pen"), Sense::drag());
        pen.widget_info(|| {
            egui::WidgetInfo::labeled(egui::WidgetType::Other, true, "Draw around it")
        });
        if pen.drag_started() {
            pointing.drawn.clear();
            pointing.done = false;
        }
        if let Some(p) = pen.interact_pointer_pos() {
            let share = (p - rect.min) / rect.size();
            let share = pos2(share.x.clamp(0.0, 1.0), share.y.clamp(0.0, 1.0));
            let last = pointing
                .drawn
                .last()
                .map(|l| rect.min + l.to_vec2() * rect.size());
            if last.is_none_or(|l| l.distance(p) > APART) {
                pointing.drawn.push(share);
            }
        }
        if pen.drag_stopped() {
            // A tap means what is under it: a small ring around it.
            if bounds(&pointing.drawn).size().max_elem() < 0.02
                && let Some(p) = pointing.drawn.first().copied()
            {
                let round = size.x / size.y;
                pointing.drawn = (0u8..20)
                    .map(|i| {
                        let (s, c) = (std::f32::consts::TAU * f32::from(i) / 20.0).sin_cos();
                        p + vec2(0.05 * c, 0.05 * round * s)
                    })
                    .collect();
            }
            pointing.done = pointing.drawn.len() > 2;
        }
        let on_screen: Vec<Pos2> = pointing
            .drawn
            .iter()
            .map(|p| rect.min + p.to_vec2() * rect.size())
            .collect();
        let line = Stroke::new(3.0, theme::warn());
        let painter = inner.painter();
        if pointing.done {
            painter.add(egui::Shape::closed_line(on_screen, line));
        } else {
            painter.add(egui::Shape::line(on_screen, line));
        }
        let edge = Stroke::new(1.0, theme::line());
        painter.rect_stroke(rect, CornerRadius::same(8), edge, StrokeKind::Outside);
        if pen.hovered() {
            inner.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
        }
        if inner.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape)) {
            keep = false;
        }
        if take {
            self.take_pointed(ui.ctx(), pointing);
        } else if let Some(camera) = other {
            self.point_with(pointing.cameras, camera);
        } else if keep {
            self.pointing = Some(pointing);
        }
    }

    /// Puts the picture with the drawing beside the message being written.
    fn take_pointed(&mut self, ctx: &egui::Context, mut pointing: Pointing) {
        let [red, green, blue, _] = theme::warn().to_array();
        let pen = image::Rgb([red, green, blue]);
        on_picture(&mut pointing.picture, &pointing.drawn, pen);
        let size = pointing.picture.dimensions();
        let at = bounds(&pointing.drawn);
        #[expect(clippy::cast_precision_loss, reason = "a picture's size")]
        let (wide, high) = (size.0 as f32, size.1 as f32);
        let about = format!(
            "drawn around x {:.0} to {:.0}, y {:.0} to {:.0} of {} x {}",
            at.left() * wide,
            at.right() * wide,
            at.top() * high,
            at.bottom() * high,
            size.0,
            size.1
        );
        let picture = image::DynamicImage::ImageRgb8(pointing.picture);
        self.attachments.add(ctx, &picture, about);
        if self.input.trim().is_empty() {
            "This one: ".clone_into(&mut self.input);
        }
        composer::cursor_to_end(ctx, &self.input);
        ctx.memory_mut(|m| m.request_focus(egui::Id::new(COMPOSER)));
    }
}

/// What was picked on the map, for a message that says "this one" or "here": the words to add.
pub(super) fn meant(text: &str, picked: &str) -> Option<String> {
    const POINTS: [&str; 7] = ["this", "that", "it", "here", "there", "these", "those"];
    let mut words = text.split(|c: char| !c.is_alphanumeric());
    let points = words.any(|w| POINTS.contains(&w.to_lowercase().as_str()));
    // What the message names itself needs no second name.
    let named = picked.split(' ').next().is_some_and(|id| text.contains(id));
    (points && !named).then(|| format!("{text} (picked on the map: {picked})"))
}

/// The line under the message field that says what "this one" would mean.
pub(super) fn meant_label(ui: &mut egui::Ui, picked: &str) {
    let text = format!("\"this one\" means {picked}");
    ui.label(RichText::new(text).size(11.5).color(theme::faint()));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_word_that_points_gets_what_was_picked() {
        let picked = "O12 (red mug)";
        assert_eq!(
            meant("Bring me this one", picked).as_deref(),
            Some("Bring me this one (picked on the map: O12 (red mug))")
        );
        assert_eq!(meant("Where is the kitchen?", picked), None);
        assert_eq!(
            meant("Is O12 still there?", picked),
            None,
            "it names the thing"
        );
        assert!(meant("Go there!", "x 1.00, y 2.00 on the map").is_some());
    }

    #[test]
    fn a_drawing_marks_the_picture_along_its_line_and_closes() {
        let mut picture = image::RgbImage::new(100, 100);
        let square = [
            pos2(0.2, 0.2),
            pos2(0.8, 0.2),
            pos2(0.8, 0.8),
            pos2(0.2, 0.8),
        ];
        on_picture(&mut picture, &square, image::Rgb([255, 0, 0]));
        for at in [(50, 20), (80, 50), (50, 80), (20, 50)] {
            assert_eq!(picture.get_pixel(at.0, at.1).0, [255, 0, 0], "{at:?}");
        }
        assert_eq!(picture.get_pixel(50, 50).0, [0, 0, 0]);
        let around = bounds(&square);
        assert!((around.width() - 0.6).abs() < 1e-6);
    }
}
