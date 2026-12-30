//! Mission reports, as the model read them.

use rerun::external::egui::{self, CornerRadius, Frame, Margin, RichText, Stroke};

use crate::{icons, kit, theme};

/// A report from the robot, not the agent: its own colour, so the two never read as one voice.
pub(super) fn report(ui: &mut egui::Ui, text: &str) {
    Frame::new()
        .fill(theme::mix(theme::robot(), theme::card(), 0.07))
        .stroke(Stroke::new(
            1.0,
            theme::mix(theme::robot(), theme::line(), 0.3),
        ))
        .corner_radius(CornerRadius::same(theme::RADIUS))
        .inner_margin(Margin::symmetric(10, 8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal_top(|ui| {
                kit::icon(ui, &icons::ROBOT, 17.0, theme::robot());
                ui.vertical(|ui| {
                    ui.spacing_mut().item_spacing.y = 2.0;
                    let robot = RichText::new("Robot").font(theme::bold(13.0));
                    ui.label(robot.color(theme::robot()));
                    let told = report_text(text);
                    let told = RichText::new(crate::audience::report(&told)).size(13.0);
                    ui.add(egui::Label::new(told).wrap());
                });
            });
        });
}

/// A robot report as the operator reads it: what happened, with mission ids cut to their first
/// eight characters and without the marks that tell the model what came from the world; the
/// line after it tells the model what to do next.
pub(super) fn report_text(text: &str) -> String {
    let first = text.lines().next().unwrap_or(text);
    // A job's result comes fenced as world text; it reads as the job's card shows it.
    let first = match (first.find("<world>"), first.rfind("</world>")) {
        (Some(open), Some(close)) if open < close => format!(
            "{}{}{}",
            &first[..open],
            super::job::readable(&first[open + "<world>".len()..close]),
            &first[close + "</world>".len()..]
        ),
        _ => first.to_owned(),
    };
    short_ids(&nervros_core::tools::unfenced(&first))
}

/// `text` with each mission id cut to its first eight characters, as the operator reads ids.
pub(super) fn short_ids(text: &str) -> String {
    text.split(' ')
        .map(|w| {
            let id = w.len() == 36 && w.chars().all(|c| c.is_ascii_hexdigit() || c == '-');
            match w.get(..8) {
                Some(short) if id => short,
                _ => w,
            }
        })
        .collect::<Vec<_>>()
        .join(" ")
}
