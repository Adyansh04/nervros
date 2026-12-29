//! What trials showed of something the robot keeps (a taught skill, a program, a note), under its
//! row: one that shows no gain stands out beside its **Forget**.

use nervros_core::memory::worth::{Gain, Kind, Trials};
use rerun::external::egui::{self, RichText};

use crate::theme;

/// The line for the `kind` called `name`, made or last changed at `made_s`; nothing where it was
/// never tried since.
pub fn line(ui: &mut egui::Ui, trials: &Trials, kind: Kind, name: &str, made_s: f64) {
    let Some(worth) = trials.of(kind, name, made_s) else {
        return;
    };
    let (color, advice) = match worth.gain {
        Gain::Helps => (theme::SUCCESS, "It earns its place."),
        Gain::Harms => (theme::WARN, "Forgetting it would help."),
        Gain::NotShown => (
            theme::WARN,
            "Forget it, or try it on more tasks: what does not help still costs the model \
             attention.",
        ),
    };
    ui.add(egui::Label::new(RichText::new(worth.said()).small().color(color)).wrap())
        .on_hover_text(format!(
            "Tried on the tasks of {} with {}, all but those it was made from. {advice}",
            worth.suite, worth.model
        ));
}
