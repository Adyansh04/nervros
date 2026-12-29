//! Question cards: what only the operator knows, with answers to press and a line for their own
//! words.

use std::cell::OnceCell;

use nervros_core::asks::{Question, Why};
use nervros_core::session::Command;
use rerun::external::egui;
use rerun::external::egui::{CornerRadius, Frame, Margin, RichText};
use rerun::external::re_ui::{ReButton, UiExt as _, icons};

use super::Action;
use super::view::decode;
use crate::theme;

/// The height of a choice's picture.
const PICTURE_H: f32 = 72.0;

/// A question asked of the operator, and its answer once it has one.
#[derive(Clone)]
pub struct Ask {
    pub(super) id: u64,
    pub(super) question: Question,
    /// `None` while it waits; then the answer, empty when nobody gave one.
    pub(super) answer: Option<String>,
    /// Each choice's picture, uploaded on first draw.
    textures: Vec<OnceCell<Option<egui::TextureHandle>>>,
}

impl Ask {
    pub(super) fn new(id: u64, question: Question) -> Self {
        Self {
            id,
            textures: vec![OnceCell::new(); question.choices.len()],
            question,
            answer: None,
        }
    }

    /// The picture of choice `n`, if it came with one.
    fn picture(&self, ctx: &egui::Context, n: usize) -> Option<&egui::TextureHandle> {
        let upload = || {
            let pixels = decode(self.question.choices.get(n)?.picture.as_ref()?)?;
            let name = format!("ask-{}-{n}", self.id);
            Some(ctx.load_texture(name, pixels, egui::TextureOptions::LINEAR))
        };
        self.textures.get(n)?.get_or_init(upload).as_ref()
    }
}

/// The question with its choices, or once answered one line of what was asked and said.
pub(super) fn ask_card(ui: &mut egui::Ui, ask: &Ask, actions: &mut Vec<Action>) {
    if let Some(answer) = &ask.answer {
        answered(ui, ask, answer);
        return;
    }
    let send = |text: String| Action::Send(Command::Answer { id: ask.id, text });
    theme::status_card(ui, theme::INFO, |ui| {
        ui.set_width(ui.available_width());
        ui.horizontal(|ui| {
            ui.small_icon(&icons::HELP, Some(theme::INFO));
            ui.add(egui::Label::new(RichText::new(&ask.question.text).strong().size(14.5)).wrap());
        });
        let why = match ask.question.why {
            Why::Model => "",
            Why::SeveralFit => "Several fit what you said.",
            Why::NotSaid => "You did not say, and the robot does not guess.",
            Why::RetriesUsed => "The robot does not try again by itself.",
            Why::Repeated => "Kept, it is a rule: the Agent tab lists it, with Remove.",
        };
        if !why.is_empty() {
            ui.label(RichText::new(why).size(12.5).color(theme::DIM));
        }
        ui.add_space(2.0);
        if (0..ask.question.choices.len()).any(|n| ask.picture(ui.ctx(), n).is_some()) {
            for (n, choice) in ask.question.choices.iter().enumerate() {
                ui.horizontal(|ui| {
                    if let Some(texture) = ask.picture(ui.ctx(), n) {
                        ui.add(
                            egui::Image::new(texture)
                                .max_height(PICTURE_H)
                                .max_width(PICTURE_H * 1.4)
                                .corner_radius(CornerRadius::same(6)),
                        );
                    }
                    if ui.add(ReButton::new(&choice.label).secondary()).clicked() {
                        actions.push(send(choice.label.clone()));
                    }
                });
            }
        } else {
            ui.horizontal_wrapped(|ui| {
                for choice in &ask.question.choices {
                    if ui.add(ReButton::new(&choice.label).secondary()).clicked() {
                        actions.push(send(choice.label.clone()));
                    }
                }
            });
        }
        ui.add_space(2.0);
        let hint = if ask.question.choices.is_empty() {
            "Your answer"
        } else {
            "Or say it in your own words"
        };
        if let Some(text) = words_field(ui, egui::Id::new(("ask", ask.id)), hint) {
            actions.push(send(text));
        }
    });
}

fn answered(ui: &mut egui::Ui, ask: &Ask, answer: &str) {
    Frame::new()
        .fill(theme::SURFACE)
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::symmetric(10, 6))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal_wrapped(|ui| {
                ui.small_icon(&icons::HELP, Some(theme::FAINT));
                let question = RichText::new(&ask.question.text)
                    .size(13.0)
                    .color(theme::DIM);
                ui.label(question);
                if answer.is_empty() {
                    ui.label(RichText::new("No answer").color(theme::FAINT));
                } else {
                    ui.label(RichText::new(answer).strong());
                }
            });
        });
}

/// One line for the operator's own words, kept under `id` while they type: the text once they
/// press Enter.
pub(super) fn words_field(ui: &mut egui::Ui, id: egui::Id, hint: &str) -> Option<String> {
    let mut text: String = ui.data(|d| d.get_temp(id)).unwrap_or_default();
    let field = ui.add(
        egui::TextEdit::singleline(&mut text)
            .id(id.with("field"))
            .hint_text(hint)
            .desired_width(ui.available_width()),
    );
    let said = field.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
    let said = (said && !text.trim().is_empty()).then(|| std::mem::take(&mut text));
    ui.data_mut(|d| d.insert_temp(id, text));
    said.map(|s| s.trim().to_owned())
}
