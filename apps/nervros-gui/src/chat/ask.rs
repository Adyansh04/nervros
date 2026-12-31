//! Questions: what only the operator knows, with answers to press and a line for their own words.

use std::cell::OnceCell;

use nervros_core::asks::{Question, Why};
use nervros_core::session::Command;
use rerun::external::egui::{self, Rect, Sense, Stroke, StrokeKind, WidgetInfo, WidgetType, vec2};

use super::Action;
use super::view::decode;
use crate::kit::{self, Boxed, Tone};
use crate::{icons, theme};

/// The height of a choice's picture.
const PICTURE_H: f32 = 104.0;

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
        let said = if answer.is_empty() {
            "No answer"
        } else {
            answer.as_str()
        };
        super::approval::line(
            ui,
            &icons::QUESTION,
            theme::info(),
            said,
            &ask.question.text,
        );
        return;
    }
    let send = |text: String| Action::Send(Command::Answer { id: ask.id, text });
    let why = match ask.question.why {
        Why::Model => "",
        Why::SeveralFit => "Several fit what you said.",
        Why::NotSaid => "You did not say, and the robot does not guess.",
        Why::RetriesUsed => "The robot does not try again by itself.",
        Why::Repeated => "Kept, it is a rule: the Agent tab lists it, with Remove.",
    };
    Boxed::new(
        ("ask", ask.id),
        Tone::Info,
        &icons::QUESTION,
        &ask.question.text,
    )
    .head(|h| h.about(why))
    .show(ui, |b| {
        if !ask.question.choices.is_empty() {
            b.body(|ui| {
                if let Some(n) = choices(ui, ask) {
                    actions.push(send(ask.question.choices[n].label.clone()));
                }
            });
        }
        b.foot(|ui| {
            let hint = if ask.question.choices.is_empty() {
                "Your answer"
            } else {
                "Or say it in your own words"
            };
            if let Some(text) = words_field(ui, egui::Id::new(("ask", ask.id)), hint) {
                actions.push(send(text));
            }
        });
    });
}

/// The answers to press: pictures two in a row when any has one, else buttons. The one pressed.
fn choices(ui: &mut egui::Ui, ask: &Ask) -> Option<usize> {
    let list = &ask.question.choices;
    if !(0..list.len()).any(|n| ask.picture(ui.ctx(), n).is_some()) {
        return ui
            .horizontal_wrapped(|ui| {
                let pressed = |(_, c): &(usize, &nervros_core::asks::Choice)| {
                    kit::quiet_in_row(ui, &c.label).clicked()
                };
                list.iter()
                    .enumerate()
                    .filter(pressed)
                    .map(|(n, _)| n)
                    .last()
            })
            .inner;
    }
    let gap = 8.0;
    let each = (ui.available_width() - gap) / 2.0;
    let mut pressed = None;
    for (r, row) in list.chunks(2).enumerate() {
        let texts: Vec<_> = row
            .iter()
            .map(|c| {
                let font = theme::bold(13.0);
                ui.painter()
                    .layout(c.label.clone(), font, theme::text(), each - 20.0)
            })
            .collect();
        let tallest = texts.iter().map(|t| t.size().y).fold(0.0, f32::max);
        let size = vec2(ui.available_width(), PICTURE_H + tallest + 16.0);
        let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
        for (c, text) in texts.into_iter().enumerate() {
            let n = r * 2 + c;
            #[expect(clippy::cast_precision_loss, reason = "0 or 1")]
            let left = rect.min + vec2(c as f32 * (each + gap), 0.0);
            let at = Rect::from_min_size(left, vec2(each, size.y));
            let response = ui.interact(at, ui.id().with(("choice", ask.id, n)), Sense::click());
            let name = &list[n].label;
            response.widget_info(|| WidgetInfo::labeled(WidgetType::Button, true, name));
            let edge = if response.hovered() {
                theme::accent()
            } else {
                theme::line()
            };
            let corners = theme::RADIUS - 1;
            ui.painter().rect(
                at,
                corners,
                theme::inset(),
                Stroke::new(1.0, edge),
                StrokeKind::Inside,
            );
            let picture = Rect::from_min_size(at.min, vec2(each, PICTURE_H)).shrink(1.0);
            if let Some(texture) = ask.picture(ui.ctx(), n) {
                kit::picture_at(ui, picture, texture, corners - 1);
            }
            let below = at.left_top() + vec2(10.0, PICTURE_H + 7.0);
            ui.painter().galley(below, text, theme::text());
            if response
                .on_hover_cursor(egui::CursorIcon::PointingHand)
                .clicked()
            {
                pressed = Some(n);
            }
        }
    }
    pressed
}

/// One line for the operator's own words, kept under `id` while they type: the text once they
/// press Enter.
pub(super) fn words_field(ui: &mut egui::Ui, id: egui::Id, hint: &str) -> Option<String> {
    let mut text: String = ui.data(|d| d.get_temp(id)).unwrap_or_default();
    // A request shows in the chat and among the approvals: one text, but a field for each, or
    // both would take what is typed.
    let field = ui.make_persistent_id(id);
    let field = kit::field(ui, field, hint, &mut text);
    let said = field.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
    let said = (said && !text.trim().is_empty()).then(|| std::mem::take(&mut text));
    ui.data_mut(|d| d.insert_temp(id, text));
    said.map(|s| s.trim().to_owned())
}

#[cfg(test)]
mod tests {
    use egui_kittest::kittest::Queryable as _;
    use rerun::external::egui::accesskit::Role;

    use super::*;

    #[test]
    fn a_request_shown_twice_takes_what_is_typed_once() {
        let said = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
        let told = std::rc::Rc::clone(&said);
        let mut harness = crate::testkit::harness(egui::vec2(400.0, 160.0), move |ui| {
            for side in ["the chat", "the approvals"] {
                ui.push_id(side, |ui| {
                    told.borrow_mut()
                        .extend(words_field(ui, egui::Id::new("change"), "Say it"));
                });
            }
        });
        harness.run_steps(2);
        let fields = |h: &egui_kittest::Harness<'_>| h.get_all_by_role(Role::TextInput).count();
        assert_eq!(fields(&harness), 2);
        harness
            .get_all_by_role(Role::TextInput)
            .next()
            .unwrap()
            .click();
        harness.run_steps(2);
        harness.event(egui::Event::Text("go".to_owned()));
        harness.run_steps(2);
        harness.key_press(egui::Key::Enter);
        harness.run_steps(2);
        assert_eq!(*said.borrow(), ["go"]);
    }
}
