//! Naming with `@`: while the operator types `@mu`, the things, rooms and places it may be, to
//! choose with the arrows or a click; the message then says the name and its id, so no word of it
//! is left to guess.

use nervros_core::profile::PlaceConfig;
use rerun::external::egui::{
    self, CornerRadius, Frame, Key, Margin, Modifiers, Rect, Sense, Stroke, WidgetInfo, WidgetType,
    pos2, vec2,
};
use rerun::external::re_ui::Icon;
use serde_json::Value;

use super::live::Thing;
use crate::kit::{self, Tone};
use crate::{icons, theme};

/// How many the list shows.
const SHOWN: usize = 7;
const ROW: f32 = 30.0;

/// Something that can be named.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Named {
    /// Its id in the world model; empty for a place.
    pub id: String,
    pub name: String,
    pub kind: Kind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Kind {
    Thing,
    Room,
    Place,
}

impl Kind {
    fn look(self) -> (&'static Icon, Tone, &'static str) {
        match self {
            Self::Thing => (&icons::MARK, Tone::Robot, "thing"),
            Self::Room => (&icons::ROOM, Tone::Info, "room"),
            Self::Place => (&icons::MISSION, Tone::Accent, "place"),
        }
    }
}

impl Named {
    /// As a message says it: the name, with the id that settles which one.
    fn said(&self) -> String {
        if self.id.is_empty() {
            self.name.clone()
        } else {
            format!("{} ({})", self.name, self.id)
        }
    }
}

/// The word after an `@` being typed, by its place in characters.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Typed {
    from: usize,
    to: usize,
    pub words: String,
}

/// All that can be named.
pub(super) fn all(things: &[Thing], rooms: Option<&Value>, places: &[PlaceConfig]) -> Vec<Named> {
    let things = things.iter().map(|t| Named {
        id: t.id.clone(),
        name: t.name.clone(),
        kind: Kind::Thing,
    });
    let rooms = rooms.and_then(|r| r["rooms"].as_array());
    let rooms = rooms.into_iter().flatten().filter_map(|r| {
        Some(Named {
            id: r["id"].as_str()?.to_owned(),
            name: super::live::plain_name(&nervros_core::room_label(r)?.replace('_', " ")),
            kind: Kind::Room,
        })
    });
    let places = places.iter().map(|p| Named {
        id: String::new(),
        name: p.name.replace('_', " "),
        kind: Kind::Place,
    });
    places.chain(rooms).chain(things).collect()
}

/// What is typed after an `@` that starts a word, up to `cursor`; a name has at most three words.
fn typed(text: &str, cursor: usize) -> Option<Typed> {
    let before: Vec<char> = text.chars().take(cursor).collect();
    let at = before.iter().rposition(|c| *c == '@')?;
    let starts = at == 0 || before[at - 1].is_whitespace() || before[at - 1] == '(';
    let words: String = before[at + 1..].iter().collect();
    let short = words.split(' ').count() <= 3 && !words.contains('\n') && !words.starts_with(' ');
    (starts && short).then_some(Typed {
        from: at,
        to: cursor,
        words,
    })
}

/// The name being typed in the field `id`, if one is.
pub(super) fn typing(ctx: &egui::Context, id: egui::Id, text: &str) -> Option<Typed> {
    if !text.contains('@') {
        return None;
    }
    let state = egui::TextEdit::load_state(ctx, id)?;
    let range = state.cursor.char_range()?;
    typed(text, range.primary.index.into())
}

/// Those `words` may mean, the best first: a name that begins with it, one with a word that does,
/// one that holds it, or its id.
pub(super) fn matching(all: Vec<Named>, words: &str) -> Vec<Named> {
    let words = words.trim().to_lowercase();
    let rank = |n: &Named| -> Option<u8> {
        let name = n.name.to_lowercase();
        if words.is_empty() || name.starts_with(&words) {
            Some(0)
        } else if name.split(' ').any(|w| w.starts_with(&words)) {
            Some(1)
        } else if n.id.to_lowercase().starts_with(&words) {
            Some(2)
        } else if name.contains(&words) {
            Some(3)
        } else {
            None
        }
    };
    let mut found: Vec<(u8, Named)> = all
        .into_iter()
        .filter_map(|n| rank(&n).map(|r| (r, n)))
        .collect();
    found.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.name.cmp(&b.1.name)));
    found.into_iter().take(SHOWN).map(|(_, n)| n).collect()
}

/// The arrows move `at` through a list of `len`, Enter or Tab takes the one it is at; the index
/// taken.
pub(super) fn keys(ui: &egui::Ui, at: &mut usize, len: usize) -> Option<usize> {
    if len == 0 {
        *at = 0;
        return None;
    }
    *at = (*at).min(len - 1);
    ui.input_mut(|i| {
        if i.consume_key(Modifiers::NONE, Key::ArrowUp) {
            *at = at.checked_sub(1).unwrap_or(len - 1);
        }
        if i.consume_key(Modifiers::NONE, Key::ArrowDown) {
            *at = (*at + 1) % len;
        }
        let taken = i.consume_key(Modifiers::NONE, Key::Enter)
            || i.consume_key(Modifiers::NONE, Key::Tab);
        taken.then_some(*at)
    })
}

/// The list over the message field at `under`; the index pressed.
pub(super) fn list(
    ctx: &egui::Context,
    under: Rect,
    found: &[Named],
    at: usize,
) -> Option<usize> {
    if found.is_empty() {
        return None;
    }
    #[expect(clippy::cast_precision_loss, reason = "a handful of rows")]
    let height = found.len() as f32 * ROW + 12.0;
    let mut pressed = None;
    egui::Area::new(egui::Id::new("nervros_names"))
        .order(egui::Order::Foreground)
        .fixed_pos(pos2(under.left(), under.top() - height - 6.0))
        .show(ctx, |ui| {
            theme::apply(ui);
            Frame::new()
                .fill(theme::head())
                .stroke(Stroke::new(1.0, theme::line()))
                .corner_radius(CornerRadius::same(theme::RADIUS))
                .inner_margin(Margin::same(5))
                .show(ui, |ui| {
                    ui.spacing_mut().item_spacing.y = 0.0;
                    let width = under.width() - 12.0;
                    for (n, named) in found.iter().enumerate() {
                        if row(ui, width, named, n == at) {
                            pressed = Some(n);
                        }
                    }
                });
        });
    pressed
}

fn row(ui: &mut egui::Ui, width: f32, named: &Named, on: bool) -> bool {
    let (rect, response) = ui.allocate_exact_size(vec2(width, ROW), Sense::click());
    let (icon, tone, kind) = named.kind.look();
    let said = named.said();
    response.widget_info(|| WidgetInfo::selected(WidgetType::Button, true, on, &said));
    let painter = ui.painter();
    if on || response.hovered() {
        let fill = theme::mix(theme::accent(), theme::head(), 0.35);
        painter.rect_filled(rect, 6, fill);
    }
    let y = rect.center().y;
    let square = Rect::from_center_size(pos2(rect.left() + 17.0, y), vec2(20.0, 20.0));
    kit::tile_at(ui, square, icon, tone.colour());
    let left = egui::Align2::LEFT_CENTER;
    let ink = theme::text();
    painter.text(pos2(rect.left() + 36.0, y), left, &named.name, theme::bold(13.0), ink);
    let about = if named.id.is_empty() {
        kind.to_owned()
    } else {
        format!("{kind} {}", named.id)
    };
    let right = egui::Align2::RIGHT_CENTER;
    painter.text(pos2(rect.right() - 9.0, y), right, about, theme::body(12.0), theme::dim());
    response.clicked()
}

/// `text` with `named` in place of what was typed for it.
pub(super) fn put(text: &str, typed: &Typed, named: &Named) -> String {
    let before: String = text.chars().take(typed.from).collect();
    let after: String = text.chars().skip(typed.to).collect();
    let gap = if after.starts_with([' ', '.', ',', '?', '!']) {
        ""
    } else {
        " "
    };
    format!("{before}{}{gap}{after}", named.said())
}

/// Puts the field's cursor behind the name that was put in.
pub(super) fn cursor_after(ctx: &egui::Context, id: egui::Id, typed: &Typed, named: &Named) {
    let mut state = egui::TextEdit::load_state(ctx, id).unwrap_or_default();
    let end = typed.from + named.said().chars().count() + 1;
    let end = egui::text::CCursor::new(end);
    let range = egui::text::CCursorRange::one(end);
    state.cursor.set_char_range(Some(range));
    state.store(ctx, id);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn named(id: &str, name: &str, kind: Kind) -> Named {
        Named {
            id: id.to_owned(),
            name: name.to_owned(),
            kind,
        }
    }

    #[test]
    fn an_at_that_starts_a_word_is_a_name_and_an_address_is_not() {
        assert_eq!(typed("bring @red mu", 13).unwrap().words, "red mu");
        assert_eq!(typed("bring @red mug to me", 14).unwrap().words, "red mug");
        assert_eq!(typed("me@example", 10), None);
        assert_eq!(typed("@ the table", 11), None);
        assert_eq!(typed("@one two three four", 19), None);
    }

    #[test]
    fn the_best_match_leads_and_the_id_settles_which() {
        let all = vec![
            named("O2", "coffee mug", Kind::Thing),
            named("O1", "mug", Kind::Thing),
            named("O3", "smug cat", Kind::Thing),
            named("", "office desk", Kind::Place),
        ];
        let found = matching(all, "mug");
        let names: Vec<&str> = found.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(names, ["mug", "coffee mug", "smug cat"]);
        let typed = typed("bring @mug, please", 10).unwrap();
        assert_eq!(put("bring @mug, please", &typed, &found[0]), "bring mug (O1), please");
    }
}
