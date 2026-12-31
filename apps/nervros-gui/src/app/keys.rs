//! The key sheet: while `?` is held, every button shows its key and a sheet lists them all.

use rerun::external::egui::{
    self, Align2, CornerRadius, Id, Key, LayerId, Order, Rect, Stroke, StrokeKind, pos2, vec2,
};

use crate::theme;

/// Every key, by what it is for.
const SHEET: [(&str, &[(&str, &str)]); 4] = [
    (
        "The robot",
        &[
            ("Stop the mission", "Ctrl+Shift+S"),
            ("Stop the reply", "Esc"),
            ("Talk, while held", "Ctrl+M"),
            ("Point at something", "Ctrl+Shift+O"),
        ],
    ),
    (
        "The message field",
        &[
            ("Send", "Enter"),
            ("A new line", "Shift+Enter"),
            ("Name a thing or a place", "@"),
            ("Earlier messages", "Up, Down"),
        ],
    ),
    (
        "The views",
        &[
            ("Follow the robot", "Ctrl+Shift+F"),
            ("Camera wall", "Ctrl+Shift+W"),
            ("Back to live", "Ctrl+Shift+L"),
            ("The strip under them", "Ctrl+Shift+J"),
            ("The right side", "Ctrl+Shift+D"),
            ("Its tabs in order", "Ctrl+1 to 0"),
        ],
    ),
    (
        "The window",
        &[
            ("Find a command", "Ctrl+K"),
            ("Workspaces", "F1 to F4"),
            ("Keep it as a workspace", "Shift+F1 to F4"),
            ("Larger, smaller", "Ctrl + and -"),
            ("High contrast", "Ctrl+Shift+H"),
            ("Presenter mode", "Ctrl+Shift+P"),
            ("Frame meter", "Ctrl+Shift+U"),
        ],
    ),
];

type Marks = Vec<(Rect, String)>;

fn store() -> Id {
    Id::new("nervros_keys")
}

/// Whether `?` is held, where no text is being written.
pub(crate) fn held(ctx: &egui::Context) -> bool {
    ctx.memory(|m| m.focused().is_none()) && ctx.input(|i| i.key_down(Key::Questionmark))
}

/// Says which key does what the button over `rect` does; it shows while the sheet is held.
pub(crate) fn mark(ctx: &egui::Context, rect: Rect, key: impl Into<String>) {
    if held(ctx) {
        ctx.data_mut(|d| {
            d.get_temp_mut_or_default::<Marks>(store())
                .push((rect, key.into()));
        });
    }
}

/// Draws the keys over the buttons and the sheet over the window, while `?` is held.
pub(super) fn sheet(ctx: &egui::Context) {
    if !held(ctx) {
        return;
    }
    let marks = ctx.data_mut(|d| std::mem::take(d.get_temp_mut_or_default::<Marks>(store())));
    let painter = ctx.layer_painter(LayerId::new(Order::Tooltip, store()));
    let columns = [&SHEET[..2], &SHEET[2..]];
    let (line, wide) = (25.0, 300.0);
    let tall = |c: &[(&str, &[(&str, &str)])]| {
        #[expect(clippy::cast_precision_loss, reason = "a handful of lines")]
        c.iter()
            .map(|(_, keys)| 38.0 + line * keys.len() as f32)
            .sum::<f32>()
    };
    let height = columns.iter().map(|c| tall(c)).fold(0.0, f32::max) + 34.0;
    let size = vec2(2.0 * wide + 66.0, height);
    let rect = Rect::from_center_size(ctx.content_rect().center(), size);
    let edge = Stroke::new(1.0, theme::line());
    let corners = CornerRadius::same(theme::RADIUS + 3);
    painter.rect(rect, corners, theme::pan(), edge, StrokeKind::Outside);
    for (c, groups) in columns.iter().enumerate() {
        let x = rect.left() + if c == 0 { 22.0 } else { 44.0 + wide };
        let mut y = rect.top() + 18.0;
        for (name, keys) in *groups {
            let left = Align2::LEFT_CENTER;
            painter.text(
                pos2(x, y + 9.0),
                left,
                name,
                theme::bold(14.0),
                theme::text(),
            );
            y += 28.0;
            for (what, key) in *keys {
                painter.text(
                    pos2(x, y + 9.0),
                    left,
                    what,
                    theme::body(13.0),
                    theme::dim(),
                );
                let right = pos2(x + wide, y + 9.0);
                let text =
                    painter.layout_no_wrap((*key).to_owned(), theme::mono(12.0), theme::text());
                let back = Rect::from_min_size(
                    pos2(right.x - text.size().x - 14.0, y),
                    vec2(text.size().x + 14.0, 19.0),
                );
                painter.rect(back, 5, theme::card(), edge, StrokeKind::Inside);
                painter.galley(back.center() - text.size() / 2.0, text, theme::text());
                y += line;
            }
            y += 10.0;
        }
    }
    let mut drawn: Vec<Rect> = Vec::new();
    for (at, key) in marks {
        let text = painter.layout_no_wrap(key, theme::bold(10.5), theme::gap());
        let size = text.size() + vec2(8.0, 4.0);
        let mut back = Rect::from_center_size(at.center_top() + vec2(0.0, 3.0), size);
        // Over small buttons side by side, one key stands above the other.
        while let Some(other) = drawn.iter().find(|r| r.intersects(back)) {
            back = back.translate(vec2(0.0, other.top() - back.bottom() - 2.0));
        }
        drawn.push(back);
        // The sheet hides what is under it: a key drawn over it would name nothing.
        if rect.intersects(back) {
            continue;
        }
        painter.rect_filled(back, 4, theme::warn());
        painter.galley(back.min + vec2(4.0, 2.0), text, theme::gap());
    }
}
