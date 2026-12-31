//! The window's colours, letters and spacing. Every panel applies this over the viewer's base style,
//! so chat, viewer and dock read as one app; [`crate::kit`] draws the parts with it.

use std::cell::Cell;
use std::sync::Arc;

use rerun::external::egui::{
    self, Align, Color32, CornerRadius, FontFamily, FontId, Frame, Layout, Margin, RichText,
    Stroke, TextStyle,
};

/// One set of colours. Neutral greys carry the window; a colour always says something.
struct Palette {
    /// Behind the panels, seen as the gaps between them.
    gap: Color32,
    /// The panels: chat, dock, strip.
    pan: Color32,
    /// Boxes on a panel.
    card: Color32,
    /// The header of a box, and what is under the pointer or chosen.
    head: Color32,
    /// Wells inside a box: facts, code, fields.
    inset: Color32,
    /// Buttons that are not the main one.
    button: Color32,
    /// Edges and separators.
    line: Color32,
    text: Color32,
    /// Secondary text.
    dim: Color32,
    /// Text that must not compete, still at 4.5:1 on a panel or a box.
    faint: Color32,
    accent: Color32,
    good: Color32,
    warn: Color32,
    bad: Color32,
    info: Color32,
    /// The robot's own words, and the world it keeps.
    robot: Color32,
    /// The agent's mind: models, trees, programs.
    mind: Color32,
    /// What is kept to run again.
    kept: Color32,
}

const fn rgb(red: u8, green: u8, blue: u8) -> Color32 {
    Color32::from_rgb(red, green, blue)
}

const GRAPHITE: Palette = Palette {
    gap: rgb(0x08, 0x09, 0x0a),
    pan: rgb(0x13, 0x15, 0x18),
    card: rgb(0x1b, 0x1e, 0x22),
    head: rgb(0x26, 0x2a, 0x30),
    inset: rgb(0x11, 0x13, 0x16),
    button: rgb(0x2a, 0x2e, 0x35),
    line: rgb(0x32, 0x37, 0x3f),
    text: rgb(0xf1, 0xf2, 0xf4),
    dim: rgb(0xa9, 0xaf, 0xb8),
    faint: rgb(0x82, 0x8a, 0x95),
    accent: rgb(0x3f, 0x7f, 0xf0),
    good: rgb(0x42, 0xc5, 0x85),
    warn: rgb(0xf2, 0xab, 0x3c),
    bad: rgb(0xf3, 0x64, 0x5f),
    info: rgb(0x6b, 0xb0, 0xff),
    robot: rgb(0x45, 0xc9, 0xc0),
    mind: rgb(0xab, 0x92, 0xff),
    kept: rgb(0xff, 0x83, 0xb9),
};

/// Black panels, light edges and text: for a sunlit screen or tired eyes.
const HIGH_CONTRAST: Palette = Palette {
    gap: rgb(0x00, 0x00, 0x00),
    pan: rgb(0x00, 0x00, 0x00),
    card: rgb(0x0d, 0x0e, 0x10),
    head: rgb(0x24, 0x27, 0x2c),
    inset: rgb(0x00, 0x00, 0x00),
    button: rgb(0x2f, 0x33, 0x3a),
    line: rgb(0x7c, 0x85, 0x92),
    text: rgb(0xff, 0xff, 0xff),
    dim: rgb(0xdd, 0xe1, 0xe7),
    faint: rgb(0xb9, 0xc0, 0xca),
    accent: rgb(0x3f, 0x7f, 0xf0),
    good: rgb(0x5f, 0xe8, 0xa5),
    warn: rgb(0xff, 0xc4, 0x58),
    bad: rgb(0xff, 0x8a, 0x85),
    info: rgb(0x92, 0xc7, 0xff),
    robot: rgb(0x6c, 0xe8, 0xdf),
    mind: rgb(0xc9, 0xb8, 0xff),
    kept: rgb(0xff, 0xa9, 0xcf),
};

// The window's own thread draws everything; tests draw theirs on threads of their own.
thread_local! {
    static CONTRAST: Cell<bool> = const { Cell::new(false) };
    static PRESENTING: Cell<bool> = const { Cell::new(false) };
}

fn now() -> &'static Palette {
    if high_contrast() {
        &HIGH_CONTRAST
    } else {
        &GRAPHITE
    }
}

/// Whether the high-contrast colours are in use.
pub fn high_contrast() -> bool {
    CONTRAST.get()
}

/// Takes the high-contrast colours, or goes back to the normal ones.
pub fn set_high_contrast(on: bool) {
    CONTRAST.set(on);
}

/// Whether an audience watches: ids, costs and what only an operator reads stay away.
pub fn presenting() -> bool {
    PRESENTING.get()
}

pub fn set_presenting(on: bool) {
    PRESENTING.set(on);
}

macro_rules! colours {
    ($($(#[$about:meta])* $name:ident = $field:ident;)*) => {
        $($(#[$about])* pub fn $name() -> Color32 { now().$field })*
    };
}

colours! {
    /// Behind the panels, seen as the gaps between them.
    gap = gap;
    /// The panels: chat, dock, strip.
    pan = pan;
    /// Boxes on a panel.
    card = card;
    /// The header of a box, and what is under the pointer or chosen.
    head = head;
    /// Wells inside a box: facts, code, fields.
    inset = inset;
    /// Buttons that are not the main one.
    button = button;
    /// Edges and separators.
    line = line;
    text = text;
    /// Secondary text.
    dim = dim;
    /// Text that must not compete.
    faint = faint;
    accent = accent;
    good = good;
    warn = warn;
    bad = bad;
    info = info;
    /// The robot's own words, and the world it keeps.
    robot = robot;
    /// The agent's mind: models, trees, programs.
    mind = mind;
    /// What is kept to run again.
    kept = kept;
}

/// The stop button, the one red that is always there.
pub const STOP: Color32 = rgb(0xd2, 0x3b, 0x3b);
/// The corner radius of boxes and panels; what sits inside a box takes two points less.
pub const RADIUS: u8 = 9;
/// The gap between the window's panels.
pub const GAP: i8 = 8;

/// `colour` over `under`, as strong as `share` of 1.
pub fn mix(colour: Color32, under: Color32, share: f32) -> Color32 {
    let lerp = |a: u8, b: u8| {
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "between two bytes"
        )]
        let v = (f32::from(b) + (f32::from(a) - f32::from(b)) * share).round() as u8;
        v
    };
    Color32::from_rgb(
        lerp(colour.r(), under.r()),
        lerp(colour.g(), under.g()),
        lerp(colour.b(), under.b()),
    )
}

/// The family of titles and of what a click does: Inter at weight 600.
fn semi() -> FontFamily {
    FontFamily::Name("Inter-SemiBold".into())
}

/// A title's font at `size` points.
pub fn bold(size: f32) -> FontId {
    FontId::new(size, semi())
}

/// Body text's font at `size` points.
pub fn body(size: f32) -> FontId {
    FontId::proportional(size)
}

/// Code and ids at `size` points.
pub fn mono(size: f32) -> FontId {
    FontId::monospace(size)
}

/// `text` as a title.
pub fn title(text: impl Into<String>, size: f32) -> RichText {
    RichText::new(text).font(bold(size)).color(now().text)
}

/// Adds the weight titles are set in; signs Inter lacks come from egui's own fonts.
pub fn install(ctx: &egui::Context) {
    use egui::epaint::text::{FontInsert, FontPriority, InsertFontFamily};
    let add = |name: &str, data: egui::FontData, priority: FontPriority| {
        ctx.add_font(FontInsert::new(
            name,
            data,
            vec![InsertFontFamily {
                family: semi(),
                priority,
            }],
        ));
    };
    add(
        "Inter-SemiBold",
        egui::FontData::from_static(include_bytes!("../fonts/Inter-SemiBold.otf")),
        FontPriority::Highest,
    );
    for (name, data) in egui::FontDefinitions::default().font_data {
        add(&name, Arc::unwrap_or_clone(data), FontPriority::Lowest);
    }
}

/// Applies the app's style to a panel: 14-point text, the palette, and text that wraps (the
/// viewer's style truncates it).
pub fn apply(ui: &mut egui::Ui) {
    let p = now();
    let style = ui.style_mut();
    for (text_style, font) in &mut style.text_styles {
        font.size = match text_style {
            TextStyle::Small => 12.0,
            TextStyle::Body => 14.0,
            TextStyle::Button => 13.0,
            TextStyle::Heading => 17.0,
            TextStyle::Monospace => 12.5,
            TextStyle::Name(_) => font.size,
        };
    }
    style.wrap_mode = Some(egui::TextWrapMode::Wrap);
    style.spacing.item_spacing = egui::vec2(8.0, 6.0);
    style.spacing.button_padding = egui::vec2(11.0, 4.0);
    style.spacing.interact_size.y = 22.0;
    style.spacing.scroll = egui::style::ScrollStyle::thin();
    let v = &mut style.visuals;
    // None, so `weak()` and `strong()` keep their tint.
    v.override_text_color = None;
    v.weak_text_color = Some(p.faint);
    v.panel_fill = p.pan;
    v.window_fill = p.card;
    v.window_stroke = Stroke::new(1.0, p.line);
    v.faint_bg_color = p.card;
    v.extreme_bg_color = p.inset;
    v.text_edit_bg_color = Some(p.inset);
    v.code_bg_color = p.inset;
    v.hyperlink_color = p.info;
    v.warn_fg_color = p.warn;
    v.error_fg_color = p.bad;
    v.selection.bg_fill = mix(p.accent, p.card, 0.55);
    v.selection.stroke = Stroke::new(1.0, p.text);
    v.widgets.noninteractive.fg_stroke.color = p.text;
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, p.line);
    let corners = CornerRadius::same(RADIUS - 2);
    for (w, fill, edge) in [
        (&mut v.widgets.inactive, p.button, 0.06),
        (&mut v.widgets.hovered, mix(p.text, p.button, 0.1), 0.16),
        (&mut v.widgets.active, mix(p.text, p.button, 0.18), 0.24),
        (&mut v.widgets.open, p.head, 0.16),
    ] {
        w.bg_fill = fill;
        w.weak_bg_fill = fill;
        w.bg_stroke = Stroke::new(1.0, mix(p.text, fill, edge));
        w.fg_stroke.color = p.text;
        w.corner_radius = corners;
        w.expansion = 0.0;
    }
}

/// A plain box on a panel.
pub fn plain_card() -> Frame {
    Frame::new()
        .fill(now().card)
        .stroke(Stroke::new(1.0, now().line))
        .corner_radius(CornerRadius::same(RADIUS))
        .inner_margin(Margin::same(12))
}

/// One row of a list: `text` on the left, truncated to what `buttons` on the right leaves it, so
/// a long text never squeezes them. `buttons` adds right to left.
pub fn row(
    ui: &mut egui::Ui,
    buttons: impl FnOnce(&mut egui::Ui),
    text: impl FnOnce(&mut egui::Ui),
) {
    ui.horizontal(|ui| {
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            buttons(ui);
            ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
                text(ui);
            });
        });
    });
}
