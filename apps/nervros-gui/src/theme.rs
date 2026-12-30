//! The window's colours, letters and spacing. Every panel applies this over the viewer's base style,
//! so chat, viewer and dock read as one app; [`crate::kit`] draws the parts with it.

use std::sync::Arc;
use std::sync::atomic::{AtomicU8, Ordering};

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

const fn rgb(hex: u32) -> Color32 {
    let [_, r, g, b] = hex.to_be_bytes();
    Color32::from_rgb(r, g, b)
}

const GRAPHITE: Palette = Palette {
    gap: rgb(0x08_09_0a),
    pan: rgb(0x13_15_18),
    card: rgb(0x1b_1e_22),
    head: rgb(0x26_2a_30),
    inset: rgb(0x11_13_16),
    button: rgb(0x2a_2e_35),
    line: rgb(0x32_37_3f),
    text: rgb(0xf1_f2_f4),
    dim: rgb(0xa9_af_b8),
    faint: rgb(0x82_8a_95),
    accent: rgb(0x3f_7f_f0),
    good: rgb(0x42_c5_85),
    warn: rgb(0xf2_ab_3c),
    bad: rgb(0xf3_64_5f),
    info: rgb(0x6b_b0_ff),
    robot: rgb(0x45_c9_c0),
    mind: rgb(0xab_92_ff),
    kept: rgb(0xff_83_b9),
};

/// Black panels, light edges and text: for a sunlit screen or tired eyes.
const HIGH_CONTRAST: Palette = Palette {
    gap: rgb(0x00_00_00),
    pan: rgb(0x00_00_00),
    card: rgb(0x0d_0e_10),
    head: rgb(0x24_27_2c),
    inset: rgb(0x00_00_00),
    button: rgb(0x2f_33_3a),
    line: rgb(0x7c_85_92),
    text: rgb(0xff_ff_ff),
    dim: rgb(0xdd_e1_e7),
    faint: rgb(0xb9_c0_ca),
    accent: rgb(0x3f_7f_f0),
    good: rgb(0x5f_e8_a5),
    warn: rgb(0xff_c4_58),
    bad: rgb(0xff_8a_85),
    info: rgb(0x92_c7_ff),
    robot: rgb(0x6c_e8_df),
    mind: rgb(0xc9_b8_ff),
    kept: rgb(0xff_a9_cf),
};

/// Which palette is in use: 1 for high contrast.
static CONTRAST: AtomicU8 = AtomicU8::new(0);

fn now() -> &'static Palette {
    if high_contrast() {
        &HIGH_CONTRAST
    } else {
        &GRAPHITE
    }
}

/// Whether the high-contrast colours are in use.
pub fn high_contrast() -> bool {
    CONTRAST.load(Ordering::Relaxed) == 1
}

/// Takes the high-contrast colours, or goes back to the normal ones.
pub fn set_high_contrast(on: bool) {
    CONTRAST.store(u8::from(on), Ordering::Relaxed);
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
pub const STOP: Color32 = rgb(0xd2_3b_3b);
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

// STAND-INS until every tab is drawn with `kit`: remove.
pub fn status_card<R>(ui: &mut egui::Ui, colour: Color32, add: impl FnOnce(&mut egui::Ui) -> R) -> R {
    plain_card().stroke(Stroke::new(1.0, mix(colour, line(), 0.5))).show(ui, add).inner
}
pub fn section(ui: &mut egui::Ui, text: &str) {
    ui.label(title(text, 13.0));
}
pub fn chevron(ui: &mut egui::Ui, open: bool) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
    crate::kit::arrow(ui, rect.center(), open, faint());
}
pub fn disclosure(ui: &mut egui::Ui, id: egui::Id, label: impl Into<egui::WidgetText>, body: impl FnOnce(&mut egui::Ui)) -> egui::Response {
    egui::CollapsingHeader::new(label).id_salt(id).show(ui, body).header_response
}
