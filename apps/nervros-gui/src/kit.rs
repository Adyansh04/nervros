//! The parts every panel is made of: boxes and rows that fold, framed groups, tiles, chips, facts.
//!
//! A header is measured first and painted in one go, so a long list stays cheap to draw. Each part
//! that takes a click tells its name to a screen reader, which is also how the tests press it.

use std::borrow::Cow;
use std::fmt::Debug;
use std::hash::Hash;
use std::sync::Arc;

use rerun::external::egui::collapsing_header::CollapsingState;
use rerun::external::egui::text::{LayoutJob, TextFormat, TextWrapping};
use rerun::external::egui::{
    self, Button, Color32, CornerRadius, CursorIcon, FontId, Frame, Galley, Key, Margin, Modifiers,
    Pos2, Rect, Response, RichText, Sense, Stroke, StrokeKind, Ui, WidgetInfo, WidgetType, pos2,
    vec2,
};
use rerun::external::re_ui::Icon;

use crate::audience;
use crate::theme::{self, RADIUS, mix};

/// The side of the tinted square an icon sits in.
const TILE: f32 = 24.0;
/// What a fold arrow takes at the right of a header.
const ARROW: f32 = 18.0;
/// The width of a header's bar.
const BAR: f32 = 84.0;
/// Below this a list of tiles has one column.
const TWO_COLUMNS: f32 = 300.0;

/// What tells one part's fold state from another's.
pub trait Salt: Hash + Debug {}

impl<T: Hash + Debug> Salt for T {}

/// What a thing is or how it stands: one colour for it everywhere in the window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tone {
    /// Waiting, off, or of no state.
    Plain,
    Accent,
    Good,
    Warn,
    Bad,
    /// Running, or for information.
    Info,
    /// The robot's own words, and the world it keeps.
    Robot,
    /// The agent's mind: models, trees, programs.
    Mind,
    /// What is kept to run again.
    Kept,
}

impl Tone {
    pub fn colour(self) -> Color32 {
        match self {
            Self::Plain => theme::faint(),
            Self::Accent => theme::accent(),
            Self::Good => theme::good(),
            Self::Warn => theme::warn(),
            Self::Bad => theme::bad(),
            Self::Info => theme::info(),
            Self::Robot => theme::robot(),
            Self::Mind => theme::mind(),
            Self::Kept => theme::kept(),
        }
    }
}

/// Text of several fonts and colours as one piece.
pub fn job(parts: &[(&str, FontId, Color32)]) -> LayoutJob {
    let mut job = LayoutJob::default();
    for (text, font, colour) in parts {
        job.append(text, 0.0, TextFormat::simple(font.clone(), *colour));
    }
    job
}

/// `text` laid out in at most `rows` rows of `width`, cut with an ellipsis past them.
pub fn cut(ui: &Ui, mut text: LayoutJob, width: f32, rows: usize) -> Arc<Galley> {
    text.wrap = TextWrapping {
        max_width: width.max(8.0),
        max_rows: rows,
        break_anywhere: rows == 1,
        overflow_character: Some('…'),
    };
    ui.painter().layout_job(text)
}

/// `icon` over `rect` in `colour`.
pub fn icon_at(ui: &Ui, rect: Rect, icon: &Icon, colour: Color32) {
    icon.as_image()
        .tint(colour)
        .fit_to_exact_size(rect.size())
        .paint_at(ui, rect);
}

/// `texture` over all of `rect`, what does not fit of its longer side cut away.
pub fn picture_at(ui: &Ui, rect: Rect, texture: &egui::TextureHandle, corners: u8) {
    let have = texture.size_vec2();
    let (want, has) = (rect.aspect_ratio(), have.x / have.y.max(1.0));
    let keep = if has > want {
        vec2(want / has, 1.0)
    } else {
        vec2(1.0, has / want)
    };
    egui::Image::new((texture.id(), have))
        .uv(Rect::from_center_size(pos2(0.5, 0.5), keep))
        .corner_radius(CornerRadius::same(corners))
        .paint_at(ui, rect);
}

/// `icon` in the text's line, `side` points wide.
pub fn icon(ui: &mut Ui, icon: &Icon, side: f32, colour: Color32) -> Response {
    let (rect, response) = ui.allocate_exact_size(vec2(side, side), Sense::hover());
    icon_at(ui, rect, icon, colour);
    response
}

/// `icon` in a square tinted by what it is about.
pub fn tile_at(ui: &Ui, rect: Rect, icon: &Icon, colour: Color32) {
    ui.painter().rect_filled(
        rect,
        CornerRadius::same(if rect.height() > 22.0 { 7 } else { 6 }),
        mix(colour, theme::card(), 0.2),
    );
    icon_at(ui, rect.shrink(rect.height() * 0.19), icon, colour);
}

/// The arrow of a part that folds: right while it is shut, down while it is open.
pub fn arrow(ui: &Ui, centre: Pos2, open: bool, colour: Color32) {
    let [a, b, c] = if open {
        [vec2(-3.6, -1.8), vec2(0.0, 1.8), vec2(3.6, -1.8)]
    } else {
        [vec2(-1.8, -3.6), vec2(1.8, 0.0), vec2(-1.8, 3.6)]
    };
    ui.painter().add(egui::Shape::line(
        vec![centre + a, centre + b, centre + c],
        Stroke::new(1.6, colour),
    ));
}

/// A state or a kind as a filled label.
pub fn chip(ui: &mut Ui, text: &str, tone: Tone) -> Response {
    let text = ui
        .painter()
        .layout_no_wrap(text.to_owned(), theme::bold(12.0), tone.colour());
    let (rect, response) = ui.allocate_exact_size(text.size() + vec2(16.0, 5.0), Sense::hover());
    chip_at(ui, rect, text, tone);
    response
}

fn chip_at(ui: &Ui, rect: Rect, text: Arc<Galley>, tone: Tone) {
    let colour = tone.colour();
    ui.painter().rect_filled(
        rect,
        CornerRadius::same(5),
        mix(colour, theme::card(), 0.22),
    );
    let at = rect.center() - text.size() / 2.0;
    ui.painter().galley(at, text, colour);
}

/// How many of something a header counts.
fn count_at(ui: &Ui, left: Pos2, count: usize) -> f32 {
    let text = ui
        .painter()
        .layout_no_wrap(count.to_string(), theme::bold(11.5), theme::dim());
    let size = vec2((text.size().x + 13.0).max(20.0), 18.0);
    let rect = Rect::from_min_size(pos2(left.x, left.y - size.y / 2.0), size);
    ui.painter().rect(
        rect,
        CornerRadius::same(9),
        theme::inset(),
        Stroke::new(1.0, theme::line()),
        StrokeKind::Inside,
    );
    let at = rect.center() - text.size() / 2.0;
    ui.painter().galley(at, text, theme::dim());
    size.x
}

/// The colour a thing has on the map or in a plot, before its name.
fn swatch_at(ui: &Ui, centre: Pos2, colour: Color32) {
    ui.painter().rect_filled(
        Rect::from_center_size(centre, vec2(9.0, 9.0)),
        CornerRadius::same(3),
        colour,
    );
}

/// The one button of a place that does what the place is for.
pub fn primary(text: impl Into<String>) -> Button<'static> {
    Button::new(
        RichText::new(text)
            .font(theme::bold(13.0))
            .color(Color32::WHITE),
    )
    .fill(theme::accent())
    .stroke(Stroke::new(1.0, mix(Color32::WHITE, theme::accent(), 0.12)))
    .wrap_mode(egui::TextWrapMode::Extend)
}

/// Any other button.
pub fn quiet(text: impl Into<String>) -> Button<'static> {
    Button::new(RichText::new(text).size(13.0)).wrap_mode(egui::TextWrapMode::Extend)
}

/// A [`quiet`] button in a row that wraps, for words of any length: those too long for the row
/// take all of it, over several lines.
pub fn quiet_in_row(ui: &mut Ui, text: &str) -> Response {
    let row = ui.max_rect().width();
    let words = job(&[(text, theme::body(13.0), theme::text())]);
    let words = ui.painter().layout_job(words).size().x;
    if words + 2.0 * ui.spacing().button_padding.x <= row {
        return ui.add(quiet(text));
    }
    let down = egui::Layout::top_down(egui::Align::Min);
    let wrapped = quiet(text).wrap_mode(egui::TextWrapMode::Wrap);
    ui.allocate_ui_with_layout(vec2(row, 0.0), down, |ui| ui.add(wrapped))
        .inner
}

/// A button that is only an icon; `name` says what it does, on hover and to a screen reader.
pub fn icon_button(ui: &mut Ui, icon: &Icon, name: &str) -> Response {
    let (rect, response) = ui.allocate_exact_size(vec2(28.0, 26.0), Sense::click());
    if ui.is_rect_visible(rect) {
        let on = response.hovered() || response.has_focus();
        if on {
            ui.painter()
                .rect_filled(rect, CornerRadius::same(RADIUS - 2), theme::head());
        }
        let colour = if on { theme::text() } else { theme::dim() };
        icon_at(
            ui,
            Rect::from_center_size(rect.center(), vec2(17.0, 17.0)),
            icon,
            colour,
        );
    }
    response.widget_info(|| WidgetInfo::labeled(WidgetType::Button, true, name));
    response.on_hover_text(name)
}

/// What each of several things in a row took or will take, as one bar: its share of the whole,
/// its state, and how much of it is done (0 to 1).
pub fn segments(ui: &mut Ui, width: f32, parts: &[(f32, Tone, f32)]) {
    let (rect, _) = ui.allocate_exact_size(vec2(width, 6.0), Sense::hover());
    segments_at(ui, rect, parts);
}

pub fn segments_at(ui: &Ui, rect: Rect, parts: &[(f32, Tone, f32)]) {
    let gap = 4.0;
    #[expect(clippy::cast_precision_loss, reason = "a plan's steps")]
    let room = rect.width() - gap * parts.len().saturating_sub(1) as f32;
    let whole: f32 = parts.iter().map(|p| p.0).sum::<f32>().max(f32::EPSILON);
    let mut x = rect.left();
    for (share, tone, done) in parts {
        let part = Rect::from_min_size(
            pos2(x, rect.top()),
            vec2((room * share / whole).max(3.0), rect.height()),
        );
        let corners = CornerRadius::same(3);
        ui.painter().rect_filled(part, corners, theme::line());
        if *done > 0.0 {
            let filled = Rect::from_min_size(
                part.min,
                vec2(part.width() * done.clamp(0.0, 1.0), part.height()),
            );
            ui.painter().rect_filled(filled, corners, tone.colour());
        }
        x += part.width() + gap;
    }
}

/// Facts about a thing, a name and a value a row; long values wrap in their column.
pub fn facts<K: AsRef<str>, V: AsRef<str>>(ui: &mut Ui, facts: &[(K, V)]) {
    let width = ui.available_width();
    let names = (width * 0.36).clamp(72.0, 140.0);
    for (name, value) in facts {
        let name = ui.painter().layout(
            name.as_ref().to_owned(),
            theme::body(13.0),
            theme::dim(),
            names,
        );
        let value = ui.painter().layout(
            audience::words(value.as_ref()).into_owned(),
            theme::body(13.0),
            theme::text(),
            (width - names - 12.0).max(40.0),
        );
        let height = name.size().y.max(value.size().y);
        let (rect, response) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
        if ui.is_rect_visible(rect) {
            let said = format!("{}: {}", name.text(), value.text());
            response.widget_info(|| WidgetInfo::labeled(WidgetType::Label, true, &said));
            ui.painter().galley(rect.min, name, theme::dim());
            ui.painter()
                .galley(rect.min + vec2(names + 12.0, 0.0), value, theme::text());
        }
    }
}

/// Runs `body` on a well: facts, code, a field, a shade darker than the box it is in.
pub fn well<R>(ui: &mut Ui, body: impl FnOnce(&mut Ui) -> R) -> R {
    Frame::new()
        .fill(theme::inset())
        .stroke(Stroke::new(1.0, theme::line()))
        .corner_radius(CornerRadius::same(RADIUS - 2))
        .inner_margin(Margin::symmetric(10, 7))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            body(ui)
        })
        .inner
}

/// Runs `body` in all the room there is and no more: what a panel shows must not widen it.
pub fn within<R>(ui: &mut Ui, body: impl FnOnce(&mut Ui) -> R) -> R {
    let (rect, _) = ui.allocate_exact_size(ui.available_size(), Sense::hover());
    let mut inner = ui.new_child(egui::UiBuilder::new().max_rect(rect));
    inner.shrink_clip_rect(rect);
    body(&mut inner)
}

/// A field for one line of text; `hint` shows while it is empty.
pub fn field(ui: &mut Ui, id: egui::Id, hint: &str, text: &mut String) -> Response {
    let edit = egui::TextEdit::singleline(text)
        .id(id)
        .hint_text(RichText::new(hint).size(13.0).color(theme::faint()))
        .font(theme::body(13.0))
        .margin(Margin::symmetric(9, 5))
        .desired_width(f32::INFINITY);
    ui.add(edit)
}

/// One of a list to choose from with the arrows or a click: a command, or something to name.
pub struct Choice<'a> {
    /// What a reader of the screen calls it.
    pub name: &'a str,
    pub icon: &'static Icon,
    pub tone: Tone,
    pub text: LayoutJob,
    /// What stands at its right, and the keys that do the same.
    pub about: &'a str,
    pub keys: &'a str,
    pub enabled: bool,
}

/// The height of a [`choice`].
pub const CHOICE: f32 = 30.0;

/// A row to choose, `on` while the arrows are at it.
pub fn choice(ui: &mut Ui, choice: Choice<'_>, on: bool) -> Response {
    let size = vec2(ui.available_width(), CHOICE);
    let sense = if choice.enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let (rect, response) = ui.allocate_exact_size(size, sense);
    let named = (choice.enabled, choice.name);
    response.widget_info(|| WidgetInfo::selected(WidgetType::Button, named.0, on, named.1));
    if !ui.is_rect_visible(rect) {
        return response;
    }
    if on || (choice.enabled && response.hovered()) {
        let fill = theme::mix(theme::accent(), theme::head(), 0.35);
        ui.painter().rect_filled(rect, 6, fill);
    }
    let y = rect.center().y;
    let square = Rect::from_center_size(pos2(rect.left() + 17.0, y), vec2(20.0, 20.0));
    let colour = if choice.enabled {
        choice.tone.colour()
    } else {
        theme::faint()
    };
    tile_at(ui, square, choice.icon, colour);
    let mut right = rect.right() - 9.0;
    if !choice.keys.is_empty() {
        let keys = job(&[(choice.keys, theme::body(11.5), theme::dim())]);
        let keys = cut(ui, keys, rect.width() * 0.4, 1);
        let cap = Rect::from_min_max(
            pos2(right - keys.size().x - 12.0, y - 9.5),
            pos2(right, y + 9.5),
        );
        let edge = Stroke::new(1.0, theme::line());
        ui.painter()
            .rect(cap, 5, theme::inset(), edge, StrokeKind::Inside);
        let at = pos2(cap.left() + 6.0, y - keys.size().y / 2.0);
        ui.painter().galley(at, keys, theme::dim());
        right = cap.left() - 9.0;
    }
    if !choice.about.is_empty() {
        let about = job(&[(choice.about, theme::body(12.0), theme::dim())]);
        let about = cut(ui, about, rect.width() * 0.4, 1);
        right -= about.size().x;
        let at = pos2(right, y - about.size().y / 2.0);
        ui.painter().galley(at, about, theme::dim());
        right -= 9.0;
    }
    let left = rect.left() + 36.0;
    let text = cut(ui, choice.text, right - left, 1);
    let at = pos2(left, y - text.size().y / 2.0);
    if choice.enabled {
        ui.painter().galley(at, text, theme::text());
    } else {
        ui.painter()
            .galley_with_override_text_color(at, text, theme::faint());
    }
    response
}

/// The arrows move `at` through a list of `len`, Enter or Tab takes the one it is at; the index
/// taken.
pub fn steer(ui: &Ui, at: &mut usize, len: usize) -> Option<usize> {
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
        let taken =
            i.consume_key(Modifiers::NONE, Key::Enter) || i.consume_key(Modifiers::NONE, Key::Tab);
        taken.then_some(*at)
    })
}

/// What a place says while it has nothing to show.
pub fn empty(ui: &mut Ui, text: &str) {
    ui.add(egui::Label::new(RichText::new(text).size(13.0).color(theme::dim())).wrap());
}

/// What a header shows at its left.
#[derive(Clone, Copy)]
pub enum Lead {
    None,
    /// An icon in a tinted square.
    Icon(&'static Icon, Tone),
    /// A step's number, or its mark once it ended.
    Step(usize, Step),
    /// The colour a thing has elsewhere.
    Swatch(Color32),
    /// Something under way.
    Busy,
}

/// How a step stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    Waiting,
    Running,
    Done,
    Failed,
    Stopped,
}

impl Step {
    pub fn tone(self) -> Tone {
        match self {
            Self::Waiting => Tone::Plain,
            Self::Running => Tone::Info,
            Self::Done => Tone::Good,
            Self::Failed => Tone::Bad,
            Self::Stopped => Tone::Warn,
        }
    }
}

impl Lead {
    fn width(self) -> f32 {
        match self {
            Self::None => 0.0,
            Self::Icon(..) | Self::Step(..) => TILE + 10.0,
            Self::Swatch(_) => 18.0,
            Self::Busy => 24.0,
        }
    }

    fn paint(self, ui: &Ui, left: Pos2) {
        let square = Rect::from_min_size(pos2(left.x, left.y - TILE / 2.0), vec2(TILE, TILE));
        match self {
            Self::None => {}
            Self::Icon(icon, tone) => tile_at(ui, square, icon, tone.colour()),
            Self::Step(n, step) => {
                let colour = step.tone().colour();
                let (fill, ink) = match step {
                    Step::Waiting => (theme::head(), theme::dim()),
                    Step::Done => (mix(colour, theme::card(), 0.24), colour),
                    Step::Running | Step::Failed | Step::Stopped => (colour, theme::inset()),
                };
                ui.painter()
                    .rect_filled(square, CornerRadius::same(7), fill);
                let mark = match step {
                    Step::Done => Some(&crate::icons::OK),
                    Step::Failed => Some(&crate::icons::BAD),
                    Step::Stopped => Some(&crate::icons::STOP),
                    Step::Waiting | Step::Running => None,
                };
                match mark {
                    Some(icon) => icon_at(ui, square.shrink(4.5), icon, ink),
                    None => {
                        ui.painter().text(
                            square.center(),
                            egui::Align2::CENTER_CENTER,
                            n,
                            theme::bold(12.5),
                            ink,
                        );
                    }
                }
            }
            Self::Swatch(colour) => swatch_at(ui, pos2(left.x + 5.0, left.y), colour),
            Self::Busy => busy_at(ui, pos2(left.x + 8.0, left.y), 14.0),
        }
    }
}

/// Eight dots, one lit in turn eight times a second: a spinner that redrew at the screen's rate
/// would redraw the viewer with it for as long as it shows.
pub fn busy_at(ui: &Ui, centre: Pos2, size: f32) {
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "a step of eight, from a time that is never negative"
    )]
    let lit = (ui.input(|i| i.time) * 8.0).rem_euclid(8.0) as u8;
    for k in 0u8..8 {
        let angle = f32::from(k) * std::f32::consts::TAU / 8.0;
        let at = centre + size * 0.42 * vec2(angle.cos(), angle.sin());
        let alpha = if k == lit { 1.0 } else { 0.3 };
        ui.painter()
            .circle_filled(at, size * 0.11, theme::info().gamma_multiply(alpha));
    }
    ui.ctx()
        .request_repaint_after(std::time::Duration::from_millis(125));
}

/// A header: what leads it, a title over a line about it, and what stands at its right.
pub struct Head<'a> {
    lead: Lead,
    title: Cow<'a, str>,
    size: f32,
    /// Rows the title may take before it is cut.
    rows: usize,
    about: Option<LayoutJob>,
    /// Rows the line about it may take.
    about_rows: usize,
    count: Option<usize>,
    chip: Option<(String, Tone)>,
    /// How much of the whole, as a short bar before what stands at the right.
    bar: Option<(f32, Tone)>,
    /// The colours of what is under it, as dots.
    dots: Vec<Color32>,
    right: String,
    pad: egui::Vec2,
}

impl<'a> Head<'a> {
    pub fn new(lead: Lead, title: &'a str) -> Self {
        Self {
            lead,
            title: audience::words(title),
            size: 14.0,
            rows: 3,
            about: None,
            about_rows: 2,
            count: None,
            chip: None,
            bar: None,
            dots: Vec::new(),
            right: String::new(),
            pad: vec2(11.0, 8.0),
        }
    }

    /// A line under the title; none when `text` is empty.
    pub fn about(mut self, text: impl Into<String>) -> Self {
        let text = text.into();
        if !text.is_empty() {
            let text = audience::words(&text);
            self.about = Some(job(&[(&text, theme::body(12.0), theme::dim())]));
        }
        self
    }

    /// The same, of several fonts and colours, in up to `rows` rows.
    pub fn about_job(mut self, text: LayoutJob, rows: usize) -> Self {
        self.about = Some(text);
        self.about_rows = rows;
        self
    }

    pub fn count(mut self, n: usize) -> Self {
        self.count = Some(n);
        self
    }

    pub fn chip(mut self, text: impl Into<String>, tone: Tone) -> Self {
        self.chip = Some((text.into(), tone));
        self
    }

    /// How much of the whole (0 to 1), as a short bar at the right.
    pub fn bar(mut self, share: f32, tone: Tone) -> Self {
        self.bar = Some((share, tone));
        self
    }

    /// The colours of what is under it, a dot each, at the right.
    pub fn dots(mut self, colours: Vec<Color32>) -> Self {
        self.dots = colours;
        self
    }

    /// Draws it alone, as the header of a panel.
    pub fn alone(self, ui: &mut Ui) -> Response {
        self.show(ui, None, 0.0).response
    }

    /// Quiet text at the right, such as how long it took.
    pub fn right(mut self, text: impl Into<String>) -> Self {
        self.right = text.into();
        self
    }

    pub fn size(mut self, points: f32) -> Self {
        self.size = points;
        self
    }

    /// One row of title, cut where it runs out of room.
    pub fn one_row(mut self) -> Self {
        self.rows = 1;
        self
    }

    /// Draws it over the width there is, `reserved` of it left free at the right for a button;
    /// `open` turns its arrow, none draws none. The response is the whole header's.
    #[expect(
        clippy::too_many_lines,
        reason = "one header, measured and painted in one go"
    )]
    fn show(self, ui: &mut Ui, open: Option<bool>, reserved: f32) -> Header {
        let width = ui.available_width();
        let back = ui.painter().add(egui::Shape::Noop);
        let left = self.pad.x + self.lead.width();
        let chip = self.chip.map(|(text, tone)| {
            let text = ui
                .painter()
                .layout_no_wrap(text, theme::bold(12.0), tone.colour());
            (text.size() + vec2(16.0, 5.0), text, tone)
        });
        let quiet = (!self.right.is_empty()).then(|| {
            ui.painter()
                .layout_no_wrap(self.right, theme::body(12.5), theme::dim())
        });
        let mut right = self.pad.x + reserved;
        if open.is_some() {
            right += ARROW;
        }
        right += chip.as_ref().map_or(0.0, |c| c.0.x + 9.0);
        right += quiet.as_ref().map_or(0.0, |q| q.size().x + 9.0);
        right += if self.bar.is_some() { BAR + 12.0 } else { 0.0 };
        #[expect(clippy::cast_precision_loss, reason = "a few dots")]
        let dots = self.dots.len() as f32 * 13.0;
        right += dots;
        let counted = if self.count.is_some() { 34.0 } else { 0.0 };
        let room = (width - left - right - counted).max(48.0);
        let title = cut(
            ui,
            job(&[(&self.title, theme::bold(self.size), theme::text())]),
            room,
            self.rows,
        );
        let about = self
            .about
            .map(|about| cut(ui, about, room, self.about_rows));
        let text = title.size().y + about.as_ref().map_or(0.0, |a| a.size().y + 1.0);
        let least = if matches!(self.lead, Lead::Icon(..) | Lead::Step(..)) {
            TILE
        } else {
            18.0
        };
        let sense = if open.is_some() {
            Sense::click()
        } else {
            Sense::hover()
        };
        let height = text.max(least) + 2.0 * self.pad.y;
        let (rect, response) = ui.allocate_exact_size(vec2(width, height), sense);
        let name = &*self.title;
        let more = about.as_ref().map(|a| a.text().to_owned());
        response.widget_info(|| {
            let mut info = match open {
                Some(open) => WidgetInfo::selected(WidgetType::CollapsingHeader, true, open, name),
                None => WidgetInfo::labeled(WidgetType::Label, true, name),
            };
            info.current_text_value.clone_from(&more);
            info
        });
        if ui.is_rect_visible(rect) {
            let y = rect.center().y;
            self.lead.paint(ui, pos2(rect.left() + self.pad.x, y));
            let mut at = pos2(rect.left() + left, y - text / 2.0);
            let after = title.size().x;
            let first = title.rows.first().map_or(18.0, |r| r.height());
            ui.painter().galley(at, title, theme::text());
            if let Some(n) = self.count {
                count_at(ui, at + vec2(after + 9.0, first / 2.0), n);
            }
            if let Some(about) = about {
                at.y = y + text / 2.0 - about.size().y;
                ui.painter().galley(at, about, theme::dim());
            }
            let mut x = rect.right() - self.pad.x;
            if let Some(open) = open {
                arrow(ui, pos2(x - 6.0, y), open, theme::dim());
                x -= ARROW;
            }
            x -= reserved;
            if let Some((size, text, tone)) = chip {
                let at = Rect::from_min_size(pos2(x - size.x, y - size.y / 2.0), size);
                chip_at(ui, at, text, tone);
                x -= size.x + 9.0;
            }
            if let Some(quiet) = quiet {
                let at = pos2(x - quiet.size().x, y - quiet.size().y / 2.0);
                x -= quiet.size().x + 9.0;
                ui.painter().galley(at, quiet, theme::dim());
            }
            for colour in self.dots.iter().rev() {
                swatch_at(ui, pos2(x - 5.0, y), *colour);
                x -= 13.0;
            }
            if let Some((share, tone)) = self.bar {
                let at = Rect::from_min_size(pos2(x - BAR, y - 3.0), vec2(BAR, 6.0));
                segments_at(ui, at, &[(1.0, tone, share)]);
            }
        }
        let response = if open.is_some() {
            response.on_hover_cursor(CursorIcon::PointingHand)
        } else {
            response
        };
        Header { response, back }
    }
}

/// A header once drawn, its background still to come: its corners depend on what follows it.
struct Header {
    response: Response,
    back: egui::layers::ShapeIdx,
}

impl Header {
    /// Fills it with `colour`, a little lighter under the pointer; `top` and `bottom` tell which
    /// of its corners are the box's.
    fn fill(&self, ui: &Ui, colour: Color32, top: bool, bottom: bool) {
        // One less than the frame's: the header lies inside its line.
        let r = |on: bool| if on { RADIUS - 1 } else { 0 };
        let corners = CornerRadius {
            nw: r(top),
            ne: r(top),
            sw: r(bottom),
            se: r(bottom),
        };
        let lit = self.response.sense.senses_click() && self.response.hovered();
        let colour = if lit {
            mix(
                theme::text(),
                if colour.a() == 0 {
                    theme::card()
                } else {
                    colour
                },
                0.05,
            )
        } else {
            colour
        };
        let shape = egui::epaint::RectShape::filled(self.response.rect, corners, colour);
        ui.painter().set(self.back, shape);
    }
}

/// Puts `widget` over `rect`, whatever is laid out next staying where it would be.
pub fn put(ui: &mut Ui, salt: impl Salt, rect: Rect, widget: impl egui::Widget) -> Response {
    let layout = egui::Layout::centered_and_justified(egui::Direction::TopDown);
    let place = egui::UiBuilder::new()
        .id_salt(salt)
        .max_rect(rect)
        .layout(layout);
    ui.new_child(place).add(widget)
}

/// A line across a box between its parts.
pub fn divider(ui: &mut Ui, colour: Color32) {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 1.0), Sense::hover());
    ui.painter()
        .hline(rect.x_range(), rect.center().y, Stroke::new(1.0, colour));
}

/// The body or the foot of a box.
fn part(ui: &mut Ui, margin: Margin, body: impl FnOnce(&mut Ui)) {
    Frame::new().inner_margin(margin).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.spacing_mut().item_spacing.y = 7.0;
        body(ui);
    });
}

/// A box: a plan, an approval, an incident, a stack. Its state tints its header and its edge, and
/// a click on the header folds it.
pub struct Boxed<'a> {
    id: egui::Id,
    tone: Tone,
    head: Head<'a>,
    open: bool,
}

impl<'a> Boxed<'a> {
    pub fn new(id: impl Salt, tone: Tone, icon: &'static Icon, title: &'a str) -> Self {
        Self {
            id: egui::Id::new(id),
            tone,
            head: Head::new(Lead::Icon(icon, tone), title),
            open: true,
        }
    }

    /// Changes its header.
    pub fn head(mut self, change: impl FnOnce(Head<'a>) -> Head<'a>) -> Self {
        self.head = change(self.head);
        self
    }

    /// Starts folded.
    pub fn folded(mut self) -> Self {
        self.open = false;
        self
    }

    /// Draws it; `parts` adds the body and the foot.
    pub fn show(self, ui: &mut Ui, parts: impl FnOnce(&mut Parts<'_>)) {
        let id = ui.make_persistent_id(self.id);
        let mut state = CollapsingState::load_with_default_open(ui.ctx(), id, self.open);
        let colour = self.tone.colour();
        let edge = mix(colour, theme::line(), 0.48);
        Frame::new()
            .fill(theme::card())
            .stroke(Stroke::new(1.0, edge))
            .corner_radius(CornerRadius::same(RADIUS))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.spacing_mut().item_spacing.y = 0.0;
                let head = self.head.show(ui, Some(state.is_open()), 0.0);
                if head.response.clicked() {
                    state.toggle(ui);
                }
                let alone = state.openness(ui.ctx()) <= 0.0;
                let mut all = Parts {
                    ui,
                    state,
                    line: mix(colour, theme::line(), 0.3),
                    footed: false,
                };
                parts(&mut all);
                let footed = all.footed;
                let fill = mix(colour, theme::card(), 0.14);
                head.fill(ui, fill, true, alone && !footed);
            });
    }
}

/// What is under a box's header.
pub struct Parts<'u> {
    ui: &'u mut Ui,
    state: CollapsingState,
    line: Color32,
    footed: bool,
}

impl Parts<'_> {
    /// What the box is about: hidden while it is folded.
    pub fn body(&mut self, add: impl FnOnce(&mut Ui)) {
        self.state.show_body_unindented(self.ui, |ui| {
            ui.spacing_mut().item_spacing.y = 0.0;
            let margin = Margin {
                left: 11,
                right: 11,
                top: 10,
                bottom: 11,
            };
            part(ui, margin, add);
        });
    }

    /// What can be done about it, across the bottom: there while the box is folded, too.
    pub fn foot(&mut self, add: impl FnOnce(&mut Ui)) {
        self.footed = true;
        divider(self.ui, self.line);
        part(self.ui, Margin::symmetric(11, 9), add);
    }
}

/// Rows in one box under a header that folds them all: `rows` draws them, each with a
/// [`divider`] before it.
pub fn list_box(
    ui: &mut Ui,
    id: impl Salt,
    head: Head<'_>,
    open: bool,
    rows: impl FnOnce(&mut Ui),
) {
    let id = ui.make_persistent_id(id);
    let mut state = CollapsingState::load_with_default_open(ui.ctx(), id, open);
    Frame::new()
        .fill(theme::card())
        .stroke(Stroke::new(1.0, theme::line()))
        .corner_radius(CornerRadius::same(RADIUS))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 0.0;
            let head = head.show(ui, Some(state.is_open()), 0.0);
            if head.response.clicked() {
                state.toggle(ui);
            }
            let alone = state.openness(ui.ctx()) <= 0.0;
            head.fill(ui, theme::head(), true, alone);
            state.show_body_unindented(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                rows(ui);
            });
        });
}

/// A framed group of a tab: what is in it, how much, and one thing to do with all of it.
pub struct Group<'a> {
    id: egui::Id,
    head: Head<'a>,
    action: Option<(&'a str, &'a str, bool)>,
    open: bool,
}

impl<'a> Group<'a> {
    pub fn new(icon: &'static Icon, tone: Tone, title: &'a str) -> Self {
        Self {
            id: egui::Id::new(("group", title)),
            head: Head::new(Lead::Icon(icon, tone), title).one_row(),
            action: None,
            open: true,
        }
    }

    pub fn count(mut self, n: usize) -> Self {
        self.head = self.head.count(n);
        self
    }

    /// A button in the header, with what it does on hover; `main` when it is what the group is for.
    pub fn action(mut self, label: &'a str, about: &'a str, main: bool) -> Self {
        self.action = Some((label, about, main));
        self
    }

    /// Starts folded.
    pub fn folded(mut self) -> Self {
        self.open = false;
        self
    }

    /// Draws it; true when its button was pressed.
    pub fn show(self, ui: &mut Ui, body: impl FnOnce(&mut Ui)) -> bool {
        let id = ui.make_persistent_id(self.id);
        let mut state = CollapsingState::load_with_default_open(ui.ctx(), id, self.open);
        let mut pressed = false;
        Frame::new()
            .fill(mix(theme::card(), theme::pan(), 0.5))
            .stroke(Stroke::new(1.0, theme::line()))
            .corner_radius(CornerRadius::same(RADIUS))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.spacing_mut().item_spacing.y = 0.0;
                let button = self.action.map(|(label, about, main)| {
                    let width = ui
                        .painter()
                        .layout_no_wrap(label.to_owned(), theme::bold(13.0), theme::text())
                        .size()
                        .x;
                    (label, about, main, width + 26.0)
                });
                let reserved = button.as_ref().map_or(0.0, |b| b.3 + 6.0);
                let header = self.head.show(ui, Some(state.is_open()), reserved);
                let head = &header.response;
                if let Some((label, about, main, width)) = button {
                    let right = head.rect.right() - 11.0 - ARROW;
                    let at = Rect::from_center_size(
                        pos2(right - width / 2.0, head.rect.center().y),
                        vec2(width, 26.0),
                    );
                    let button = if main { primary(label) } else { quiet(label) };
                    pressed = put(ui, label, at, button).on_hover_text(about).clicked();
                }
                if head.clicked() && !pressed {
                    state.toggle(ui);
                }
                let alone = state.openness(ui.ctx()) <= 0.0;
                header.fill(ui, theme::card(), true, alone);
                state.show_body_unindented(ui, |ui| {
                    ui.spacing_mut().item_spacing.y = 0.0;
                    divider(ui, theme::line());
                    part(ui, Margin::same(9), body);
                });
            });
        ui.add_space(4.0);
        pressed
    }
}

/// How a row that folds stands among the others.
#[derive(Clone, Copy, PartialEq)]
pub enum Row {
    /// In a frame of its own, its edge in this colour when it wants a look.
    Own(Option<Color32>),
    /// One of several in a box, over the box's fill.
    Flush,
    /// The same, the last of them: it has the box's lower corners.
    Last,
}

/// A row that unfolds to more about it: a step, a call, a room, a minute of events. Returns the
/// header's response, for what else a press of it does.
pub fn fold(
    ui: &mut Ui,
    id: impl Salt,
    head: Head<'_>,
    kind: Row,
    open: bool,
    body: impl FnOnce(&mut Ui),
) -> Response {
    let id = ui.make_persistent_id(id);
    let mut state = CollapsingState::load_with_default_open(ui.ctx(), id, open);
    let rows = |ui: &mut Ui, fill: Color32| {
        ui.spacing_mut().item_spacing.y = 0.0;
        let own = matches!(kind, Row::Own(_));
        let header = head.show(ui, Some(state.is_open()), 0.0);
        if header.response.clicked() {
            state.toggle(ui);
        }
        let alone = state.openness(ui.ctx()) <= 0.0;
        header.fill(ui, fill, own, alone && kind != Row::Flush);
        state.show_body_unindented(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 0.0;
            part(
                ui,
                Margin {
                    left: 11,
                    right: 11,
                    top: 2,
                    bottom: 10,
                },
                body,
            );
        });
        header.response
    };
    match kind {
        Row::Own(edge) => {
            Frame::new()
                .fill(theme::inset())
                .stroke(Stroke::new(1.0, edge.unwrap_or(theme::line())))
                .corner_radius(CornerRadius::same(RADIUS))
                .show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    rows(ui, theme::inset())
                })
                .inner
        }
        Row::Flush | Row::Last => rows(ui, Color32::TRANSPARENT),
    }
}

/// One thing of a list as a small box.
#[derive(Default)]
pub struct Tile<'a> {
    pub name: &'a str,
    /// Its colour on the map or its state; none draws no swatch.
    pub colour: Option<Color32>,
    pub about: String,
    /// The first words of `about`, set in the tile's colour: what the thing is.
    pub kind: &'a str,
    /// What unfolds.
    pub facts: Vec<(&'a str, String)>,
    /// Code that unfolds under them.
    pub code: &'a str,
    /// Its buttons, each with what it does on hover.
    pub actions: Vec<(&'a str, &'a str)>,
    /// Said where a button would be, when there is none to press.
    pub note: &'a str,
}

/// Paddings and gaps of a tile.
const TILE_PAD: f32 = 10.0;
const TILE_GAP: f32 = 8.0;
const TILE_BUTTON: f32 = 25.0;

impl Tile<'_> {
    fn folds(&self) -> bool {
        !self.facts.is_empty() || !self.code.is_empty()
    }
}

struct Measured {
    name: Arc<Galley>,
    about: Option<Arc<Galley>>,
    height: f32,
}

fn measure(ui: &Ui, tile: &Tile<'_>, width: f32) -> Measured {
    let room = width - 2.0 * TILE_PAD;
    let side =
        if tile.colour.is_some() { 17.0 } else { 0.0 } + if tile.folds() { 14.0 } else { 0.0 };
    let name = cut(
        ui,
        job(&[(
            &audience::words(tile.name),
            theme::bold(13.5),
            theme::text(),
        )]),
        room - side,
        2,
    );
    let about = (!tile.about.is_empty() || !tile.kind.is_empty()).then(|| {
        let colour = tile.colour.unwrap_or(theme::dim());
        let mut text = LayoutJob::default();
        if !tile.kind.is_empty() {
            text.append(
                tile.kind,
                0.0,
                TextFormat::simple(theme::bold(12.0), colour),
            );
        }
        if !tile.about.is_empty() {
            let lead = if tile.kind.is_empty() { 0.0 } else { 5.0 };
            let plain = TextFormat::simple(theme::body(12.0), theme::dim());
            text.append(&audience::words(&tile.about), lead, plain);
        }
        cut(ui, text, room, 3)
    });
    let foot = if tile.actions.is_empty() && tile.note.is_empty() {
        0.0
    } else {
        TILE_BUTTON + 7.0
    };
    let height =
        2.0 * TILE_PAD + name.size().y + about.as_ref().map_or(0.0, |a| a.size().y + 3.0) + foot;
    Measured {
        name,
        about,
        height,
    }
}

/// Things side by side, two in a row where they fit; one that is open takes the row, its facts
/// under it. Returns which button of which tile was pressed.
pub fn tiles(ui: &mut Ui, id: impl Salt, list: &[Tile<'_>]) -> Option<(usize, usize)> {
    let salt = ui.make_persistent_id(id);
    let width = ui.available_width();
    let half = if width < TWO_COLUMNS {
        width
    } else {
        (width - TILE_GAP) / 2.0
    };
    let is_open = |ui: &Ui, n: usize| {
        list[n].folds() && ui.data(|d| d.get_temp(salt.with(n)).unwrap_or(false))
    };
    let mut pressed = None;
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing = vec2(0.0, TILE_GAP);
        let mut n = 0;
        while n < list.len() {
            let pair = half < width && n + 1 < list.len() && !is_open(ui, n) && !is_open(ui, n + 1);
            let each = if pair { half } else { width };
            let row: Vec<(usize, Measured)> = (n..=n + usize::from(pair))
                .map(|k| (k, measure(ui, &list[k], each)))
                .collect();
            n += row.len();
            let height = row.iter().map(|(_, m)| m.height).fold(0.0, f32::max);
            let shown = row.first().is_some_and(|(k, _)| is_open(ui, *k));
            let (rect, _) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
            let mut x = rect.left();
            for (k, measured) in row {
                let at = Rect::from_min_size(pos2(x, rect.top()), vec2(each, height));
                x += each + TILE_GAP;
                if ui.is_rect_visible(at)
                    && let Some(button) = tile(ui, at, salt.with(k), &list[k], measured, shown)
                {
                    pressed = Some((k, button));
                }
                if shown {
                    ui.add_space(-TILE_GAP - 1.0);
                    let facts_box = Frame::new()
                        .fill(theme::inset())
                        .stroke(Stroke::new(1.0, theme::line()))
                        .corner_radius(CornerRadius {
                            nw: 0,
                            ne: 0,
                            sw: RADIUS - 1,
                            se: RADIUS - 1,
                        })
                        .inner_margin(Margin::symmetric(10, 8));
                    facts_box.show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.spacing_mut().item_spacing.y = 4.0;
                        facts(ui, &list[k].facts);
                        if !list[k].code.is_empty() {
                            let code = RichText::new(list[k].code).monospace().size(12.0);
                            ui.add(egui::Label::new(code).wrap());
                        }
                    });
                }
            }
        }
    });
    pressed
}

/// Draws one tile over `rect`; the button pressed, if one was.
fn tile(
    ui: &mut Ui,
    rect: Rect,
    id: egui::Id,
    tile: &Tile<'_>,
    measured: Measured,
    open: bool,
) -> Option<usize> {
    let folds = tile.folds();
    let sense = if folds {
        Sense::click()
    } else {
        Sense::hover()
    };
    let response = ui.interact(rect, id, sense);
    response.widget_info(|| {
        if folds {
            WidgetInfo::selected(WidgetType::CollapsingHeader, true, open, tile.name)
        } else {
            WidgetInfo::labeled(WidgetType::Label, true, tile.name)
        }
    });
    let fill = if folds && response.hovered() {
        mix(theme::text(), theme::card(), 0.04)
    } else {
        theme::card()
    };
    let low = if open { 0 } else { RADIUS - 1 };
    ui.painter().rect(
        rect,
        CornerRadius {
            nw: RADIUS - 1,
            ne: RADIUS - 1,
            sw: low,
            se: low,
        },
        fill,
        Stroke::new(1.0, theme::line()),
        StrokeKind::Inside,
    );
    let mut at = rect.min + vec2(TILE_PAD, TILE_PAD);
    let line = measured.name.size().y;
    if let Some(colour) = tile.colour {
        swatch_at(ui, pos2(at.x + 5.0, at.y + line / 2.0), colour);
        at.x += 17.0;
    }
    if folds {
        arrow(
            ui,
            pos2(rect.right() - TILE_PAD - 4.0, at.y + line / 2.0),
            open,
            theme::faint(),
        );
    }
    ui.painter().galley(at, measured.name, theme::text());
    at.x = rect.left() + TILE_PAD;
    at.y += line + 3.0;
    if let Some(about) = measured.about {
        ui.painter().galley(at, about, theme::dim());
    }
    let mut pressed = None;
    let mut x = rect.left() + TILE_PAD;
    let y = rect.bottom() - TILE_PAD - TILE_BUTTON;
    for (n, (label, about)) in tile.actions.iter().enumerate() {
        let width = ui
            .painter()
            .layout_no_wrap((*label).to_owned(), theme::body(12.5), theme::text())
            .size()
            .x
            + 26.0;
        let button = Rect::from_min_size(pos2(x, y), vec2(width, TILE_BUTTON));
        x += width + 6.0;
        let button = put(
            ui,
            id.with(n),
            button,
            Button::new(RichText::new(*label).size(12.5)).wrap_mode(egui::TextWrapMode::Extend),
        );
        // Named with its tile: "Remove" alone says not what.
        button.widget_info(|| {
            WidgetInfo::labeled(WidgetType::Button, true, format!("{label} {}", tile.name))
        });
        if button.on_hover_text(*about).clicked() {
            pressed = Some(n);
        }
    }
    if tile.actions.is_empty() && !tile.note.is_empty() {
        ui.painter().text(
            pos2(x, y + TILE_BUTTON / 2.0),
            egui::Align2::LEFT_CENTER,
            tile.note,
            theme::body(12.0),
            theme::faint(),
        );
    }
    if folds && pressed.is_none() && response.clicked() {
        ui.data_mut(|d| d.insert_temp(id, !open));
    }
    if folds {
        response.on_hover_cursor(CursorIcon::PointingHand);
    }
    pressed
}

/// Something to turn on and off.
#[derive(Debug, Clone, Default)]
pub struct Switch<'a> {
    pub name: &'a str,
    /// Its colour on the map, when it has one of its own.
    pub colour: Option<Color32>,
    pub on: bool,
    /// How it is doing, at the right, such as how often it comes.
    pub tail: Option<String>,
    /// What it is, on hover.
    pub about: Option<&'a str>,
}

/// A switch with its name; true once pressed, `on` turned.
pub fn switch_at(ui: &mut Ui, rect: Rect, name: &str, on: &mut bool) -> bool {
    let switch = Switch {
        name,
        on: *on,
        ..Switch::default()
    };
    let pressed = switch.show(ui, rect);
    *on ^= pressed;
    pressed
}

impl Switch<'_> {
    /// Draws it over `rect`; true once pressed.
    fn show(&self, ui: &mut Ui, rect: Rect) -> bool {
        let id = ui.make_persistent_id(("switch", self.name));
        let response = ui.interact(rect, id, Sense::click());
        let pressed = response.clicked();
        let on = self.on ^ pressed;
        response.widget_info(|| WidgetInfo::selected(WidgetType::Checkbox, true, on, self.name));
        if ui.is_rect_visible(rect) {
            let fill = if response.hovered() {
                mix(theme::text(), theme::card(), 0.04)
            } else {
                theme::card()
            };
            let line = Stroke::new(1.0, theme::line());
            let corners = CornerRadius::same(RADIUS - 1);
            ui.painter()
                .rect(rect, corners, fill, line, StrokeKind::Inside);
            let y = rect.center().y;
            lever_at(ui, pos2(rect.left() + 10.0, y), on);
            let mut x = rect.left() + 46.0;
            if let Some(colour) = self.colour {
                let shade = if on {
                    colour
                } else {
                    colour.gamma_multiply(0.35)
                };
                swatch_at(ui, pos2(x + 4.5, y), shade);
                x += 16.0;
            }
            let mut right = rect.right() - 8.0;
            if let Some(tail) = &self.tail {
                let font = theme::body(11.5);
                let text = ui
                    .painter()
                    .layout_no_wrap(tail.clone(), font, theme::dim());
                right -= text.size().x;
                let at = pos2(right, y - text.size().y / 2.0);
                ui.painter().galley(at, text, theme::dim());
                right -= 6.0;
            }
            let ink = if on { theme::text() } else { theme::faint() };
            let name = job(&[(self.name, theme::body(13.0), ink)]);
            let text = cut(ui, name, right - x, 1);
            let at = pos2(x, y - text.size().y / 2.0);
            ui.painter().galley(at, text, ink);
        }
        response
            .on_hover_cursor(CursorIcon::PointingHand)
            .on_hover_text(self.about.unwrap_or(self.name));
        pressed
    }
}

/// A switch's lever, 28 by 16 points from `left`.
pub fn lever_at(ui: &Ui, left: Pos2, on: bool) {
    let rect = Rect::from_min_size(pos2(left.x, left.y - 8.0), vec2(28.0, 16.0));
    let (fill, knob, x) = if on {
        (theme::accent(), Color32::WHITE, rect.right() - 8.0)
    } else {
        (theme::line(), theme::dim(), rect.left() + 8.0)
    };
    ui.painter().rect_filled(rect, CornerRadius::same(8), fill);
    ui.painter()
        .circle_filled(pos2(x, rect.center().y), 6.0, knob);
}

/// Switches two in a row where they fit; the one pressed and what it is now.
pub fn switches(ui: &mut Ui, list: &[Switch<'_>]) -> Option<(usize, bool)> {
    let width = ui.available_width();
    let columns = if width < TWO_COLUMNS { 1 } else { 2 };
    let each = if columns == 1 {
        width
    } else {
        (width - TILE_GAP) / 2.0
    };
    let mut pressed = None;
    for (r, row) in list.chunks(columns).enumerate() {
        let (rect, _) = ui.allocate_exact_size(vec2(width, 32.0), Sense::hover());
        let mut x = rect.left();
        for (c, switch) in row.iter().enumerate() {
            let at = Rect::from_min_size(pos2(x, rect.top()), vec2(each, 32.0));
            x += each + TILE_GAP;
            if switch.show(ui, at) {
                pressed = Some((r * columns + c, !switch.on));
            }
        }
    }
    pressed
}

/// A short curve of `values` (oldest first, evenly spaced) over `rect`, the area under it tinted.
pub fn curve_at(ui: &Ui, rect: Rect, values: &[f32], range: [f32; 2], colour: Color32) {
    #[expect(clippy::cast_precision_loss, reason = "a few hundred points")]
    let step = 1.0 / values.len().saturating_sub(1).max(1) as f32;
    #[expect(clippy::cast_precision_loss, reason = "a few hundred points")]
    let points: Vec<(f32, f32)> = values
        .iter()
        .enumerate()
        .map(|(n, v)| (n as f32 * step, *v))
        .collect();
    points_at(ui, rect, &points, range, colour);
}

/// A curve through `points`, each a share of the width and a value, over `rect`; the area under
/// it is tinted.
pub fn points_at(
    ui: &Ui,
    rect: Rect,
    points: &[(f32, f32)],
    [low, high]: [f32; 2],
    colour: Color32,
) {
    if points.len() < 2 {
        return;
    }
    let span = (high - low).max(f32::EPSILON);
    let points: Vec<Pos2> = points
        .iter()
        .map(|(x, v)| {
            let share = ((v - low) / span).clamp(0.0, 1.0);
            pos2(
                rect.left() + x.clamp(0.0, 1.0) * rect.width(),
                rect.bottom() - 1.0 - share * (rect.height() - 3.0),
            )
        })
        .collect();
    // One strip of triangles: a filled polygon of a curve is not convex, which egui cannot fill.
    let mut mesh = egui::Mesh::default();
    mesh.reserve_vertices(2 * points.len());
    mesh.reserve_triangles(2 * points.len());
    let tint = colour.gamma_multiply(0.14);
    for (n, p) in points.iter().enumerate() {
        mesh.colored_vertex(*p, tint);
        mesh.colored_vertex(pos2(p.x, rect.bottom()), tint);
        if n > 0 {
            let k = u32::try_from(2 * n).unwrap_or(0);
            mesh.add_triangle(k - 2, k - 1, k);
            mesh.add_triangle(k - 1, k, k + 1);
        }
    }
    ui.painter().add(mesh);
    ui.painter()
        .add(egui::Shape::line(points, Stroke::new(1.6, colour)));
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;

    use egui_kittest::SnapshotOptions;
    use egui_kittest::kittest::Queryable as _;

    use super::*;
    use crate::icons;

    fn zones() -> Vec<Tile<'static>> {
        vec![
            Tile {
                name: "stairs",
                colour: Some(theme::bad()),
                kind: "keep-out",
                about: "2.5 m²".to_owned(),
                note: "from the profile",
                ..Tile::default()
            },
            Tile {
                name: "corridor",
                colour: Some(theme::warn()),
                kind: "slow",
                about: "at most 30 %".to_owned(),
                facts: vec![("Size", "7.2 m²".to_owned()), ("When", "always".to_owned())],
                actions: vec![("Remove", "Ask the agent to remove it; you approve")],
                ..Tile::default()
            },
            Tile {
                name: "no kettle in the bedroom",
                colour: Some(theme::bad()),
                kind: "keep-out",
                about: "every bedroom, while carrying the kettle, from 22:00 to 06:00".to_owned(),
                actions: vec![("Remove", "Ask the agent to remove it; you approve")],
                ..Tile::default()
            },
        ]
    }

    #[expect(clippy::too_many_lines, reason = "one of every part")]
    fn sampler(ui: &mut Ui) {
        Boxed::new("nav2", Tone::Good, &icons::WORLD, "Nav2")
            .head(|h| h.about("Knows its place to 4 cm").chip("up", Tone::Good))
            .show(ui, |b| {
                b.body(|ui| {
                    facts(
                        ui,
                        &[("Doing", "standing"), ("Speed limit", "none in force")],
                    );
                });
            });
        Boxed::new(
            "pick",
            Tone::Bad,
            &icons::BAD,
            "Pick failed: the hand closed on nothing",
        )
        .head(|h| h.chip("09:23", Tone::Bad))
        .show(ui, |b| {
            b.body(|ui| {
                facts(
                    ui,
                    &[("Likely cause", "it stood 3 cm beside its place on the map")],
                );
            });
            b.foot(|ui| {
                ui.horizontal(|ui| {
                    ui.add(primary("Try the fix"));
                    ui.add(quiet("Ask the agent"));
                });
            });
        });
        Group::new(&icons::WORLD, Tone::Bad, "Zones")
            .count(3)
            .action("Keep out", "Say where", false)
            .show(ui, |ui| {
                tiles(ui, "zones", &zones());
            });
        Group::new(&icons::MISSION, Tone::Accent, "Steps")
            .count(3)
            .show(ui, |ui| {
                segments(
                    ui,
                    ui.available_width(),
                    &[
                        (26.0, Tone::Good, 1.0),
                        (58.0, Tone::Info, 0.4),
                        (32.0, Tone::Plain, 0.0),
                    ],
                );
                for (n, (step, name, right)) in [
                    (Step::Done, "Walk to the office desk", "26 s"),
                    (Step::Running, "Pick up the toy robot", "15 s"),
                    (Step::Waiting, "Walk to the dining table", ""),
                ]
                .into_iter()
                .enumerate()
                {
                    let edge = (step == Step::Running).then(theme::info);
                    let head = Head::new(Lead::Step(n + 1, step), name)
                        .about("at most 5 min")
                        .right(right);
                    fold(
                        ui,
                        ("step", n),
                        head,
                        Row::Own(edge),
                        step == Step::Running,
                        |ui| {
                            facts(ui, &[("object", "O60")]);
                        },
                    );
                }
            });
        ui.horizontal(|ui| {
            for (text, tone) in [
                ("running", Tone::Info),
                ("done", Tone::Good),
                ("failed", Tone::Bad),
                ("needs you", Tone::Warn),
                ("waiting", Tone::Plain),
            ] {
                chip(ui, text, tone);
            }
        });
        switches(
            ui,
            &[
                Switch {
                    name: "Zones",
                    colour: Some(theme::bad()),
                    on: true,
                    ..Switch::default()
                },
                Switch {
                    name: "Global costmap",
                    colour: Some(theme::mind()),
                    ..Switch::default()
                },
                Switch {
                    name: "Scan",
                    on: true,
                    tail: Some("10 Hz".to_owned()),
                    ..Switch::default()
                },
            ],
        );
    }

    #[test]
    fn snapshot_of_the_parts() {
        for (name, contrast) in [("kit", false), ("kit_contrast", true)] {
            let mut harness = crate::testkit::harness(vec2(420.0, 860.0), move |ui| {
                theme::set_high_contrast(contrast);
                theme::apply(ui);
                Frame::new()
                    .fill(theme::pan())
                    .inner_margin(Margin::same(12))
                    .show(ui, sampler);
            });
            harness.run();
            crate::testkit::compare(&mut harness, name, &SnapshotOptions::new());
            theme::set_high_contrast(false);
        }
    }

    #[test]
    fn a_tile_unfolds_and_its_button_says_whose_it_is() {
        let pressed = RefCell::new(None);
        let mut harness = crate::testkit::harness(egui::vec2(800.0, 600.0), |ui| {
            theme::apply(ui);
            let hit = tiles(ui, "zones", &zones());
            if hit.is_some() {
                *pressed.borrow_mut() = hit;
            }
        });
        harness.run();
        assert!(harness.query_by_label("Size: 7.2 m²").is_none());
        harness.get_by_label("corridor").click();
        harness.run();
        harness.get_by_label("Size: 7.2 m²");
        harness.get_by_label("Remove corridor").click();
        harness.run();
        assert_eq!(*pressed.borrow(), Some((1, 0)));
        harness.get_by_label("Size: 7.2 m²");
    }

    #[test]
    fn a_box_folds_on_its_header_and_keeps_its_foot() {
        let mut harness = crate::testkit::harness(egui::vec2(800.0, 600.0), |ui| {
            theme::apply(ui);
            Boxed::new("plan", Tone::Info, &icons::MISSION, "A plan").show(ui, |b| {
                b.body(|ui| facts(ui, &[("Steps", "4")]));
                b.foot(|ui| {
                    ui.add(primary("Approve"));
                });
            });
        });
        harness.run();
        harness.get_by_label("Steps: 4");
        harness.get_by_label("A plan").click();
        harness.run();
        assert!(harness.query_by_label("Steps: 4").is_none());
        harness.get_by_label("Approve");
    }
}
