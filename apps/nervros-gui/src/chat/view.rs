//! What is said and what was called: messages, calls, pictures, notices, alerts and errors.

use std::time::{Duration, SystemTime};

use nervros_core::session::Command;
use nervros_core::tools::{Status, unfenced};
use rerun::external::egui::{
    self, Align, Color32, CornerRadius, Frame, Layout, Margin, RichText, Stroke,
};
use rerun::external::re_ui::{Icon, UiExt as _};
use serde_json::Value;

use super::{Action, SUGGESTIONS, ToolCall};
use crate::kit::{self, Boxed, Head, Lead, Row, Tone};
use crate::{clock, icons, theme};

/// Rows of a call's result shown at once; the rest scrolls.
const RESULT_HEIGHT: f32 = 260.0;

/// A token count as people read it: 812, 9.8k.
#[must_use]
pub fn thousands(n: u64) -> String {
    if n < 1000 {
        n.to_string()
    } else {
        #[expect(clippy::cast_precision_loss, reason = "shown to one decimal")]
        let k = n as f64 / 1000.0;
        format!("{k:.1}k")
    }
}

/// Before the first message: what this is, and three things to ask.
pub(super) fn empty_state(ui: &mut egui::Ui, actions: &mut Vec<Action>) {
    ui.add_space(ui.available_height() * 0.28);
    ui.vertical_centered(|ui| {
        ui.label(theme::title(
            "Ask about the robot and its surroundings",
            18.0,
        ));
        ui.add_space(4.0);
        ui.label(
            RichText::new("The agent can look, find objects and check the robot's state.")
                .color(theme::dim()),
        );
        ui.add_space(16.0);
        for s in SUGGESTIONS {
            if ui.add(kit::quiet(s)).clicked() {
                actions.push(Action::Begin(s.to_owned()));
            }
            ui.add_space(4.0);
        }
    });
}

/// When something was said, under its bubble.
fn said_at(ui: &mut egui::Ui, text: String) {
    ui.label(RichText::new(text).size(11.0).color(theme::faint()));
}

/// A message of the operator's; `later` is how many turns of theirs came after it, for a message
/// that started one: a right click condenses the conversation up to it.
pub(super) fn user_bubble(
    ui: &mut egui::Ui,
    text: &str,
    at: SystemTime,
    later: Option<usize>,
    actions: &mut Vec<Action>,
) {
    ui.spacing_mut().item_spacing.y = 3.0;
    let pad = egui::vec2(13.0, 8.0);
    let room = ui.available_width() * 0.88 - 2.0 * pad.x;
    let ink = Color32::WHITE;
    let shown = crate::audience::words(text).into_owned();
    let words = ui.painter().layout(shown, theme::body(14.0), ink, room);
    let bubble = ui
        .with_layout(Layout::right_to_left(Align::Min), |ui| {
            let size = words.size() + 2.0 * pad;
            let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
            let corners = CornerRadius {
                nw: 14,
                ne: 4,
                sw: 14,
                se: 14,
            };
            response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Label, true, text));
            ui.painter().rect_filled(rect, corners, theme::accent());
            ui.painter().galley(rect.min + pad, words, ink);
            response
        })
        .inner;
    ui.with_layout(Layout::right_to_left(Align::Min), |ui| {
        ui.add_space(4.0);
        said_at(ui, clock::minute(at));
    });
    bubble.context_menu(|ui| {
        theme::apply(ui);
        if ui.button("Copy").clicked() {
            ui.ctx().copy_text(text.to_owned());
            ui.close();
        }
        let Some(later) = later else {
            return;
        };
        if ui
            .button("Condense up to here")
            .on_hover_text(
                "Summarise the conversation up to this message; what came after stays as it is",
            )
            .clicked()
        {
            actions.push(Action::Send(Command::CompactUpTo { keep: later }));
            ui.close();
        }
    });
}

/// What the agent says, on its own side; `under` tells when, and which model.
pub(super) fn reply(ui: &mut egui::Ui, text: &str, under: String) {
    ui.spacing_mut().item_spacing.y = 3.0;
    Frame::new()
        .fill(theme::card())
        .stroke(Stroke::new(1.0, theme::line()))
        .corner_radius(CornerRadius {
            nw: 4,
            ne: 14,
            sw: 14,
            se: 14,
        })
        .inner_margin(Margin::symmetric(13, 8))
        .show(ui, |ui| {
            ui.set_max_width(ui.available_width() * 0.96);
            markdown(ui, text);
        });
    ui.horizontal(|ui| {
        ui.add_space(4.0);
        said_at(ui, under);
    });
}

fn markdown(ui: &mut egui::Ui, text: &str) {
    // An image in a reply would be fetched from wherever it points, a URL prompt injection can
    // write: shown as a link, it goes nowhere unless clicked. A model's single line breaks are
    // meant, as in any chat; CommonMark would join a list of rooms into one paragraph.
    // Until none is left: one pass turns "!![" into "![".
    let mut text = crate::audience::words(text).into_owned();
    while text.contains("![") {
        text = text.replace("![", "[");
    }
    ui.markdown_ui(&text.replace('\n', "  \n"));
}

/// What a tool is about: its icon, its colour, and what calling it did, as in "Looked".
fn about_tool(name: &str) -> (&'static Icon, Tone, &'static str) {
    let has = |words: &[&str]| words.iter().any(|w| name.contains(w));
    if has(&["mission", "schedule", "goal", "skill"]) {
        (&icons::TREE, Tone::Mind, "planned")
    } else if has(&["look", "segment", "vision", "see", "watch", "image"]) {
        (&icons::CAMERA, Tone::Info, "looked")
    } else if has(&["place", "geofence", "zone", "nav", "point"]) {
        (&icons::POINT, Tone::Kept, "checked the way")
    } else if has(&["world", "canopy", "object", "room", "change", "explore"]) {
        (&icons::WORLD, Tone::Robot, "looked it up")
    } else if has(&["memory", "rule", "recall", "remember", "history", "session"]) {
        (&icons::LIBRARY, Tone::Kept, "remembered")
    } else if has(&[
        "ros", "topic", "node", "bag", "log", "doctor", "diagnos", "state",
    ]) {
        (&icons::DOCTOR, Tone::Good, "read the robot")
    } else {
        (&icons::PROGRAM, Tone::Mind, "worked")
    }
}

/// What a run of calls did, in the order first done: "Looked it up and planned".
fn what_ran(calls: &[&ToolCall]) -> String {
    let mut did: Vec<&str> = Vec::new();
    for call in calls {
        let (_, _, verb) = about_tool(&call.tool);
        if !did.contains(&verb) {
            did.push(verb);
        }
    }
    let said = match did.as_slice() {
        [] => String::new(),
        [one] => (*one).to_owned(),
        [first @ .., last] => format!("{} and {last}", first.join(", ")),
    };
    super::capitalise(&said)
}

/// How long something took, in milliseconds as its event tells.
fn took(ms: u64) -> String {
    #[expect(clippy::cast_precision_loss, reason = "shown to one decimal")]
    let s = ms as f64 / 1000.0;
    if ms < 100 {
        format!("{ms} ms")
    } else {
        format!("{s:.1} s")
    }
}

/// A call's arguments in one line, a plan or a program only named: `place: kitchen · arm: right`.
fn in_brief(args: &Value) -> String {
    let Some(map) = args.as_object() else {
        return String::new();
    };
    map.iter()
        .filter_map(|(k, v)| match v {
            Value::String(s) if k == "source" || s.len() > 60 => Some(format!("{k}: …")),
            Value::String(s) if s.is_empty() => None,
            Value::String(s) => Some(format!("{k}: {s}")),
            Value::Array(a) => Some(format!("{k}: {}", a.len())),
            Value::Object(_) => Some(format!("{k}: …")),
            Value::Null => None,
            other => Some(format!("{k}: {other}")),
        })
        .collect::<Vec<_>>()
        .join(" · ")
}

/// The calls the agent made one after another as one box: a row for each with what came of it, and
/// under it what went in and came out.
pub(super) fn calls_box(ui: &mut egui::Ui, calls: &[&ToolCall]) {
    let Some(first) = calls.first() else {
        return;
    };
    let busy = calls.iter().any(|c| c.status.is_none());
    let failed = calls.iter().any(|c| c.status == Some(Status::Failed));
    let ms: u64 = calls.iter().map(|c| c.ms).sum();
    let title = what_ran(calls);
    let lead = if busy {
        Lead::Busy
    } else {
        Lead::Icon(
            &icons::SEARCH,
            if failed { Tone::Bad } else { Tone::Accent },
        )
    };
    let right = if busy { "at work".to_owned() } else { took(ms) };
    let head = Head::new(lead, &title)
        .count(calls.len())
        .right(right)
        .one_row();
    let salt = ("calls", first.turn, first.call);
    kit::list_box(ui, salt, head, true, |ui| {
        let last = calls.len() - 1;
        for (n, call) in calls.iter().enumerate() {
            kit::divider(ui, theme::line());
            call_row(ui, call, if n == last { Row::Last } else { Row::Flush });
        }
    });
}

fn call_row(ui: &mut egui::Ui, call: &ToolCall, row: Row) {
    let (icon, tone, _) = about_tool(&call.tool);
    let (lead, words) = match call.status {
        None => (Lead::Busy, super::plan::words(&call.tool)),
        Some(status) => {
            let (icon, tone) = match status {
                Status::Succeeded | Status::Accepted => (icon, tone),
                Status::Refused => (&icons::WARN, Tone::Warn),
                Status::Stopped => (&icons::STOP, Tone::Plain),
                Status::Failed => (&icons::BAD, Tone::Bad),
            };
            let said = unfenced(call.message.lines().next().unwrap_or_default());
            let said = if said.trim().is_empty() {
                super::capitalise(&super::plan::words(&call.tool))
            } else {
                super::capitalise(said.trim())
            };
            (Lead::Icon(icon, tone), said)
        }
    };
    let brief = in_brief(&call.args);
    let about = kit::job(&[
        (&call.tool, theme::mono(11.5), theme::info()),
        (&format!("  {brief}"), theme::body(12.0), theme::dim()),
    ]);
    let words = super::capitalise(&crate::audience::words(&words));
    let mut head = Head::new(lead, &words).size(13.5).one_row();
    if !theme::presenting() {
        head = head.about_job(about, 1);
    }
    if call.status.is_some() {
        head = head.right(took(call.ms));
    }
    kit::fold(ui, ("call", call.turn, call.call), head, row, false, |ui| {
        ui.label(RichText::new("Arguments").small().color(theme::faint()));
        arguments(ui, &call.args);
        if !call.message.is_empty() {
            ui.label(RichText::new("Result").small().color(theme::faint()));
            egui::ScrollArea::vertical()
                .id_salt(("result", call.turn, call.call))
                .max_height(RESULT_HEIGHT)
                .show(ui, |ui| code(ui, &call.message));
        }
    });
}

/// A marked image: its marks as a legend to ask about one by one, when it was taken, and the
/// 3D view as it was then.
pub(super) fn image_card(
    ui: &mut egui::Ui,
    id: &str,
    texture: &egui::TextureHandle,
    marks: &[String],
    at: SystemTime,
    actions: &mut Vec<Action>,
) {
    let [w, h] = texture.size();
    let taken = crate::sessions::ago(nervros_core::unix_secs(at));
    let about = format!("Snapshot {id}, {w}×{h}");
    let head = |h: Head<'static>| h.about(about).right(taken);
    Boxed::new(("image", id), Tone::Info, &icons::CAMERA, "What it saw")
        .head(head)
        .show(ui, |b| {
            b.body(|ui| {
                ui.add(
                    egui::Image::new(texture)
                        .max_width(ui.available_width())
                        .corner_radius(CornerRadius::same(6)),
                );
                if marks.is_empty() {
                    return;
                }
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(5.0, 5.0);
                    for (i, label) in marks.iter().enumerate() {
                        let label = crate::audience::words(label);
                        let n = i + 1;
                        if ui
                            .add(kit::quiet(format!("{n} {label}")))
                            .on_hover_text(format!("Ask about mark {n}"))
                            .clicked()
                        {
                            actions.push(Action::Prefill(format!(
                                "In snapshot {id}, mark {n} ({label}): "
                            )));
                        }
                    }
                });
            });
            b.foot(|ui| {
                ui.horizontal(|ui| {
                    if ui.add(kit::primary("Ask about it")).clicked() {
                        actions.push(Action::Prefill(format!("In snapshot {id}, ")));
                    }
                    if ui
                        .add(kit::quiet("Show in 3D"))
                        .on_hover_text("Pause the 3D view at the moment this was taken")
                        .clicked()
                    {
                        actions.push(Action::ShowAt(at));
                    }
                });
            });
        });
}

/// A JPEG as egui pixels, or `None` if it does not decode.
pub(crate) fn decode(jpeg: &[u8]) -> Option<egui::ColorImage> {
    // A JPEG has no alpha: straight to RGB, one pass fewer.
    let rgb = image::load_from_memory_with_format(jpeg, image::ImageFormat::Jpeg)
        .ok()?
        .into_rgb8();
    let size = [rgb.width(), rgb.height()].map(|v| usize::try_from(v).unwrap_or(0));
    Some(egui::ColorImage::from_rgb(size, rgb.as_raw()))
}

/// A sign that something is under way.
pub fn spinner(ui: &mut egui::Ui) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(14.0, 14.0), egui::Sense::hover());
    kit::busy_at(ui, rect.center(), 14.0);
}

/// A line the app says about itself.
pub(super) fn notice(ui: &mut egui::Ui, text: &str) {
    ui.horizontal(|ui| {
        kit::icon(ui, &icons::INFO, 15.0, theme::faint());
        let text = RichText::new(crate::audience::words(text)).size(13.0);
        ui.add(egui::Label::new(text.color(theme::dim())).wrap());
    });
}

/// An alert: its name and words in the severity's colour, and where it is when known.
pub(super) fn alert_card(ui: &mut egui::Ui, n: usize, alert: &nervros_core::alerts::Alert) {
    let (tone, icon) = match alert.severity {
        nervros_core::alerts::Severity::Error => (Tone::Bad, &icons::BAD),
        nervros_core::alerts::Severity::Info => (Tone::Info, &icons::INFO),
        nervros_core::alerts::Severity::Warning => (Tone::Warn, &icons::WARN),
    };
    let name = super::capitalise(&alert.name);
    Boxed::new(("alert", n), tone, icon, &name).show(ui, |b| {
        b.body(|ui| {
            ui.add(egui::Label::new(&alert.text).wrap());
            if let Some([x, y, _]) = alert.position {
                let at = format!("({x:.1}, {y:.1}) m in {}, pinned on the map", alert.frame);
                kit::facts(ui, &[("Where", at)]);
            }
        });
    });
}

/// A failure, with the message whose turn it ended to send again.
pub(super) fn error_card(
    ui: &mut egui::Ui,
    n: usize,
    text: &str,
    retry: Option<&str>,
    actions: &mut Vec<Action>,
) {
    Boxed::new(("error", n), Tone::Bad, &icons::BAD, "That did not work").show(ui, |b| {
        b.body(|ui| {
            ui.add(egui::Label::new(RichText::new(text).size(13.5)).wrap());
        });
        if let Some(again) = retry {
            b.foot(|ui| {
                if ui.add(kit::quiet("Retry")).clicked() {
                    actions.push(Action::Begin(again.to_owned()));
                }
            });
        }
    });
}

/// A call's arguments in a well, a row each.
pub(super) fn arguments(ui: &mut egui::Ui, args: &Value) {
    let rows: Vec<(String, String)> = args
        .as_object()
        .into_iter()
        .flatten()
        .map(|(name, value)| (name.replace('_', " "), in_words(value)))
        .collect();
    if rows.is_empty() {
        ui.label(RichText::new("No arguments").size(13.0).color(theme::dim()));
    } else {
        kit::well(ui, |ui| kit::facts(ui, &rows));
    }
}

/// A value as words, with all it holds: a list by commas, or a line for each entry with names of
/// its own; an object by its names and values.
pub(crate) fn in_words(value: &Value) -> String {
    let inner = |v: &Value| match v {
        Value::Object(_) | Value::Array(_) => format!("({})", in_words(v)),
        plain => in_words(plain),
    };
    match value {
        Value::String(text) => text.clone(),
        Value::Array(list) if list.iter().any(Value::is_object) => {
            let lines: Vec<String> = list.iter().map(in_words).collect();
            lines.join("\n")
        }
        Value::Array(list) => {
            let values: Vec<String> = list.iter().map(inner).collect();
            values.join(", ")
        }
        Value::Object(names) => {
            let values: Vec<String> = names
                .iter()
                .map(|(name, v)| format!("{}: {}", name.replace('_', " "), inner(v)))
                .collect();
            values.join(", ")
        }
        other => other.to_string(),
    }
}

/// Code in a well a shade darker than the box it is in.
pub(super) fn code(ui: &mut egui::Ui, text: &str) {
    kit::well(ui, |ui| {
        ui.add(egui::Label::new(RichText::new(text).monospace()).wrap());
    });
}

/// The turn under way: a mark that moves and how long it has run.
pub(super) fn working(ui: &mut egui::Ui, since: std::time::Instant) {
    ui.horizontal(|ui| {
        spinner(ui);
        let secs = since.elapsed().as_secs();
        ui.label(
            RichText::new(format!("Working, {secs} s"))
                .size(13.0)
                .color(theme::dim()),
        );
    });
    // Only while a turn runs, so an idle app does not redraw.
    ui.ctx().request_repaint_after(Duration::from_millis(250));
}
