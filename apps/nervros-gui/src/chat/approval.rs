//! What the agent asks to do: its buttons, and the time left to answer. A plan asks at the foot of
//! its own box; anything else has a box of its own.

use std::cell::Cell;
use std::time::Duration;

use nervros_core::session::{Command, NotApproved, Unanswered};
use rerun::external::egui::{self, CornerRadius, Frame, Margin, RichText};

use super::ask::words_field;
use super::view::{code, pretty, spinner};
use super::{Action, Approval, PlanCard};
use crate::kit::{self, Boxed, Tone};
use crate::plan_edit::{self, EditStep};
use crate::{icons, theme};

/// A request that is no plan: what it would run, why, and its buttons.
pub(super) fn approval_card(
    ui: &mut egui::Ui,
    a: &Approval,
    ttl: Duration,
    actions: &mut Vec<Action>,
) {
    if let Some(approved) = a.answer {
        answered(ui, a, approved);
        return;
    }
    let title = format!("Approve {}?", a.tool.replace('_', " "));
    let left = time_left(ttl.saturating_sub(a.asked.elapsed()));
    ui.ctx().request_repaint_after(Duration::from_secs(1));
    Boxed::new(("approval", a.id), Tone::Warn, &icons::APPROVALS, &title)
        .head(|h| h.about(&a.reason).right(left).chip("needs you", Tone::Warn))
        .show(ui, |b| {
            b.body(|ui| {
                // A program reads as written, not as an escaped string.
                match a.args["source"].as_str() {
                    Some(source) => code(ui, source),
                    None => code(ui, &pretty(&a.args)),
                }
                problem(ui, a);
            });
            b.foot(|ui| {
                ui.horizontal_wrapped(|ui| {
                    let idle = !a.checking;
                    if ui.add_enabled(idle, kit::primary("Approve")).clicked() {
                        actions.push(Action::Send(Command::Approve(a.id)));
                    }
                    if a.can_allow
                        && ui
                            .add_enabled(idle, kit::quiet("Allow for session"))
                            .on_hover_text(
                                "Approve, and let this tool run without asking for the rest of \
                                 the session; what moves the robot still asks",
                            )
                            .clicked()
                    {
                        actions.push(Action::Send(Command::AllowForSession(a.id)));
                    }
                    if ui.add(kit::quiet("Deny")).clicked() {
                        actions.push(Action::Send(Command::Deny(a.id)));
                    }
                });
                change(ui, a, actions);
            });
        });
}

/// What the last edit failed on.
fn problem(ui: &mut egui::Ui, a: &Approval) {
    if let Some(problem) = a.problem.as_deref() {
        let text = RichText::new(problem).size(13.0).color(theme::bad());
        ui.add(egui::Label::new(text).wrap());
    }
}

/// A line to say what should be different instead.
fn change(ui: &mut egui::Ui, a: &Approval, actions: &mut Vec<Action>) {
    if a.checking {
        ui.horizontal(|ui| {
            spinner(ui);
            ui.label(RichText::new("Checking the edit").color(theme::dim()));
        });
        return;
    }
    let id = egui::Id::new(("change", a.id));
    if let Some(text) = words_field(ui, id, "Or say what to change") {
        actions.push(Action::Send(Command::Change { id: a.id, text }));
    }
}

/// A plan's foot while it waits: approve, deny, edit or apply the suggested fixes; while editing,
/// check or cancel. Nothing can be approved while an edit is checked: it would approve a plan
/// about to change.
pub(super) fn plan_foot(
    ui: &mut egui::Ui,
    a: &Approval,
    p: &PlanCard,
    editing: &mut Option<Vec<EditStep>>,
    actions: &mut Vec<Action>,
) {
    let idle = !a.checking;
    let edit = |args| Action::Send(Command::Edit { id: a.id, args });
    problem(ui, a);
    if let Some(steps) = editing.as_ref() {
        let mut close = false;
        ui.horizontal(|ui| {
            let check = ui.add_enabled(idle && !steps.is_empty(), kit::primary("Check"));
            if check.clicked() {
                actions.push(edit(plan_edit::plan_args(&p.intent, steps)));
            }
            close = ui.add(kit::quiet("Cancel")).clicked();
        });
        if close {
            *editing = None;
        }
        if a.checking {
            change(ui, a, actions);
        }
        return;
    }
    ui.horizontal_wrapped(|ui| {
        if ui.add_enabled(idle, kit::primary("Approve")).clicked() {
            actions.push(Action::Send(Command::Approve(a.id)));
        }
        if let Some(fixed) = plan_edit::fixed(&p.steps, &p.concerns)
            && ui
                .add_enabled(idle, kit::quiet("Apply fixes"))
                .on_hover_text(
                    "Change the plan as its checks suggest; it is checked again before you \
                     approve it",
                )
                .clicked()
        {
            actions.push(edit(plan_edit::plan_args(&p.intent, &fixed)));
        }
        if ui
            .add_enabled(idle, kit::quiet("Edit steps"))
            .on_hover_text("Change, move or drop steps before approving")
            .clicked()
        {
            *editing = Some(plan_edit::editable(&p.steps));
        }
        if ui.add(kit::quiet("Deny")).clicked() {
            actions.push(Action::Send(Command::Deny(a.id)));
        }
    });
    change(ui, a, actions);
}

/// An answered request as one line: the tool's row says the rest.
fn answered(ui: &mut egui::Ui, a: &Approval, approved: bool) {
    // Nobody pressed Deny when the card ran out or disarming turned it down.
    let (icon, colour, verdict) = match (approved, a.not_approved) {
        (true, _) => (&icons::OK, theme::good(), "Approved"),
        (false, Some(NotApproved::Unanswered)) => (&icons::BAD, theme::faint(), "No answer"),
        (false, Some(NotApproved::Disarmed)) => (&icons::BAD, theme::faint(), "Disarmed"),
        (false, Some(NotApproved::Changed)) => (&icons::EDITOR, theme::info(), "To be changed"),
        (false, _) => (&icons::BAD, theme::faint(), "Denied"),
    };
    line(ui, icon, colour, verdict, &a.tool.replace('_', " "));
}

/// A past event of the chat in one slim row: a word in its colour, then what it was about.
pub(super) fn line(
    ui: &mut egui::Ui,
    icon: &rerun::external::re_ui::Icon,
    colour: egui::Color32,
    word: &str,
    what: &str,
) {
    Frame::new()
        .fill(theme::card())
        .corner_radius(CornerRadius::same(theme::RADIUS - 1))
        .inner_margin(Margin::symmetric(10, 6))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                kit::icon(ui, icon, 14.0, colour);
                ui.label(RichText::new(word).font(theme::bold(13.0)).color(colour));
                let what = RichText::new(what).size(13.0).color(theme::dim());
                ui.add(egui::Label::new(what).truncate());
            });
        });
}

/// A request the last session ended waiting on: asked again only if the operator wants it, and
/// checked again then, since the robot and its world have moved on.
pub(super) fn unanswered_card(
    ui: &mut egui::Ui,
    n: usize,
    u: &Unanswered,
    done: &Cell<bool>,
    actions: &mut Vec<Action>,
) {
    if done.get() {
        line(ui, &icons::OK, theme::faint(), "Taken up", &u.reason);
        return;
    }
    let title = "Waiting for your approval when the app last closed";
    Boxed::new(("unanswered", n), Tone::Plain, &icons::APPROVALS, title).show(ui, |b| {
        b.body(|ui| {
            ui.add(egui::Label::new(&u.reason).wrap());
            // A plan's reason names it already; anything else shows what it would send.
            if u.args.get("steps").is_none() {
                code(ui, &pretty(&u.args));
            }
        });
        b.foot(|ui| {
            ui.horizontal(|ui| {
                if ui
                    .add(kit::primary("Ask again"))
                    .on_hover_text("Check it again now and ask for your approval")
                    .clicked()
                {
                    actions.push(Action::Send(Command::Run {
                        tool: u.tool.clone(),
                        args: u.args.clone(),
                    }));
                    done.set(true);
                }
                if ui.add(kit::quiet("Dismiss")).clicked() {
                    done.set(true);
                }
            });
        });
    });
}

/// How long an approval has left: whole minutes while there are more than 90 s, as a count of
/// seconds would only distract, then seconds.
pub(super) fn time_left(left: Duration) -> String {
    let secs = left.as_secs_f32().ceil();
    if secs > 90.0 {
        format!("{} min left", (secs / 60.0).ceil())
    } else {
        format!("{secs} s left")
    }
}
