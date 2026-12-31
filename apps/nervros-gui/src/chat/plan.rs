//! Plan boxes: a plan's steps with their live state, the approval they wait for, and how it went.

use std::cell::RefCell;
use std::fmt::Write as _;
use std::time::Duration;

use nervros_core::duration_words;
use nervros_core::mission::check::Work;
use nervros_core::mission::plan::PlannedStep;
use nervros_core::mission::{Outcome, Reached};
use nervros_core::session::Command;
use nervros_core::tools::unfenced;
use rerun::external::egui::text::{LayoutJob, TextFormat};
use rerun::external::egui::{self, RichText};

use super::approval;
use super::tree::{nodes, step_state, step_took};
use super::{Action, Approval, PlanCard};
use crate::kit::{self, Boxed, Head, Lead, Row, Step, Tone};
use crate::plan_edit::{self, EditStep};
use crate::{icons, theme};

/// How a plan stands: its tone, one word for it, and a line about it.
pub(super) struct Standing {
    pub tone: Tone,
    pub word: String,
    pub line: String,
}

/// `n` steps in words.
fn counted(n: usize) -> String {
    if n == 1 {
        "1 step".to_owned()
    } else {
        format!("{n} steps")
    }
}

pub(super) fn standing(p: &PlanCard) -> Standing {
    let steps = counted(p.steps.len());
    let place = |id: &str| {
        let at = p.steps.iter().position(|s| s.id == id);
        at.map_or_else(String::new, |n| {
            format!(" at step {} of {}", n + 1, p.steps.len())
        })
    };
    let (tone, word, line) = match (&p.finished, p.started) {
        (Some((Outcome::Success, .., secs)), _) => (
            Tone::Good,
            "done".to_owned(),
            format!("{steps} in {}", duration_words(*secs)),
        ),
        (Some((Outcome::Canceled, step, ..)), _) => (
            Tone::Warn,
            "stopped".to_owned(),
            format!("Stopped{}", place(step)),
        ),
        (Some((outcome, step, ..)), _) => (
            Tone::Bad,
            match outcome {
                Outcome::Failure => "failed".to_owned(),
                other => other.as_str().replace('_', " "),
            },
            format!("Ended{}", place(step)),
        ),
        (None, Some(since)) => {
            let done = p
                .steps
                .iter()
                .filter(|s| step_state(p, s) == Step::Done)
                .count();
            let so_far = duration_words(since.elapsed().as_secs_f64());
            let at = (done + 1).min(p.steps.len());
            let line = format!("Step {at} of {}, {so_far} so far", p.steps.len());
            if p.paused {
                (Tone::Warn, "paused".to_owned(), line)
            } else {
                (Tone::Info, "running".to_owned(), line)
            }
        }
        (None, None) if p.replaced => (
            Tone::Plain,
            "replaced".to_owned(),
            "An edited plan took its place".to_owned(),
        ),
        (None, None) if p.not_run.is_some() => (
            Tone::Plain,
            "not run".to_owned(),
            super::capitalise(p.not_run.as_deref().unwrap_or_default()),
        ),
        (None, None) => (
            Tone::Plain,
            "waiting".to_owned(),
            format!("{steps}, at most {}", duration_words(p.worst_case_s)),
        ),
    };
    Standing { tone, word, line }
}

/// Each step's share of the plan's bar: how long it usually takes, or a guess from its limit.
pub(crate) fn bar(p: &PlanCard) -> Vec<(f32, Tone, f32)> {
    p.steps
        .iter()
        .map(|s| {
            let usual = s.track.as_ref().and_then(|t| t.typical_s);
            #[expect(clippy::cast_possible_truncation, reason = "seconds")]
            let share = usual.unwrap_or(s.timeout_s / 6.0).clamp(6.0, 90.0) as f32;
            let state = step_state(p, s);
            let done = match state {
                Step::Waiting => 0.0,
                #[expect(clippy::cast_possible_truncation, reason = "a share of 1")]
                Step::Running => {
                    (step_took(p, s).unwrap_or(0.0) / f64::from(share)).clamp(0.08, 0.95) as f32
                }
                Step::Done | Step::Failed | Step::Stopped => 1.0,
            };
            (share, state.tone(), done)
        })
        .collect()
}

/// The name of a skill or a tool in words: `GoToPlace` as "Go to place", `list_places` as "list
/// places".
pub(super) fn words(skill: &str) -> String {
    let mut out = String::with_capacity(skill.len() + 4);
    for (n, c) in skill.chars().enumerate() {
        if c == '_' {
            out.push(' ');
        } else if c.is_uppercase() && n > 0 {
            out.push(' ');
            out.extend(c.to_lowercase());
        } else {
            out.push(c);
        }
    }
    out
}

/// Whether `text` is an id of the world model or the like, such as `O17`.
fn is_id(text: &str) -> bool {
    let mut c = text.chars();
    c.next().is_some_and(|f| f.is_ascii_uppercase())
        && text.len() > 1
        && c.all(|c| c.is_ascii_digit())
}

/// A step in words, with what it is for where the plan says: "Pick object: red mug".
pub(crate) fn step_title(s: &PlannedStep) -> String {
    let name = words(&s.skill);
    s.args
        .iter()
        .filter(|a| {
            matches!(
                a.name.as_str(),
                "place" | "phrase" | "label" | "places" | "text"
            )
        })
        .map(|a| a.value.replace('_', " "))
        .find(|v| !v.is_empty() && !is_id(v))
        .map_or_else(|| name.clone(), |what| format!("{name}: {what}"))
}

/// What the preview, the reach and the plan's checks warn of, for one step.
fn warnings(p: &PlanCard, s: &PlannedStep) -> Vec<String> {
    let preview = p
        .preview
        .iter()
        .filter(|v| v.id == s.id && v.note.starts_with("no path"))
        .map(|v| v.note.as_str());
    let barely = s.reach.as_ref().filter(|r| r.how == Reached::Barely);
    let concerns = p.concerns.iter().filter(|c| c.step == s.id);
    preview
        .chain(barely.map(|r| r.said.as_str()))
        .chain(concerns.map(|c| c.message.as_str()))
        .map(|said| crate::audience::steps(&unfenced(said)))
        .collect()
}

/// Under a step's title: what it was asked, then what is worth knowing before or after it, each
/// on a line of its own.
fn step_about(p: &PlanCard, s: &PlannedStep, state: Step) -> LayoutJob {
    let mut job = LayoutJob::default();
    let plain = |colour| TextFormat::simple(theme::body(12.0), colour);
    let told = s.args.iter().filter(|a| !crate::audience::hides(&a.value));
    for (n, arg) in told.enumerate() {
        let lead = if n == 0 { 0.0 } else { 9.0 };
        job.append(&arg.name.replace('_', " "), lead, plain(theme::faint()));
        job.append(&arg.value, 4.0, plain(theme::dim()));
    }
    let mut line = |text: &str, colour| {
        let text = if job.text.is_empty() {
            text.to_owned()
        } else {
            format!("\n{text}")
        };
        job.append(&text, 0.0, plain(colour));
    };
    let running = p.progress.get(&s.id).map_or("", |(_, node)| node.as_str());
    if state == Step::Running && !running.is_empty() {
        line(&running.replace('_', " "), theme::info());
    }
    let judged = p.judged.get(&s.id).filter(|_| state == Step::Done);
    if let Some(j) = judged.filter(|j| j.work == Work::Unknown) {
        let text = format!("Could not be checked: {}", unfenced(&j.detail));
        line(&text, theme::warn());
    }
    if s.learned == "draft" {
        line("A skill the agent taught: its first try", theme::warn());
    }
    for warning in warnings(p, s) {
        line(&warning, theme::warn());
    }
    job
}

/// What a step's row unfolds to: its limits, what runs it, how it went before, and the nodes that
/// ran inside it with their times.
fn step_facts(ui: &mut egui::Ui, p: &PlanCard, s: &PlannedStep) {
    let mut facts: Vec<(&str, String)> = vec![
        ("Skill", format!("{} ({})", s.skill, s.id)),
        ("Allowed", super::tree::wrappers(s).join(", ")),
    ];
    if let Some(name) = &s.name {
        facts.push(("Named", name.clone()));
    }
    if !s.native.is_empty() {
        facts.push(("Run by", format!("NervROS, through {}", s.native)));
    }
    if s.learned == "kept" {
        facts.push(("Taught", "by the agent, and kept".to_owned()));
    }
    if let Some(track) = &s.track {
        let mut text = format!("{} of {} worked", track.succeeded, track.runs);
        if let Some(typical) = track.typical_s {
            let _ = write!(text, ", in {} as a rule", duration_words(typical));
        }
        if let Some(why) = &track.last_failure {
            let _ = write!(text, "; last failed because {why}");
        }
        facts.push(("Before", text));
    }
    if s.reach.as_ref().is_some_and(|r| r.how == Reached::Well) {
        facts.push(("Reach", "well within the hand's reach".to_owned()));
    }
    let preview = p.preview.iter().find(|v| v.id == s.id);
    if let Some(note) = preview.map(|v| v.note.as_str()).filter(|n| !n.is_empty()) {
        facts.push(("Preview", note.to_owned()));
    }
    if let Some(j) = p.judged.get(&s.id).filter(|j| j.work == Work::Done) {
        facts.push(("Checked", unfenced(&j.detail)));
    }
    if let Some((_, failed, reason, _)) = &p.finished
        && *failed == s.id
        && !reason.is_empty()
    {
        facts.push(("Why it ended", reason.clone()));
    }
    kit::facts(ui, &facts);
    nodes(ui, p, s);
}

/// One step as a box of its own, open while it runs and once it failed.
pub(super) fn step_row(ui: &mut egui::Ui, p: &PlanCard, n: usize, s: &PlannedStep) {
    let state = step_state(p, s);
    let edge = match state {
        Step::Waiting | Step::Done => None,
        Step::Running | Step::Failed | Step::Stopped => Some(state.tone().colour()),
    };
    let title = step_title(s);
    let time = step_took(p, s).map(super::tree::seconds);
    let right = match (state, time) {
        (Step::Waiting, _) => s
            .track
            .as_ref()
            .and_then(|t| t.typical_s)
            .map_or_else(String::new, |t| format!("about {}", duration_words(t))),
        (_, time) => time.unwrap_or_default(),
    };
    let head = Head::new(Lead::Step(n, state), &title)
        .size(13.5)
        .right(right)
        .about_job(step_about(p, s, state), 8);
    // Its state is part of its name, so a step that starts opens, and one that ends well folds.
    let id = ("step", &p.hash, &s.id, format!("{state:?}"));
    let open = edge.is_some();
    kit::fold(ui, id, head, Row::Own(edge), open, |ui| {
        step_facts(ui, p, s);
    });
}

/// What is asked of the operator about a plan: the request, and how long an answer has.
pub(crate) type Asked<'a> = Option<(&'a Approval, Duration)>;

/// A plan and its mission. While it waits for an answer the plan itself asks for it, at its foot:
/// what would run and what allows it are one thing to read.
pub fn plan_card(
    ui: &mut egui::Ui,
    p: &PlanCard,
    asked: Asked<'_>,
    can_pause: bool,
    actions: &mut Vec<Action>,
) {
    let mut now = standing(p);
    let running = p.mission.is_some() && p.finished.is_none();
    let mut right = String::new();
    if let Some((a, ttl)) = asked {
        now.tone = Tone::Warn;
        "needs you".clone_into(&mut now.word);
        right = approval::time_left(ttl.saturating_sub(a.asked.elapsed()));
        ui.ctx().request_repaint_after(Duration::from_secs(1));
    } else if running {
        ui.ctx().request_repaint_after(Duration::from_secs(1));
    }
    // An edit in progress lives in egui's memory under the plan it started from: once an edit
    // passes, the approval asks about a new plan and the editor closes by itself.
    let key = asked.map(|(a, _)| egui::Id::new(("plan_edit", a.id, p.hash.as_str())));
    let edit: Option<Vec<EditStep>> = key.and_then(|k| ui.data(|d| d.get_temp(k)));
    let edit = RefCell::new(edit);
    let title = super::capitalise(&p.intent);
    Boxed::new(("plan", &p.hash), now.tone, &icons::MISSION, &title)
        .head(|h| h.about(now.line).right(right).chip(now.word, now.tone))
        .show(ui, |b| {
            b.body(|ui| match (edit.borrow_mut().as_mut(), key) {
                (Some(steps), Some(key)) => {
                    let what = "Change the steps; the plan is checked again before you approve it.";
                    kit::empty(ui, what);
                    plan_edit::editor(ui, key, steps);
                }
                _ => plan_body(ui, p),
            });
            if let Some((a, _)) = asked {
                b.foot(|ui| {
                    approval::plan_foot(ui, a, p, &mut edit.borrow_mut(), actions);
                });
            } else if running {
                b.foot(|ui| running_foot(ui, p, can_pause, actions));
            } else if p.finished.as_ref().is_some_and(|f| f.0 == Outcome::Success) {
                b.foot(|ui| kept_foot(ui, p, actions));
            }
        });
    if let Some(key) = key {
        ui.data_mut(|d| match edit.into_inner() {
            Some(steps) => {
                d.insert_temp(key, steps);
            }
            None => d.remove::<Vec<EditStep>>(key),
        });
    }
}

fn plan_body(ui: &mut egui::Ui, p: &PlanCard) {
    kit::segments(ui, ui.available_width(), &bar(p));
    ui.add_space(2.0);
    for (n, s) in p.steps.iter().enumerate() {
        step_row(ui, p, n + 1, s);
    }
    for c in p.concerns.iter().filter(|c| c.step.is_empty()) {
        ui.horizontal(|ui| {
            kit::icon(ui, &icons::WARN, 15.0, theme::warn());
            let text = RichText::new(unfenced(&c.message)).size(13.0);
            ui.add(egui::Label::new(text.color(theme::warn())).wrap());
        });
    }
    let unplaced = |step: &str| !p.steps.iter().any(|s| s.id == step);
    if let Some((outcome, step, reason, _)) = &p.finished
        && *outcome != Outcome::Success
        && !reason.is_empty()
        && (unplaced(step) || p.measured.is_empty())
    {
        let ink = if *outcome == Outcome::Canceled {
            theme::warn()
        } else {
            theme::bad()
        };
        let text = RichText::new(super::capitalise(reason))
            .size(13.0)
            .color(ink);
        ui.add(egui::Label::new(text).wrap());
    }
    measured(ui, &p.measured);
}

/// A plan that worked can be kept: it is then a button over the message field.
fn kept_foot(ui: &mut egui::Ui, p: &PlanCard, actions: &mut Vec<Action>) {
    let id = egui::Id::new(("kept", &p.hash));
    let kept: bool = ui.data(|d| d.get_temp(id)).unwrap_or(false);
    ui.horizontal(|ui| {
        if kept {
            ui.label(
                RichText::new("★ Kept as a button")
                    .size(13.0)
                    .color(theme::kept()),
            );
            return;
        }
        let hint = "Keeps the plan under its name; it runs again at a press, once you approve it";
        if ui
            .add(kit::quiet("★ Keep as a button"))
            .on_hover_text(hint)
            .clicked()
        {
            actions.push(Action::Send(Command::Run {
                tool: "plans".to_owned(),
                args: serde_json::json!({
                    "action": "save", "name": kept_name(&p.intent), "hash": p.hash,
                }),
            }));
            ui.data_mut(|d| d.insert_temp(id, true));
        }
    });
}

/// Stop, and Pause where the executor can, while the mission runs.
pub(super) fn running_foot(
    ui: &mut egui::Ui,
    p: &PlanCard,
    can_pause: bool,
    actions: &mut Vec<Action>,
) {
    ui.horizontal(|ui| {
        if can_pause {
            let label = if p.paused { "Resume" } else { "Pause" };
            if ui.add(kit::quiet(label)).clicked() {
                actions.push(Action::Pause(!p.paused));
            }
        }
        if ui.add(kit::quiet("Stop")).clicked() {
            actions.push(Action::Send(Command::StopMission));
        }
    });
}

/// What was measured over the step that failed, each `what: value` line as a fact.
fn measured(ui: &mut egui::Ui, lines: &[String]) {
    if lines.is_empty() {
        return;
    }
    let facts: Vec<(String, String)> = lines
        .iter()
        .map(|line| {
            let line = unfenced(line);
            let (what, value) = line.split_once(": ").unwrap_or(("Measured", &line));
            (super::capitalise(what), value.to_owned())
        })
        .collect();
    kit::well(ui, |ui| {
        ui.spacing_mut().item_spacing.y = 5.0;
        ui.label(theme::title("Measured", 12.5));
        kit::facts(ui, &facts);
    });
}

/// The name a plan is kept under: its intent, cut between words at 42 characters.
pub(super) fn kept_name(intent: &str) -> String {
    let mut name = String::new();
    for word in intent.split_whitespace() {
        if !name.is_empty() && name.chars().count() + word.chars().count() > 41 {
            break;
        }
        if !name.is_empty() {
            name.push(' ');
        }
        name.push_str(word);
    }
    name.trim_end_matches(['.', ',', ';'])
        .chars()
        .take(60)
        .collect()
}

/// `word` with its first letter in capitals, unless it begins with a name such as a model's id,
/// `gemini-3.1-flash-lite`, which is written as it is.
pub fn capitalise(word: &str) -> String {
    let first = word.split_whitespace().next().unwrap_or_default();
    if first
        .chars()
        .any(|c| c.is_ascii_digit() || matches!(c, '-' | '_' | '/' | '.'))
    {
        return word.to_owned();
    }
    let mut c = word.chars();
    c.next()
        .map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_plan_is_kept_under_whole_words_of_its_intent() {
        assert_eq!(
            kept_name("take the mug to the kitchen."),
            "take the mug to the kitchen"
        );
        let long = kept_name("walk to the office and look for the red mug on the desk");
        assert_eq!(long, "walk to the office and look for the red");
    }

    #[test]
    fn a_skill_reads_as_words_and_an_id_is_no_name() {
        assert_eq!(words("GoToPlace"), "Go to place");
        assert_eq!(words("WalkStraight"), "Walk straight");
        assert!(is_id("O17") && is_id("R3"));
        assert!(!is_id("office") && !is_id("O") && !is_id("Office2"));
    }
}
