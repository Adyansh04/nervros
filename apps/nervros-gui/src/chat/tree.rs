//! The Tree tab: a mission's behaviour tree as an operator reads it. Its steps hang off a line in
//! the order they run, each a box with what it was asked and how it is going; under the step that
//! runs or failed, the nodes that ran inside it, with their times.

use std::time::Duration;

use nervros_core::duration_words;
use nervros_core::mission::Outcome;
use nervros_core::mission::plan::PlannedStep;
use rerun::external::egui::{self, Stroke, pos2, vec2};

use super::plan::{bar, running_foot, standing, step_row};
use super::{Action, Node, PlanCard};
use crate::kit::{self, Boxed, Step};
use crate::{icons, theme};

/// How far right of the line a step's box starts.
const GUTTER: f32 = 26.0;
/// The line's distance from the left edge.
const SPINE_X: f32 = 9.0;

/// How a node's or a step's status stands.
fn stands(status: &str) -> Step {
    match status {
        "running" => Step::Running,
        "success" => Step::Done,
        "failure" => Step::Failed,
        "idle" | "stopped" | "skipped" => Step::Stopped,
        _ => Step::Waiting,
    }
}

/// The tab: the newest plan's tree, or what will show here.
pub fn tree_tab(
    ui: &mut egui::Ui,
    plan: Option<&PlanCard>,
    can_pause: bool,
    actions: &mut Vec<Action>,
) {
    let Some(p) = plan else {
        kit::empty(
            ui,
            "No mission yet. A plan's tree shows here as soon as it is checked, and comes alive \
             while it runs: each step, what runs inside it, and how long it takes.",
        );
        return;
    };
    let now = standing(p);
    let running = p.mission.is_some() && p.finished.is_none();
    let title = super::capitalise(&p.intent);
    Boxed::new(("tree", &p.hash), now.tone, &icons::TREE, &title)
        .head(|h| h.about(now.line).chip(now.word, now.tone))
        .show(ui, |b| {
            b.body(|ui| kit::segments(ui, ui.available_width(), &bar(p)));
            if running {
                b.foot(|ui| running_foot(ui, p, can_pause, actions));
            }
        });
    ui.add_space(4.0);
    steps(ui, p);
    if running {
        ui.ctx().request_repaint_after(Duration::from_millis(250));
    }
}

/// Seconds since the mission started, while it runs.
fn now_s(p: &PlanCard) -> f64 {
    p.started.map_or(0.0, |s| s.elapsed().as_secs_f64())
}

/// A step's state: from its events, a failed step's from the outcome, and a running one stopped
/// when the mission ended under it.
pub(super) fn step_state(p: &PlanCard, s: &PlannedStep) -> Step {
    let status = p.progress.get(&s.id).map_or("", |(st, _)| st.as_str());
    match (&p.finished, stands(status)) {
        // A stop lands in a step; that step did not fail.
        (Some((Outcome::Canceled, failed, ..)), _) if *failed == s.id => Step::Stopped,
        (Some((_, failed, ..)), _) if *failed == s.id => Step::Failed,
        (Some((Outcome::Canceled, ..)), Step::Running) => Step::Stopped,
        (Some(_), Step::Running) => Step::Failed,
        (_, state) => state,
    }
}

/// A node's path without the uids BehaviorTree.CPP adds to a name, `s2_Walk::5/Sequence::6`
/// becoming `s2_Walk/Sequence`.
fn clean(path: &str) -> String {
    path.split('/')
        .map(|part| part.split_once("::").map_or(part, |(name, _)| name))
        .collect::<Vec<_>>()
        .join("/")
}

/// How long a step took or has run, once it started.
pub(super) fn step_took(p: &PlanCard, s: &PlannedStep) -> Option<f64> {
    let name = format!("{}_{}", s.id, s.skill);
    let node = p.nodes.iter().find(|n| clean(&n.path) == name)?;
    Some(took(p, node))
}

/// When a step began and ended or stands now, seconds into the mission, once it started.
pub(super) fn step_ran(p: &PlanCard, s: &PlannedStep) -> Option<(f64, f64)> {
    let name = format!("{}_{}", s.id, s.skill);
    let node = p.nodes.iter().find(|n| clean(&n.path) == name)?;
    Some((node.started_s, node.started_s + took(p, node).max(0.0)))
}

/// How long a node ran, or has run.
fn took(p: &PlanCard, n: &Node) -> f64 {
    n.ended_s.unwrap_or_else(|| now_s(p)) - n.started_s
}

/// The steps on their line, a dot for how each stands.
fn steps(ui: &mut egui::Ui, p: &PlanCard) {
    // Under the boxes, once it is known how far down they go.
    let line = ui.painter().add(egui::Shape::Noop);
    let mut dots: Vec<(f32, Step)> = Vec::with_capacity(p.steps.len());
    let left = ui.min_rect().left() + SPINE_X;
    for (n, s) in p.steps.iter().enumerate() {
        let top = ui.cursor().top();
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing.x = 0.0;
            ui.add_space(GUTTER);
            ui.vertical(|ui| step_row(ui, p, n + 1, s));
        });
        dots.push((top + 20.0, step_state(p, s)));
        ui.add_space(3.0);
    }
    let painter = ui.painter();
    if let (Some((first, _)), Some((last, _))) = (dots.first(), dots.last()) {
        let spine = [pos2(left, *first), pos2(left, *last)];
        painter.set(
            line,
            egui::Shape::line_segment(spine, Stroke::new(2.0, theme::line())),
        );
    }
    for (y, state) in dots {
        let centre = pos2(left, y);
        painter.circle_filled(centre, 8.0, theme::pan());
        let colour = state.tone().colour();
        match state {
            Step::Waiting => {
                painter.circle_stroke(centre, 5.0, Stroke::new(1.6, colour));
            }
            Step::Running => {
                painter.circle_filled(centre, 9.0, colour.gamma_multiply(0.3));
                painter.circle_filled(centre, 5.5, colour);
            }
            _ => {
                painter.circle_filled(centre, 5.5, colour);
            }
        }
    }
}

/// The wrappers the plan put round the step: its time limit, its tries, whether its failure is
/// passed over, and whether the planner added it.
pub(super) fn wrappers(s: &PlannedStep) -> Vec<String> {
    let mut items = vec![format!("at most {}", duration_words(s.timeout_s))];
    if s.retries > 0 {
        items.push(format!("{} tries", s.retries + 1));
    }
    if s.optional {
        items.push("optional".to_owned());
    }
    if s.added {
        items.push("added by the planner".to_owned());
    }
    items
}

/// The nodes that ran inside a step, as a small tree with their times.
pub(super) fn nodes(ui: &mut egui::Ui, p: &PlanCard, s: &PlannedStep) {
    let under = format!("{}_{}/", s.id, s.skill);
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 0.0;
        for n in &p.nodes {
            let path = clean(&n.path);
            let Some(rest) = path.strip_prefix(&under) else {
                continue;
            };
            let state = match (p.finished.is_some(), stands(&n.status)) {
                (true, Step::Running) => Step::Stopped,
                (_, state) => state,
            };
            let depth = rest.matches('/').count();
            let name = rest.rsplit('/').next().unwrap_or(rest).replace('_', " ");
            let size = vec2(ui.available_width(), 21.0);
            let (line, response) = ui.allocate_exact_size(size, egui::Sense::hover());
            response.on_hover_text(format!("{}: {}", n.path, n.status));
            if !ui.is_rect_visible(line) {
                continue;
            }
            #[expect(clippy::cast_precision_loss, reason = "a tree is a few levels deep")]
            let x = line.left() + 5.0 + 17.0 * depth as f32;
            let y = line.center().y;
            let painter = ui.painter();
            if depth > 0 {
                let edge = Stroke::new(1.4, theme::line());
                let from = x - 13.0;
                painter.line_segment([pos2(from, y - 13.0), pos2(from, y)], edge);
                painter.line_segment([pos2(from, y), pos2(x - 5.0, y)], edge);
            }
            let colour = state.tone().colour();
            painter.circle_filled(pos2(x, y), 4.0, colour);
            let ink = match state {
                Step::Failed => colour,
                Step::Waiting => theme::faint(),
                _ => theme::text(),
            };
            let at = pos2(x + 11.0, y);
            painter.text(at, egui::Align2::LEFT_CENTER, name, theme::body(13.0), ink);
            painter.text(
                pos2(line.right(), y),
                egui::Align2::RIGHT_CENTER,
                seconds(took(p, n)),
                theme::body(12.0),
                theme::dim(),
            );
        }
    });
}

/// A time to a tenth while it is short.
pub(super) fn seconds(s: f64) -> String {
    if s < 10.0 {
        format!("{:.1} s", s.max(0.0))
    } else {
        duration_words(s)
    }
}
