//! What the mission ledger keeps, in the Library tab: the latest missions, each to open or run
//! again; plans saved by name, to run or forget; and the requests no skill could do.

use std::sync::Arc;
use std::time::{Duration, Instant};

use nervros_core::mission::ledger::{Gap, Ledger, MissionRecord, Template};
use nervros_core::session::Command;
use rerun::external::egui;
use rerun::external::re_ui::UiExt as _;
use serde_json::{Value, json};

use crate::chat::Action;
use crate::icons;
use crate::kit::{self, Group, Tile, Tone};

/// How many of each list the tab shows.
const SHOWN: usize = 8;
/// The ledger is read again after this, or at once after a mission ends.
const FRESH: Duration = Duration::from_secs(5);

/// The ledger's lists, read off the UI thread's hot path at most every few seconds.
#[derive(Default)]
pub struct History {
    read: Option<Instant>,
    missions: Vec<MissionRecord>,
    templates: Vec<Template>,
    gaps: Vec<Gap>,
    error: Option<String>,
}

impl History {
    /// Reads the ledger again on the next draw, as after a mission ends.
    pub fn stale(&mut self) {
        self.read = None;
    }

    fn refresh(&mut self, ledger: &Ledger) {
        if self.read.is_some_and(|at| at.elapsed() < FRESH) {
            return;
        }
        self.read = Some(Instant::now());
        match (ledger.recent(SHOWN), ledger.templates(), ledger.gaps(SHOWN)) {
            (Ok(missions), Ok(templates), Ok(gaps)) => {
                (self.missions, self.templates, self.gaps) = (missions, templates, gaps);
                self.error = None;
            }
            (Err(e), ..) | (_, Err(e), _) | (.., Err(e)) => self.error = Some(e.to_string()),
        }
    }
}

/// The saved plans, for their buttons elsewhere.
impl History {
    pub fn saved(&mut self, ledger: Option<&Arc<Ledger>>) -> &[Template] {
        if let Some(ledger) = ledger {
            self.refresh(ledger);
        }
        &self.templates
    }
}

/// The plan of a recorded mission, to run it again as the operator's own.
fn again(m: &MissionRecord) -> Value {
    // A mission from before plans were kept runs again from its steps, without their ids.
    let steps = if m.plan.is_array() {
        m.plan.clone()
    } else {
        m.steps
            .iter()
            .map(|s| json!({"skill": s.skill, "args": s.args}))
            .collect()
    };
    json!({"intent": m.intent, "steps": steps})
}

fn ago(at_s: f64) -> String {
    nervros_core::ago(nervros_core::now_s() - at_s)
}

/// The three lists, or nothing when the robot keeps no ledger.
pub fn show(
    ui: &mut egui::Ui,
    history: &mut History,
    ledger: Option<&Arc<Ledger>>,
    actions: &mut Vec<Action>,
) {
    let Some(ledger) = ledger else {
        return;
    };
    history.refresh(ledger);
    if let Some(e) = &history.error {
        ui.warning_label(format!("The mission ledger cannot be read: {e}"));
    }
    missions(ui, &history.missions, actions);
    templates(ui, &history.templates, actions);
    gaps(ui, &history.gaps);
}

/// Runs `args` as the operator's own mission.
pub fn run(args: Value) -> Action {
    Action::Send(Command::Run {
        tool: "run_mission".to_owned(),
        args,
    })
}

/// How a mission came out, in a tone and words. A run the robot or NervROS cut short is no
/// failure of its plan.
fn outcome(m: &MissionRecord) -> (Tone, String) {
    let tone = match m.outcome.as_str() {
        "success" => Tone::Good,
        "running" => Tone::Info,
        _ if !m.fault.is_empty() => Tone::Plain,
        "canceled" => Tone::Warn,
        _ => Tone::Bad,
    };
    let word = match m.outcome.as_str() {
        "success" => "done".to_owned(),
        "canceled" => "stopped".to_owned(),
        "failure" => "failed".to_owned(),
        other => other.replace('_', " "),
    };
    if m.fault.is_empty() {
        (tone, word)
    } else {
        (tone, format!("{word} ({})", m.fault.replace('_', " ")))
    }
}

fn missions(ui: &mut egui::Ui, list: &[MissionRecord], actions: &mut Vec<Action>) {
    let group = Group::new(&icons::EVENTS, Tone::Accent, "Recent missions").count(list.len());
    group.show(ui, |ui| {
        if list.is_empty() {
            kit::empty(ui, "None yet: a mission is kept here from its start.");
            return;
        }
        let words: Vec<(Tone, String)> = list.iter().map(outcome).collect();
        let tiles: Vec<Tile<'_>> = list
            .iter()
            .zip(&words)
            .map(|(m, (tone, word))| {
                let mut facts = Vec::with_capacity(m.steps.len() + 1);
                if !m.request.is_empty() {
                    facts.push(("Asked", m.request.clone()));
                }
                facts.extend(m.steps.iter().map(|s| {
                    let time = s
                        .seconds
                        .map_or_else(String::new, |x| format!(", {x:.0} s"));
                    let why = if s.reason.is_empty() {
                        String::new()
                    } else {
                        format!(": {}", s.reason)
                    };
                    (
                        s.id.as_str(),
                        format!("{} {}{time}{why}", s.skill, s.outcome),
                    )
                }));
                // Cut short when an earlier NervROS stopped, its end was never kept.
                let took = if m.ended > m.started {
                    format!(", {:.0} s", m.ended - m.started)
                } else {
                    String::new()
                };
                Tile {
                    name: &m.intent,
                    colour: Some(tone.colour()),
                    kind: word,
                    about: format!("{}{took}", ago(m.started)),
                    facts,
                    actions: if m.outcome == "running" {
                        Vec::new()
                    } else {
                        vec![(
                            "Run again",
                            "Plan the same steps; you approve them before the robot moves",
                        )]
                    },
                    note: "at work",
                    ..Tile::default()
                }
            })
            .collect();
        if let Some((n, _)) = kit::tiles(ui, "missions", &tiles) {
            actions.push(run(again(&list[n])));
        }
    });
}

/// The saved plans, each to run or to forget.
fn templates(ui: &mut egui::Ui, list: &[Template], actions: &mut Vec<Action>) {
    let group = Group::new(&icons::STAR, Tone::Kept, "Saved plans").count(list.len());
    group.show(ui, |ui| {
        if list.is_empty() {
            kit::empty(
                ui,
                "None yet: keep a mission that worked as a button, or ask the agent to save it by \
                 name.",
            );
            return;
        }
        let tiles: Vec<Tile<'_>> = list
            .iter()
            .map(|plan| Tile {
                name: &plan.name,
                colour: Some(Tone::Kept.colour()),
                about: format!("{}, {}", plan.intent, crate::programs::times(plan.runs)),
                actions: vec![
                    ("Run", "You approve it before the robot moves"),
                    ("Forget", "Ask to forget it"),
                ],
                ..Tile::default()
            })
            .collect();
        if let Some((n, button)) = kit::tiles(ui, "templates", &tiles) {
            let name = &list[n].name;
            // As the operator's call, so the guard and the log see it as any other.
            actions.push(if button == 0 {
                run(json!({"template": name}))
            } else {
                Action::Send(Command::Run {
                    tool: "plans".to_owned(),
                    args: json!({"action": "forget", "name": name}),
                })
            });
        }
    });
}

fn gaps(ui: &mut egui::Ui, list: &[Gap]) {
    let group = Group::new(&icons::QUESTION, Tone::Warn, "Skill gaps").count(list.len());
    group.show(ui, |ui| {
        if list.is_empty() {
            kit::empty(ui, "None: every request so far had a skill for it.");
            return;
        }
        let tiles: Vec<Tile<'_>> = list
            .iter()
            .map(|g| {
                let mut facts = vec![("Asked", ago(g.at)), ("Why not", g.reason.clone())];
                if !g.nearest.is_empty() {
                    facts.push(("Nearest", g.nearest.clone()));
                }
                Tile {
                    name: &g.request,
                    colour: Some(Tone::Warn.colour()),
                    about: g.reason.clone(),
                    facts,
                    ..Tile::default()
                }
            })
            .collect();
        kit::tiles(ui, "gaps", &tiles);
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::theme;
    use nervros_core::mission::ledger::StepRecord;

    #[test]
    fn a_mission_runs_again_as_its_plan() {
        let plan = json!([
            {"id": "look", "skill": "FindInView", "args": {"phrase": "mug"}, "optional": true},
            {"skill": "PickObject", "args": {"object_id": "{look.object_id}"}}
        ]);
        let mut m = MissionRecord {
            intent: "fetch the mug".to_owned(),
            steps: vec![StepRecord {
                id: "s1".to_owned(),
                skill: "PickObject".to_owned(),
                args: json!({"object_id": "O17", "arm": "left"}),
                ..StepRecord::default()
            }],
            plan: plan.clone(),
            ..MissionRecord::default()
        };
        assert_eq!(again(&m), json!({"intent": "fetch the mug", "steps": plan}));

        m.plan = Value::Null;
        assert_eq!(
            again(&m),
            json!({"intent": "fetch the mug", "steps": [
                {"skill": "PickObject", "args": {"object_id": "O17", "arm": "left"}}]}),
            "a mission from before plans were kept, from its steps"
        );
    }

    #[test]
    fn snapshot_history() {
        let ledger = Ledger::in_memory().unwrap();
        let now = nervros_core::now_s();
        let step = |id: &str, skill: &str, outcome: &str, seconds: f64, reason: &str| StepRecord {
            id: id.to_owned(),
            skill: skill.to_owned(),
            outcome: outcome.to_owned(),
            seconds: Some(seconds),
            reason: reason.to_owned(),
            ..StepRecord::default()
        };
        ledger
            .record(&MissionRecord {
                id: "m1".to_owned(),
                intent: "bring the mug to the tray".to_owned(),
                request: "Bring the small white mug to the tray".to_owned(),
                started: now - 3600.0,
                ended: now - 3506.0,
                outcome: "success".to_owned(),
                steps: vec![
                    step("s1", "GoToTarget", "success", 21.0, ""),
                    step("s2", "PickObject", "success", 44.0, ""),
                ],
                ..MissionRecord::default()
            })
            .unwrap();
        ledger
            .record(&MissionRecord {
                id: "m2".to_owned(),
                intent: "put the cup in the sink".to_owned(),
                started: now - 600.0,
                ended: now - 540.0,
                outcome: "failure".to_owned(),
                failed_step: "s2".to_owned(),
                reason: "the grasp slipped".to_owned(),
                steps: vec![step(
                    "s2",
                    "PickObject",
                    "failure",
                    31.0,
                    "the grasp slipped",
                )],
                ..MissionRecord::default()
            })
            .unwrap();
        ledger
            .save_template("evening check", "look at the kitchen", &json!([]))
            .unwrap();
        ledger
            .note_gap("open the fridge", "no skill opens doors", "PickObject")
            .unwrap();
        let mut history = History::default();
        let mut harness = crate::testkit::harness(egui::vec2(380.0, 600.0), move |ui| {
            egui::Frame::new()
                .fill(theme::pan())
                .inner_margin(egui::Margin::same(12))
                .show(ui, |ui| {
                    show(ui, &mut history, Some(&ledger), &mut Vec::new());
                });
        });
        harness.run_steps(2);
        harness.fit_contents();
        crate::testkit::compare(
            &mut harness,
            "history",
            &egui_kittest::SnapshotOptions::new(),
        );
    }
}
