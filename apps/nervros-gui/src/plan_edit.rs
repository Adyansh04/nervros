//! Editing a plan while it waits for approval: change a step's arguments, move or drop a step.
//! The session checks the edit as it checks the model's plans; until it passes, the plan that was
//! asked about stays the one that runs if approved.

use nervros_core::mission::plan::PlannedStep;
use nervros_core::mission::sanity::Concern;
use rerun::external::egui::{self, Align, Layout, RichText};
use serde_json::{Value, json};

use crate::{icons, kit, theme};

/// A step being edited. The planner's own walks are left out: it adds them again where needed.
#[derive(Debug, Clone, PartialEq)]
pub struct EditStep {
    /// The plan's id for it, which later steps take what it hands on by.
    id: Option<String>,
    skill: String,
    args: Vec<(String, String)>,
    retries: u8,
    optional: bool,
    timeout_s: f64,
}

/// The steps the operator can edit.
pub fn editable(steps: &[PlannedStep]) -> Vec<EditStep> {
    steps
        .iter()
        .filter(|s| !s.added)
        .map(|s| EditStep {
            id: s.name.clone(),
            skill: s.skill.clone(),
            args: s
                .args
                .iter()
                .map(|a| (a.name.clone(), a.value.clone()))
                .collect(),
            retries: s.retries,
            optional: s.optional,
            timeout_s: s.timeout_s,
        })
        .collect()
}

/// The plan with every concern's fix applied, or `None` when no concern has one. Fixes are
/// matched to steps by id before the planner's walks are dropped.
pub fn fixed(steps: &[PlannedStep], concerns: &[Concern]) -> Option<Vec<EditStep>> {
    if concerns.iter().all(|c| c.fix.is_none()) {
        return None;
    }
    let mut steps = steps.to_vec();
    for c in concerns {
        let Some(fix) = &c.fix else { continue };
        if let Some(arg) = steps
            .iter_mut()
            .find(|s| s.id == c.step)
            .and_then(|s| s.args.iter_mut().find(|a| a.name == fix.name))
        {
            arg.value.clone_from(&fix.value);
        }
    }
    Some(editable(&steps))
}

/// The edit as `run_mission`'s arguments.
pub fn plan_args(intent: &str, steps: &[EditStep]) -> Value {
    let steps: Vec<Value> = steps
        .iter()
        .map(|s| {
            let mut step = json!({
                "skill": s.skill,
                "args": s.args.iter().map(|(name, value)| json!({"name": name, "value": value})).collect::<Vec<_>>(),
                "retries": s.retries,
                "optional": s.optional,
                "timeout_s": s.timeout_s,
            });
            if let Some(id) = &s.id {
                step["id"] = json!(id);
            }
            step
        })
        .collect();
    json!({"intent": intent, "steps": steps})
}

/// Draws each step with its arguments as fields, and buttons to move and drop it.
pub fn editor(ui: &mut egui::Ui, salt: egui::Id, steps: &mut Vec<EditStep>) {
    let mut moved: Option<(usize, usize)> = None;
    let mut dropped: Option<usize> = None;
    let last = steps.len().saturating_sub(1);
    for (i, step) in steps.iter_mut().enumerate() {
        kit::well(ui, |ui| {
            ui.horizontal(|ui| {
                let number = RichText::new((i + 1).to_string()).font(theme::bold(12.5));
                ui.label(number.color(theme::dim()));
                ui.label(theme::title(&step.skill, 13.0));
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.spacing_mut().item_spacing.x = 2.0;
                    let mut button = |on: bool, icon, name: String| {
                        ui.add_enabled_ui(on, |ui| kit::icon_button(ui, icon, &name).clicked())
                            .inner
                    };
                    if button(last > 0, &icons::TRASH, format!("Drop step {}", i + 1)) {
                        dropped = Some(i);
                    }
                    if button(i < last, &icons::DOWN, format!("Move step {} down", i + 1)) {
                        moved = Some((i, i + 1));
                    }
                    if button(i > 0, &icons::UP, format!("Move step {} up", i + 1)) {
                        moved = Some((i, i - 1));
                    }
                });
            });
            for (name, value) in &mut step.args {
                ui.horizontal(|ui| {
                    let label = RichText::new(name.replace('_', " ")).size(12.5);
                    let label = egui::Label::new(label.color(theme::dim())).truncate();
                    let label = ui.add_sized([96.0, 22.0], label);
                    let field = egui::TextEdit::singleline(value)
                        .id_salt(salt.with((i, name.as_str())))
                        .desired_width(f32::INFINITY)
                        .font(egui::TextStyle::Monospace);
                    ui.add(field).labelled_by(label.id);
                });
            }
        });
    }
    if let Some((from, to)) = moved {
        steps.swap(from, to);
    }
    if let Some(i) = dropped {
        steps.remove(i);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nervros_core::mission::plan::StepArg;

    fn step(id: &str, skill: &str, args: &[(&str, &str)], added: bool) -> PlannedStep {
        PlannedStep {
            id: id.to_owned(),
            skill: skill.to_owned(),
            args: args
                .iter()
                .map(|(n, v)| StepArg {
                    name: (*n).to_owned(),
                    value: (*v).to_owned(),
                })
                .collect(),
            timeout_s: 30.0,
            added,
            ..PlannedStep::default()
        }
    }

    #[test]
    fn fixes_land_on_their_steps_and_the_planners_walks_are_left_to_it() {
        let steps = [
            step("s1", "GoToPlace", &[("place", "near_O18")], true),
            step("s2", "TurnInPlace", &[("degrees", "-90")], false),
        ];
        let concerns = [Concern {
            step: "s2".to_owned(),
            message: "turns the other way".to_owned(),
            fix: Some(StepArg {
                name: "degrees".to_owned(),
                value: "90".to_owned(),
            }),
        }];
        let edit = fixed(&steps, &concerns).unwrap();
        assert_eq!(edit.len(), 1);
        assert_eq!(
            plan_args("turn left", &edit),
            json!({"intent": "turn left", "steps": [{"skill": "TurnInPlace",
                "args": [{"name": "degrees", "value": "90"}], "retries": 0, "optional": false,
                "timeout_s": 30.0}]})
        );
        let no_fix = [Concern {
            fix: None,
            ..concerns[0].clone()
        }];
        assert_eq!(fixed(&steps, &no_fix), None);
    }
}
