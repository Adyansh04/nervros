//! What the operator corrects again and again. A correction holds for the plan it was said of;
//! made a second time, it is offered as a rule, by the harness and with buttons. A model left to
//! decide what to keep keeps too much, and never asks.

use std::collections::BTreeMap;
use std::sync::Arc;

use super::plan::{Compiled, PlannedStep, World};
use super::rules::{Doing, Form};
use super::{Missions, catalog::Catalog, tool};
use crate::asks::{Choice, Question, Why};
use crate::lock;
use crate::session::{Command, Event, NotApproved};

/// How often a correction is made before it is offered as a rule.
const OFTEN: u32 = 2;
/// The answer that makes no rule of one.
const NOT_ALWAYS: &str = "No, only when I say so";

/// An argument of a skill that the operator had done another way.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Correction {
    /// The skill.
    pub skill: String,
    /// What it was done to, in a word, such as "mug"; empty for nothing in particular.
    pub thing: String,
    /// The argument.
    pub arg: String,
    /// What the operator had it be.
    pub value: String,
}

/// The plans the operator is asked to approve, and the one they last changed.
#[derive(Debug, Default)]
pub(super) struct Turned {
    /// By request, the hash of the plan as the model made it.
    offered: BTreeMap<u64, String>,
    /// The plan they had changed, until one runs or they ask for something else.
    from: Option<String>,
}

impl Turned {
    /// Follows what the operator does with a plan: an edit on its card, and words instead of a
    /// yes, change it.
    pub(super) fn hear(&mut self, event: &Event) {
        match event {
            Event::ApprovalRequested { id, tool, args, .. } if tool == tool::NAME => {
                let hash = args["hash"].as_str().unwrap_or_default();
                self.offered.insert(*id, hash.to_owned());
            }
            Event::ApprovalEdited { id, .. } => {
                if let Some(hash) = self.offered.get(id) {
                    self.from = Some(hash.clone());
                }
            }
            Event::ApprovalResolved {
                id, not_approved, ..
            } => {
                let hash = self.offered.remove(id);
                if *not_approved == Some(NotApproved::Changed) {
                    self.from = hash;
                }
            }
            Event::User { .. } => self.from = None,
            _ => {}
        }
    }
}

/// What `after` does another way than `before`: a step of the same skill on the same thing with
/// another choice for an argument that has choices.
fn between(
    before: &[PlannedStep],
    after: &[PlannedStep],
    world: &World,
    catalog: &Catalog,
) -> Vec<Correction> {
    let handled = |step: &PlannedStep| {
        let known = |id: &str| world.objects.iter().find(|o| o.id == id);
        step.args.iter().find_map(|a| known(a.value.trim()))
    };
    let mut found = Vec::new();
    // Each step has one before it at most: of two walks, the first is the first.
    let mut left: Vec<&PlannedStep> = before.iter().collect();
    for step in after {
        let Some(skill) = catalog.skill(&step.skill) else {
            continue;
        };
        let thing = handled(step);
        let was = left.iter().position(|b| {
            b.skill == step.skill && handled(b).map(|o| &o.id) == thing.map(|o| &o.id)
        });
        let Some(was) = was.map(|at| left.remove(at)) else {
            continue;
        };
        for arg in skill.args.iter().filter(|a| !a.choices.is_empty()) {
            if let (Some(old), Some(new)) = (was.arg(&arg.name), step.arg(&arg.name))
                && !old.eq_ignore_ascii_case(new)
            {
                // "A small white mug" is corrected as a mug.
                let noun = thing.and_then(|o| o.name.split_whitespace().last());
                found.push(Correction {
                    skill: step.skill.clone(),
                    thing: noun.unwrap_or_default().to_lowercase(),
                    arg: arg.name.clone(),
                    value: new.to_owned(),
                });
            }
        }
    }
    found
}

impl Missions {
    /// What the operator had changed in the plan that runs now, against the one they were asked
    /// to approve first.
    pub(super) async fn corrected(&self, compiled: &Compiled) -> Vec<Correction> {
        let Some(from) = lock(&self.turned).from.take() else {
            return Vec::new();
        };
        let (Ok(before), Ok(catalog)) = (self.find(&from), self.catalog().await) else {
            return Vec::new();
        };
        let world = self.world_of(&self.world_only(true).await);
        between(&before.steps, &compiled.steps, &world, &catalog)
    }

    /// Offers each of `corrections` as a rule when the operator has made it before.
    pub(super) async fn learn_from(self: Arc<Self>, corrections: Vec<Correction>) {
        let (Some(rules), Some(asks)) = (self.rules.get(), self.asks.get()) else {
            return;
        };
        for correction in corrections {
            let (store, noted) = (Arc::clone(rules), correction.clone());
            let times = tokio::task::spawn_blocking(move || store.corrected(&noted)).await;
            if !matches!(times, Ok(Ok(times)) if times >= OFTEN) {
                continue;
            }
            let Correction {
                skill,
                thing,
                arg,
                value,
            } = &correction;
            let on = if thing.is_empty() { skill } else { thing };
            let only_it = format!("Always for a {thing}");
            let mut choices = vec!["Always", NOT_ALWAYS];
            if !thing.is_empty() {
                choices.insert(0, &only_it);
            }
            let question = Question {
                text: format!(
                    "You changed the {arg} to {value} for the {on} again. Do it that way from now \
                     on?"
                ),
                choices: choices
                    .iter()
                    .map(|label| Choice {
                        label: (*label).to_owned(),
                        ..Choice::default()
                    })
                    .collect(),
                why: Why::Repeated,
            };
            let answer = asks.ask(question).await.unwrap_or_default();
            let thing = match answer.as_str() {
                "Always" => String::new(),
                answer if answer == only_it => thing.clone(),
                other => {
                    // Asked again only once they have made it as often again.
                    let (store, done) = (Arc::clone(rules), correction.clone());
                    let _ = tokio::task::spawn_blocking(move || store.settled(&done)).await;
                    if other.is_empty() || other == NOT_ALWAYS {
                        continue;
                    }
                    // No word on this: what they typed is what they want now.
                    if let Some(session) = self.session.get() {
                        session.send(Command::Begin(answer));
                    }
                    return;
                }
            };
            let said = format!("{answer}: {arg} {value}");
            let form = Form::With {
                what: Doing {
                    does: skill.clone(),
                    thing,
                    ..Doing::default()
                },
                arg: arg.clone(),
                value: value.clone(),
            };
            let store = Arc::clone(rules);
            let kept = crate::contain::blocking(move || store.add(&said, &form)).await;
            let text = match kept.and_then(|kept| kept) {
                Ok(rule) => format!(
                    "Kept as rule {}: {}. The Agent tab lists it.",
                    rule.id,
                    rule.checked()
                ),
                Err(e) => format!("The rule was not kept: {e}"),
            };
            self.emit(Event::Notice { text });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::plan::{StepArg, Thing};
    use serde_json::json;

    fn pick(object: &str, arm: &str) -> PlannedStep {
        let arg = |name: &str, value: &str| StepArg {
            name: name.into(),
            value: value.into(),
        };
        PlannedStep {
            skill: "PickObject".into(),
            args: vec![arg("object_id", object), arg("arm", arm)],
            ..PlannedStep::default()
        }
    }

    #[test]
    fn a_choice_made_otherwise_for_the_same_thing_is_a_correction() {
        let catalog: Catalog = serde_json::from_value(json!({"catalog_version": "t", "skills": [
            {"name": "PickObject", "max_duration_s": 60, "template": "PickObject", "args": [
                {"name": "object_id", "type": "world_id"},
                {"name": "arm", "type": "string", "enum": ["left", "right"]}]}]}))
        .unwrap();
        let thing = |id: &str, name: &str| Thing {
            id: id.into(),
            name: name.into(),
            ..Thing::default()
        };
        let world = World {
            objects: vec![thing("O1", "small white Mug"), thing("O2", "bowl")],
            ..World::default()
        };
        let made = |before: &[PlannedStep], after: &[PlannedStep]| {
            between(before, after, &world, &catalog)
        };
        let right = [pick("O1", "right")];
        assert_eq!(
            made(&right, &[pick("O1", "left")]),
            [Correction {
                skill: "PickObject".into(),
                thing: "mug".into(),
                arg: "arm".into(),
                value: "left".into(),
            }]
        );
        assert!(made(&right, &[pick("O1", "Right")]).is_empty());
        assert!(
            made(&right, &[pick("O2", "left")]).is_empty(),
            "another thing is another request"
        );
        // Of two picks of one mug, the first is held against the first and the second against the
        // second.
        let both = [pick("O1", "left"), pick("O1", "right")];
        assert!(made(&both, &both).is_empty());
        let second = made(&both, &[pick("O1", "left"), pick("O1", "left")]);
        assert_eq!((second.len(), second[0].value.as_str()), (1, "left"));
    }

    #[test]
    fn words_or_an_edit_change_a_plan_and_a_yes_or_a_new_request_does_not() {
        let asked = |id: u64, hash: &str| Event::ApprovalRequested {
            id,
            tool: tool::NAME.to_owned(),
            args: json!({ "hash": hash }),
            reason: String::new(),
            can_allow: false,
            always_asks: false,
        };
        let resolved = |id: u64, not_approved: Option<NotApproved>| Event::ApprovalResolved {
            id,
            approved: not_approved.is_none(),
            not_approved,
        };
        let mut turned = Turned::default();
        turned.hear(&asked(1, "aaaa"));
        turned.hear(&resolved(1, Some(NotApproved::Changed)));
        turned.hear(&asked(2, "bbbb"));
        turned.hear(&resolved(2, None));
        assert_eq!(turned.from.as_deref(), Some("aaaa"), "the first plan");
        turned.hear(&Event::User {
            turn: 2,
            text: "And now the bowl.".into(),
        });
        assert_eq!(turned.from, None);
        turned.hear(&asked(3, "cccc"));
        turned.hear(&Event::ApprovalEdited {
            id: 3,
            args: json!({"hash": "dddd"}),
            reason: String::new(),
        });
        turned.hear(&resolved(3, None));
        assert_eq!(turned.from.as_deref(), Some("cccc"));
    }
}
