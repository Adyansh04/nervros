//! What the harness asks the operator itself, by rule: an amount a plan needs and nobody gave, which
//! of several like things they mean, and what to do once a request has failed as often as it may.
//!
//! A model that is told to ask mostly acts all the same, so where only the operator knows, the
//! plan waits for them. Their answer goes into the plan without another model call where it can.

use std::sync::Arc;
use std::sync::atomic::Ordering;

use serde_json::Value;

use super::amounts::{self, Given, Unit};
use super::catalog::Catalog;
use super::check::{self, Observed};
use super::plan::{Compiled, Plan, Step, StepArg, reference};
use super::{Missions, execution::Ended};
use crate::asks::{Asks, Choice, Question, Why, unanswered};
use crate::lock;
use crate::session::Command;
use crate::text;
use crate::tools::ToolOutcome;

/// The most like things offered to choose from: with more, the operator is better asked to say
/// which in words, by the model.
const MOST_ALIKE: usize = 6;
/// How much of what the operator said is kept to look for amounts in, bytes.
const HEARD: usize = 8000;
/// How many of a request's tool results are kept for the amounts in them.
const RESULTS: usize = 16;

/// An amount of a plan that nobody gave: how far its moves of one kind go in all.
struct Unsaid {
    /// The steps with it, by their place in the plan, and what each has.
    steps: Vec<(usize, f64)>,
    arg: String,
    /// The value it usually has, where the catalog says.
    usual: Option<f64>,
    /// The steps in words, without the amount: "walk straight forward".
    said: String,
}

impl Unsaid {
    fn total(&self) -> f64 {
        self.steps.iter().map(|(_, value)| value).sum()
    }
}

/// An amount of a request's plans that the operator was asked for.
#[derive(Debug, Clone)]
pub(super) struct Settled {
    arg: String,
    /// The steps with it, in words.
    said: String,
    /// How far they go in all.
    amount: f64,
    /// The question and its answer.
    answer: String,
}

/// What the operator's words make of a thing a plan names, by its id or by what it is.
#[derive(Debug)]
enum Meant<'v> {
    /// This one.
    This(&'v Value),
    /// One of these, which only they know; what they called it.
    OneOf(String, Vec<&'v Value>),
}

impl Missions {
    /// Asks the operator through `asks` where only they know.
    #[must_use]
    pub fn with_asks(self: Arc<Self>, asks: Arc<Asks>) -> Arc<Self> {
        // Set once, at start-up.
        let _ = self.asks.set(asks);
        self
    }

    /// Keeps what the operator said, for the amounts and things their later words build on.
    pub(super) fn hear(&self, words: &str) {
        let mut heard = lock(&self.heard);
        heard.push(' ');
        heard.push_str(words);
        if heard.len() > HEARD {
            let cut = heard.ceil_char_boundary(heard.len() - HEARD);
            heard.drain(..cut);
        }
    }

    /// Keeps what a tool found for the request, for the amounts in it.
    pub(super) fn found(&self, result: Arc<Value>) {
        let mut results = lock(&self.results);
        if results.len() == RESULTS {
            results.remove(0);
        }
        results.push(result);
    }

    /// `plan` with the things it names as the operator meant them: by its id each that their words
    /// tell apart, and the one they choose where only they know which. What they were asked goes
    /// into `answers`.
    ///
    /// # Errors
    ///
    /// The model's answer when the plan cannot go on: nobody answered, or they said something the
    /// plan does not simply take.
    pub(super) async fn name_things(
        &self,
        plan: &mut Plan,
        catalog: &Catalog,
        seen: &Observed,
        answers: &mut Vec<String>,
    ) -> Result<(), ToolOutcome> {
        let Some(asks) = self.asks.get() else {
            return Ok(());
        };
        for (chosen, meant) in self.things_meant(plan, catalog, seen) {
            let thing = match meant {
                Meant::This(thing) => thing,
                Meant::OneOf(called, things) => {
                    // They have said which in words of their own: it is the one the model took.
                    let took = things.iter().find(|t| text(t, "id") == chosen);
                    if let Some(thing) = took.filter(|_| lock(&self.told).contains(&called)) {
                        lock(&self.meant).insert(text(thing, "id").to_owned());
                        continue;
                    }
                    let labels = told_apart(&things, seen);
                    let choices = labels.iter().zip(&things).map(|(label, thing)| Choice {
                        label: label.clone(),
                        object: text(thing, "id").to_owned(),
                        ..Choice::default()
                    });
                    let question = Question {
                        text: format!("Which {called} do you mean?"),
                        choices: choices.collect(),
                        why: Why::SeveralFit,
                    };
                    let answer = asks.ask(question).await.ok_or_else(unanswered)?;
                    answers.push(format!("Which {called}? {answer}"));
                    let answered = labels.iter().zip(&things).find(|(label, thing)| {
                        **label == answer || text(thing, "id") == answer.trim()
                    });
                    let Some((_, thing)) = answered else {
                        lock(&self.told).insert(called);
                        return Err(said_instead(&answer));
                    };
                    thing
                }
            };
            lock(&self.meant).insert(text(thing, "id").to_owned());
            swap(&mut plan.steps, catalog, seen, (&chosen, thing));
        }
        Ok(())
    }

    /// `plan` with the amounts nobody gave as the catalog has them, or as the operator answers into
    /// `answers`; whether anything in it changed.
    ///
    /// # Errors
    ///
    /// As [`Self::name_things`].
    pub(super) async fn settle_amounts(
        &self,
        plan: &mut Plan,
        catalog: &Catalog,
        answers: &mut Vec<String>,
    ) -> Result<bool, ToolOutcome> {
        let Some(asks) = self.asks.get() else {
            return Ok(false);
        };
        // The way out of a failure is the agent's to propose, how far it backs off included: the
        // operator approves it on its card.
        if !lock(&self.run_failures).is_empty() {
            return Ok(false);
        }
        let mut changed = false;
        for unsaid in self.amounts_unsaid(plan, catalog) {
            let total = unsaid.total();
            let unit = Unit::of(&unsaid.arg);
            let known = self.answered(&unsaid.arg, &unsaid.said);
            let amount = if let Some(known) = known {
                answers.push(known.answer);
                known.amount
            } else if let Some(usual) = unsaid.usual {
                answers.push(format!(
                    "{} nobody said, so the usual {}",
                    unit.question(&unsaid.arg, &unsaid.said),
                    unit.said(usual)
                ));
                usual
            } else {
                let choices = unit.choices(total).into_iter().map(|label| Choice {
                    label,
                    ..Choice::default()
                });
                let text = unit.question(&unsaid.arg, &unsaid.said);
                let question = Question {
                    text: text.clone(),
                    choices: choices.collect(),
                    why: Why::NotSaid,
                };
                let answer = asks.ask(question).await.ok_or_else(unanswered)?;
                answers.push(format!("{text} {answer}"));
                let amount =
                    amounts::answered(&answer, &unsaid.arg).ok_or_else(|| said_instead(&answer))?;
                lock(&self.settled).push(Settled {
                    arg: unsaid.arg.clone(),
                    said: unsaid.said.clone(),
                    amount,
                    answer: format!("{text} {answer}"),
                });
                amount
            };
            for (at, value) in &unsaid.steps {
                // Several moves share the amount as the plan had them share it.
                let share = amount * value / total.abs();
                changed |= !same(share, *value);
                let args = plan.steps[*at].args.iter_mut();
                for arg in args.filter(|a| a.name == unsaid.arg) {
                    arg.value = ((share * 1000.0).round() / 1000.0).to_string();
                }
            }
        }
        Ok(changed)
    }

    /// Notes what a mission deals with: what the operator means from now on.
    pub(super) fn deals_with(&self, compiled: &Compiled) {
        let named = compiled.steps.iter().flat_map(|s| {
            let args = s.args.iter().map(|a| a.value.trim().to_owned());
            args.chain(s.target.clone())
        });
        lock(&self.meant).extend(named);
    }

    /// What the operator answered for this amount of the request's plans, when they were asked.
    fn answered(&self, arg: &str, said: &str) -> Option<Settled> {
        let settled = lock(&self.settled);
        let known = settled.iter().find(|s| s.arg == arg && s.said == said);
        known.cloned()
    }

    /// The amounts of `plan` that no operator, tool, catalog default or earlier step gave, or that
    /// the operator was asked for, moves of one kind the same way together.
    fn amounts_unsaid(&self, plan: &Plan, catalog: &Catalog) -> Vec<Unsaid> {
        let given = Given::new(&self.request(), &lock(&self.heard), &lock(&self.results));
        let mut out: Vec<Unsaid> = Vec::new();
        for (at, step) in plan.steps.iter().enumerate() {
            let Some(skill) = catalog.skill(&step.skill) else {
                continue;
            };
            for arg in skill.args.iter().filter(|a| a.format == "number") {
                let in_plan = step.args.iter().find(|a| a.name == arg.name);
                let Some(value) = in_plan.and_then(number) else {
                    continue;
                };
                let said = in_words(step, &arg.name);
                // Their answer stands, whatever the next plan says.
                if given.covers(arg, value) && self.answered(&arg.name, &said).is_none() {
                    continue;
                }
                let alike = out.iter_mut().find(|u| {
                    u.arg == arg.name
                        && u.said == said
                        && u.total().is_sign_positive() == value.is_sign_positive()
                });
                if let Some(alike) = alike {
                    alike.steps.push((at, value));
                } else {
                    out.push(Unsaid {
                        steps: vec![(at, value)],
                        arg: arg.name.clone(),
                        usual: amounts::usual(arg),
                        said,
                    });
                }
            }
        }
        out
    }

    /// The things `plan` names that the operator's words make more or less of than it does, each
    /// as the plan names it.
    fn things_meant<'v>(
        &self,
        plan: &Plan,
        catalog: &Catalog,
        seen: &'v Observed,
    ) -> Vec<(String, Meant<'v>)> {
        let request = self.request();
        let known = lock(&self.meant).clone();
        let mut out: Vec<(String, Meant<'v>)> = Vec::new();
        for step in &plan.steps {
            for arg in &step.args {
                let named = arg.value.trim();
                let told = known.contains(named) || out.iter().any(|(n, _)| n == named);
                // A place or a room goes by its own name before any object does.
                let elsewhere = crate::places::find(&seen.places, named).is_some()
                    || check::room_named(seen, named);
                if !names_a_thing(&step.skill, &arg.name, catalog) || told || elsewhere {
                    continue;
                }
                if let Some(meant) = meant(&request, named, seen) {
                    out.push((named.to_owned(), meant));
                }
            }
        }
        out
    }

    /// After a request has failed as often as it may: asks the operator what now, and gives their
    /// answer to the session as their own words.
    pub(super) fn ask_what_now(self: &Arc<Self>, ended: &Ended) {
        let (Some(asks), Some(session)) = (self.asks.get().cloned(), self.session.get().cloned())
        else {
            return;
        };
        let me = Arc::clone(self);
        let question = Question {
            text: format!(
                "It has failed {} times, last because {}. What now?",
                lock(&self.run_failures).len(),
                ended.reason
            ),
            choices: ["Try it once more", "Leave it for now"]
                .map(|label| Choice {
                    label: label.to_owned(),
                    ..Choice::default()
                })
                .to_vec(),
            why: Why::RetriesUsed,
        };
        // On its own: the question outlives the mission it follows, and ends with its answer or
        // the time an answer has.
        tokio::spawn(async move {
            if let Some(answer) = asks.ask(question).await {
                me.goes_on.store(true, Ordering::SeqCst);
                session.send(Command::Begin(answer));
            }
        });
    }
}

/// The model's answer when the operator said something a plan does not simply take.
fn said_instead(answer: &str) -> ToolOutcome {
    ToolOutcome::refused(format!(
        "the operator was asked about this plan and said: \"{answer}\". Nothing ran: plan again \
         with that"
    ))
}

/// An argument's value as a number; none for what an earlier step hands on.
fn number(arg: &StepArg) -> Option<f64> {
    reference(&arg.value)
        .is_none()
        .then(|| arg.value.trim().parse().ok())
        .flatten()
}

/// Whether two amounts are one.
fn same(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

/// A step in words without argument `but`: "walk straight forward".
fn in_words(step: &Step, but: &str) -> String {
    let mut words = String::new();
    for c in step.skill.chars() {
        if c.is_uppercase() && !words.is_empty() {
            words.push(' ');
        }
        words.extend(c.to_lowercase());
    }
    for arg in step.args.iter().filter(|a| a.name != but) {
        words.push(' ');
        words.push_str(arg.value.trim());
    }
    words
}

/// Whether an argument of a step names a thing by its id, rather than words to look for.
fn names_a_thing(skill: &str, arg: &str, catalog: &Catalog) -> bool {
    skill == super::catalog::GO_TO_PLACE
        || catalog
            .skill(skill)
            .and_then(|s| s.args.iter().find(|a| a.name == arg))
            .is_some_and(|a| a.is_world_id() || a.format == "id")
}

/// Puts `meant` where the steps have `chosen`: its id where they name a thing, and what it is
/// called in place of what the other is, as in the words a detector looks for.
fn swap(steps: &mut [Step], catalog: &Catalog, seen: &Observed, (chosen, meant): (&str, &Value)) {
    let was = check::object(&seen.objects, chosen);
    let called = |thing: &Value| {
        let name = text(thing, "name");
        if name.is_empty() {
            text(thing, "label").to_owned()
        } else {
            name.to_owned()
        }
    };
    for step in steps {
        for arg in &mut step.args {
            let value = arg.value.trim();
            let words_for_it = was.is_some_and(|w| {
                [text(w, "name"), text(w, "label")]
                    .iter()
                    .any(|n| !n.is_empty() && value.eq_ignore_ascii_case(n))
            });
            if value == chosen && names_a_thing(&step.skill, &arg.name, catalog) {
                text(meant, "id").clone_into(&mut arg.value);
            } else if value == chosen || words_for_it {
                arg.value = called(meant);
            }
        }
    }
}

/// What the operator's words make of `named`, an object's id or what it is; none when they agree
/// with the plan, or do not speak of it.
///
/// "The red mug" asks for one thing: when several are red mugs, only they know which. "A mug"
/// leaves the choice to the robot, which takes the nearest, and "the mug on the desk" says which.
fn meant<'v>(request: &str, named: &str, seen: &'v Observed) -> Option<Meant<'v>> {
    let by_id = check::object(&seen.objects, named);
    // By what it is, a plan names one only where there is only one.
    let called_so: Vec<&Value> = match by_id {
        Some(thing) => vec![thing],
        None => standing(seen)
            .filter(|o| {
                [text(o, "name"), text(o, "label")]
                    .iter()
                    .any(|n| crate::places::same_words(n, named))
            })
            .collect(),
    };
    if by_id.is_none() && called_so.len() < 2 {
        return None;
    }
    let words = amounts::words(request);
    // "The mug O17" says which by itself.
    if by_id.is_some() && words.contains(&named.to_ascii_lowercase()) {
        return None;
    }
    let first = called_so.first()?;
    let is_one = |o: &Value| called_so.iter().any(|t| text(t, "id") == text(o, "id"));
    let noun = [text(first, "name"), text(first, "label")]
        .iter()
        .filter_map(|n| n.split_whitespace().next_back())
        .map(str::to_ascii_lowercase)
        .find(|n| words.contains(n))?;
    let mut open: Option<(String, Vec<&Value>)> = None;
    // A request may name several: "put the red mug beside the blue mug".
    for at in (0..words.len()).filter(|i| words[*i] == noun) {
        let (called, fitting) = match meant_at(&words, at, seen) {
            Mention::Unread => return None,
            Mention::Any if by_id.is_some() => return None,
            Mention::Any => return nearest(&called_so, seen).map(Meant::This),
            Mention::These(called, fitting) => (called, fitting),
        };
        let fits = fitting.iter().any(|o| is_one(o));
        if let ([one], true) = (fitting.as_slice(), fits) {
            return by_id.is_none().then_some(Meant::This(one));
        }
        let better = open
            .as_ref()
            .is_none_or(|(_, things)| fits && !things.iter().any(|o| is_one(o)));
        if better {
            open = Some((called, fitting));
        }
    }
    open.filter(|(_, fitting)| (1..=MOST_ALIKE).contains(&fitting.len()))
        .map(|(called, fitting)| Meant::OneOf(called, fitting))
}

/// The objects the world model holds to stand somewhere.
fn standing(seen: &Observed) -> impl Iterator<Item = &Value> {
    let objects = seen.objects["objects"].as_array().into_iter().flatten();
    objects.filter(|o| o["state"].as_u64() == Some(0))
}

/// The nearest of `things` to the robot; the first when where it stands is not known.
fn nearest<'v>(things: &[&'v Value], seen: &Observed) -> Option<&'v Value> {
    let far = |thing: &Value| {
        let at = &thing["pose"]["position"];
        match (seen.pose, at["x"].as_f64(), at["y"].as_f64()) {
            (Some((x, y)), Some(ox), Some(oy)) => (ox - x).hypot(oy - y),
            _ => 0.0,
        }
    };
    things
        .iter()
        .copied()
        .min_by(|a, b| far(a).total_cmp(&far(b)))
}

/// What a mention of a thing in the operator's words asks for.
enum Mention<'v> {
    /// Any will do, or the nearest.
    Any,
    /// They say which in a way not read here, such as "the other mug".
    Unread,
    /// One of these, called so.
    These(String, Vec<&'v Value>),
}

/// What the operator means by the noun at word `at` of theirs.
fn meant_at<'v>(words: &[String], at: usize, seen: &'v Observed) -> Mention<'v> {
    const ANY: [&str; 12] = [
        "a", "an", "any", "some", "one", "another", "each", "every", "all", "both", "nearest",
        "closest",
    ];
    const THE: [&str; 8] = ["the", "that", "this", "my", "your", "our", "his", "her"];
    const WHICH: [&str; 15] = [
        "farthest", "left", "right", "first", "second", "third", "last", "other", "same", "next",
        "bigger", "biggest", "smaller", "smallest", "middle",
    ];
    let noun = &words[at];
    // Back to the word that says how many there are: "the small red mug".
    let start = words[..at]
        .iter()
        .rposition(|w| ANY.contains(&w.as_str()) || THE.contains(&w.as_str()))
        .filter(|i| at - i <= 4);
    if start.is_some_and(|i| ANY.contains(&words[i].as_str())) {
        return Mention::Any;
    }
    let adjectives = start.map_or(&[][..], |i| &words[i + 1..at]);
    if adjectives.iter().any(|w| WHICH.contains(&w.as_str())) {
        return Mention::Unread;
    }
    let all: Vec<&Value> = standing(seen).filter(|o| called_by(o, noun)).collect();
    // An adjective nothing is described by, "the good mug", says nothing here.
    let described = |o: &&&Value| {
        let about = format!(
            "{} {} {}",
            text(o, "name"),
            text(o, "label"),
            text(o, "caption")
        );
        let about = amounts::words(&about);
        adjectives.iter().all(|a| about.contains(a))
    };
    let mut fitting: Vec<&Value> = all.iter().filter(described).copied().collect();
    if fitting.is_empty() {
        fitting = all;
    }
    // "on the desk", "in the kitchen": where one of them is, or where it is to go.
    let after = &words[(at + 1).min(words.len())..(at + 6).min(words.len())];
    let there: Vec<&Value> = fitting
        .iter()
        .filter(|o| {
            let place = amounts::words(&placed(o, seen));
            let tells = |w: &&String| w.len() > 2 && *w != "the";
            after.iter().filter(tells).any(|w| place.contains(w))
        })
        .copied()
        .collect();
    if !there.is_empty() {
        fitting = there;
    }
    let with = start.map_or(Vec::new(), |i| having(&words[..i], &fitting, seen));
    if !with.is_empty() {
        fitting = with;
    }
    let called = words[start.map_or(at, |i| i + 1)..=at].join(" ");
    Mention::These(called, fitting)
}

/// Those of `things` that have on or in them what the words `before` name: of two nightstands, "the
/// clock on the nightstand" means the one with the clock. Where something is to be put says nothing
/// of what is there.
fn having<'v>(before: &[String], things: &[&'v Value], seen: &'v Observed) -> Vec<&'v Value> {
    const PUT: [&str; 7] = ["put", "place", "set", "lay", "leave", "drop", "stand"];
    let [.., thing, on] = before else {
        return Vec::new();
    };
    if !matches!(on.as_str(), "on" | "in" | "inside" | "from" | "off")
        || before.iter().any(|w| PUT.contains(&w.as_str()))
    {
        return Vec::new();
    }
    let bears = |o: &&&Value| {
        standing(seen).any(|t| text(t, "support_id") == text(o, "id") && called_by(t, thing))
    };
    things.iter().filter(bears).copied().collect()
}

/// Whether `noun` is what a thing is called: the last word of its name or label.
fn called_by(thing: &Value, noun: &str) -> bool {
    [text(thing, "name"), text(thing, "label")].iter().any(|n| {
        n.split_whitespace()
            .next_back()
            .is_some_and(|w| w.eq_ignore_ascii_case(noun))
    })
}

/// Where a thing is, in words: "on dining table in the kitchen (R2)".
fn placed(thing: &Value, seen: &Observed) -> String {
    let on = check::object(&seen.objects, text(thing, "support_id"))
        .map(|s| format!("on the {}", text(s, "label")));
    let room = Some(text(thing, "room_id"))
        .filter(|r| !r.is_empty())
        .map(|r| format!("in {}", check::room_said(seen, r)));
    match (on, room) {
        (Some(on), Some(room)) => format!("{on} {room}"),
        (Some(place), None) | (None, Some(place)) => place,
        (None, None) => String::new(),
    }
}

/// A label for each of `things`, each other than the rest: what it is and where, and how far it is
/// from the robot where that is not enough.
fn told_apart(things: &[&Value], seen: &Observed) -> Vec<String> {
    let label = |thing: &Value| {
        let name = [text(thing, "name"), text(thing, "label")]
            .into_iter()
            .find(|n| !n.is_empty())
            .unwrap_or("thing");
        format!("{name} {}", placed(thing, seen)).trim().to_owned()
    };
    let labels: Vec<String> = things.iter().map(|t| label(t)).collect();
    labels
        .iter()
        .zip(things)
        .map(|(label, thing)| {
            if labels.iter().filter(|l| *l == label).count() == 1 {
                return label.clone();
            }
            let at = &thing["pose"]["position"];
            match (seen.pose, at["x"].as_f64(), at["y"].as_f64()) {
                (Some((x, y)), Some(ox), Some(oy)) => format!(
                    "{label}, {:.1} m away ({})",
                    (ox - x).hypot(oy - y),
                    text(thing, "id")
                ),
                _ => format!("{label} ({})", text(thing, "id")),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    /// Two red mugs, a blue one and a tray, in two rooms.
    fn seen() -> Observed {
        let thing = |id: &str, name: &str, x: f64, support: &str, room: &str| {
            json!({"id": id, "label": name.split(' ').next_back(), "name": name, "state": 0,
                   "support_id": support, "room_id": room,
                   "pose": {"position": {"x": x, "y": 0.0, "z": 0.0}}})
        };
        Observed {
            pose: Some((0.0, 0.0)),
            objects: json!({"objects": [
                thing("O1", "red mug", 1.0, "O4", "R1"),
                thing("O2", "red mug", 2.0, "O5", "R2"),
                thing("O3", "blue mug", 3.0, "O5", "R2"),
                thing("O4", "dining table", 1.0, "", "R1"),
                thing("O5", "office desk", 2.0, "", "R2"),
                thing("O6", "tray", 2.2, "O5", "R2"),
            ]}),
            rooms: json!({"rooms": [{"id": "R1", "type": "kitchen"}, {"id": "R2", "type": "office"}]}),
            ..Observed::default()
        }
    }

    fn asked(request: &str, named: &str) -> Option<(String, Vec<String>)> {
        let seen = seen();
        match meant(request, named, &seen)? {
            Meant::OneOf(called, things) => {
                let ids = things.iter().map(|t| text(t, "id").to_owned()).collect();
                Some((called, ids))
            }
            Meant::This(thing) => Some((String::new(), vec![text(thing, "id").to_owned()])),
        }
    }

    #[test]
    fn the_operator_is_asked_only_when_their_words_fit_several() {
        let two = Some(("red mug".to_owned(), vec!["O1".to_owned(), "O2".to_owned()]));
        assert_eq!(asked("Pick up the red mug", "O1"), two);
        // A place it is to go to does not say which one it is.
        assert_eq!(asked("Put the red mug on the shelf", "O1"), two);
        assert_eq!(asked("Pick up the red mug in the kitchen", "O1"), None);
        assert_eq!(asked("Bring me the blue mug", "O3"), None);
        assert_eq!(asked("Bring me a mug", "O1"), None, "any will do");
        assert_eq!(asked("Go to the nearest mug", "O1"), None);
        assert_eq!(
            asked("Take the mug on the office desk", "O2").unwrap().1,
            ["O2", "O3"]
        );
        assert_eq!(
            asked("Pick it up", "O1"),
            None,
            "what it is was said before"
        );
        assert_eq!(asked("Go to the tray", "O6"), None);
        assert_eq!(asked("Pick up the red mug, O2", "O2"), None);
        // The plan took another than the words say.
        assert_eq!(
            asked("Pick up the red mug in the kitchen", "O2").unwrap().1,
            ["O1"]
        );
        let both = "Put the red mug beside the blue mug";
        assert_eq!(asked(both, "O2"), two);
        assert_eq!(asked(both, "O3"), None, "the second mug said");
        // Named by what it is, which could be two: as the words tell, or the nearest of any.
        let this = |id: &str| Some((String::new(), vec![id.to_owned()]));
        assert_eq!(asked("Pick up the red mug", "red mug"), two);
        assert_eq!(
            asked("Take the red mug in the office", "red mug"),
            this("O2")
        );
        assert_eq!(asked("Bring me any red mug", "red mug"), this("O1"));
        assert_eq!(asked("Pick up the tray", "tray"), None);
    }

    #[test]
    fn what_stands_on_a_thing_says_which_it_is() {
        let mut seen = seen();
        let second = json!({"id": "O7", "label": "desk", "name": "office desk", "state": 0,
                            "support_id": "", "room_id": "R1"});
        let objects = seen.objects["objects"].as_array_mut().unwrap();
        objects.push(second);
        let which = |request: &str| match meant(request, "O5", &seen) {
            Some(Meant::OneOf(_, things)) => things.len(),
            Some(Meant::This(_)) | None => 0,
        };
        assert_eq!(which("Walk to the desk"), 2);
        assert_eq!(
            which("Pick up the tray on the desk"),
            0,
            "only one has a tray on it"
        );
        assert_eq!(
            which("Put the tray on the desk"),
            2,
            "where it goes, not where it is"
        );
    }

    #[test]
    fn the_thing_meant_goes_in_by_its_id_and_a_phrase_by_what_it_is() {
        let catalog: Catalog = serde_json::from_value(json!({"catalog_version": "t", "skills": [
            {"name": "PickObject", "max_duration_s": 60, "template": "PickObject", "args": [
                {"name": "object_id", "type": "world_id"},
                {"name": "phrase", "type": "string", "format": "phrase"}]}]}))
        .unwrap();
        let seen = seen();
        let blue = check::object(&seen.objects, "O3").unwrap();
        for chosen in ["red mug", "O1"] {
            let step = json!({"skill": "PickObject", "args": [
                {"name": "object_id", "value": chosen}, {"name": "phrase", "value": "red mug"}]});
            let mut steps: Vec<Step> = vec![serde_json::from_value(step).unwrap()];
            swap(&mut steps, &catalog, &seen, (chosen, blue));
            let values: Vec<&str> = steps[0].args.iter().map(|a| a.value.as_str()).collect();
            assert_eq!(values, ["O3", "blue mug"], "in place of {chosen}");
        }
    }

    #[test]
    fn choices_read_apart() {
        let seen = seen();
        let things: Vec<&Value> = seen.objects["objects"].as_array().unwrap()[..3]
            .iter()
            .collect();
        assert_eq!(
            told_apart(&things, &seen),
            [
                "red mug on the table in the kitchen (R1)",
                "red mug on the desk in the office (R2)",
                "blue mug on the desk in the office (R2)",
            ]
        );
        let same = [things[1], things[1]];
        assert_eq!(
            told_apart(&same, &seen)[0],
            "red mug on the desk in the office (R2), 2.0 m away (O2)"
        );
    }
}
