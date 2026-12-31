//! What the robot measured while a step failed, in one small table for whoever has to say why.
//!
//! A picture of a hand beside a cup says little of why the pick failed; how far the hand closed,
//! what it held, the stack's own error and where the object was before and after say most of it.
//! The profile's `[[mission.signal]]` name the robot's own numbers.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::sync::Arc;
use std::time::Duration;

use serde_json::Value;
use tokio::sync::oneshot;

use super::check::{self, Observed};
use super::execution::Ended;
use super::plan::PlannedStep;
use super::{Missions, Outcome, hands};
use crate::lock;
use crate::profile::{Meaning, SignalConfig};
use crate::text;

/// How often a signal is read while its step runs: a hand closes and opens again within one.
const EVERY: Duration = Duration::from_millis(200);
/// How long a reading waits for a message, and how old one may be.
const WAIT: Duration = Duration::from_millis(500);
const FRESH: Duration = Duration::from_secs(1);
/// An object found this far from where it was has been moved, m.
const MOVED_M: f64 = 0.3;

/// One signal over a step.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Trace {
    before: Option<f64>,
    least: f64,
    most: f64,
    after: Option<f64>,
}

impl Trace {
    fn note(&mut self, value: f64) {
        if self.before.is_none() {
            (self.before, self.least, self.most) = (Some(value), value, value);
        }
        self.least = self.least.min(value);
        self.most = self.most.max(value);
        self.after = Some(value);
    }

    /// The value farthest from the one before the step.
    fn peak(&self) -> Option<f64> {
        let before = self.before?;
        Some(if self.most - before >= before - self.least {
            self.most
        } else {
            self.least
        })
    }
}

/// What was measured over a step.
#[derive(Debug, Default)]
pub(super) struct Measured {
    /// Each signal about the step.
    signals: Vec<(SignalConfig, Trace)>,
    /// What each hand held as it began, by hand.
    held: BTreeMap<String, String>,
    /// The step's object as the world model had it when it began.
    object: Option<Value>,
    /// The hands the step used.
    hands: Vec<String>,
}

/// Measures a step until it is told that the step has ended.
pub(super) struct Watch {
    ended: oneshot::Sender<()>,
    task: tokio::task::JoinHandle<Measured>,
}

impl Watch {
    /// The step has ended: what was measured.
    pub(super) async fn end(self) -> Measured {
        let _ = self.ended.send(());
        self.task.await.unwrap_or_default()
    }
}

/// The steps of a mission being measured, and the last measure of each that has ended.
#[derive(Default)]
pub(super) struct Measuring {
    running: BTreeMap<String, Watch>,
    ended: BTreeMap<String, tokio::task::JoinHandle<Measured>>,
}

impl Measuring {
    /// Follows the steps of `compiled` that `turned` to another status.
    pub(super) fn follow(
        &mut self,
        missions: &Arc<Missions>,
        compiled: &super::plan::Compiled,
        turned: &[(String, &'static str)],
    ) {
        for (id, status) in turned {
            if let Some(step) = compiled.steps.iter().find(|s| s.id == *id) {
                self.note(missions, step, status);
            }
        }
    }

    /// `step` turned to `status`: it is measured from the start of its latest try to its end.
    fn note(&mut self, missions: &Arc<Missions>, step: &PlannedStep, status: &str) {
        match status {
            "running" => {
                self.running
                    .entry(step.id.clone())
                    .or_insert_with(|| missions.measure(step));
            }
            "success" | "failure" => {
                if let Some(watch) = self.running.remove(&step.id) {
                    self.ended
                        .insert(step.id.clone(), tokio::spawn(watch.end()));
                }
            }
            _ => {}
        }
    }

    /// What was measured over `step`; the others are dropped.
    pub(super) async fn of(mut self, step: &str) -> Option<Measured> {
        match self.running.remove(step) {
            Some(watch) => Some(watch.end().await),
            None => self.ended.remove(step)?.await.ok(),
        }
    }
}

impl Missions {
    /// Starts to measure `step`, which has just begun.
    pub(super) fn measure(self: &Arc<Self>, step: &PlannedStep) -> Watch {
        let (ended, mut over) = oneshot::channel();
        let (me, step) = (Arc::clone(self), step.clone());
        let task = tokio::spawn(async move {
            let (hands, base) = me.uses(&step);
            let mut signals: Vec<(SignalConfig, Trace)> = me
                .config
                .signals
                .iter()
                .filter(|s| match s.about.as_str() {
                    "" => true,
                    "base" => base,
                    hand => hands.iter().any(|h| h == hand),
                })
                .map(|s| (s.clone(), Trace::default()))
                .collect();
            let (seen, ()) = tokio::join!(me.observe(), me.read_signals(&mut signals));
            let mut every = tokio::time::interval(EVERY);
            every.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
            loop {
                tokio::select! {
                    _ = &mut over => break,
                    _ = every.tick(), if !signals.is_empty() => me.read_signals(&mut signals).await,
                }
            }
            me.read_signals(&mut signals).await;
            Measured {
                signals,
                held: seen
                    .hands
                    .all(&seen.state)
                    .map(|(hand, held)| (hand.to_owned(), held))
                    .collect(),
                object: check::step_object(&step, &seen).cloned(),
                hands,
            }
        });
        Watch { ended, task }
    }

    /// The hands a step uses, and whether it moves the base: the hand it names, or those of the
    /// arms its skill takes.
    fn uses(&self, step: &PlannedStep) -> (Vec<String>, bool) {
        let resources = lock(&self.catalog)
            .as_ref()
            .and_then(|c| c.skill(&step.skill).map(|s| s.resources.clone()))
            .unwrap_or_default();
        let base = resources.iter().any(|r| r == "base") || step.target.is_some();
        let names = || self.config.hands.names();
        let chosen: Vec<String> = names()
            .filter(|hand| step.args.iter().any(|a| a.value.trim() == *hand))
            .map(str::to_owned)
            .collect();
        if !chosen.is_empty() {
            return (chosen, base);
        }
        // `left_arm` and `right_arm` are the contract's; the hand on the arm has the robot's name.
        let hands = &self.config.hands;
        let arms = resources.iter().filter(|r| r.ends_with("_arm"));
        let taken: std::collections::BTreeSet<&str> = arms.map(|arm| hands.of_group(arm)).collect();
        (taken.into_iter().map(str::to_owned).collect(), base)
    }

    /// Reads each of `signals` once; one with no message lately keeps what it had.
    async fn read_signals(&self, signals: &mut [(SignalConfig, Trace)]) {
        let read = signals.iter().map(|(signal, _)| async {
            let message = self
                .robot
                .latest_fresh_shared(&signal.topic, &signal.msg_type, WAIT, FRESH)
                .await
                .ok()?;
            Some(signal.scale * value_of(&message, &signal.fields)?)
        });
        let values = futures::future::join_all(read).await;
        for ((_, trace), value) in signals.iter_mut().zip(values) {
            if let Some(value) = value {
                trace.note(value);
            }
        }
    }
}

/// The mean of `fields` of a message; none when one of them is no number in it.
fn value_of(message: &Value, fields: &[String]) -> Option<f64> {
    let values: Option<Vec<f64>> = fields.iter().map(|f| field(message, f)).collect();
    let values = values.filter(|v| !v.is_empty())?;
    #[expect(clippy::cast_precision_loss, reason = "a handful of fields")]
    let count = values.len() as f64;
    Some(values.iter().sum::<f64>() / count)
}

/// The number at `path` in a message: `force.z`, `data[2]`, or `position[left_finger]`, where the
/// `name` array beside `position` says which it is.
fn field(message: &Value, path: &str) -> Option<f64> {
    let mut at = message;
    for part in path.split('.') {
        let (name, key) = match part.strip_suffix(']').and_then(|p| p.split_once('[')) {
            Some((name, key)) => (name, Some(key)),
            None => (part, None),
        };
        let beside = &at["name"];
        at = &at[name];
        if let Some(key) = key {
            let named = || beside.as_array()?.iter().position(|n| n == key);
            at = &at[key.parse().ok().or_else(named)?];
        }
    }
    at.as_f64()
}

/// What `value` says, by the first of `means` it lies in.
fn meaning(means: &[Meaning], value: f64) -> Option<&str> {
    means
        .iter()
        .find(|m| m.from.is_none_or(|from| value >= from) && m.below.is_none_or(|b| value < b))
        .map(|m| m.says.as_str())
}

impl Measured {
    /// The table of a failed `step`, a line per fact. `now` is the robot after it, and `before`
    /// how earlier missions of this request failed.
    pub(super) fn table(
        &self,
        step: &PlannedStep,
        ended: &Ended,
        now: &Observed,
        before: &[String],
    ) -> Vec<String> {
        let mut lines = Vec::new();
        if !ended.code.is_empty() {
            lines.push(format!("error code: {}", ended.code));
        }
        // One with no reading is another hand's, where the profile names several models'.
        let read = || {
            self.signals
                .iter()
                .filter(|(_, trace)| trace.before.is_some())
        };
        lines.extend(read().filter_map(|(signal, trace)| said(signal, trace)));
        for hand in &self.hands {
            if !read().any(|(signal, _)| signal.about == *hand) {
                lines.push(format!(
                    "{} opening and force: not measured on this robot",
                    hands::in_words(hand)
                ));
            }
        }
        let holds = |held: &str| match held {
            "" => "nothing".to_owned(),
            hands::UNKNOWN_HELD => "something unknown".to_owned(),
            held => held.to_owned(),
        };
        for (hand, held) in now.hands.all(&now.state) {
            let was = self.held.get(hand).map_or("", String::as_str);
            if !was.is_empty() || !held.is_empty() || self.hands.iter().any(|h| h == hand) {
                lines.push(format!(
                    "{}: held {} before, holds {} now",
                    hands::in_words(hand),
                    holds(was),
                    holds(&held)
                ));
            }
        }
        lines.extend(self.object_line(now));
        lines.extend(self.robot_line(now));
        let (helps, why) = self.another_try(step, ended, now, before);
        lines.push(format!("the same step again: {helps}, {why}"));
        lines
    }

    /// The step's object as it is now.
    fn object_now<'v>(&self, now: &'v Observed) -> Option<&'v Value> {
        check::object(&now.objects, text(self.object.as_ref()?, "id"))
    }

    /// Where the step's object was as the step began, and where it is now.
    fn object_line(&self, now: &Observed) -> Option<String> {
        let was = self.object.as_ref()?;
        let place = |o: &Value| {
            let p = &o["pose"]["position"];
            let at = |axis: &str| p[axis].as_f64().unwrap_or(0.0);
            format!("({:.2}, {:.2}, {:.2})", at("x"), at("y"), at("z"))
        };
        let mut line = format!(
            "{} {}: at {} before",
            text(was, "label"),
            text(was, "id"),
            place(was)
        );
        match self.object_now(now) {
            None => line.push_str(", no longer in the world model"),
            Some(is) => {
                let _ = match self.moved(now) {
                    Some(m) if m > MOVED_M => write!(line, ", {m:.1} m away at {} now", place(is)),
                    _ => write!(line, ", there still"),
                };
                let described = check::describe_seen(is, now);
                if let Some((_, seen)) = described.split_once(": ") {
                    let _ = write!(line, " ({seen})");
                }
            }
        }
        Some(line)
    }

    /// Where the robot stands and how far it is from the middle of the step's object: a step that
    /// works from where the robot stands may fail for no other reason.
    fn robot_line(&self, now: &Observed) -> Option<String> {
        let object = self.object_now(now)?;
        let (x, y) = now.pose?;
        let p = &object["pose"]["position"];
        let away = (p["x"].as_f64()? - x).hypot(p["y"].as_f64()? - y);
        let room = check::room_of_robot(now).map_or_else(String::new, |r| {
            format!("in {}, ", check::room_said(now, r))
        });
        Some(format!(
            "the robot: {room}{away:.1} m from {}",
            text(object, "id")
        ))
    }

    /// How far the step's object is from where it was as the step began, m; none when it is gone.
    fn moved(&self, now: &Observed) -> Option<f64> {
        let at = |o: &Value| {
            let p = &o["pose"]["position"];
            Some((p["x"].as_f64()?, p["y"].as_f64()?))
        };
        let ((wx, wy), (x, y)) = (at(self.object.as_ref()?)?, at(self.object_now(now)?)?);
        Some((x - wx).hypot(y - wy))
    }

    /// Whether the same step again may help, and why, by rule: a model asked for the same tends to
    /// say yes.
    fn another_try(
        &self,
        step: &PlannedStep,
        ended: &Ended,
        now: &Observed,
        before: &[String],
    ) -> (&'static str, String) {
        let id = self.object.as_ref().map(|o| text(o, "id").to_owned());
        if let Some(id) = &id {
            let state = self
                .object_now(now)
                .map_or(2, |o| o["state"].as_u64().unwrap_or(0));
            if state != 0 {
                return (
                    "no",
                    format!("{id} is not where the plan has it: find it first"),
                );
            }
            if self.moved(now).is_some_and(|m| m > MOVED_M) {
                return ("no", format!("{id} has moved: plan from where it is now"));
            }
        }
        let unsure = |hand: &&String| {
            now.hands.held(&now.state, hand).as_deref() == Some(hands::UNKNOWN_HELD)
        };
        if let Some(hand) = self.hands.iter().find(unsure) {
            let why = format!("what the {} holds is not known", hands::in_words(hand));
            return ("no", why);
        }
        if before.iter().any(|f| *f == failed_as(step, ended)) {
            return ("no", "it failed the same way before".to_owned());
        }
        if let Some((helps, why)) = crate::integrations::another_try(&ended.code) {
            return (if helps { "may help" } else { "no" }, why.to_owned());
        }
        if ended.outcome == Outcome::Timeout {
            return ("may help", "with more time".to_owned());
        }
        match id {
            Some(id) => ("may help once", format!("{id} is still where it was")),
            None => ("not known", "nothing measured says".to_owned()),
        }
    }
}

/// How a step failed, to tell a repeat of the same failure.
pub(super) fn failed_as(step: &PlannedStep, ended: &Ended) -> String {
    format!(
        "{} {}: {}{}",
        step.skill,
        super::ledger::target_of(&step.args),
        ended.code,
        ended.reason
    )
}

/// One signal's line: "right hand closed by: 0.02 rad before, 1.18 at its farthest (closed on
/// nothing), 0.03 after".
fn said(signal: &SignalConfig, trace: &Trace) -> Option<String> {
    let (before, peak, after) = (trace.before?, trace.peak()?, trace.after?);
    let what = |value: f64| {
        meaning(&signal.means, value).map_or_else(String::new, |says| format!(" ({says})"))
    };
    let unit = if signal.unit.is_empty() {
        String::new()
    } else {
        format!(" {}", signal.unit)
    };
    let mut line = format!("{}: {before:.2}{unit} before", signal.name);
    if (peak - after).abs() > 1e-3 + 0.05 * (peak - before).abs() {
        let _ = write!(line, ", {peak:.2} at its farthest{}", what(peak));
    }
    let _ = write!(line, ", {after:.2} after{}", what(after));
    Some(line)
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    fn closing() -> SignalConfig {
        serde_json::from_value(json!({
            "name": "right hand closed by", "topic": "/joint_states",
            "type": "sensor_msgs/msg/JointState",
            "fields": ["position[index]", "position[middle]"], "unit": "rad", "about": "right",
            "means": [{"below": 0.3, "says": "open"}, {"from": 1.1, "says": "closed on nothing"}],
        }))
        .unwrap()
    }

    #[test]
    fn a_number_is_read_by_its_path_index_or_joint() {
        let joints = json!({"name": ["thumb", "index", "middle"], "position": [9.0, 1.0, 1.4]});
        let fields = closing().fields;
        assert_eq!(value_of(&joints, &fields), Some(1.2));
        assert_eq!(field(&joints, "position[0]"), Some(9.0));
        assert_eq!(field(&joints, "position[pinky]"), None);
        let wrench = json!({"wrench": {"force": {"z": -3.5}}});
        assert_eq!(field(&wrench, "wrench.force.z"), Some(-3.5));
        assert_eq!(field(&wrench, "wrench.torque.z"), None);
        assert_eq!(value_of(&joints, &[]), None);
    }

    #[test]
    fn a_hand_that_closed_and_opened_again_is_told_by_its_farthest() {
        let mut trace = Trace::default();
        for value in [0.02, 0.6, 1.18, 0.4, 0.03] {
            trace.note(value);
        }
        assert_eq!(
            said(&closing(), &trace).unwrap(),
            "right hand closed by: 0.02 rad before, 1.18 at its farthest (closed on nothing), \
             0.03 after (open)"
        );
        let mut held = Trace::default();
        held.note(0.02);
        held.note(0.8);
        assert_eq!(
            said(&closing(), &held).unwrap(),
            "right hand closed by: 0.02 rad before, 0.80 after"
        );
        assert_eq!(said(&closing(), &Trace::default()), None);
    }
}
