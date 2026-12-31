//! What the model reads when a mission ends.

use std::fmt::Write as _;

use serde_json::Value;

use super::check::Observed;
use super::execution::Ended;
use super::measured::failed_as;
use super::plan::Compiled;
use super::plan::PlannedStep;
use super::{Missions, Outcome, check, hands};
use crate::lock;

/// What was found out about a mission once it ended, for its report.
#[derive(Clone, Copy)]
pub(super) struct Evidence<'a> {
    /// The executor's state and the world model at the end.
    pub(super) seen: &'a Observed,
    /// What happened to the failed step's object.
    pub(super) story: &'a [String],
    /// The robot's earlier missions with it.
    pub(super) moves: &'a [String],
    /// The cameras' check of the goals.
    pub(super) camera: &'a [String],
    /// What its steps found and handed on.
    pub(super) found: &'a [String],
    /// Steps that failed while the mission went on.
    pub(super) passed_over: &'a [String],
    /// Steps nobody could say did their work.
    pub(super) unjudged: &'a [String],
    /// What was measured over the failed step.
    pub(super) measured: &'a [String],
    /// Objects the plan did not name that moved or went missing.
    pub(super) changes: &'a [String],
    /// When the mission began, seconds on the robot's clock.
    pub(super) began_s: f64,
    /// Whether it was for what the operator asked, whose failed missions are counted.
    pub(super) asked: bool,
}

/// The history's newest events a world diff reads: room for the moves among what was only seen.
const CHANGE_EVENTS: u32 = 200;

/// The most objects a report names as changed by the way.
const MOST_CHANGES: usize = 5;

/// The goal checks as one line, each unmet one with the step that should have met it; none when
/// the plan names no end state.
fn goal_checks(compiled: &Compiled, seen: &Observed, began_s: f64) -> Option<String> {
    let verdicts = check::check(&compiled.goal, seen, began_s);
    if verdicts.is_empty() {
        return None;
    }
    let lines: Vec<String> = verdicts
        .iter()
        .map(|v| {
            let mark = match v.ok {
                Some(true) => "holds",
                Some(false) => "DOES NOT hold",
                None => "unchecked",
            };
            let mut line = format!("{} {mark} ({})", v.predicate, v.detail);
            // The executor called every step a success: the cause is the step that should have
            // left this so.
            if v.ok == Some(false)
                && let Some(s) = should_have_left(compiled, &v.predicate)
            {
                let _ = write!(line, ", which {} {} should have left", s.id, s.summary);
            }
            line
        })
        .collect();
    Some(lines.join("; "))
}

/// What each hand holds, when either holds anything.
fn hands_now(seen: &Observed) -> Option<String> {
    if seen.state.is_null() {
        return None;
    }
    let full: Vec<String> = seen
        .hands
        .all(&seen.state)
        .filter(|(_, held)| !held.is_empty())
        .map(|(hand, held)| format!("the {} holds {held}", hands::in_words(hand)))
        .collect();
    (!full.is_empty()).then(|| full.join(" and "))
}

/// The last step that should have left `predicate` holding.
pub(super) fn should_have_left<'c>(
    compiled: &'c Compiled,
    predicate: &str,
) -> Option<&'c PlannedStep> {
    compiled
        .steps
        .iter()
        .rev()
        .find(|s| s.expect.iter().any(|e| e == predicate))
}

impl Missions {
    /// Adds to `report` what failed, why, and what happened to its object; how many missions of the
    /// request have failed, this one among them, or 1 for one the operator did not ask for.
    fn say_failure(
        &self,
        report: &mut String,
        compiled: &Compiled,
        ended: &Ended,
        evidence: &Evidence<'_>,
    ) -> usize {
        let (step, reason) = (ended.step.as_str(), ended.reason.as_str());
        let failed = compiled.steps.iter().find(|s| s.id == step);
        let n = if evidence.asked {
            let mut failures = lock(&self.run_failures);
            failures.push(failed.map_or_else(String::new, |s| failed_as(s, ended)));
            failures.len()
        } else {
            1
        };
        let what = failed.map_or_else(String::new, |s| format!(" {}", s.summary));
        // With no step named, the failure is the mission's as a whole.
        if step.is_empty() {
            let _ = write!(report, " Failed: {reason}.");
        } else {
            let _ = write!(report, " Failed at {step}{what}: {reason}.");
        }
        // The table below says where its object is.
        if evidence.measured.is_empty()
            && let Some(line) = failed.and_then(|s| check::last_seen(s, evidence.seen))
        {
            let _ = write!(report, " The world model: {line}.");
        }
        if !evidence.story.is_empty() {
            let _ = write!(
                report,
                " What happened to it: {}.",
                evidence.story.join(". ")
            );
        }
        if !evidence.moves.is_empty() {
            let _ = write!(
                report,
                " Earlier missions with it: {}.",
                evidence.moves.join("; ")
            );
        }
        n
    }

    /// What the model reads when a mission ends: how it went, the goal checks or why it failed,
    /// where its object was last seen and which earlier missions took it, what else changed, and
    /// what the hands hold now.
    pub(super) fn report(
        &self,
        id: &str,
        compiled: &Compiled,
        ended: &Ended,
        evidence: &Evidence<'_>,
    ) -> String {
        let (step, reason) = (ended.step.as_str(), ended.reason.as_str());
        let mut report = format!(
            "Mission {id} ({}) ended: {} after {:.0} s.",
            compiled.plan.intent, ended.outcome, ended.elapsed_s
        );
        let mut next = "";
        let at = compiled
            .steps
            .iter()
            .find(|s| s.id == step)
            .map_or_else(String::new, |s| format!(" during {} {}", s.id, s.summary));
        let why = if reason.is_empty() {
            String::new()
        } else {
            format!(" ({reason})")
        };
        // Failures count per request, not in a row: a detour that works between two blocked
        // walks does not start the count again, and the operator's next message does. A fault
        // is no failure of the plan, so it counts for nothing.
        if let Some(fault) = ended.fault {
            if ended.outcome == Outcome::Rejected {
                let _ = write!(report, " It could not start{why}.");
            } else {
                let _ = write!(report, " It was cut short{at}{why}.");
            }
            next = fault.next();
        } else if ended.outcome == Outcome::Canceled {
            // A stop the operator or the agent asked for: not a failure to fix.
            let _ = write!(report, " It was stopped{at}{why}.");
            next = "Do not run it again unless the operator asks. Tell them where things stand.";
        } else if ended.outcome == Outcome::Success {
            if let Some(checks) = goal_checks(compiled, evidence.seen, evidence.began_s) {
                let _ = write!(report, " Goal checks: {checks}.");
            }
            if !evidence.camera.is_empty() {
                let _ = write!(report, " Camera check: {}.", evidence.camera.join("; "));
            }
            if !evidence.passed_over.is_empty() {
                let _ = write!(
                    report,
                    " It went on past steps that failed: {}; say what they did not do.",
                    evidence.passed_over.join("; ")
                );
            }
        } else {
            let n = self.say_failure(&mut report, compiled, ended, evidence);
            next = if n > self.config.max_replans as usize {
                "This request has failed too often: do not retry. Tell the operator what went \
                 wrong and what would help."
            } else if evidence.asked && n > self.replans() {
                if let Some(guard) = self.guard.get() {
                    guard.end_request(
                        "the operator said that a failure ends this, and it failed: tell them what \
                         went wrong, and wait for their word",
                    );
                }
                "The operator said that a failure ends this: run nothing more. Find out why \
                 (robot_state, look, log_tail) and tell them what went wrong and what would help."
            } else {
                "Find out why (robot_state, look, log_tail) and say it in one sentence. If the \
                 operator said what to do when it fails, do only that. If not, and a changed plan \
                 can work, run it now: the operator approves it. Otherwise say what is needed."
            };
        }
        if !evidence.found.is_empty() {
            let _ = write!(report, " Its steps found: {}.", evidence.found.join("; "));
        }
        if !evidence.unjudged.is_empty() {
            let _ = write!(
                report,
                " Nobody could check the work of {}: say so, never that it is done.",
                evidence.unjudged.join("; ")
            );
        }
        if !evidence.changes.is_empty() {
            let _ = write!(
                report,
                " Elsewhere in the world model meanwhile: {}.",
                evidence.changes.join("; ")
            );
        }
        if let Some(hands) = hands_now(evidence.seen) {
            let _ = write!(report, " Now {hands}.");
        }
        if !evidence.measured.is_empty() {
            let _ = write!(report, "\nMeasured over {step}:");
            for line in evidence.measured {
                let _ = write!(report, "\n- {line}");
            }
        }
        // What the model should do next goes on its own line, after what happened.
        if !next.is_empty() {
            report.push('\n');
            report.push_str(next);
        }
        report
    }

    /// What happened to the objects `query` names, a line each, from the world model's history;
    /// none when the profile names no history service or it does not answer.
    pub(crate) async fn object_story(&self, query: &str) -> Vec<String> {
        let events = self.world.events_of(query, 0.0).await;
        check::story(&events, &self.observe().await)
    }

    /// Objects the plan did not name that moved or went missing since `since_s` on the robot's
    /// clock, a line each and at most [`MOST_CHANGES`]: what a mission disturbs is in no goal
    /// check.
    pub(super) async fn world_changes(&self, compiled: &Compiled, since_s: f64) -> Vec<String> {
        let named: Vec<&str> = compiled
            .steps
            .iter()
            .flat_map(|s| s.args.iter().map(|a| a.value.as_str()))
            .collect();
        // Evidence beside the report's own: a history that does not answer leaves it out.
        self.changes(since_s, &named).await.unwrap_or_default()
    }

    /// Every object that moved or went missing since `since_s` on the robot's clock, a line each.
    ///
    /// # Errors
    ///
    /// The world model's history did not say, so what changed is unknown, not nothing.
    pub(crate) async fn changes_since(&self, since_s: f64) -> Result<Vec<String>, String> {
        self.changes(since_s, &[]).await
    }

    /// Objects but `leave_out` that moved or went missing for good since `since_s`, at most
    /// [`MOST_CHANGES`] lines and the rest counted.
    async fn changes(&self, since_s: f64, leave_out: &[&str]) -> Result<Vec<String>, String> {
        let all = self.world.events("", since_s, CHANGE_EVENTS).await?;
        // The newest come back: at the cap, older moves may be missing from the lines.
        let capped = all.len() >= usize::try_from(CHANGE_EVENTS).unwrap_or(usize::MAX);
        let events: Vec<Value> = check::lasting(all)
            .into_iter()
            .filter(|e| !leave_out.contains(&e["id"].as_str().unwrap_or_default()))
            .collect();
        let mut lines = check::story(&events, &self.observe().await);
        if lines.len() > MOST_CHANGES {
            let more = lines.len() - MOST_CHANGES;
            lines.truncate(MOST_CHANGES);
            lines.push(format!("{more} more"));
        }
        if capped {
            lines.push("maybe more before these".to_owned());
        }
        Ok(lines)
    }
}
