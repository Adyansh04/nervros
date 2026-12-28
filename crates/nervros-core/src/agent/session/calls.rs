//! Tool calls: the guard's decision, the profile's rules, and running a call.

use std::borrow::Cow;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

use serde_json::{Value, json};

use super::approval::DENIAL_BREAK;
use super::event::{Event, NotApproved};
use super::turn::TurnFlags;
use super::{Shared, millis};
use crate::guard::{Decision, Refusal, RuleAction};
use crate::llm::{ImageInput, ToolReply};
use crate::lock;
use crate::tools::{Assessment, Lane, Resource, Risk, Status, Tool, ToolOutcome, ToolSpec};

/// Who asked for a tool call.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Caller {
    /// The model, in a turn.
    Model,
    /// The operator, from the window.
    Operator,
}

/// What an approval settled: the arguments to run with and what they occupy.
pub(super) struct Approved {
    pub(super) args: Value,
    pub(super) resources: Vec<Resource>,
}

/// Told with the result of what started something that reports back.
const STARTED: &str = "It runs now and reports when it ends. You cannot call another tool in this \
    reply: tell the operator what you started.";
/// Told with the results of a turn's last tool calls.
const OUT_OF_STEPS: &str = "You cannot call another tool: this request is out of steps. Answer the \
    operator in plain words with what you found, and what is left to do.";

/// The same failure this many times in a row in a turn is stuck, not unlucky.
const STUCK_AFTER: u32 = 3;

/// Ends a tool call's chip however the call ends: a stop or the turn's time limit drops the
/// call before it returns, and so does a crash in it.
struct Calling<'a> {
    shared: &'a Shared,
    flags: &'a TurnFlags,
    turn: u64,
    call: u64,
    tool: String,
    started: Instant,
    /// The tool was called, and it is one that may move the robot or change something.
    acting: AtomicBool,
    done: bool,
}

impl Drop for Calling<'_> {
    fn drop(&mut self) {
        if self.done {
            return;
        }
        let (status, message) = if std::thread::panicking() {
            (Status::Failed, "it crashed")
        } else {
            (Status::Stopped, "stopped before it finished")
        };
        let tool = std::mem::take(&mut self.tool);
        // It may have done what it was asked: the next model must not ask for it again.
        if self.acting.load(Ordering::SeqCst) {
            self.flags.acted.store(true, Ordering::SeqCst);
            lock(&self.flags.done).push(format!("{tool}: {message}, so what it did is not known"));
        }
        self.shared.emit(Event::ToolFinished {
            turn: self.turn,
            call: self.call,
            tool,
            status,
            message: message.to_owned(),
            data: Arc::default(),
            ms: millis(self.started.elapsed()),
        });
    }
}

/// The stronger of two rules: a refusal over a request to ask.
fn stronger(
    a: Option<crate::guard::ArgRule>,
    b: Option<crate::guard::ArgRule>,
) -> Option<crate::guard::ArgRule> {
    match (a, b) {
        (Some(a), _) if a.then == RuleAction::Deny => Some(a),
        (_, Some(b)) if b.then == RuleAction::Deny => Some(b),
        (a, b) => a.or(b),
    }
}

/// How long a call stopped mid-way keeps its resources: its own cancel, sent as it is dropped,
/// lands within it, and the base or the arm does not look free while its goal still runs.
const CANCEL_GRACE: std::time::Duration = std::time::Duration::from_secs(5);

/// A call's resources: let go when it ends, or a moment after it is stopped mid-way.
struct Held(Option<crate::guard::ResourceLock>, bool);

impl Drop for Held {
    fn drop(&mut self) {
        if let (Some(lock), false) = (self.0.take(), self.1)
            && let Ok(runtime) = tokio::runtime::Handle::try_current()
        {
            // Detached on purpose: it outlives the stopped call by the grace alone.
            runtime.spawn(async move {
                tokio::time::sleep(CANCEL_GRACE).await;
                drop(lock);
            });
        }
    }
}

impl Shared {
    async fn run(
        &self,
        tool: &Arc<dyn Tool>,
        args: Value,
        resources: &[Resource],
        (lane, calling): (Lane, &Calling<'_>),
    ) -> ToolOutcome {
        let mut held = Held(None, false);
        if !resources.is_empty() {
            match self.guard.lock(resources) {
                Ok(l) => held.0 = Some(l),
                Err(r) => return ToolOutcome::refused(r.message),
            }
        }
        calling
            .acting
            .store(lane != Lane::Observe, Ordering::SeqCst);
        let out = tool.call(args).await;
        held.1 = true;
        out
    }

    /// What a call would do, for a tool whose risk depends on its arguments, and the answer when
    /// it cannot go out at all, before anyone is asked to approve it. The model's arguments are
    /// checked against the schema first: a skill name it made up ends here.
    async fn assess(
        tool: &Arc<dyn Tool>,
        args: &Value,
        caller: Caller,
    ) -> Option<Result<Assessment, ToolOutcome>> {
        match caller {
            Caller::Model => {
                let invalid = crate::argcheck::check(&tool.spec().parameters, args);
                if invalid.is_empty() {
                    tool.assess(args).await
                } else {
                    Some(Err(ToolOutcome::failed(format!(
                        "{}; call it again with arguments that fit",
                        invalid.join("; ")
                    ))))
                }
            }
            Caller::Operator => match tool.assess_operator(args.clone()).await {
                Some(checked) => Some(checked),
                None => tool.assess(args).await,
            },
        }
    }

    /// Asks the operator, then runs it if they approve. After `DENIAL_BREAK` denials in a row the
    /// model is told to stop asking, and asks no more until the operator approves or speaks.
    async fn approved_run(
        &self,
        tool: &Arc<dyn Tool>,
        spec: &ToolSpec,
        args: Value,
        reason: String,
        (caller, calling): (Caller, &Calling<'_>),
    ) -> ToolOutcome {
        if caller == Caller::Model && self.denials.load(Ordering::SeqCst) >= DENIAL_BREAK {
            return ToolOutcome::refused(format!(
                "the operator turned down the last {DENIAL_BREAK} requests: stop asking, and ask \
                 them what they want instead"
            ));
        }
        let request = format!("{} {args}", spec.name);
        if caller == Caller::Model && lock(&self.denied).contains(&request) {
            return ToolOutcome::refused(
                "the operator turned down this same request already: change it, or ask them what \
                 they want",
            );
        }
        let asked = Approved {
            args,
            resources: spec.resources.clone(),
        };
        let a = match self
            .ask_approval(tool, &spec.name, reason, spec.risk, asked)
            .await
        {
            Ok(a) => a,
            Err(why) => return self.not_run(why, request),
        };
        self.denials.store(0, Ordering::SeqCst);
        // Disarming during the wait outranks an approval given before it.
        if spec.lane() == Lane::Act && !self.guard.armed() {
            return ToolOutcome::refused(
                "the robot was disarmed while this waited for approval; nothing ran",
            );
        }
        self.run(tool, a.args, &a.resources, (spec.lane(), calling))
            .await
    }

    /// What the model is told of a request that did not run, and why, in so many words: a small
    /// model read a bare refusal as a request still waiting for approval.
    fn not_run(&self, why: NotApproved, request: String) -> ToolOutcome {
        // Words are no refusal: they say what the operator wants.
        let n = if why == NotApproved::Changed {
            0
        } else {
            self.denials.fetch_add(1, Ordering::SeqCst) + 1
        };
        if n >= DENIAL_BREAK {
            return ToolOutcome::refused(format!(
                "the operator did not approve this, {n} times in a row, so nothing ran: stop \
                 acting and ask them what they want"
            ));
        }
        ToolOutcome::refused(match why {
            NotApproved::Denied => {
                // Only a no: a request nobody answered may be asked again.
                lock(&self.denied).insert(request);
                // Worded flatly: a small model reads "did not approve" as "not yet".
                "the operator said no: it did not run, and it is not waiting for approval. Tell \
                 them it was not done"
                    .to_owned()
            }
            NotApproved::Changed => format!(
                "the operator neither approved nor refused it, but said: \"{}\". Nothing ran. \
                 Change your request to that and send it again: they see the new one before it \
                 runs",
                std::mem::take(&mut *lock(&self.changed))
            ),
            NotApproved::Disarmed => "the robot was disarmed while this waited for approval, so \
                                      nothing ran and nothing waits"
                .to_owned(),
            NotApproved::Unanswered => format!(
                "nobody answered within {}, so nothing ran and nothing waits",
                crate::duration_words(self.config.approval_ttl.as_secs_f64())
            ),
        })
    }

    /// The guard's decision, tightened by the profile's rule for this call: its refusal stands
    /// over everything, and its question makes an allowed call ask.
    fn decide(
        &self,
        spec: &ToolSpec,
        args: &Value,
        caller: Caller,
        rule: Option<crate::guard::ArgRule>,
        always_asks: bool,
    ) -> Decision {
        if let Some(r) = rule.as_ref().filter(|r| r.then == RuleAction::Deny) {
            return Decision::Deny(Refusal::new("rule", r.reason.clone()));
        }
        let decision = match caller {
            Caller::Model => self.guard.decide(spec, args),
            Caller::Operator => self.guard.decide_operator(spec),
        };
        // Also for the operator: a stored request asked again ("Ask again") runs as theirs, and
        // what always asks, a keep-out removal, asks then too.
        let decision = match (decision, rule) {
            (Decision::Allow, Some(r)) => Decision::NeedApproval { reason: r.reason },
            (Decision::Allow, None) if always_asks => Decision::NeedApproval {
                reason: format!("`{}` asks the operator first", spec.name),
            },
            // Allowed for the session, unless this call moves the robot or always asks.
            (Decision::NeedApproval { .. }, None)
                if caller == Caller::Model
                    && !always_asks
                    && !matches!(spec.risk, Risk::Motion | Risk::Manipulation)
                    && lock(&self.allowed)
                        .contains(&super::approval::allowance(&spec.name, args)) =>
            {
                Decision::Allow
            }
            (decision, _) => decision,
        };
        let (verdict, why) = match &decision {
            Decision::Allow => ("allow", ""),
            Decision::NeedApproval { reason } => ("ask", reason.as_str()),
            Decision::Deny(r) => ("deny", r.message.as_str()),
        };
        tracing::info!(nervros.tool = %spec.name, nervros.guard = verdict, why, "guard");
        decision
    }

    pub(super) async fn invoke(
        &self,
        tool: &Arc<dyn Tool>,
        turn: u64,
        args: Value,
        flags: &TurnFlags,
        caller: Caller,
    ) -> ToolReply {
        let call = self.calls.fetch_add(1, Ordering::Relaxed) + 1;
        // The stop is never held up: no budget, loop breaker, rule or argument check applies.
        let stopping = self.stop.as_ref().is_some_and(|s| Arc::ptr_eq(s, tool));
        let (assessed, rule) = if stopping {
            (None, None)
        } else {
            // The profile's rules read the arguments as they were sent, before checking settled
            // them.
            let rule = self.guard.rule(&tool.spec().name, &args).cloned();
            (Self::assess(tool, &args, caller).await, rule)
        };
        let (mut assessment, early) = match assessed {
            Some(Ok(a)) => (Some(a), None),
            Some(Err(out)) => (None, Some(out)),
            None => (None, None),
        };
        let args = assessment
            .as_mut()
            .and_then(|a| a.args.take())
            .unwrap_or(args);
        // And as the call will run, such as a plan by its hash: the model's spelling of a place
        // does not slip past a rule on where it resolves to.
        let rule = if stopping {
            None
        } else {
            let view = tool.rule_view(&args);
            let settled = view.and_then(|v| self.guard.rule(&tool.spec().name, &v).cloned());
            stronger(rule, settled)
        };
        let asked_by_rule = rule
            .as_ref()
            .filter(|r| r.then == RuleAction::Ask)
            .map(|r| r.reason.clone());
        let spec = match &assessment {
            Some(a) => {
                let mut spec = tool.spec().into_owned();
                spec.risk = a.risk;
                spec.resources.clone_from(&a.resources);
                Cow::Owned(spec)
            }
            None => tool.spec(),
        };
        self.emit(Event::ToolStarted {
            turn,
            call,
            tool: spec.name.clone(),
            args: args.clone(),
        });
        let mut calling = Calling {
            shared: self,
            flags,
            turn,
            call,
            tool: spec.name.clone(),
            started: Instant::now(),
            acting: AtomicBool::new(false),
            done: false,
        };
        let mut outcome = match early {
            Some(out) => out,
            None if stopping => {
                self.guard.note_stop();
                // Its own task, so Esc or the turn's time limit cannot cut the stop in half: the
                // task runs to its end even when nobody waits for it any more.
                let tool = Arc::clone(tool);
                match tokio::spawn(async move { tool.call(args).await }).await {
                    Ok(out) => out,
                    Err(e) => ToolOutcome::failed(format!("the stop did not finish: {e}")),
                }
            }
            None => match self.decide(&spec, &args, caller, rule, tool.always_asks(&args)) {
                Decision::Deny(r) => ToolOutcome::refused(r.message),
                Decision::NeedApproval { reason } => {
                    // What the call does, and why the profile asks when it does.
                    let reason = match (assessment.map(|a| a.reason), asked_by_rule) {
                        (Some(what), Some(why)) => format!("{what}; the profile asks: {why}"),
                        (Some(what), None) => what,
                        (None, _) => reason,
                    };
                    self.approved_run(tool, &spec, args, reason, (caller, &calling))
                        .await
                }
                Decision::Allow => {
                    let running = (spec.lane(), &calling);
                    self.run(tool, args, &spec.resources, running).await
                }
            },
        };
        let image = self.show(&mut outcome, caller, flags).await;
        self.took_effect(&spec, &outcome, flags);
        calling.done = true;
        let data = self.for_model(&spec.name, &outcome, caller, flags);
        self.emit(Event::ToolFinished {
            turn,
            call,
            tool: spec.name.clone(),
            status: outcome.status,
            message: crate::tools::clip(&outcome.message, 2000),
            data: Arc::new(data.clone()),
            ms: millis(calling.started.elapsed()),
        });
        ToolReply { data, image }
    }

    /// Has the model see what a tool saw: the image itself where it sees images in results, and
    /// else in the words of a vision model, asked about it.
    async fn show(
        &self,
        outcome: &mut ToolOutcome,
        caller: Caller,
        flags: &TurnFlags,
    ) -> Option<ImageInput> {
        let sight = outcome
            .sight
            .take()
            .filter(|_| caller == Caller::Model && outcome.status.ok())?;
        if flags.sees.load(Ordering::SeqCst) {
            outcome.data["frame"] = json!("in this result: look at it yourself");
            return Some(sight.image);
        }
        let ask = sight.ask?;
        let seen = match &self.config.eyes {
            Some(eyes) => eyes.see(&ask, sight.image).await,
            None => Err("no vision model is set up to look at images".to_owned()),
        };
        match seen {
            Ok((answer, model)) => {
                outcome.data["answer"] = json!(crate::tools::from_world(&answer));
                outcome.data["seen_by"] = json!(model);
            }
            Err(why) => outcome.data["not_seen"] = json!(why),
        }
        None
    }

    /// Notes what a call did for the turn, and shows its images.
    fn took_effect(&self, spec: &ToolSpec, outcome: &ToolOutcome, flags: &TurnFlags) {
        // An edit is not repeated by the next model either, nor a call that ran and failed: a
        // goal that drove and then timed out has moved the robot.
        if spec.lane() != Lane::Observe && outcome.status != Status::Refused {
            flags.acted.store(true, Ordering::SeqCst);
            lock(&flags.done).push(format!(
                "{} {}: {}",
                spec.name,
                outcome.status,
                crate::tools::clip(&outcome.message, 200)
            ));
        }
        // Something now runs that will report back, such as a mission: the rest is the answer.
        if outcome.status == Status::Accepted {
            flags.started.store(true, Ordering::SeqCst);
        }
        for image in &outcome.images {
            self.emit(image.into());
        }
    }

    /// What the model reads of an outcome: what the operator said meanwhile, whether the turn is
    /// stuck and that it must answer now go in fields of their own, past the cut of the message,
    /// so they always reach it.
    fn for_model(
        &self,
        tool: &str,
        outcome: &ToolOutcome,
        caller: Caller,
        flags: &TurnFlags,
    ) -> Value {
        let mut out = outcome.for_model(self.config.result_chars);
        if caller == Caller::Model {
            let said = std::mem::take(&mut *lock(&self.steer));
            if !said.is_empty() {
                out["operator"] = json!(format!(
                    "said while you worked: \"{}\"; take it into account now",
                    said.join(" ")
                ));
                lock(&self.steer_heard).extend(said);
            }
        }
        if let Some(n) = self.stuck(tool, outcome) {
            out["stuck"] = json!(format!(
                "came back the same {n} times in a row: do not try it again; tell the operator \
                 what is stuck"
            ));
        }
        // Told nothing, a small model writes its next tool call as text.
        if flags.started.load(Ordering::SeqCst) {
            out["next"] = json!(STARTED);
        } else if flags.last_calls.load(Ordering::SeqCst) {
            out["next"] = json!(OUT_OF_STEPS);
        }
        out
    }

    /// How often this turn's failures have come back the same in a row, once that is stuck.
    fn stuck(&self, tool: &str, outcome: &ToolOutcome) -> Option<u32> {
        let mut last = lock(&self.repeated);
        if outcome.status.ok() {
            *last = (String::new(), 0);
            return None;
        }
        let said = format!("{tool}: {}", outcome.message);
        if last.0 == said {
            last.1 += 1;
        } else {
            *last = (said, 1);
        }
        (last.1 >= STUCK_AFTER).then_some(last.1)
    }
}
