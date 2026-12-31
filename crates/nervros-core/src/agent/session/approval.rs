//! Approvals: asking the operator, their answers, and the requests a session leaves waiting.

use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::Instant;

use serde::{Deserialize, Serialize};
use serde_json::Value;
use tokio::sync::oneshot;

use super::calls::Approved;
use super::event::{Event, NotApproved};
use super::{Shared, millis};
use crate::guard::RuleAction;
use crate::lock;
use crate::tools::{Lane, Risk, Tool, ToolOutcome};

/// A request the operator had not answered when its session ended.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Unanswered {
    /// The tool.
    pub tool: String,
    /// Its arguments, as they would be sent anew.
    pub args: Value,
    /// Why it asked.
    pub reason: String,
}

/// The requests an earlier session left unanswered in `file`; the file goes, so each is offered
/// once.
#[must_use]
pub fn take_unanswered(file: &std::path::Path) -> Vec<Unanswered> {
    // Read before it goes: an unreadable file is moved aside, not lost.
    let left: Vec<Unanswered> = crate::persist::read_or_default(file);
    if let Err(e) = std::fs::remove_file(file)
        && e.kind() != std::io::ErrorKind::NotFound
    {
        tracing::warn!(error = %e, "the unanswered requests stay");
    }
    left
}

/// The operator's answer to an approval.
#[derive(Debug)]
pub(super) enum Answer {
    Approve,
    /// Approve, and stop asking about this tool for the session.
    AllowForSession,
    Deny,
    /// Turned down by disarming.
    Disarm,
    /// Check these arguments instead, and wait again.
    Edit(Value),
    /// Not this, but what these words say.
    Change(String),
}

/// What a message typed while an approval waits says to it: a plain yes or no, or what to change.
pub(super) fn typed(text: &str) -> Answer {
    const YES: [&str; 14] = [
        "yes",
        "y",
        "ok",
        "okay",
        "sure",
        "go",
        "approve",
        "approved",
        "yep",
        "yeah",
        "go ahead",
        "do it",
        "yes please",
        "yes go ahead",
    ];
    const NO: [&str; 7] = ["no", "n", "nope", "deny", "dont", "do not", "no thanks"];
    let plain: String = text
        .to_lowercase()
        .chars()
        .filter(|c| c.is_alphanumeric() || c.is_whitespace())
        .collect();
    let plain = plain.split_whitespace().collect::<Vec<_>>().join(" ");
    if YES.contains(&plain.as_str()) {
        Answer::Approve
    } else if NO.contains(&plain.as_str()) {
        Answer::Deny
    } else {
        Answer::Change(text.trim().to_owned())
    }
}

/// Whether a message is a plain yes: "ok", "go ahead".
pub(in crate::agent) fn is_yes(text: &str) -> bool {
    matches!(typed(text), Answer::Approve)
}

/// How an approval ended, for its trace span.
fn outcome_word(outcome: Result<(), NotApproved>) -> &'static str {
    match outcome {
        Ok(()) => "approved",
        Err(NotApproved::Denied) => "denied",
        Err(NotApproved::Disarmed) => "disarmed",
        Err(NotApproved::Unanswered) => "unanswered",
        Err(NotApproved::Changed) => "changed",
    }
}

/// Denials in a row after which the model is told to stop asking and ask the operator instead.
pub(super) const DENIAL_BREAK: u32 = 3;

/// An approval waiting on the operator.
pub(super) struct Asked {
    answer: oneshot::Sender<Answer>,
    /// It would act on the robot, so disarming turns it down.
    acts: bool,
}

/// Closes an approval however its wait ends: answered, or dropped by a stop or the end of the
/// session, so the window never keeps a card nobody can answer.
struct Asking<'a> {
    shared: &'a Shared,
    id: u64,
    /// Why it may not run; `None` once approved.
    not_approved: Option<NotApproved>,
}

/// What "Allow for session" covers: the tool, and its action where it has several, since one
/// tool's actions differ in what they risk (clearing a costmap, and switching Nav2 off).
pub(super) fn allowance(name: &str, args: &Value) -> String {
    match args.get("action").and_then(Value::as_str) {
        Some(action) => format!("{name}:{action}"),
        None => name.to_owned(),
    }
}

impl Drop for Asking<'_> {
    fn drop(&mut self) {
        lock(&self.shared.approvals).remove(&self.id);
        self.shared.emit(Event::ApprovalResolved {
            id: self.id,
            approved: self.not_approved.is_none(),
            not_approved: self.not_approved,
        });
    }
}

impl Shared {
    /// Asks the operator, who may approve, deny or edit; an edit that passes its checks replaces
    /// what is asked and the wait starts again. `None` when denied or expired.
    #[tracing::instrument(
        name = "nervros.approval",
        skip_all,
        fields(nervros.tool = name, nervros.outcome = tracing::field::Empty)
    )]
    pub(super) async fn ask_approval(
        &self,
        tool: &Arc<dyn Tool>,
        name: &str,
        reason: String,
        risk: Risk,
        mut approved: Approved,
    ) -> Result<Approved, NotApproved> {
        let always_asks = tool.always_asks(&approved.args);
        let can_allow = !matches!(risk, Risk::Motion | Risk::Manipulation) && !always_asks;
        let acts = risk.lane() == Lane::Act;
        let id = self.next_approval.fetch_add(1, Ordering::Relaxed) + 1;
        let mut asking = Asking {
            shared: self,
            id,
            not_approved: Some(NotApproved::Denied),
        };
        let mut rx = self.listen(id, acts);
        self.keep_waiting(id, tool, name, &reason, &approved.args);
        self.emit(Event::ApprovalRequested {
            id,
            tool: name.to_owned(),
            args: approved.args.clone(),
            reason: reason.clone(),
            can_allow,
            always_asks,
        });
        let asked = Instant::now();
        let mut early = None;
        let outcome = loop {
            let answer = match early.take() {
                Some(answer) => Ok(Ok(answer)),
                None => tokio::time::timeout(self.config.approval_ttl, &mut rx).await,
            };
            match answer {
                Ok(Ok(Answer::Approve)) => break Ok(()),
                // Not allowed for the session, so not this time either: it waits for a yes or a no.
                Ok(Ok(Answer::AllowForSession)) if !can_allow => {
                    self.emit(Event::Notice {
                        text: asked_every_time(name, acts),
                    });
                    rx = self.listen(id, acts);
                }
                Ok(Ok(Answer::AllowForSession)) => {
                    self.allow(allowance(name, &approved.args));
                    break Ok(());
                }
                Ok(Ok(Answer::Edit(edited))) => {
                    // Waiting again before the check, so a stop during it still lands.
                    rx = self.listen(id, acts);
                    let passed = match self.check_edit(tool, name, edited).await {
                        Some(Ok(a)) => {
                            if let Some(args) = a.args {
                                approved.args = args;
                            }
                            approved.resources = a.resources;
                            self.keep_waiting(id, tool, name, &reason, &approved.args);
                            self.emit(Event::ApprovalEdited {
                                id,
                                args: approved.args.clone(),
                                reason: a.reason,
                            });
                            true
                        }
                        Some(Err(out)) => {
                            self.emit(Event::EditRejected {
                                id,
                                message: out.message,
                            });
                            false
                        }
                        None => {
                            self.emit(Event::EditRejected {
                                id,
                                message: format!("{name} cannot be edited"),
                            });
                            false
                        }
                    };
                    // An approval sent during the check was for the plan before it, so it does
                    // not approve an edit nobody has seen; a denial or a newer edit stands.
                    match rx.try_recv() {
                        Ok(Answer::Approve | Answer::AllowForSession) if passed => {
                            rx = self.listen(id, acts);
                        }
                        Ok(answer) => early = Some(answer),
                        Err(_) => {}
                    }
                }
                Ok(Ok(Answer::Change(words))) => {
                    *lock(&self.changed) = words;
                    break Err(NotApproved::Changed);
                }
                Ok(Ok(Answer::Disarm)) => break Err(NotApproved::Disarmed),
                Err(_) => break Err(NotApproved::Unanswered),
                Ok(Ok(Answer::Deny) | Err(_)) => break Err(NotApproved::Denied),
            }
        };
        self.waited_ms
            .fetch_add(millis(asked.elapsed()), Ordering::Relaxed);
        self.done_waiting(id);
        tracing::Span::current().record("nervros.outcome", outcome_word(outcome));
        asking.not_approved = outcome.err();
        drop(asking);
        outcome.map(|()| approved)
    }

    /// The tool's check of an operator's edit, refused as well when the profile's rules forbid it:
    /// they hold for an edit as for the call it replaces.
    async fn check_edit(
        &self,
        tool: &Arc<dyn Tool>,
        name: &str,
        edited: Value,
    ) -> Option<Result<crate::tools::Assessment, ToolOutcome>> {
        let mut checked = tool.assess_operator(edited).await;
        if let Some(Ok(a)) = &checked
            && let Some(why) = self.denied_edit(tool, name, a.args.as_ref())
        {
            checked = Some(Err(ToolOutcome::refused(why)));
        }
        checked
    }

    /// Why the profile's rules refuse an edit, whose arguments are `edited` as the tool settled
    /// them: a plan edited to pick up what a `deny` rule forbids is refused like the plan itself.
    fn denied_edit(
        &self,
        tool: &Arc<dyn Tool>,
        name: &str,
        edited: Option<&Value>,
    ) -> Option<String> {
        let edited = edited?;
        let deny = |args: &Value| {
            self.guard
                .rule(name, args)
                .filter(|r| r.then == RuleAction::Deny)
                .map(|r| r.reason.clone())
        };
        deny(edited).or_else(|| tool.rule_view(edited).and_then(|view| deny(&view)))
    }

    /// Keeps approval `id` where the next session finds it if this one ends first.
    fn keep_waiting(&self, id: u64, tool: &Arc<dyn Tool>, name: &str, reason: &str, args: &Value) {
        if self.config.pending_file.is_none() {
            return;
        }
        if let Some(args) = tool.ask_again(args) {
            let entry = Unanswered {
                tool: name.to_owned(),
                args,
                reason: reason.to_owned(),
            };
            lock(&self.waiting).insert(id, entry);
            self.write_waiting();
        }
    }

    fn done_waiting(&self, id: u64) {
        if lock(&self.waiting).remove(&id).is_some() {
            self.write_waiting();
        }
    }

    pub(super) fn write_waiting(&self) {
        let Some(file) = &self.config.pending_file else {
            return;
        };
        let waiting = lock(&self.waiting);
        let written = if waiting.is_empty() {
            match std::fs::remove_file(file) {
                Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(e),
                _ => Ok(()),
            }
        } else {
            serde_json::to_vec(&waiting.values().collect::<Vec<_>>())
                .map_err(std::io::Error::other)
                .and_then(|json| crate::persist::write_atomic(file, &json))
        };
        if let Err(e) = written {
            tracing::warn!(error = %e, "the requests waiting on the operator were not kept");
        }
    }

    /// A fresh channel for the next answer to approval `id`.
    fn listen(&self, id: u64, acts: bool) -> oneshot::Receiver<Answer> {
        let (answer, rx) = oneshot::channel();
        lock(&self.approvals).insert(id, Asked { answer, acts });
        rx
    }

    pub(super) fn answer(&self, id: u64, answer: Answer) {
        if let Some(asked) = lock(&self.approvals).remove(&id) {
            let _ = asked.answer.send(answer);
        }
    }

    /// Lets `scope`, an [`allowance`], run without asking for the rest of the session.
    fn allow(&self, scope: String) {
        self.emit(Event::Notice {
            text: format!(
                "`{scope}` runs without asking for the rest of this session, except what moves the \
                 robot"
            ),
        });
        lock(&self.allowed).insert(scope);
    }

    /// The request asked last, if one waits.
    pub(super) fn newest_request(&self) -> Option<u64> {
        lock(&self.approvals).keys().max().copied()
    }

    /// Turns down every request that would act on the robot, as disarming does.
    pub(super) fn deny_acts(&self) {
        let acting: Vec<u64> = lock(&self.approvals)
            .iter()
            .filter(|(_, a)| a.acts)
            .map(|(id, _)| *id)
            .collect();
        for id in acting {
            self.answer(id, Answer::Disarm);
        }
    }
}

/// Why "allow for the session" does not answer a request: it is asked every time.
fn asked_every_time(name: &str, acts: bool) -> String {
    if acts {
        format!("`{name}` moves the robot, so it is asked every time: approve or deny it")
    } else {
        format!(
            "`{name}` widens where the robot may go, so it is asked every time: approve or deny it"
        )
    }
}
