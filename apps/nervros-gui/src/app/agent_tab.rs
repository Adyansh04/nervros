//! The Agent tab: earlier sessions, the operator's notes and goals, the fixes proposed after a
//! step failed again, and the models with their quotas.

use std::path::Path;
use std::time::{Duration, Instant, SystemTime};

use nervros_core::providers::Role;
use nervros_core::providers::router::Need;
use nervros_core::session::Command;
use rerun::external::egui;

use nervros_core::memory::worth::Kind as Kept;
use nervros_core::mission::goals::State as GoalState;
use nervros_core::mission::inbox::{Proposal, State};
use nervros_core::mission::ledger::Track;
use nervros_core::mission::rules::Rule;
use nervros_core::session::Event;
use nervros_core::tools::Status;

use super::Gui;
use super::bars::quota;
use crate::chat::in_words;
use crate::kit::{self, Boxed, Group, Head, Lead, Row, Tile, Tone};
use crate::toasts::Kind;
use crate::{icons, theme};

/// How often the accepted fixes' records are read again.
const FIX_RECORDS_FRESH: Duration = Duration::from_secs(5);

/// Why a conversation an earlier NervROS saved is listed without a way to carry it on.
const OLD_VERSION: &str =
    "Saved by an earlier version of NervROS: it can be saved as a test, not resumed";

/// A fix whose call was sent as the operator's, waiting for it to finish.
struct Accepting {
    id: u32,
    tool: String,
    /// Its step's record when Accept was clicked.
    before: Option<Track>,
    /// The operator's call it was sent as, once it started.
    call: Option<u64>,
}

/// The proposed fixes as the window keeps them.
#[derive(Default)]
pub(super) struct Fixes {
    /// The one being accepted: accepted once its call succeeds.
    accepting: Option<Accepting>,
    /// When the records since were read.
    read: Option<Instant>,
    /// Each accepted fix's step record since, by the fix's number.
    since: std::collections::BTreeMap<u32, Option<Track>>,
}

impl Gui {
    /// Settles the fix being accepted once its call ends: accepted when it succeeded, still open
    /// when the operator turned the call down or it failed.
    pub(super) fn settle_fix(&mut self, e: &Event) {
        // The operator's calls run as turn 0: the model's own call of the same tool is another.
        if let Event::ToolStarted {
            turn: 0,
            call,
            tool,
            ..
        } = e
            && let Some(asked) = self.fixes.accepting.as_mut()
            && asked.tool == *tool
            && asked.call.is_none()
        {
            asked.call = Some(*call);
            return;
        }
        let Event::ToolFinished {
            turn: 0,
            call,
            tool,
            status,
            message,
            ..
        } = e
        else {
            return;
        };
        let Some(asked) = self
            .fixes
            .accepting
            .take_if(|a| a.tool == *tool && a.call == Some(*call))
        else {
            return;
        };
        let Some(inbox) = self.agent.inbox.clone() else {
            return;
        };
        // The call's own words are for the model; the operator reads what became of the fix.
        if *status == Status::Refused {
            self.toasts.add(
                Kind::Info,
                format!("Fix {} was turned down, so it stays open", asked.id),
            );
            return;
        }
        if *status != Status::Succeeded {
            self.toasts.add(
                Kind::Failure,
                format!("Fix {} did not run, so it stays open: {message}", asked.id),
            );
            return;
        }
        match inbox.accept(asked.id, asked.before) {
            Ok(_) => {
                self.fixes.read = None;
                self.toasts
                    .add(Kind::Success, format!("Fix {} accepted", asked.id));
            }
            Err(e) => self.chat.items.push(crate::chat::Item::error(e)),
        }
    }

    /// Saves a session as an eval case, and says where.
    fn save_as_case(&mut self, log: &Path) {
        match crate::sessions::save_as_case(log) {
            Ok(saved) => self.toasts.add(
                Kind::Success,
                format!(
                    "Saved as test case {} in {}{}",
                    saved.id,
                    saved.suite.display(),
                    if saved.corrected {
                        ". It forbids what you turned down."
                    } else {
                        ""
                    }
                ),
            ),
            Err(e) => self.toasts.add(Kind::Failure, format!("Not saved: {e}")),
        }
    }

    /// Earlier sessions to carry on or keep as tests, then what the agent keeps (memory, rules,
    /// goals, proposed fixes), then the models and quotas.
    pub(super) fn agent_tab(&mut self, ui: &mut egui::Ui) {
        // What waits for the operator, then what they told it, then how it works.
        self.inbox_list(ui);
        self.rules_list(ui);
        self.memory_list(ui);
        self.goals_list(ui);
        self.sessions_list(ui);
        self.models_list(ui);
    }

    fn sessions_list(&mut self, ui: &mut egui::Ui) {
        let fresh = self
            .sessions
            .as_ref()
            .is_some_and(|(at, _)| at.elapsed() < Duration::from_secs(5));
        if !fresh {
            let logs = self
                .log_path
                .parent()
                .map(Path::to_path_buf)
                .unwrap_or_default();
            self.sessions = Some((Instant::now(), self.listing.list(&logs, &self.log_path)));
        }
        let listed = self
            .sessions
            .as_ref()
            .map_or(&[][..], |(_, l)| l.as_slice());
        let mut pressed = None;
        let about = "Keep this conversation as an eval case. It expects what happened, or, when \
                     you turned a plan down, what followed instead. Run it with nervros-cli eval";
        let keep = Group::new(&icons::EVENTS, Tone::Accent, "Sessions")
            .count(listed.len())
            .action("Save this one as a test", about, false)
            .show(ui, |ui| {
                if listed.is_empty() {
                    kit::empty(ui, "No earlier session saved its conversation yet.");
                    return;
                }
                let tiles: Vec<Tile<'_>> = listed
                    .iter()
                    .map(|s| Tile {
                        name: &s.first,
                        colour: Some(
                            if s.resumable {
                                Tone::Accent
                            } else {
                                Tone::Plain
                            }
                            .colour(),
                        ),
                        about: if s.resumable {
                            format!("{}, {} messages", s.when, s.messages)
                        } else {
                            s.when.clone()
                        },
                        facts: vec![
                            ("First said", s.first.clone()),
                            if s.resumable {
                                ("Messages", s.messages.to_string())
                            } else {
                                ("Note", OLD_VERSION.to_owned())
                            },
                        ],
                        actions: if s.resumable {
                            vec![
                                ("Resume", "Carry on this conversation"),
                                (
                                    "Save as test",
                                    "Keep it as an eval case, expecting what happened",
                                ),
                            ]
                        } else {
                            vec![("Save as test", OLD_VERSION)]
                        },
                        ..Tile::default()
                    })
                    .collect();
                pressed = kit::tiles(ui, "sessions", &tiles).map(|(n, button)| {
                    (listed[n].path.clone(), listed[n].resumable && button == 0)
                });
            });
        if keep {
            let log = self.log_path.clone();
            self.save_as_case(&log);
        }
        match pressed {
            Some((path, true)) => match nervros_core::llm::History::load(&path) {
                Ok(history) => self.agent.session.send(Command::Restore(history)),
                Err(e) => self
                    .chat
                    .items
                    .push(crate::chat::Item::error(format!("{}: {e}", path.display()))),
            },
            Some((path, false)) => self.save_as_case(&crate::sessions::log_of(&path)),
            None => {}
        }
    }

    /// The goals and where each stands, each with a way to drop it.
    pub(super) fn goals_list(&mut self, ui: &mut egui::Ui) {
        let Some(goals) = self.agent.missions.as_ref().and_then(|m| m.goals()) else {
            return;
        };
        let mut all = goals.all();
        if all.is_empty() {
            return;
        }
        all.reverse();
        let mut drop = None;
        let group = Group::new(&icons::STAR, Tone::Good, "Goals").count(all.len());
        group.show(ui, |ui| {
            let tiles: Vec<Tile<'_>> = all
                .iter()
                .map(|g| {
                    let met = g.state == GoalState::Met;
                    Tile {
                        name: &g.text,
                        colour: Some(if met { Tone::Good } else { Tone::Info }.colour()),
                        kind: if met { "met" } else { "open" },
                        about: g.status(),
                        facts: vec![("Goal", g.text.clone()), ("Stands", g.status())],
                        actions: vec![("Drop", "Stop keeping to it")],
                        ..Tile::default()
                    }
                })
                .collect();
            drop = kit::tiles(ui, "goals", &tiles).map(|(n, _)| all[n].id);
        });
        // As the operator's call, so the guard and the log see it as any other.
        if let Some(id) = drop {
            self.send(Command::Run {
                tool: "goal".to_owned(),
                args: serde_json::json!({"action": "drop", "id": id}),
            });
        }
    }

    /// The proposed fixes: an open one to accept, which runs its call as the operator's, or to
    /// dismiss; an accepted one with its step's record before and since.
    fn inbox_list(&mut self, ui: &mut egui::Ui) {
        let Some(inbox) = self.agent.inbox.clone() else {
            return;
        };
        let proposals = inbox.all();
        // A dismissed one only keeps its step from getting another: nothing to read or do.
        let shown: Vec<&Proposal> = proposals
            .iter()
            .rev()
            .filter(|p| p.state != State::Dismissed)
            .collect();
        if shown.is_empty() {
            return;
        }
        let ledger = self
            .agent
            .missions
            .as_ref()
            .and_then(|m| m.ledger())
            .cloned();
        self.refresh_fix_records(&proposals, ledger.as_deref());
        let waiting = self.fixes.accepting.as_ref().map(|a| a.id);
        let (mut accept, mut dismiss) = (None, None);
        let group = Group::new(&icons::EDITOR, Tone::Info, "Proposed fixes").count(shown.len());
        group.show(ui, |ui| {
            for p in shown {
                let title = p.summary();
                let (tone, word) = match p.state {
                    State::Accepted => (Tone::Good, "accepted"),
                    _ if waiting == Some(p.id) => (Tone::Info, "running"),
                    _ => (Tone::Warn, "open"),
                };
                // The fix in full, then why, then the buttons: read before Accept runs it.
                Boxed::new(("fix", p.id), tone, &icons::EDITOR, &title)
                    .head(|h| h.chip(word, tone))
                    .show(ui, |b| {
                        b.body(|ui| {
                            let mut facts = vec![
                                (
                                    "Failed",
                                    format!("{} on {}: {}", p.skill, p.target, p.failure),
                                ),
                                ("Why this", p.why.clone()),
                                ("Runs", format!("{}, {}", p.tool, in_words(&p.args))),
                            ];
                            if p.state == State::Accepted {
                                let since = self.fixes.since.get(&p.id).and_then(Option::as_ref);
                                facts.push(("Before", Track::said(p.before.as_ref())));
                                facts.push(("Since", Track::said(since)));
                            }
                            kit::facts(ui, &facts);
                        });
                        if p.state != State::Open || waiting.is_some() {
                            return;
                        }
                        b.foot(|ui| {
                            ui.horizontal(|ui| {
                                if ui
                                    .add(kit::primary("Accept"))
                                    .on_hover_text("Runs it as your own call")
                                    .clicked()
                                {
                                    accept = Some(p.id);
                                }
                                if ui
                                    .add(kit::quiet("Dismiss"))
                                    .on_hover_text("No fix like it is proposed for this step again")
                                    .clicked()
                                {
                                    dismiss = Some(p.id);
                                }
                            });
                        });
                    });
            }
        });
        if let Some(id) = accept {
            self.accept_fix(&inbox, id, ledger.as_deref());
        }
        if let Some(id) = dismiss
            && let Err(e) = inbox.dismiss(id)
        {
            self.chat.items.push(crate::chat::Item::error(e));
        }
    }

    /// Runs fix `id`'s call as the operator's own; it is accepted once that succeeds.
    fn accept_fix(
        &mut self,
        inbox: &nervros_core::mission::inbox::Inbox,
        id: u32,
        ledger: Option<&nervros_core::mission::ledger::Ledger>,
    ) {
        // Checked again: the file is read as trusted, and a hand edit could change the call.
        match inbox.check(id) {
            Ok(p) => {
                let before = ledger.and_then(|l| l.track(&p.skill, &p.target).ok().flatten());
                self.fixes.accepting = Some(Accepting {
                    id,
                    tool: p.tool.clone(),
                    before,
                    call: None,
                });
                self.agent.session.send(Command::Run {
                    tool: p.tool,
                    args: p.args,
                });
            }
            Err(e) => self.chat.items.push(crate::chat::Item::error(e)),
        }
    }

    /// Reads the accepted fixes' records since again, off the hot path at most every few seconds.
    fn refresh_fix_records(
        &mut self,
        proposals: &[Proposal],
        ledger: Option<&nervros_core::mission::ledger::Ledger>,
    ) {
        if self
            .fixes
            .read
            .is_some_and(|at| at.elapsed() < FIX_RECORDS_FRESH)
        {
            return;
        }
        self.fixes.read = Some(Instant::now());
        let Some(ledger) = ledger else {
            return;
        };
        self.fixes.since = proposals
            .iter()
            .filter_map(|p| {
                #[expect(clippy::cast_precision_loss, reason = "seconds since 1970")]
                let at = p.accepted_at? as f64;
                Some((
                    p.id,
                    ledger.track_since(&p.skill, &p.target, at).ok().flatten(),
                ))
            })
            .collect();
    }

    /// What the operator asked the agent to remember, each with a way to forget it.
    fn memory_list(&mut self, ui: &mut egui::Ui) {
        let notes = self.agent.memory.kept.notebook.current();
        let trials = &self.agent.memory.kept.trials;
        let now_s = nervros_core::now_s();
        let mut forget = None;
        let group = Group::new(&icons::LIBRARY, Tone::Kept, "Memory").count(notes.len());
        group.show(ui, |ui| {
            if notes.is_empty() {
                kit::empty(
                    ui,
                    "Nothing yet: say \"remember that\" and the rest in the chat.",
                );
                return;
            }
            let said: Vec<String> = notes.iter().map(|n| n.said(now_s)).collect();
            let tiles: Vec<Tile<'_>> = notes
                .iter()
                .zip(&said)
                .map(|(n, said)| {
                    let tried = crate::worth::of(trials, Kept::Note, &n.id.to_string(), n.at);
                    let mut facts = vec![("Note", said.clone())];
                    let tone = tried.as_ref().map_or(Tone::Kept, |w| w.tone);
                    let kind = tried.as_ref().map_or("", |w| w.word);
                    facts.extend(tried.map(|w| ("Tried", w.said)));
                    Tile {
                        name: said,
                        colour: Some(tone.colour()),
                        kind,
                        facts,
                        actions: vec![("Forget", "The agent no longer reads it")],
                        ..Tile::default()
                    }
                })
                .collect();
            forget = kit::tiles(ui, "memory", &tiles).map(|(n, _)| notes[n].id);
        });
        if let Some(id) = forget {
            self.send(Command::Run {
                tool: "memory".to_owned(),
                args: serde_json::json!({"action": "forget", "id": id}),
            });
        }
    }

    /// The rules every mission keeps to, when the robot has missions they could hold for.
    fn rules_list(&mut self, ui: &mut egui::Ui) {
        if self.agent.missions.is_none() {
            return;
        }
        let rules = self.agent.memory.kept.rules.all();
        if let Some(id) = rules_view(ui, &rules) {
            self.send(Command::Run {
                tool: "rule".to_owned(),
                args: serde_json::json!({"action": "remove", "id": id}),
            });
        }
    }

    /// Each job's model, one row a job: the one it uses first and its quota; under it the ones it
    /// falls back on.
    fn models_list(&self, ui: &mut egui::Ui) {
        let router = self.agent.llm.router();
        let now = SystemTime::now();
        let group = Group::new(&icons::AGENT, Tone::Mind, "Models").count(Role::ALL.len());
        group.show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 5.0;
            for role in Role::ALL {
                let name = role_title(role);
                let (take, skipped) = router.candidates(role, Need::default(), now);
                let first = take.first();
                let (tone, id) = match (first, skipped.first()) {
                    (Some(m), _) => (Tone::Good, m.id.as_str()),
                    (None, Some((id, _))) => (Tone::Warn, id.as_str()),
                    (None, None) => (Tone::Plain, "off"),
                };
                let about = kit::job(&[(id, theme::mono(12.0), theme::dim())]);
                let head = Head::new(Lead::Swatch(tone.colour()), name)
                    .size(13.0)
                    .one_row()
                    .about_job(about, 1)
                    .right(first.map_or_else(String::new, |m| quota(router, m, now)));
                kit::fold(ui, ("role", name), head, Row::Own(None), false, |ui| {
                    let mut facts: Vec<(String, String)> = take
                        .iter()
                        .enumerate()
                        .map(|(n, m)| {
                            let order = if n == 0 { "Uses" } else { "Then" };
                            (
                                order.to_owned(),
                                format!("{}, {}", m.id, quota(router, m, now)),
                            )
                        })
                        .collect();
                    let skips = skipped.iter();
                    facts.extend(
                        skips.map(|(id, why)| ("Skipped".to_owned(), format!("{id}: {why:?}"))),
                    );
                    if facts.is_empty() {
                        kit::empty(ui, "Off: models.toml lists no model for it.");
                    }
                    kit::facts(ui, &facts);
                });
            }
        });
    }
}

/// A role as the Models list names it.
fn role_title(role: Role) -> &'static str {
    match role {
        Role::Routine => "Routine",
        Role::Plan => "Plan advice",
        Role::VisionCheck => "Vision check",
        Role::Summarise => "Summarise",
        Role::Segment => "Segment",
        Role::PlanCheck => "Plan check",
        Role::Witness => "Witness",
        Role::Moment => "Moment",
        Role::Watch => "Watch",
        Role::SceneCheck => "Scene check",
        Role::Review => "Review",
        Role::ReviewConfirm => "Review confirm",
    }
}

/// The operator's rules in their words, each over what is checked of it; the number of the one
/// whose Remove was clicked.
fn rules_view(ui: &mut egui::Ui, rules: &[Rule]) -> Option<u32> {
    let mut remove = None;
    let group = Group::new(&icons::APPROVALS, Tone::Warn, "Rules").count(rules.len());
    group.show(ui, |ui| {
        if rules.is_empty() {
            let text = "None yet: say \"always\" or \"never\" and what, in the chat.";
            kit::empty(ui, text);
            return;
        }
        let tiles: Vec<Tile<'_>> = rules
            .iter()
            .map(|rule| Tile {
                name: &rule.said,
                colour: Some(Tone::Warn.colour()),
                about: format!("checked: {}", rule.checked()),
                facts: vec![("You said", rule.said.clone()), ("Checked", rule.checked())],
                actions: vec![("Remove", "Plans need not keep to it any more")],
                ..Tile::default()
            })
            .collect();
        remove = kit::tiles(ui, "rules", &tiles).map(|(n, _)| rules[n].id);
    });
    remove
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snapshot_rules() {
        let rules: Vec<Rule> = [
            (
                "Never pick anything up at night",
                r#"{"form": "not_at", "what": {"does": "pick"}, "hours": {"from": 1320, "to": 360}}"#,
            ),
            (
                "Take mugs with the left hand from now on",
                r#"{"form": "with", "what": {"does": "pick", "thing": "mug"}, "arg": "arm", "value": "left"}"#,
            ),
            (
                "Always look at the stove before you leave the kitchen for the office",
                r#"{"form": "before", "first": {"does": "look", "thing": "stove"}, "then": {"does": "go", "place": "office"}}"#,
            ),
        ]
        .into_iter()
        .zip(1..)
        .map(|((said, form), id)| Rule {
            id,
            said: said.to_owned(),
            form: serde_json::from_str(form).unwrap(),
            at: 0.0,
        })
        .collect();
        let mut harness = crate::testkit::harness(egui::vec2(360.0, 200.0), move |ui| {
            theme::apply(ui);
            egui::Frame::new()
                .fill(theme::pan())
                .inner_margin(egui::Margin::same(14))
                .show(ui, |ui| {
                    let _ = rules_view(ui, &rules);
                });
        });
        harness.run();
        harness.fit_contents();
        let options = egui_kittest::SnapshotOptions::new();
        crate::testkit::compare(&mut harness, "rules", &options);
    }

    #[test]
    fn every_role_has_its_own_title_in_the_models_list() {
        let titles: std::collections::BTreeSet<_> = Role::ALL.map(role_title).into();
        assert_eq!(titles.len(), Role::ALL.len());
    }
}
