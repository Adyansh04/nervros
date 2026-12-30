//! The Agent tab: earlier sessions, the operator's notes and goals, the fixes proposed after a
//! step failed again, and the models with their quotas.

use std::path::Path;
use std::time::{Duration, Instant, SystemTime};

use nervros_core::providers::Role;
use nervros_core::providers::router::Need;
use nervros_core::session::Command;
use rerun::external::egui;
use rerun::external::egui::{Align, Layout, RichText};
use rerun::external::re_ui::{ReButton, UiExt as _};

use nervros_core::mission::goals::State as GoalState;
use nervros_core::mission::inbox::{Proposal, State};
use nervros_core::mission::ledger::Track;
use nervros_core::mission::rules::Rule;
use nervros_core::session::Event;
use nervros_core::tools::Status;

use super::Gui;
use super::bars::quota;
use crate::theme;
use crate::toasts::Kind;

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
        ui.horizontal(|ui| {
            theme::section(ui, "Sessions");
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if ui
                    .add(ReButton::new("Save this one as a test").small().secondary())
                    .on_hover_text(
                        "Keep this conversation as an eval case. It expects what happened, or, \
                         when you turned a plan down, what followed instead. Run it with \
                         nervros-cli eval",
                    )
                    .clicked()
                {
                    let log = self.log_path.clone();
                    self.save_as_case(&log);
                }
            });
        });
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
        let (mut resume, mut keep) = (None, None);
        let listed = self
            .sessions
            .as_ref()
            .map_or(&[][..], |(_, l)| l.as_slice());
        if listed.is_empty() {
            ui.label(
                RichText::new("No earlier session saved its conversation yet.")
                    .small()
                    .color(theme::DIM),
            );
        }
        for s in listed {
            theme::row(
                ui,
                |ui| {
                    if ui
                        .add_enabled(s.resumable, ReButton::new("Resume").small().secondary())
                        .on_hover_text("Carry on this conversation")
                        .on_disabled_hover_text(OLD_VERSION)
                        .clicked()
                    {
                        resume = Some(s.path.clone());
                    }
                    if ui
                        .add(ReButton::new("Save as test").small().secondary())
                        .on_hover_text("Keep it as an eval case, expecting what happened")
                        .clicked()
                    {
                        keep = Some(crate::sessions::log_of(&s.path));
                    }
                },
                |ui| {
                    ui.label(RichText::new(&s.when).monospace().small());
                    let about = if s.resumable {
                        format!("{} ({} messages)", s.first, s.messages)
                    } else {
                        OLD_VERSION.to_owned()
                    };
                    ui.label(RichText::new(&s.first).size(13.0))
                        .on_hover_text(about);
                },
            );
        }
        if let Some(log) = keep {
            self.save_as_case(&log);
        }
        if let Some(path) = resume {
            match nervros_core::llm::History::load(&path) {
                Ok(history) => self.agent.session.send(Command::Restore(history)),
                Err(e) => self
                    .chat
                    .items
                    .push(crate::chat::Item::error(format!("{}: {e}", path.display()))),
            }
        }
        ui.add_space(12.0);
        self.memory_list(ui);
        self.rules_list(ui);
        self.goals_list(ui);
        self.inbox_list(ui);
        ui.add_space(12.0);
        self.models_list(ui);
    }

    /// The goals and where each stands, each with a way to drop it.
    fn goals_list(&mut self, ui: &mut egui::Ui) {
        let Some(goals) = self.agent.missions.as_ref().and_then(|m| m.goals()) else {
            return;
        };
        let all = goals.all();
        if all.is_empty() {
            return;
        }
        ui.add_space(16.0);
        theme::section(ui, "Goals");
        let mut drop = None;
        for g in all.iter().rev() {
            theme::row(
                ui,
                |ui| {
                    if ui.add(ReButton::new("Drop").small().secondary()).clicked() {
                        drop = Some(g.id);
                    }
                },
                |ui| {
                    ui.label(
                        RichText::new(g.id.to_string())
                            .monospace()
                            .color(theme::FAINT),
                    );
                    ui.label(RichText::new(&g.text).size(13.0))
                        .on_hover_text(&g.text);
                },
            );
            let colour = if g.state == GoalState::Met {
                theme::SUCCESS
            } else {
                theme::DIM
            };
            ui.label(RichText::new(g.status()).small().color(colour));
        }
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
        ui.add_space(16.0);
        theme::section(ui, "Proposed fixes");
        let ledger = self
            .agent
            .missions
            .as_ref()
            .and_then(|m| m.ledger())
            .cloned();
        self.refresh_fix_records(&proposals, ledger.as_deref());
        let waiting = self.fixes.accepting.as_ref().map(|a| a.id);
        let (mut accept, mut dismiss) = (None, None);
        for (n, p) in shown.into_iter().enumerate() {
            if n > 0 {
                ui.add_space(8.0);
            }
            // The fix in full, then why, then the buttons: read before Accept runs it.
            ui.horizontal_top(|ui| {
                ui.label(
                    RichText::new(p.id.to_string())
                        .monospace()
                        .color(theme::FAINT),
                );
                ui.add(egui::Label::new(RichText::new(p.summary()).size(13.0)).wrap())
                    .on_hover_text(format!("{} {}", p.tool, p.args));
            });
            ui.label(
                RichText::new(format!(
                    "{} on {} failed: {}. {}",
                    p.skill, p.target, p.failure, p.why
                ))
                .small()
                .color(theme::DIM),
            );
            match p.state {
                State::Open if waiting == Some(p.id) => {
                    ui.label(RichText::new("Running…").small().color(theme::DIM));
                }
                State::Open if waiting.is_none() => {
                    ui.horizontal(|ui| {
                        if ui
                            .add(ReButton::new("Accept").small().blue())
                            .on_hover_text(format!("Runs {} {} as your own call", p.tool, p.args))
                            .clicked()
                        {
                            accept = Some(p.id);
                        }
                        if ui
                            .add(ReButton::new("Dismiss").small().secondary())
                            .on_hover_text("No fix like it is proposed for this step again")
                            .clicked()
                        {
                            dismiss = Some(p.id);
                        }
                    });
                }
                State::Accepted => {
                    let since = self.fixes.since.get(&p.id).and_then(Option::as_ref);
                    ui.label(
                        RichText::new(format!(
                            "accepted; before {}, since {}",
                            Track::said(p.before.as_ref()),
                            Track::said(since)
                        ))
                        .small()
                        .color(theme::DIM),
                    );
                }
                State::Open | State::Dismissed => {}
            }
        }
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
        ui.add_space(16.0);
        theme::section(ui, "Memory");
        let notes = self.agent.memory.kept.notebook.current();
        if notes.is_empty() {
            ui.label(
                RichText::new("Nothing yet: say \"remember that…\" in the chat.")
                    .small()
                    .color(theme::DIM),
            );
        }
        let now_s = nervros_core::now_s();
        let mut forget = None;
        for n in &notes {
            theme::row(
                ui,
                |ui| {
                    if ui
                        .add(ReButton::new("Forget").small().secondary())
                        .clicked()
                    {
                        forget = Some(n.id);
                    }
                },
                |ui| {
                    ui.label(
                        RichText::new(n.id.to_string())
                            .monospace()
                            .color(theme::FAINT),
                    );
                    let said = n.said(now_s);
                    ui.label(RichText::new(&said).size(13.0))
                        .on_hover_text(said);
                },
            );
            let trials = &self.agent.memory.kept.trials;
            let kind = nervros_core::memory::worth::Kind::Note;
            crate::worth::line(ui, trials, kind, &n.id.to_string(), n.at);
        }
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

    /// Each job's model, one row a job: the one it uses first and its quota, the ones it falls
    /// back on in the hover.
    fn models_list(&self, ui: &mut egui::Ui) {
        ui.add_space(16.0);
        theme::section(ui, "Models");
        let router = self.agent.llm.router();
        let now = SystemTime::now();
        for role in Role::ALL {
            let name = role_title(role);
            let (take, skipped) = router.candidates(role, Need::default(), now);
            let chain: Vec<String> = take
                .iter()
                .map(|m| format!("{}  {}", m.id, quota(router, m, now)))
                .chain(
                    skipped
                        .iter()
                        .map(|(id, why)| format!("{id}  skipped: {why:?}")),
                )
                .collect();
            let first = take.first();
            theme::row(
                ui,
                |ui| {
                    if let Some(m) = first {
                        ui.label(
                            RichText::new(quota(router, m, now))
                                .small()
                                .color(theme::DIM),
                        );
                    }
                    if chain.len() > 1 {
                        ui.label(
                            RichText::new(format!("+{}", chain.len() - 1))
                                .small()
                                .color(theme::FAINT),
                        );
                    }
                },
                |ui| {
                    // A column of its own, so the models line up.
                    let (rect, _) =
                        ui.allocate_exact_size(egui::vec2(88.0, 18.0), egui::Sense::hover());
                    ui.painter().text(
                        rect.left_center(),
                        egui::Align2::LEFT_CENTER,
                        name,
                        egui::FontId::proportional(12.5),
                        theme::DIM,
                    );
                    let (dot, id) = match (first, skipped.first()) {
                        (Some(m), _) => (theme::SUCCESS, m.id.as_str()),
                        (None, Some((id, _))) => (theme::WARN, id.as_str()),
                        (None, None) => (theme::FAINT, "off"),
                    };
                    ui.bullet(dot);
                    let hover = if chain.is_empty() {
                        "Off: models.toml lists no model for it".to_owned()
                    } else {
                        format!("In order:\n{}", chain.join("\n"))
                    };
                    ui.label(RichText::new(id).monospace().size(12.0))
                        .on_hover_text(hover);
                },
            );
        }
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
    ui.add_space(16.0);
    theme::section(ui, "Rules");
    if rules.is_empty() {
        ui.label(
            RichText::new("None yet: say \"always…\" or \"never…\" in the chat.")
                .small()
                .color(theme::DIM),
        );
    }
    let mut remove = None;
    for rule in rules {
        theme::row(
            ui,
            |ui| {
                if ui
                    .add(ReButton::new("Remove").small().secondary())
                    .clicked()
                {
                    remove = Some(rule.id);
                }
            },
            |ui| {
                ui.label(
                    RichText::new(rule.id.to_string())
                        .monospace()
                        .color(theme::FAINT),
                );
                ui.label(RichText::new(&rule.said).size(13.0))
                    .on_hover_text(&rule.said);
            },
        );
        ui.label(
            RichText::new(format!("Checked: {}", rule.checked()))
                .small()
                .color(theme::DIM),
        );
        ui.add_space(4.0);
    }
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
        let mut harness = egui_kittest::Harness::builder()
            .wgpu()
            .with_size(egui::vec2(360.0, 200.0))
            .build_ui(move |ui| {
                theme::apply(ui);
                egui::Frame::new()
                    .fill(theme::BG)
                    .inner_margin(egui::Margin::same(14))
                    .show(ui, |ui| {
                        let _ = rules_view(ui, &rules);
                    });
            });
        crate::testkit::style_for_tests(&harness.ctx);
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
