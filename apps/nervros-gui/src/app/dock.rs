//! The dock's tabs: the mission, the robot, approvals, events and the health checks.

use nervros_core::session::Command;
use nervros_ros::lock;
use rerun::external::egui;
use rerun::external::egui::{CornerRadius, Frame, Margin, RichText};
use rerun::external::re_ui::{ReButton, UiExt as _, icons};

use super::{Gui, Tab};
use crate::theme;

impl Gui {
    pub(super) fn dock(&mut self, ui: &mut egui::Ui) {
        ui.add_space(12.0);
        self.tab_bar(ui);
        ui.add_space(14.0);
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                match self.tab {
                    Tab::Mission => self.mission_tab(ui),
                    Tab::Tree => self.tree_tab(ui),
                    Tab::Library => self.library_tab(ui),
                    Tab::World => self.world_tab(ui),
                    Tab::Layers => self.layers_tab(ui),
                    Tab::Approvals => self.approvals_tab(ui),
                    Tab::Events => self.events_tab(ui),
                    Tab::Agent => self.agent_tab(ui),
                    Tab::Doctor => self.doctor_tab(ui),
                    Tab::Robot => self.robot_tab(ui),
                    Tab::Review => self.review_tab(ui),
                }
                ui.add_space(12.0);
            });
    }

    /// The tabs as two rows of five equal segments: ten names never fit one row of a dock, and a
    /// row that wraps wherever the width runs out reads as a mistake.
    fn tab_bar(&mut self, ui: &mut egui::Ui) {
        let pending = self.chat.pending().count();
        let running = self
            .chat
            .latest_plan()
            .is_some_and(crate::chat::PlanCard::running);
        let unwell = self
            .live()
            .checks
            .as_ref()
            .is_some_and(|c| c.iter().any(|c| !c.ok))
            || self.agent.mcp.iter().any(|c| !c.ok);
        Frame::new()
            .fill(theme::SURFACE)
            .stroke(egui::Stroke::new(1.0, theme::BORDER))
            .corner_radius(CornerRadius::same(10))
            .inner_margin(Margin::same(3))
            .show(ui, |ui| {
                ui.spacing_mut().item_spacing = egui::vec2(3.0, 3.0);
                ui.spacing_mut().button_padding = egui::vec2(4.0, 4.0);
                // Review only with `[review]`; the rest in two rows as even as they go.
                let shown: Vec<(Tab, &str)> = Tab::ALL
                    .iter()
                    .copied()
                    .filter(|(t, _)| *t != Tab::Review || self.review.is_some())
                    .collect();
                let per_row = shown.len().div_ceil(2);
                #[expect(clippy::cast_precision_loss, reason = "a handful of tabs")]
                let width = ((ui.available_width() - 12.0) / per_row as f32).floor();
                for row in shown.chunks(per_row) {
                    ui.horizontal(|ui| {
                        for &(tab, name) in row {
                            let selected = self.tab == tab;
                            // Amber while a request waits, so it shows from any tab.
                            let waiting = tab == Tab::Approvals && pending > 0;
                            let colour = match (waiting, selected) {
                                (true, _) => theme::WARN,
                                (false, true) => theme::TEXT,
                                (false, false) => theme::DIM,
                            };
                            let label = RichText::new(name).size(12.5).color(colour);
                            let button = egui::Button::new(label)
                                .fill(if selected {
                                    theme::RAISED
                                } else {
                                    egui::Color32::TRANSPARENT
                                })
                                .stroke(egui::Stroke::NONE)
                                .corner_radius(CornerRadius::same(7))
                                .min_size(egui::vec2(width, 28.0));
                            let response = ui.add(button);
                            // A dot says what wants a look, from any tab.
                            let badge = match tab {
                                Tab::Approvals if waiting => {
                                    Some((theme::WARN, format!("{pending} waiting for you")))
                                }
                                Tab::Tree if running => {
                                    Some((theme::SUCCESS, "A mission is running".to_owned()))
                                }
                                Tab::Doctor if unwell => {
                                    Some((theme::ERROR, "A check failed".to_owned()))
                                }
                                _ => None,
                            };
                            let response = match badge {
                                Some((colour, why)) => {
                                    let r = response.rect;
                                    ui.painter().circle_filled(
                                        egui::pos2(r.right() - 7.0, r.top() + 7.0),
                                        3.0,
                                        colour,
                                    );
                                    response.on_hover_text(why)
                                }
                                None => response,
                            };
                            if response.clicked() {
                                self.tab = tab;
                            }
                        }
                    });
                }
            });
    }

    fn review_tab(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        if let Some(review) = &mut self.review {
            review.tab(ui, &mut actions);
        }
        self.act(ui.ctx(), actions);
    }

    fn mission_tab(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        match self.chat.latest_plan() {
            Some(p) => {
                crate::chat::plan_card(ui, p, self.chat.can_pause, &mut actions);
                ui.add_space(8.0);
                if ui
                    .add(ReButton::new("Open its behaviour tree").small().secondary())
                    .clicked()
                {
                    self.tab = Tab::Tree;
                }
            }
            None => empty(
                ui,
                "No plan yet. Ask the robot to do something; its plan appears here, and its \
                 behaviour tree in the Tree tab.",
            ),
        }
        self.schedules_list(ui);
        self.act(ui.ctx(), actions);
    }

    fn tree_tab(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        crate::chat::tree_tab(
            ui,
            self.chat.latest_plan(),
            self.chat.can_pause,
            &mut actions,
        );
        self.act(ui.ctx(), actions);
    }

    /// What the robot keeps from before: programs, taught skills, its missions and saved plans.
    fn library_tab(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        let trials = &self.agent.memory.kept.trials;
        if let Some(store) = &self.agent.programs {
            crate::programs::show(ui, store, trials, &self.agent.jobs, &mut actions);
        }
        if let Some(catalog) = self
            .agent
            .missions
            .as_ref()
            .and_then(|m| m.cached_catalog())
        {
            crate::taught::show(ui, &catalog, trials, &mut actions);
        }
        let ledger = self.agent.missions.as_ref().and_then(|m| m.ledger());
        crate::history::show(ui, &mut self.records, ledger, &mut actions);
        self.act(ui.ctx(), actions);
    }

    /// Missions that run again and again, each with a way to end it.
    fn schedules_list(&self, ui: &mut egui::Ui) {
        let Some(schedules) = &self.agent.schedules else {
            return;
        };
        let list = schedules.running();
        if list.is_empty() {
            return;
        }
        ui.add_space(16.0);
        theme::section(ui, "Schedules");
        let mut cancel = None;
        for s in &list {
            let when = if s.when.is_empty() {
                format!(
                    "every {} min, {} of {} runs left",
                    s.every_min, s.left, s.times
                )
            } else {
                format!("when {}, {} of {} runs left", s.when, s.left, s.times)
            };
            // The intent wraps on its own line: beside it, a button shrinks to a letter a line.
            ui.horizontal_top(|ui| {
                ui.label(RichText::new(&s.id).monospace().color(theme::FAINT));
                ui.vertical(|ui| {
                    ui.add(egui::Label::new(&s.intent).wrap());
                    // A long "when ..." beside the button squeezed it to a letter a line too.
                    theme::row(
                        ui,
                        |ui| {
                            if ui
                                .add(ReButton::new("Cancel").small().secondary())
                                .clicked()
                            {
                                cancel = Some(s.id.clone());
                            }
                        },
                        |ui| {
                            ui.label(RichText::new(&when).small().color(theme::DIM))
                                .on_hover_text(&when);
                        },
                    );
                });
            });
        }
        if let Some(id) = cancel {
            schedules.cancel(&id);
        }
    }

    fn robot_tab(&mut self, ui: &mut egui::Ui) {
        let status = {
            let l = self.live();
            crate::robot::Status {
                state: l.executor.clone(),
                hands: self.agent.profile.hands(),
                pose: l.pose,
                rooms: l.rooms.clone(),
                names: l.object_names.clone(),
                battery: l.battery.clone(),
                motors: l.motors.clone(),
                armed: self.agent.guard.armed(),
                stacks: self
                    .agent
                    .integrations
                    .iter()
                    .map(|i| i.status())
                    .filter(|parts| !parts.is_empty())
                    .collect(),
            }
        };
        crate::robot::tab(ui, &status, self.drive.as_mut());
    }

    fn approvals_tab(&mut self, ui: &mut egui::Ui) {
        let pending: Vec<(u64, String, String, String, bool)> = self
            .chat
            .pending()
            .map(|a| {
                let details = self.chat.details(a);
                (
                    a.id(),
                    a.tool().to_owned(),
                    a.reason().to_owned(),
                    details,
                    a.checking(),
                )
            })
            .collect();
        if pending.is_empty() {
            empty(
                ui,
                "Nothing to approve. Requests to act appear here and in the chat.",
            );
            return;
        }
        // A press aimed at the tab the dock was on lands here once a request switches it.
        let settled = self.approvals_settled(ui.ctx());
        for (id, tool, reason, details, checking) in pending {
            theme::status_card(ui, theme::WARN, |ui| {
                ui.set_width(ui.available_width());
                ui.label(RichText::new(tool).monospace().strong());
                // What it would do, step by step, so the dock alone is enough to decide.
                ui.label(RichText::new(reason).color(theme::DIM));
                ui.add(egui::Label::new(RichText::new(details).monospace().size(12.0)).wrap());
                ui.horizontal(|ui| {
                    // An edit being checked would change what this approves.
                    if ui
                        .add_enabled(
                            !checking && settled,
                            ReButton::new("Approve").small().blue(),
                        )
                        .clicked()
                    {
                        self.agent.session.send(Command::Approve(id));
                    }
                    if ui.add(ReButton::new("Deny").small().secondary()).clicked() {
                        self.agent.session.send(Command::Deny(id));
                    }
                });
            });
            ui.add_space(8.0);
        }
    }

    fn events_tab(&mut self, ui: &mut egui::Ui) {
        self.timeline.show(ui);
    }

    fn doctor_tab(&mut self, ui: &mut egui::Ui) {
        // What the MCP servers brought at start goes with what the robot answers now.
        let checks = self.live().checks.clone().map(|mut c| {
            c.extend(self.agent.mcp.iter().cloned());
            c
        });
        match checks {
            None => {
                ui.horizontal(|ui| {
                    crate::chat::spinner(ui);
                    ui.label("Checking the robot…");
                });
            }
            Some(checks) => {
                let bad = checks.iter().filter(|c| !c.ok).count();
                let (colour, head) = if bad == 0 {
                    (
                        theme::SUCCESS,
                        "Everything the profile names is there".to_owned(),
                    )
                } else {
                    (
                        theme::WARN,
                        format!("{bad} of {} checks failed", checks.len()),
                    )
                };
                theme::status_card(ui, colour, |ui| {
                    ui.set_width(ui.available_width());
                    ui.label(RichText::new(head).strong());
                });
                ui.add_space(10.0);
                for c in &checks {
                    ui.horizontal(|ui| {
                        let (icon, colour) = if c.ok {
                            (&icons::SUCCESS, theme::SUCCESS)
                        } else {
                            (&icons::ERROR, theme::ERROR)
                        };
                        ui.small_icon(icon, Some(colour));
                        ui.label(&c.what);
                    });
                }
                ui.add_space(10.0);
                if ui
                    .add(ReButton::new("Check again").small().secondary())
                    .clicked()
                {
                    self.live().checks = None;
                    let _ = self.recheck.send(());
                }
            }
        }
        ui.add_space(18.0);
        self.incidents(ui);
        ui.add_space(18.0);
        self.self_description(ui);
    }

    /// The incidents, and a check of the robot now that keeps what it finds.
    fn incidents(&mut self, ui: &mut egui::Ui) {
        let incidents = self.agent.incidents.incidents();
        let checking = self.live().investigating;
        let mut actions = Vec::new();
        let now = nervros_core::now_s();
        if crate::incidents::show(ui, &incidents, now, checking, &mut actions) {
            self.live().investigating = true;
            let investigator = std::sync::Arc::clone(&self.agent.incidents);
            let done = crate::Reset::new(
                std::sync::Arc::clone(&self.live),
                |l: &mut super::Live| l.investigating = false,
                ui.ctx().clone(),
            );
            // Detached: the check ends on its own and keeps what it found, window open or not.
            tokio::spawn(async move {
                let _done = done;
                let asked = nervros_core::incident::Trigger::new(
                    nervros_core::incident::Kind::Asked,
                    "asked from the Doctor tab",
                );
                investigator.investigate(asked).await;
            });
        }
        self.act(ui.ctx(), actions);
    }

    /// Drafting what the robot is told about itself, from what it is now.
    fn self_description(&self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Self-description").strong());
        ui.label(
            RichText::new(
                "Drafts the persona from the robot as it is now (its skills, sensors, body, rooms \
                 and places), in the persona's own style, into a .draft.md beside it. Read it and \
                 keep what is right; the persona itself is never changed.",
            )
            .color(theme::DIM),
        );
        ui.add_space(6.0);
        if self.live().drafting {
            ui.horizontal(|ui| {
                crate::chat::spinner(ui);
                ui.label("Drafting…");
            });
        } else if ui
            .add(ReButton::new("Draft from the robot").small().secondary())
            .clicked()
        {
            self.live().drafting = true;
            let (llm, robot, profile) = (
                std::sync::Arc::clone(&self.agent.llm),
                std::sync::Arc::clone(&self.agent.robot),
                self.agent.profile.clone(),
            );
            let live = std::sync::Arc::clone(&self.live);
            let done = crate::Reset::new(
                std::sync::Arc::clone(&self.live),
                |l: &mut super::Live| l.drafting = false,
                ui.ctx().clone(),
            );
            // Detached: the draft ends on its own and is saved beside the persona.
            tokio::spawn(async move {
                let _done = done;
                let facts = nervros_core::whoami::facts(&profile, robot.as_ref()).await;
                let drafted = match nervros_core::whoami::draft(&llm, &profile, &facts).await {
                    Ok(text) => nervros_core::whoami::save(&profile, &text).map(|p| (p, text)),
                    Err(e) => Err(e.to_string()),
                };
                let mut l = lock(&live);
                l.draft = Some(drafted);
                l.draft_fresh = true;
            });
        }
        let draft = self.live().draft.clone();
        match draft {
            Some(Ok((path, text))) => {
                ui.add_space(8.0);
                if std::mem::take(&mut self.live().draft_fresh) {
                    ui.scroll_to_cursor(Some(egui::Align::TOP));
                }
                // The file's name, the whole path on hover: a long path would crush the button.
                let name = path.file_name().map_or_else(
                    || path.display().to_string(),
                    |n| n.to_string_lossy().into_owned(),
                );
                ui.horizontal(|ui| {
                    ui.label(RichText::new(format!("Drafted {name}")).color(theme::DIM))
                        .on_hover_text(path.display().to_string());
                    if ui.add(ReButton::new("Copy").small().secondary()).clicked() {
                        ui.ctx().copy_text(text.clone());
                    }
                });
                theme::status_card(ui, theme::FAINT, |ui| {
                    ui.set_width(ui.available_width());
                    ui.label(RichText::new(text).monospace().size(11.5));
                });
            }
            Some(Err(why)) => {
                ui.add_space(8.0);
                ui.label(RichText::new(format!("No draft: {why}")).color(theme::ERROR));
            }
            None => {}
        }
    }
}

pub(super) fn empty(ui: &mut egui::Ui, text: &str) {
    ui.horizontal(|ui| {
        ui.small_icon(&icons::INFO, Some(theme::FAINT));
        ui.label(RichText::new(text).color(theme::DIM));
    });
}
