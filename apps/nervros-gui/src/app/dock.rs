//! The right side: a grid of its tabs, the chosen one's header, and the tab itself; the mission,
//! approvals and doctor tabs are here, the others in files of their own.

use nervros_core::doctor::Check;
use nervros_ros::lock;
use rerun::external::egui::{
    self, Color32, CornerRadius, Frame, Margin, Rect, RichText, Sense, Stroke, StrokeKind,
    WidgetInfo, WidgetType, pos2, vec2,
};

use super::{Gui, Tab};
use crate::kit::{self, Boxed, Group, Head, Lead, Tile, Tone};
use crate::{icons, theme};

/// The height of a tab's cell in the grid, and the gap between two.
const CELL: f32 = 48.0;
const GAP: f32 = 5.0;

/// How many of something, in words: "1 step", "3 steps".
fn counted(n: usize, what: &str) -> String {
    format!("{n} {what}{}", if n == 1 { "" } else { "s" })
}

impl Gui {
    pub(super) fn dock(&mut self, ui: &mut egui::Ui) {
        ui.spacing_mut().item_spacing.y = 0.0;
        self.tab_grid(ui);
        let (name, icon, tone) = self.tab.look();
        let about = self.tab_about(self.tab);
        kit::divider(ui, theme::line());
        Frame::new().fill(theme::card()).show(ui, |ui| {
            Head::new(Lead::Icon(icon, tone), name)
                .size(15.0)
                .one_row()
                .right(about)
                .alone(ui);
        });
        kit::divider(ui, theme::line());
        egui::ScrollArea::vertical()
            .id_salt(("dock", name))
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let margin = Margin::symmetric(12, 11);
                Frame::new().inner_margin(margin).show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.spacing_mut().item_spacing.y = 9.0;
                    self.show_tab(ui);
                });
            });
    }

    fn show_tab(&mut self, ui: &mut egui::Ui) {
        match self.tab {
            Tab::Mission => self.mission_tab(ui),
            Tab::Tree => self.tree_tab(ui),
            Tab::Library => self.library_tab(ui),
            Tab::World => self.world_tab(ui),
            Tab::Layers => self.layers_tab(ui),
            Tab::Approvals => self.approvals_tab(ui),
            Tab::Events => self.timeline.show(ui),
            Tab::Agent => self.agent_tab(ui),
            Tab::Doctor => self.doctor_tab(ui),
            Tab::Robot => self.robot_tab(ui),
            Tab::Review => self.review_tab(ui),
            Tab::Editor => self.editor_tab(ui),
        }
    }

    /// The tabs this robot has: Review only with `[review]`, the map editor only with an editor.
    pub(super) fn tabs(&self) -> impl Iterator<Item = Tab> + '_ {
        Tab::ALL.into_iter().filter(|t| match t {
            Tab::Review => self.review.is_some(),
            Tab::Editor => self.editor.is_some(),
            _ => true,
        })
    }

    /// What wants a look in a tab, and why.
    fn badge(&self, tab: Tab) -> Option<(Tone, String)> {
        match tab {
            Tab::Approvals => {
                let n = self.chat.pending().count();
                (n > 0).then(|| (Tone::Warn, format!("{n} waiting for you")))
            }
            Tab::Tree => self
                .chat
                .latest_plan()
                .is_some_and(crate::chat::PlanCard::running)
                .then(|| (Tone::Info, "A mission is running".to_owned())),
            Tab::Doctor => {
                let failed = |c: &Vec<Check>| c.iter().any(|c| !c.ok);
                let unwell = self.live().checks.as_ref().is_some_and(failed)
                    || self.agent.mcp.iter().any(|c| !c.ok);
                unwell.then(|| (Tone::Bad, "A check failed".to_owned()))
            }
            _ => None,
        }
    }

    /// How a tab stands, in a few words for its header.
    fn tab_about(&self, tab: Tab) -> String {
        match tab {
            Tab::Mission | Tab::Tree => self
                .chat
                .latest_plan()
                .map_or_else(String::new, |p| counted(p.steps_count(), "step")),
            Tab::Approvals => match self.chat.pending().count() {
                0 => "nothing waits".to_owned(),
                n => format!("{n} waiting"),
            },
            Tab::World => {
                let live = self.live();
                live.objects
                    .map_or_else(String::new, |n| counted(n, "thing"))
            }
            Tab::Layers => {
                let list = self.bridge.layers.list();
                let on = list.iter().filter(|(_, on)| *on).count();
                format!("{on} of {} on", list.len())
            }
            Tab::Agent => self
                .chat
                .context
                .map_or_else(String::new, |(used, window)| {
                    format!("{} % full", used * 100 / window.max(1))
                }),
            Tab::Doctor => self.live().checks.as_ref().map_or_else(
                || "checking".to_owned(),
                |c| match c.iter().filter(|c| !c.ok).count() {
                    0 => "all fine".to_owned(),
                    n => format!("{n} failed"),
                },
            ),
            Tab::Robot | Tab::Library | Tab::Events | Tab::Review | Tab::Editor => String::new(),
        }
    }

    /// The tabs in two rows of cells, an icon over a name, and Find at the end.
    fn tab_grid(&mut self, ui: &mut egui::Ui) {
        let tabs: Vec<Tab> = self.tabs().collect();
        let per_row = (tabs.len() + 1).div_ceil(2).max(1);
        let rows = (tabs.len() + 1).div_ceil(per_row);
        #[expect(clippy::cast_precision_loss, reason = "a handful of tabs")]
        let (across, down) = (per_row as f32, rows as f32);
        let width = ui.available_width() - 2.0 * 9.0;
        let each = (width - GAP * (across - 1.0)) / across;
        let height = 2.0 * 9.0 + CELL * down + GAP * (down - 1.0);
        let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), height), Sense::hover());
        let at = |n: usize| {
            #[expect(clippy::cast_precision_loss, reason = "a handful of tabs")]
            let (c, r) = ((n % per_row) as f32, (n / per_row) as f32);
            let min = rect.min + vec2(9.0 + c * (each + GAP), 9.0 + r * (CELL + GAP));
            Rect::from_min_size(min, vec2(each, CELL))
        };
        let mut chosen = None;
        for (n, tab) in tabs.iter().enumerate() {
            let (name, icon, tone) = tab.look();
            let badge = self.badge(*tab);
            let short = if *tab == Tab::Editor { "Editor" } else { name };
            let on = self.tab == *tab && self.dock_open;
            if n < 10 {
                super::keys::mark(ui.ctx(), at(n), format!("Ctrl+{}", (n + 1) % 10));
            }
            if cell(ui, at(n), short, icon, tone, on, badge) {
                chosen = Some(*tab);
            }
        }
        super::keys::mark(ui.ctx(), at(tabs.len()), "Ctrl+K");
        if cell(
            ui,
            at(tabs.len()),
            "Find",
            &icons::SEARCH,
            Tone::Plain,
            false,
            None,
        ) {
            self.palette.toggle();
        }
        if let Some(tab) = chosen {
            self.open_tab(tab);
        }
    }

    fn review_tab(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        if let Some(review) = &mut self.review {
            review.tab(ui, &mut actions);
        }
        self.act(ui.ctx(), actions);
    }

    /// The map editor's side: what is chosen on the floor plan in the middle, and what to do.
    fn editor_tab(&mut self, ui: &mut egui::Ui) {
        if let Some(editor) = &mut self.editor {
            editor.panel(ui);
        }
    }

    fn mission_tab(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        match self.chat.latest_plan() {
            Some(p) => {
                let ttl = self.agent.profile.policy.approval_ttl;
                let asked = self.chat.asks_for(p).map(|a| (a, ttl));
                crate::chat::plan_card(ui, p, asked, self.chat.can_pause, &mut actions);
            }
            None => kit::empty(
                ui,
                "No plan yet. Ask the robot to do something; its plan appears here, and its \
                 behaviour tree in the Tree tab.",
            ),
        }
        self.schedules_list(ui);
        self.goals_list(ui);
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
        let ledger = self.agent.missions.as_ref().and_then(|m| m.ledger());
        crate::history::show(ui, &mut self.records, ledger, &mut actions);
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
        let group = Group::new(&icons::EVENTS, Tone::Robot, "Schedules").count(list.len());
        group.show(ui, |ui| {
            let tiles: Vec<Tile<'_>> = list
                .iter()
                .map(|s| Tile {
                    name: &s.intent,
                    colour: Some(Tone::Robot.colour()),
                    kind: &s.id,
                    about: if s.when.is_empty() {
                        format!("every {} min", s.every_min)
                    } else {
                        format!("when {}", s.when)
                    },
                    facts: vec![("Runs left", format!("{} of {}", s.left, s.times))],
                    actions: vec![("Cancel", "It does not run again")],
                    ..Tile::default()
                })
                .collect();
            if let Some((n, _)) = kit::tiles(ui, "schedules", &tiles) {
                schedules.cancel(&list[n].id);
            }
        });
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

    /// What waits for the operator, as the chat shows it, and what they answered before.
    fn approvals_tab(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        if self.chat.pending().count() == 0 {
            kit::empty(
                ui,
                "Nothing waits for you. What the agent asks to do appears here and in the chat.",
            );
        }
        // A press aimed at the tab the dock was on lands here once a request switches it.
        let settled = self.approvals_settled(ui.ctx());
        let ttl = self.agent.profile.policy.approval_ttl;
        ui.add_enabled_ui(settled, |ui| {
            for a in self.chat.pending() {
                self.chat.ask_box(ui, a, ttl, &mut actions);
            }
        });
        let answered = self.chat.answered();
        if !answered.is_empty() {
            let group = Group::new(&icons::EVENTS, Tone::Plain, "Answered").count(answered.len());
            group.show(ui, |ui| {
                let tiles: Vec<Tile<'_>> = answered
                    .iter()
                    .map(|a| Tile {
                        name: &a.what,
                        colour: Some(a.tone.colour()),
                        kind: a.word,
                        facts: vec![("Asked for", a.reason.clone())],
                        ..Tile::default()
                    })
                    .collect();
                kit::tiles(ui, "answered", &tiles);
            });
        }
        self.act(ui.ctx(), actions);
    }

    fn doctor_tab(&mut self, ui: &mut egui::Ui) {
        // What the MCP servers brought at start goes with what the robot answers now.
        let checks = self.live().checks.clone().map(|mut c| {
            c.extend(self.agent.mcp.iter().cloned());
            c
        });
        if checks_box(ui, checks.as_deref()) {
            self.live().checks = None;
            let _ = self.recheck.send(());
        }
        self.incidents(ui);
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
        let drafting = self.live().drafting;
        let mut group = Group::new(&icons::ROBOT, Tone::Robot, "Self-description");
        if !drafting {
            let about = "Draft the persona from the robot as it is now";
            group = group.action("Draft it", about, false);
        }
        let draft = self.live().draft.clone();
        let asked = group.show(ui, |ui| {
            kit::empty(
                ui,
                "Drafts the persona from the robot's skills, sensors, body, rooms and places, in \
                 the persona's own style, into a .draft.md beside it. Read it and keep what is \
                 right; the persona itself is never changed.",
            );
            if drafting {
                ui.horizontal(|ui| {
                    crate::chat::spinner(ui);
                    ui.label("Drafting");
                });
            }
            self.show_draft(ui, draft);
        });
        if asked {
            self.start_draft(ui.ctx().clone());
        }
    }

    fn show_draft(
        &self,
        ui: &mut egui::Ui,
        draft: Option<Result<(std::path::PathBuf, String), String>>,
    ) {
        match draft {
            Some(Ok((path, text))) => {
                if std::mem::take(&mut self.live().draft_fresh) {
                    ui.scroll_to_cursor(Some(egui::Align::TOP));
                }
                // The file's name, the whole path on hover: a long path would crush the button.
                let name = path.file_name().map_or_else(
                    || path.display().to_string(),
                    |n| n.to_string_lossy().into_owned(),
                );
                ui.horizontal(|ui| {
                    ui.label(RichText::new(format!("Drafted {name}")).color(theme::dim()))
                        .on_hover_text(path.display().to_string());
                    if ui.add(kit::quiet("Copy")).clicked() {
                        ui.ctx().copy_text(text.clone());
                    }
                });
                kit::well(ui, |ui| {
                    ui.label(RichText::new(text).monospace().size(11.5));
                });
            }
            Some(Err(why)) => {
                ui.label(RichText::new(format!("No draft: {why}")).color(theme::bad()));
            }
            None => {}
        }
    }

    fn start_draft(&self, ctx: egui::Context) {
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
            ctx,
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
}

/// One tab's cell: its icon over its name, a dot when something in it wants a look. Whether it was
/// pressed.
fn cell(
    ui: &egui::Ui,
    rect: Rect,
    name: &str,
    icon: &rerun::external::re_ui::Icon,
    tone: Tone,
    on: bool,
    badge: Option<(Tone, String)>,
) -> bool {
    let response = ui.interact(rect, ui.id().with(("tab", name)), Sense::click());
    response.widget_info(|| WidgetInfo::selected(WidgetType::Button, true, on, name));
    let colour = tone.colour();
    let (fill, edge, ink) = if on {
        let fill = theme::mix(colour, theme::card(), 0.16);
        (fill, colour, theme::text())
    } else if response.hovered() {
        (theme::head(), theme::line(), theme::text())
    } else {
        (theme::card(), theme::line(), theme::dim())
    };
    let ink = badge
        .as_ref()
        .filter(|_| !on)
        .map_or(ink, |(t, _)| t.colour());
    let painter = ui.painter();
    painter.rect(
        rect,
        CornerRadius::same(theme::RADIUS - 1),
        fill,
        Stroke::new(1.0, edge),
        StrokeKind::Inside,
    );
    let square = Rect::from_center_size(pos2(rect.center().x, rect.top() + 17.0), vec2(22.0, 22.0));
    kit::tile_at(ui, square, icon, colour);
    let font = if on {
        theme::bold(11.0)
    } else {
        theme::body(11.0)
    };
    painter.text(
        pos2(rect.center().x, rect.bottom() - 10.0),
        egui::Align2::CENTER_CENTER,
        name,
        font,
        ink,
    );
    let response = match badge {
        Some((tone, why)) => {
            let at = pos2(rect.right() - 8.0, rect.top() + 8.0);
            painter.circle_filled(at, 4.0, tone.colour());
            response.on_hover_text(why)
        }
        None => response,
    };
    response.clicked()
}

/// The doctor's checks: the failed ones to read, the others folded. True when asked to check
/// again.
fn checks_box(ui: &mut egui::Ui, checks: Option<&[Check]>) -> bool {
    let Some(checks) = checks else {
        let title = "Checking the robot";
        Boxed::new("checks", Tone::Info, &icons::DOCTOR, title).show(ui, |b| {
            b.body(crate::chat::spinner);
        });
        return false;
    };
    let bad = checks.iter().filter(|c| !c.ok).count();
    let (tone, title) = if bad == 0 {
        (
            Tone::Good,
            "Everything the profile names is there".to_owned(),
        )
    } else {
        (
            Tone::Warn,
            format!("{bad} of {} checks failed", checks.len()),
        )
    };
    let mut again = false;
    Boxed::new("checks", tone, &icons::DOCTOR, &title).show(ui, |b| {
        b.body(|ui| {
            for check in checks.iter().filter(|c| !c.ok) {
                check_line(ui, check, &icons::BAD, theme::bad());
            }
            let fine: Vec<&Check> = checks.iter().filter(|c| c.ok).collect();
            if fine.is_empty() {
                return;
            }
            let head = Head::new(Lead::Swatch(theme::good()), "Fine").count(fine.len());
            let row = kit::Row::Own(None);
            kit::fold(ui, "fine", head.size(13.0), row, bad == 0, |ui| {
                for check in fine {
                    check_line(ui, check, &icons::OK, theme::good());
                }
            });
        });
        b.foot(|ui| again = ui.add(kit::quiet("Check again")).clicked());
    });
    again
}

fn check_line(ui: &mut egui::Ui, check: &Check, icon: &rerun::external::re_ui::Icon, ink: Color32) {
    ui.horizontal_top(|ui| {
        kit::icon(ui, icon, 15.0, ink);
        ui.add(egui::Label::new(RichText::new(&check.what).size(13.0)).wrap());
    });
}
