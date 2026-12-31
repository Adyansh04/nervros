//! What the operator can do from the keyboard: Ctrl+K opens a palette of commands, and the same
//! commands run when typed in the chat by their `/name`.

use nervros_core::session::Command;
use rerun::external::egui::{
    self, Align2, Color32, CornerRadius, Frame, Margin, RichText, ScrollArea, Stroke, vec2,
};
use rerun::external::re_ui::{FuzzyQuery, Icon};

use crate::app::{StripTab, Tab, Turn};
use crate::kit::{self, Choice, Tone};
use crate::{icons, theme};

/// How wide the palette is, and how far its list goes before it scrolls.
const WIDTH: f32 = 560.0;
const LIST: f32 = 400.0;

/// What a command does.
#[derive(Debug, Clone, PartialEq)]
pub enum Cmd {
    /// Ask the agent, as if typed.
    Say(&'static str),
    /// Tell the session.
    Send(Command),
    /// Open a dock tab.
    Tab(Tab),
    /// Check the robot again and show the result.
    Doctor,
    /// Show or hide the dock.
    Dock,
    /// Put the viewer's panes back.
    ResetLayout,
    /// Open or close the world editor.
    EditWorld,
    /// Follow the newest data again after looking at an earlier moment.
    Live,
    /// Keep the 3D view on the robot, or frame the whole map again.
    Follow,
    /// Pause the running mission, or with false let it go on.
    Pause(bool),
    /// Turn something of the view.
    Turn(crate::app::Turn),
    /// Show a tab of the strip under the views.
    Strip(crate::app::StripTab),
}

impl Cmd {
    /// The heading it stands under, and its look.
    fn look(&self) -> (&'static str, &'static Icon, Tone) {
        const ASK: &str = "Ask the robot";
        const RUN: &str = "The mission and the agent";
        const OPEN: &str = "Open";
        const VIEW: &str = "The window";
        match self {
            Self::Say(_) => (ASK, &icons::QUESTION, Tone::Accent),
            Self::Send(Command::StopMission) => (RUN, &icons::STOP, Tone::Bad),
            Self::Send(Command::Arm | Command::Disarm) => (RUN, &icons::ARM, Tone::Warn),
            Self::Send(_) => (RUN, &icons::LESS, Tone::Plain),
            Self::Pause(_) => (RUN, &icons::PLAY, Tone::Warn),
            Self::Doctor => (RUN, &icons::DOCTOR, Tone::Bad),
            Self::Tab(tab) => {
                let (_, icon, tone) = tab.look();
                (OPEN, icon, tone)
            }
            Self::EditWorld => (OPEN, &icons::EDITOR, Tone::Info),
            Self::Strip(_) => (OPEN, &icons::TOPIC, Tone::Robot),
            Self::Follow => (VIEW, &icons::WALK, Tone::Info),
            Self::Live => (VIEW, &icons::EVENTS, Tone::Info),
            Self::Turn(Turn::Point) => (VIEW, &icons::POINT, Tone::Info),
            Self::Turn(Turn::Wall) => (VIEW, &icons::CAMERA, Tone::Info),
            Self::Dock | Self::ResetLayout | Self::Turn(_) => (VIEW, &icons::LAYERS, Tone::Info),
        }
    }
}

/// One command: what the palette lists, the `/name` that runs it from the chat, and its keys.
#[derive(Debug, Clone)]
pub struct Entry {
    pub text: &'static str,
    pub slash: &'static str,
    pub keys: &'static str,
    pub cmd: Cmd,
}

const fn entry(text: &'static str, slash: &'static str, keys: &'static str, cmd: Cmd) -> Entry {
    Entry {
        text,
        slash,
        keys,
        cmd,
    }
}

/// Every command, in the order the palette lists them before anything is typed.
#[expect(clippy::too_many_lines, reason = "one entry for each command")]
pub fn entries() -> Vec<Entry> {
    vec![
        entry(
            "Look through the camera",
            "/look",
            "",
            Cmd::Say("Look through the camera and tell me what you see."),
        ),
        entry(
            "List the places the robot knows",
            "/places",
            "",
            Cmd::Say("Which places can you go to?"),
        ),
        entry(
            "Stop the mission",
            "/stop",
            "Ctrl+Shift+S",
            Cmd::Send(Command::StopMission),
        ),
        entry("Pause the mission", "/pause", "", Cmd::Pause(true)),
        entry("Resume the mission", "/resume", "", Cmd::Pause(false)),
        entry("Check the robot", "/doctor", "", Cmd::Doctor),
        entry(
            "Robot: its state, and driving by hand",
            "/robot",
            "Ctrl+5",
            Cmd::Tab(Tab::Robot),
        ),
        entry("Models and quotas", "/models", "", Cmd::Tab(Tab::Agent)),
        entry(
            "Missions, saved plans and skill gaps",
            "/missions",
            "",
            Cmd::Tab(Tab::Library),
        ),
        entry(
            "The mission's behaviour tree",
            "/tree",
            "Ctrl+2",
            Cmd::Tab(Tab::Tree),
        ),
        entry("World model", "/world", "", Cmd::Tab(Tab::World)),
        entry(
            "Explore the building",
            "/explore",
            "",
            Cmd::Say(crate::app::EXPLORE_REQUEST),
        ),
        entry(
            "Condense the conversation",
            "/compact",
            "",
            Cmd::Send(Command::Compact),
        ),
        entry(
            "Arm: let the agent act",
            "/arm",
            "",
            Cmd::Send(Command::Arm),
        ),
        entry(
            "Observe only: stop the agent acting",
            "/disarm",
            "",
            Cmd::Send(Command::Disarm),
        ),
        entry("Approvals", "/approvals", "", Cmd::Tab(Tab::Approvals)),
        entry("Session events", "/events", "", Cmd::Tab(Tab::Events)),
        entry("Viewer layers", "/layers", "", Cmd::Tab(Tab::Layers)),
        entry(
            "Show or hide the right side",
            "/dock",
            "Ctrl+Shift+D",
            Cmd::Dock,
        ),
        entry("Reset the viewer layout", "/layout", "", Cmd::ResetLayout),
        entry(
            "Follow the robot in 3D, or see the whole map",
            "/follow",
            "Ctrl+Shift+F",
            Cmd::Follow,
        ),
        entry("Edit the world", "/edit", "", Cmd::EditWorld),
        entry("Back to the live view", "/live", "Ctrl+Shift+L", Cmd::Live),
        entry(
            "Point at something in a camera's picture",
            "/point",
            "Ctrl+Shift+O",
            Cmd::Turn(Turn::Point),
        ),
        entry(
            "Camera wall",
            "/wall",
            "Ctrl+Shift+W",
            Cmd::Turn(Turn::Wall),
        ),
        entry(
            "Every topic of the robot",
            "/topics",
            "",
            Cmd::Strip(StripTab::Topics),
        ),
        entry("Plots", "/plots", "", Cmd::Strip(StripTab::Plots)),
        entry(
            "Presenter mode: larger, without ids and costs",
            "/present",
            "Ctrl+Shift+P",
            Cmd::Turn(Turn::Presenter),
        ),
        entry(
            "High contrast",
            "/contrast",
            "Ctrl+Shift+H",
            Cmd::Turn(Turn::Contrast),
        ),
        entry(
            "Frame meter",
            "/meter",
            "Ctrl+Shift+U",
            Cmd::Turn(Turn::Meter),
        ),
        entry("Larger", "/larger", "Ctrl++", Cmd::Turn(Turn::Bigger)),
        entry("Smaller", "/smaller", "Ctrl+-", Cmd::Turn(Turn::Smaller)),
    ]
}

/// The command a chat message is, as `/look`; none for anything else, a sentence that starts
/// with a command's name included: "/arm the gripper is stuck" is for the agent.
pub fn slash<'a>(entries: &'a [Entry], text: &str) -> Option<&'a Cmd> {
    let name = text.trim();
    // `/Look` is `/look` mistyped, not another command.
    entries
        .iter()
        .find(|e| e.slash.eq_ignore_ascii_case(name))
        .map(|e| &e.cmd)
}

/// The palette: a field, and under it the commands its words may mean.
#[derive(Debug, Default)]
pub struct Palette {
    open: bool,
    typed: String,
    /// Which command the arrows are at.
    at: usize,
}

impl Palette {
    pub fn toggle(&mut self) {
        *self = Self {
            open: !self.open,
            ..Self::default()
        };
    }

    /// Shows it while it is open; the command chosen. `available` tells whether one can run now,
    /// such as editing the world only when there is an editor.
    pub fn show(
        &mut self,
        ctx: &egui::Context,
        entries: &[Entry],
        available: &dyn Fn(&Cmd) -> bool,
    ) -> Option<Cmd> {
        if !self.open {
            return None;
        }
        let id = egui::Id::new("nervros_palette");
        let place = egui::Modal::default_area(id).anchor(Align2::CENTER_TOP, vec2(0.0, 96.0));
        let frame = Frame::new()
            .fill(theme::head())
            .stroke(Stroke::new(1.0, theme::line()))
            .corner_radius(CornerRadius::same(theme::RADIUS + 2))
            .shadow(egui::Shadow {
                offset: [0, 8],
                blur: 28,
                spread: 0,
                color: Color32::from_black_alpha(140),
            })
            .inner_margin(Margin::same(8));
        let shown = egui::Modal::new(id)
            .area(place)
            .frame(frame)
            .backdrop_color(Color32::from_black_alpha(70))
            .show(ctx, |ui| {
                theme::apply(ui);
                ui.set_width(WIDTH.min(ui.ctx().content_rect().width() - 40.0));
                self.body(ui, entries, available)
            });
        let chosen = shown.inner.clone();
        if chosen.is_some() || shown.should_close() {
            self.open = false;
        }
        chosen
    }

    fn body(
        &mut self,
        ui: &mut egui::Ui,
        entries: &[Entry],
        available: &dyn Fn(&Cmd) -> bool,
    ) -> Option<Cmd> {
        let mut found = matching(entries, &self.typed);
        // What cannot run now stands last, where the arrows do not go.
        found.sort_by_key(|(e, _)| !available(&e.cmd));
        let can = found.iter().filter(|(e, _)| available(&e.cmd)).count();
        let before = self.at;
        let taken = kit::steer(ui, &mut self.at, can);
        let mut moved = self.at != before;
        let field = egui::Id::new("nervros_palette_field");
        let hint = "Find a command, or type its /name in the chat";
        let edit = kit::field(ui, field, hint, &mut self.typed);
        edit.request_focus();
        if edit.changed() {
            (self.at, moved) = (0, true);
        }
        ui.add_space(6.0);
        if found.is_empty() {
            kit::empty(ui, "No command by that name.");
            return None;
        }
        let mut chosen = taken.and_then(|n| found.get(n)).map(|(e, _)| e.cmd.clone());
        // Without the least height the list keeps the size it had for the last words typed.
        let room = ui.ctx().content_rect().bottom() - ui.next_widget_position().y - 24.0;
        let high = LIST.min(room.max(kit::CHOICE * 3.0));
        let list = ScrollArea::vertical()
            .max_height(high)
            .min_scrolled_height(high);
        list.show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 0.0;
            let mut group = "";
            for (n, (entry, text)) in found.into_iter().enumerate() {
                let (heading, icon, tone) = entry.cmd.look();
                if self.typed.trim().is_empty() && heading != group && n < can {
                    ui.add_space(if n == 0 { 2.0 } else { 9.0 });
                    ui.label(RichText::new(heading).size(12.0).color(theme::faint()));
                    ui.add_space(3.0);
                    group = heading;
                }
                let on = n == self.at && n < can;
                let choice = Choice {
                    name: entry.text,
                    icon,
                    tone,
                    text,
                    about: entry.slash,
                    keys: entry.keys,
                    enabled: n < can,
                };
                let row = kit::choice(ui, choice, on);
                if on && moved {
                    row.scroll_to_me(None);
                }
                if row.clicked() {
                    chosen = Some(entry.cmd.clone());
                }
            }
        });
        chosen
    }
}

/// The commands `typed` may mean with their text, its matching letters marked, the best first; by
/// `/name` when typed so. Nothing typed means all of them, one heading after the other.
fn matching<'a>(entries: &'a [Entry], typed: &str) -> Vec<(&'a Entry, egui::text::LayoutJob)> {
    let query = FuzzyQuery::new(typed.trim_start_matches('/').to_owned());
    let by_name = typed.starts_with('/');
    let plain = |text: &str| kit::job(&[(text, theme::body(13.5), theme::text())]);
    if query.is_empty() {
        let headings = |e: &Entry| {
            entries
                .iter()
                .position(|o| o.cmd.look().0 == e.cmd.look().0)
        };
        let mut all: Vec<&Entry> = entries.iter().collect();
        all.sort_by_key(|e| headings(e));
        return all.into_iter().map(|e| (e, plain(e.text))).collect();
    }
    let style = egui::Style::default();
    let mut found: Vec<_> = entries
        .iter()
        .filter_map(|e| {
            let target = if by_name { e.slash } else { e.text };
            let fits = query.try_match(target.to_owned())?;
            let text = if by_name {
                plain(e.text)
            } else {
                fits.highlight_matching_text(&style, &plain(e.text), true)
            };
            Some((fits.score(), (e, text)))
        })
        .collect();
    found.sort_by_key(|(score, _)| std::cmp::Reverse(*score));
    found.into_iter().map(|(_, e)| e).collect()
}

#[cfg(test)]
mod tests {
    use egui_kittest::kittest::Queryable as _;

    use super::*;

    #[test]
    fn a_chat_message_runs_the_command_its_slash_names() {
        let all = entries();
        assert_eq!(slash(&all, "/stop"), Some(&Cmd::Send(Command::StopMission)));
        assert_eq!(slash(&all, "/arm the gripper is stuck"), None);
        assert_eq!(slash(&all, "/models"), Some(&Cmd::Tab(Tab::Agent)));
        assert_eq!(slash(&all, "/Models"), Some(&Cmd::Tab(Tab::Agent)));
        assert_eq!(slash(&all, "/nonsense"), None);
        assert_eq!(slash(&all, "stop"), None);
    }

    fn picture(name: &str, typed: &str) {
        let all = entries();
        let mut palette = Palette::default();
        palette.toggle();
        typed.clone_into(&mut palette.typed);
        let mut harness = crate::testkit::harness(egui::vec2(720.0, 560.0), move |ui| {
            let available = |cmd: &Cmd| !matches!(cmd, Cmd::Live | Cmd::EditWorld);
            let _ = palette.show(ui.ctx(), &all, &available);
        });
        harness.run_steps(3);
        crate::testkit::compare(&mut harness, name, &egui_kittest::SnapshotOptions::new());
    }

    #[test]
    fn snapshot_palette() {
        picture("palette", "");
    }

    #[test]
    fn snapshot_palette_typed() {
        picture("palette_typed", "wo");
    }

    #[test]
    fn the_list_is_whole_again_after_a_search() {
        let all = entries();
        let palette = std::rc::Rc::new(std::cell::RefCell::new(Palette::default()));
        palette.borrow_mut().toggle();
        let shown = std::rc::Rc::clone(&palette);
        let mut harness = crate::testkit::harness(egui::vec2(720.0, 560.0), move |ui| {
            let _ = shown.borrow_mut().show(ui.ctx(), &all, &|_| true);
        });
        let rows = |h: &egui_kittest::Harness<'_>| {
            let window = h.ctx.content_rect();
            let buttons = h.query_all_by_role(egui::accesskit::Role::Button);
            buttons.filter(|b| window.contains_rect(b.rect())).count()
        };
        harness.run_steps(3);
        let whole = rows(&harness);
        palette.borrow_mut().typed = "camera wall".to_owned();
        harness.run_steps(3);
        assert_eq!(rows(&harness), 1);
        palette.borrow_mut().typed.clear();
        harness.run_steps(3);
        assert_eq!(rows(&harness), whole);
    }

    #[test]
    fn the_best_match_comes_first() {
        let all = entries();
        let first = |typed: &str| matching(&all, typed).first().map(|(e, _)| e.slash);
        assert_eq!(first("camera wall"), Some("/wall"));
        assert_eq!(first("/wa"), Some("/wall"));
        assert_eq!(first("follow"), Some("/follow"));
        assert_eq!(first("qqqq"), None);
        assert_eq!(matching(&all, "").len(), all.len());
    }

    #[test]
    fn every_command_has_its_own_slash_name() {
        let all = entries();
        let mut names: Vec<&str> = all.iter().map(|e| e.slash).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), all.len());
        assert!(names.iter().all(|n| n.starts_with('/')));
    }
}
