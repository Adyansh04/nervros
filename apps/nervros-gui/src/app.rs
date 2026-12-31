//! The window: a top bar, the chat on the left, the embedded viewer in the centre, a dock on the
//! right and a status bar. The viewer draws last, into whatever space the panels leave.

use std::cell::RefCell;
use std::collections::HashMap;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use nervros_core::app::Agent;
use nervros_core::doctor::Check;
use nervros_core::job::JobState;
use nervros_core::mission::Outcome;
use nervros_core::mission::hands::in_words;
use nervros_core::session::{Command, Event};
use nervros_ros::lock;
use rerun::external::egui::{self, Color32, Frame, Key, Margin, Modifiers, RichText};
use rerun::external::re_log_channel::LogReceiver;
use rerun::external::re_sdk_types::blueprint::components::PanelState;
use rerun::external::re_ui::Icon;
use rerun::external::re_viewer::SystemCommandSender as _;
use rerun::external::re_viewer::external::re_log_types::{TimeReal, TimelineName};
use rerun::external::re_viewer::external::re_viewer_context::TimeControlCommand;
use rerun::external::{eframe, re_memory, re_viewer, re_viewer_context};
use serde_json::Value;
use tokio::sync::broadcast;

use crate::call::{Call, Caller};
use crate::chat::{Action, Chat};
use crate::kit::{self, Tone};
use crate::palette::{self, Cmd};
use crate::settings::Keeper;
use crate::toasts::{Kind, Toasts};
use crate::{icons, theme};

mod agent_tab;
mod bars;
mod composer;
mod dock;
mod events;
mod framing;
mod keys;
mod live;
mod looks;
mod mention;
mod pointing;
mod robots;
mod screens;
mod strip;
mod view_menu;

pub(crate) use strip::Tab as StripTab;
pub(crate) use view_menu::Turn;
mod world;

use live::watch;

const COMPOSER: &str = "nervros_composer";
/// The top bar's height in points: its boxes and the frame's margins.
const TOP_BAR_HEIGHT: f32 = 62.0;
const STOP_HINT: &str = "Halts the mission and cancels every goal; the hands keep their grip. \
                         The e-stop on the robot's remote is the real emergency stop.";

const PAUSE_HINT: &str = "Halts the running step: the robot stops where it is, the arms hold and \
                          the hands keep their grip; a pick or place finishes first. Resume runs \
                          the rest. Typing pause or resume does the same.";

/// What the World tab's Explore button says to the agent.
pub(crate) const EXPLORE_REQUEST: &str = "Explore the building to fill in the map.";

/// What background tasks learn about the robot.
#[derive(Debug, Default)]
struct Live {
    /// Topics in the graph, once read.
    pub topics: Option<usize>,
    /// The executor's last `RobotState`.
    pub executor: Option<Arc<Value>>,
    /// The last connection check.
    pub checks: Option<Vec<Check>>,
    /// The world model's last rooms message.
    pub rooms: Option<Arc<Value>>,
    /// How many objects the world model holds.
    pub objects: Option<usize>,
    /// Each object's name, or its label, by id.
    pub object_names: Arc<HashMap<String, String>>,
    /// The names of objects and rooms by id.
    pub names: Arc<HashMap<String, String>>,
    /// The world model's objects.
    pub things: Arc<[live::Thing]>,
    /// Where the robot stands on the map.
    pub pose: Option<crate::robot::Pose>,
    /// The robot's battery, when the profile names its topic.
    pub battery: Option<Arc<Value>>,
    /// Its motor diagnostics, when the profile names their topic.
    pub motors: Option<Arc<Value>>,
    /// A self-description is being drafted.
    pub drafting: bool,
    /// The last draft and where it was saved, or why none came.
    pub draft: Option<Result<(std::path::PathBuf, String), String>>,
    /// The draft has just landed, below the checks: brought into view once.
    pub draft_fresh: bool,
    /// A check of the robot started from the Doctor tab runs.
    pub investigating: bool,
}

/// What the operator clicked in the viewer, when it is something the agent can act on.
#[derive(Debug, Clone, PartialEq)]
enum Picked {
    Object(String),
    Room(String),
    /// A point on the floor, in the map frame.
    Point([f32; 2]),
}

impl Picked {
    /// From the entity paths the viewer bridge draws: `world/objects/<id>`, `world/rooms/<id>`,
    /// and the map or coverage grid, where the clicked point counts.
    fn from_click(path: &str, position: Option<[f32; 3]>) -> Option<Self> {
        let path = path.trim_start_matches('/');
        if let Some(id) = path.strip_prefix("world/objects/") {
            return Some(Self::Object(id.to_owned()));
        }
        if let Some(id) = path.strip_prefix("world/rooms/") {
            return Some(Self::Room(id.to_owned()));
        }
        let [x, y, _] = position.filter(|_| matches!(path, "world/map" | "world/coverage"))?;
        Some(Self::Point([x, y]))
    }
}

/// The view something was clicked in, by its name.
fn view(item: &re_viewer::SelectionChangeItem) -> Option<&str> {
    match item {
        re_viewer::SelectionChangeItem::Entity { view_name, .. } => view_name.as_deref(),
        re_viewer::SelectionChangeItem::View { view_name, .. } => Some(view_name),
        re_viewer::SelectionChangeItem::Container { .. } => None,
    }
}

/// The viewer's selection handler: a click on a verdict pin leaves its number in `pin`, so its
/// review page opens; any other click leaves what the agent can act on in `picked`.
fn on_select(
    picked: Rc<RefCell<Option<Picked>>>,
    pin: Rc<RefCell<Option<usize>>>,
    (lit, camera): (Rc<std::cell::Cell<bool>>, Rc<std::cell::Cell<bool>>),
) -> Rc<dyn Fn(re_viewer::ViewerEvent)> {
    Rc::new(move |event: re_viewer::ViewerEvent| {
        if let re_viewer::ViewerEventKind::SelectionChange { items } = &event.kind {
            if lit.take() {
                return;
            }
            let clicked = || {
                items.iter().filter_map(|item| match item {
                    re_viewer::SelectionChangeItem::Entity {
                        entity_path,
                        position,
                        ..
                    } => Some((entity_path.to_string(), position.map(Into::into))),
                    _ => None,
                })
            };
            camera.set(items.iter().filter_map(view).any(nervros_viz::is_picture));
            if let Some(k) = clicked().find_map(|(path, _)| crate::review::pin_number(&path)) {
                *pin.borrow_mut() = Some(k);
                return;
            }
            *picked.borrow_mut() = clicked().find_map(|(path, at)| Picked::from_click(&path, at));
        }
    })
}

/// Shared between the window and the tasks that fill it.
type SharedLive = Arc<Mutex<Live>>;

/// The right side's tabs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Tab {
    Mission,
    Tree,
    Approvals,
    World,
    Robot,
    Layers,
    Library,
    Events,
    Agent,
    Doctor,
    Review,
    Editor,
}

impl Tab {
    /// In the order the grid shows them: what runs now first, the robot's world next, the
    /// records and the agent's own state last.
    const ALL: [Self; 12] = [
        Self::Mission,
        Self::Tree,
        Self::Approvals,
        Self::World,
        Self::Robot,
        Self::Layers,
        Self::Library,
        Self::Events,
        Self::Agent,
        Self::Doctor,
        Self::Review,
        Self::Editor,
    ];

    /// Its name, icon and colour, the same wherever it shows.
    pub(crate) const fn look(self) -> (&'static str, &'static Icon, Tone) {
        match self {
            Self::Mission => ("Mission", &icons::MISSION, Tone::Accent),
            Self::Tree => ("Tree", &icons::TREE, Tone::Mind),
            Self::Approvals => ("Approvals", &icons::APPROVALS, Tone::Warn),
            Self::World => ("World", &icons::WORLD, Tone::Robot),
            Self::Robot => ("Robot", &icons::ROBOT, Tone::Good),
            Self::Layers => ("Layers", &icons::LAYERS, Tone::Info),
            Self::Library => ("Library", &icons::LIBRARY, Tone::Kept),
            Self::Events => ("Events", &icons::EVENTS, Tone::Plain),
            Self::Agent => ("Agent", &icons::AGENT, Tone::Mind),
            Self::Doctor => ("Doctor", &icons::DOCTOR, Tone::Bad),
            Self::Review => ("Review", &icons::REVIEW, Tone::Warn),
            Self::Editor => ("Map editor", &icons::EDITOR, Tone::Robot),
        }
    }
}

/// What the embedded viewer shows: the recording's data, the bridge drawing it, whose layers the
/// Layers tab switches, and how much of it the viewer keeps.
pub struct ViewerFeed {
    /// The recording's data.
    pub input: LogReceiver,
    /// The bridge filling the recording.
    pub bridge: nervros_viz::Bridge,
    /// The viewer drops its oldest data past this.
    pub memory_limit: re_memory::MemoryLimit,
}

/// Where closing the window stands while a mission runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Closing {
    Open,
    /// Asking the operator what to do with the running mission.
    Asking,
    /// Stop sent; the window closes once the robot says it stopped.
    Stopping(std::time::Instant),
    /// The robot did not confirm the stop: the operator decides again, having read why.
    StopFailed,
    Allowed,
}

/// The operator's answer when they close the window with a mission running.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CloseChoice {
    StopAndClose,
    /// Closes without a stop: the mission runs on, or the executor's deadman stops it.
    JustClose,
    Cancel,
}

/// What a request to close the window does: whether it is cancelled, and the state after it.
fn on_close(closing: Closing, mission_running: bool) -> (bool, Closing) {
    match closing {
        Closing::Open if mission_running => (true, Closing::Asking),
        Closing::Open | Closing::Allowed => (false, closing),
        Closing::Asking | Closing::Stopping(_) | Closing::StopFailed => (true, closing),
    }
}

/// The chat as the window opens: the agent's notices, then what the last session left asking.
fn opening_chat(agent: &Agent) -> Chat {
    let mut chat = Chat::default();
    chat.can_pause = agent
        .profile
        .mission
        .as_ref()
        .is_some_and(|m| m.pause.is_some());
    chat.items
        .extend(agent.notices.iter().cloned().map(crate::chat::Item::Notice));
    chat.items.extend(
        agent
            .unanswered
            .iter()
            .cloned()
            .map(|u| crate::chat::Item::Unanswered(u, std::cell::Cell::new(false))),
    );
    chat
}

/// How long closing waits for the robot to say it stopped, past the stop's own timeout.
const STOP_BEFORE_CLOSE: Duration = Duration::from_secs(8);
/// How long the dock's Approve takes no click after a request switched the dock to it.
const SETTLE: Duration = Duration::from_millis(500);
/// The session answers a stop within 20 s whatever the robot does, and a profile without a stop
/// tool answers none: past this, a stop still unanswered is not waited for.
const STOP_ANSWER: Duration = Duration::from_secs(25);

/// What the close dialog says, and its button for closing without a stop. With a deadman
/// (`deadman_s`) the executor stops the mission once the window is gone, so nothing runs on.
fn close_words(failed: bool, deadman_s: Option<f64>) -> (String, &'static str) {
    let stops =
        deadman_s.map(|s| format!("the robot stops the mission {s} s after the window closes"));
    let body = match (failed, stops) {
        (true, None) => "The mission may still be running. Try the stop again, or close and leave \
                         it running with nobody watching; the chat says what the robot answered."
            .to_owned(),
        (true, Some(stops)) => format!(
            "The mission may still be running. Try the stop again, or close: {stops}. The chat \
             says what the robot answered."
        ),
        (false, None) => "Closing ends its programs and searches, and leaves a mission running \
                          with nobody watching. Stop the robot first, or leave it to finish."
            .to_owned(),
        (false, Some(stops)) => format!(
            "Closing ends its programs and searches, and {stops}, since nothing watches it then."
        ),
    };
    let close = if deadman_s.is_some() {
        "Close anyway"
    } else {
        "Leave it running"
    };
    (body, close)
}

/// The question asked when the window is closed with a mission running, or after a stop the robot
/// did not confirm.
fn close_dialog(ctx: &egui::Context, failed: bool, deadman_s: Option<f64>) -> Option<CloseChoice> {
    let (body, close) = close_words(failed, deadman_s);
    let mut choice = None;
    let modal = egui::Modal::new(egui::Id::new("nervros_close")).show(ctx, |ui| {
        theme::apply(ui);
        ui.set_max_width(400.0);
        if failed {
            ui.label(
                RichText::new("The robot did not confirm the stop")
                    .strong()
                    .size(16.0)
                    .color(theme::bad()),
            );
        } else {
            ui.label(RichText::new("The robot is at work").strong().size(16.0));
        }
        ui.add_space(6.0);
        ui.label(body.as_str());
        ui.add_space(10.0);
        ui.horizontal(|ui| {
            let stop = egui::Button::new(RichText::new("Stop it and close").color(Color32::WHITE))
                .fill(theme::STOP);
            if ui.add(stop).clicked() {
                choice = Some(CloseChoice::StopAndClose);
            }
            if ui.add(kit::quiet(close)).clicked() {
                choice = Some(CloseChoice::JustClose);
            }
            if ui.add(kit::quiet("Cancel")).clicked() {
                choice = Some(CloseChoice::Cancel);
            }
        });
    });
    if modal.should_close() && choice.is_none() {
        choice = Some(CloseChoice::Cancel);
    }
    choice
}

/// A panel's frame: its own surface with rounded corners, `left` and `right` of it left free.
fn panel_frame(left: i8, right: i8) -> Frame {
    Frame::new()
        .fill(theme::pan())
        .stroke(egui::Stroke::new(1.0, theme::line()))
        .corner_radius(theme::RADIUS)
        .outer_margin(Margin {
            left,
            right,
            top: 0,
            bottom: 0,
        })
}

/// Gives the viewer, which draws square, the corners and the edge of the other panels.
fn round_off(ui: &egui::Ui, area: egui::Rect) {
    let corners = egui::CornerRadius::same(theme::RADIUS);
    let painter = ui.painter();
    // Wide enough to cover the corner a square has past a round one.
    let around = egui::Stroke::new(5.0, theme::gap());
    let outside = egui::StrokeKind::Outside;
    painter.rect_stroke(area, corners, around, outside);
    let edge = egui::Stroke::new(1.0, theme::line());
    painter.rect_stroke(area, corners, edge, egui::StrokeKind::Inside);
}

/// The app.
pub struct Gui {
    viewer: re_viewer::App,
    agent: Agent,
    events: broadcast::Receiver<Event>,
    live: SharedLive,
    log_path: PathBuf,
    /// Earlier sessions for the Agent tab, and when they were listed.
    sessions: Option<(Instant, Vec<crate::sessions::SessionInfo>)>,
    /// What the listing has read of them.
    listing: crate::sessions::Listing,
    chat: Chat,
    timeline: events::Events,
    input: String,
    history: Vec<String>,
    history_pos: Option<usize>,
    tab: Tab,
    /// The tab a request to approve took the dock from, to go back to once it is answered.
    tab_before_approval: Option<Tab>,
    /// When a request switched the dock to its Approvals tab.
    approvals_shown: Option<std::time::Instant>,
    dock_open: bool,
    recheck: tokio::sync::mpsc::UnboundedSender<()>,
    /// Set by the viewer on the UI thread when the selection changes.
    picked: Rc<RefCell<Option<Picked>>>,
    /// The verdict pin clicked last, by its number, until its page opens.
    pin: Rc<RefCell<Option<usize>>>,
    closing: Closing,
    /// Stops of the robot sent and not yet answered, and when the last went: the Stop button
    /// says "Stopping" meanwhile, and closing waits for every answer.
    stops_unanswered: u32,
    stop_sent: Option<std::time::Instant>,
    bridge: nervros_viz::Bridge,
    /// The world editor, when the profile names one; its tab shows it in place of the viewer.
    editor: Option<crate::editor::WorldEditor>,
    /// The run and object whose page the 3D view shows beside it, while one is open.
    focused: Option<String>,
    /// Ctrl+K, and the commands it lists.
    palette: palette::Palette,
    commands: Vec<palette::Entry>,
    toasts: Toasts,
    /// Moves the viewer's time cursor.
    viewer_commands: re_viewer::CommandSender,
    /// The earlier moment the 3D view is paused at, if it is not following the newest data.
    viewing: Option<SystemTime>,
    /// Which of the names offered after an `@` the arrows are at.
    naming: usize,
    /// The strip under the views: what it shows, and whether it is there.
    strip: strip::Tab,
    strip_open: bool,
    /// Until when a plot that was asked for keeps the strip from a mission.
    plots_until: Option<Instant>,
    /// What the topic list is searched for.
    topic_search: strip::TopicSearch,
    looks: looks::Looks,
    /// When the window opened: the time bar's left end.
    began: SystemTime,
    ctx: egui::Context,
    settings: Keeper,
    /// Presenter mode: larger, and without ids, costs and logs. Never kept: a window opened for
    /// work must not open like this.
    presenting: bool,
    caller: Caller,
    /// Set as the window itself selects something in the viewer, which is then no click.
    lit: Rc<std::cell::Cell<bool>>,
    /// The last click in the views was on a camera's picture.
    camera_clicked: Rc<std::cell::Cell<bool>>,
    /// The picture being drawn on, while something is pointed at.
    pointing: Option<pointing::Pointing>,
    screens: screens::Screens,
    robots: robots::Robots,
    /// Frames until the 3D view is framed anew, after the panes changed their sizes.
    reframe: u8,
    framing: framing::Framing,
    /// How long the last frames took: all of each, and what of it was the viewer's, ms.
    frames: bars::Meter,
    /// Driving by hand, when the profile names the executor's teleop.
    drive: Option<crate::robot::Drive>,
    /// Push-to-talk, when the profile names a speech node.
    talk: Option<crate::talk::Talk>,
    /// The mission ledger's lists, for the Mission tab.
    records: crate::history::History,
    /// Images waiting to go with the next message.
    attachments: crate::attach::Attachments,
    /// The proposed fixes as the window keeps them: the one being accepted, and records since.
    fixes: agent_tab::Fixes,
    /// The review's tab and pages, when the profile has `[review]`.
    review: Option<crate::review::ReviewView>,
}

impl Gui {
    /// The centre of the window: an object's page with its model beside it, the site report, the
    /// world editor, or the viewer; returns what the operator did on a page.
    fn centre(
        &mut self,
        ui: &mut egui::Ui,
        frame: &mut eframe::Frame,
        reviewing: bool,
    ) -> Vec<Action> {
        // An object's page has its model beside it, the review's marks on it, in the 3D view.
        let paged = self
            .review
            .as_ref()
            .and_then(crate::review::ReviewView::paged);
        if paged != self.focused {
            let focus = self
                .review
                .as_ref()
                .and_then(crate::review::ReviewView::focus);
            self.bridge.focus(paged.as_ref().and(focus.as_ref()));
            self.focused = paged;
        }
        let mut actions = Vec::new();
        let editing = self.tab == Tab::Editor;
        match (&mut self.editor, editing, &mut self.review) {
            (_, _, Some(review)) if reviewing && self.focused.is_some() => {
                // The object on its model across the top, its page scrolling below.
                let height = ui.available_height();
                egui::Panel::top("review_model")
                    .default_size(height * 0.45)
                    .size_range(220.0..=(height * 0.75).max(240.0))
                    .show(ui, |ui| eframe::App::ui(&mut self.viewer, ui, frame));
                egui::CentralPanel::no_frame().show(ui, |ui| {
                    review.page(ui, &mut actions);
                });
            }
            (_, _, Some(review)) if reviewing => {
                egui::CentralPanel::no_frame().show(ui, |ui| {
                    review.page(ui, &mut actions);
                });
            }
            (Some(editor), true, _) => {
                egui::CentralPanel::no_frame().show(ui, |ui| editor.canvas(ui));
            }
            _ if self.pointing.is_some() => self.pointing_view(ui),
            _ => {
                if self.strip_open {
                    egui::Panel::bottom("nervros_strip")
                        .resizable(true)
                        .default_size(strip::HEIGHT)
                        .size_range(strip::HEIGHTS)
                        .show_separator_line(false)
                        .frame(Frame::new().fill(theme::pan()))
                        .show(ui, |ui| {
                            theme::apply(ui);
                            self.strip(ui);
                        });
                } else {
                    self.bridge.topics.open(false);
                }
                let area = ui.available_rect_before_wrap();
                self.bridge.sized(area.size().into());
                if !self.bridge.walled() {
                    self.keep_framed(ui, area);
                }
                let began = Instant::now();
                eframe::App::ui(&mut self.viewer, ui, frame);
                self.frames.viewer(began.elapsed());
                self.wall_on_double_click(ui);
            }
        }
        actions
    }

    /// Sets up the viewer and the tasks that keep the window current, around a running agent.
    ///
    /// # Errors
    ///
    /// The renderer could not be set up.
    #[expect(clippy::too_many_lines, reason = "each part of the window set up once")]
    pub fn start(
        main_thread: re_viewer::MainThreadToken,
        cc: &eframe::CreationContext<'_>,
        agent: Agent,
        events: tokio::sync::broadcast::Receiver<Event>,
        feed: ViewerFeed,
        runtime: tokio::runtime::Handle,
        log_path: PathBuf,
    ) -> Result<Self, Box<dyn std::error::Error + Send + Sync>> {
        re_viewer::customize_eframe_and_setup_renderer(cc)?;
        theme::install(&cc.egui_ctx);
        let mut startup = re_viewer::StartupOptions {
            hide_welcome_screen: true,
            expect_data_soon: Some(true),
            // Tests must neither load nor overwrite the layout a user saved.
            persist_state: !cfg!(test),
            ..re_viewer::StartupOptions::default()
        };
        // A click on an object or a room offers what the agent can do with it.
        let picked = Rc::new(RefCell::new(None));
        let pin = Rc::new(RefCell::new(None));
        let (lit, camera_clicked) = (Rc::<std::cell::Cell<bool>>::default(), Rc::default());
        startup.on_event = Some(on_select(
            Rc::clone(&picked),
            Rc::clone(&pin),
            (Rc::clone(&lit), Rc::clone(&camera_clicked)),
        ));
        // Our own top bar replaces the viewer's, and its side panels stay shut: the app is the
        // interface, and Reset layout brings back any view closed by mistake.
        let panels = &mut startup.panel_state_overrides;
        panels.top = Some(PanelState::Hidden);
        panels.blueprint = Some(PanelState::Collapsed);
        panels.selection = Some(PanelState::Collapsed);
        panels.time = Some(PanelState::Hidden);
        let editor = agent.editor.clone().map(|client| {
            crate::editor::WorldEditor::new(client, Arc::clone(&agent.robot), runtime.clone())
        });
        let drive =
            crate::robot::Drive::new(&agent.profile, Arc::clone(&agent.robot), runtime.clone());
        let talk =
            crate::talk::Talk::new(&agent.profile, Arc::clone(&agent.robot), runtime.clone());
        let mut review = crate::review::ReviewView::new(&agent.profile);
        if let Some(review) = &mut review {
            review.watch_found(Arc::clone(&agent.robot), &runtime);
        }
        let handle = runtime.clone();
        let (viewer_commands, receiver) = re_viewer::command_channel();
        let mut viewer = re_viewer::App::with_commands(
            main_thread,
            re_viewer::build_info(),
            if cfg!(test) {
                re_viewer::AppEnvironment::Test
            } else {
                re_viewer::AppEnvironment::Custom("NervROS".to_owned())
            },
            startup,
            cc,
            None,
            re_viewer::AsyncRuntimeHandle::new_native(runtime),
            re_viewer::register_text_log_receiver(),
            (viewer_commands.clone(), receiver),
        );
        viewer.app_options_mut().memory_limit = feed.memory_limit;
        viewer.add_log_receiver(feed.input);
        // A test must neither read nor change what the operator's window keeps.
        let state = (!cfg!(test)).then(nervros_core::app::state_dir);
        let settings = Keeper::open(state.as_ref().map(|s| s.join("window.json")));
        let robots = robots::Robots::new(
            state.as_ref().map(|s| s.join("robots")),
            &cc.egui_ctx,
            &handle,
        );
        let live = Arc::new(Mutex::new(Live::default()));
        let recheck = watch(&agent, &live, &cc.egui_ctx);
        let chat = opening_chat(&agent);
        let agent_snapshots = Arc::clone(&agent.snapshots);
        for (layer, on) in [
            (nervros_viz::GHOST_LAYER, settings.now.ghost),
            (nervros_viz::BESIDE_LAYER, settings.now.beside),
        ] {
            feed.bridge.layers.set(layer, on);
        }
        for drawn in &settings.now.topics {
            if feed.bridge.layers.of_topic(&drawn.topic).is_none()
                && feed.bridge.draw(&drawn.topic, &drawn.msg_type)
                && !drawn.shown
            {
                feed.bridge.draw(&drawn.topic, &drawn.msg_type);
            }
        }
        // The window's keys are its own: the zoom is kept with its settings.
        cc.egui_ctx.options_mut(|o| o.zoom_with_keyboard = false);
        Ok(Self {
            viewer,
            agent,
            events,
            live,
            log_path,
            sessions: None,
            listing: crate::sessions::Listing::default(),
            chat,
            timeline: events::Events::default(),
            input: String::new(),
            history: Vec::new(),
            history_pos: None,
            // A request to approve opens its tab; until then the plan and past missions.
            tab: Tab::Mission,
            tab_before_approval: None,
            approvals_shown: None,
            dock_open: true,
            recheck,
            picked,
            pin,
            closing: Closing::Open,
            stops_unanswered: 0,
            stop_sent: None,
            bridge: feed.bridge,
            editor,
            focused: None,
            palette: palette::Palette::default(),
            commands: palette::entries(),
            toasts: Toasts::default(),
            viewer_commands,
            viewing: None,
            naming: 0,
            strip: strip::Tab::Plots,
            strip_open: true,
            plots_until: None,
            topic_search: strip::TopicSearch::default(),
            looks: looks::Looks::default(),
            began: SystemTime::now(),
            ctx: cc.egui_ctx.clone(),
            settings,
            presenting: false,
            caller: Caller::new(state.clone()),
            lit,
            camera_clicked,
            pointing: None,
            screens: screens::Screens::default(),
            robots,
            reframe: 0,
            framing: framing::Framing::default(),
            frames: bars::Meter::default(),
            drive,
            talk,
            records: crate::history::History::default(),
            attachments: crate::attach::Attachments::new(Arc::clone(&agent_snapshots)),
            fixes: agent_tab::Fixes::default(),
            review,
        })
    }

    /// Whether a mission runs: by the session's events, which cover the steps NervROS runs
    /// itself, or by the executor, which also knows one another session started.
    fn mission_running(&self) -> bool {
        self.chat
            .latest_plan()
            .is_some_and(crate::chat::PlanCard::running)
            || self
                .live()
                .executor
                .as_ref()
                .and_then(|s| s["mission_id"].as_str())
                .is_some_and(|id| !id.is_empty())
    }

    /// Whether a program or a search runs.
    fn job_running(&self) -> bool {
        self.agent
            .jobs
            .list()
            .iter()
            .any(|j| j.state == JobState::Running)
    }

    /// Whether the running mission is paused, or waits to pause once a pick or place ends.
    fn mission_paused(&self) -> bool {
        self.chat
            .latest_plan()
            .is_some_and(crate::chat::PlanCard::paused)
            || (self.mission_running()
                && self
                    .live()
                    .executor
                    .as_ref()
                    .and_then(|s| s["paused"].as_bool())
                    .unwrap_or(false))
    }

    /// Pauses the running mission, or lets it go on; the executor's answer comes back as a
    /// notice in the chat.
    fn pause(&self, on: bool, reason: &'static str) {
        if let Some(missions) = self.agent.missions.clone() {
            // Detached: the pause ends with its call to the executor, which its timeout bounds.
            tokio::spawn(async move { missions.pause(on, reason).await });
        }
    }

    /// Closing the window with a mission or a job running asks first: the job would end, and the
    /// mission go on unwatched or be stopped by the executor's deadman.
    fn guard_close(&mut self, ctx: &egui::Context) {
        if ctx.input(|i| i.viewport().close_requested()) {
            let cancel;
            let working = self.mission_running() || self.job_running();
            (cancel, self.closing) = on_close(self.closing, working);
            if cancel {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            }
        }
        match self.closing {
            Closing::Asking | Closing::StopFailed => {
                let deadman = self.agent.missions.as_ref().and_then(|m| m.deadman_s());
                match close_dialog(ctx, self.closing == Closing::StopFailed, deadman) {
                    Some(CloseChoice::StopAndClose) => {
                        self.send(Command::StopMission);
                        self.closing = Closing::Stopping(std::time::Instant::now());
                    }
                    Some(CloseChoice::JustClose) => {
                        self.closing = Closing::Allowed;
                        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                    }
                    Some(CloseChoice::Cancel) => self.closing = Closing::Open,
                    None => {}
                }
            }
            // No answer at all is no confirmation either.
            Closing::Stopping(since) if since.elapsed() >= STOP_BEFORE_CLOSE => {
                self.closing = Closing::StopFailed;
            }
            Closing::Stopping(_) => ctx.request_repaint_after(Duration::from_millis(200)),
            Closing::Allowed => ctx.send_viewport_cmd(egui::ViewportCommand::Close),
            Closing::Open => {}
        }
    }

    fn live(&self) -> std::sync::MutexGuard<'_, Live> {
        lock(&self.live)
    }

    fn drain_events(&mut self) {
        loop {
            match self.events.try_recv() {
                Ok(e) => {
                    self.chat.apply(&e);
                    if let (Event::Review { event }, Some(review)) = (&e, &mut self.review)
                        && matches!(
                            **event,
                            nervros_core::review::store::ReviewEvent::Finished { .. }
                        )
                    {
                        review.refresh(true);
                    }
                    if let Event::Open {
                        approvals,
                        questions,
                        turn,
                    } = &e
                    {
                        self.chat.reopen(approvals, questions, *turn);
                        if !self.agent.missions.as_ref().is_some_and(|m| m.busy()) {
                            self.chat.end_unheard();
                        }
                    }
                    self.strip_follows(&e);
                    if let Event::Snapshot { id, .. } = &e {
                        let pose = self.live().pose;
                        self.looks.came(id, pose);
                    }
                    self.toast(&e);
                    self.call(&e);
                    self.settle_fix(&e);
                    // Closed only once the robot has answered every stop sent, the last answer
                    // deciding; a failed one asks again.
                    if let Event::Stopped { ok, .. } = &e {
                        self.stops_unanswered = self.stops_unanswered.saturating_sub(1);
                        if matches!(self.closing, Closing::Stopping(_))
                            && self.stops_unanswered == 0
                        {
                            self.closing = if *ok {
                                Closing::Allowed
                            } else {
                                Closing::StopFailed
                            };
                        }
                    }
                    self.timeline.push(&e);
                    if matches!(e, Event::ApprovalRequested { .. }) && self.tab != Tab::Approvals {
                        self.tab_before_approval = Some(self.tab);
                        self.tab = Tab::Approvals;
                        self.approvals_shown = Some(std::time::Instant::now());
                    }
                }
                // Missed events are asked for again: what is open now, as cards and the spinner.
                // A missed stop answer cannot be counted, so the count starts over.
                Err(broadcast::error::TryRecvError::Lagged(n)) => {
                    self.stops_unanswered = 0;
                    self.chat.items.push(crate::chat::Item::Notice(format!(
                        "The window missed {n} events; it asks the session what is open"
                    )));
                    self.agent.session.send(Command::Resync);
                }
                Err(_) => break,
            }
        }
        if self.chat.pending().count() == 0
            && let Some(tab) = self.tab_before_approval.take()
            && self.tab == Tab::Approvals
        {
            self.tab = tab;
        }
    }

    /// A finished mission or job gets a toast, and so does an alert or an incident with news in
    /// it: the operator may be looking at the viewer or away.
    fn toast(&mut self, e: &Event) {
        if let Event::Alert { alert } = e {
            let kind = if alert.severity == nervros_core::alerts::Severity::Info {
                Kind::Info
            } else {
                Kind::Failure
            };
            self.toasts.add(
                kind,
                format!("{}: {}", crate::chat::capitalise(&alert.name), alert.text),
            );
            return;
        }
        if let Event::Incident { incident } = e {
            let text = match incident.causes.first() {
                Some(c) => Some(format!(
                    "{}: likely {}. The Doctor tab has why",
                    incident.id, c.title
                )),
                // A failed mission has its own toast, and the reply answers who asked; anything
                // else is news.
                None if !matches!(
                    incident.kind,
                    nervros_core::incident::Kind::MissionFailed
                        | nervros_core::incident::Kind::Asked
                ) =>
                {
                    Some(format!("{}: {}", incident.id, incident.trigger))
                }
                None => None,
            };
            if let Some(text) = text {
                self.toasts.add(Kind::Failure, text);
            }
            return;
        }
        if let Event::JobFinished { job } = e {
            let kind = match job.state {
                JobState::Done => Kind::Success,
                JobState::Failed => Kind::Failure,
                JobState::Stopped | JobState::TimedOut | JobState::Running => Kind::Info,
            };
            let ended = format!(
                "The {} {} {}",
                job.kind.as_str(),
                job.name,
                job.state.as_str()
            );
            self.toasts.add(
                kind,
                if job.summary.is_empty() {
                    ended
                } else {
                    format!("{ended}: {}", crate::chat::readable(&job.summary))
                },
            );
            return;
        }
        let Event::MissionFinished {
            id,
            outcome,
            failed_step,
            reason,
            elapsed_s,
            by_job,
            ..
        } = e
        else {
            return;
        };
        self.records.stale();
        // The job's own toast says how it went.
        if *by_job {
            return;
        }
        let what = self.chat.intent_of_mission(id).unwrap_or("the mission");
        let (kind, text) = match outcome {
            Outcome::Success => (Kind::Success, format!("Done: {what} in {elapsed_s:.0} s")),
            Outcome::Canceled => (Kind::Info, format!("Stopped: {what}")),
            _ if failed_step.is_empty() => (Kind::Failure, format!("{outcome}: {what}: {reason}")),
            _ => (
                Kind::Failure,
                format!("{outcome}: {what} at {failed_step}: {reason}"),
            ),
        };
        self.toasts.add(kind, text);
    }

    /// Calls the operator when it waits for them, when something failed, and when a mission is
    /// done.
    fn call(&self, e: &Event) {
        let (why, words) = match e {
            Event::ApprovalRequested { .. } => {
                (Call::Waits, "It waits for your approval".to_owned())
            }
            Event::Asked { question, .. } => (Call::Waits, question.text.clone()),
            Event::MissionFinished {
                outcome, reason, ..
            } => match outcome {
                Outcome::Success => (Call::Done, "The mission is done".to_owned()),
                Outcome::Canceled => return,
                _ => (Call::Failed, format!("The mission failed: {reason}")),
            },
            Event::Alert { alert } if alert.severity != nervros_core::alerts::Severity::Info => {
                (Call::Failed, format!("{}: {}", alert.name, alert.text))
            }
            _ => return,
        };
        let now = &self.settings.now;
        self.caller
            .call(&self.ctx, why, &words, (now.sound, now.notice));
    }

    /// The bubble appears when the session starts the turn, so a message it turns away shows
    /// only as its notice. A plain order to stop stops the robot without a model, and a `/name`
    /// runs that command instead.
    fn say(&mut self, text: &str, typed: bool) {
        self.history.push(text.to_owned());
        self.history_pos = None;
        if nervros_core::session::is_stop_word(text) {
            self.send(Command::StopMission);
            return;
        }
        // Only on a mission that can take it: otherwise "wait" or "go on" is for the model, and a
        // plain "pause" for the executor, which says what there is to pause.
        if let Some(on) = nervros_core::session::pause_word(text)
            && (self
                .agent
                .missions
                .as_ref()
                .and_then(|m| m.pause_order(text))
                == Some(on)
                || nervros_core::session::only_pause_word(text))
        {
            self.pause(on, "chat");
            return;
        }
        if text.starts_with('/') {
            if let Some(cmd) = palette::slash(&self.commands, text).cloned() {
                self.run(cmd);
                return;
            }
            // A lone unknown `/word` is a mistyped command; a sentence such as "/scan has no
            // data" or a ROS name with parts is for the agent.
            if !text.trim().contains(char::is_whitespace) && text.matches('/').count() == 1 {
                self.chat.items.push(crate::chat::Item::Notice(format!(
                    "No command {text}; Ctrl+K lists them"
                )));
                return;
            }
        }
        let picked = self.picked.borrow().clone();
        let meant = picked
            .filter(|_| typed)
            .and_then(|p| pointing::meant(text, &self.picked_name(&p).0));
        let (text, shown) = self.attachments.send(meant.as_deref().unwrap_or(text));
        let handle = self.agent.session.handle();
        for image in shown {
            handle.emit(image);
        }
        // Only the operator's own words answer what waits for them.
        self.agent.session.send(if typed {
            Command::User(text)
        } else {
            Command::Begin(text)
        });
    }

    /// Runs a palette or slash command.
    fn run(&mut self, cmd: Cmd) {
        match cmd {
            Cmd::Say(text) => self.say(text, false),
            Cmd::Send(c) => self.send(c),
            Cmd::Tab(tab) => self.open_tab(tab),
            Cmd::Doctor => {
                self.open_tab(Tab::Doctor);
                self.live().checks = None;
                let _ = self.recheck.send(());
            }
            Cmd::Dock => self.dock_open = !self.dock_open,
            Cmd::ResetLayout => self.views_back(),
            Cmd::Follow => self.follow_robot(!self.bridge.following()),
            Cmd::EditWorld => {
                let to = if self.tab == Tab::Editor {
                    Tab::World
                } else {
                    Tab::Editor
                };
                if self.editor.is_some() {
                    self.open_tab(to);
                }
            }
            Cmd::Live => self.follow_live(),
            Cmd::Turn(turn) => self.turn(turn),
            Cmd::Strip(tab) => self.open_strip(tab),
            Cmd::Pause(on) => self.pause(on, "chat"),
        }
    }

    /// Pauses the 3D view at `at`, where the robot was and what the world model held then.
    fn show_at(&mut self, at: SystemTime) {
        let ns = at
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| i64::try_from(d.as_nanos()).unwrap_or(i64::MAX));
        self.time_commands(vec![
            TimeControlCommand::SetActiveTimeline(TimelineName::log_time()),
            TimeControlCommand::Pause,
            TimeControlCommand::SetTime(TimeReal::from(ns)),
        ]);
        self.viewing = Some(at);
        self.chat.seek(at);
    }

    /// A double click on a camera's picture shows every camera large, and another the world again.
    fn wall_on_double_click(&self, ui: &egui::Ui) {
        let twice = ui.input(|i| {
            let primary = egui::PointerButton::Primary;
            i.pointer.button_double_clicked(primary) && i.pointer.interact_pos().is_some()
        });
        let over = ui
            .ctx()
            .pointer_interact_pos()
            .is_some_and(|p| ui.max_rect().contains(p));
        if twice && over && (self.bridge.walled() || self.camera_clicked.get()) {
            self.bridge.wall(!self.bridge.walled());
        }
    }

    fn follow_live(&mut self) {
        self.time_commands(vec![TimeControlCommand::MoveEndAndFollow]);
        self.viewing = None;
    }

    fn time_commands(&self, time_commands: Vec<TimeControlCommand>) {
        if let Some(store_id) = self.viewer.active_recording_id().cloned() {
            self.viewer_commands
                .send_system(re_viewer::SystemCommand::TimeControlCommands {
                    store_id,
                    time_commands,
                });
        }
    }

    fn act(&mut self, ctx: &egui::Context, actions: Vec<Action>) {
        let pin = self.pin.borrow_mut().take();
        if let Some(k) = pin
            && let Some(review) = &mut self.review
            && let Some((run, id)) = review.pinned(k)
        {
            review.open_in(&run, &id);
        }
        for a in actions {
            match a {
                Action::Send(c) => {
                    if let Command::Edit { id, .. } = &c {
                        self.chat.edit_sent(*id);
                    }
                    self.send(c);
                }
                Action::Say(text) => self.say(&text, true),
                Action::Begin(text) => self.say(&text, false),
                Action::Prefill(text) => {
                    self.input = text;
                    composer::cursor_to_end(ctx, &self.input);
                    ctx.memory_mut(|m| m.request_focus(egui::Id::new(COMPOSER)));
                }
                Action::ShowAt(at) => self.show_at(at),
                Action::Pause(on) => self.pause(on, "button"),
                Action::StopJob(id) => {
                    self.agent.jobs.stop(&id);
                }
                Action::OpenReview(run, id) => {
                    if let Some(review) = &mut self.review {
                        review.open_in(&run, &id);
                    }
                }
            }
        }
    }

    fn keys(&mut self, ctx: &egui::Context) {
        let working = self.chat.turn.is_some();
        if ctx.input_mut(|i| i.consume_key(Modifiers::COMMAND, Key::K)) {
            self.palette.toggle();
        }
        // Esc in another text field, such as a plan's argument on its card, leaves the field: as
        // a stop it would also turn down the plan being edited.
        let elsewhere = ctx
            .memory(egui::Memory::focused)
            .is_some_and(|f| f != egui::Id::new(COMPOSER));
        let (esc, stop, tab) = ctx.input_mut(|i| {
            let esc = working && !elsewhere && i.consume_key(Modifiers::NONE, Key::Escape);
            let stop = i.consume_key(Modifiers::CTRL | Modifiers::SHIFT, Key::S);
            // Ctrl+1 to Ctrl+0, a key a tab in the bar's order.
            let keys = [
                Key::Num1,
                Key::Num2,
                Key::Num3,
                Key::Num4,
                Key::Num5,
                Key::Num6,
                Key::Num7,
                Key::Num8,
                Key::Num9,
                Key::Num0,
            ];
            let tab = keys.iter().position(|k| i.consume_key(Modifiers::CTRL, *k));
            (esc, stop, tab)
        });
        if esc {
            self.agent.session.send(Command::StopGeneration);
        }
        if stop {
            self.send(Command::StopMission);
        }
        if let Some(turn) = view_menu::pressed(ctx) {
            self.turn(turn);
        }
        if let Some(tab) = tab.and_then(|n| self.tabs().nth(n)) {
            self.open_tab(tab);
        }
    }

    /// Shows a tab, and the right side with it.
    pub(crate) fn open_tab(&mut self, tab: Tab) {
        self.tab = tab;
        self.dock_open = true;
    }

    /// Sends `c` to the session, counting a stop of the robot until the robot answers it.
    pub(crate) fn send(&mut self, c: Command) {
        if matches!(c, Command::StopMission) {
            // Stops older than the session's answer window will not be answered any more.
            if !self.stopping() {
                self.stops_unanswered = 0;
            }
            self.stops_unanswered += 1;
            self.stop_sent = Some(std::time::Instant::now());
        }
        self.agent.session.send(c);
    }

    /// Whether the dock's Approve takes a click: not in the first moments after a request
    /// switched the dock to it, when a press was aimed at the tab it showed before.
    fn approvals_settled(&self, ctx: &egui::Context) -> bool {
        let left = self
            .approvals_shown
            .map_or(Duration::ZERO, |t| SETTLE.saturating_sub(t.elapsed()));
        if !left.is_zero() {
            ctx.request_repaint_after(left);
        }
        left.is_zero()
    }

    /// A stop of the robot is on its way: sent, and not answered yet.
    fn stopping(&self) -> bool {
        self.stops_unanswered > 0 && self.stop_sent.is_some_and(|t| t.elapsed() < STOP_ANSWER)
    }

    fn stop_label(&self) -> String {
        if self.stopping() {
            return "Stopping…".to_owned();
        }
        let live = self.live();
        let hands = self.agent.profile.hands();
        let held = live.executor.as_ref().and_then(|state| {
            let (hand, obj) = hands.all(state).find(|(_, obj)| !obj.is_empty())?;
            Some(format!(
                "Stop · {} keeps {}",
                in_words(hand),
                live.held(&obj)
            ))
        });
        held.unwrap_or_else(|| "Stop mission".to_owned())
    }
}

impl eframe::App for Gui {
    #[expect(clippy::too_many_lines, reason = "the panels in their order")]
    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        self.frames.begin(frame.info().cpu_usage);
        self.apply_settings(ui.ctx());
        theme::set_presenting(self.presenting);
        self.bridge.layers.plain(self.presenting);
        if self.presenting {
            let names = Arc::clone(&self.live().names);
            crate::audience::know(&names);
        }
        self.drain_events();
        // The stop key first: nothing read in the frame may hold it up.
        self.keys(ui.ctx());
        if let Some(drive) = &self.drive {
            drive.follow_arming(self.agent.guard.armed());
        }
        if self.agent.tools.iter().any(|t| t == "look") {
            self.attachments.take_dropped(ui.ctx());
        }
        self.guard_close(ui.ctx());
        ui.painter().rect_filled(ui.max_rect(), 0, theme::gap());
        // Exact: a panel grown by one crowded frame, as when a box arrives before the others have
        // given way, would never shrink back.
        egui::Panel::top("nervros_top")
            .exact_size(TOP_BAR_HEIGHT)
            .show_separator_line(false)
            .frame(
                Frame::new()
                    .fill(theme::gap())
                    .inner_margin(Margin::symmetric(theme::GAP + 2, 0)),
            )
            .show(ui, |ui| {
                theme::apply(ui);
                self.top_bar(ui);
            });
        let others = self.robots.others();
        self.robots.tell(self.told());
        if !others.is_empty() {
            egui::Panel::top("nervros_robots")
                .exact_size(robots::HEIGHT)
                .show_separator_line(false)
                .frame(
                    Frame::new()
                        .fill(theme::gap())
                        .inner_margin(Margin::symmetric(theme::GAP + 2, 0)),
                )
                .show(ui, |ui| {
                    theme::apply(ui);
                    self.robots_strip(ui, &others);
                });
        }
        if self.presenting {
            // Only the panels' lower edge: what the bar says is for who works with it.
            egui::Panel::bottom("nervros_status_none")
                .exact_size(f32::from(theme::GAP))
                .show_separator_line(false)
                .frame(Frame::new().fill(theme::gap()))
                .show(ui, |_| {});
        } else {
            self.status(ui);
        }
        let half = theme::GAP / 2;
        egui::Panel::left("nervros_chat")
            .default_size(436.0)
            .size_range(340.0..=760.0)
            .show_separator_line(false)
            .frame(panel_frame(theme::GAP, half))
            .show(ui, |ui| {
                theme::apply(ui);
                kit::within(ui, |ui| self.chat_panel(ui));
            });
        if self.dock_open {
            egui::Panel::right("nervros_dock")
                .default_size(440.0)
                .size_range(340.0..=720.0)
                .show_separator_line(false)
                .frame(panel_frame(half, theme::GAP))
                .show(ui, |ui| {
                    theme::apply(ui);
                    kit::within(ui, |ui| self.dock(ui));
                });
        }
        // An object's review page takes the 3D view's place, as the world editor does.
        let reviewing = self
            .review
            .as_ref()
            .is_some_and(crate::review::ReviewView::is_open);
        let around = Margin {
            left: half,
            right: if self.dock_open { half } else { theme::GAP },
            top: 0,
            bottom: 0,
        };
        let backing = Frame::new().fill(theme::gap()).inner_margin(around);
        let actions = egui::CentralPanel::default()
            .frame(backing)
            .show(ui, |ui| {
                let area = ui.max_rect();
                let actions = self.centre(ui, frame, reviewing);
                round_off(ui, area);
                actions
            })
            .inner;
        self.act(ui.ctx(), actions);
        let (editor, viewing) = (self.editor.is_some(), self.viewing.is_some());
        let (running, paused) = (self.mission_running(), self.mission_paused());
        let can_pause = self.chat.can_pause;
        let available = move |cmd: &Cmd| match cmd {
            Cmd::EditWorld => editor,
            Cmd::Live => viewing,
            Cmd::Pause(on) => can_pause && running && *on != paused,
            _ => true,
        };
        let commands = &self.commands;
        if let Some(cmd) = self.palette.show(ui.ctx(), commands, &available) {
            self.run(cmd);
        }
        self.toasts.show(ui.ctx());
        self.words_beside();
        self.screens(ui.ctx());
        keys::sheet(ui.ctx());
        self.frames.end();
    }

    fn logic(&mut self, ctx: &egui::Context, frame: &mut eframe::Frame) {
        self.viewer.logic(ctx, frame);
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        self.viewer.save(storage);
    }
}

#[cfg(test)]
#[path = "live_eval.rs"]
mod live_eval;

#[cfg(test)]
mod tests {
    use super::composer::{walk_to_point, walk_to_target};
    use super::live::Thing;
    use super::world::{layers_view, places_group, rooms_group, zones_group};
    use super::*;
    use egui_kittest::{Harness, SnapshotOptions};
    use nervros_ros::fake::FakeRobot;

    const PROFILE: &str = r#"
        [robot]
        name = "Unitree G1 humanoid (simulated)"
        [look]
        image = "/camera"
        detections = { topic = "/detections", type = "canopy_msgs/msg/InstanceMaskArray" }
        [world]
        rooms = { topic = "/rooms", type = "canopy_msgs/msg/RoomArray" }
        objects = { topic = "/objects", type = "canopy_msgs/msg/WorldObjectArray" }
        [models]
        file = "models.toml"
        # Long, so the approval's countdown reads the same however slowly the test runs.
        [policy]
        approval_ttl = 600
    "#;

    fn robot() -> FakeRobot {
        let (w, h) = (160u32, 90u32);
        let data: Vec<u8> = (0..w * h)
            .flat_map(|i| {
                let [x, y] = [i % w, i / w].map(|v| u8::try_from(v).unwrap_or(u8::MAX));
                [x, y, 160]
            })
            .collect();
        let frame = nervros_ros::image::Frame {
            stamp_s: 1.0,
            frame_id: "camera".to_owned(),
            width: w,
            height: h,
            encoding: "rgb8".to_owned(),
            step: w * 3,
            is_bigendian: false,
            data: data.into(),
        };
        let square = |x0: f64, y0: f64, s: f64| {
            serde_json::json!({"points": [
                {"x": x0, "y": y0, "z": 0.0}, {"x": x0 + s, "y": y0, "z": 0.0},
                {"x": x0 + s, "y": y0 + s, "z": 0.0}, {"x": x0, "y": y0 + s, "z": 0.0}]})
        };
        let object = |id: &str, name: &str, x: f64, y: f64| {
            serde_json::json!({"id": id, "label": name, "name": name, "state": 0,
                "pose": {"position": {"x": x, "y": y, "z": 0.4},
                         "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
                "size": {"x": 0.4, "y": 0.3, "z": 0.8}})
        };
        FakeRobot::new()
            .with_frame("/camera", frame)
            .with_transform("map", "base_footprint", nervros_ros::Transform::IDENTITY)
            .with_topic(
                "/rooms",
                serde_json::json!({"rooms": [
                    {"id": "R1", "name": "office", "outline": square(-3.0, -3.0, 6.0)},
                    {"id": "R2", "name": "kitchen", "outline": square(3.0, -3.0, 5.0)}]}),
            )
            .with_topic(
                "/objects",
                serde_json::json!({"objects": [object("O1", "shelf", 1.5, 1.0),
                                               object("O2", "cardboard box", 5.0, 0.5)]}),
            )
    }

    // Nothing listens on port 9; the window never calls the model here.
    const MODELS: &str = r#"
        [[provider]]
        id = "local"
        kind = "openai_compat"
        base_url = "http://127.0.0.1:9/v1"
        [[model]]
        id = "qwen3.5-9b-local"
        provider = "local"
        model = "qwen3.5-9b"
        vision = true
        tools = true
        privacy = { local = true }
        [roles]
        routine = ["qwen3.5-9b-local"]
    "#;

    #[test]
    fn a_click_names_the_object_room_or_floor_point_it_hit() {
        let at = Some([1.5, -2.0, 0.0]);
        assert_eq!(
            Picked::from_click("/world/objects/O17", at),
            Some(Picked::Object("O17".into()))
        );
        assert_eq!(
            Picked::from_click("world/rooms/R3", None),
            Some(Picked::Room("R3".into()))
        );
        assert_eq!(
            Picked::from_click("/world/map", at),
            Some(Picked::Point([1.5, -2.0]))
        );
        assert_eq!(Picked::from_click("/world/map", None), None);
        assert_eq!(Picked::from_click("/camera", at), None);
    }

    #[test]
    fn a_click_on_the_floor_walks_there_facing_the_way_it_walked() {
        let plan = walk_to_point(2.0, 1.0, Some((0.0, 1.0, 1.0)));
        assert_eq!(plan["steps"][0]["skill"], "GoToPose");
        assert_eq!(plan["steps"][0]["args"][0]["value"], "2.00;1.00;0.000");
        let here = walk_to_point(0.0, 1.0, Some((0.0, 1.0, 1.0)));
        assert_eq!(here["steps"][0]["args"][0]["value"], "0.00;1.00;1.000");
        assert_eq!(
            walk_to_target("O17", "O17 (red mug)")["steps"][0]["args"][0]["value"],
            "O17"
        );
    }

    #[test]
    fn snapshot_world_tab() {
        // Out of order, as canopy lists them: the tab shows them by number.
        let rooms = serde_json::json!({"rooms": [
            {"id": "R3", "name": "bedroom", "type": "bedroom", "floor_coverage": 0.05, "face_coverage": 0.0, "object_count": 0},
            {"id": "R1", "name": "kitchen", "type": "kitchen", "floor_coverage": 0.96, "face_coverage": 0.88, "object_count": 9},
            {"id": "R2", "name": "", "type": "living room", "floor_coverage": 0.61, "face_coverage": 0.34, "object_count": 4}
        ]});
        let zone = |name: &str, polygon: Vec<[f64; 2]>, fixed| nervros_core::zones::Zone {
            name: name.into(),
            polygon,
            rule: nervros_core::zones::Rule::KeepOut,
            fixed,
            ..nervros_core::zones::Zone::default()
        };
        let zones = [
            zone(
                "stairs",
                vec![[4.0, 0.0], [5.0, 0.0], [5.0, 2.5], [4.0, 2.5]],
                true,
            ),
            zone(
                "server rack",
                vec![[1.0, 1.0], [2.2, 1.0], [2.2, 2.0], [1.0, 2.0]],
                false,
            ),
            nervros_core::zones::Zone {
                rule: nervros_core::zones::Rule::Slow(nervros_core::zones::SpeedLimit::Percent(
                    30.0,
                )),
                ..zone(
                    "corridor",
                    vec![[0.0, 3.0], [6.0, 3.0], [6.0, 4.2], [0.0, 4.2]],
                    false,
                )
            },
            nervros_core::zones::Zone {
                rooms: "bedroom".into(),
                carrying: "kettle".into(),
                hours: nervros_core::memory::clock::Hours::read("night").ok(),
                ..zone("no kettle in bed", Vec::new(), false)
            },
        ];
        let places: Vec<nervros_core::profile::PlaceConfig> =
            serde_json::from_value(serde_json::json!([
                {"name": "start", "aliases": ["home"], "pose": {"x": 0.0, "y": 0.0}},
                {"name": "office_desk_tray", "pose": {"x": 5.139, "y": -4.385, "yaw": -1.577},
                 "near": ["tray_1"]},
            ]))
            .unwrap();
        let things = [
            ("O1", "sink", "R1"),
            ("O2", "red mug", "R1"),
            ("O3", "sofa", "R2"),
        ];
        let things = things.map(|(id, name, room)| Thing {
            at: None,
            id: id.to_owned(),
            name: name.to_owned(),
            room: room.to_owned(),
            seen_s: None,
            sightings: Some(4),
        });
        let mut harness = crate::testkit::harness(egui::vec2(420.0, 420.0), move |ui| {
            theme::apply(ui);
            Frame::new()
                .fill(theme::pan())
                .inner_margin(Margin::same(14))
                .show(ui, |ui| {
                    let mut actions = Vec::new();
                    rooms_group(ui, &rooms, &things, &mut actions);
                    zones_group(ui, &zones, &zones[..3], &mut actions);
                    places_group(ui, &places, &mut actions);
                });
        });
        harness.run();
        harness.fit_contents();
        crate::testkit::compare(&mut harness, "world", &SnapshotOptions::new());
    }

    #[test]
    fn snapshot_layers_tab() {
        let layers = nervros_viz::Layers::default();
        for (name, shown) in [
            ("Robot model", true),
            ("Detections", true),
            ("Map", true),
            ("Camera coverage", false),
            ("Rooms", true),
            ("Plan", true),
            ("Zones", true),
            ("Scan", true),
            ("Collision: slow", true),
            ("Global costmap", false),
        ] {
            layers.add(name, shown);
        }
        let config: Vec<nervros_core::profile::LayerConfig> =
            serde_json::from_value(serde_json::json!([
                {"name": "Scan", "topic": "/scan", "type": "sensor_msgs/msg/LaserScan"},
                {"name": "Collision: slow", "topic": "/collision_monitor_nervros_slow",
                 "type": "geometry_msgs/msg/PolygonStamped", "color": [243, 166, 43]},
                {"name": "Global costmap", "topic": "/global_costmap/costmap",
                 "type": "nav_msgs/msg/OccupancyGrid", "style": "costmap"},
            ]))
            .unwrap();
        let mut harness = crate::testkit::harness(egui::vec2(340.0, 520.0), move |ui| {
            theme::apply(ui);
            Frame::new()
                .fill(theme::pan())
                .inner_margin(Margin::same(14))
                .show(ui, |ui| {
                    layers_view(ui, &layers, &config);
                });
        });
        harness.run();
        harness.fit_contents();
        crate::testkit::compare(&mut harness, "layers", &SnapshotOptions::new());
    }

    #[test]
    fn a_filled_in_composer_is_typed_onto_at_its_end() {
        let ctx = egui::Context::default();
        super::composer::cursor_to_end(&ctx, "In snapshot s1, ");
        let state = egui::TextEdit::load_state(&ctx, egui::Id::new(COMPOSER));
        let at = state
            .and_then(|s| s.cursor.char_range())
            .map(|r| r.primary.index);
        assert_eq!(at, Some(egui::text::CCursor::new(16).index));
    }

    #[test]
    fn closing_with_a_mission_running_asks_first() {
        assert_eq!(on_close(Closing::Open, false), (false, Closing::Open));
        assert_eq!(on_close(Closing::Open, true), (true, Closing::Asking));
        assert_eq!(on_close(Closing::Asking, true), (true, Closing::Asking));
        let stopping = Closing::Stopping(std::time::Instant::now());
        assert_eq!(on_close(stopping, true), (true, stopping));
        assert_eq!(on_close(Closing::Allowed, true), (false, Closing::Allowed));
    }

    #[test]
    fn closing_says_whether_the_mission_runs_on() {
        // With a deadman the executor stops the mission, so the dialog must not promise it runs.
        for failed in [false, true] {
            let (body, close) = close_words(failed, Some(2.0));
            assert!(body.contains("stops the mission 2 s after"), "{body}");
            assert!(!body.contains("nobody watching"), "{body}");
            assert_eq!(close, "Close anyway");
            let (body, close) = close_words(failed, None);
            assert!(body.contains("nobody watching"), "{body}");
            assert_eq!(close, "Leave it running");
        }
    }

    #[test]
    fn snapshot_window() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("nervros.toml"), PROFILE).unwrap();
        std::fs::write(dir.path().join("models.toml"), MODELS).unwrap();
        let runtime = tokio::runtime::Runtime::new().unwrap();
        let _entered = runtime.enter();
        let robot: Arc<dyn nervros_ros::RobotPort> = Arc::new(robot());
        let profile = dir.path().join("nervros.toml");
        let agent =
            nervros_core::app::start(&profile, robot, &dir.path().join("quota.json")).unwrap();
        let note = nervros_core::memory::Note {
            text: "The kitchen door sticks.".to_owned(),
            ..Default::default()
        };
        agent.memory.kept.notebook.remember(&note, None).unwrap();
        let (rec, input) = nervros_viz::in_process().unwrap();
        let bridge = nervros_viz::spawn(
            &rec,
            &agent.robot,
            &agent.profile,
            &agent.zones,
            &agent.interfaces,
            agent.session.subscribe(),
            || {},
        );
        let handle = runtime.handle().clone();
        let mut harness = Harness::builder()
            .wgpu()
            .with_size(egui::vec2(1600.0, 960.0))
            .build_eframe(|cc| {
                let feed = ViewerFeed {
                    input,
                    bridge,
                    memory_limit: re_memory::MemoryLimit::from_bytes(1 << 30),
                };
                let log = PathBuf::from("session.ndjson");
                let token = re_viewer::MainThreadToken::i_promise_i_am_only_using_this_for_a_test();
                let events = agent.session.subscribe();
                let mut gui = Gui::start(token, cc, agent, events, feed, handle, log).unwrap();
                gui.chat = crate::chat::tests::sample();
                gui
            });
        harness.run_steps(4);
        // The bridge's first samples reach the viewer on its own tasks.
        std::thread::sleep(Duration::from_millis(1500));
        harness.run_steps(8);
        // The status bar's memory and frame-time figures differ on every run.
        let options = SnapshotOptions::new().max_failed_pixels(1500);
        crate::testkit::compare(&mut harness, "window", &options);
        // Put back, the views lie the same way again.
        harness.state_mut().run(Cmd::ResetLayout);
        harness.run_steps(8);
        crate::testkit::compare(&mut harness, "window", &options);
        // The Agent tab: sessions to resume, what it remembers, the models.
        harness.state_mut().tab = Tab::Agent;
        harness.run_steps(4);
        crate::testkit::compare(&mut harness, "window_agent", &options);
        // A small screen keeps every control.
        harness.set_size(egui::vec2(1280.0, 800.0));
        harness.state_mut().tab = Tab::Mission;
        harness.run_steps(8);
        crate::testkit::compare(&mut harness, "window_small", &options);
    }
}
