//! The Robot tab: how the robot is (able to move, what each hand holds, where it is and
//! in which room, its motors and battery when it reports them), and driving it by hand.
//!
//! Driving goes through the executor, which owns the base: it refuses while a mission runs,
//! clamps and ramps each command, and stops the base when commands pause, so a closed window or
//! a dropped link stops the robot too.

use std::borrow::Cow;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use nervros_core::mission::hands::{Hands, in_words};
use nervros_core::profile::Profile;
use nervros_ros::{Publisher, RobotPort, lock};
use rerun::external::egui::{self, Key, RichText};
use serde_json::{Value, json};

use crate::kit::{self, Boxed, Group, Tone};
use crate::{icons, theme};

/// How often a held command is sent; the executor stops the base after 0.4 s without one.
const SEND_EVERY: Duration = Duration::from_millis(100);
const SERVICE_TIMEOUT: Duration = Duration::from_secs(3);

/// Where the robot stands on the map: x, y and heading in radians.
pub type Pose = (f64, f64, f64);

/// What the tab shows, read from the robot by the window's background tasks.
#[derive(Debug, Default, Clone)]
pub struct Status {
    /// The executor's `RobotState`.
    pub state: Option<Arc<Value>>,
    /// The hands it speaks of.
    pub hands: Hands,
    pub pose: Option<Pose>,
    /// The world model's rooms message.
    pub rooms: Option<Arc<Value>>,
    /// Each object's name by id.
    pub names: Arc<HashMap<String, String>>,
    /// `sensor_msgs/msg/BatteryState`.
    pub battery: Option<Arc<Value>>,
    /// `diagnostic_msgs/msg/DiagnosticArray` with motor temperatures.
    pub motors: Option<Arc<Value>>,
    /// Whether the robot is armed: driving by hand is motion, which Observe only keeps off.
    pub armed: bool,
    /// What NervROS last saw of each of the robot's stacks (Nav2, MoveIt): a headline such as
    /// "Nav2: up", then details.
    pub stacks: Vec<Vec<String>>,
}

/// The room whose outline holds `(x, y)`.
pub fn room_at(rooms: &Value, x: f64, y: f64) -> Option<&Value> {
    rooms["rooms"]
        .as_array()?
        .iter()
        .find(|r| nervros_core::builtins::holds(&r["outline"], x, y))
}

/// The hottest motor in a diagnostics message, as `(name, °C)`; none when all read zero, as in
/// the simulator.
pub fn hottest(diagnostics: &Value) -> Option<(String, f64)> {
    diagnostics["status"]
        .as_array()?
        .iter()
        .filter_map(|s| {
            let celsius = s["values"]
                .as_array()?
                .iter()
                .find(|kv| kv["key"] == "winding_temperature_C")?["value"]
                .as_str()?
                .parse::<f64>()
                .ok()?;
            Some((s["name"].as_str()?.to_owned(), celsius))
        })
        .filter(|(_, c)| *c > 0.0)
        .max_by(|a, b| a.1.total_cmp(&b.1))
}

/// What driving by hand has reached, as the background calls report it.
#[derive(Debug, Default)]
struct Link {
    on: bool,
    busy: bool,
    note: Option<String>,
    commands: Option<Publisher>,
    /// When the executor last handed the base over: its state takes a moment to say so.
    since: Option<Instant>,
}

/// Driving the base by hand through the executor's `Teleop` service.
pub struct Drive {
    robot: Arc<dyn RobotPort>,
    service: String,
    topic: String,
    /// Full speed forward, sideways and turning.
    speed: [f64; 3],
    runtime: tokio::runtime::Handle,
    link: Arc<Mutex<Link>>,
    sent: Option<Instant>,
    slow: bool,
}

impl Drive {
    /// When the profile names the executor's teleop service and command topic.
    pub fn new(
        profile: &Profile,
        robot: Arc<dyn RobotPort>,
        runtime: tokio::runtime::Handle,
    ) -> Option<Self> {
        let mission = profile.mission.as_ref()?;
        Some(Self {
            robot,
            service: mission.teleop.clone()?,
            topic: mission.teleop_cmd.clone()?,
            speed: mission.teleop_speed,
            runtime,
            link: Arc::default(),
            sent: None,
            slow: false,
        })
    }

    fn link(&self) -> std::sync::MutexGuard<'_, Link> {
        lock(&self.link)
    }

    /// Asks the executor to hand the base over, or to take it back. Taking it back stops the
    /// commands here at once, not when the executor answers: a lost answer must not leave them
    /// streaming.
    pub fn set(&self, on: bool) {
        {
            let mut l = self.link();
            l.busy = true;
            if !on {
                l.on = false;
                l.commands = None;
            }
        }
        let (robot, link) = (Arc::clone(&self.robot), Arc::clone(&self.link));
        let (service, topic) = (self.service.clone(), self.topic.clone());
        // Detached: it ends with the call, which SERVICE_TIMEOUT bounds.
        self.runtime.spawn(async move {
            let commands = if on {
                match robot.publisher(&topic, "geometry_msgs/msg/Twist").await {
                    Ok(p) => Some(p),
                    Err(e) => {
                        let mut l = lock(&link);
                        l.busy = false;
                        l.note = Some(format!("cannot send drive commands: {e}"));
                        return;
                    }
                }
            } else {
                None
            };
            let reply = robot
                .call(
                    &service,
                    "nervros_interfaces/srv/Teleop",
                    json!({"enable": on}),
                    SERVICE_TIMEOUT,
                )
                .await;
            let mut l = lock(&link);
            l.busy = false;
            match reply {
                Ok(r) if r["ok"].as_bool() == Some(true) => {
                    l.on = on;
                    l.commands = commands;
                    l.note = None;
                    l.since = on.then(Instant::now);
                }
                Ok(r) => l.note = r["message"].as_str().map(str::to_owned),
                Err(e) => l.note = Some(e.to_string()),
            }
        });
    }

    /// Disarming hands the base back at once, whichever tab is shown.
    pub fn follow_arming(&self, armed: bool) {
        let (on, busy) = {
            let l = self.link();
            (l.on, l.busy)
        };
        if on && !busy && !armed {
            self.set(false);
        }
    }

    /// Ends driving on this side when the executor has, as after its idle limit or a stop; a
    /// state polled before it took the base over does not count.
    fn follow(&self, state: Option<&Value>) {
        let mut l = self.link();
        let settled = l
            .since
            .is_none_or(|t| t.elapsed() > nervros_core::mission::STATE_FRESH);
        if l.on && !l.busy && settled && state.and_then(|s| s["teleop"].as_bool()) == Some(false) {
            l.on = false;
            l.commands = None;
            l.note = Some("the executor ended driving: idle, a stop or a mission".to_owned());
        }
    }

    /// Sends what is held now, ten times a second while driving; nothing held sends a stop.
    fn send(&mut self, ctx: &egui::Context, held: [f64; 3]) {
        let l = self.link();
        let Some(commands) = l.commands.as_ref().filter(|_| l.on) else {
            return;
        };
        if self.sent.is_some_and(|t| t.elapsed() < SEND_EVERY) {
            ctx.request_repaint_after(SEND_EVERY);
            return;
        }
        let scale = if self.slow { 0.5 } else { 1.0 };
        let [x, y, yaw] = [0, 1, 2].map(|i| held[i] * self.speed[i] * scale);
        commands.send(json!({
            "linear": {"x": x, "y": y, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": yaw}
        }));
        drop(l);
        self.sent = Some(Instant::now());
        ctx.request_repaint_after(SEND_EVERY);
    }
}

/// The keys held now as a command: W and S forward and back, A and D turn, Q and E sideways.
/// Not the arrows, which the viewer takes to step its time cursor. None while a text field has
/// the keyboard, or with a modifier held: Ctrl+Shift+S is the stop, and Ctrl+W no step.
fn keys_held(ctx: &egui::Context) -> [f64; 3] {
    if ctx.egui_wants_keyboard_input() {
        return [0.0; 3];
    }
    ctx.input(|i| {
        if i.modifiers.any() {
            return [0.0; 3];
        }
        let axis = |plus: Key, minus: Key| {
            f64::from(i8::from(i.key_down(plus)) - i8::from(i.key_down(minus)))
        };
        [
            axis(Key::W, Key::S),
            axis(Key::Q, Key::E),
            axis(Key::A, Key::D),
        ]
    })
}

/// The tab.
pub fn tab(ui: &mut egui::Ui, status: &Status, drive: Option<&mut Drive>) {
    state_box(ui, status);
    for parts in &status.stacks {
        stack_box(ui, parts);
    }
    let group = Group::new(&icons::WALK, Tone::Good, "Drive by hand");
    group.show(ui, |ui| match drive {
        Some(drive) => drive_pad(ui, status, drive),
        None => kit::empty(
            ui,
            "The profile names no teleop service, so the window cannot drive.",
        ),
    });
}

/// How the robot is: whether it can move, and what is known of it.
fn state_box(ui: &mut egui::Ui, status: &Status) {
    let Some(state) = &status.state else {
        let title = "No word from the executor";
        Boxed::new("robot", Tone::Plain, &icons::ROBOT, title)
            .head(|h| h.about("The robot's state shows here once it runs"))
            .show(ui, |_| {});
        return;
    };
    let can_move = state["can_move"].as_bool().unwrap_or(true);
    let (tone, title, why) = if can_move {
        (Tone::Good, "Able to move", "")
    } else {
        let why = state["cannot_move_reason"].as_str();
        (Tone::Bad, "Cannot move", why.unwrap_or("it says so"))
    };
    let facts = facts(status, state);
    Boxed::new("robot", tone, &icons::ROBOT, title)
        .head(|h| h.about(why))
        .show(ui, |b| b.body(|ui| kit::facts(ui, &facts)));
}

/// What is known of the robot now, a name and a value each.
fn facts(status: &Status, state: &Value) -> Vec<(Cow<'static, str>, String)> {
    let mut facts: Vec<(Cow<'static, str>, String)> = Vec::new();
    if let Some((x, y, yaw)) = status.pose {
        let room = status
            .rooms
            .as_ref()
            .and_then(|rooms| room_at(rooms, x, y))
            .map(|r| {
                let id = r["id"].as_str().unwrap_or_default();
                let kind = r["type"].as_str().filter(|k| !k.is_empty());
                kind.map_or_else(|| format!(", in {id}"), |k| format!(", in {id} ({k})"))
            })
            .unwrap_or_default();
        facts.push((
            "Where".into(),
            format!("x {x:.2}, y {y:.2}, facing {:.0}°{room}", yaw.to_degrees()),
        ));
    }
    if let Some(tilt) = state["tilt_deg"].as_f64().filter(|t| t.is_finite()) {
        facts.push(("Tilt".into(), format!("{tilt:.0}° from upright")));
    }
    for (hand, held) in status.hands.all(state) {
        let text = if held.is_empty() {
            "free".to_owned()
        } else {
            let name = status
                .names
                .get(&held)
                .map_or_else(String::new, |n| format!(" ({n})"));
            format!("holds {held}{name}")
        };
        facts.push((crate::chat::capitalise(&in_words(hand)).into(), text));
    }
    if let Some(step) = state["mission_step"].as_str().filter(|s| !s.is_empty()) {
        facts.push(("Mission".into(), format!("running, at {step}")));
    }
    if let Some((motor, celsius)) = status.motors.as_deref().and_then(hottest) {
        facts.push(("Motors".into(), format!("hottest {motor}, {celsius:.0} °C")));
    }
    if let Some(battery) = status.battery.as_deref().and_then(battery_words) {
        facts.push(("Battery".into(), battery));
    }
    facts
}

/// The battery's charge in percent, when it tells it.
pub fn charge(battery: &Value) -> Option<f64> {
    let share = battery["percentage"].as_f64().filter(|p| p.is_finite())?;
    Some(share * 100.0)
}

/// The battery's charge and voltage, as far as it tells them.
pub fn battery_words(battery: &Value) -> Option<String> {
    let known = |k: &str| battery[k].as_f64().filter(|v| v.is_finite());
    match (known("percentage"), known("voltage")) {
        (Some(p), Some(v)) => Some(format!("{:.0} %, {v:.1} V", p * 100.0)),
        (Some(p), None) => Some(format!("{:.0} %", p * 100.0)),
        (None, Some(v)) => Some(format!("{v:.1} V")),
        (None, None) => None,
    }
}

/// A stack such as Nav2: its name and state in the header, the details below.
fn stack_box(ui: &mut egui::Ui, parts: &[String]) {
    let Some((head, details)) = parts.split_first() else {
        return;
    };
    let (name, state) = head.split_once(": ").unwrap_or((head.as_str(), ""));
    let state = state.replace('`', "");
    let tone = if state.starts_with("not heard") || state.contains("not active") {
        Tone::Warn
    } else {
        Tone::Good
    };
    let icon = if name.contains("MoveIt") {
        &icons::ARM
    } else {
        &icons::WORLD
    };
    // One word is a chip; a sentence is a line of its own.
    let short = state.len() <= 12;
    Boxed::new(("stack", name), tone, icon, name)
        .head(|h| {
            if short {
                h.chip(state, tone)
            } else {
                h.about(state)
            }
        })
        .show(ui, |b| {
            if details.is_empty() {
                return;
            }
            b.body(|ui| {
                ui.spacing_mut().item_spacing.y = 4.0;
                for detail in details {
                    let text = RichText::new(detail.replace('`', "")).size(13.0);
                    ui.add(egui::Label::new(text).wrap());
                }
            });
        });
}

fn drive_pad(ui: &mut egui::Ui, status: &Status, drive: &mut Drive) {
    drive.follow(status.state.as_deref());
    let (on, busy, note) = {
        let l = drive.link();
        (l.on, l.busy, l.note.clone())
    };
    let what = if on {
        "Hold W S to drive, A D to turn, Q E to go sideways, or hold a button."
    } else {
        "The executor takes the base while you drive: no mission runs, and the base stops when \
         commands pause."
    };
    kit::empty(ui, what);
    if let Some(note) = note {
        ui.label(RichText::new(note).size(13.0).color(theme::warn()));
    }
    let mut held = keys_held(ui.ctx());
    if on {
        let gap = 6.0;
        let each = (ui.available_width() - 2.0 * gap) / 3.0;
        for row in [
            [
                ("Q", "left", 1, 1.0),
                ("W", "forward", 0, 1.0),
                ("E", "right", 1, -1.0),
            ],
            [
                ("A", "turn left", 2, 1.0),
                ("S", "back", 0, -1.0),
                ("D", "turn right", 2, -1.0),
            ],
        ] {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = gap;
                for (key, what, axis, sign) in row {
                    // Lit while its key holds it, so what the base is told shows on screen.
                    let text = format!("{key}  {what}");
                    let button = if held[axis] * sign > 0.0 {
                        kit::primary(text)
                    } else {
                        kit::quiet(text)
                    };
                    let button = ui.add_sized([each, 32.0], button);
                    if button.is_pointer_button_down_on() {
                        held[axis] = sign;
                    }
                }
            });
        }
    }
    ui.horizontal(|ui| {
        let button = if on {
            kit::quiet("Stop driving")
        } else {
            kit::primary("Drive")
        };
        let response = ui
            .add_enabled(!busy && (on || status.armed), button)
            .on_disabled_hover_text("Arm the robot in the top bar to drive it");
        if response.clicked() {
            drive.set(!on);
        }
        let mut slow = drive.slow;
        let size = egui::vec2(140.0, 27.0);
        let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
        if kit::switch_at(ui, rect, "Half speed", &mut slow) {
            drive.slow = slow;
        }
    });
    if on && status.armed {
        drive.send(ui.ctx(), held);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_point_is_in_the_room_whose_outline_holds_it() {
        let rooms = json!({"rooms": [
            {"id": "R1", "outline": {"points": [
                {"x": 0.0, "y": 0.0}, {"x": 4.0, "y": 0.0}, {"x": 4.0, "y": 3.0}, {"x": 0.0, "y": 3.0}]}},
            {"id": "R2", "outline": {"points": [
                {"x": 4.0, "y": 0.0}, {"x": 8.0, "y": 0.0}, {"x": 6.0, "y": 3.0}]}}
        ]});
        assert_eq!(room_at(&rooms, 1.0, 1.0).unwrap()["id"], "R1");
        assert_eq!(room_at(&rooms, 6.0, 1.0).unwrap()["id"], "R2");
        assert!(room_at(&rooms, 7.5, 2.5).is_none());
    }

    #[test]
    fn the_hottest_motor_is_named_and_a_simulator_reports_none() {
        let motor = |name: &str, c: &str| json!({"name": name, "values": [{"key": "winding_temperature_C", "value": c}]});
        let real = json!({"status": [motor("left_knee", "41"), motor("right_hip_pitch", "57")]});
        assert_eq!(hottest(&real), Some(("right_hip_pitch".to_owned(), 57.0)));
        let sim = json!({"status": [motor("left_knee", "0")]});
        assert_eq!(hottest(&sim), None);
    }

    fn status() -> Status {
        let rooms = json!({"rooms": [{"id": "R1", "type": "kitchen", "outline": {"points": [
            {"x": 0.0, "y": 0.0}, {"x": 4.0, "y": 0.0}, {"x": 4.0, "y": 3.0}, {"x": 0.0, "y": 3.0}]}}]});
        Status {
            state: Some(Arc::new(
                json!({"can_move": true, "tilt_deg": 2.4, "holding_left": "",
                "holding_right": "O17", "message": "", "mission_step": "", "teleop": true}),
            )),
            hands: Hands::default(),
            pose: Some((1.2, 2.5, std::f64::consts::FRAC_PI_2)),
            rooms: Some(Arc::new(rooms)),
            names: Arc::new([("O17".to_owned(), "red mug".to_owned())].into()),
            battery: Some(Arc::new(json!({"percentage": 0.87, "voltage": 52.1}))),
            motors: Some(Arc::new(json!({"status": [{"name": "left_knee",
                "values": [{"key": "winding_temperature_C", "value": "48"}]}]}))),
            armed: true,
            stacks: vec![
                vec![
                    "Nav2: up".to_owned(),
                    "localized to ±0.05 m".to_owned(),
                    "moving the base (navigate_through_poses): 3.2 m to go, about 14 s".to_owned(),
                    "speed limit 40%".to_owned(),
                ],
                vec![
                    "MoveIt: up".to_owned(),
                    "right_arm at `tucked`".to_owned(),
                    "left_arm between named poses".to_owned(),
                    "1 obstacle in its planning scene".to_owned(),
                ],
            ],
        }
    }

    fn render(name: &str, status: Status, on: bool) {
        let runtime = tokio::runtime::Runtime::new().unwrap();
        let mut drive = Drive {
            robot: Arc::new(nervros_ros::fake::FakeRobot::new()),
            service: "/x/teleop".to_owned(),
            topic: "/x/teleop_cmd".to_owned(),
            speed: [0.5, 0.3, 0.8],
            runtime: runtime.handle().clone(),
            link: Arc::default(),
            sent: None,
            slow: false,
        };
        drive.link().on = on;
        let mut harness = crate::testkit::harness(egui::vec2(360.0, 600.0), move |ui| {
            egui::Frame::new()
                .fill(theme::pan())
                .inner_margin(egui::Margin::same(12))
                .show(ui, |ui| tab(ui, &status, Some(&mut drive)));
        });
        harness.run_steps(3);
        harness.fit_contents();
        crate::testkit::compare(&mut harness, name, &egui_kittest::SnapshotOptions::new());
    }

    #[test]
    fn snapshot_robot_tab_driving() {
        render("robot_driving", status(), true);
    }

    #[test]
    fn snapshot_robot_tab_fallen() {
        let mut fallen = status();
        fallen.state = Some(Arc::new(json!({"can_move": false,
            "cannot_move_reason": "fallen: tilted 104 degrees", "tilt_deg": 104.0,
            "holding_left": "", "holding_right": "", "message": "left hand unknown",
            "mission_step": "", "teleop": false})));
        fallen.battery = None;
        fallen.motors = None;
        fallen.stacks = vec![vec!["Nav2: not heard from".to_owned()]];
        render("robot_fallen", fallen, false);
    }
}
