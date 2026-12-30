//! The real window against the live robot and model, driven by a script as an operator drives
//! it: prompts typed into the composer and sent, approval cards approved, dock tabs, the 3D view's
//! follow mode and clicks on widgets, with PNGs where the script asks and, when asked, every frame
//! recorded for a clip.
//!
//! Ignored by default: it needs the robot's stack, the model and a profile. It approves what the
//! agent asks, so it runs only with `NERVROS_GUI_EVAL_SIM=1`, which says the robot is simulated.
//!
//! ```bash
//! NERVROS_GUI_EVAL_SIM=1 NERVROS_PROFILE=<nervros.toml> NERVROS_GUI_EVAL_OUT=<dir> \
//!   NERVROS_GUI_EVAL_SCRIPT=<file> cargo test -p nervros-gui live_eval -- --ignored --nocapture
//! ```
//!
//! `NERVROS_GUI_EVAL_MODEL=<id>` talks on that model of `models.toml` alone. The run keeps the
//! robot's files (missions, zones, programs, incidents) in `<dir>/state`.
//!
//! `NERVROS_GUI_EVAL_ROBOT=<file>,<file>` drives the window against the scripted robot these files
//! describe, as `nervros-cli eval --robot` does: no graph and no simulator, so a look at what the
//! window does with an answer takes seconds.
//!
//! A script has one step per line: a prompt, typed and sent, then waited on until the session is
//! quiet, each approval approved, or asks the operator something, which the next prompt then
//! answers; or a `:command` (see [`Step`]). Settings at its top
//! (`:follow`, `:tab`, `:edit`, `:approve`, `:speed`, `:missions`) apply before recording starts.
//! Without a script the window answers four prompts and saves each dock tab.
//!
//! `NERVROS_GUI_EVAL_VIDEO=<name>` records the script as `<name>.mkv`, every frame the window
//! renders stamped with when it rendered, `<name>.speed.json`, the playback speed the script
//! asked for each stretch, and `<name>.moments.json`, when the recording started and the stretches
//! where the pointer travels and clicks, which play at normal speed. An encoder makes the clip from
//! them: a slow frame then lasts longer instead of being written again.
//!
//! The pointer stays in the window as an operator's would: it waits in the message field, travels
//! to what a step clicks, and comes back.

use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};

use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT as _, Queryable as _};
use nervros_ros::scripted::ScriptedRobot;
use rerun::external::eframe::{egui_wgpu, wgpu};
use rerun::external::egui::{Key, Modifiers};
use rerun::external::re_viewer::SystemCommandSender as _;
use rerun::external::{egui, re_entity_db, re_log_types, re_memory, re_viewer, re_viewer_context};

use super::{COMPOSER, Gui, Picked, Tab, ViewerFeed};

const PROMPTS: [&str; 4] = [
    "What can you see right now?",
    "Where is the red mug?",
    "Turn left 90 degrees.",
    "Walk forward half a metre.",
];
/// A prompt not settled by then is a finding of its own, unless `:limit` gives longer.
const PER_PROMPT: Duration = Duration::from_mins(6);
/// Settled means quiet this long: no turn, no mission, nothing new in the chat. A mission's
/// report starts a turn of its own a moment after the mission ends.
const QUIET: Duration = Duration::from_secs(5);
/// How fast a prompt is typed, in characters a second.
const TYPING: f64 = 24.0;
/// How long a stop may take before the run goes on regardless.
const STOP_WAIT: Duration = Duration::from_secs(25);
/// A frame past this is told in the log: slower than a picture of a 30 Hz film.
const SLOW: Duration = Duration::from_millis(33);
/// How long an approval card shows before it is approved, as an operator would read it.
const READING: Duration = Duration::from_millis(2500);
/// How fast the pointer travels to what it clicks, in points a second, within the shortest and
/// longest move a hand makes.
const GLIDE: f32 = 1400.0;
const GLIDE_SECONDS: (f32, f32) = (0.35, 0.95);

/// The machine's GPU: kittest's own setup prefers a software rasterizer, for snapshots that match
/// on every machine.
fn gpu() -> egui_wgpu::WgpuSetup {
    let mut setup = egui_wgpu::WgpuSetupCreateNew::without_display_handle();
    setup.native_adapter_selector = Some(Arc::new(|adapters, _surface| {
        adapters
            .iter()
            .max_by_key(|a| match a.get_info().device_type {
                wgpu::DeviceType::DiscreteGpu => 3,
                wgpu::DeviceType::IntegratedGpu => 2,
                wgpu::DeviceType::Other | wgpu::DeviceType::VirtualGpu => 1,
                wgpu::DeviceType::Cpu => 0,
            })
            .cloned()
            .ok_or_else(|| "no graphics adapter".to_owned())
    }));
    egui_wgpu::WgpuSetup::CreateNew(setup)
}

/// One line of a script.
#[derive(Debug, Clone, PartialEq)]
enum Step {
    /// Typed into the composer and sent; the run waits until the session is quiet.
    Say(String),
    /// `:send text`: typed and sent, and the run goes on at once, as to stop what it starts.
    Send(String),
    /// `:wait 3`: seconds of window.
    Wait(Duration),
    /// `:follow on|off`: the 3D view keeps to the robot, or frames the map.
    Follow(bool),
    /// `:tab world`: a dock tab.
    Tab(Tab),
    /// `:click Go there`: the widget of that label, else the first whose label holds the text.
    Click(String),
    /// `:type text`: typed into the focused field.
    Type(String),
    /// `:key ctrl+k`: a key press, with modifiers.
    Key(Modifiers, Key),
    /// `:pick object O12`, `:pick room R3`, `:pick point 1.5 -2`: as a click in the 3D view.
    Pick(Picked),
    /// `:speed 4`: how much faster the clip plays from here.
    Speed(f64),
    /// `:shot name`: the window as `name.png`.
    Shot(String),
    /// `:edit on|off`: the world editor in place of the viewer.
    Edit(bool),
    /// `:approve on|off`: approve what the agent asks, or leave it to a `:click`.
    Approve(bool),
    /// `:missions 3`: how much faster the clip plays while a mission runs.
    Missions(f64),
    /// `:settle`: wait until the session is quiet, as after a prompt.
    Settle,
    /// `:hold W 2`: a key held down for seconds, as when driving by hand; `:hold ctrl+m 3` with
    /// its modifiers held as long; `:hold ? 1 name` also saves the window halfway.
    Hold(Modifiers, Key, Duration, Option<String>),
    /// `:drag 700 300 800 350 760 420`: the button pressed at the first point of the window,
    /// moved through the others and let go at the last, as to draw around something.
    Drag(Vec<egui::Pos2>),
    /// `:double 480 640`: a double click at that point of the window.
    Double(egui::Pos2),
    /// `:hover Label 1.5`: the pointer over the widget of that label for so long.
    Hover(String, Duration),
    /// `:walk 1164 182 1592 935 Send|Explore`: presses every button and switch in that part of the
    /// window once, but for those named, scrolling it down as it goes, and writes what each did to
    /// `walk.tsv`.
    Walk(egui::Rect, Vec<String>),
    /// `:focus Name`: the text field of that name gets the keyboard; `:focus 2`, the second.
    Focus(String),
    /// `:limit 40`: minutes a prompt may take to settle, for a long mission such as exploring.
    Limit(Duration),
    /// `:record`: the clip starts here; the steps before it set the scene, unrecorded.
    Record,
    /// `:scroll 600`: the dock scrolled down by that many points (up when negative), with the
    /// wheel, as to reach a button below its fold.
    Scroll(f32),
    /// `:scroll 600 at 640 860`: scrolled the same way with the pointer at that point of the
    /// window (points from its top left), as to read down a page beside the dock.
    ScrollAt(f32, egui::Pos2),
    /// `:talk clip.wav`: Ctrl+M held while the clip (16-bit PCM) plays on `/audio/raw`, as an
    /// operator speaking it to the speech node; the run then waits until the session is quiet.
    /// `:talk clip.wav name` also saves the window halfway through as `name.png`.
    Talk(PathBuf, Option<String>),
}

impl Step {
    #[expect(clippy::too_many_lines, reason = "one arm for each command")]
    fn parse(line: &str) -> Result<Self, String> {
        let Some(command) = line.strip_prefix(':') else {
            return Ok(Self::Say(line.to_owned()));
        };
        let (name, rest) = command.split_once(' ').unwrap_or((command, ""));
        let rest = rest.trim();
        let bad = |what: &str| format!("`{line}`: {what}");
        let on = || match rest {
            "on" => Ok(true),
            "off" => Ok(false),
            _ => Err(bad("on or off")),
        };
        match name {
            // `try_from`: a negative, NaN or endless time would panic mid-run on a live robot.
            "wait" => rest
                .parse::<f64>()
                .ok()
                .and_then(|s| Duration::try_from_secs_f64(s).ok())
                .map(Self::Wait)
                .ok_or_else(|| bad("seconds, 0 or more")),
            "follow" => on().map(Self::Follow),
            "edit" => on().map(Self::Edit),
            "approve" => on().map(Self::Approve),
            "tab" => Tab::ALL
                .iter()
                .find(|t| t.look().0.eq_ignore_ascii_case(rest))
                .map(|t| Self::Tab(*t))
                .ok_or_else(|| bad("no such tab")),
            "click" => Ok(Self::Click(rest.to_owned())),
            "type" => Ok(Self::Type(rest.to_owned())),
            "send" if !rest.is_empty() => Ok(Self::Send(rest.to_owned())),
            "key" => key(rest)
                .map(|(m, k)| Self::Key(m, k))
                .ok_or_else(|| bad("a key, as ctrl+k or Enter")),
            "pick" => pick(rest)
                .map(Self::Pick)
                .ok_or_else(|| bad("object <id>, room <id> or point <x> <y>")),
            "speed" => rest
                .parse::<f64>()
                .ok()
                .filter(|s| *s > 0.0)
                .map(Self::Speed)
                .ok_or_else(|| bad("a speed above 0")),
            "shot" if !rest.is_empty() => Ok(Self::Shot(rest.to_owned())),
            "missions" => rest
                .parse::<f64>()
                .ok()
                .filter(|s| *s > 0.0)
                .map(Self::Missions)
                .ok_or_else(|| bad("a speed above 0")),
            "settle" => Ok(Self::Settle),
            "limit" => rest
                .parse::<f64>()
                .ok()
                .filter(|m| *m > 0.0)
                .and_then(|m| Duration::try_from_secs_f64(m * 60.0).ok())
                .map(Self::Limit)
                .ok_or_else(|| bad("minutes above 0")),
            "hold" => {
                let words: Vec<&str> = rest.split_whitespace().collect();
                let held = words.first().and_then(|k| key(k)).zip(
                    words
                        .get(1)
                        .and_then(|s| s.parse::<f64>().ok())
                        .and_then(|s| Duration::try_from_secs_f64(s).ok()),
                );
                let shot = words.get(2).map(|s| (*s).to_owned());
                held.map(|((modifiers, k), held)| Self::Hold(modifiers, k, held, shot))
                    .ok_or_else(|| bad("a key and seconds, 0 or more"))
            }
            "drag" => {
                let numbers: Option<Vec<f32>> = rest
                    .split_whitespace()
                    .map(|w| w.parse::<f32>().ok().filter(|v| v.is_finite()))
                    .collect();
                numbers
                    .filter(|n| n.len() >= 4 && n.len() % 2 == 0)
                    .map(|n| n.chunks_exact(2).map(|p| egui::pos2(p[0], p[1])).collect())
                    .map(Self::Drag)
                    .ok_or_else(|| bad("two points or more, each x y"))
            }
            "double" => {
                let at: Option<Vec<f32>> = rest
                    .split_whitespace()
                    .map(|w| w.parse::<f32>().ok().filter(|v| v.is_finite()))
                    .collect();
                match at.as_deref() {
                    Some([x, y]) => Ok(Self::Double(egui::pos2(*x, *y))),
                    _ => Err(bad("a point, x y")),
                }
            }
            "hover" => {
                let (label, secs) = rest.rsplit_once(' ').unwrap_or((rest, ""));
                let secs = secs.parse::<f64>().ok();
                match secs.and_then(|s| Duration::try_from_secs_f64(s).ok()) {
                    Some(held) => Ok(Self::Hover(label.to_owned(), held)),
                    None => Err(bad("a label and seconds")),
                }
            }
            "walk" => {
                let words: Vec<&str> = rest.splitn(5, ' ').collect();
                let side = |n: usize| words.get(n)?.parse::<f32>().ok().filter(|v| v.is_finite());
                let sides = side(0).zip(side(1)).zip(side(2).zip(side(3)));
                let skip = words.get(4).copied().unwrap_or_default().split('|');
                let skip = skip
                    .map(|l| l.trim().to_owned())
                    .filter(|l| !l.is_empty())
                    .collect();
                sides
                    .map(|((x0, y0), (x1, y1))| {
                        egui::Rect::from_min_max(egui::pos2(x0, y0), egui::pos2(x1, y1))
                    })
                    .map(|area| Self::Walk(area, skip))
                    .ok_or_else(|| bad("a part of the window, x0 y0 x1 y1, then what to leave out"))
            }
            "focus" if !rest.is_empty() && rest != "0" => Ok(Self::Focus(rest.to_owned())),
            "talk" if !rest.is_empty() => {
                let (clip, shot) = rest
                    .split_once(' ')
                    .map_or((rest, None), |(c, s)| (c, Some(s.trim().to_owned())));
                Ok(Self::Talk(PathBuf::from(clip), shot))
            }
            "record" => Ok(Self::Record),
            "scroll" => {
                let number = |w: &str| w.parse::<f32>().ok().filter(|v| v.is_finite());
                match rest.split_whitespace().collect::<Vec<_>>().as_slice() {
                    [points] => number(points).map(Self::Scroll),
                    [points, "at", x, y] => number(points)
                        .zip(number(x))
                        .zip(number(y))
                        .map(|((points, x), y)| Self::ScrollAt(points, egui::pos2(x, y))),
                    _ => None,
                }
                .ok_or_else(|| bad("points to scroll, optionally then at x y in window points"))
            }
            _ => Err(bad("no such command")),
        }
    }

    /// A setting, which at the top of a script applies before recording starts.
    fn is_setting(&self) -> bool {
        matches!(
            self,
            Self::Follow(_)
                | Self::Tab(_)
                | Self::Edit(_)
                | Self::Approve(_)
                | Self::Speed(_)
                | Self::Missions(_)
                | Self::Limit(_)
        )
    }
}

/// `ctrl+k`, `shift+Enter`, `Escape`.
fn key(text: &str) -> Option<(Modifiers, Key)> {
    let mut modifiers = Modifiers::NONE;
    let mut parts: Vec<&str> = text.split('+').collect();
    let name = parts.pop()?;
    for m in parts {
        modifiers |= match m.to_ascii_lowercase().as_str() {
            "ctrl" => Modifiers::COMMAND | Modifiers::CTRL,
            "shift" => Modifiers::SHIFT,
            "alt" => Modifiers::ALT,
            _ => return None,
        };
    }
    let key = Key::from_name(name).or_else(|| Key::from_name(&name.to_ascii_uppercase()))?;
    Some((modifiers, key))
}

/// A RIFF WAV of 16-bit PCM: its channels, rate and samples.
fn wav(bytes: &[u8]) -> Option<(u8, u32, Vec<u8>)> {
    if bytes.get(..4)? != b"RIFF" || bytes.get(8..12)? != b"WAVE" {
        return None;
    }
    let (mut at, mut layout) = (12, None);
    while let Some(head) = bytes.get(at..at + 8) {
        let size = usize::try_from(u32::from_le_bytes(head[4..8].try_into().ok()?)).ok()?;
        let body = bytes.get(at + 8..at + 8 + size)?;
        match &head[..4] {
            b"fmt " => {
                let channels =
                    u8::try_from(u16::from_le_bytes(body.get(2..4)?.try_into().ok()?)).ok()?;
                let rate = u32::from_le_bytes(body.get(4..8)?.try_into().ok()?);
                let bits = u16::from_le_bytes(body.get(14..16)?.try_into().ok()?);
                layout = (bits == 16).then_some((channels, rate));
            }
            b"data" => return layout.map(|(c, r)| (c, r, body.to_vec())),
            _ => {}
        }
        // Chunks are padded to an even size.
        at += 8 + size + size % 2;
    }
    None
}

fn pick(text: &str) -> Option<Picked> {
    let words: Vec<&str> = text.split_whitespace().collect();
    match words.as_slice() {
        ["object", id] => Some(Picked::Object((*id).to_owned())),
        ["room", id] => Some(Picked::Room((*id).to_owned())),
        ["point", x, y] => Some(Picked::Point([x.parse().ok()?, y.parse().ok()?])),
        _ => None,
    }
}

/// Every frame the window renders, to `ffmpeg` stamped with when it rendered, and the playback
/// speed of each stretch.
struct Capture {
    ffmpeg: Child,
    base: PathBuf,
    started: Instant,
    /// When it started, in seconds since the Unix epoch, to line the session log up with it.
    epoch: f64,
    /// Seconds into the recording, and the speed from then on.
    speeds: Vec<(f64, f64)>,
    /// Seconds into the recording from and to which the pointer travels and clicks.
    moments: Vec<(f64, f64)>,
    frames: u64,
    last: Instant,
    slowest: Duration,
    /// Time in the window's own frames and in rendering them, over all frames.
    ui: Duration,
    render: Duration,
}

impl Capture {
    fn start(base: &Path, (width, height): (u32, u32), speed: f64) -> Option<Self> {
        let ffmpeg = Command::new("ffmpeg")
            .args([
                "-loglevel",
                "error",
                "-y",
                "-use_wallclock_as_timestamps",
                "1",
            ])
            .args(["-f", "rawvideo", "-pix_fmt", "rgba"])
            .args(["-s", &format!("{width}x{height}"), "-i", "-"])
            // Fast and close to lossless: the clip is encoded from this once the run is over.
            .args(["-c:v", "libx264", "-preset", "ultrafast", "-crf", "12"])
            .args(["-pix_fmt", "yuv444p", "-fps_mode", "passthrough"])
            .arg(base.with_extension("mkv"))
            .stdin(Stdio::piped())
            .spawn();
        match ffmpeg {
            Ok(ffmpeg) => {
                let now = Instant::now();
                let epoch = nervros_core::now_s();
                Some(Self {
                    ffmpeg,
                    base: base.to_owned(),
                    started: now,
                    epoch,
                    speeds: vec![(0.0, speed)],
                    moments: Vec::new(),
                    frames: 0,
                    last: now,
                    slowest: Duration::ZERO,
                    ui: Duration::ZERO,
                    render: Duration::ZERO,
                })
            }
            Err(e) => {
                eprintln!("no video: ffmpeg did not start: {e}");
                None
            }
        }
    }

    fn frame(&mut self, image: &image::RgbaImage) {
        let stdin = self.ffmpeg.stdin.as_mut().expect("ffmpeg's input");
        stdin
            .write_all(image.as_raw())
            .expect("ffmpeg takes the frame");
        if self.frames > 0 {
            self.slowest = self.slowest.max(self.last.elapsed());
        }
        self.last = Instant::now();
        self.frames += 1;
    }

    fn speed(&mut self, speed: f64) {
        self.speeds
            .push((self.started.elapsed().as_secs_f64(), speed));
    }

    fn finish(mut self) {
        drop(self.ffmpeg.stdin.take());
        let _ = self.ffmpeg.wait();
        let seconds = self.started.elapsed().as_secs_f64();
        let speeds: Vec<_> = self
            .speeds
            .iter()
            .map(|(at, speed)| serde_json::json!({"at": at, "speed": speed}))
            .collect();
        let moments: Vec<_> = self
            .moments
            .iter()
            .map(|(from, to)| serde_json::json!({"from": from, "to": to}))
            .collect();
        let moments = serde_json::json!({"started": self.epoch, "moments": moments});
        for (extension, value) in [
            ("speed.json", serde_json::json!(speeds)),
            ("moments.json", moments),
        ] {
            let path = self.base.with_extension(extension);
            let json = serde_json::to_string_pretty(&value).unwrap_or_default();
            if let Err(e) = std::fs::write(&path, json) {
                eprintln!("{}: {e}", path.display());
            }
        }
        #[expect(clippy::cast_precision_loss, reason = "a frame count")]
        let fps = self.frames as f64 / seconds.max(1e-3);
        let per = |d: Duration| d.as_millis() / u128::from(self.frames.max(1));
        eprintln!(
            "recorded {}: {} frames in {seconds:.0} s, {fps:.1} a second, the slowest {} ms; \
             per frame {} ms in the window, {} ms rendering",
            self.base.display(),
            self.frames,
            self.slowest.as_millis(),
            per(self.ui),
            per(self.render),
        );
    }
}

/// The window being driven, where its pictures go, and the clip being recorded, if any.
struct Run<'a> {
    harness: Harness<'a, Gui>,
    /// When the run began, and egui's clock then, s.
    clock: (Instant, f64),
    out: PathBuf,
    capture: Option<Capture>,
    approve: bool,
    /// The clip's speed, and its speed while a mission runs.
    speed: f64,
    mission_speed: Option<f64>,
    /// A mission ran at the last frame.
    in_mission: bool,
    /// How long a prompt may take to settle.
    limit: Duration,
    /// Where the pointer is.
    pointer: egui::Pos2,
    /// Steps move the pointer and click, as an operator would; the settings at the top of a
    /// script, before the window is up, act directly.
    moving: bool,
}

impl Run<'_> {
    /// One frame of the window: recorded while a clip records, else paced to some 20 a second
    /// while the agent's tasks run on the runtime's own threads.
    fn frame(&mut self) {
        let began = Instant::now();
        // The harness's own clock goes half a second a frame: no two clicks would be a double one,
        // and whatever unfolds would be open at once.
        let (start, clock) = self.clock;
        self.harness.input_mut().time = Some(clock + start.elapsed().as_secs_f64());
        self.harness.run_steps(1);
        let ui = began.elapsed();
        let running = self.harness.state().mission_running();
        if running != self.in_mission {
            self.in_mission = running;
            let speed = if running {
                self.mission_speed.unwrap_or(self.speed)
            } else {
                self.speed
            };
            if let Some(capture) = &mut self.capture {
                capture.speed(speed);
            }
        }
        match &mut self.capture {
            Some(capture) => {
                let began = Instant::now();
                if let Ok(image) = self.harness.render() {
                    let render = began.elapsed();
                    if ui + render > SLOW {
                        let at = capture.started.elapsed().as_secs_f64();
                        let (own, viewer) = self.harness.state().frames.parts();
                        eprintln!(
                            "slow frame at {at:.1} s: {} ms in the window ({own:.0} its own, \
                             {viewer:.0} the viewer's), {} ms rendering",
                            ui.as_millis(),
                            render.as_millis()
                        );
                    }
                    capture.render += render;
                    capture.ui += ui;
                    capture.frame(&image);
                }
            }
            None => std::thread::sleep(Duration::from_millis(50)),
        }
    }

    fn wait(&mut self, for_: Duration) {
        let until = Instant::now() + for_;
        while Instant::now() < until {
            self.frame();
        }
    }

    /// A key pressed or let go, its modifiers down for as long as it is: kittest's own
    /// `key_down_modifiers` lets go of them at once.
    fn hold(&mut self, modifiers: Modifiers, key: Key, down: bool) {
        if down {
            self.harness.event(egui::Event::ModifiersChanged(modifiers));
            self.harness.key_down(key);
        } else {
            self.harness.key_up(key);
            self.harness
                .event(egui::Event::ModifiersChanged(Modifiers::NONE));
        }
    }

    /// Plays a WAV clip on the speech node's microphone topics, in real time, while the talk key
    /// is held: its layout first, latched, as a microphone's is from its start. `shot` names a
    /// PNG of the window halfway through.
    fn talk(&mut self, clip: &Path, shot: Option<&str>) {
        let Some((channels, rate, pcm)) = std::fs::read(clip).ok().as_deref().and_then(wav) else {
            eprintln!("{}: not a 16-bit PCM WAV", clip.display());
            return;
        };
        let robot = Arc::clone(&self.harness.state().agent.robot);
        let info = tokio::spawn({
            let robot = Arc::clone(&robot);
            async move {
                let info = robot
                    .latched_publisher("/audio/info", "audio_common_msgs/msg/AudioInfo")
                    .await?;
                info.send(serde_json::json!({
                    "channels": channels, "sample_rate": rate,
                    "sample_format": "S16LE", "coding_format": "wave"
                }));
                // Kept until the speech node has had it: a publisher gone at once may not be.
                tokio::time::sleep(Duration::from_secs(1)).await;
                Ok::<_, nervros_ros::RosError>(info)
            }
        });
        while !info.is_finished() {
            self.frame();
        }
        let talk = (Modifiers::COMMAND | Modifiers::CTRL, Key::M);
        self.hold(talk.0, talk.1, true);
        let chunk = usize::from(channels) * 2 * usize::try_from(rate / 50).unwrap_or(320);
        let halfway = Instant::now()
            + Duration::from_millis(300)
            + Duration::from_millis(10 * u64::try_from(pcm.len() / chunk.max(2)).unwrap_or(0));
        let mut shot = shot;
        let playing = tokio::spawn(async move {
            let audio = robot
                .publisher("/audio/raw", "audio_common_msgs/msg/AudioDataStamped")
                .await?;
            // A moment of silence first, as before a word.
            tokio::time::sleep(Duration::from_millis(300)).await;
            for part in pcm.chunks(chunk.max(2)) {
                audio.send(serde_json::json!({"audio": {"data": part}}));
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
            tokio::time::sleep(Duration::from_millis(300)).await;
            Ok::<_, nervros_ros::RosError>(())
        });
        while !playing.is_finished() {
            self.frame();
            if Instant::now() >= halfway
                && let Some(name) = shot.take()
            {
                self.save(name);
            }
        }
        self.hold(talk.0, talk.1, false);
        // Finished: this returns at once.
        if let Ok(Err(e)) = tokio::runtime::Handle::current().block_on(playing) {
            eprintln!("the clip did not play: {e}");
        }
        drop(info);
    }

    /// The window as a PNG, without the pointer, as a screenshot leaves the cursor out. The steps
    /// that hide and bring back the pointer are not recorded, so the clip does not flicker.
    fn save(&mut self, name: &str) {
        self.harness.event(egui::Event::PointerGone);
        self.harness.run_steps(1);
        let image = self.harness.render();
        self.harness.event(egui::Event::PointerMoved(self.pointer));
        self.harness.run_steps(1);
        match image {
            Ok(image) => {
                let path = self.out.join(format!("{name}.png"));
                image
                    .save(&path)
                    .unwrap_or_else(|e| eprintln!("{}: {e}", path.display()));
                eprintln!("saved {}", path.display());
            }
            Err(e) => eprintln!("{name}: not rendered: {e}"),
        }
    }

    #[expect(clippy::too_many_lines, reason = "one arm for each command")]
    fn step(&mut self, step: &Step) {
        match step {
            Step::Say(text) => {
                self.send(text);
                self.settle();
            }
            Step::Send(text) => self.send(text),
            Step::Wait(d) => self.wait(*d),
            Step::Follow(on) => self.harness.state_mut().follow_robot(*on),
            Step::Tab(tab) => {
                self.harness.state_mut().dock_open = true;
                if self.moving {
                    self.frame();
                    if let Some(rect) = self.tab_button(*tab) {
                        self.click_rect(rect);
                    }
                }
                // Not clicked, or the click missed: the script still gets its tab.
                self.harness.state_mut().tab = *tab;
            }
            Step::Edit(on) => {
                let gui = self.harness.state_mut();
                if gui.editor.is_some() {
                    gui.open_tab(if *on { Tab::Editor } else { Tab::World });
                } else {
                    eprintln!("no world editor in this profile");
                }
            }
            Step::Approve(on) => self.approve = *on,
            Step::Click(label) => {
                self.click_label(label);
            }
            Step::Type(text) => self.type_text(text),
            Step::Key(modifiers, key) => self.harness.key_press_modifiers(*modifiers, *key),
            Step::Pick(picked) => match picked {
                // As a click: the viewer selects it, highlights it in 3D, and its selection
                // brings up what the agent can do with it.
                Picked::Object(id) | Picked::Room(id) => {
                    let layer = if matches!(picked, Picked::Object(_)) {
                        "objects"
                    } else {
                        "rooms"
                    };
                    let path = re_log_types::EntityPath::from(format!("world/{layer}/{id}"));
                    let item = re_viewer_context::Item::InstancePath(
                        re_entity_db::InstancePath::entity_all(path),
                    );
                    self.harness
                        .state()
                        .viewer_commands
                        .send_system(re_viewer::SystemCommand::set_selection(item));
                }
                // A point on the floor has no entity to select: the click lands where it says.
                Picked::Point(_) => {
                    self.harness.state().picked.replace(Some(picked.clone()));
                }
            },
            Step::Speed(speed) => {
                self.speed = *speed;
                if let Some(capture) = &mut self.capture {
                    capture.speed(*speed);
                }
            }
            Step::Missions(speed) => self.mission_speed = Some(*speed),
            Step::Settle => self.settle(),
            Step::Limit(limit) => self.limit = *limit,
            Step::Hold(modifiers, key, for_, shot) => {
                self.hold(*modifiers, *key, true);
                self.wait(*for_ / 2);
                if let Some(name) = shot {
                    self.save(name);
                }
                self.wait(*for_ / 2);
                self.hold(*modifiers, *key, false);
            }
            Step::Drag(points) => self.drag(points),
            Step::Double(at) => {
                let began = self.moment();
                self.glide(*at);
                for down in [true, false, true, false] {
                    self.button(down);
                    self.frame();
                }
                self.end_moment(began);
            }
            Step::Hover(label, held) => match self.rect_of(label) {
                Some(rect) => {
                    self.glide(rect.center());
                    self.wait(*held);
                }
                None => eprintln!("nothing to point at labelled {label:?}"),
            },
            Step::Walk(area, skip) => self.walk(*area, skip),
            Step::Talk(clip, shot) => {
                self.talk(clip, shot.as_deref());
                self.settle();
            }
            Step::Focus(which) => {
                use egui::accesskit::Role;
                let at = {
                    let mut fields = [Role::TextInput, Role::MultilineTextInput]
                        .into_iter()
                        .flat_map(|role| self.harness.query_all_by_role(role));
                    let named = |label: Option<String>| label.as_ref() == Some(which);
                    match which.parse::<usize>() {
                        Ok(n) => fields.nth(n - 1),
                        Err(_) => fields.find(|f| named(f.accesskit_node().label())),
                    }
                    .map(|f| f.rect())
                };
                match at {
                    // A click focuses a field, and shows the operator doing it.
                    Some(rect) => self.click_rect(rect),
                    None => eprintln!("no text field {which}"),
                }
            }
            Step::Shot(name) => self.save(name),
            Step::Record => {}
            Step::Scroll(points) => self.scroll_dock(*points),
            Step::ScrollAt(points, at) => self.scroll_at(*at, *points),
        }
        self.frame();
    }

    /// Types into the focused field at [`TYPING`], as text events.
    fn type_text(&mut self, text: &str) {
        let began = Instant::now();
        for (typed, c) in text.chars().enumerate() {
            #[expect(clippy::cast_precision_loss, reason = "a count of characters")]
            let due = typed as f64 / TYPING;
            while began.elapsed().as_secs_f64() < due {
                self.frame();
            }
            self.harness.event(egui::Event::Text(c.to_string()));
        }
    }

    /// Types `text` into the composer a key at a time and sends it.
    fn send(&mut self, text: &str) {
        eprintln!("== {text}");
        self.harness
            .ctx
            .memory_mut(|m| m.request_focus(egui::Id::new(COMPOSER)));
        let chars: Vec<char> = text.chars().collect();
        let began = Instant::now();
        loop {
            #[expect(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "a count of characters, from a time that is never negative"
            )]
            let shown = ((began.elapsed().as_secs_f64() * TYPING) as usize).min(chars.len());
            self.harness.state_mut().input = chars[..shown].iter().collect();
            self.frame();
            if shown == chars.len() {
                break;
            }
        }
        self.wait(Duration::from_millis(400));
        self.click_label("Send");
    }

    /// Where the pointer waits between clicks: in the message field, where no tooltip opens.
    fn rest_point(&self) -> egui::Pos2 {
        self.harness
            .ctx
            .read_response(egui::Id::new(COMPOSER))
            .map_or(egui::pos2(220.0, 900.0), |r| {
                egui::pos2(r.rect.left() + r.rect.width() * 0.45, r.rect.center().y)
            })
    }

    fn point(&mut self, at: egui::Pos2) {
        self.pointer = at;
        self.harness.event(egui::Event::PointerMoved(at));
        self.frame();
    }

    /// Moves the pointer to `to` as a hand does: easing in and out, on a slight bow.
    fn glide(&mut self, to: egui::Pos2) {
        let (from, path) = (self.pointer, to - self.pointer);
        let length = path.length();
        if length < 1.0 {
            return;
        }
        let seconds = (length / GLIDE).clamp(GLIDE_SECONDS.0, GLIDE_SECONDS.1);
        let bow = path.rot90().normalized() * (length * 0.06).min(28.0);
        let began = Instant::now();
        loop {
            let t = (began.elapsed().as_secs_f32() / seconds).min(1.0);
            let eased = t * t * (3.0 - 2.0 * t);
            self.point(from + path * eased + bow * (std::f32::consts::PI * eased).sin());
            if t >= 1.0 {
                break;
            }
        }
    }

    /// The widget called `label`, else the first whose label holds it: a card's title
    /// "Approve geofence?" comes before its Approve button.
    fn rect_of(&self, label: &str) -> Option<egui::Rect> {
        self.harness
            .query_all_by_label(label)
            .next()
            .or_else(|| self.harness.query_all_by_label_contains(label).next())
            .map(|node| node.rect())
    }

    /// A dock tab's button: the topmost widget of its name, as the viewer's own tabs below share
    /// some names.
    fn tab_button(&self, tab: Tab) -> Option<egui::Rect> {
        let name = tab.look().0;
        self.harness
            .query_all_by_label(name)
            .map(|node| node.rect())
            .min_by(|a, b| a.top().total_cmp(&b.top()))
    }

    fn click_label(&mut self, label: &str) {
        if let Some(rect) = self.rect_of(label) {
            self.click_rect(rect);
        } else {
            eprintln!("nothing to click labelled {label:?}");
        }
    }

    /// Travels to `rect`, clicks it and comes back to rest. The moment plays at normal speed in
    /// the clip, however fast the stretch around it.
    fn click_rect(&mut self, rect: egui::Rect) {
        let began = self.moment();
        self.glide(rect.center());
        self.wait(Duration::from_millis(120));
        let pos = self.pointer;
        for pressed in [true, false] {
            self.harness.event(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            });
            self.frame();
        }
        self.wait(Duration::from_millis(350));
        self.glide(self.rest_point());
        self.end_moment(began);
    }

    fn button(&mut self, pressed: bool) {
        self.harness.event(egui::Event::PointerButton {
            pos: self.pointer,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        });
        self.frame();
    }

    /// Draws a line through `points` with the button held.
    fn drag(&mut self, points: &[egui::Pos2]) {
        let began = self.moment();
        for (n, to) in points.iter().enumerate() {
            if n == 0 {
                self.glide(*to);
                self.wait(Duration::from_millis(150));
                self.button(true);
                continue;
            }
            let from = self.pointer;
            let steps = (from.distance(*to) / 14.0).ceil().max(1.0);
            #[expect(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                clippy::cast_precision_loss,
                reason = "a few steps"
            )]
            for i in 1..=steps as u32 {
                self.point(from.lerp(*to, i as f32 / steps));
                self.wait(Duration::from_millis(12));
            }
        }
        self.button(false);
        self.wait(Duration::from_millis(300));
        self.end_moment(began);
    }

    /// Every button, switch and tab that can be pressed now, by its label.
    fn pressable(&self) -> Vec<(String, egui::Rect)> {
        use egui::accesskit::Role;
        let roles = [
            Role::Button,
            Role::CheckBox,
            Role::RadioButton,
            Role::ComboBox,
        ];
        let window = self.harness.ctx.content_rect();
        roles
            .iter()
            .flat_map(|role| self.harness.query_all_by_role(*role))
            .filter(|node| !node.accesskit_node().is_disabled())
            .filter_map(|node| Some((node.accesskit_node().label()?, node.rect())))
            .filter(|(label, rect)| !label.is_empty() && window.contains(rect.center()))
            .collect()
    }

    /// Whether the heading of that name is there and shut.
    fn folded(&self, label: &str) -> bool {
        self.harness.query_all_by_label(label).any(|node| {
            let shut = Some(egui::accesskit::Toggled::False);
            let node = node.accesskit_node();
            node.role() == egui::accesskit::Role::Button && node.toggled() == shut
        })
    }

    /// What there is to see: the share of pixels that differ from `before`.
    fn differs(&mut self, before: &image::RgbaImage) -> f64 {
        let Ok(now) = self.harness.render() else {
            return 0.0;
        };
        let alike = now.dimensions() == before.dimensions();
        let changed = now
            .pixels()
            .zip(before.pixels())
            .filter(|(a, b)| a != b)
            .count();
        #[expect(clippy::cast_precision_loss, reason = "a count of pixels")]
        let share = changed as f64 / f64::from(now.width() * now.height());
        if alike { share } else { 1.0 }
    }

    /// Presses each thing that can be pressed once and notes what came of it: the pixels that
    /// changed, the tab and the notices there are then.
    fn walk(&mut self, area: egui::Rect, skip: &[String]) {
        /// Pages it scrolls down at most.
        const PAGES: u32 = 14;
        let home = self.harness.state().tab;
        let mut pressed = std::collections::BTreeSet::new();
        let mut lines = Vec::new();
        let mut page = 0;
        loop {
            let next = self.pressable().into_iter().find(|(label, rect)| {
                area.contains(rect.center())
                    && !pressed.contains(label)
                    && !skip.iter().any(|s| label.contains(s.as_str()))
            });
            let Some((label, rect)) = next else {
                page += 1;
                if page > PAGES {
                    break;
                }
                let before = self.harness.render();
                self.scroll_at(area.center(), area.height() * 0.6);
                // The end of what there is: nothing moved.
                if let Ok(before) = before
                    && self.differs(&before) < 0.002
                {
                    break;
                }
                continue;
            };
            pressed.insert(label.clone());
            let Ok(before) = self.harness.render() else {
                break;
            };
            let said = self.harness.state().chat.items.len();
            self.pointer = rect.center();
            self.point(rect.center());
            for down in [true, false] {
                self.button(down);
            }
            self.wait(Duration::from_millis(350));
            let share = self.differs(&before);
            // A heading that folded what it holds is opened again, or that would not be pressed.
            if self.folded(&label) {
                for down in [true, false] {
                    self.button(down);
                }
                self.wait(Duration::from_millis(350));
            }
            let gui = self.harness.state();
            let more = gui.chat.items.len().saturating_sub(said);
            let line = format!(
                "{}\t{label}\t{:.2} %\t{}\t{more} new in the chat",
                home.look().0,
                100.0 * share,
                gui.tab.look().0
            );
            eprintln!("pressed {line}");
            lines.push(line);
            // Back to where the walk began: a menu shut, the tab as it was.
            self.harness
                .key_press_modifiers(Modifiers::NONE, Key::Escape);
            self.frame();
            let gui = self.harness.state_mut();
            (gui.tab, gui.dock_open) = (home, true);
            self.wait(Duration::from_millis(80));
        }
        let file = self.out.join("walk.tsv");
        let kept = std::fs::read_to_string(&file).unwrap_or_default();
        let all = format!("{kept}{}\n", lines.join("\n"));
        if let Err(e) = std::fs::write(&file, all) {
            eprintln!("{}: {e}", file.display());
        }
    }

    /// Scrolls the dock with the wheel, a few notches over a few frames, the pointer over it.
    fn scroll_dock(&mut self, points: f32) {
        let tab = self.harness.state().tab;
        let Some(bar) = self.tab_button(tab) else {
            eprintln!("no dock to scroll");
            return;
        };
        self.scroll_at(bar.center() + egui::vec2(0.0, 320.0), points);
    }

    /// Scrolls with the wheel, a few notches over a few frames, the pointer at `at`.
    fn scroll_at(&mut self, at: egui::Pos2, points: f32) {
        let began = self.moment();
        self.glide(at);
        for _ in 0..6 {
            self.harness.event(egui::Event::MouseWheel {
                unit: egui::MouseWheelUnit::Point,
                delta: egui::vec2(0.0, -points / 6.0),
                phase: egui::TouchPhase::Move,
                modifiers: Modifiers::NONE,
            });
            self.wait(Duration::from_millis(60));
        }
        self.wait(Duration::from_millis(300));
        self.end_moment(began);
    }

    /// Seconds into the recording now, while one records.
    fn moment(&self) -> Option<f64> {
        self.capture
            .as_ref()
            .map(|c| c.started.elapsed().as_secs_f64())
    }

    fn end_moment(&mut self, began: Option<f64>) {
        if let (Some(began), Some(capture)) = (began, &mut self.capture) {
            let ended = capture.started.elapsed().as_secs_f64();
            capture.moments.push((began, ended));
        }
    }

    /// Steps until no turn, mission or job runs, no approval waits (unless approving is left to
    /// the script) and the chat has stayed the same for [`QUIET`]. A turn that waits on an answer
    /// waits on the script's next step.
    fn settle(&mut self) {
        let began = Instant::now();
        let (mut quiet_since, mut seen) = (None::<Instant>, usize::MAX);
        while began.elapsed() < self.limit {
            self.frame();
            if self.approve && self.harness.state().chat.pending().count() > 0 {
                // The card is read at normal speed too, before the pointer goes to it.
                let began = self.moment();
                self.wait(READING);
                let button = self
                    .harness
                    .query_all_by_label("Approve")
                    .next()
                    .map(|b| b.rect());
                if let Some(rect) = button {
                    self.click_rect(rect);
                }
                self.end_moment(began);
                continue;
            }
            let gui = self.harness.state();
            // Approvals wait on the script only when it approves itself.
            let asking = gui.chat.pending().count() > 0 || gui.chat.asks();
            let busy =
                (gui.chat.turn.is_some() && !asking) || gui.mission_running() || gui.job_running();
            let items = gui.chat.items.len();
            if busy || items != seen {
                (quiet_since, seen) = (None, items);
                continue;
            }
            match quiet_since {
                None => quiet_since = Some(Instant::now()),
                Some(t) if t.elapsed() >= QUIET => return,
                Some(_) => {}
            }
        }
        eprintln!("   not settled in {} s", self.limit.as_secs());
        // The next prompt must not find the robot still doing this one's work.
        self.stop_running();
    }

    /// Stops what still runs, as the stop button does, and waits for it to end.
    fn stop_running(&mut self) {
        let gui = self.harness.state_mut();
        if !(gui.mission_running() || gui.job_running()) {
            return;
        }
        gui.send(nervros_core::session::Command::StopMission);
        let began = Instant::now();
        while began.elapsed() < STOP_WAIT {
            self.frame();
            let gui = self.harness.state();
            if !(gui.mission_running() || gui.job_running()) {
                return;
            }
        }
        eprintln!("   still running {} s after the stop", STOP_WAIT.as_secs());
    }
}

/// The script from `NERVROS_GUI_EVAL_SCRIPT`, a file or the lines themselves; by default the
/// four prompts and each dock tab.
fn script() -> Vec<Step> {
    let text = match std::env::var("NERVROS_GUI_EVAL_SCRIPT") {
        Ok(s) if Path::new(&s).is_file() => std::fs::read_to_string(&s).expect("the script"),
        Ok(s) => s,
        Err(_) => {
            let tabs = Tab::ALL
                .iter()
                .map(|tab| tab.look().0)
                .map(|name| format!(":tab {name}\n:wait 1\n:shot tab-{}", name.to_lowercase()));
            PROMPTS
                .iter()
                .map(|p| (*p).to_owned())
                .chain(tabs)
                .collect::<Vec<_>>()
                .join("\n")
        }
    };
    text.lines()
        .map(str::trim)
        .filter(|l| !l.is_empty() && !l.starts_with('#'))
        .map(|l| Step::parse(l).unwrap_or_else(|e| panic!("{e}")))
        .collect()
}

#[test]
fn a_wav_gives_its_layout_and_samples() {
    let mut w = b"RIFF\0\0\0\0WAVE".to_vec();
    w.extend(b"LIST");
    w.extend(3u32.to_le_bytes());
    w.extend([0; 4]); // three bytes, padded to four
    w.extend(b"fmt ");
    w.extend(16u32.to_le_bytes());
    for half in [1u16, 2] {
        w.extend(half.to_le_bytes()); // PCM, two channels
    }
    w.extend(22_050u32.to_le_bytes());
    w.extend(88_200u32.to_le_bytes());
    for half in [4u16, 16] {
        w.extend(half.to_le_bytes()); // block, bits
    }
    w.extend(b"data");
    w.extend(4u32.to_le_bytes());
    w.extend([1, 2, 3, 4]);
    assert_eq!(wav(&w), Some((2, 22_050, vec![1, 2, 3, 4])));
    assert_eq!(wav(b"RIFF"), None);
}

#[test]
fn a_script_reads_prompts_commands_and_settings() {
    assert_eq!(
        Step::parse("Go to the bedroom."),
        Ok(Step::Say("Go to the bedroom.".into()))
    );
    assert_eq!(Step::parse(":follow on"), Ok(Step::Follow(true)));
    assert_eq!(Step::parse(":tab world"), Ok(Step::Tab(Tab::World)));
    assert_eq!(
        Step::parse(":key ctrl+k"),
        Ok(Step::Key(Modifiers::COMMAND | Modifiers::CTRL, Key::K))
    );
    assert_eq!(
        Step::parse(":pick point 1.5 -2"),
        Ok(Step::Pick(Picked::Point([1.5, -2.0])))
    );
    assert_eq!(Step::parse(":speed 4"), Ok(Step::Speed(4.0)));
    assert!(Step::parse(":speed 0").is_err());
    assert!(Step::parse(":follow maybe").is_err());
    assert!(Step::parse(":fly").is_err());
    assert!(Step::Speed(4.0).is_setting() && !Step::Wait(Duration::ZERO).is_setting());
    assert_eq!(
        Step::parse(":hold w 1.5"),
        Ok(Step::Hold(
            Modifiers::NONE,
            Key::W,
            Duration::from_millis(1500),
            None
        ))
    );
    assert_eq!(
        Step::parse(":hold ctrl+m 3"),
        Ok(Step::Hold(
            Modifiers::COMMAND | Modifiers::CTRL,
            Key::M,
            Duration::from_secs(3),
            None
        ))
    );
    assert_eq!(
        Step::parse(":talk /x/de.wav"),
        Ok(Step::Talk(PathBuf::from("/x/de.wav"), None))
    );
    assert_eq!(
        Step::parse(":talk /x/de.wav listening"),
        Ok(Step::Talk(
            PathBuf::from("/x/de.wav"),
            Some("listening".into())
        ))
    );
    assert_eq!(Step::parse(":focus 2"), Ok(Step::Focus("2".into())));
    assert_eq!(
        Step::parse(":send Find the mug."),
        Ok(Step::Send("Find the mug.".into()))
    );
    assert_eq!(Step::parse(":focus Name"), Ok(Step::Focus("Name".into())));
    assert!(Step::parse(":focus 0").is_err());
    assert_eq!(
        Step::parse(":limit 40"),
        Ok(Step::Limit(Duration::from_mins(40)))
    );
    assert_eq!(Step::parse(":record"), Ok(Step::Record));
    assert_eq!(Step::parse(":scroll 600"), Ok(Step::Scroll(600.0)));
    assert!(Step::parse(":scroll far").is_err());
    assert_eq!(
        Step::parse(":scroll 450 at 640 860"),
        Ok(Step::ScrollAt(450.0, egui::pos2(640.0, 860.0)))
    );
    assert!(Step::parse(":scroll 450 at 640").is_err());
    assert!(Step::parse(":scroll 450 640 860").is_err());
}

/// The robot to drive: the one `NERVROS_GUI_EVAL_ROBOT`'s files describe, else the live one.
fn robot(profile: &nervros_core::profile::Profile) -> Arc<dyn nervros_ros::RobotPort> {
    if let Ok(files) = std::env::var("NERVROS_GUI_EVAL_ROBOT") {
        let files: Vec<PathBuf> = files.split(',').map(PathBuf::from).collect();
        let robot = ScriptedRobot::read(&files).and_then(ScriptedRobot::build);
        return Arc::new(robot.expect("the scripted robot"));
    }
    // It approves what the agent asks, and so moves the robot: on a simulator only, said so.
    assert_eq!(
        std::env::var("NERVROS_GUI_EVAL_SIM").as_deref(),
        Ok("1"),
        "live_eval drives whatever robot the profile reaches: set NERVROS_GUI_EVAL_SIM=1 to say \
         it is a simulator"
    );
    nervros_core::app::connect(profile).expect("the ROS node")
}

#[test]
#[ignore = "needs the model, NERVROS_PROFILE and the robot's stack or a scripted robot"]
fn live_eval() {
    crate::clock::STILL.store(false, std::sync::atomic::Ordering::Relaxed);
    let profile_path = PathBuf::from(std::env::var("NERVROS_PROFILE").expect("NERVROS_PROFILE"));
    let out = PathBuf::from(
        std::env::var("NERVROS_GUI_EVAL_OUT").unwrap_or_else(|_| "gui-eval".to_owned()),
    );
    std::fs::create_dir_all(&out).expect("the output folder");
    let steps = script();
    let clip = std::env::var("NERVROS_GUI_EVAL_VIDEO")
        .ok()
        .filter(|n| !n.is_empty());
    let runtime = tokio::runtime::Runtime::new().expect("tokio");
    let _entered = runtime.enter();
    let profile = nervros_core::profile::Profile::load(&profile_path).expect("the profile");
    let robot = robot(&profile);
    // Its own robot files, so a run neither finds an earlier one's missions and zones nor leaves
    // its own; and the model the run is for, when one is named.
    let options = nervros_core::app::StartOptions {
        history: Some(out.join("session.history.json")),
        state: Some(out.join("state")),
        model: std::env::var("NERVROS_GUI_EVAL_MODEL")
            .ok()
            .filter(|m| !m.is_empty()),
        ..Default::default()
    };
    let state = nervros_core::app::state_dir();
    let agent =
        nervros_core::app::start_with(&profile_path, robot, &state.join("quota.json"), options)
            .expect("the agent");
    let events = agent.session.subscribe();
    let whose = ("session", agent.profile.robot.name.as_str());
    let (log, _log) =
        nervros_core::log::spawn(&out, whose, agent.session.subscribe()).expect("the log");
    let (rec, input) = nervros_viz::in_process().expect("the recording");
    let bridge = nervros_viz::spawn(
        &rec,
        &agent.robot,
        &agent.profile,
        &agent.zones,
        &agent.interfaces,
        agent.session.subscribe(),
        || {},
    );
    agent.session.send(nervros_core::session::Command::Arm);
    let handle = runtime.handle().clone();
    let harness = Harness::builder()
        .wgpu_setup(gpu())
        .with_size(egui::vec2(1600.0, 960.0))
        .with_step_dt(1.0 / 60.0)
        .build_eframe(|cc| {
            let feed = ViewerFeed {
                input,
                bridge,
                memory_limit: re_memory::MemoryLimit::from_bytes(4 << 30),
            };
            let token = re_viewer::MainThreadToken::i_promise_i_am_only_using_this_for_a_test();
            Gui::start(token, cc, agent, events, feed, handle, log).expect("the window")
        });
    let mut run = Run {
        clock: (Instant::now(), harness.ctx.input(|i| i.time)),
        harness,
        out,
        capture: None,
        approve: true,
        speed: 1.0,
        mission_speed: None,
        in_mission: false,
        limit: PER_PROMPT,
        pointer: egui::Pos2::ZERO,
        moving: false,
    };
    let settings = steps.iter().take_while(|s| s.is_setting()).count();
    for step in &steps[..settings] {
        run.step(step);
    }
    // The map, the camera and the world model need a moment to arrive.
    run.wait(Duration::from_secs(10));
    run.moving = true;
    let steps = &steps[settings..];
    let scene = steps
        .iter()
        .position(|s| *s == Step::Record)
        .map_or(0, |at| at + 1);
    for step in &steps[..scene] {
        run.step(step);
    }
    // From the first frame the pointer is there, waiting in the message field.
    let rest = run.rest_point();
    run.point(rest);
    if let Some(name) = &clip {
        let size = run.harness.render().map_or((1600, 960), |i| i.dimensions());
        run.capture = Capture::start(&run.out.join(name), size, run.speed);
    }
    for step in &steps[scene..] {
        run.step(step);
    }
    run.stop_running();
    // The end holds a moment, so the last frame is the settled window.
    run.wait(Duration::from_secs(2));
    if let Some(capture) = run.capture.take() {
        capture.finish();
    }
    drop(rec);
}
