//! Several robots: each has a window of its own, and every window shows all of them in a strip:
//! what each does, and which waits for the operator; a press brings its window to the front.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use nervros_ros::lock;
use rerun::external::egui::{
    self, CornerRadius, Sense, Stroke, StrokeKind, WidgetInfo, WidgetType, pos2, vec2,
};
use serde::{Deserialize, Serialize};
use tokio::sync::watch;

use super::Gui;
use crate::kit::{self, Tone};
use crate::theme;

/// How often a window says how its robot is, and how long that counts, seconds.
const TELL: Duration = Duration::from_secs(1);
const FRESH_S: f64 = 6.0;
pub(super) const HEIGHT: f32 = 44.0;

/// What a window tells the others of its robot.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct Told {
    pub name: String,
    pub doing: String,
    pub about: String,
    /// It waits for the operator.
    pub waits: bool,
    pub failed: bool,
    pub busy: bool,
    /// The charge, percent.
    pub battery: Option<f64>,
    pid: u32,
    at_s: f64,
}

impl Told {
    fn tone(&self) -> Tone {
        match (self.waits, self.failed, self.busy) {
            (true, ..) => Tone::Warn,
            (_, true, _) => Tone::Bad,
            (.., true) => Tone::Info,
            _ => Tone::Good,
        }
    }
}

/// The robots whose windows are open on this machine, by files in the state folder.
pub(super) struct Robots {
    own: watch::Sender<Told>,
    others: Arc<Mutex<Vec<Told>>>,
    folder: Option<PathBuf>,
}

fn file(folder: &Path, pid: u32) -> PathBuf {
    folder.join(format!("{pid}.json"))
}

/// A press on a robot's tile in another window: this file asks its window to the front.
fn asks(folder: &Path, pid: u32) -> PathBuf {
    folder.join(format!("{pid}.show"))
}

/// Everything told in the folder by other windows and lately; what is stale is taken away.
fn read(folder: &Path, own: u32, now_s: f64) -> Vec<Told> {
    let Ok(files) = std::fs::read_dir(folder) else {
        return Vec::new();
    };
    let mut all: Vec<Told> = files
        .flatten()
        .filter(|f| f.path().extension().is_some_and(|e| e == "json"))
        .filter_map(|f| {
            let told: Told = serde_json::from_slice(&std::fs::read(f.path()).ok()?).ok()?;
            if now_s - told.at_s > FRESH_S {
                // Its window ended without saying so.
                let _ = std::fs::remove_file(f.path());
                return None;
            }
            (told.pid != own).then_some(told)
        })
        .collect();
    all.sort_by(|a, b| (&a.name, a.pid).cmp(&(&b.name, b.pid)));
    all
}

fn write(folder: &Path, told: &Told) -> std::io::Result<()> {
    std::fs::create_dir_all(folder)?;
    let to = file(folder, told.pid);
    let half = to.with_extension("part");
    std::fs::write(&half, serde_json::to_vec(told)?)?;
    std::fs::rename(half, to)
}

impl Robots {
    /// Tells of this window's robot in `folder` and listens for the others; alone without one.
    pub fn new(
        folder: Option<PathBuf>,
        ctx: &egui::Context,
        runtime: &tokio::runtime::Handle,
    ) -> Self {
        let (own, told) = watch::channel(Told::default());
        let others: Arc<Mutex<Vec<Told>>> = Arc::default();
        if let Some(folder) = folder.clone() {
            let (others, ctx) = (Arc::clone(&others), ctx.clone());
            // Detached: it ends when the window drops what it tells.
            runtime.spawn(async move {
                let pid = std::process::id();
                let mut tick = tokio::time::interval(TELL);
                while told.has_changed().is_ok() {
                    tick.tick().await;
                    let own = Told {
                        pid,
                        at_s: nervros_core::now_s(),
                        ..told.borrow().clone()
                    };
                    let place = folder.clone();
                    let round = tokio::task::spawn_blocking(move || {
                        if let Err(e) = write(&place, &own) {
                            tracing::debug!(error = %e, "the other windows are not told");
                        }
                        let asked = std::fs::remove_file(asks(&place, pid)).is_ok();
                        (read(&place, pid, own.at_s), asked)
                    });
                    let Ok((all, asked)) = round.await else {
                        break;
                    };
                    let mut known = lock(&others);
                    let plain = |t: &Told| Told {
                        at_s: 0.0,
                        ..t.clone()
                    };
                    let differs = known.iter().map(plain).ne(all.iter().map(plain));
                    *known = all;
                    drop(known);
                    if asked {
                        ctx.send_viewport_cmd(egui::ViewportCommand::Minimized(false));
                        ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
                    }
                    if differs || asked {
                        ctx.request_repaint();
                    }
                }
                let _ = std::fs::remove_file(file(&folder, pid));
            });
        }
        Self {
            own,
            others,
            folder,
        }
    }

    pub fn tell(&self, told: Told) {
        self.own.send_if_modified(|own| {
            let new = *own != told;
            if new {
                *own = told;
            }
            new
        });
    }

    pub fn others(&self) -> Vec<Told> {
        lock(&self.others).clone()
    }

    fn show(&self, pid: u32) {
        if let Some(folder) = &self.folder
            && let Err(e) = std::fs::write(asks(folder, pid), [])
        {
            tracing::debug!(error = %e, "the other window was not asked");
        }
    }
}

impl Gui {
    /// How this robot is, for the other windows.
    pub(super) fn told(&self) -> Told {
        let doing = self.doing();
        Told {
            name: self.agent.profile.robot.name.clone(),
            waits: doing.title.starts_with("Waits"),
            failed: doing.tone == Tone::Bad,
            busy: self.mission_running() || self.job_running() || self.chat.turn.is_some(),
            battery: self
                .live()
                .battery
                .as_deref()
                .and_then(crate::robot::charge),
            doing: doing.title,
            about: doing.about,
            ..Told::default()
        }
    }

    /// A tile for each robot, this window's first.
    pub(super) fn robots_strip(&self, ui: &mut egui::Ui, others: &[Told]) {
        let own = self.told();
        let all: Vec<&Told> = std::iter::once(&own).chain(others).collect();
        #[expect(clippy::cast_precision_loss, reason = "a handful of robots")]
        let each = ((ui.available_width() - 8.0 * (all.len() as f32 - 1.0)) / all.len() as f32)
            .clamp(120.0, 300.0);
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 8.0;
            for (n, told) in all.into_iter().enumerate() {
                let here = n == 0;
                if tile(ui, vec2(each, HEIGHT - 8.0), told, here) && !here {
                    self.robots.show(told.pid);
                }
            }
        });
    }
}

fn tile(ui: &mut egui::Ui, size: egui::Vec2, told: &Told, here: bool) -> bool {
    let (rect, response) = ui.allocate_exact_size(size, Sense::click());
    let name = format!("{}: {}", told.name, told.doing);
    response.widget_info(|| WidgetInfo::selected(WidgetType::Button, true, here, &name));
    let tone = told.tone().colour();
    let edge = if here { theme::accent() } else { theme::line() };
    let fill = if told.waits || told.failed {
        theme::mix(tone, theme::card(), 0.2)
    } else {
        theme::card()
    };
    let painter = ui.painter();
    let corners = CornerRadius::same(theme::RADIUS);
    painter.rect(
        rect,
        corners,
        fill,
        Stroke::new(1.0, edge),
        StrokeKind::Inside,
    );
    painter.circle_filled(pos2(rect.left() + 14.0, rect.center().y), 4.5, tone);
    let battery = told.battery.map(|b| format!("{b:.0} %"));
    let mut right = rect.right() - 10.0;
    if let Some(battery) = battery {
        let text = painter.layout_no_wrap(battery, theme::body(12.0), theme::dim());
        right -= text.size().x;
        painter.galley(
            pos2(right, rect.center().y - text.size().y / 2.0),
            text,
            theme::dim(),
        );
        right -= 8.0;
    }
    let left = rect.left() + 26.0;
    for (row, (text, font, ink)) in [
        (&told.name, theme::bold(13.0), theme::text()),
        (&told.doing, theme::body(11.5), theme::dim()),
    ]
    .into_iter()
    .enumerate()
    {
        let text = kit::cut(ui, kit::job(&[(text, font, ink)]), right - left, 1);
        let y = rect.top() + if row == 0 { 3.0 } else { 18.0 };
        painter.galley(pos2(left, y), text, ink);
    }
    let hover = if here {
        "This window's robot".to_owned()
    } else {
        format!("{}\nPress to bring its window to the front", told.about)
    };
    response
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .on_hover_text(hover.trim_start())
        .clicked()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn told(name: &str, pid: u32, at_s: f64) -> Told {
        Told {
            name: name.to_owned(),
            pid,
            at_s,
            ..Told::default()
        }
    }

    #[test]
    fn a_window_hears_of_the_others_and_forgets_one_that_ended() {
        let dir = tempfile::tempdir().unwrap();
        for (name, pid, at) in [("Kairos", 7, 100.0), ("G1", 8, 99.0), ("Old", 9, 20.0)] {
            write(dir.path(), &told(name, pid, at)).unwrap();
        }
        let names: Vec<String> = read(dir.path(), 8, 101.0)
            .into_iter()
            .map(|t| t.name)
            .collect();
        assert_eq!(names, ["Kairos"], "not itself, and not the one gone quiet");
        assert!(!file(dir.path(), 9).exists());
        assert!(read(&dir.path().join("none"), 8, 0.0).is_empty());
    }

    #[test]
    fn what_wants_the_operator_shows_first() {
        let mut t = told("a", 1, 0.0);
        assert_eq!(t.tone(), Tone::Good);
        t.busy = true;
        assert_eq!(t.tone(), Tone::Info);
        t.failed = true;
        assert_eq!(t.tone(), Tone::Bad);
        t.waits = true;
        assert_eq!(t.tone(), Tone::Warn);
    }
}
