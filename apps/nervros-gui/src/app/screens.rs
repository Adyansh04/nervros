//! Second windows: a camera, or the building's plan, in a window of its own for another screen.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use nervros_ros::{image::Frame as Picture, lock};
use rerun::external::egui::{
    self, Align2, CornerRadius, Pos2, Rect, Sense, Stroke, StrokeKind, ViewportBuilder, ViewportId,
    pos2, vec2,
};
use serde_json::Value;
use tokio::sync::watch;

use super::{Gui, SharedLive};
use crate::{kit, theme};

/// How often the plan is drawn anew.
const PLAN_EVERY: Duration = Duration::from_millis(250);

/// What a second window shows.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Screen {
    /// The rooms, the things and the robot, from above.
    Plan,
    /// A camera's picture, by its name and topic.
    Camera(String, String),
}

impl Screen {
    fn title(&self) -> String {
        match self {
            Self::Plan => "Plan".to_owned(),
            Self::Camera(name, _) => format!("{} camera", crate::chat::capitalise(name)),
        }
    }
}

/// The windows that are open, each until it is closed.
#[derive(Default)]
pub(super) struct Screens(BTreeMap<Screen, Open>);

struct Open {
    /// Set by the window itself when the operator closes it.
    closed: Arc<Mutex<bool>>,
    camera: Option<Arc<Camera>>,
    wakes: Option<tokio::task::AbortHandle>,
}

/// A camera's newest picture, uploaded once for each.
struct Camera {
    frames: watch::Receiver<Option<Arc<Picture>>>,
    shown: Mutex<Option<(Arc<Picture>, egui::TextureHandle)>>,
}

impl Camera {
    fn texture(&self, ctx: &egui::Context) -> Option<egui::TextureHandle> {
        let frame = self.frames.borrow().clone()?;
        let mut shown = lock(&self.shown);
        if shown.as_ref().is_none_or(|(f, _)| !Arc::ptr_eq(f, &frame)) {
            let rgb = frame.to_rgb().ok()?;
            let size = [rgb.width(), rgb.height()].map(|v| usize::try_from(v).unwrap_or(0));
            let pixels = egui::ColorImage::from_rgb(size, rgb.as_raw());
            if let Some((held, texture)) = shown.as_mut() {
                texture.set(pixels, egui::TextureOptions::LINEAR);
                *held = frame;
            } else {
                let options = egui::TextureOptions::LINEAR;
                *shown = Some((frame, ctx.load_texture("second camera", pixels, options)));
            }
        }
        shown.as_ref().map(|(_, texture)| texture.clone())
    }
}

impl Gui {
    /// The part of the View menu that opens and closes them.
    pub(super) fn screens_part(&mut self, ui: &mut egui::Ui) {
        let look = self.agent.profile.look.as_ref();
        let cameras = look
            .map(nervros_core::profile::LookConfig::all_cameras)
            .unwrap_or_default();
        let cameras = cameras
            .into_iter()
            .map(|(name, c)| Screen::Camera(name, c.image));
        let all: Vec<Screen> = std::iter::once(Screen::Plan).chain(cameras).collect();
        ui.horizontal_wrapped(|ui| {
            ui.label(theme::title("Second window", 13.0));
            for screen in all {
                let open = self.screens.0.contains_key(&screen);
                let button = if open {
                    kit::primary(screen.title())
                } else {
                    kit::quiet(screen.title())
                };
                if ui.add(button).clicked() {
                    if open {
                        self.screens.0.remove(&screen);
                    } else {
                        self.open_screen(ui.ctx(), screen);
                    }
                }
            }
        });
    }

    fn open_screen(&mut self, ctx: &egui::Context, screen: Screen) {
        let id = viewport(&screen);
        let mut wakes = None;
        let camera = match &screen {
            Screen::Plan => None,
            Screen::Camera(_, topic) => {
                let Ok(frames) = self.agent.robot.frames(topic) else {
                    return;
                };
                let (mut came, ctx) = (frames.clone(), ctx.clone());
                // Ended when its window is closed; it wakes that window alone, not the main one.
                let task = tokio::spawn(async move {
                    while came.changed().await.is_ok() {
                        ctx.request_repaint_of(id);
                    }
                });
                wakes = Some(task.abort_handle());
                Some(Arc::new(Camera {
                    frames,
                    shown: Mutex::default(),
                }))
            }
        };
        let open = Open {
            closed: Arc::default(),
            camera,
            wakes,
        };
        self.screens.0.insert(screen, open);
    }

    /// Draws the open ones.
    pub(super) fn screens(&mut self, ctx: &egui::Context) {
        self.screens.0.retain(|_, open| {
            let closed = *lock(&open.closed);
            if closed && let Some(wakes) = &open.wakes {
                wakes.abort();
            }
            !closed
        });
        for (screen, open) in &self.screens.0 {
            let title = format!("{} - {}", screen.title(), self.agent.profile.robot.name);
            let builder = ViewportBuilder::default()
                .with_title(title)
                .with_inner_size([820.0, 560.0]);
            let (closed, camera) = (Arc::clone(&open.closed), open.camera.clone());
            let live = Arc::clone(&self.live);
            ctx.show_viewport_deferred(viewport(screen), builder, move |ui, _| {
                if ui.input(|i| i.viewport().close_requested()) {
                    *lock(&closed) = true;
                }
                theme::apply(ui);
                let area = ui.available_rect_before_wrap();
                ui.allocate_rect(area, Sense::hover());
                ui.painter().rect_filled(area, 0, theme::gap());
                let Some(camera) = &camera else {
                    plan(ui, area.shrink(18.0), &live);
                    ui.request_repaint_after(PLAN_EVERY);
                    return;
                };
                if let Some(texture) = camera.texture(ui.ctx()) {
                    whole(ui, area, &texture);
                } else {
                    words(ui, area, "No picture has come yet");
                }
            });
        }
    }
}

fn viewport(screen: &Screen) -> ViewportId {
    ViewportId::from_hash_of(("nervros screen", screen.title()))
}

fn words(ui: &egui::Ui, area: Rect, text: &str) {
    let painter = ui.painter();
    let centre = area.center();
    painter.text(
        centre,
        Align2::CENTER_CENTER,
        text,
        theme::body(14.0),
        theme::dim(),
    );
}

/// All of the picture, as large as the window lets it be.
fn whole(ui: &egui::Ui, area: Rect, texture: &egui::TextureHandle) {
    let size = texture.size_vec2();
    let fit = (area.width() / size.x).min(area.height() / size.y);
    kit::picture_at(
        ui,
        Rect::from_center_size(area.center(), size * fit),
        texture,
        0,
    );
}

/// A room's outline and name from the world model's message.
fn room(r: &Value) -> (Vec<[f32; 2]>, String) {
    #[expect(clippy::cast_possible_truncation, reason = "metres on a screen")]
    let at = |p: &Value| Some([p["x"].as_f64()? as f32, p["y"].as_f64()? as f32]);
    let outline = r["outline"]["points"].as_array();
    let outline = outline.into_iter().flatten().filter_map(at).collect();
    let word = |k: &str| r[k].as_str().filter(|t| !t.is_empty());
    let name = word("type").or_else(|| word("name")).or_else(|| word("id"));
    (outline, name.unwrap_or_default().replace('_', " "))
}

/// The rooms, the things and the robot from above, filling `area`.
fn plan(ui: &egui::Ui, area: Rect, live: &SharedLive) {
    let (rooms, things, pose) = {
        let live = lock(live);
        let rooms = live.rooms.as_ref().and_then(|r| r["rooms"].as_array());
        let rooms: Vec<_> = rooms.into_iter().flatten().map(room).collect();
        (rooms, live.things.clone(), live.pose)
    };
    let mut reach = Rect::NOTHING;
    for p in rooms.iter().flat_map(|(outline, _)| outline) {
        reach.extend_with(pos2(p[0], p[1]));
    }
    #[expect(clippy::cast_possible_truncation, reason = "metres on a screen")]
    let robot = pose.map(|(x, y, yaw)| (pos2(x as f32, y as f32), yaw as f32));
    if let Some((p, _)) = robot {
        reach.extend_with(p);
    }
    if !reach.is_finite() || reach.width() < 0.1 {
        words(ui, area, "The plan shows once the robot knows a room");
        return;
    }
    let per_m = (area.width() / reach.width()).min(area.height() / reach.height().max(0.1));
    // The map's y goes up, the screen's down.
    let to = |p: Pos2| area.center() + vec2(p.x - reach.center().x, reach.center().y - p.y) * per_m;
    let painter = ui.painter();
    for (outline, name) in &rooms {
        let points: Vec<Pos2> = outline.iter().map(|p| to(pos2(p[0], p[1]))).collect();
        if points.len() < 3 {
            continue;
        }
        let middle = points
            .iter()
            .fold(vec2(0.0, 0.0), |sum, p| sum + p.to_vec2());
        #[expect(clippy::cast_precision_loss, reason = "a handful of corners")]
        let middle = (middle / points.len() as f32).to_pos2();
        painter.add(egui::Shape::closed_line(
            points,
            Stroke::new(2.0, theme::dim()),
        ));
        painter.text(
            middle,
            Align2::CENTER_CENTER,
            crate::chat::capitalise(name),
            theme::bold(13.0),
            theme::dim(),
        );
    }
    for thing in things.iter() {
        let Some(at) = thing.at else {
            continue;
        };
        let p = to(pos2(at[0], at[1]));
        let side = (0.18 * per_m).clamp(5.0, 14.0);
        let spot = Rect::from_center_size(p, vec2(side, side));
        painter.rect(
            spot,
            CornerRadius::same(2),
            theme::mix(theme::info(), theme::card(), 0.4),
            Stroke::new(1.0, theme::info()),
            StrokeKind::Inside,
        );
        ui.interact(spot, ui.id().with(&thing.id), Sense::hover())
            .on_hover_text(format!("{} ({})", thing.name, thing.id));
    }
    if let Some((p, yaw)) = robot {
        let (p, r) = (to(p), (0.3 * per_m).clamp(8.0, 26.0));
        painter.circle(
            p,
            r,
            theme::accent().gamma_multiply(0.35),
            Stroke::new(2.0, theme::accent()),
        );
        let tip = p + vec2(yaw.cos(), -yaw.sin()) * r * 1.7;
        painter.line_segment([p, tip], Stroke::new(2.5, theme::accent()));
    }
    let text = format!("{} rooms, {} things", rooms.len(), things.len());
    let corner = area.left_bottom();
    painter.text(
        corner,
        Align2::LEFT_BOTTOM,
        text,
        theme::body(12.0),
        theme::faint(),
    );
}
