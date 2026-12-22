//! The viewer's layout, logged as blueprint data by hand: `re_sdk`'s layout builder cannot set a
//! view's properties from Rust, and the panes need theirs (the 3D view's eye, background and
//! grid, the camera views' background, the log's columns).

use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use std::time::{Duration, Instant};

use nervros_ros::lock;
use rerun::blueprint::components::{
    ActiveTab, AutoLayout, AutoViews, BackgroundKind, ColumnShare, ContainerKind, Eye3DKind,
    IncludedContent, QueryExpression, RootContainer, RowShare, TextLogColumn, TimelineColumn,
    ViewClass,
};
use rerun::blueprint::encodings::{self, TextLogColumnKind};
use rerun::external::re_log_types::{BlueprintActivationCommand, RecordingId};
use rerun::external::re_sdk_types::SerializedComponentBatch;
use rerun::external::re_sdk_types::blueprint::archetypes::{
    Background, ContainerBlueprint, EyeControls3D, LineGrid3D, TextLogColumns, TimeAxis,
    ViewBlueprint, ViewContents, ViewportBlueprint,
};
use rerun::external::re_sdk_types::encodings::{TimeInt, TimeRange, TimeRangeBoundary};
use rerun::{AsComponents, RecordingStream, RecordingStreamBuilder, RecordingStreamResult};

use crate::{CAMERA_PATH, FOLLOW_PATH};

/// Behind the 3D world: a shade above the app's panels and below the map's floor, so the
/// building stands out from what is around it.
const WORLD_BACKGROUND: [u8; 3] = [0x1c, 0x21, 0x2a];
/// Around a camera frame: the app's panel colour, so the bands beside a frame of another aspect
/// read as the panel.
const CAMERA_BACKGROUND: [u8; 3] = [0x12, 0x15, 0x1b];
/// How steeply the 3D view looks down on the map.
const PITCH_DEG: f32 = 52.0;
/// How steeply it looks down on the robot it follows: lower, so the robot reads as a body.
const FOLLOW_PITCH_DEG: f32 = 35.0;
/// The 3D view's vertical field of view, which is the viewer's own.
const FOV_Y_DEG: f32 = 55.0;
/// The heights the panes share: the world, the cameras, the strip.
const ROWS: [f32; 3] = [3.0, 1.1, 1.0];
/// The viewer's width over its height until a window says its own.
const ASPECT: f32 = 1.0;

/// A pane, or panes side by side, stacked or in tabs.
enum Pane {
    View {
        class: &'static str,
        name: String,
        origin: String,
        properties: Vec<(&'static str, Vec<SerializedComponentBatch>)>,
    },
    Split {
        kind: ContainerKind,
        panes: Vec<Self>,
        shares: Vec<f32>,
        /// The tab shown first, for tabs.
        active: Option<usize>,
    },
}

impl Pane {
    fn view(class: &'static str, name: &str, origin: &str) -> Self {
        Self::View {
            class,
            name: name.to_owned(),
            origin: origin.to_owned(),
            properties: Vec::new(),
        }
    }

    /// Sets a property of a view; the viewer reads each by its archetype's name.
    fn with(mut self, name: &'static str, property: &dyn AsComponents) -> Self {
        if let Self::View { properties, .. } = &mut self {
            properties.push((name, property.as_serialized_batches()));
        }
        self
    }

    fn split(kind: ContainerKind, panes: Vec<Self>, shares: &[f32]) -> Self {
        Self::Split {
            kind,
            panes,
            shares: shares.to_vec(),
            active: None,
        }
    }

    fn tabs(panes: Vec<Self>, active: usize) -> Self {
        Self::Split {
            kind: ContainerKind::Tabs,
            panes,
            shares: Vec::new(),
            active: Some(active),
        }
    }

    /// Logs the pane and what it holds; returns its blueprint path and id.
    fn log(&self, bp: &RecordingStream) -> RecordingStreamResult<(String, uuid::Uuid)> {
        let id = uuid::Uuid::new_v4();
        match self {
            Self::View {
                class,
                name,
                origin,
                properties,
            } => {
                let path = format!("view/{id}");
                bp.log(
                    format!("{path}/ViewContents"),
                    &ViewContents::new([QueryExpression("$origin/**".into())]),
                )?;
                let view = ViewBlueprint::new(ViewClass((*class).into()))
                    .with_display_name(name.as_str())
                    .with_space_origin(origin.as_str());
                bp.log(path.as_str(), &view)?;
                for (property, batches) in properties {
                    bp.log_serialized_batches(
                        format!("{path}/{property}"),
                        false,
                        batches.iter().cloned(),
                    )?;
                }
                Ok((path, id))
            }
            Self::Split {
                kind,
                panes,
                shares,
                active,
            } => {
                let paths = panes
                    .iter()
                    .map(|p| p.log(bp).map(|(path, _)| path))
                    .collect::<RecordingStreamResult<Vec<_>>>()?;
                let mut container = ContainerBlueprint::new(*kind)
                    .with_contents(paths.iter().map(|p| IncludedContent(p.as_str().into())));
                match kind {
                    ContainerKind::Horizontal => {
                        container = container
                            .with_col_shares(shares.iter().map(|&s| ColumnShare(s.into())));
                    }
                    ContainerKind::Vertical => {
                        container =
                            container.with_row_shares(shares.iter().map(|&s| RowShare(s.into())));
                    }
                    _ => {}
                }
                if let Some(tab) = active.and_then(|i| paths.get(i)) {
                    container = container.with_active_tab(ActiveTab(tab.as_str().into()));
                }
                let path = format!("container/{id}");
                bp.log(path.as_str(), &container)?;
                Ok((path, id))
            }
        }
    }
}

/// The layout NervROS gives the viewer, and what it frames the 3D view on.
pub(super) struct Layout {
    rec: RecordingStream,
    /// Each camera's name and entity path.
    cameras: Vec<(String, String)>,
    /// The map's known extent, `[x0, y0, x1, y1]` in the map frame, once a map arrived.
    bounds: Mutex<Option<[f32; 4]>>,
    /// The extent the 3D view was last framed on.
    framed: Mutex<Option<[f32; 4]>>,
    /// The width over the height of what the panes are laid out in, once a window said.
    aspect: Mutex<Option<f32>>,
    /// The 3D view keeps to the robot.
    follow: AtomicBool,
    /// The strip's tab on show: the agent's log at first, as the mission lanes are empty until
    /// one runs; a mission or a plot the agent starts is brought forward.
    strip: AtomicUsize,
    /// Until when a plot the operator asked for keeps the strip: a mission it was asked to watch
    /// would take it over.
    plots_until: Mutex<Option<Instant>>,
    /// One object shown alone, for its report, in place of the whole layout.
    focus: Mutex<Option<FocusView>>,
}

/// A view of one object alone: where it is drawn and how the eye frames it.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct FocusView {
    /// The view's title.
    pub(super) name: String,
    /// The entity the view is rooted at.
    pub(super) origin: String,
    /// The model's box centre, m, in its own frame.
    pub(super) centre: [f32; 3],
    /// Its largest size, m.
    pub(super) reach: f32,
    /// Its lowest point, m.
    pub(super) floor: f32,
}

impl Layout {
    pub(super) fn new(rec: RecordingStream, cameras: Vec<(String, String)>) -> Self {
        Self {
            rec,
            cameras,
            bounds: Mutex::new(None),
            framed: Mutex::new(None),
            aspect: Mutex::new(None),
            follow: AtomicBool::new(false),
            strip: AtomicUsize::new(AGENT_TAB),
            plots_until: Mutex::new(None),
            focus: Mutex::new(None),
        }
    }

    /// Sends the layout and makes it active, not only the default: the viewer would otherwise
    /// restore the last session's, closed panes and an older version's layout included.
    pub(super) fn send(&self) {
        let bounds = *lock(&self.bounds);
        *lock(&self.framed) = bounds;
        let strip = self.strip.load(Ordering::Relaxed);
        let focus = lock(&self.focus).clone();
        let root = focus.as_ref().map_or_else(
            || {
                let aspect = lock(&self.aspect).unwrap_or(ASPECT);
                let world = (bounds, aspect * ROWS.iter().sum::<f32>() / ROWS[0]);
                panes(&self.cameras, world, self.following(), strip)
            },
            focus_pane,
        );
        if let Err(e) = send(&self.rec, &root) {
            tracing::debug!(error = %e, "the viewer layout was not sent");
        }
    }

    /// The size the panes are laid out in, for the next time the 3D view is framed. A map that
    /// came before the window first said is framed again.
    pub(super) fn sized(&self, [width, height]: [f32; 2]) {
        if width > 0.0 && height > 0.0 {
            let first = lock(&self.aspect).replace(width / height).is_none();
            if first && lock(&self.framed).is_some() {
                self.send();
            }
        }
    }

    /// Shows one object alone in place of the layout, or the layout again.
    pub(super) fn focus(&self, view: Option<FocusView>) {
        *lock(&self.focus) = view;
        self.send();
    }

    pub(super) fn follow(&self, on: bool) {
        self.follow.store(on, Ordering::Relaxed);
        self.send();
    }

    pub(super) fn following(&self) -> bool {
        self.follow.load(Ordering::Relaxed)
    }

    /// Shows the strip's Plots tab, where a plot the agent just started draws.
    pub(super) fn show_plots(&self, for_s: u64) {
        *lock(&self.plots_until) = Some(Instant::now() + Duration::from_secs(for_s));
        self.show_strip(PLOTS_TAB);
    }

    /// Shows the strip's Mission tab, where a mission's steps draw as it runs, unless a plot
    /// still draws there.
    pub(super) fn show_mission(&self) {
        let plotting = lock(&self.plots_until).is_some_and(|until| Instant::now() < until);
        if !plotting {
            self.show_strip(MISSION_TAB);
        }
    }

    fn show_strip(&self, tab: usize) {
        if self.strip.swap(tab, Ordering::Relaxed) != tab {
            self.send();
        }
    }

    /// Frames the 3D view on the first map, and again while a map being built outgrows what it
    /// was framed on; a map that holds still leaves the operator's view alone.
    pub(super) fn map(&self, extent: [f32; 4]) {
        *lock(&self.bounds) = Some(extent);
        let framed = *lock(&self.framed);
        if framed.is_none_or(|framed| outgrows(framed, extent)) {
            self.send();
        }
    }
}

/// The strip's tabs, in the order `panes` lays them out.
const MISSION_TAB: usize = 0;
const AGENT_TAB: usize = 1;
const PLOTS_TAB: usize = 3;
/// How much of a plot stays in view, nanoseconds of `log_time`.
const PLOT_WINDOW_NS: i64 = 120_000_000_000;

/// The map has grown past the extent the view was framed on by more than a margin on some side,
/// as while a building is mapped.
fn outgrows([x0, y0, x1, y1]: [f32; 4], [a0, b0, a1, b1]: [f32; 4]) -> bool {
    const MARGIN: f32 = 1.5;
    a0 < x0 - MARGIN || b0 < y0 - MARGIN || a1 > x1 + MARGIN || b1 > y1 + MARGIN
}

/// The world wide, as a building's plan is; under it the cameras and the agent's last marked
/// image side by side; below, the mission's steps, the agent's log and the plots, in tabs as wide
/// as the viewer so their columns read. `aspect` is the world pane's width over its height.
fn panes(
    cameras: &[(String, String)],
    (bounds, aspect): (Option<[f32; 4]>, f32),
    follow: bool,
    strip: usize,
) -> Pane {
    let camera = |name: &str, path: &str| {
        let background =
            Background::new(BackgroundKind::SolidColor).with_color(rgb(CAMERA_BACKGROUND));
        Pane::view("2D", name, path).with("Background", &background)
    };
    let mut row: Vec<Pane> = match cameras {
        [] => vec![camera("Camera", CAMERA_PATH[0])],
        [(_, path)] => vec![camera("Camera", path)],
        many => many
            .iter()
            .map(|(name, path)| camera(&capitalised(name), path))
            .collect(),
    };
    row.push(camera("Last look", "/agent/look"));
    let shares = vec![1.0; row.len()];
    let mut world = Pane::view("3D", "World", "/world")
        .with(
            "Background",
            &Background::new(BackgroundKind::SolidColor).with_color(rgb(WORLD_BACKGROUND)),
        )
        .with(
            "LineGrid3D",
            // A metre grid a centimetre under the map, so the two never fight for a pixel.
            &LineGrid3D::new()
                .with_visible(true)
                .with_spacing(1.0)
                .with_plane(rerun::components::Plane3D::new([0.0, 0.0, 1.0], -0.01))
                .with_stroke_width(1.0)
                .with_color(rerun::Color::from_unmultiplied_rgba(255, 255, 255, 14)),
        );
    // Following, the viewer moves the eye with the robot and keeps only its direction: the
    // map's, or a default one before a map arrives.
    match (bounds, follow) {
        (Some(bounds), false) => {
            world = world.with("EyeControls3D", &eye(bounds, PITCH_DEG, aspect));
        }
        (bounds, true) => {
            let bounds = bounds.unwrap_or([-1.0, -1.0, 1.0, 1.0]);
            let eye = eye(bounds, FOLLOW_PITCH_DEG, aspect)
                .with_tracking_entity(format!("/{FOLLOW_PATH}"));
            world = world.with("EyeControls3D", &eye);
        }
        (None, false) => {}
    }
    let cameras = Pane::split(ContainerKind::Horizontal, row, &shares);
    let log_columns = TextLogColumns::new()
        .with_timeline_columns([TimelineColumn(encodings::TimelineColumn {
            visible: false.into(),
            timeline: "log_time".into(),
        })])
        .with_text_log_columns(
            [
                (TextLogColumnKind::EntityPath, false),
                (TextLogColumnKind::LogLevel, true),
                (TextLogColumnKind::Body, true),
            ]
            .map(|(kind, visible)| {
                TextLogColumn(encodings::TextLogColumn {
                    visible: visible.into(),
                    kind,
                })
            }),
        );
    // A plot shows its last two minutes up to now: the viewer's own window is centred on the time
    // cursor, so half of it would stay empty and a walk's start scroll away.
    let last_two_minutes =
        TimeAxis::new().with_view_range(rerun::blueprint::components::TimeRange(TimeRange {
            start: TimeRangeBoundary::CursorRelative(TimeInt(-PLOT_WINDOW_NS)),
            end: TimeRangeBoundary::CursorRelative(TimeInt(0)),
        }));
    let strip = Pane::tabs(
        vec![
            Pane::view("StateTimeline", "Mission", "/mission"),
            Pane::view("TextLog", "Agent", "/agent/log").with("TextLogColumns", &log_columns),
            Pane::view("TimeSeries", "Exploring", "/mapping"),
            Pane::view("TimeSeries", "Plots", "/plots").with("TimeAxis", &last_two_minutes),
        ],
        strip,
    );
    Pane::split(ContainerKind::Vertical, vec![world, cameras, strip], &ROWS)
}

/// One object alone: a 3D view rooted at it, a fine grid at its floor, and the eye in front of it,
/// to its left and a little above, far enough back that all of it is in view.
fn focus_pane(view: &FocusView) -> Pane {
    let [x, y, z] = view.centre;
    let distance = (1.6 * view.reach).max(1.2);
    let eye = EyeControls3D::new()
        .with_kind(Eye3DKind::Orbital)
        .with_position([x + 0.8 * distance, y - 0.55 * distance, z + 0.35 * distance])
        .with_look_target(view.centre)
        .with_eye_up([0.0, 0.0, 1.0]);
    let view = Pane::view("3D", &view.name, &view.origin)
        .with(
            "Background",
            &Background::new(BackgroundKind::SolidColor).with_color(rgb(WORLD_BACKGROUND)),
        )
        .with(
            "LineGrid3D",
            &LineGrid3D::new()
                .with_visible(true)
                .with_spacing(0.25)
                // Half a centimetre under the model, as the world grid is under the map.
                .with_plane(rerun::components::Plane3D::new(
                    [0.0, 0.0, 1.0],
                    view.floor - 0.005,
                ))
                .with_stroke_width(1.0)
                .with_color(rerun::Color::from_unmultiplied_rgba(255, 255, 255, 20)),
        )
        .with("EyeControls3D", &eye);
    // The viewport's root is a container, never a view.
    Pane::tabs(vec![view], 0)
}

/// Where the eye stands and what it looks at, over the map's known extent: south of it and
/// steeply above, so the map reads as a plan with x to the right, and far enough back that all
/// of it is in view in a pane `aspect` times as wide as high.
fn framing([x0, y0, x1, y1]: [f32; 4], pitch_deg: f32, aspect: f32) -> ([f32; 3], [f32; 3]) {
    let target = [f32::midpoint(x0, x1), f32::midpoint(y0, y1), 0.0];
    let (half_width, half_depth) = (0.5 * (x1 - x0), 0.5 * (y1 - y0));
    let pitch = pitch_deg.to_radians();
    // The south edge is the nearest to the eye, so it is the first to leave the pane: at the
    // bottom on a deep map, at the sides on a wide one.
    let slope = (0.5 * FOV_Y_DEG).to_radians().tan();
    let ahead = (half_depth * pitch.sin() / slope).max(half_width / (slope * aspect));
    let distance = (1.05 * (half_depth * pitch.cos() + ahead)).max(4.0);
    let position = [
        target[0],
        target[1] - distance * pitch.cos(),
        distance * pitch.sin(),
    ];
    (position, target)
}

fn eye(bounds: [f32; 4], pitch_deg: f32, aspect: f32) -> EyeControls3D {
    let (position, target) = framing(bounds, pitch_deg, aspect);
    EyeControls3D::new()
        .with_kind(Eye3DKind::Orbital)
        .with_position(position)
        .with_look_target(target)
        .with_eye_up([0.0, 0.0, 1.0])
}

/// Logs `root` into a blueprint of its own and sends it, active.
fn send(rec: &RecordingStream, root: &Pane) -> RecordingStreamResult<()> {
    let app = rec
        .store_info()
        .map_or_else(|| "nervros".into(), |info| info.application_id().clone());
    let (bp, storage) = RecordingStreamBuilder::new(app)
        .recording_id(RecordingId::random())
        .blueprint()
        .memory()?;
    // The viewer reads blueprint data on this timeline.
    bp.set_time_sequence("blueprint", 0);
    let (_, root) = root.log(&bp)?;
    bp.log(
        "viewport",
        &ViewportBlueprint::new()
            .with_root_container(RootContainer(root.into()))
            .with_auto_layout(AutoLayout(false.into()))
            .with_auto_views(AutoViews(false.into())),
    )?;
    let msgs = storage.take();
    let Some(blueprint_id) = msgs.first().map(|m| m.store_id().clone()) else {
        return Ok(());
    };
    rec.send_blueprint(
        msgs,
        BlueprintActivationCommand {
            blueprint_id,
            make_active: true,
            make_default: true,
        },
    );
    Ok(())
}

fn rgb([r, g, b]: [u8; 3]) -> rerun::Color {
    rerun::Color::from_rgb(r, g, b)
}

fn capitalised(name: &str) -> String {
    let mut c = name.chars();
    c.next()
        .map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_eye_looks_down_on_the_middle_of_the_map_from_the_south() {
        let ([x, y, z], target) = framing([-2.0, -1.0, 10.0, 7.0], PITCH_DEG, 1.6);
        let near = |a: f32, b: f32| (a - b).abs() < 1e-4;
        assert!(near(target[0], 4.0) && near(target[1], 3.0) && near(target[2], 0.0));
        assert!(near(x, 4.0), "straight from the south");
        assert!(y < -1.0, "standing beyond the map's south edge");
        let pitch = z.atan2(target[1] - y).to_degrees();
        assert!((pitch - PITCH_DEG).abs() < 0.01);
        let ([.., z_small], _) = framing([0.0, 0.0, 1.0, 1.0], PITCH_DEG, 1.6);
        assert!(
            z_small > 3.0,
            "a small map is not seen from a hand's breadth"
        );
    }

    #[test]
    fn a_map_framed_before_the_window_said_its_shape_is_framed_again() {
        let (rec, storage) = rerun::RecordingStreamBuilder::new("test").memory().unwrap();
        let layout = Layout::new(rec.clone(), Vec::new());
        let sent = || {
            rec.flush_blocking().unwrap();
            !storage.take().is_empty()
        };
        sent();
        layout.map([0.0, 0.0, 20.0, 12.0]);
        assert!(sent());
        layout.sized([600.0, 900.0]);
        assert!(sent(), "the first shape it hears");
        layout.sized([1600.0, 900.0]);
        assert!(!sent(), "a later one leaves the operator's view alone");

        let sized_first = Layout::new(rec.clone(), Vec::new());
        sized_first.sized([600.0, 900.0]);
        assert!(!sent(), "nothing is framed yet");
    }

    #[test]
    fn a_map_of_any_shape_is_in_view_to_its_corners_in_a_pane_of_any_shape() {
        let (sin, cos) = PITCH_DEG.to_radians().sin_cos();
        let top = (0.5 * FOV_Y_DEG).to_radians().tan();
        let maps = [[12.0, 8.0], [10.3, 11.1], [6.0, 20.0], [30.0, 5.0]];
        for ([width, depth], aspect) in maps
            .into_iter()
            .flat_map(|map| [0.6, 1.0, 1.6, 3.0].map(|aspect| (map, aspect)))
        {
            let ([_, eye_y, eye_z], target) = framing([0.0, 0.0, width, depth], PITCH_DEG, aspect);
            let case = format!("{width} x {depth} m, {aspect} wide");
            let mut closest = f32::INFINITY;
            for (x, y) in [(0.0, 0.0), (width, 0.0), (0.0, depth), (width, depth)] {
                let ahead = (y - eye_y) * cos + eye_z * sin;
                let up = (y - eye_y) * sin - eye_z * cos;
                assert!(ahead > 0.0, "{case}: a corner behind the eye");
                let spare =
                    (top - (up / ahead).abs()).min(top - ((x - target[0]) / ahead).abs() / aspect);
                assert!(spare >= 0.0, "{case}: ({x}, {y}) is out of view");
                closest = closest.min(spare);
            }
            assert!(closest < 0.1, "{case}: smaller than the pane allows");
        }
    }

    #[test]
    fn the_view_is_framed_again_only_while_the_map_grows() {
        let framed = [0.0, 0.0, 10.0, 8.0];
        assert!(!outgrows(framed, framed), "a map that holds still");
        assert!(
            !outgrows(framed, [-1.0, 0.0, 10.5, 8.0]),
            "a metre more is no reason"
        );
        assert!(
            outgrows(framed, [0.0, 0.0, 12.0, 8.0]),
            "two metres more to the east"
        );
        assert!(outgrows(framed, [0.0, -2.0, 10.0, 8.0]), "two to the south");
    }

    #[test]
    fn following_tracks_the_robot_and_the_overview_waits_for_a_map() {
        // What the world view's eye says: none, a fixed eye, or one that tracks.
        let eye_of = |root: &Pane| {
            let Pane::Split { panes, .. } = root else {
                return None;
            };
            let Pane::View { properties, .. } = &panes[0] else {
                return None;
            };
            let (_, batches) = properties.iter().find(|(n, _)| *n == "EyeControls3D")?;
            let tracking = EyeControls3D::descriptor_tracking_entity().component;
            Some(batches.iter().any(|b| b.descriptor.component == tracking))
        };
        assert_eq!(
            eye_of(&panes(&[], (None, 1.7), false, MISSION_TAB)),
            None,
            "no map: the viewer frames what it has"
        );
        assert_eq!(
            eye_of(&panes(
                &[],
                (Some([0.0, 0.0, 4.0, 3.0]), 1.7),
                false,
                MISSION_TAB
            )),
            Some(false)
        );
        assert_eq!(
            eye_of(&panes(&[], (None, 1.7), true, MISSION_TAB)),
            Some(true),
            "following needs no map"
        );
    }

    #[test]
    fn every_camera_gets_a_pane_and_the_strip_opens_on_the_mission() {
        let cameras = [
            ("chest".to_owned(), "/camera".to_owned()),
            ("head".to_owned(), "/cameras/head".to_owned()),
        ];
        let Pane::Split { panes, .. } = panes(&cameras, (None, 1.7), false, MISSION_TAB) else {
            panic!("the root is a split");
        };
        let Pane::Split { panes: row, .. } = &panes[1] else {
            panic!("the cameras are side by side");
        };
        let names: Vec<&str> = row
            .iter()
            .map(|p| match p {
                Pane::View { name, .. } => name.as_str(),
                Pane::Split { .. } => "",
            })
            .collect();
        assert_eq!(names, ["Chest", "Head", "Last look"]);
        let Pane::Split {
            panes: tabs,
            active,
            ..
        } = &panes[2]
        else {
            panic!("the strip is tabs");
        };
        assert_eq!(*active, Some(MISSION_TAB));
        let tab_name = |i: usize| match &tabs[i] {
            Pane::View { name, .. } => name.clone(),
            Pane::Split { .. } => String::new(),
        };
        assert_eq!(tab_name(MISSION_TAB), "Mission");
        assert_eq!(tab_name(AGENT_TAB), "Agent");
        assert_eq!(tab_name(PLOTS_TAB), "Plots");
        let Pane::Split { panes, .. } = super::panes(&cameras, (None, 1.7), false, PLOTS_TAB)
        else {
            panic!("the root is a split");
        };
        let Pane::Split { active, .. } = &panes[2] else {
            panic!("the strip is tabs");
        };
        assert_eq!(*active, Some(PLOTS_TAB), "a plot asked for is on show");
    }
}
