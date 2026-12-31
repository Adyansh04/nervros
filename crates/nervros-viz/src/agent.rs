//! The agent's events in the viewer: its plan, its plots, and what the robot's stacks draw.

use std::collections::BTreeMap;
use std::sync::Arc;

use nervros_core::session::Event;
use nervros_ros::RobotPort;
use rerun::RecordingStream;
use tokio::sync::broadcast;
use tokio::task::{AbortHandle, JoinSet};

use crate::ghost::Rehearsal;
use crate::plan::draw_preview;
use crate::signals::Signals;
use crate::tasks::plot;
use crate::{PLAN_PATH, PREVIEW_PATH, f32s, layers, put, put_static};

/// The robot's own colour, the window's teal: what a stack draws of the robot's next move.
const DRAWN_TEAL: [u8; 3] = [76, 201, 196];

/// Which plans the route on the map may be: the operator's pending plan, the one its approval
/// card asks for, and the running mission's.
#[derive(Debug, Default)]
struct Route {
    pending: Option<String>,
    asked: Option<u64>,
    running: Option<String>,
}

impl Route {
    /// Whether the preview of plan `hash` is one to draw.
    fn shows(&self, hash: &str) -> bool {
        [&self.pending, &self.running]
            .iter()
            .any(|h| h.as_deref() == Some(hash))
    }
}

/// Follows the operator's plan and the running mission on the map: its route and its end. True
/// when `event` was theirs.
fn follow_plan(rec: &RecordingStream, route: &mut Route, ghost: &Rehearsal, event: &Event) -> bool {
    match event {
        Event::MissionStarted { hash, .. } => {
            // The stacks' drawings from before it, as an arm preview, would read as part of it.
            put_static(rec, "world/drawn", &rerun::Clear::recursive());
            // The robot itself plays it now.
            ghost.send_replace(None);
            if route.pending.as_ref() != Some(hash) {
                clear_plan(rec, ghost);
            }
            route.running = Some(hash.clone());
            route.pending = None;
            true
        }
        // A preview that comes late, for a plan replaced or turned down since, draws nothing.
        Event::MissionPreview { hash, steps } => {
            if route.shows(hash) {
                draw_preview(rec, steps);
                if route.pending.as_ref() == Some(hash) {
                    ghost.send_replace(Some(Arc::new(steps.clone())));
                }
            }
            true
        }
        // A job's plan has its own card: the operator's plan keeps its route.
        Event::MissionPlanned {
            hash,
            by_job: false,
            ..
        } => {
            route.pending = Some(hash.clone());
            if route.running.is_none() {
                clear_plan(rec, ghost);
            }
            true
        }
        Event::ApprovalRequested { id, tool, .. } if tool == "run_mission" => {
            route.asked = Some(*id);
            false
        }
        Event::ApprovalResolved {
            id,
            approved: false,
            ..
        } if route.asked == Some(*id) => {
            route.pending = None;
            if route.running.is_none() {
                clear_plan(rec, ghost);
            }
            true
        }
        Event::MissionFinished { .. } => {
            route.running = None;
            clear_plan(rec, ghost);
            true
        }
        _ => false,
    }
}

pub(super) async fn agent(
    rec: RecordingStream,
    (robot, map_frame): (Arc<dyn RobotPort>, String),
    signals: Arc<Signals>,
    ghost: Rehearsal,
    mut events: broadcast::Receiver<Event>,
) {
    // Plots end with the bridge, like every other task it draws with.
    let mut plots = JoinSet::new();
    let mut running_plots: BTreeMap<String, AbortHandle> = BTreeMap::new();
    // The route drawn is the pending operator plan's or the running mission's, never another's.
    let mut route = Route::default();
    loop {
        // Finished plots are reaped here, as events come.
        while plots.try_join_next().is_some() {}
        running_plots.retain(|_, h| !h.is_finished());
        let event = match events.recv().await {
            Ok(e) => e,
            // A lost `MissionFinished` or `ApprovalResolved` would leave a route standing: draw
            // none until the next event says what is current.
            Err(broadcast::error::RecvError::Lagged(_)) => {
                route = Route::default();
                clear_plan(&rec, &ghost);
                continue;
            }
            Err(broadcast::error::RecvError::Closed) => return,
        };
        if follow_plan(&rec, &mut route, &ghost, &event) {
            continue;
        }
        match &event {
            Event::Plot {
                name,
                topic,
                msg_type,
                field,
                for_s,
            } => {
                // One plot per name: a second request replaces the first on the same entity.
                if let Some(old) = running_plots.remove(&layers::slug(name)) {
                    old.abort();
                }
                let source = (topic.as_str(), msg_type.as_str(), field.as_str());
                let handle = plots.spawn(plot(&signals, &robot, name, source, *for_s));
                running_plots.insert(layers::slug(name), handle);
            }
            Event::Drawn {
                layer,
                frame,
                points,
                label,
            } => {
                draw_line(
                    &rec,
                    (robot.as_ref(), &map_frame),
                    layer,
                    (frame, points),
                    label,
                );
            }
            _ => {}
        }
    }
}

/// A stack's line on the map, placed by TF from its frame now; no points clear it.
fn draw_line(
    rec: &RecordingStream,
    (robot, map): (&dyn RobotPort, &str),
    layer: &str,
    (frame, points): (&str, &[[f64; 3]]),
    label: &str,
) {
    let path = format!("world/drawn/{layer}");
    if points.is_empty() {
        put_static(rec, &path, &rerun::Clear::recursive());
        return;
    }
    let Ok(t) = robot.transform(map, frame) else {
        // The old line was the stack's last intent: leave none rather than a stale one.
        tracing::debug!(%frame, "a drawing's frame is not on the map");
        put_static(rec, &path, &rerun::Clear::recursive());
        return;
    };
    let on_map: Vec<[f32; 3]> = points.iter().map(|p| f32s(t.apply(*p))).collect();
    let [r, g, b] = DRAWN_TEAL;
    let colour = rerun::Color::from_rgb(r, g, b);
    put_static(
        rec,
        &path,
        &rerun::LineStrips3D::new([on_map.clone()])
            .with_colors([colour])
            .with_radii([0.02]),
    );
    if let (Some(start), Some(end)) = (on_map.first(), on_map.last()) {
        let mut dot = rerun::Points3D::new([*end])
            .with_colors([colour])
            .with_radii([0.03]);
        // A short drawing, as an arm's path, lies on the robot, where a label would hide it.
        let reach: f32 = start.iter().zip(end).map(|(a, b)| (a - b).powi(2)).sum();
        if reach.sqrt() > 1.0 {
            dot = dot.with_labels([label]);
        }
        put_static(rec, &format!("{path}/end"), &dot);
    }
}

/// Takes the preview, its ghost and the navigation stack's last path off the map.
fn clear_plan(rec: &RecordingStream, ghost: &Rehearsal) {
    for path in [PLAN_PATH, PREVIEW_PATH] {
        put(rec, path, &rerun::Clear::recursive());
    }
    ghost.send_replace(None);
}
