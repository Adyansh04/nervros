//! Cameras: each camera's recent frames, kept so a detection is drawn on the frame it came from.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use nervros_ros::{Frame, RobotPort};
use serde_json::{Value, json};

use super::{Detections, Instance, parse_detections};
use crate::profile::{CameraConfig, LookConfig, TopicRef};

/// The most one camera's kept frames may hold, bytes: a 640x480 colour camera at 30 Hz keeps 7 s
/// within it, past the age a detection is matched at by default.
const HISTORY_BYTES: usize = 192 * 1024 * 1024;

/// A camera that has sent nothing for this long has stopped, whatever its last frame shows.
const CAMERA_QUIET: Duration = Duration::from_secs(3);

/// How long a look waits for a camera's first frame: a node just started has none for a second
/// or two.
const FIRST_FRAME: Duration = Duration::from_secs(5);

/// How often masks are looked for again while waiting for the ones of a kept frame.
const DETECTION_POLL: Duration = Duration::from_millis(200);

/// The type of the service asked for new detections.
const LOOK_NOW_TYPE: &str = "canopy_msgs/srv/LookNow";

/// How long past its own limit that service is given to say there was no look.
const ANSWER_SLACK: Duration = Duration::from_secs(2);

/// Recent frames of one camera, as far back as a detection is matched, and when the newest
/// arrived.
#[derive(Debug)]
pub(crate) struct History {
    kept: Mutex<Kept>,
    /// How far from the newest frame's stamp a frame is kept, s.
    span_s: f64,
    /// The most the kept frames may hold, bytes; the newest is always kept.
    max_bytes: usize,
}

#[derive(Debug, Default)]
struct Kept {
    frames: VecDeque<Arc<Frame>>,
    bytes: usize,
    last: Option<Instant>,
}

impl History {
    /// Keeps frames within `max_age` of the newest, and the match tolerance past it.
    fn new(max_age: Duration, max_bytes: usize) -> Self {
        Self {
            kept: Mutex::default(),
            span_s: max_age.as_secs_f64() + super::DETECTION_MATCH_S,
            max_bytes,
        }
    }

    fn push(&self, f: Arc<Frame>) {
        let mut h = crate::lock(&self.kept);
        let newest_s = f.stamp_s;
        h.bytes += f.data.len();
        h.frames.push_back(f);
        // Either way of the newest: stamps start again when a simulator restarts.
        while h.frames.len() > 1 {
            let Some((stamp_s, bytes)) = h.frames.front().map(|o| (o.stamp_s, o.data.len())) else {
                break;
            };
            if (newest_s - stamp_s).abs() <= self.span_s && h.bytes <= self.max_bytes {
                break;
            }
            h.bytes -= bytes;
            h.frames.pop_front();
        }
        h.last = Some(Instant::now());
    }

    /// The kept frame with the stamp `stamp_s`, give or take `within` seconds.
    pub(crate) fn closest(&self, stamp_s: f64, within: f64) -> Option<Arc<Frame>> {
        crate::lock(&self.kept)
            .frames
            .iter()
            .min_by(|a, b| {
                (a.stamp_s - stamp_s)
                    .abs()
                    .total_cmp(&(b.stamp_s - stamp_s).abs())
            })
            .filter(|f| (f.stamp_s - stamp_s).abs() <= within)
            .cloned()
    }

    pub(crate) fn newest(&self) -> Option<Arc<Frame>> {
        crate::lock(&self.kept).frames.back().cloned()
    }

    /// How long since a frame arrived, once one has.
    fn quiet_for(&self) -> Option<Duration> {
        crate::lock(&self.kept).last.map(|t| t.elapsed())
    }

    pub(crate) fn recent(&self) -> Vec<Arc<Frame>> {
        crate::lock(&self.kept).frames.iter().cloned().collect()
    }
}

/// Why no detections can be drawn, and whether the detector's next ones may be.
struct Missed {
    why: String,
    may_pass: bool,
}

impl Missed {
    fn for_now(why: String) -> Self {
        Self {
            why,
            may_pass: true,
        }
    }

    fn for_good(why: String) -> Self {
        Self {
            why,
            may_pass: false,
        }
    }
}

/// One camera and its recent frames.
#[derive(Debug)]
pub struct Camera {
    /// The name calls use.
    pub name: String,
    /// Its topics.
    pub config: CameraConfig,
    pub(crate) history: Arc<History>,
    /// The frames its detector reads, when they are not `history`'s.
    pub(crate) detected: Option<Arc<History>>,
    /// Detections of a frame older than this, against the newest, are of another moment.
    pub(crate) max_age: Duration,
    /// The service asked for new detections when the newest are older.
    pub(crate) refresh: Option<String>,
    /// What the world model calls the robot whose camera it is.
    pub(crate) asker: String,
    /// At most this many marks, the surest first: a mark's number means one thing in every tool.
    pub(crate) max_marks: usize,
}

impl Camera {
    /// The newest frame, waiting a moment for a first one just after start-up.
    ///
    /// # Errors
    ///
    /// As [`Self::newest`], once the wait is over.
    pub async fn newest_soon(&self) -> Result<Arc<Frame>, String> {
        let deadline = tokio::time::Instant::now() + FIRST_FRAME;
        while self.history.newest().is_none() && tokio::time::Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(100)).await;
        }
        self.newest()
    }

    /// The newest frame, or why there is none.
    ///
    /// # Errors
    ///
    /// No frame has arrived yet, or none for a while: an old frame is not what the camera sees.
    pub fn newest(&self) -> Result<Arc<Frame>, String> {
        let frame = self.history.newest().ok_or_else(|| {
            format!(
                "no frame from the {} camera ({}) yet",
                self.name, self.config.image
            )
        })?;
        match self.history.quiet_for() {
            Some(quiet) if quiet > CAMERA_QUIET => Err(format!(
                "the {} camera ({}) has sent nothing for {:.0} s",
                self.name,
                self.config.image,
                quiet.as_secs_f64()
            )),
            _ => Ok(frame),
        }
    }

    /// The detections to draw and the frame they came from; without a detector, or with none
    /// that match a kept frame within the age the profile allows, the newest frame unmarked and
    /// why, rather than marks on a frame they were not cut from.
    pub(crate) async fn marked(
        &self,
        robot: &dyn RobotPort,
        newest: Arc<Frame>,
    ) -> (Detections, Arc<Frame>, f64, Option<String>) {
        let unmarked = |frame: Arc<Frame>, why: Option<String>| {
            let dets = Detections {
                stamp_s: frame.stamp_s,
                instances: Vec::new(),
            };
            (dets, frame, 0.0, why)
        };
        let Some(topic) = &self.config.detections else {
            return unmarked(newest, None);
        };
        // Ages count from what the camera shows now, which the waits below move on.
        let shown = || self.newest().unwrap_or_else(|_| Arc::clone(&newest));
        let mut refused = String::new();
        if let Some(service) = &self.refresh {
            // What is there already decides whether to ask. Then the first new detections do: the
            // look goes on past them, for as long as canopy's map leaves something in doubt.
            let mut look = std::pin::pin!(self.ask_to_look(robot, service));
            loop {
                let there = self.matched(robot, topic, &shown(), Duration::ZERO).await;
                if let Ok(there) = there {
                    return self.surest(there);
                }
                tokio::select! {
                    looked = &mut look => {
                        if let Err(why) = looked {
                            refused = format!("; {service} gave no new look: {why}");
                        }
                        break;
                    }
                    () = tokio::time::sleep(DETECTION_POLL) => {}
                }
            }
        }
        // Just after start-up the newest masks can be of a frame taken before any was kept, and
        // the detector's next ones match: wait for those while masks may still be that old.
        let deadline = tokio::time::Instant::now() + self.max_age;
        loop {
            let newest = shown();
            // A detector may publish less often than any fixed wait; detections older than
            // max_age are refused anyway.
            let missed = match self.matched(robot, topic, &newest, self.max_age).await {
                Ok(there) => return self.surest(there),
                Err(missed) => missed,
            };
            if !missed.may_pass || tokio::time::Instant::now() >= deadline {
                return unmarked(newest, Some(missed.why + refused.as_str()));
            }
            tokio::time::sleep(DETECTION_POLL).await;
        }
    }

    /// As many of the detections as get a mark, the surest.
    fn surest(
        &self,
        (mut dets, frame, age): (Detections, Arc<Frame>, f64),
    ) -> (Detections, Arc<Frame>, f64, Option<String>) {
        dets.instances.truncate(self.max_marks);
        (dets, frame, age, None)
    }

    /// The newest frame its detector has looked through, with all that it found there.
    ///
    /// # Errors
    ///
    /// Why there is none of late.
    pub(crate) async fn looked_through(
        &self,
        robot: &dyn RobotPort,
    ) -> Result<(Arc<Frame>, Vec<Instance>), String> {
        let topic = self.config.detections.as_ref();
        let topic = topic.ok_or_else(|| format!("the {} camera has no detector", self.name))?;
        let newest = self.newest()?;
        let found = self.matched(robot, topic, &newest, Duration::ZERO).await;
        let (dets, frame, _) = found.map_err(|missed| missed.why)?;
        Ok((frame, dets.instances))
    }

    /// The newest detections, the surest first, and the kept frame they were cut from, with that
    /// frame's age against `newest`, waiting up to `wait` for a first message.
    async fn matched(
        &self,
        robot: &dyn RobotPort,
        topic: &TopicRef,
        newest: &Frame,
        wait: Duration,
    ) -> Result<(Detections, Arc<Frame>, f64), Missed> {
        let msg = robot
            .latest_shared(&topic.topic, &topic.msg_type, wait)
            .await
            .map_err(|e| Missed::for_good(format!("no detections ({e})")))?;
        let mut dets = parse_detections(&msg);
        // Either way: detections much newer than the newest frame mean a stalled camera.
        let age = newest.stamp_s - dets.stamp_s;
        let stale = age.abs() > self.max_age.as_secs_f64();
        if stale && (age < 0.0 || self.detected.is_none()) {
            return Err(Missed::for_good(format!(
                "the detections are {:.1} s apart from the camera's newest frame; the detector \
                 or the camera may be stopped",
                age.abs()
            )));
        }
        if stale {
            // A detector of frames of its own, such as a still base's, has none while the robot
            // moves: old masks are what to expect then, not a fault.
            return Err(Missed::for_now(format!(
                "the newest detections are {age:.1} s old: this camera's detector marks only the \
                 frames it reads, such as ones taken while the robot stands still"
            )));
        }
        let frame = self.frame_of(dets.stamp_s).ok_or_else(|| {
            Missed::for_now("the frame the detections came from is no longer kept".to_owned())
        })?;
        dets.instances.sort_by(|a, b| b.score.total_cmp(&a.score));
        Ok((dets, frame, age))
    }

    /// Has canopy look through this camera now, until its map has what it needs of the view; the
    /// detector's answers to the frames it takes are out before this returns.
    async fn ask_to_look(&self, robot: &dyn RobotPort, service: &str) -> Result<(), String> {
        let request = json!({
            "robot": self.asker,
            "cameras": [self.name],
            "also": [],
            "save": false,
            "timeout_s": self.max_age.as_secs_f64(),
        });
        let answer = robot
            .call(service, LOOK_NOW_TYPE, request, self.max_age + ANSWER_SLACK)
            .await
            .map_err(|e| e.to_string())?;
        if answer["success"] == true {
            return Ok(());
        }
        Err(answer["message"]
            .as_str()
            .unwrap_or("no reason given")
            .to_owned())
    }

    /// The kept frame that detections stamped `stamp_s` were cut from: one its detector reads,
    /// or one of its own.
    pub(crate) fn frame_of(&self, stamp_s: f64) -> Option<Arc<Frame>> {
        self.detected
            .iter()
            .chain(std::iter::once(&self.history))
            .find_map(|frames| frames.closest(stamp_s, super::DETECTION_MATCH_S))
    }
}

/// Starts keeping the frames of an image topic a detection up to `max_age` old may be matched to.
fn keep(
    robot: &Arc<dyn RobotPort>,
    topic: &str,
    max_age: Duration,
) -> Result<Arc<History>, nervros_ros::RosError> {
    let mut frames = robot.frames(topic)?;
    let history = Arc::new(History::new(max_age, HISTORY_BYTES));
    let kept = Arc::clone(&history);
    tokio::spawn(async move {
        loop {
            let latest = frames.borrow_and_update().clone();
            if let Some(f) = latest {
                kept.push(f);
            }
            if frames.changed().await.is_err() {
                break;
            }
        }
    });
    Ok(history)
}

/// Every camera the profile names, `[look]`'s own first, each keeping its recent frames.
#[derive(Debug)]
pub struct Cameras(Vec<Camera>);

impl Cameras {
    /// Starts keeping frames of every camera of the robot the world model calls `asker`. Must be
    /// called inside a tokio runtime.
    ///
    /// # Errors
    ///
    /// An image subscription could not be created.
    pub fn start(
        look: &LookConfig,
        asker: &str,
        robot: &Arc<dyn RobotPort>,
    ) -> Result<Arc<Self>, nervros_ros::RosError> {
        let mut cameras = Vec::new();
        for (name, config) in look.all_cameras() {
            let history = keep(robot, &config.image, look.max_age)?;
            let detected = config
                .detection_image
                .as_deref()
                .map(|topic| keep(robot, topic, look.max_age))
                .transpose()?;
            cameras.push(Camera {
                name,
                config,
                history,
                detected,
                max_age: look.max_age,
                refresh: look.refresh.clone(),
                asker: asker.to_owned(),
                max_marks: look.max_marks,
            });
        }
        Ok(Arc::new(Self(cameras)))
    }

    /// A camera by name, or the default one for `None`.
    ///
    /// # Errors
    ///
    /// No camera has that name.
    pub fn get(&self, name: Option<&str>) -> Result<&Camera, String> {
        let Some(name) = name.map(str::trim).filter(|n| !n.is_empty()) else {
            return self.0.first().ok_or_else(|| "no camera".to_owned());
        };
        self.0.iter().find(|c| c.name == name).ok_or_else(|| {
            format!(
                "no camera `{name}`; the cameras are {}",
                self.names().join(", ")
            )
        })
    }

    /// The names, the default first.
    #[must_use]
    pub fn names(&self) -> Vec<&str> {
        self.0.iter().map(|c| c.name.as_str()).collect()
    }

    /// Adds a `camera` argument to a tool's parameters when there is more than one camera.
    pub(crate) fn add_argument(&self, parameters: &mut Value) {
        if self.0.len() < 2 {
            return;
        }
        let about: Vec<String> = self
            .0
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let default = if i == 0 { " (default)" } else { "" };
                match &c.config.about {
                    Some(a) => format!("{}{default}: {a}", c.name),
                    None => format!("{}{default}.", c.name),
                }
            })
            .collect();
        parameters["properties"]["camera"] = json!({
            "type": "string",
            "enum": self.names(),
            "description": format!("Which camera. {}", about.join(" "))
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(stamp_s: f64, size: usize) -> Arc<Frame> {
        Arc::new(Frame {
            stamp_s,
            frame_id: "camera".to_owned(),
            width: 1,
            height: 1,
            encoding: "mono8".to_owned(),
            step: 1,
            is_bigendian: false,
            data: bytes::Bytes::from(vec![0; size]),
        })
    }

    #[test]
    fn frames_are_kept_as_far_back_as_a_detection_is_matched() {
        let history = History::new(Duration::from_secs(5), HISTORY_BYTES);
        for k in 0..=300 {
            history.push(frame(f64::from(k) / 30.0, 16));
        }
        let kept = history.recent();
        let oldest = kept.first().map_or(f64::NAN, |f| f.stamp_s);
        assert!(
            oldest >= 10.0 - 5.0 - super::super::DETECTION_MATCH_S - 1e-9,
            "{oldest}"
        );
        assert!(
            oldest <= 5.0,
            "a 30 Hz camera keeps 5 s, not 40 frames: {oldest}"
        );
        assert!(history.closest(5.1, 0.02).is_some());
    }

    #[test]
    fn a_stamp_that_runs_backwards_drops_the_earlier_run() {
        let history = History::new(Duration::from_secs(5), HISTORY_BYTES);
        for k in 0..10 {
            history.push(frame(100.0 + f64::from(k), 16));
        }
        history.push(frame(0.5, 16));
        assert_eq!(history.recent().len(), 1);
    }

    #[test]
    fn the_byte_cap_keeps_the_newest_frames() {
        let history = History::new(Duration::from_hours(1), 100);
        for k in 0..10 {
            history.push(frame(f64::from(k), 30));
        }
        let kept: Vec<f64> = history.recent().iter().map(|f| f.stamp_s).collect();
        assert_eq!(kept, [7.0, 8.0, 9.0]);
        let lone = History::new(Duration::from_secs(1), 10);
        lone.push(frame(0.0, 50));
        assert_eq!(lone.recent().len(), 1, "the newest stays, however large");
    }
}
