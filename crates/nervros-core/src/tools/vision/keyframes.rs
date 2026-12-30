//! Keyframes: each camera's frame kept on disk when its view changes, so "when did the mug go" is
//! answered from the hours before, not the seconds a camera's history holds. A frame is kept when
//! it differs enough from that camera's last kept one; the oldest go once past the profile's age
//! or size.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use image::GrayImage;
use nervros_ros::{Frame, RobotPort, Transform};
use tokio::task::JoinHandle;

use super::{Cameras, Instance, blur};
use crate::profile::KeyframesConfig;

/// The side of the grey thumbnail two frames are compared by.
const THUMB: (u32, u32) = (32, 18);
/// The mean difference of the thumbnails, out of 255, that makes a frame worth keeping: a person
/// walking through or an object moved, not sensor noise or a flicker of light.
const CHANGE: f64 = 6.0;
/// How often the oldest frames are removed, in looks.
const PRUNE_EVERY: u32 = 30;
/// How far along the floor a view must point to have a heading: 15 degrees off the vertical.
const FACES: f64 = 0.26;

/// One kept frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Keyframe {
    /// The camera's name.
    pub camera: String,
    /// When it was kept, milliseconds since 1970.
    pub at_ms: u64,
    /// The frame's own stamp, milliseconds on the robot's clock, as the world model's are.
    pub stamp_ms: u64,
    /// Which way the camera looked, degrees from the map's x axis counterclockwise, 0 to 359;
    /// none when the robot did not know where it was.
    pub facing_deg: Option<u16>,
    /// The JPEG.
    pub path: PathBuf,
}

/// The kept frames of every camera, and the task that keeps them.
#[derive(Debug)]
pub struct Keyframes {
    dir: PathBuf,
    keeper: Mutex<Option<JoinHandle<()>>>,
}

impl Keyframes {
    /// Keeps `cameras`' frames under `dir`, one folder per camera, with which way they look in
    /// `robot`'s frame `map`. Must be called inside a tokio runtime.
    #[must_use]
    pub fn start(
        config: KeyframesConfig,
        cameras: Arc<Cameras>,
        (robot, map): (Arc<dyn RobotPort>, String),
        dir: PathBuf,
    ) -> Arc<Self> {
        let keeper = tokio::spawn(keep(config, cameras, (robot, map), dir.clone()));
        Arc::new(Self {
            dir,
            keeper: Mutex::new(Some(keeper)),
        })
    }

    /// The frames kept under `dir` before, with nobody adding to them.
    #[must_use]
    pub fn kept_in(dir: PathBuf) -> Arc<Self> {
        Arc::new(Self {
            dir,
            keeper: Mutex::new(None),
        })
    }

    /// The kept frames from `from_ms` to `to_ms`, oldest first: of `camera`, or of every one.
    #[must_use]
    pub fn between(&self, camera: Option<&str>, from_ms: u64, to_ms: u64) -> Vec<Keyframe> {
        let mut out: Vec<Keyframe> = cameras_in(&self.dir)
            .into_iter()
            .filter(|c| camera.is_none_or(|want| want == c))
            .flat_map(|c| frames_of(&self.dir, &c))
            .filter(|k| (from_ms..=to_ms).contains(&k.at_ms))
            .collect();
        out.sort_by_key(|k| k.at_ms);
        out
    }

    /// Deletes `frames`; what could not be deleted and why, in one line.
    #[must_use]
    pub fn remove(&self, frames: &[Keyframe]) -> Option<String> {
        let failed: Vec<String> = frames
            .iter()
            .filter_map(|k| match std::fs::remove_file(&k.path) {
                Err(e) if e.kind() != std::io::ErrorKind::NotFound => {
                    Some(format!("{}: {e}", k.path.display()))
                }
                _ => None,
            })
            .collect();
        let first = failed.first()?;
        Some(format!(
            "{} not deleted, such as {first}",
            crate::counted(failed.len(), "picture")
        ))
    }
}

impl Drop for Keyframes {
    fn drop(&mut self) {
        if let Some(keeper) = crate::lock(&self.keeper).take() {
            keeper.abort();
        }
    }
}

/// Looks at each camera's newest frame every `period_s`, keeping the ones that changed.
async fn keep(
    config: KeyframesConfig,
    cameras: Arc<Cameras>,
    (robot, map): (Arc<dyn RobotPort>, String),
    dir: PathBuf,
) {
    // The profile's check keeps period_s finite and positive; 0.2 s is the floor of sense.
    let period =
        Duration::try_from_secs_f64(config.period_s.max(0.2)).unwrap_or(Duration::from_secs(2));
    let mut last: Vec<(String, f64, GrayImage)> = Vec::new();
    let mut looks = 0u32;
    // Whether a detector has used the label to blur, or it was said that none has.
    let mut named = config.blur.is_none();
    // Said once a run of failures, not every look: a full disk fails every one.
    let mut failing = false;
    loop {
        tokio::time::sleep(period).await;
        for name in cameras.names() {
            let Some(Candidate { frame, hidden, now }) =
                candidate(&cameras, name, config.blur.as_deref(), robot.as_ref()).await
            else {
                continue;
            };
            let seen = last.iter().find(|(n, ..)| n == name);
            if seen.is_some_and(|(_, stamp, _)| *stamp >= frame.stamp_s) {
                continue;
            }
            let before = seen.map(|(.., thumb)| thumb.clone());
            named |= !hidden.is_empty();
            let pose = robot.transform(&map, &frame.frame_id).ok();
            let facing = pose.and_then(facing_deg);
            let (name, folder, edge) = (name.to_owned(), dir.join(name), config.edge_px);
            // Tens of milliseconds of pixels and a file: off the threads that serve the stop.
            let kept = tokio::task::spawn_blocking(move || {
                let mut rgb = frame.to_rgb().map_err(|e| e.to_string())?;
                let thumb = thumbnail(&rgb);
                if before.is_some_and(|b| same_view(&b, &thumb)) {
                    return Ok(None);
                }
                for region in &hidden {
                    blur(&mut rgb, region);
                }
                // Where the camera looks now, it looked then only if it still shows the same.
                let still = now.is_none_or(|now| {
                    now.to_rgb()
                        .is_ok_and(|now| same_view(&thumbnail(&now), &thumb))
                });
                // Its age is the wall clock's: a camera's stamps may be a simulator's or a
                // recording's.
                let mut name = format!("{}_{}", millis(crate::now_s()), millis(frame.stamp_s));
                if let Some(deg) = facing.filter(|_| still) {
                    let _ = write!(name, "_{deg}");
                }
                save(&folder, &rgb, &name, edge).map_err(|e| e.to_string())?;
                Ok::<_, String>(Some((frame.stamp_s, thumb)))
            })
            .await
            .map_err(|e| e.to_string())
            .and_then(|kept| kept);
            match kept {
                Ok(Some((stamp, thumb))) => {
                    failing = false;
                    last.retain(|(n, ..)| *n != name);
                    last.push((name, stamp, thumb));
                }
                Ok(None) => {}
                Err(e) => {
                    if !failing {
                        tracing::warn!(error = %e, camera = %name, "a keyframe was not kept");
                    }
                    failing = true;
                }
            }
        }
        looks += 1;
        if looks.is_multiple_of(PRUNE_EVERY) {
            if !std::mem::replace(&mut named, true) {
                tracing::warn!(
                    label = config.blur.as_deref(),
                    "no detection has had the label to blur so far: is it one of the detectors'?"
                );
            }
            let (dir, keep_h, max_mb) = (dir.clone(), config.keep_h, config.max_mb);
            let now_ms = millis(crate::now_s());
            let _ = tokio::task::spawn_blocking(move || prune(&dir, now_ms, keep_h, max_mb)).await;
        }
    }
}

/// A frame that may be kept.
struct Candidate {
    frame: Arc<Frame>,
    /// What to blur in it.
    hidden: Vec<Instance>,
    /// What the camera shows by now, when that is a later frame.
    now: Option<Arc<Frame>>,
}

/// Camera `name`'s newest frame, or with something to `blur` the newest that its detector has looked
/// through; none when there is none of late.
async fn candidate(
    cameras: &Cameras,
    name: &str,
    blur: Option<&str>,
    robot: &dyn RobotPort,
) -> Option<Candidate> {
    let camera = cameras.get(Some(name)).ok()?;
    let newest = camera.newest().ok()?;
    let Some(what) = blur else {
        return Some(Candidate {
            frame: newest,
            hidden: Vec::new(),
            now: None,
        });
    };
    let (frame, mut hidden) = camera.looked_through(robot).await.ok()?;
    hidden.retain(|instance| instance.label.eq_ignore_ascii_case(what));
    let now = (newest.stamp_s > frame.stamp_s).then_some(newest);
    Some(Candidate { frame, hidden, now })
}

/// Whether two thumbnails show the same view: noise and a flicker of light aside.
pub(crate) fn same_view(a: &GrayImage, b: &GrayImage) -> bool {
    difference(a, b) < CHANGE
}

/// A frame's grey thumbnail, which a change of view shows in and noise does not.
pub(crate) fn thumbnail(rgb: &image::RgbImage) -> GrayImage {
    // Grey straight from the frame: no copy of its RGB on the way.
    let grey: GrayImage = image::imageops::grayscale(rgb);
    image::imageops::resize(
        &grey,
        THUMB.0,
        THUMB.1,
        image::imageops::FilterType::Triangle,
    )
}

/// The mean absolute difference of two thumbnails, out of 255.
fn difference(a: &GrayImage, b: &GrayImage) -> f64 {
    let total: u64 = a
        .pixels()
        .zip(b.pixels())
        .map(|(p, q)| u64::from(p.0[0].abs_diff(q.0[0])))
        .sum();
    let count = u64::from(THUMB.0 * THUMB.1);
    #[expect(clippy::cast_precision_loss, reason = "a mean of at most 255")]
    let mean = total as f64 / count as f64;
    mean
}

/// The heading of a camera at `pose`: optical frames look along z. None for one that looks so
/// steeply up or down that it faces nowhere.
fn facing_deg(pose: Transform) -> Option<u16> {
    let ahead = pose.apply([0.0, 0.0, 1.0]);
    let [x, y, _] = pose.translation;
    let (dx, dy) = (ahead[0] - x, ahead[1] - y);
    if dx.hypot(dy) < FACES {
        return None;
    }
    let deg = dy.atan2(dx).to_degrees();
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "0 to 360"
    )]
    let whole = deg.rem_euclid(360.0).round() as u16;
    Some(whole % 360)
}

/// Writes `rgb` as `<folder>/<name>.jpg`, its longest side cut to `edge` px: whole when it shows
/// up, by a rename, but not synced to disk, as a frame lost to a crash costs nothing. The name is
/// `<kept>_<stamp>_<facing>`: the wall clock's time and the frame's own stamp in ms, and where the
/// camera looked in degrees, when that is known.
fn save(folder: &Path, rgb: &image::RgbImage, name: &str, edge: u32) -> std::io::Result<()> {
    std::fs::create_dir_all(folder)?;
    let small = nervros_ros::image::capped(rgb, edge);
    let jpeg = crate::vision::jpeg(&small).map_err(std::io::Error::other)?;
    let partial = folder.join(format!("{name}.part"));
    let written = std::fs::write(&partial, &jpeg)
        .and_then(|()| std::fs::rename(&partial, folder.join(format!("{name}.jpg"))));
    // A partial frame would never be listed, counted or pruned.
    if written.is_err() {
        let _ = std::fs::remove_file(&partial);
    }
    written
}

/// Removes the frames older than `keep_h`, then the oldest until all fit in `max_mb`.
fn prune(dir: &Path, now_ms: u64, keep_h: f64, max_mb: u64) {
    let oldest = now_ms.saturating_sub(millis(keep_h * 3600.0));
    let mut kept: Vec<(Keyframe, u64)> = Vec::new();
    for camera in cameras_in(dir) {
        // A partial frame a crash left behind is never listed: gone once a minute old, past any
        // write still on its way.
        for partial in partials_of(dir, &camera)
            .into_iter()
            .filter(|p| p.at_ms.saturating_add(60_000) < now_ms)
        {
            let _ = std::fs::remove_file(&partial.path);
        }
        for k in frames_of(dir, &camera) {
            if k.at_ms < oldest {
                let _ = std::fs::remove_file(&k.path);
            } else {
                let size = std::fs::metadata(&k.path).map_or(0, |m| m.len());
                kept.push((k, size));
            }
        }
    }
    kept.sort_by_key(|(k, _)| k.at_ms);
    let mut total: u64 = kept.iter().map(|(_, size)| size).sum();
    let most = max_mb.saturating_mul(1024 * 1024);
    for (k, size) in kept {
        if total <= most {
            break;
        }
        if std::fs::remove_file(&k.path).is_ok() {
            total -= size;
        }
    }
}

/// The cameras with a folder under `dir`.
fn cameras_in(dir: &Path) -> Vec<String> {
    std::fs::read_dir(dir)
        .map(|entries| {
            entries
                .filter_map(Result::ok)
                .filter(|e| e.path().is_dir())
                .filter_map(|e| e.file_name().into_string().ok())
                .collect()
        })
        .unwrap_or_default()
}

/// A camera's kept frames, in no order.
fn frames_of(dir: &Path, camera: &str) -> Vec<Keyframe> {
    files_of(dir, camera, "jpg")
}

/// A camera's partial frames, a write's leftovers, in no order.
fn partials_of(dir: &Path, camera: &str) -> Vec<Keyframe> {
    files_of(dir, camera, "part")
}

/// A camera's `<kept>_<stamp>_<facing>.<extension>` files, in no order; one named by a single time
/// has it for both.
fn files_of(dir: &Path, camera: &str, extension: &str) -> Vec<Keyframe> {
    std::fs::read_dir(dir.join(camera))
        .map(|entries| {
            entries
                .filter_map(Result::ok)
                .filter_map(|e| {
                    let path = e.path();
                    let name = path.file_stem()?.to_str()?;
                    let mut parts = name.split('_');
                    let at_ms = parts.next()?.parse().ok()?;
                    let stamp_ms = parts.next().map_or(Some(at_ms), |s| s.parse().ok())?;
                    let facing_deg = parts.next().and_then(|d| d.parse().ok());
                    (path.extension()? == extension).then(|| Keyframe {
                        camera: camera.to_owned(),
                        at_ms,
                        stamp_ms,
                        facing_deg,
                        path,
                    })
                })
                .collect()
        })
        .unwrap_or_default()
}

/// Seconds as whole milliseconds; none before 1970.
#[must_use]
pub fn millis(seconds: f64) -> u64 {
    std::time::Duration::try_from_secs_f64(seconds.max(0.0))
        .map_or(0, |d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::LookConfig;
    use bytes::Bytes;
    use nervros_ros::fake::FakeRobot;
    use serde_json::json;

    fn frame(stamp_s: f64, shade: u8) -> Frame {
        Frame {
            stamp_s,
            frame_id: "camera".into(),
            width: 64,
            height: 48,
            encoding: "rgb8".into(),
            step: 64 * 3,
            is_bigendian: false,
            data: Bytes::from(vec![shade; 64 * 48 * 3]),
        }
    }

    /// The frames kept of a chequered view, "person" to be blurred, with these `masks` from its detector.
    async fn kept_without_people(masks: serde_json::Value) -> Vec<image::GrayImage> {
        let squares = (0..64 * 48).flat_map(|i| {
            [if (i % 64 / 2 + i / 128) % 2 == 0 {
                0
            } else {
                240
            }; 3]
        });
        let chequered = Frame {
            data: squares.collect(),
            ..frame(10.0, 0)
        };
        let fake = FakeRobot::new()
            .with_frame("/camera", chequered)
            .with_topic("/m", masks);
        let robot: Arc<dyn RobotPort> = Arc::new(fake);
        let look: LookConfig = toml::from_str(
            "image = \"/camera\"\ndetections = { topic = \"/m\", type = \"canopy_msgs/msg/InstanceMaskArray\" }\n",
        )
        .unwrap();
        let cameras = Cameras::start(&look, "", &robot).unwrap();
        let dir = tempfile::tempdir().unwrap();
        let config = toml::from_str("period_s = 0.2\nblur = \"Person\"\n").unwrap();
        let port = (robot, "map".to_owned());
        let kept = Keyframes::start(config, cameras, port, dir.path().to_owned());
        tokio::time::sleep(Duration::from_millis(700)).await;
        kept.between(None, 0, u64::MAX)
            .iter()
            .map(|k| image::open(&k.path).unwrap().to_luma8())
            .collect()
    }

    #[test]
    fn a_camera_that_looks_straight_down_faces_nowhere() {
        // Turned about y: an optical frame's z, up at first, then along x, then down.
        let pitched = |deg: f64| Transform {
            translation: [1.0, 2.0, 1.2],
            rotation: [
                0.0,
                (deg / 2.0).to_radians().sin(),
                0.0,
                (deg / 2.0).to_radians().cos(),
            ],
        };
        assert_eq!(facing_deg(pitched(90.0)), Some(0));
        assert_eq!(
            facing_deg(pitched(150.0)),
            Some(0),
            "30 degrees off the floor's normal"
        );
        assert_eq!(facing_deg(pitched(172.0)), None);
        assert_eq!(facing_deg(pitched(5.0)), None);
    }

    #[tokio::test]
    async fn a_kept_frame_shows_nothing_of_what_is_to_be_blurred() {
        let mask = |label: &str, x: u32| {
            json!({"label": label, "score": 0.9, "data": vec![255; 24 * 36],
                   "roi": {"x_offset": x, "y_offset": 12, "width": 24, "height": 36}})
        };
        let kept = kept_without_people(json!({"header": {"stamp": {"sec": 10, "nanosec": 0}},
            "instances": [mask("sofa", 0), mask("person", 24)]}))
        .await;
        assert_eq!(kept.len(), 1);
        let steepest = |xs: std::ops::Range<u32>| {
            let shade = |x| i32::from(kept[0].get_pixel(x, 20).0[0]);
            xs.map(|x| (shade(x) - shade(x + 1)).abs()).max().unwrap()
        };
        assert!(steepest(26..46) < 40, "the person is blurred");
        assert!(steepest(2..20) > 150, "the sofa is not");
    }

    #[tokio::test]
    async fn a_frame_nobody_looked_through_for_people_is_not_kept() {
        let of_another = json!({"header": {"stamp": {"sec": 2, "nanosec": 0}}, "instances": []});
        assert!(kept_without_people(of_another).await.is_empty());
    }

    #[tokio::test]
    async fn a_frame_is_kept_when_the_view_changes_and_found_by_its_time() {
        // An optical frame that looks along the map's y: its z axis there, its y down.
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let looks = Transform {
            translation: [1.0, 1.0, 1.2],
            rotation: [-half, 0.0, 0.0, half],
        };
        let fake = Arc::new(
            FakeRobot::new()
                .with_frame("/camera", frame(10.0, 40))
                .with_transform("map", "camera", looks),
        );
        let robot: Arc<dyn RobotPort> = Arc::clone(&fake) as Arc<dyn RobotPort>;
        let look: LookConfig = toml::from_str(
            "image = \"/camera\"\ndetections = { topic = \"/m\", type = \"canopy_msgs/msg/InstanceMaskArray\" }\n",
        )
        .unwrap();
        let cameras = Cameras::start(&look, "", &robot).unwrap();
        let dir = tempfile::tempdir().unwrap();
        let config = KeyframesConfig {
            period_s: 0.2,
            keep_h: 1.0,
            max_mb: 10,
            edge_px: 64,
            blur: None,
        };
        let port = (Arc::clone(&robot), "map".to_owned());
        let keyframes = Keyframes::start(config, cameras, port, dir.path().to_owned());
        let count = |n| {
            let keyframes = Arc::clone(&keyframes);
            async move {
                for _ in 0..50 {
                    if keyframes.between(None, 0, u64::MAX).len() == n {
                        return true;
                    }
                    tokio::time::sleep(Duration::from_millis(100)).await;
                }
                false
            }
        };
        assert!(count(1).await, "the first frame is kept");
        fake.set_frame("/camera", frame(11.0, 41));
        tokio::time::sleep(Duration::from_millis(700)).await;
        assert_eq!(
            keyframes.between(None, 0, u64::MAX).len(),
            1,
            "a flicker is not"
        );
        let before_ms = millis(crate::now_s());
        fake.set_frame("/camera", frame(12.0, 200));
        assert!(count(2).await, "a changed view is");
        let later = keyframes.between(Some("main"), before_ms, u64::MAX);
        assert_eq!(later.len(), 1, "found by when it was kept");
        assert_eq!(later[0].stamp_ms, 12_000, "with the stamp the camera gave");
        assert_eq!(later[0].facing_deg, Some(90), "and which way it looked");
        assert!(keyframes.between(Some("other"), 0, u64::MAX).is_empty());
    }

    #[test]
    fn the_oldest_go_by_age_then_by_size() {
        let dir = tempfile::tempdir().unwrap();
        let folder = dir.path().join("main");
        std::fs::create_dir_all(&folder).unwrap();
        for name in ["1000_9", "3600000_9", "7000000", "7100000_9"] {
            std::fs::write(folder.join(format!("{name}.jpg")), vec![0u8; 600_000]).unwrap();
        }
        let old = frames_of(dir.path(), "main")
            .into_iter()
            .find(|k| k.at_ms == 7_000_000);
        assert_eq!(old.map(|k| k.stamp_ms), Some(7_000_000), "one time is both");
        prune(dir.path(), 7_200_000, 1.0, 1);
        let left: Vec<u64> = frames_of(dir.path(), "main")
            .into_iter()
            .map(|k| k.at_ms)
            .collect::<std::collections::BTreeSet<_>>()
            .into_iter()
            .collect();
        assert_eq!(
            left,
            [7_100_000],
            "an hour old and more, then past a megabyte"
        );
    }
}
