//! How the operator has the window: its size and contrast, what it shows and says by itself, the
//! arrangements kept on the F keys, and the topics they had drawn. Kept between sessions.

use std::path::{Path, PathBuf};
use std::sync::mpsc;
use std::thread::JoinHandle;

use serde::{Deserialize, Serialize};

/// The sizes everything can have, as a share of the usual.
pub const SIZES: [f32; 9] = [0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6];
/// How many arrangements are kept: one for each of F1 to F4.
pub const KEPT: usize = 4;

/// An arrangement of the window.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct Workspace {
    pub name: String,
    /// The right side's tab, by its name; the side is shut without one.
    pub tab: Option<String>,
    /// The strip's tab under the views; the strip is shut without one.
    pub strip: Option<String>,
    /// The cameras fill the views.
    pub wall: bool,
    /// The 3D view keeps to the robot.
    pub follow: bool,
    /// The layers that are off.
    pub off: Vec<String>,
}

/// A topic the operator had drawn from the list.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct Drawn {
    pub topic: String,
    #[serde(rename = "type")]
    pub msg_type: String,
    pub shown: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
#[expect(clippy::struct_excessive_bools, reason = "each is a switch of its own")]
pub struct Settings {
    pub size: f32,
    pub contrast: bool,
    /// A sound when it waits for the operator or something failed.
    pub sound: bool,
    /// A desktop notice of the same, while the window is not in front.
    pub notice: bool,
    pub meter: bool,
    pub ghost: bool,
    pub beside: bool,
    pub workspaces: [Workspace; KEPT],
    pub topics: Vec<Drawn>,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            size: 1.0,
            contrast: false,
            sound: true,
            notice: true,
            meter: false,
            ghost: true,
            beside: true,
            workspaces: starting(),
            topics: Vec::new(),
        }
    }
}

/// The arrangements before the operator keeps their own: talking, watching, the map, and finding
/// out what is wrong.
fn starting() -> [Workspace; KEPT] {
    let one = |name: &str, tab: Option<&str>, strip: Option<&str>| Workspace {
        name: name.to_owned(),
        tab: tab.map(str::to_owned),
        strip: strip.map(str::to_owned),
        ..Workspace::default()
    };
    let mut all = [
        one("Talk", None, Some("Plots")),
        one("Watch", Some("Mission"), Some("Steps in time")),
        one("Map", Some("World"), None),
        one("Find out", Some("Doctor"), Some("Topics")),
    ];
    all[1].wall = true;
    all
}

impl Settings {
    /// The size `steps` up or down from this one.
    pub fn resized(&self, steps: i32) -> f32 {
        let near = |a: &f32, b: &f32| (a - self.size).abs().total_cmp(&(b - self.size).abs());
        let now = SIZES
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| near(a, b))
            .map_or(2, |(i, _)| i32::try_from(i).unwrap_or(2));
        let last = i32::try_from(SIZES.len() - 1).unwrap_or(0);
        SIZES[usize::try_from((now + steps).clamp(0, last)).unwrap_or(2)]
    }
}

/// The settings and the file they are kept in.
pub struct Keeper {
    pub now: Settings,
    kept: Settings,
    /// None in a test, whose window must neither read nor change the operator's.
    writer: Option<Writer>,
}

/// Writes the settings on a thread of its own: a slow disk must not hold up a frame.
struct Writer {
    /// Taken when the window closes, which ends the thread.
    queue: Option<mpsc::Sender<Settings>>,
    thread: Option<JoinHandle<()>>,
}

impl Writer {
    fn new(file: PathBuf) -> std::io::Result<Self> {
        let (queue, asked) = mpsc::channel::<Settings>();
        let thread = std::thread::Builder::new()
            .name("nervros-settings".to_owned())
            .spawn(move || {
                while let Ok(settings) = asked.recv() {
                    // Several changes at once are written once, as they are after the last.
                    let last = asked.try_iter().last().unwrap_or(settings);
                    if let Err(e) = write(&file, &last) {
                        tracing::warn!(error = %e, "the window's settings were not kept");
                    }
                }
            })?;
        Ok(Self {
            queue: Some(queue),
            thread: Some(thread),
        })
    }
}

impl Drop for Writer {
    fn drop(&mut self) {
        drop(self.queue.take());
        if let Some(thread) = self.thread.take() {
            // A change made just before the window closed is still written.
            let _ = thread.join();
        }
    }
}

/// Whole or not at all: a window closed meanwhile must not leave half a file.
fn write(file: &Path, settings: &Settings) -> std::io::Result<()> {
    let half = file.with_extension("json.part");
    std::fs::write(&half, serde_json::to_vec_pretty(settings)?)?;
    std::fs::rename(&half, file)
}

impl Keeper {
    /// Reads them from `file`; the usual ones when it is missing or unreadable.
    pub fn open(file: Option<PathBuf>) -> Self {
        let read = file.as_ref().and_then(|f| std::fs::read(f).ok());
        let kept = read.and_then(|bytes| match serde_json::from_slice(&bytes) {
            Ok(settings) => Some(settings),
            Err(e) => {
                tracing::warn!(error = %e, "the window's settings are not readable");
                None
            }
        });
        let kept: Settings = kept.unwrap_or_default();
        let writer = file.and_then(|file| {
            Writer::new(file)
                .inspect_err(|e| tracing::warn!(error = %e, "the window's settings are not kept"))
                .ok()
        });
        Self {
            now: kept.clone(),
            kept,
            writer,
        }
    }

    /// Keeps them when they changed.
    pub fn keep(&mut self) {
        if self.now == self.kept {
            return;
        }
        self.kept = self.now.clone();
        if let Some(queue) = self.writer.as_ref().and_then(|w| w.queue.as_ref()) {
            // The thread ends only with the window.
            let _ = queue.send(self.now.clone());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn they_come_back_as_they_were_kept() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("window.json");
        let mut keeper = Keeper::open(Some(file.clone()));
        assert_eq!(keeper.now, Settings::default());
        keeper.keep();
        assert!(!file.exists(), "nothing changed, nothing written");
        keeper.now.contrast = true;
        keeper.now.workspaces[2].name = "Mapping".to_owned();
        keeper.keep();
        let last = keeper.now.clone();
        // Closing the window waits for the file.
        drop(keeper);
        assert_eq!(Keeper::open(Some(file.clone())).now, last);
        std::fs::write(&file, "half a fi").unwrap();
        assert_eq!(Keeper::open(Some(file)).now, Settings::default());
    }

    #[test]
    fn a_file_from_another_version_keeps_what_it_knows() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("window.json");
        std::fs::write(&file, r#"{"size": 1.2, "gone": 3}"#).unwrap();
        let settings = Keeper::open(Some(file)).now;
        assert!((settings.size - 1.2).abs() < 1e-6);
        assert!(settings.sound);
    }

    #[test]
    fn a_size_goes_step_by_step_and_stops_at_the_ends() {
        let at = |size: f32| Settings {
            size,
            ..Settings::default()
        };
        assert!((at(1.0).resized(1) - 1.1).abs() < 1e-6);
        assert!((at(0.8).resized(-1) - 0.8).abs() < 1e-6);
        assert!((at(1.6).resized(3) - 1.6).abs() < 1e-6);
    }
}
