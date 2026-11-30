//! The image index: one JSON file per object, written by whatever saved its images, listing each
//! frame with its camera, pose and where the object sits in it, and the label codes read.

use std::collections::BTreeSet;
use std::path::Path;

use serde::{Deserialize, Serialize};

use super::{ReviewError, read};

/// A side of an object, against its heading.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Side {
    /// The side it is used from (a ladder's climbing face).
    Front,
    /// A quarter turn left of the front.
    Left,
    /// Opposite the front.
    Back,
    /// A quarter turn right of the front.
    Right,
}

impl Side {
    /// Its name in files and sentences.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Front => "front",
            Self::Left => "left",
            Self::Back => "back",
            Self::Right => "right",
        }
    }
}

/// A pinhole camera's intrinsics, pixels.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Intrinsics {
    /// Focal length along x.
    pub fx: f64,
    /// Focal length along y.
    pub fy: f64,
    /// Principal point x.
    pub cx: f64,
    /// Principal point y.
    pub cy: f64,
    /// Image width.
    pub width: u32,
    /// Image height.
    pub height: u32,
}

/// The share of each height band a frame shows, 0 to 1.
#[derive(Debug, Clone, Copy, Default, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BandShares {
    /// Of the bottom band.
    pub bottom: f64,
    /// Of the middle band.
    pub middle: f64,
    /// Of the top band.
    pub top: f64,
}

/// One saved frame.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Frame {
    /// Its evidence id ("L3-007"), the one every verdict cites.
    pub id: String,
    /// The image, relative to the index's folder.
    pub file: String,
    /// The camera's name.
    pub camera: String,
    /// The station's index round the object.
    pub station: u32,
    /// The posture it was taken in (`look_up`).
    pub posture: String,
    /// The side it shows, from geometry.
    pub side: Side,
    /// The object's box in the image, pixels (u0, v0, u1, v1); none when it is not in view.
    #[serde(default)]
    pub box_px: Option<[f64; 4]>,
    /// The height bands in view.
    #[serde(default)]
    pub bands: BandShares,
    /// The frame's sharpness (variance of the Laplacian).
    #[serde(default)]
    pub sharpness: f64,
    /// The camera's intrinsics.
    pub intrinsics: Intrinsics,
    /// The camera's optical frame in the map, a row-major 4 x 4 transform.
    pub camera_pose_map: [[f64; 4]; 4],
    /// A depth image aligned to this frame, relative to the index's folder.
    #[serde(default)]
    pub depth: Option<String>,
    /// Metres per depth unit (0.001 for millimetres).
    #[serde(default)]
    pub depth_scale: Option<f64>,
    /// The best whole-object frame, for the card and the overview.
    #[serde(default)]
    pub overview: bool,
}

/// A label code seen in a frame.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Code {
    /// Its family ("apriltag", "aruco", "qr").
    #[serde(rename = "type")]
    pub kind: String,
    /// Its id; -1 for a QR code.
    pub id: i64,
    /// A QR code's text.
    #[serde(default)]
    pub payload: String,
    /// Whether it was seen well enough to trust.
    pub readable: bool,
    /// The frame it was seen in.
    pub frame: String,
    /// Its corners in that frame, pixels.
    #[serde(default)]
    pub corners_px: Option<[[f64; 2]; 4]>,
    /// Where it is in the map, m.
    #[serde(default)]
    pub position_map: Option<[f64; 3]>,
}

/// A view of an object that no station served, and why, as the robot's viewpoints found it.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Gap {
    /// The side it would have shown.
    pub side: Side,
    /// The view of the top from further back, not a near one.
    #[serde(default)]
    pub top_in_view: bool,
    /// Why, in the robot's words ("no way in", "blocked", "taken").
    pub reason: String,
}

impl Gap {
    /// "<side>: <reason>", or "top view: <reason>".
    #[must_use]
    pub fn line(&self) -> String {
        let view = if self.top_in_view {
            "top view"
        } else {
            self.side.name()
        };
        format!("{view}: {}", self.reason)
    }
}

/// The asset library's model the robot's localizer matched an object's points to by shape.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct MatchedModel {
    /// The model's name in the library.
    pub name: String,
    /// The points' trimmed mean distance to its surface, m.
    pub error_m: f64,
    /// How much worse the best model with other facts fits, m.
    pub margin_m: f64,
    /// Where the model's frame sits in the map, m.
    pub position_m: [f64; 3],
    /// The model frame's orientation in the map: x, y, z, w.
    pub orientation_xyzw: [f64; 4],
}

/// An object's image index.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ImageIndex {
    /// The object's id ("L3").
    pub object: String,
    /// What the robot thinks it is; empty when it does not know.
    #[serde(default)]
    pub type_hint: String,
    /// Its box's centre in the map, m, and heading, rad: x, y, z, yaw.
    #[serde(default)]
    pub pose: Option<[f64; 4]>,
    /// Its box's length, width and height, m.
    #[serde(default)]
    pub size: Option<[f64; 3]>,
    /// Words the rules file gives meaning to (`lying`, `not_confirmed`).
    #[serde(default)]
    pub flags: Vec<String>,
    /// A cloud or mesh of the object, relative to the index's folder.
    #[serde(default)]
    pub model: Option<String>,
    /// The library model the robot's localizer matched the object's points to by shape, when it
    /// named one.
    #[serde(default)]
    pub matched_model: Option<MatchedModel>,
    /// The frames.
    pub frames: Vec<Frame>,
    /// The codes seen.
    #[serde(default)]
    pub codes: Vec<Code>,
    /// The views no station served, and why.
    #[serde(default)]
    pub gaps: Vec<Gap>,
}

impl ImageIndex {
    /// The views it lacks, a line each ([`Gap::line`]): each gap whose side no frame shows (the
    /// top view's always), then each side no frame shows that no gap explains, "not reached" (a
    /// station was planned there and no frame came from it).
    #[must_use]
    pub fn unseen(&self) -> Vec<String> {
        let shown = |side: Side| self.frames.iter().any(|f| f.side == side);
        let mut lines: Vec<String> = self
            .gaps
            .iter()
            .filter(|g| g.top_in_view || !shown(g.side))
            .map(Gap::line)
            .collect();
        for side in [Side::Front, Side::Left, Side::Back, Side::Right] {
            let explained = self.gaps.iter().any(|g| !g.top_in_view && g.side == side);
            if !shown(side) && !explained {
                lines.push(format!("{}: not reached", side.name()));
            }
        }
        lines
    }

    /// Reads an index file.
    ///
    /// # Errors
    ///
    /// [`ReviewError`] when it cannot be read or parsed (the parser names the missing field), or
    /// two frames share an id.
    pub fn load(path: &Path) -> Result<Self, ReviewError> {
        let index: Self = serde_json::from_str(&read(path)?).map_err(|e| ReviewError::Parse {
            path: path.display().to_string(),
            message: e.to_string(),
        })?;
        let ids: BTreeSet<&str> = index.frames.iter().map(|f| f.id.as_str()).collect();
        if ids.len() != index.frames.len() {
            return Err(ReviewError::Invalid {
                path: path.display().to_string(),
                message: "two frames share an id".to_owned(),
            });
        }
        Ok(index)
    }

    /// The sides some frame shows.
    #[must_use]
    pub fn sides(&self) -> BTreeSet<Side> {
        self.frames.iter().map(|f| f.side).collect()
    }

    /// Whether a flag is set.
    #[must_use]
    pub fn flagged(&self, flag: &str) -> bool {
        self.flags.iter().any(|f| f == flag)
    }

    /// The register keys of the readable codes, each once, in the order read.
    #[must_use]
    pub fn readable_keys(&self) -> Vec<String> {
        let mut keys: Vec<String> = Vec::new();
        for c in self.codes.iter().filter(|c| c.readable) {
            let key = super::register::code_key(&c.kind, c.id, &c.payload);
            if !keys.contains(&key) {
                keys.push(key);
            }
        }
        keys
    }

    /// The register key of the label when exactly one distinct readable code was read: two
    /// different codes name no object.
    #[must_use]
    pub fn single_key(&self) -> Option<String> {
        let mut keys = self.readable_keys();
        (keys.len() == 1).then(|| keys.remove(0))
    }

    /// A readable code of [`ImageIndex::single_key`]'s key, for showing which one named the object.
    #[must_use]
    pub fn single_code(&self) -> Option<&Code> {
        let key = self.single_key()?;
        self.codes
            .iter()
            .find(|c| c.readable && super::register::code_key(&c.kind, c.id, &c.payload) == key)
    }

    /// The frame with this id.
    #[must_use]
    pub fn frame(&self, id: &str) -> Option<&Frame> {
        self.frames.iter().find(|f| f.id == id)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A frame of `side` with a plausible camera, for tests.
    pub(crate) fn frame(id: &str, side: Side, posture: &str) -> Frame {
        Frame {
            id: id.to_owned(),
            file: format!("{id}.jpg"),
            camera: "front_optical".to_owned(),
            station: 0,
            posture: posture.to_owned(),
            side,
            box_px: Some([300.0, 0.0, 900.0, 700.0]),
            bands: BandShares {
                bottom: 1.0,
                middle: 1.0,
                top: 0.5,
            },
            sharpness: 120.0,
            intrinsics: Intrinsics {
                fx: 910.0,
                fy: 910.0,
                cx: 640.0,
                cy: 360.0,
                width: 1280,
                height: 720,
            },
            camera_pose_map: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            depth: None,
            depth_scale: None,
            overview: false,
        }
    }

    #[test]
    fn an_index_round_trips_and_names_a_missing_field() {
        let index = ImageIndex {
            object: "L3".to_owned(),
            type_hint: String::new(),
            pose: Some([1.0, 2.0, 0.9, 0.5]),
            size: Some([0.9, 0.6, 1.8]),
            flags: vec!["lying".to_owned()],
            model: None,
            matched_model: None,
            frames: vec![
                frame("L3-001", Side::Front, "neutral"),
                frame("L3-002", Side::Left, "look_up"),
            ],
            codes: Vec::new(),
            gaps: vec![Gap {
                side: Side::Back,
                top_in_view: false,
                reason: "no way in".to_owned(),
            }],
        };
        let text = serde_json::to_string(&index).unwrap();
        let back: ImageIndex = serde_json::from_str(&text).unwrap();
        assert_eq!(back, index);
        assert!(back.flagged("lying"));
        assert_eq!(back.sides().len(), 2);
        let missing = text.replace("\"camera\":\"front_optical\",", "");
        let error = serde_json::from_str::<ImageIndex>(&missing)
            .unwrap_err()
            .to_string();
        assert!(error.contains("camera"), "{error}");
    }

    #[test]
    fn unseen_views_say_why_and_a_side_shown_needs_none() {
        let gap = |side, top_in_view, reason: &str| Gap {
            side,
            top_in_view,
            reason: reason.to_owned(),
        };
        let index = ImageIndex {
            object: "L1".to_owned(),
            type_hint: String::new(),
            pose: None,
            size: None,
            flags: Vec::new(),
            model: None,
            matched_model: None,
            frames: vec![frame("L1-001", Side::Front, "neutral")],
            codes: Vec::new(),
            gaps: vec![
                gap(Side::Back, false, "no way in"),
                gap(Side::Front, false, "blocked"),
                gap(Side::Front, true, "blocked"),
            ],
        };
        assert_eq!(
            index.unseen(),
            [
                "back: no way in",
                "top view: blocked",
                "left: not reached",
                "right: not reached"
            ]
        );
        // An index written before gaps were recorded still reads.
        let old = serde_json::json!({ "object": "L2", "frames": [] });
        let read: ImageIndex = serde_json::from_value(old).unwrap();
        assert!(read.gaps.is_empty());
        assert_eq!(read.unseen().len(), 4);
    }

    #[test]
    fn only_one_distinct_readable_code_names_the_object() {
        let code = |id: i64, readable: bool| Code {
            kind: "apriltag".to_owned(),
            id,
            payload: String::new(),
            readable,
            frame: "L1-001".to_owned(),
            corners_px: None,
            position_map: None,
        };
        let mut index: ImageIndex =
            serde_json::from_value(serde_json::json!({ "object": "L1", "frames": [] })).unwrap();
        assert_eq!(index.single_key(), None);
        index.codes = vec![code(17, true), code(17, true), code(18, false)];
        assert_eq!(index.single_key().as_deref(), Some("apriltag:17"));
        assert_eq!(index.single_code().map(|c| c.id), Some(17));
        index.codes.push(code(18, true));
        assert_eq!(index.single_key(), None);
        assert!(index.single_code().is_none());
        assert_eq!(index.readable_keys(), ["apriltag:17", "apriltag:18"]);
    }
}
