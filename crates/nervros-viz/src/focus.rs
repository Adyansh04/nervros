//! One object alone, for its report: its model in the model's own frame with the review's marks
//! on it (defects red, unsettled items amber, the label blue), each named, in a 3D view of its
//! own that the operator orbits and zooms.

use std::path::PathBuf;

use nervros_core::review::locate::{Mark, MarkKind};
use nervros_core::review::models::ModelEntry;
use rerun::RecordingStream;

use crate::{f32s, put_static};

/// Where focused objects are drawn: apart from the world, whose view shows `/world` only.
pub(crate) const ROOT: &str = "report";
/// A mark's name, cut to this many characters on the model.
const NAME_CHARS: usize = 70;

/// One object to show alone: its model from the library and the marks on it.
#[derive(Debug, Clone)]
pub struct Focus {
    /// The object's id.
    pub id: String,
    /// The library the model's files are relative to.
    pub dir: PathBuf,
    /// The model drawn for the object.
    pub entry: ModelEntry,
    /// The review's marks, in the model's frame.
    pub marks: Vec<Mark>,
}

impl Focus {
    /// The entity the object's view is rooted at.
    #[must_use]
    pub fn origin(&self) -> String {
        format!("/{ROOT}/{}", self.id)
    }

    /// Whether the object lies on the floor: a `lying` flag among its marks.
    #[must_use]
    pub fn lying(&self) -> bool {
        self.marks
            .iter()
            .any(|m| m.kind == MarkKind::Flag && m.text.split(", ").any(|f| f == "lying"))
    }

    /// How the model is turned for the view: laid on its back for an object lying on the floor
    /// (its height along x, resting on the floor), as found; as built otherwise.
    fn pose(&self) -> ([f64; 4], [f64; 3]) {
        if !self.lying() {
            return ([0.0, 0.0, 0.0, 1.0], [0.0; 3]);
        }
        // A quarter turn about y takes z to x and x to -z; lifted so its lowest point is the floor.
        let half = std::f64::consts::FRAC_PI_4;
        let (min, size) = (self.entry.min_m, self.entry.size_m);
        (
            [0.0, half.sin(), 0.0, half.cos()],
            [0.0, 0.0, min[0] + size[0]],
        )
    }

    /// The model's box centre as drawn, the largest of its sizes, m, and its floor height.
    pub(crate) fn extent(&self) -> ([f32; 3], f32, f32) {
        let (min, size) = (self.entry.min_m, self.entry.size_m);
        let mid = [0, 1, 2].map(|k| min[k] + size[k] / 2.0);
        let (q, t) = self.pose();
        let turned = nervros_core::review::models::rotate(q, mid);
        let centre = [0, 1, 2].map(|k| turned[k] + t[k]);
        let reach = size.iter().copied().fold(0.0, f64::max);
        // Laid down, its lowest point is lifted onto the floor.
        let floor = if self.lying() { 0.0 } else { min[2] };
        #[expect(clippy::cast_possible_truncation, reason = "metres fit an f32")]
        let (reach, floor) = (reach as f32, floor as f32);
        (f32s(centre), reach, floor)
    }
}

/// The smallest a highlighted part is drawn, m on a side: a sign or a hinge pin stays visible.
const MIN_SIDE_M: f64 = 0.04;

/// The colour of a mark's boxes (translucent, so the model shows through) and its name.
fn colour(kind: MarkKind) -> ([u8; 4], [u8; 4]) {
    match kind {
        MarkKind::Defect => ([230, 60, 60, 150], [255, 120, 120, 255]),
        MarkKind::Uncertain => ([235, 170, 40, 200], [245, 200, 90, 255]),
        MarkKind::Label => ([60, 140, 235, 150], [120, 180, 255, 255]),
        MarkKind::Flag => ([230, 60, 60, 0], [255, 120, 120, 255]),
    }
}

/// A mark's name on the model: its item and what was found, in one short line.
fn name(mark: &Mark) -> String {
    let line = match mark.kind {
        MarkKind::Defect => format!("{} DEFECT: {}", mark.item, mark.text),
        MarkKind::Uncertain => format!("{} unsure: {}", mark.item, mark.text),
        MarkKind::Label => format!("label: {}", mark.text),
        MarkKind::Flag => format!("FLAG: {}", mark.text),
    };
    if line.chars().count() > NAME_CHARS {
        let cut: String = line.chars().take(NAME_CHARS - 1).collect();
        format!("{cut}…")
    } else {
        line
    }
}

/// Where a mark's name stands: just above its boxes' middle, or at its measured point.
fn anchor(mark: &Mark) -> Option<[f64; 3]> {
    if let Some(p) = mark.point_m {
        return Some(p);
    }
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for b in &mark.boxes {
        for k in 0..3 {
            lo[k] = lo[k].min(b.min_m[k]);
            hi[k] = hi[k].max(b.min_m[k] + b.size_m[k]);
        }
    }
    lo[0].is_finite().then(|| {
        [
            f64::midpoint(lo[0], hi[0]),
            f64::midpoint(lo[1], hi[1]),
            hi[2] + 0.04,
        ]
    })
}

/// Draws the object under `/report/<id>`, replacing whatever was focused before.
pub(crate) fn draw(rec: &RecordingStream, focus: &Focus) {
    put_static(rec, ROOT, &rerun::Clear::recursive());
    let root = format!("{ROOT}/{}", focus.id);
    let (q, t) = focus.pose();
    put_static(
        rec,
        &format!("{root}/object"),
        &rerun::Transform3D::from_translation_rotation(
            f32s(t),
            rerun::Quaternion::from_xyzw(f32s(q)),
        ),
    );
    let root = format!("{root}/object");
    match rerun::Asset3D::from_file_path(focus.dir.join(&focus.entry.model)) {
        Ok(asset) => put_static(rec, &format!("{root}/model"), &asset),
        Err(err) => tracing::warn!(error = %err, model = %focus.entry.name, "a model did not load"),
    }
    for (n, mark) in focus.marks.iter().enumerate() {
        let path = format!("{root}/marks/{n}_{}", mark.item);
        let (fill, text) = colour(mark.kind);
        if !mark.boxes.is_empty() {
            // Defects and the label solid, padded to a visible size; unsettled parts outlined.
            let solid = mark.kind != MarkKind::Uncertain;
            let grown: Vec<([f64; 3], [f64; 3])> = mark
                .boxes
                .iter()
                .map(|b| {
                    let pad = b.size_m.map(|s| {
                        if solid {
                            (MIN_SIDE_M - s).max(0.0) / 2.0
                        } else {
                            0.0
                        }
                    });
                    (
                        [0, 1, 2].map(|k| b.min_m[k] - pad[k]),
                        [0, 1, 2].map(|k| b.size_m[k] + 2.0 * pad[k]),
                    )
                })
                .collect();
            let boxes = rerun::Boxes3D::from_mins_and_sizes(
                grown.iter().map(|(m, _)| f32s(*m)),
                grown.iter().map(|(_, s)| f32s(*s)),
            )
            .with_colors([rerun::Color::from_unmultiplied_rgba(
                fill[0], fill[1], fill[2], fill[3],
            )])
            .with_fill_mode(if solid {
                rerun::components::FillMode::Solid
            } else {
                rerun::components::FillMode::MajorWireframe
            });
            put_static(rec, &format!("{path}/parts"), &boxes);
        }
        if let Some(at) = anchor(mark) {
            let point = rerun::Points3D::new([f32s(at)])
                .with_radii([0.015])
                .with_colors([rerun::Color::from_unmultiplied_rgba(
                    text[0], text[1], text[2], text[3],
                )])
                .with_labels([name(mark)]);
            put_static(rec, &format!("{path}/name"), &point);
        }
    }
}

/// Removes the focused object.
pub(crate) fn clear(rec: &RecordingStream) {
    put_static(rec, ROOT, &rerun::Clear::recursive());
}

#[cfg(test)]
mod tests {
    use nervros_core::review::models::PartBox;

    use super::*;

    fn mark(kind: MarkKind, text: &str) -> Mark {
        Mark {
            kind,
            item: "rungs".to_owned(),
            boxes: vec![
                PartBox {
                    min_m: [0.0, -0.2, 1.0],
                    size_m: [0.1, 0.4, 0.02],
                },
                PartBox {
                    min_m: [0.0, -0.2, 1.3],
                    size_m: [0.1, 0.4, 0.02],
                },
            ],
            point_m: None,
            text: text.to_owned(),
            evidence: Vec::new(),
        }
    }

    #[test]
    fn a_name_stands_above_its_boxes_or_at_its_point() {
        let m = mark(MarkKind::Defect, "bent");
        let at = anchor(&m).expect("boxes give an anchor");
        assert!((at[2] - 1.36).abs() < 1e-9 && at[1].abs() < 1e-9, "{at:?}");
        let label = Mark {
            point_m: Some([0.2, 0.0, 1.1]),
            ..mark(MarkKind::Label, "apriltag 5")
        };
        assert_eq!(anchor(&label), Some([0.2, 0.0, 1.1]));
        let empty = Mark {
            boxes: Vec::new(),
            ..mark(MarkKind::Uncertain, "")
        };
        assert_eq!(anchor(&empty), None);
    }

    #[test]
    fn names_say_the_item_and_are_cut_short() {
        assert_eq!(name(&mark(MarkKind::Defect, "bent")), "rungs DEFECT: bent");
        assert_eq!(
            name(&mark(MarkKind::Label, "apriltag 5")),
            "label: apriltag 5"
        );
        let long = name(&mark(MarkKind::Uncertain, &"x".repeat(200)));
        assert_eq!(long.chars().count(), NAME_CHARS);
        assert!(long.ends_with('…'));
    }
}
