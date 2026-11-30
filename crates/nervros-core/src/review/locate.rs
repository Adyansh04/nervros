//! Where an object's defects, unsettled items and label lie on its model, read from its run's
//! files, to draw them on the model in the object's report: each such checklist item's meshes cut
//! to the height bands its answers were about, then to the meshes that a narrower crop of a cited
//! frame shows; the label where its code was measured. A picture: nothing here enters a verdict.

use std::collections::BTreeSet;
use std::path::Path;

use super::checklist::{Band, Bands};
use super::index::ImageIndex;
use super::models::{self, ModelEntry, PartBox};
use super::parts;
use super::rules::{Finding, State, Status};
use super::select::Rect;
use super::store::{Findings, ObjectDir, ReviewEvent, StepImage, VerdictFile};

/// A crop narrower than this share of its frame says where in the frame the model looked.
const NARROW_SHARE: f64 = 0.5;

/// What a mark shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MarkKind {
    /// A checklist item found defective.
    Defect,
    /// A checklist item the review did not settle.
    Uncertain,
    /// The inspection label or its code.
    Label,
    /// A flag on the whole object, such as lying on the floor.
    Flag,
}

/// One thing to draw on an object's model, in the model's own frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Mark {
    /// What it shows.
    pub kind: MarkKind,
    /// The checklist item's id, or `label`.
    pub item: String,
    /// The meshes it covers, m.
    pub boxes: Vec<PartBox>,
    /// Where it was measured, m: a label's code.
    pub point_m: Option<[f64; 3]>,
    /// What was found, in one line.
    pub text: String,
    /// The frames it was seen in.
    pub evidence: Vec<String>,
}

/// An object's marks on `entry`, the model drawn for it, from its run's review and image index.
///
/// `index_path` is the object's image index file (`ReviewConfig::index_path`).
/// `pose` is the object's fitted box centre and heading in the map (x, y, z m, yaw rad) and
/// `size` its box (m), as `site.json` gives them. Without a verdict there are no item marks;
/// without an index no label point and no narrowing by crops.
#[must_use]
pub fn marks(
    run: &Path,
    object: &str,
    index_path: &Path,
    entry: &ModelEntry,
    pose: [f64; 4],
    size: [f64; 3],
    bands: &Bands,
) -> Vec<Mark> {
    let review = ObjectDir::open(run, object);
    let verdict: Option<VerdictFile> = review.as_ref().and_then(|d| read_json(d, "verdict.json"));
    let findings = review
        .as_ref()
        .and_then(ObjectDir::read_findings)
        .unwrap_or(Findings {
            findings: Vec::new(),
            types: Vec::new(),
        });
    let steps = review.as_ref().map(ObjectDir::timeline).unwrap_or_default();
    let index = ImageIndex::load(index_path).ok();
    let placement = models::placement(entry, [pose[0], pose[1], pose[2]], pose[3], size);
    let floor = entry.min_m[2];
    let top = floor + entry.size_m[2];
    let mut out = Vec::new();
    for c in verdict.iter().flat_map(|v| &v.outcome.criteria) {
        let kind = match c.state {
            State::Defect => MarkKind::Defect,
            State::Uncertain => MarkKind::Uncertain,
            _ => continue,
        };
        let Some(all) = entry.part_boxes.get(&c.item).filter(|b| !b.is_empty()) else {
            continue;
        };
        let cited: Vec<&Finding> = findings
            .findings
            .iter()
            .filter(|f| f.item == c.item && matches_kind(f.status, kind))
            .collect();
        // An unsettled item no answer saw anything of has nowhere to be placed.
        if kind == MarkKind::Uncertain && cited.is_empty() {
            continue;
        }
        let mut boxes = by_bands(all, &cited, bands, floor, top);
        if kind == MarkKind::Defect
            && let Some(index) = &index
        {
            let narrowed = narrow(&boxes, &cited, &steps, index, placement);
            if !narrowed.is_empty() {
                boxes = narrowed;
            }
        }
        out.push(Mark {
            kind,
            item: c.item.clone(),
            boxes,
            point_m: None,
            text: c.reason.clone(),
            evidence: c.evidence.clone(),
        });
    }
    if let Some(label) = label_mark(entry, index.as_ref(), verdict.as_ref(), placement) {
        out.push(label);
    }
    // Flags on the whole object (lying, a fit that did not converge) stand above its top.
    let flags: Vec<&str> = index
        .iter()
        .flat_map(|i| &i.flags)
        .map(String::as_str)
        .collect();
    if !flags.is_empty() {
        out.push(Mark {
            kind: MarkKind::Flag,
            item: "flags".to_owned(),
            boxes: Vec::new(),
            point_m: Some([
                entry.min_m[0] + entry.size_m[0] / 2.0,
                entry.min_m[1] + entry.size_m[1] / 2.0,
                top + 0.15,
            ]),
            text: flags.join(", "),
            evidence: Vec::new(),
        });
    }
    out
}

/// A finding that places a mark of `kind`: the defect answers for a defect; for an unsettled
/// item, the answers that saw a defect or could not see the part.
fn matches_kind(status: Status, kind: MarkKind) -> bool {
    match kind {
        MarkKind::Defect => status == Status::Defect,
        _ => matches!(status, Status::Defect | Status::CannotSee),
    }
}

/// The item's boxes cut to the bands its findings asked about; all of them when a finding was
/// about the whole object or none was cited.
fn by_bands(
    all: &[PartBox],
    cited: &[&Finding],
    bands: &Bands,
    floor: f64,
    top: f64,
) -> Vec<PartBox> {
    let asked: BTreeSet<Band> = cited.iter().filter_map(|f| f.band).collect();
    if cited.is_empty() || cited.iter().any(|f| f.band.is_none()) {
        return all.to_vec();
    }
    let cut: Vec<PartBox> = asked
        .iter()
        .flat_map(|&band| {
            let (lo, hi) = bands.range(band, floor, top);
            all.iter().filter_map(move |b| parts::clip_z(b, lo, hi))
        })
        .collect();
    if cut.is_empty() { all.to_vec() } else { cut }
}

/// The boxes some narrow crop of a cited frame shows, the crop sent in a step about the same
/// band; none when no such crop exists or shows any.
fn narrow(
    boxes: &[PartBox],
    cited: &[&Finding],
    steps: &[ReviewEvent],
    index: &ImageIndex,
    placement: ([f64; 4], [f64; 3]),
) -> Vec<PartBox> {
    let frames: BTreeSet<&str> = cited
        .iter()
        .flat_map(|f| f.evidence.iter().map(String::as_str))
        .collect();
    let bands: BTreeSet<&str> = cited
        .iter()
        .filter_map(|f| f.band.map(Band::name))
        .collect();
    let crops: Vec<&StepImage> = steps
        .iter()
        .filter_map(|e| match e {
            ReviewEvent::Step { band, images, .. } => {
                let same = band
                    .as_deref()
                    .is_none_or(|b| bands.is_empty() || bands.contains(b));
                same.then_some(images)
            }
            _ => None,
        })
        .flatten()
        .filter(|i| frames.contains(i.evidence.as_str()))
        .collect();
    boxes
        .iter()
        .filter(|b| {
            crops.iter().any(|crop| {
                let Some(frame) = index.frame(&crop.evidence) else {
                    return false;
                };
                let whole = f64::from(frame.intrinsics.width) * f64::from(frame.intrinsics.height);
                let share = f64::from(crop.rect.2) * f64::from(crop.rect.3) / whole.max(1.0);
                share < NARROW_SHARE
                    && parts::project(std::slice::from_ref(b), placement, frame)
                        .is_some_and(|p| overlaps(p, crop.rect))
            })
        })
        .copied()
        .collect()
}

/// Whether projected bounds `[x0, y0, x1, y1]` and a crop (x, y, width, height) share any area.
fn overlaps(p: [f64; 4], r: Rect) -> bool {
    let (x0, y0) = (f64::from(r.0), f64::from(r.1));
    let (x1, y1) = (x0 + f64::from(r.2), y0 + f64::from(r.3));
    p[0] < x1 && x0 < p[2] && p[1] < y1 && y0 < p[3]
}

/// The label: the model's label meshes, the code read (a readable one first) and its measured
/// position taken back into the model's frame, and the label's state from the verdict; none when
/// the model has no label part and no code was seen.
fn label_mark(
    entry: &ModelEntry,
    index: Option<&ImageIndex>,
    verdict: Option<&VerdictFile>,
    placement: ([f64; 4], [f64; 3]),
) -> Option<Mark> {
    let boxes = entry.part_boxes.get("label").cloned().unwrap_or_default();
    let code = index.and_then(|i| {
        i.codes
            .iter()
            .max_by_key(|c| (c.readable, c.position_map.is_some()))
    });
    if boxes.is_empty() && code.is_none() {
        return None;
    }
    let point_m = code
        .and_then(|c| c.position_map)
        .map(|p| to_model(p, placement));
    let read = code.map_or_else(
        || "no label read".to_owned(),
        |c| {
            if c.kind == "qr" {
                format!("QR code {:?}", c.payload)
            } else {
                format!("{} {}", c.kind, c.id)
            }
        },
    );
    let states = verdict
        .into_iter()
        .flat_map(|v| [&v.outcome.label_present, &v.outcome.label_in_date])
        .map(|c| c.reason.clone())
        .filter(|r| !r.is_empty());
    let mut lines: Vec<String> = std::iter::once(read).chain(states).collect();
    lines.dedup();
    Some(Mark {
        kind: MarkKind::Label,
        item: "label".to_owned(),
        boxes,
        point_m,
        text: lines.join("; "),
        evidence: code.map(|c| vec![c.frame.clone()]).unwrap_or_default(),
    })
}

/// A point in the map taken into the model's frame: the placement undone.
fn to_model(p: [f64; 3], (q, t): ([f64; 4], [f64; 3])) -> [f64; 3] {
    let back = [-q[0], -q[1], -q[2], q[3]];
    models::rotate(back, [p[0] - t[0], p[1] - t[1], p[2] - t[2]])
}

/// A file of the object's review folder, parsed; none when it is missing or unreadable.
fn read_json<T: serde::de::DeserializeOwned>(dir: &ObjectDir, name: &str) -> Option<T> {
    let text = std::fs::read_to_string(dir.path().join(name)).ok()?;
    serde_json::from_str(&text).ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bands() -> Bands {
        Bands {
            bottom_m: 0.4,
            top_m: 0.4,
        }
    }

    fn rail() -> PartBox {
        PartBox {
            min_m: [0.0, -0.3, 0.0],
            size_m: [0.05, 0.05, 1.8],
        }
    }

    fn finding(item: &str, status: Status, band: Option<Band>, evidence: &[&str]) -> Finding {
        serde_json::from_value(serde_json::json!({
            "item": item,
            "status": status,
            "confidence": "high",
            "pass": "screening",
            "set": "A",
            "model": "m",
            "sides": [],
            "evidence": evidence,
            "band": band,
        }))
        .expect("a finding's fields")
    }

    #[test]
    fn a_banded_defect_keeps_its_band_of_the_part() {
        let f = finding("stiles", Status::Defect, Some(Band::Top), &[]);
        let cut = by_bands(&[rail()], &[&f], &bands(), 0.0, 1.8);
        assert_eq!(cut.len(), 1);
        assert!((cut[0].min_m[2] - 1.4).abs() < 1e-9 && (cut[0].size_m[2] - 0.4).abs() < 1e-9);
        // An answer about the whole object keeps the whole part.
        let whole = finding("stiles", Status::Defect, None, &[]);
        assert_eq!(
            by_bands(&[rail()], &[&f, &whole], &bands(), 0.0, 1.8),
            vec![rail()]
        );
        assert_eq!(by_bands(&[rail()], &[], &bands(), 0.0, 1.8), vec![rail()]);
    }

    #[test]
    fn two_bands_give_two_pieces_and_kinds_pick_their_answers() {
        let lo = finding("stiles", Status::Defect, Some(Band::Bottom), &[]);
        let hi = finding("stiles", Status::Defect, Some(Band::Top), &[]);
        assert_eq!(
            by_bands(&[rail()], &[&lo, &hi], &bands(), 0.0, 1.8).len(),
            2
        );
        assert!(matches_kind(Status::Defect, MarkKind::Defect));
        assert!(!matches_kind(Status::CannotSee, MarkKind::Defect));
        assert!(matches_kind(Status::CannotSee, MarkKind::Uncertain));
        assert!(!matches_kind(Status::Ok, MarkKind::Uncertain));
        assert!(!matches_kind(Status::NoAnswer, MarkKind::Uncertain));
    }

    #[test]
    fn a_narrow_crop_keeps_the_rungs_it_shows() {
        // A camera at the origin looking along +x (parts.rs's test frame), two rungs 2 m ahead:
        // one 0.3 m left of the axis (image right of centre is -y), one 0.3 m right.
        let mut frame =
            super::super::index::tests::frame("A-001", super::super::index::Side::Front, "neutral");
        frame.intrinsics.fx = 500.0;
        frame.intrinsics.fy = 500.0;
        frame.intrinsics.cx = 320.0;
        frame.intrinsics.cy = 240.0;
        frame.intrinsics.width = 640;
        frame.intrinsics.height = 480;
        frame.camera_pose_map = [
            [0.0, 0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let left = PartBox {
            min_m: [2.0, 0.25, -0.02],
            size_m: [0.03, 0.1, 0.04],
        };
        let right = PartBox {
            min_m: [2.0, -0.35, -0.02],
            size_m: [0.03, 0.1, 0.04],
        };
        let index: ImageIndex = serde_json::from_value(serde_json::json!({
            "object": "L1", "frames": [frame], "codes": []
        }))
        .expect("an index with one frame");
        // The crop covers the image's right half: map -y, the right rung.
        let step = ReviewEvent::Step {
            object: "L1".into(),
            n: 1,
            pass: super::super::rules::Pass::Screening,
            band: None,
            set: super::super::rules::ImageSet::A,
            model: None,
            images: vec![StepImage {
                letter: "A".into(),
                evidence: "A-001".into(),
                file: "crops/001-A.jpg".into(),
                rect: (330, 180, 150, 120),
                label: String::new(),
            }],
            state: super::super::store::StepState::Done,
            lines: Vec::new(),
        };
        let f = finding("rungs", Status::Defect, None, &["A-001"]);
        let identity = ([0.0, 0.0, 0.0, 1.0], [0.0; 3]);
        let kept = narrow(&[left, right], &[&f], &[step], &index, identity);
        assert_eq!(kept, vec![right]);
    }

    #[test]
    fn a_code_measured_in_the_map_comes_back_into_the_model() {
        // The model turned a quarter left about z and moved 2 m along x.
        let half = std::f64::consts::FRAC_PI_4;
        let placement = ([0.0, 0.0, half.sin(), half.cos()], [2.0, 0.0, 0.0]);
        let model_point = [0.5, 0.0, 1.0];
        let in_map = models::rotate(placement.0, model_point);
        let map = [in_map[0] + 2.0, in_map[1], in_map[2]];
        let back = to_model(map, placement);
        assert!(
            (0..3).all(|k| (back[k] - model_point[k]).abs() < 1e-9),
            "{back:?}"
        );
    }

    /// The marks of one object of a saved run, printed: a check on real data.
    #[test]
    #[ignore = "needs a run on disk: LOCATE_RUN, LOCATE_MODELS and LOCATE_OBJECT"]
    fn marks_of_a_saved_object() {
        let var = |k: &str| std::env::var(k).expect("the run, the library and the object");
        let (run, object) = (
            std::path::PathBuf::from(var("LOCATE_RUN")),
            var("LOCATE_OBJECT"),
        );
        let library = models::load(Path::new(&var("LOCATE_MODELS")));
        let summary: super::super::store::Site = serde_json::from_str(
            &std::fs::read_to_string(run.join("review/site.json")).expect("site.json"),
        )
        .expect("a site summary");
        let row = summary
            .objects
            .iter()
            .find(|o| o.object == object)
            .expect("the object's row");
        let (pose, size) = (row.pose.expect("a pose"), row.size.expect("a size"));
        let entry = row
            .model
            .as_deref()
            .and_then(|n| library.iter().find(|m| m.name == n))
            .or_else(|| models::pick(&library, size, row.kind.as_deref()))
            .expect("a model");
        let index = run.join("evidence").join(&object).join("index.json");
        let found = marks(&run, &object, &index, entry, pose, size, &bands());
        println!("{} on {}: {} marks", object, entry.name, found.len());
        for m in &found {
            println!(
                "  {:?} {} boxes {} point {:?}: {}",
                m.kind,
                m.item,
                m.boxes.len(),
                m.point_m,
                m.text
            );
        }
    }

    #[test]
    fn the_image_index_is_read_from_the_path_given() {
        let dir = std::env::temp_dir().join(format!("locate-index-{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("a scratch folder");
        let index = dir.join("elsewhere.json");
        std::fs::write(
            &index,
            r#"{"object": "L1", "frames": [], "flags": ["lying"]}"#,
        )
        .expect("an index");
        let entry = ModelEntry {
            name: "m".into(),
            kind: String::new(),
            size_m: [1.0, 1.0, 2.0],
            min_m: [0.0; 3],
            model: "m.glb".into(),
            parts: std::collections::BTreeMap::default(),
            part_boxes: std::collections::BTreeMap::default(),
            defects: Vec::new(),
            facts: std::collections::BTreeMap::default(),
        };
        let found = marks(
            &dir,
            "L1",
            &index,
            &entry,
            [0.0; 4],
            [1.0, 1.0, 2.0],
            &bands(),
        );
        std::fs::remove_dir_all(&dir).ok();
        assert!(found.iter().any(|m| m.kind == MarkKind::Flag));
    }

    #[test]
    fn bounds_overlap_a_crop_only_when_they_share_area() {
        assert!(overlaps([0.0, 0.0, 10.0, 10.0], (5, 5, 10, 10)));
        assert!(!overlaps([0.0, 0.0, 10.0, 10.0], (10, 0, 5, 5)));
        assert!(!overlaps([0.0, 0.0, 10.0, 10.0], (0, 20, 5, 5)));
    }
}
