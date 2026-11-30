//! A library of object models (`[review] models`): one `<name>.json` manifest per model with its
//! glTF file, its type in the checklist, its box and its parts by checklist item. Which model a
//! found object looks like, from its fitted box and the review's agreed type, and where to draw
//! it. Purely a picture: nothing here enters a verdict.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use serde::Deserialize;

/// One model of the library, as its manifest describes it.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct ModelEntry {
    /// Its name.
    pub name: String,
    /// Its type id in the checklist; empty when unknown.
    #[serde(rename = "type", default)]
    pub kind: String,
    /// Its box, x y z, m (z up).
    pub size_m: [f64; 3],
    /// The box's lowest corner in the model's own frame, m.
    pub min_m: [f64; 3],
    /// The whole model, relative to the library.
    pub model: PathBuf,
    /// Each checklist item's parts as a model of their own, relative to the library.
    #[serde(default)]
    pub parts: BTreeMap<String, PathBuf>,
    /// Each checklist item's meshes as boxes in the model's own frame: where its parts lie, for
    /// the review's part crops. Empty in a manifest written before they were.
    #[serde(default)]
    pub part_boxes: BTreeMap<String, Vec<PartBox>>,
    /// The defects built into it; a defective variant is never offered as a match.
    #[serde(default)]
    pub defects: Vec<String>,
    /// What the object it models is, by the form's field ids (`steps`, `material`, `length_m`,
    /// `maker`, `article`): what a matched object's form shows where its label says nothing.
    /// Empty in a manifest written before them.
    #[serde(default)]
    pub facts: BTreeMap<String, serde_json::Value>,
}

/// Reads every manifest in a folder; one that does not parse is left out with a warning.
#[must_use]
pub fn load(dir: &Path) -> Vec<ModelEntry> {
    let mut entries: Vec<ModelEntry> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "json"))
        .filter_map(|p| {
            let text = std::fs::read_to_string(&p).ok()?;
            serde_json::from_str(&text)
                .inspect_err(
                    |e| tracing::warn!(path = %p.display(), error = %e, "a model manifest"),
                )
                .ok()
        })
        .collect();
    entries.sort_by(|a, b| a.name.cmp(&b.name));
    entries
}

/// The parts (checklist item ids) of the library model the localizer matched, when the match fits
/// within `max_error_m` and the model is a sound one (a defective variant lacks a part by
/// design, which is a finding, not a fact of the type); none otherwise, or when `max_error_m` is
/// none.
#[must_use]
pub fn matched_parts(
    dir: Option<&Path>,
    matched: Option<&super::index::MatchedModel>,
    max_error_m: Option<f64>,
) -> Option<std::collections::BTreeSet<String>> {
    let (m, max) = (matched?, max_error_m?);
    if m.error_m > max {
        return None;
    }
    let entry = load(dir?).into_iter().find(|e| e.name == m.name)?;
    entry
        .defects
        .is_empty()
        .then(|| entry.parts.into_keys().collect())
}

/// An object's extent as the model sees it: height along its own up axis, then length and width.
/// A box at least half as high as it is long stands (an open three-step ladder spreads about as
/// far as it is high); a lower one lies with its height along the box's longer side.
fn extent(size: [f64; 3]) -> ([f64; 3], bool) {
    let (long, short) = (size[0].max(size[1]), size[0].min(size[1]));
    if 2.0 * size[2] >= long {
        ([size[2], long, short], false)
    } else {
        ([long, short, size[2]], true)
    }
}

/// The library's best match for a fitted box (x along the object's yaw, m) and, where the review
/// agreed one, a type: sound models only, by relative error in height, then length, then width,
/// a model of another type counting as a full height wrong.
#[must_use]
pub fn pick<'a>(
    library: &'a [ModelEntry],
    size: [f64; 3],
    kind: Option<&str>,
) -> Option<&'a ModelEntry> {
    pick_scored(library, size, kind).map(|(m, _)| m)
}

/// [`pick`]'s match with the error it ranked by: 0 for a perfect fit, 1 for a model of another
/// type or as far off as the whole height.
#[must_use]
pub fn pick_scored<'a>(
    library: &'a [ModelEntry],
    size: [f64; 3],
    kind: Option<&str>,
) -> Option<(&'a ModelEntry, f64)> {
    library
        .iter()
        .filter(|m| m.defects.is_empty())
        .map(|m| (m, misfit(m, size, kind)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
}

/// How far a model is from a fitted box: relative error in height, then half in length and a
/// quarter in width, plus 1 for a model of another type than an agreed one.
fn misfit(m: &ModelEntry, size: [f64; 3], kind: Option<&str>) -> f64 {
    let (fitted, _) = extent(size);
    let (model, _) = extent(m.size_m);
    let rel = |k: usize| (model[k] - fitted[k]).abs() / fitted[k].max(0.05);
    let wrong_type = kind.is_some_and(|k| !m.kind.is_empty() && m.kind != k);
    rel(0) + 0.5 * rel(1) + 0.25 * rel(2) + if wrong_type { 1.0 } else { 0.0 }
}

/// Facts the library's models of an object agree on, and where they came from.
#[derive(Debug, Clone, PartialEq)]
pub struct MatchedFacts {
    /// The model's name, or how many models of the type agreed.
    pub source: String,
    /// Each fact every candidate model gives the same value.
    pub facts: BTreeMap<String, serde_json::Value>,
}

/// The facts an object's form takes from the library: the whole card of the model the
/// localizer named by shape when the library has it, else what the size match gives
/// ([`match_facts`]).
#[must_use]
pub fn object_facts(
    library: &[ModelEntry],
    named: Option<&str>,
    size: Option<[f64; 3]>,
    kind: Option<&str>,
    max_error: f64,
    margin: f64,
) -> Option<MatchedFacts> {
    named
        .and_then(|name| library.iter().find(|m| m.name == name))
        .map(|m| MatchedFacts {
            source: m.name.clone(),
            facts: m.facts.clone(),
        })
        .or_else(|| size.and_then(|s| match_facts(library, s, kind, max_error, margin)))
}

/// The facts an object's form may take from the library. None without an agreed type: size
/// alone confuses ladders of one height. Otherwise the sound models of that type within
/// `max_error` and within `margin` of the best one are the candidates, and a fact counts only
/// when every candidate has it alike, so a near tie gives the facts both share and no more.
#[must_use]
pub fn match_facts(
    library: &[ModelEntry],
    size: [f64; 3],
    kind: Option<&str>,
    max_error: f64,
    margin: f64,
) -> Option<MatchedFacts> {
    let kind = kind?;
    let scored: Vec<(&ModelEntry, f64)> = library
        .iter()
        .filter(|m| m.defects.is_empty() && m.kind == kind)
        .map(|m| (m, misfit(m, size, None)))
        .collect();
    let best = scored.iter().map(|(_, e)| *e).min_by(f64::total_cmp)?;
    let limit = (best + margin).min(max_error);
    let candidates: Vec<&ModelEntry> = scored
        .iter()
        .filter(|(_, e)| *e <= limit)
        .map(|(m, _)| *m)
        .collect();
    let (first, rest) = candidates.split_first()?;
    let facts: BTreeMap<String, serde_json::Value> = first
        .facts
        .iter()
        .filter(|(k, v)| rest.iter().all(|m| m.facts.get(*k) == Some(*v)))
        .map(|(k, v)| (k.clone(), v.clone()))
        .collect();
    if facts.is_empty() {
        return None;
    }
    let source = if rest.is_empty() {
        first.name.clone()
    } else {
        format!("{} {kind} models", candidates.len())
    };
    Some(MatchedFacts { source, facts })
}

/// Where a model goes: a rotation (quaternion x y z w) and translation that put its box on the
/// fitted one, centred on it, its longer side along the fitted box's longer side; a lying
/// object's model is laid on its back.
#[must_use]
pub fn placement(
    m: &ModelEntry,
    centre: [f64; 3],
    yaw: f64,
    size: [f64; 3],
) -> ([f64; 4], [f64; 3]) {
    let (_, lying) = extent(size);
    // The fitted box's longer side, as a heading.
    let heading = if size[0] >= size[1] {
        yaw
    } else {
        yaw + std::f64::consts::FRAC_PI_2
    };
    let model_long_x = m.size_m[0] >= m.size_m[1];
    let rotation = if lying {
        // Pitch +90 deg about y lays +z onto +x, then the heading turns it: q = yaw * pitch.
        let (half_sin, half_cos) = ((heading / 2.0).sin(), (heading / 2.0).cos());
        let tilt = std::f64::consts::FRAC_PI_4.sin();
        [
            -half_sin * tilt,
            half_cos * tilt,
            half_sin * tilt,
            half_cos * tilt,
        ]
    } else {
        // Standing: the model's longer side turns onto the heading.
        let turn = if model_long_x {
            heading
        } else {
            heading - std::f64::consts::FRAC_PI_2
        };
        [0.0, 0.0, (turn / 2.0).sin(), (turn / 2.0).cos()]
    };
    // The model's own box centre, rotated, then moved onto the fitted centre.
    let mid = [
        m.min_m[0] + m.size_m[0] / 2.0,
        m.min_m[1] + m.size_m[1] / 2.0,
        m.min_m[2] + m.size_m[2] / 2.0,
    ];
    let moved = rotate(rotation, mid);
    (
        rotation,
        [
            centre[0] - moved[0],
            centre[1] - moved[1],
            centre[2] - moved[2],
        ],
    )
}

/// One mesh of a model's part, as an axis-aligned box in the model's own frame.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct PartBox {
    /// Its lowest corner, m.
    pub min_m: [f64; 3],
    /// Its size, m.
    pub size_m: [f64; 3],
}

/// A vector rotated by a unit quaternion (x y z w).
#[must_use]
pub fn rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let axis = [q[0], q[1], q[2]];
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let twice = cross(axis, v).map(|c| 2.0 * c);
    let turned = cross(axis, twice);
    [
        v[0] + q[3] * twice[0] + turned[0],
        v[1] + q[3] * twice[1] + turned[1],
        v[2] + q[3] * twice[2] + turned[2],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(name: &str, kind: &str, size: [f64; 3], defects: &[&str]) -> ModelEntry {
        ModelEntry {
            name: name.to_owned(),
            kind: kind.to_owned(),
            size_m: size,
            min_m: [-size[0] / 2.0, -size[1] / 2.0, 0.0],
            model: PathBuf::from(format!("{name}.glb")),
            parts: BTreeMap::new(),
            part_boxes: BTreeMap::new(),
            defects: defects.iter().map(|d| (*d).to_owned()).collect(),
            facts: BTreeMap::new(),
        }
    }

    #[test]
    fn facts_come_only_with_a_type_and_only_what_near_ties_share() {
        let fact = |steps: u32, material: &str| -> BTreeMap<String, serde_json::Value> {
            serde_json::from_str(&format!(
                r#"{{"steps": {steps}, "material": "{material}"}}"#
            ))
            .unwrap()
        };
        let mut six = entry("six", "stehleiter", [1.0, 0.6, 1.8], &[]);
        six.facts = fact(6, "aluminium");
        let mut seven = entry("seven", "stehleiter", [1.0, 0.6, 1.83], &[]);
        seven.facts = fact(7, "aluminium");
        let mut lean = entry("lean", "anlegeleiter", [0.5, 0.1, 1.8], &[]);
        lean.facts = fact(6, "holz");
        let lib = vec![six, seven, lean];
        // No agreed type: nothing, however well the size fits.
        assert!(match_facts(&lib, [1.0, 0.6, 1.8], None, 0.3, 0.05).is_none());
        // Two stepladders within the margin: only the material they share.
        let tie = match_facts(&lib, [1.0, 0.6, 1.81], Some("stehleiter"), 0.3, 0.05).unwrap();
        assert_eq!(tie.facts.keys().collect::<Vec<_>>(), ["material"]);
        assert_eq!(tie.source, "2 stehleiter models");
        // A clear winner gives all its facts; a poor fit gives none.
        let clear = match_facts(&lib, [1.0, 0.6, 1.8], Some("stehleiter"), 0.3, 0.0).unwrap();
        assert_eq!(
            (clear.source.as_str(), clear.facts["steps"].as_u64()),
            ("six", Some(6))
        );
        assert!(match_facts(&lib, [3.0, 0.5, 3.0], Some("stehleiter"), 0.3, 0.05).is_none());
    }

    #[test]
    fn the_model_the_localizer_named_gives_all_its_facts_before_the_size_match() {
        let mut six = entry("six", "stehleiter", [1.0, 0.6, 1.8], &[]);
        six.facts = serde_json::from_str(r#"{"steps": 6, "material": "aluminium"}"#).unwrap();
        let mut seven = entry("seven", "stehleiter", [1.0, 0.6, 1.83], &[]);
        seven.facts = serde_json::from_str(r#"{"steps": 7, "material": "aluminium"}"#).unwrap();
        let lib = vec![six, seven];
        // Named by shape: its card, though the size alone ties it with another.
        let named =
            object_facts(&lib, Some("seven"), Some([1.0, 0.6, 1.81]), None, 0.3, 0.05).unwrap();
        assert_eq!(
            (named.source.as_str(), named.facts["steps"].as_u64()),
            ("seven", Some(7))
        );
        // A name the library lacks falls back to the size match, which needs a type.
        assert!(object_facts(&lib, Some("gone"), Some([1.0, 0.6, 1.8]), None, 0.3, 0.05).is_none());
        let sized = object_facts(
            &lib,
            Some("gone"),
            Some([1.0, 0.6, 1.81]),
            Some("stehleiter"),
            0.3,
            0.05,
        )
        .unwrap();
        assert_eq!(sized.facts.keys().collect::<Vec<_>>(), ["material"]);
        assert!(object_facts(&lib, None, None, Some("stehleiter"), 0.3, 0.05).is_none());
    }

    fn library() -> Vec<ModelEntry> {
        vec![
            entry("step_6", "stehleiter", [0.6, 1.1, 1.8], &[]),
            entry(
                "step_6_broken",
                "stehleiter",
                [0.6, 1.1, 1.8],
                &["spreader_broken"],
            ),
            entry("lean_10", "anlegeleiter", [0.45, 0.6, 3.0], &[]),
            entry("podium_4", "podestleiter", [0.8, 1.3, 1.9], &[]),
        ]
    }

    #[test]
    fn the_closest_sound_model_of_the_agreed_type_wins() {
        let lib = library();
        assert_eq!(pick(&lib, [1.1, 0.6, 1.79], None).unwrap().name, "step_6");
        // The podium is as tall; the agreed type decides.
        assert_eq!(
            pick(&lib, [1.2, 0.7, 1.85], Some("podestleiter"))
                .unwrap()
                .name,
            "podium_4"
        );
        assert_eq!(pick(&lib, [0.6, 0.45, 3.1], None).unwrap().name, "lean_10");
        assert!(pick(&[], [1.0, 1.0, 1.0], None).is_none());
    }

    #[test]
    fn a_short_open_stepladder_stands_and_a_flat_ladder_lies() {
        assert!(!extent([0.8, 0.5, 0.75]).1);
        assert!(!extent([1.4, 0.7, 0.8]).1);
        assert!(extent([2.5, 0.45, 0.2]).1);
    }

    #[test]
    fn a_lying_box_matches_by_its_long_side() {
        let lib = library();
        // A 3 m ladder lying flat: long 3.0, across 0.45, 0.1 high.
        assert_eq!(pick(&lib, [3.0, 0.45, 0.1], None).unwrap().name, "lean_10");
    }

    #[test]
    fn a_standing_model_sits_on_the_fitted_box() {
        let m = entry("step_6", "stehleiter", [0.6, 1.1, 1.8], &[]);
        // Fitted long side along x at yaw 0: the model's long side is y, so it turns by -90 deg.
        let (q, t) = placement(&m, [5.0, 2.0, 0.9], 0.0, [1.1, 0.6, 1.8]);
        let long = rotate(q, [0.0, 1.0, 0.0]);
        assert!((long[0].abs() - 1.0).abs() < 1e-9, "{long:?}");
        // The model's box centre (0, 0, 0.9) lands on the fitted centre.
        let c = rotate(q, [0.0, 0.0, 0.9]);
        assert!((c[0] + t[0] - 5.0).abs() < 1e-9 && (c[2] + t[2] - 0.9).abs() < 1e-9);
    }

    #[test]
    fn a_lying_model_is_laid_along_the_fitted_box() {
        let m = entry("lean_10", "anlegeleiter", [0.45, 0.6, 3.0], &[]);
        let (q, _) = placement(&m, [6.0, 5.0, 0.05], 0.0, [3.0, 0.45, 0.1]);
        let up = rotate(q, [0.0, 0.0, 1.0]);
        assert!(
            (up[0].abs() - 1.0).abs() < 1e-9,
            "its height lies along x: {up:?}"
        );
    }
}
