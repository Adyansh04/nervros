//! The checklist a review asks about: object types, height bands and items, read from TOML.

use std::collections::BTreeSet;
use std::path::Path;

use serde::{Deserialize, Serialize};

use super::{ReviewError, read_toml};

/// A height band of an object, from the floor up.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Band {
    /// From the floor to `bottom_m`.
    Bottom,
    /// Between the other two.
    Middle,
    /// From `top_m` below the object's top.
    Top,
}

impl Band {
    /// Every band, bottom first.
    pub const ALL: [Self; 3] = [Self::Bottom, Self::Middle, Self::Top];

    /// Its name in files and prompts.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Bottom => "bottom",
            Self::Middle => "middle",
            Self::Top => "top",
        }
    }
}

/// How much of an item a photo can show.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Photo {
    /// All of it.
    Yes,
    /// Its look, not its function: the function stays "not inspected".
    Partly,
    /// Nothing: never asked, always "not inspected".
    No,
}

/// The heights the bands split at.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bands {
    /// The bottom band's top above the floor, m.
    pub bottom_m: f64,
    /// The top band's start below the object's top, m.
    pub top_m: f64,
}

impl Bands {
    /// A band's heights, low and high, m, on an object whose lowest point is `floor` and whose
    /// top is `top`.
    #[must_use]
    pub fn range(&self, band: Band, floor: f64, top: f64) -> (f64, f64) {
        match band {
            Band::Bottom => (floor, floor + self.bottom_m),
            Band::Middle => (floor + self.bottom_m, top - self.top_m),
            Band::Top => (top - self.top_m, top),
        }
    }
}

/// A kind of object the checklist knows.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ObjectType {
    /// Its id, used in `applies_to` and by the models.
    pub id: String,
    /// One line the models are given to tell the types apart.
    pub description: String,
}

/// One check.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Item {
    /// Its stable key in findings, protocols and evaluations.
    pub id: String,
    /// Its number on the source's sheet.
    #[serde(rename = "ref")]
    pub reference: String,
    /// The part, in the sheet's language.
    pub part: String,
    /// The check in the sheet's language.
    pub de: String,
    /// The check in English.
    pub en: String,
    /// The type ids it applies to, or `all`.
    pub applies_to: Vec<String>,
    /// The bands that show it.
    pub bands: Vec<Band>,
    /// Distinct sides that must show it ok before it counts as ok.
    pub sides_required: u8,
    /// How much a photo can show.
    pub photo: Photo,
    /// Whether it counts for a pass.
    pub mandatory: bool,
    /// What the model is asked; empty for items no photo shows.
    #[serde(default)]
    pub question: String,
    /// What the operator is asked in the review queue.
    pub review_question: String,
    /// How a defect looks, for the model.
    #[serde(default)]
    pub defect_looks_like: Vec<String>,
    /// How a sound part looks, for the model.
    #[serde(default)]
    pub ok_looks_like: Vec<String>,
    /// The simulator's defect names that make this item defective, for scoring.
    #[serde(default)]
    pub truth_keys: Vec<String>,
}

impl Item {
    /// Whether a model is asked about it at all.
    #[must_use]
    pub fn asked(&self) -> bool {
        self.photo != Photo::No
    }

    /// Whether it applies to an object of type `kind`; an unknown type takes every item.
    #[must_use]
    pub fn applies(&self, kind: Option<&str>) -> bool {
        match kind {
            None => true,
            Some(kind) => self.applies_to.iter().any(|t| t == "all" || t == kind),
        }
    }
}

/// A checklist file.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Checklist {
    /// Where the bands split.
    pub bands: Bands,
    /// The object types.
    #[serde(rename = "type")]
    pub types: Vec<ObjectType>,
    /// The checks, in the sheet's order.
    #[serde(rename = "item")]
    pub items: Vec<Item>,
}

impl Checklist {
    /// Reads and checks a checklist file.
    ///
    /// # Errors
    ///
    /// [`ReviewError`] when the file cannot be read or parsed, or breaks a rule of
    /// [`Self::validate`].
    pub fn load(path: &Path) -> Result<Self, ReviewError> {
        let checklist: Self = read_toml(path)?;
        checklist
            .validate()
            .map_err(|message| ReviewError::Invalid {
                path: path.display().to_string(),
                message,
            })?;
        Ok(checklist)
    }

    /// Checks ids, types, bands and sides.
    ///
    /// # Errors
    ///
    /// The first rule broken, in words.
    pub fn validate(&self) -> Result<(), String> {
        let types: BTreeSet<&str> = self.types.iter().map(|t| t.id.as_str()).collect();
        if types.len() != self.types.len() {
            return Err("two types share an id".to_owned());
        }
        let mut ids = BTreeSet::new();
        for item in &self.items {
            if !ids.insert(item.id.as_str()) {
                return Err(format!("two items share the id `{}`", item.id));
            }
            if let Some(t) = item
                .applies_to
                .iter()
                .find(|t| *t != "all" && !types.contains(t.as_str()))
            {
                return Err(format!(
                    "item `{}` applies to the unknown type `{t}`",
                    item.id
                ));
            }
            if item.bands.is_empty() || !(1..=4).contains(&item.sides_required) {
                return Err(format!(
                    "item `{}` needs at least one band and 1 to 4 sides required",
                    item.id
                ));
            }
            if item.asked() && item.question.trim().is_empty() {
                return Err(format!("item `{}` is asked but has no question", item.id));
            }
            // An item no model is asked about would never block a pass.
            if item.mandatory && !item.asked() {
                return Err(format!(
                    "item `{}` is mandatory, but no photo shows it (photo = \"no\")",
                    item.id
                ));
            }
        }
        if !self.items.iter().any(|i| i.mandatory && i.asked()) {
            return Err("no mandatory item is asked: nothing would decide a pass".to_owned());
        }
        if !(self.bands.bottom_m > 0.0 && self.bands.top_m > 0.0) {
            return Err("the bands' heights must be positive".to_owned());
        }
        Ok(())
    }

    /// The item with this id.
    #[must_use]
    pub fn item(&self, id: &str) -> Option<&Item> {
        self.items.iter().find(|i| i.id == id)
    }

    /// The items a model is asked about in `band`, in the sheet's order.
    pub fn asked_in(&self, band: Band) -> impl Iterator<Item = &Item> {
        self.items
            .iter()
            .filter(move |i| i.asked() && i.bands.contains(&band))
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A small checklist: two types, an item every photo shows, a typed one and one never asked.
    pub(crate) const SMALL: &str = r#"
        [bands]
        bottom_m = 0.4
        top_m = 0.4
        [[type]]
        id = "step"
        description = "an A-frame"
        [[type]]
        id = "lean"
        description = "a leaning one"
        [[item]]
        id = "feet"
        ref = "9"
        part = "Füße"
        de = "Füße da"
        en = "Feet present"
        applies_to = ["all"]
        bands = ["bottom"]
        sides_required = 4
        photo = "yes"
        mandatory = true
        question = "Are the feet there?"
        review_question = "Feet ok?"
        truth_keys = ["foot_missing"]
        [[item]]
        id = "spreaders"
        ref = "6"
        part = "Spreizen"
        de = "Spreizen da"
        en = "Spreaders present"
        applies_to = ["step"]
        bands = ["middle"]
        sides_required = 2
        photo = "yes"
        mandatory = true
        question = "Are the spreaders there?"
        review_question = "Spreaders ok?"
        [[item]]
        id = "edges"
        ref = "forms"
        part = "Kanten"
        de = "keine Grate"
        en = "No burrs"
        applies_to = ["all"]
        bands = ["middle"]
        sides_required = 1
        photo = "no"
        mandatory = false
        review_question = "Edges ok?"
    "#;

    pub(crate) fn small() -> Checklist {
        let checklist: Checklist = toml::from_str(SMALL).unwrap();
        checklist.validate().unwrap();
        checklist
    }

    #[test]
    fn the_small_checklist_reads_with_its_types_and_bands() {
        let c = small();
        assert_eq!(c.items.len(), 3);
        assert_eq!(
            c.asked_in(Band::Middle)
                .map(|i| i.id.as_str())
                .collect::<Vec<_>>(),
            ["spreaders"]
        );
        let spreaders = c.item("spreaders").unwrap();
        assert!(spreaders.applies(Some("step")) && !spreaders.applies(Some("lean")));
        assert!(spreaders.applies(None));
        assert!(!c.item("edges").unwrap().asked());
    }

    #[test]
    fn a_broken_checklist_is_refused_with_the_reason() {
        let unknown_type = SMALL.replace(r#"applies_to = ["step"]"#, r#"applies_to = ["tub"]"#);
        let c: Checklist = toml::from_str(&unknown_type).unwrap();
        assert!(c.validate().unwrap_err().contains("unknown type `tub`"));
        let no_question = SMALL.replace("question = \"Are the feet there?\"\n", "");
        let c: Checklist = toml::from_str(&no_question).unwrap();
        assert!(c.validate().unwrap_err().contains("no question"));
        assert!(
            toml::from_str::<Checklist>(&SMALL.replace("mandatory = true", "must = 1")).is_err()
        );
        // edges is not asked: mandatory, it could never block a pass.
        let unasked: Checklist =
            toml::from_str(&SMALL.replace("mandatory = false", "mandatory = true")).unwrap();
        assert!(
            unasked
                .validate()
                .unwrap_err()
                .contains("no photo shows it")
        );
        let nothing: Checklist =
            toml::from_str(&SMALL.replace("mandatory = true", "mandatory = false")).unwrap();
        assert!(
            nothing
                .validate()
                .unwrap_err()
                .contains("no mandatory item")
        );
    }

    #[test]
    fn sighthounds_checklist_is_valid() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../sighthound_bringup/config/nervros/review/checklist.toml");
        if path.exists() {
            let c = Checklist::load(&path).unwrap();
            assert!(c.items.len() >= 14);
        }
    }
}
