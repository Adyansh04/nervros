//! Photos of real objects through the review's checklist and prompts, one at a time: whether the
//! models recognise defects on photos that are not the robot's views. Each photo is asked every
//! item a photo can show in one call, as image A, and the answers are scored against the photos'
//! labels. No sides, image sets or verdict rules apply: this measures what the models see, not
//! what the review decides.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;

use serde::{Deserialize, Serialize};

use super::ask::{self, Said};
use super::checklist::Item;
use super::passes::Asker;
use super::{ReviewFiles, safe_id};
use crate::llm::{ImageInput, Shot};
use crate::providers::Role;

/// A labelled photo, as a photo list holds it (other fields are left alone).
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
pub struct Photo {
    /// Its id ("rl-0001").
    pub id: String,
    /// The image, relative to the list's folder.
    pub file: String,
    /// What a correct look finds: `FAIL`, `NO_VISIBLE_DEFECT` or `UNSURE`.
    pub expected: String,
    /// The defects it shows, `item: what` each, separated by `;`; empty for none.
    #[serde(default)]
    pub defects: String,
}

impl Photo {
    /// The checklist items its label names as defective.
    #[must_use]
    pub fn defect_items(&self) -> Vec<String> {
        self.defects
            .split(';')
            .filter_map(|d| d.split(':').next())
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned)
            .collect()
    }
}

/// Why each photo of the list `folder` holds cannot be asked, by id: an id that is no file name
/// or an image that cannot be opened. Checked before the first paid call, so no photo is paid
/// for and then lost.
#[must_use]
pub fn unaskable(photos: &[Photo], folder: &Path) -> BTreeMap<String, String> {
    photos
        .iter()
        .filter_map(|p| {
            let why = if safe_id(&p.id) {
                let path = folder.join(&p.file);
                image::image_dimensions(&path)
                    .err()
                    .map(|e| format!("{}: {e}", path.display()))?
            } else {
                "the photo id is no safe file name".to_owned()
            };
            Some((p.id.clone(), why))
        })
        .collect()
}

/// What the models said of one photo.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PhotoAnswer {
    /// The photo's id.
    pub photo: String,
    /// The items said defective.
    pub defects: Vec<String>,
    /// The items it does not show.
    pub cannot_see: Vec<String>,
    /// The items said sound.
    pub ok: Vec<String>,
    /// The model that answered.
    pub model: String,
    /// What the calls cost, US dollars.
    pub usd: f64,
    /// The last reply as the model wrote it, for the log.
    pub reply: String,
    /// Why no usable reply came, when none did.
    pub failed: Option<String>,
}

impl PhotoAnswer {
    /// The answer of a photo that could not be asked, `why`: scored as failed, never as sound.
    #[must_use]
    pub fn failure(photo: &str, why: String) -> Self {
        Self {
            photo: photo.to_owned(),
            failed: Some(why),
            ..Self::default()
        }
    }
}

/// Asks one photo every item a photo can show, once more with the reason when the reply does not
/// pass the review's checks.
pub async fn ask_photo(
    asker: &dyn Asker,
    files: &ReviewFiles,
    noun: &str,
    photo: &Photo,
    image: ImageInput,
) -> PhotoAnswer {
    let items: Vec<&Item> = files.checklist.items.iter().filter(|i| i.asked()).collect();
    let ids: Vec<&str> = items.iter().map(|i| i.id.as_str()).collect();
    let preamble = files.prompts.preamble(noun, &ask::items_text(&items));
    let mut prompt = format!(
        "{}\nThis is one photo of a real {noun}, not a robot's view: answer from it alone, and a \
         part it does not show is cannot_see.",
        files.prompts.task(noun, &photo.id, "photo", "")
    );
    let letters = ["A".to_owned()];
    let shots = vec![Shot {
        label: "Image A: the photo".to_owned(),
        image,
    }];
    let mut answer = PhotoAnswer {
        photo: photo.id.clone(),
        ..PhotoAnswer::default()
    };
    for attempt in 0..2 {
        let reply = match asker
            .ask(
                Role::Review,
                &preamble,
                &prompt,
                shots.clone(),
                &ask::schema(),
            )
            .await
        {
            Ok(reply) => reply,
            Err(why) => {
                answer.failed = Some(why);
                return answer;
            }
        };
        answer.usd += asker.usd(&reply);
        answer.model.clone_from(&reply.model);
        answer.reply.clone_from(&reply.text);
        match ask::parse(&reply.text)
            .and_then(|r| ask::validate(&r, &ids, &letters, None).map(|()| r))
        {
            Ok(checked) => {
                for a in checked.items {
                    match a.status {
                        Said::Defect => answer.defects.push(a.item),
                        Said::CannotSee => answer.cannot_see.push(a.item),
                        Said::Ok => answer.ok.push(a.item),
                        Said::NotApplicable => {}
                    }
                }
                answer.failed = None;
                return answer;
            }
            Err(why) => {
                if attempt == 0 {
                    let _ = write!(
                        prompt,
                        "\nYour last answer was refused ({why}). Answer again, every check once."
                    );
                }
                answer.failed = Some(why);
            }
        }
    }
    answer
}

/// How the answers fare against the labels.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct PhotoScore {
    /// Photos answered.
    pub answered: usize,
    /// Photos with no usable answer.
    pub failed: usize,
    /// Answered photos labelled `FAIL`.
    pub defective: usize,
    /// Of those, with at least one labelled item said defective.
    pub found: usize,
    /// Of those, with no item at all said defective: the review would have seen it sound.
    pub false_ok: usize,
    /// Answered photos labelled `NO_VISIBLE_DEFECT`.
    pub sound: usize,
    /// Of those, with an item said defective.
    pub false_alarms: usize,
    /// Per checklist item, its labelled defects said defective and all of them.
    pub per_item: BTreeMap<String, [usize; 2]>,
    /// What the calls cost, US dollars.
    pub usd: f64,
}

/// Scores the answers against the photos' labels; `UNSURE` photos count in neither class.
#[must_use]
pub fn score(photos: &[Photo], answers: &[PhotoAnswer]) -> PhotoScore {
    let mut s = PhotoScore::default();
    for answer in answers {
        s.usd += answer.usd;
        let Some(photo) = photos.iter().find(|p| p.id == answer.photo) else {
            continue;
        };
        if answer.failed.is_some() {
            s.failed += 1;
            continue;
        }
        s.answered += 1;
        let said = |item: &str| answer.defects.iter().any(|d| d == item);
        match photo.expected.as_str() {
            "FAIL" => {
                s.defective += 1;
                let labelled = photo.defect_items();
                for item in &labelled {
                    let entry = s.per_item.entry(item.clone()).or_default();
                    entry[0] += usize::from(said(item));
                    entry[1] += 1;
                }
                s.found += usize::from(labelled.iter().any(|item| said(item)));
                s.false_ok += usize::from(answer.defects.is_empty());
            }
            "NO_VISIBLE_DEFECT" => {
                s.sound += 1;
                s.false_alarms += usize::from(!answer.defects.is_empty());
            }
            _ => {}
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn photo(id: &str, expected: &str, defects: &str) -> Photo {
        Photo {
            id: id.to_owned(),
            file: format!("images/{id}.jpg"),
            expected: expected.to_owned(),
            defects: defects.to_owned(),
        }
    }

    fn said(id: &str, defects: &[&str]) -> PhotoAnswer {
        PhotoAnswer {
            photo: id.to_owned(),
            defects: defects.iter().map(|d| (*d).to_owned()).collect(),
            usd: 0.01,
            ..PhotoAnswer::default()
        }
    }

    #[test]
    fn a_photo_that_cannot_be_read_is_named_before_any_is_asked() {
        let dir = tempfile::tempdir().unwrap();
        image::RgbImage::new(4, 4)
            .save(dir.path().join("images_a.jpg"))
            .unwrap();
        let mut good = photo("a", "FAIL", "feet: missing");
        good.file = "images_a.jpg".to_owned();
        let missing = photo("b", "FAIL", "feet: missing");
        let unsafe_id = photo("../c", "FAIL", "feet: missing");
        let bad = unaskable(&[good, missing, unsafe_id], dir.path());
        assert_eq!(bad.keys().collect::<Vec<_>>(), ["../c", "b"]);
        let failed = PhotoAnswer::failure("b", bad["b"].clone());
        let s = score(&[photo("b", "FAIL", "feet: missing")], &[failed]);
        assert_eq!((s.answered, s.failed, s.false_ok), (0, 1, 0));
    }

    #[test]
    fn a_labelled_defect_found_a_missed_one_and_a_false_alarm_are_counted_apart() {
        let photos = [
            photo("a", "FAIL", "stiles: bent; feet: missing cap"),
            photo("b", "FAIL", "rungs: cracked"),
            photo("c", "NO_VISIBLE_DEFECT", ""),
            photo("d", "UNSURE", "feet: worn?"),
            photo("e", "NO_VISIBLE_DEFECT", ""),
        ];
        assert_eq!(photos[0].defect_items(), ["stiles", "feet"]);
        let mut failed = said("e", &[]);
        failed.failed = Some("no JSON".to_owned());
        let answers = [
            said("a", &["stiles"]),
            said("b", &[]),
            said("c", &["contamination"]),
            said("d", &["feet"]),
            failed,
        ];
        let s = score(&photos, &answers);
        assert_eq!((s.answered, s.failed), (4, 1));
        assert_eq!((s.defective, s.found, s.false_ok), (2, 1, 1));
        assert_eq!((s.sound, s.false_alarms), (1, 1));
        assert_eq!(s.per_item["stiles"], [1, 1]);
        assert_eq!(s.per_item["feet"], [0, 1]);
        assert_eq!(s.per_item["rungs"], [0, 1]);
        assert!((s.usd - 0.05).abs() < 1e-9);
    }
}
