//! The review's files under a run, `<run>/review/<object>/`: the timeline the chat card and the
//! object page draw, each model call's log, the crops sent, the findings and the verdict. The
//! window and the protocol read only these, so a recorded run reopens as it was.

use std::fmt::Write as _;
use std::io::Write as _;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use sha2::{Digest as _, Sha256};

use super::ReviewError;
use super::ask::Reply;
use super::rules::{Decision, Finding, ImageSet, Outcome, Pass, TypeAnswer, Verdict};
use crate::write_atomic;

/// An image as a step sent it.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct StepImage {
    /// Its letter in the call.
    pub letter: String,
    /// The evidence id of the frame it was cut from.
    pub evidence: String,
    /// The crop, relative to the object's review folder.
    pub file: String,
    /// The rectangle of the frame it shows, pixels: x, y, width, height.
    pub rect: (u32, u32, u32, u32),
    /// What it is (`front side, look_up, front_optical`).
    pub label: String,
}

/// How a step stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum StepState {
    /// Asked, no reply yet.
    Running,
    /// Answered and checked.
    Done,
    /// No usable reply.
    Failed,
}

/// One event of a review, as a line of `timeline.ndjson` and the payload of the session's review
/// event. Carries file paths, never image bytes.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(tag = "event", rename_all = "snake_case")]
pub enum ReviewEvent {
    /// The review of an object began.
    Started {
        /// The object's id.
        object: String,
        /// Its run folder.
        run: PathBuf,
    },
    /// A model call: sent, then answered or failed (the same `n` twice).
    Step {
        /// The object's id.
        object: String,
        /// The call's number in this review.
        n: usize,
        /// The pass.
        pass: Pass,
        /// The height band, when the call is about one.
        band: Option<String>,
        /// The image set.
        set: ImageSet,
        /// The model that answered, once one has.
        model: Option<String>,
        /// The images sent.
        images: Vec<StepImage>,
        /// How it stands.
        state: StepState,
        /// What the model saw, item by item, once answered; the error when it failed.
        lines: Vec<String>,
    },
    /// A region the model asked to see closer, cut from the original frame.
    Zoom {
        /// The object's id.
        object: String,
        /// The image letter the region is in.
        image: String,
        /// The box in that image, 0 to 1000.
        bbox: [u32; 4],
        /// Why the model asked.
        why: String,
    },
    /// The rules' verdict.
    Verdict {
        /// The object's id.
        object: String,
        /// The outcome.
        outcome: Box<Outcome>,
    },
    /// The review ended.
    Finished {
        /// The object's id.
        object: String,
        /// Model calls made.
        calls: usize,
        /// Their cost, US dollars.
        usd: f64,
        /// Wall time, seconds.
        seconds: f64,
    },
}

/// One model call, as `calls/<nnn>.json` keeps it for the record and for replay.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct CallLog {
    /// The call's number.
    pub n: usize,
    /// The replay key: the hash of the role, the preamble, the prompt and the images' hashes.
    pub key: String,
    /// The role asked.
    pub role: String,
    /// The pass.
    pub pass: Pass,
    /// The image set.
    pub set: ImageSet,
    /// The model that answered.
    pub model: String,
    /// The system prompt's hash (the text is in the profile's prompt files).
    pub preamble_sha256: String,
    /// The text after the images.
    pub prompt: String,
    /// The images sent, with their hashes.
    pub images: Vec<(StepImage, String)>,
    /// The reply as it came.
    pub raw: String,
    /// The reply as checked; none when it did not pass.
    pub reply: Option<Reply>,
    /// Why there is no usable reply.
    pub error: Option<String>,
    /// Prompt tokens.
    pub input_tokens: u64,
    /// Reply tokens.
    pub output_tokens: u64,
    /// Prompt tokens read from the cache.
    pub cached_tokens: u64,
    /// The call's cost, US dollars.
    pub usd: f64,
    /// Wall time, milliseconds.
    pub ms: u64,
}

/// `findings.json`: every answer, per item and per pass.
#[derive(Debug, Clone, Default, PartialEq, Deserialize, Serialize)]
pub struct Findings {
    /// The item answers.
    pub findings: Vec<Finding>,
    /// The type answers.
    pub types: Vec<TypeAnswer>,
}

/// `verdict.json`: the rules' outcome with its cost and the hashes of what produced it.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct VerdictFile {
    /// The object's id.
    pub object: String,
    /// The outcome.
    pub outcome: Outcome,
    /// Model calls made.
    pub calls: usize,
    /// Their cost, US dollars.
    pub usd: f64,
    /// The review's wall time, seconds.
    pub seconds: f64,
    /// The date the rules were applied on.
    pub today: String,
    /// Hashes of the checklist, the rules and the prompts.
    pub hashes: Vec<(String, String)>,
    /// Writing the models read on the object, each with the frames it was read in.
    #[serde(default)]
    pub texts: Vec<SeenText>,
}

/// Writing read on an object, with where and by whom.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
pub struct SeenText {
    /// The writing, as read.
    pub text: String,
    /// The frames it was read in.
    pub evidence: Vec<String>,
    /// The models that read it.
    pub models: Vec<String>,
}

/// One reviewed object, as the run's `site.json` lists it.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct SiteObject {
    /// The object's id.
    pub object: String,
    /// The robot's verdict.
    pub verdict: Verdict,
    /// With the operator's decisions.
    #[serde(rename = "final")]
    pub final_verdict: Verdict,
    /// Who decided, when an operator did.
    pub decided_by: Option<String>,
    /// Why it fails.
    pub reasons: Vec<String>,
    /// What a pass still lacks, in sentences.
    pub unmet: Vec<String>,
    /// Model calls made.
    pub calls: usize,
    /// Their cost, US dollars.
    pub usd: f64,
    /// Its box's centre and heading in the map, from its image index: x, y, z (m), yaw (rad).
    pub pose: Option<[f64; 4]>,
    /// Its box's length, width and height, m.
    pub size: Option<[f64; 3]>,
    /// Its overview frame, relative to the run.
    pub overview: Option<String>,
    /// The checklist items found defective, by id, to place them on the object.
    #[serde(default)]
    pub defects: Vec<String>,
    /// The type both overview answers named, if they agreed.
    #[serde(default)]
    pub kind: Option<String>,
}

/// `<run>/review/site.json`: every reviewed object of a run, `FAIL` first, then `NEEDS_REVIEW`,
/// then `PASS`, each by id.
#[derive(Debug, Clone, Default, PartialEq, Deserialize, Serialize)]
pub struct Site {
    /// The objects.
    pub objects: Vec<SiteObject>,
    /// Model calls made, all objects.
    pub calls: usize,
    /// Their cost, US dollars.
    pub usd: f64,
}

impl Site {
    /// Gathers the verdicts under `<run>/review/`, with each object's pose from its image index
    /// (`index_of` gives an object's index file).
    #[must_use]
    pub fn gather(run: &Path, index_of: impl Fn(&str) -> PathBuf) -> Self {
        let mut objects: Vec<SiteObject> = std::fs::read_dir(run.join("review"))
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|e| std::fs::read_to_string(e.path().join("verdict.json")).ok())
            .filter_map(|t| serde_json::from_str::<VerdictFile>(&t).ok())
            .map(|v| {
                let index = super::index::ImageIndex::load(&index_of(&v.object)).ok();
                let overview = index.as_ref().and_then(|i| {
                    let frame = i.frames.iter().find(|f| f.overview)?;
                    let folder = index_of(&v.object).parent()?.join(&frame.file);
                    Some(folder.strip_prefix(run).ok()?.display().to_string())
                });
                SiteObject {
                    object: v.object.clone(),
                    verdict: v.outcome.verdict,
                    final_verdict: v.outcome.final_verdict,
                    decided_by: v.outcome.decided_by.clone(),
                    reasons: v.outcome.reasons.clone(),
                    unmet: v.outcome.unmet.iter().map(|u| u.sentence.clone()).collect(),
                    calls: v.calls,
                    usd: v.usd,
                    pose: index.as_ref().and_then(|i| i.pose),
                    size: index.as_ref().and_then(|i| i.size),
                    overview,
                    kind: v.outcome.agreed_type.clone(),
                    defects: v
                        .outcome
                        .criteria
                        .iter()
                        .filter(|c| c.state == super::rules::State::Defect)
                        .map(|c| c.item.clone())
                        .collect(),
                }
            })
            .collect();
        let rank = |v: Verdict| match v {
            Verdict::Fail => 0,
            Verdict::NeedsReview => 1,
            Verdict::Pass => 2,
        };
        objects.sort_by_key(|o| (rank(o.final_verdict), o.object.len(), o.object.clone()));
        Self {
            calls: objects.iter().map(|o| o.calls).sum(),
            usd: objects.iter().map(|o| o.usd).sum(),
            objects,
        }
    }

    /// Writes it as `<run>/review/site.json`.
    ///
    /// # Errors
    ///
    /// When it cannot be written.
    pub fn write(&self, run: &Path) -> Result<(), ReviewError> {
        let path = run.join("review").join("site.json");
        let text = serde_json::to_vec_pretty(self).map_err(|e| ReviewError::Parse {
            path: path.display().to_string(),
            message: e.to_string(),
        })?;
        write_atomic(&path, &text).map_err(|e| io(&path, e))
    }
}

/// An object's review folder.
#[derive(Debug, Clone)]
pub struct ObjectDir {
    dir: PathBuf,
}

/// The hex SHA-256 of bytes.
#[must_use]
pub fn sha256(bytes: &[u8]) -> String {
    Sha256::digest(bytes)
        .iter()
        .fold(String::new(), |mut hex, b| {
            let _ = write!(hex, "{b:02x}");
            hex
        })
}

fn io(path: &Path, source: std::io::Error) -> ReviewError {
    ReviewError::Read {
        path: path.display().to_string(),
        source,
    }
}

impl ObjectDir {
    /// `<run>/review/<object>/`, created.
    ///
    /// # Errors
    ///
    /// When the folder cannot be created.
    pub fn create(run: &Path, object: &str) -> Result<Self, ReviewError> {
        let dir = run.join("review").join(object);
        std::fs::create_dir_all(dir.join("calls")).map_err(|e| io(&dir, e))?;
        std::fs::create_dir_all(dir.join("crops")).map_err(|e| io(&dir, e))?;
        Ok(Self { dir })
    }

    /// Clears an earlier review's timeline, findings and verdict, and its calls and crops unless
    /// `keep_calls` (a replay reads them). A replay keeps the operator's decisions; a fresh review
    /// sets them aside in `decisions-previous.json`, as they answered the last review's doubts.
    ///
    /// # Errors
    ///
    /// When a file cannot be removed.
    pub fn restart(&self, keep_calls: bool) -> Result<(), ReviewError> {
        let decisions = self.dir.join("decisions.json");
        if !keep_calls && decisions.is_file() {
            let aside = self.dir.join("decisions-previous.json");
            std::fs::rename(&decisions, &aside).map_err(|e| io(&decisions, e))?;
        }
        for name in ["timeline.ndjson", "findings.json", "verdict.json"] {
            let path = self.dir.join(name);
            match std::fs::remove_file(&path) {
                Err(e) if e.kind() != std::io::ErrorKind::NotFound => return Err(io(&path, e)),
                _ => {}
            }
        }
        if !keep_calls {
            for name in ["calls", "crops"] {
                let path = self.dir.join(name);
                std::fs::remove_dir_all(&path).map_err(|e| io(&path, e))?;
                std::fs::create_dir_all(&path).map_err(|e| io(&path, e))?;
            }
        }
        Ok(())
    }

    /// The folder.
    #[must_use]
    pub fn path(&self) -> &Path {
        &self.dir
    }

    fn json<T: Serialize>(&self, name: &str, value: &T) -> Result<(), ReviewError> {
        let path = self.dir.join(name);
        let text = serde_json::to_vec_pretty(value).map_err(|e| ReviewError::Parse {
            path: path.display().to_string(),
            message: e.to_string(),
        })?;
        write_atomic(&path, &text).map_err(|e| io(&path, e))
    }

    /// Appends an event to `timeline.ndjson`.
    ///
    /// # Errors
    ///
    /// When the line cannot be written.
    pub fn event(&self, event: &ReviewEvent) -> Result<(), ReviewError> {
        let path = self.dir.join("timeline.ndjson");
        let mut line = serde_json::to_string(event).unwrap_or_default();
        line.push('\n');
        std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&path)
            .and_then(|mut f| f.write_all(line.as_bytes()))
            .map_err(|e| io(&path, e))
    }

    /// The timeline's events, oldest first; lines that do not parse are left out.
    #[must_use]
    pub fn timeline(&self) -> Vec<ReviewEvent> {
        std::fs::read_to_string(self.dir.join("timeline.ndjson"))
            .unwrap_or_default()
            .lines()
            .filter_map(|l| serde_json::from_str(l).ok())
            .collect()
    }

    /// The object's review folder in `run`, if it has one; nothing is created.
    #[must_use]
    pub fn open(run: &Path, object: &str) -> Option<Self> {
        let dir = run.join("review").join(object);
        dir.is_dir().then_some(Self { dir })
    }

    /// Writes a crop and returns its path relative to the folder.
    ///
    /// # Errors
    ///
    /// When it cannot be written.
    pub fn crop(&self, n: usize, letter: &str, jpeg: &[u8]) -> Result<String, ReviewError> {
        let name = format!("crops/{n:03}-{letter}.jpg");
        let path = self.dir.join(&name);
        write_atomic(&path, jpeg).map_err(|e| io(&path, e))?;
        Ok(name)
    }

    /// Writes a call's log.
    ///
    /// # Errors
    ///
    /// When it cannot be written.
    pub fn call(&self, log: &CallLog) -> Result<(), ReviewError> {
        self.json(&format!("calls/{:03}.json", log.n), log)
    }

    /// Every call log, for replay.
    #[must_use]
    pub fn calls(&self) -> Vec<CallLog> {
        let mut logs: Vec<CallLog> = std::fs::read_dir(self.dir.join("calls"))
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|e| std::fs::read_to_string(e.path()).ok())
            .filter_map(|t| serde_json::from_str(&t).ok())
            .collect();
        logs.sort_by_key(|l| l.n);
        logs
    }

    /// Writes `findings.json`.
    ///
    /// # Errors
    ///
    /// When it cannot be written.
    pub fn findings(&self, findings: &Findings) -> Result<(), ReviewError> {
        self.json("findings.json", findings)
    }

    /// Reads `findings.json`, for re-running the rules.
    #[must_use]
    pub fn read_findings(&self) -> Option<Findings> {
        let text = std::fs::read_to_string(self.dir.join("findings.json")).ok()?;
        serde_json::from_str(&text).ok()
    }

    /// Writes `verdict.json`.
    ///
    /// # Errors
    ///
    /// When it cannot be written.
    pub fn verdict(&self, verdict: &VerdictFile) -> Result<(), ReviewError> {
        self.json("verdict.json", verdict)
    }

    /// The operator's decisions, oldest first; none when there is no file.
    #[must_use]
    pub fn decisions(&self) -> Vec<Decision> {
        std::fs::read_to_string(self.dir.join("decisions.json"))
            .ok()
            .and_then(|t| serde_json::from_str(&t).ok())
            .unwrap_or_default()
    }

    /// Appends an operator decision to `decisions.json`.
    ///
    /// # Errors
    ///
    /// When it cannot be written.
    pub fn decide(&self, decision: Decision) -> Result<(), ReviewError> {
        let mut all = self.decisions();
        all.push(decision);
        self.json("decisions.json", &all)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn events_append_and_decisions_accumulate_until_a_fresh_review() {
        let run = std::env::temp_dir().join(format!("review-store-{}", std::process::id()));
        let dir = ObjectDir::create(&run, "L3").unwrap();
        let started = ReviewEvent::Started {
            object: "L3".to_owned(),
            run: run.clone(),
        };
        dir.event(&started).unwrap();
        dir.event(&started).unwrap();
        let text = std::fs::read_to_string(dir.path().join("timeline.ndjson")).unwrap();
        assert_eq!(text.lines().count(), 2);
        assert_eq!(dir.timeline(), [started.clone(), started.clone()]);
        assert!(ObjectDir::open(&run, "L3").is_some() && ObjectDir::open(&run, "L4").is_none());
        assert!(text.contains("\"event\":\"started\""));
        dir.restart(false).unwrap();
        assert!(!dir.path().join("timeline.ndjson").exists());
        assert!(dir.decisions().is_empty());
        for by in ["Ana", "Ben"] {
            dir.decide(Decision {
                key: "feet".to_owned(),
                decision: super::super::rules::DecisionKind::Ok,
                by: by.to_owned(),
                at: "now".to_owned(),
                note: String::new(),
            })
            .unwrap();
        }
        dir.restart(true).unwrap();
        assert_eq!(
            dir.decisions().len(),
            2,
            "a replay keeps the operator's decisions"
        );
        dir.restart(false).unwrap();
        assert!(dir.decisions().is_empty(), "a fresh review sets them aside");
        assert!(dir.path().join("decisions-previous.json").exists());
        assert_eq!(sha256(b"abc").len(), 64);
        std::fs::remove_dir_all(run).unwrap();
    }
}
