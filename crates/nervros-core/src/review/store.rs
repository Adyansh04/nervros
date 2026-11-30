//! The review's files under a run, `<run>/review/<object>/`: the timeline the chat card and the
//! object page draw, each model call's log, the crops sent, the findings and the verdict. The
//! window and the protocol read only these, so a recorded run reopens as it was.

use std::fmt::Write as _;
use std::io::Write as _;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use sha2::{Digest as _, Sha256};

use super::ask::Reply;
use super::rules::{Decision, DecisionKind, Finding, ImageSet, Outcome, Pass, TypeAnswer, Verdict};
use super::{ReviewConfig, ReviewError};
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
    /// No verdict yet: not reviewed, under review, or its review failed (`NEEDS_REVIEW` then).
    #[serde(default)]
    pub unreviewed: bool,
    /// The model the register names for the object's first readable code, else the one the
    /// localizer matched by shape, which the 3D view draws instead of the closest by size; none
    /// without either.
    #[serde(default)]
    pub model: Option<String>,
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

/// The hashes `ReviewFiles::load` records in a verdict now: the checklist, the rules and the
/// system prompt; none when one cannot be read.
fn current_hashes(config: &ReviewConfig) -> Option<Vec<String>> {
    (config.hashed_files().iter())
        .map(|p| std::fs::read(p).ok().map(|b| sha256(&b)))
        .collect()
}

/// Whether a verdict no longer stands: the object's image index is newer than it (frames were
/// added after), or the checklist, the rules or the prompt differ from the ones it was reached
/// with.
fn is_stale(verdict: &Path, index: &Path, v: &VerdictFile, config: &ReviewConfig) -> bool {
    let modified = |p: &Path| std::fs::metadata(p).and_then(|m| m.modified()).ok();
    if modified(index)
        .zip(modified(verdict))
        .is_some_and(|(i, v)| i > v)
    {
        return true;
    }
    !v.hashes.is_empty()
        && current_hashes(config)
            .is_some_and(|now| now.iter().ne(v.hashes.iter().map(|(_, hash)| hash)))
}

/// The row of an object with no verdict: `NEEDS_REVIEW`, saying why.
fn without_verdict(object: String, why: String) -> SiteObject {
    SiteObject {
        object,
        verdict: Verdict::NeedsReview,
        final_verdict: Verdict::NeedsReview,
        decided_by: None,
        reasons: Vec::new(),
        unmet: vec![why],
        calls: 0,
        usd: 0.0,
        pose: None,
        size: None,
        overview: None,
        kind: None,
        unreviewed: true,
        model: None,
        defects: Vec::new(),
    }
}

/// An object's row: its verdict, or `NEEDS_REVIEW` saying why there is none, with its pose,
/// size and overview from its image index (or the found list), and the register's model.
fn site_row(
    run: &Path,
    config: &ReviewConfig,
    register: Option<&super::register::Register>,
    found: Option<&super::FoundObject>,
    id: String,
) -> SiteObject {
    let index_path = config.index_path(run, &id);
    let index = super::index::ImageIndex::load(&index_path).ok();
    let overview = index.as_ref().and_then(|i| {
        let frame = i.frames.iter().find(|f| f.overview)?;
        let file = index_path.parent()?.join(&frame.file);
        Some(file.strip_prefix(run).ok()?.display().to_string())
    });
    let path = run.join("review").join(&id).join("verdict.json");
    // Not inspected: found, with neither evidence nor a review of its own.
    let inspected = index.is_some()
        || index_path.parent().is_some_and(Path::is_dir)
        || run.join("review").join(&id).is_dir();
    let verdict = std::fs::read_to_string(&path)
        .map_err(|_| {
            if inspected {
                "not reviewed: no verdict yet (not started, under way, or the review \
                     failed)"
                    .to_owned()
            } else {
                "not inspected: found, but no view of it was saved (the patrol did \
                     not reach it)"
                    .to_owned()
            }
        })
        .and_then(|t| {
            serde_json::from_str::<VerdictFile>(&t)
                .map_err(|e| format!("its verdict cannot be read: {e}"))
        })
        .and_then(|v| {
            if is_stale(&path, &index_path, &v, config) {
                Err(
                    "being re-reviewed: the evidence or the review files changed after \
                     its verdict was written"
                        .to_owned(),
                )
            } else {
                Ok(v)
            }
        });
    let mut row = match verdict {
        Ok(v) => SiteObject {
            object: id,
            verdict: v.outcome.verdict,
            final_verdict: v.outcome.final_verdict,
            decided_by: v.outcome.decided_by.clone(),
            reasons: v.outcome.reasons.clone(),
            unmet: v.outcome.unmet.iter().map(|u| u.sentence.clone()).collect(),
            calls: v.calls,
            usd: v.usd,
            pose: None,
            size: None,
            overview: None,
            kind: v.outcome.agreed_type.clone(),
            unreviewed: false,
            model: None,
            defects: v
                .outcome
                .criteria
                .iter()
                .filter(|c| c.state == super::rules::State::Defect)
                .map(|c| c.item.clone())
                .collect(),
        },
        Err(why) => without_verdict(id, why),
    };
    // The register names the object by its one code; the localizer's shape match comes next.
    row.model = index.as_ref().and_then(|i| {
        i.single_key()
            .and_then(|key| register?.lookup(&key)?.model.clone())
            .or_else(|| i.matched_model.as_ref().map(|m| m.name.clone()))
    });
    // Never inspected: why each view went untaken, as the viewpoints found it.
    if !inspected {
        row.unmet.extend(
            found
                .into_iter()
                .flat_map(|f| f.gaps.iter().map(super::index::Gap::line)),
        );
    } else if row.unreviewed {
        // Inspected, not reviewed: whoever checks it sees which views the patrol could not take.
        row.unmet.extend(
            index
                .as_ref()
                .map(super::index::ImageIndex::unseen)
                .unwrap_or_default(),
        );
    }
    row.pose = index.as_ref().and_then(|i| i.pose).or_else(|| found?.pose);
    row.size = index.as_ref().and_then(|i| i.size).or_else(|| found?.size);
    row.overview = overview;
    row
}

impl Site {
    /// One object's row, as [`Site::gather`] builds it: a verdict that no longer stands reads
    /// `NEEDS_REVIEW` ("being re-reviewed"), never its old verdict.
    #[must_use]
    pub fn row(run: &Path, config: &ReviewConfig, id: &str) -> SiteObject {
        let register = config
            .register
            .as_deref()
            .and_then(|p| super::register::Register::load(p).ok());
        let found = config.found(run).into_iter().find(|o| o.id == id);
        site_row(
            run,
            config,
            register.as_ref(),
            found.as_ref(),
            id.to_owned(),
        )
    }

    /// Gathers the verdicts under `<run>/review/`, with each object's pose from its image index.
    /// Every object with an image index or a review folder has a row: one without a readable
    /// verdict (not reviewed yet, under review, or its review failed) is `NEEDS_REVIEW`, saying
    /// so, so the list never looks complete when it is not.
    #[must_use]
    pub fn gather(run: &Path, config: &ReviewConfig) -> Self {
        let mut ids: std::collections::BTreeSet<String> = config.objects(run).into_iter().collect();
        // Found but never inspected: a row too, so the protocol does not leave it out.
        let found: std::collections::BTreeMap<String, super::FoundObject> = config
            .found(run)
            .into_iter()
            .map(|o| (o.id.clone(), o))
            .collect();
        ids.extend(found.keys().cloned());
        // Read again each time: the operator may add a model while the review runs.
        let register = config
            .register
            .as_deref()
            .and_then(|p| super::register::Register::load(p).ok());
        // An object's folder has calls/ from its first review; protocol-* and site.json do not.
        ids.extend(
            std::fs::read_dir(run.join("review"))
                .into_iter()
                .flatten()
                .flatten()
                .filter(|e| e.path().join("calls").is_dir())
                .filter_map(|e| e.file_name().to_str().map(str::to_owned))
                .filter(|id| super::safe_id(id)),
        );
        let mut objects: Vec<SiteObject> = ids
            .into_iter()
            .map(|id| site_row(run, config, register.as_ref(), found.get(&id), id))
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
    /// `keep_calls` (a replay reads them). A replay keeps the operator's decisions. A fresh review
    /// keeps the defects the operator found, which stand until they retract them, and adds the
    /// rest to `decisions-previous.json`, as those answered the last review's doubts.
    ///
    /// # Errors
    ///
    /// When a file cannot be removed or written, or `decisions.json` cannot be read.
    pub fn restart(&self, keep_calls: bool) -> Result<(), ReviewError> {
        if !keep_calls && self.dir.join("decisions.json").is_file() {
            let all = self.decisions()?;
            let kept: Vec<Decision> = super::rules::standing(&all)
                .into_values()
                .filter(|d| d.decision == DecisionKind::Defect)
                .cloned()
                .collect();
            let mut aside = read_decisions(&self.dir.join("decisions-previous.json"))?;
            aside.extend(all.into_iter().filter(|d| !kept.contains(d)));
            self.json("decisions-previous.json", &aside)?;
            self.json("decisions.json", &kept)?;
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
    ///
    /// # Errors
    ///
    /// When the file exists but cannot be read or parsed: reading it as no decisions would drop
    /// an operator's defect.
    pub fn decisions(&self) -> Result<Vec<Decision>, ReviewError> {
        read_decisions(&self.dir.join("decisions.json"))
    }

    /// Appends an operator decision to `decisions.json`.
    ///
    /// # Errors
    ///
    /// When the file cannot be read or written.
    pub fn decide(&self, decision: Decision) -> Result<(), ReviewError> {
        let mut all = self.decisions()?;
        all.push(decision);
        self.json("decisions.json", &all)
    }
}

/// A decisions file's contents; none when there is no file.
fn read_decisions(path: &Path) -> Result<Vec<Decision>, ReviewError> {
    match std::fs::read_to_string(path) {
        Ok(text) => serde_json::from_str(&text).map_err(|e| ReviewError::Parse {
            path: path.display().to_string(),
            message: e.to_string(),
        }),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Vec::new()),
        Err(e) => Err(io(path, e)),
    }
}

#[cfg(test)]
pub(crate) mod tests {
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
        assert!(dir.decisions().unwrap().is_empty());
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
            dir.decisions().unwrap().len(),
            2,
            "a replay keeps the operator's decisions"
        );
        dir.restart(false).unwrap();
        assert!(
            dir.decisions().unwrap().is_empty(),
            "a fresh review sets the oks aside"
        );
        assert!(dir.path().join("decisions-previous.json").exists());
        assert_eq!(sha256(b"abc").len(), 64);

        // A defect the operator found stands over a fresh review until they retract it.
        let decision = |key: &str, decision| Decision {
            key: key.to_owned(),
            decision,
            by: "Ana".to_owned(),
            at: "now".to_owned(),
            note: String::new(),
        };
        dir.decide(decision("feet", DecisionKind::Defect)).unwrap();
        dir.decide(decision("rungs", DecisionKind::Defect)).unwrap();
        dir.decide(decision("rungs", DecisionKind::Retract))
            .unwrap();
        dir.restart(false).unwrap();
        assert_eq!(
            dir.decisions().unwrap(),
            [decision("feet", DecisionKind::Defect)]
        );
        let aside = read_decisions(&dir.path().join("decisions-previous.json")).unwrap();
        assert_eq!(aside.len(), 4, "the set-aside decisions accumulate");

        // An unreadable file is an error, never no decisions.
        std::fs::write(dir.path().join("decisions.json"), b"[{").unwrap();
        assert!(dir.decisions().is_err());
        assert!(dir.decide(decision("feet", DecisionKind::Ok)).is_err());
        assert!(dir.restart(false).is_err());
        std::fs::remove_dir_all(run).unwrap();
    }

    #[test]
    fn every_object_with_an_index_or_a_review_folder_has_a_row() {
        let run = std::env::temp_dir().join(format!("review-site-{}", std::process::id()));
        std::fs::create_dir_all(run.join("evidence/L1")).unwrap();
        std::fs::write(run.join("evidence/L1/index.json"), b"{}").unwrap();
        // A review that never wrote its verdict, and the protocol's folder beside it.
        ObjectDir::create(&run, "L2").unwrap();
        std::fs::create_dir_all(run.join("review/protocol-en")).unwrap();
        let config: ReviewConfig =
            toml::from_str("runs = \"/r\"\nchecklist = \"c\"\nrules = \"r\"\nprompts = \"p\"")
                .unwrap();
        let site = Site::gather(&run, &config);
        let rows: Vec<(&str, Verdict)> = site
            .objects
            .iter()
            .map(|o| (o.object.as_str(), o.final_verdict))
            .collect();
        assert_eq!(
            rows,
            [("L1", Verdict::NeedsReview), ("L2", Verdict::NeedsReview)]
        );
        assert!(
            site.objects
                .iter()
                .all(|o| o.unmet[0].starts_with("not reviewed"))
        );
        std::fs::remove_dir_all(run).unwrap();
    }

    #[test]
    fn an_object_found_but_never_inspected_has_a_row_saying_so() {
        let run = std::env::temp_dir().join(format!("review-found-{}", std::process::id()));
        std::fs::create_dir_all(run.join("evidence/L1")).unwrap();
        std::fs::write(run.join("evidence/L1/index.json"), b"{}").unwrap();
        std::fs::write(
            run.join("evidence/found.json"),
            br#"{"objects": [{"id": "L1"}, {"id": "L4", "pose": [1.0, 2.0, 0.9, 0.5],
                "size": [3.0, 0.5, 0.2]}, {"id": "../x"}]}"#,
        )
        .unwrap();
        let config: ReviewConfig = toml::from_str(
            "runs = \"/r\"\nchecklist = \"c\"\nrules = \"r\"\nprompts = \"p\"\n\
             found = \"evidence/found.json\"",
        )
        .unwrap();
        let site = Site::gather(&run, &config);
        let rows: Vec<&str> = site.objects.iter().map(|o| o.object.as_str()).collect();
        assert_eq!(rows, ["L1", "L4"], "an unsafe id is left out");
        let l4 = &site.objects[1];
        assert_eq!(l4.final_verdict, Verdict::NeedsReview);
        assert!(l4.unreviewed && l4.unmet[0].starts_with("not inspected"));
        assert_eq!(l4.pose, Some([1.0, 2.0, 0.9, 0.5]));
        assert!(site.objects[0].unmet[0].starts_with("not reviewed"));
        std::fs::remove_dir_all(run).unwrap();
    }

    #[test]
    fn an_object_inspected_but_not_reviewed_lists_the_views_not_taken() {
        let run = std::env::temp_dir().join(format!("review-unseen-{}", std::process::id()));
        std::fs::create_dir_all(run.join("evidence/L1")).unwrap();
        std::fs::write(
            run.join("evidence/L1/index.json"),
            br#"{"object": "L1", "frames": [], "gaps": [{"side": "left", "reason": "blocked"}]}"#,
        )
        .unwrap();
        let config: ReviewConfig =
            toml::from_str("runs = \"/r\"\nchecklist = \"c\"\nrules = \"r\"\nprompts = \"p\"")
                .unwrap();
        let site = Site::gather(&run, &config);
        let unmet = &site.objects[0].unmet;
        assert!(unmet[0].starts_with("not reviewed"));
        assert_eq!(
            unmet[1..],
            [
                "left: blocked",
                "front: not reached",
                "back: not reached",
                "right: not reached"
            ]
        );
        std::fs::remove_dir_all(run).unwrap();
    }

    pub(crate) fn passing(hashes: Vec<(String, String)>) -> VerdictFile {
        let ok = |item: &str| super::super::rules::Criterion {
            item: item.to_owned(),
            state: super::super::rules::State::Ok,
            confidence: 1.0,
            evidence: Vec::new(),
            models: Vec::new(),
            reason: String::new(),
            decided_by: None,
        };
        VerdictFile {
            object: "L1".to_owned(),
            outcome: Outcome {
                verdict: Verdict::Pass,
                final_verdict: Verdict::Pass,
                decided_by: None,
                agreed_type: None,
                criteria: Vec::new(),
                label_present: ok("label_present"),
                label_in_date: ok("label_in_date"),
                reasons: Vec::new(),
                unmet: Vec::new(),
            },
            calls: 0,
            usd: 0.0,
            seconds: 0.0,
            today: "2026-11-30".to_owned(),
            hashes,
            texts: Vec::new(),
        }
    }

    fn touch(path: &Path, secs: u64) {
        let at = std::time::UNIX_EPOCH + std::time::Duration::from_secs(secs);
        std::fs::File::options()
            .write(true)
            .open(path)
            .unwrap()
            .set_modified(at)
            .unwrap();
    }

    #[test]
    fn a_verdict_older_than_the_evidence_or_the_rules_is_not_shown() {
        let run = tempfile::tempdir().unwrap();
        let run = run.path();
        let (checklist, rules) = (run.join("checklist.toml"), run.join("rules.toml"));
        std::fs::create_dir_all(run.join("prompts")).unwrap();
        std::fs::write(&checklist, b"c").unwrap();
        std::fs::write(&rules, b"r").unwrap();
        std::fs::write(run.join("prompts/system.md"), b"s").unwrap();
        let config: ReviewConfig = toml::from_str(&format!(
            "runs = \"/r\"\nchecklist = \"{}\"\nrules = \"{}\"\nprompts = \"{}\"",
            checklist.display(),
            rules.display(),
            run.join("prompts").display()
        ))
        .unwrap();
        let hashes = |system: &[u8]| {
            vec![
                ("c".to_owned(), sha256(b"c")),
                ("r".to_owned(), sha256(b"r")),
                ("s".to_owned(), sha256(system)),
            ]
        };
        std::fs::create_dir_all(run.join("evidence/L1")).unwrap();
        std::fs::write(
            run.join("evidence/L1/index.json"),
            br#"{"object": "L1", "frames": []}"#,
        )
        .unwrap();
        let verdict = run.join("review/L1/verdict.json");
        std::fs::create_dir_all(verdict.parent().unwrap()).unwrap();
        let row = |file: &VerdictFile| {
            std::fs::write(&verdict, serde_json::to_vec(file).unwrap()).unwrap();
            touch(&verdict, 2_000);
            touch(&run.join("evidence/L1/index.json"), 1_000);
            Site::gather(run, &config).objects.remove(0)
        };
        assert_eq!(row(&passing(hashes(b"s"))).final_verdict, Verdict::Pass);
        // The prompt changed since the verdict was reached.
        let stale = row(&passing(hashes(b"old")));
        assert_eq!(stale.final_verdict, Verdict::NeedsReview);
        assert!(stale.unmet[0].starts_with("being re-reviewed"), "{stale:?}");
        // Frames were added after it.
        row(&passing(hashes(b"s")));
        touch(&run.join("evidence/L1/index.json"), 3_000);
        let stale = Site::gather(run, &config).objects.remove(0);
        assert_eq!(stale.final_verdict, Verdict::NeedsReview);
        assert!(stale.unreviewed && stale.unmet[0].starts_with("being re-reviewed"));
        // The one-object row the window shows agrees with the site's.
        let single = Site::row(run, &config, "L1");
        assert_eq!(single.final_verdict, Verdict::NeedsReview);
        assert!(single.unreviewed && single.unmet[0].starts_with("being re-reviewed"));
    }

    #[test]
    fn the_register_names_a_model_only_for_one_distinct_code() {
        let run = tempfile::tempdir().unwrap();
        let run = run.path();
        std::fs::write(
            run.join("register.toml"),
            "[[entry]]\ncode = \"apriltag:17\"\nid = \"L-17\"\nmodel = \"step_7\"\n",
        )
        .unwrap();
        let config: ReviewConfig = toml::from_str(&format!(
            "runs = \"/r\"\nchecklist = \"c\"\nrules = \"r\"\nprompts = \"p\"\n\
             register = \"{}\"",
            run.join("register.toml").display()
        ))
        .unwrap();
        let code = |id: i64| {
            format!(r#"{{"type": "apriltag", "id": {id}, "readable": true, "frame": "f"}}"#)
        };
        let model = |codes: &[i64]| {
            let codes: Vec<String> = codes.iter().map(|&c| code(c)).collect();
            std::fs::create_dir_all(run.join("evidence/L1")).unwrap();
            std::fs::write(
                run.join("evidence/L1/index.json"),
                format!(
                    r#"{{"object": "L1", "frames": [], "codes": [{}]}}"#,
                    codes.join(",")
                ),
            )
            .unwrap();
            Site::gather(run, &config).objects.remove(0).model
        };
        assert_eq!(model(&[17, 17]).as_deref(), Some("step_7"));
        assert_eq!(model(&[18, 17]), None);
    }
}
