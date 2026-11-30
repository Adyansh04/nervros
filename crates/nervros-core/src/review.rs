//! The review: checks an object's stored images against a checklist with vision models and turns
//! the answers into a verdict by fixed, tested rules. Nothing here names a kind of object: the
//! checklist, the rules, the prompts, the register and where the image index lies come from files
//! the profile's `[review]` names, so a robot that inspects ladders and one that inspects fire
//! extinguishers share this code.

pub mod ask;
pub mod checklist;
pub mod form;
pub mod index;
pub mod live;
pub mod locate;
pub mod models;
pub mod parts;
pub mod passes;
pub mod photos;
pub mod protocol;
pub mod register;
pub mod rules;
pub mod select;
pub mod store;

use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use serde::Deserialize;

/// `[review]` in the profile. Paths are relative to the profile's folder.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReviewConfig {
    /// The word the window and the prompts use for a reviewed object ("ladder").
    #[serde(default = "default_noun")]
    pub noun: String,
    /// Where runs are stored; the newest is the live one.
    pub runs: PathBuf,
    /// The image index of an object, relative to a run, `{object}` standing for its id.
    #[serde(default = "default_index")]
    pub index: String,
    /// The objects found in a run, relative to it, as the robot's recorder writes them
    /// ([`FoundObject`]s under `objects`): one without an image index gets a `NEEDS_REVIEW` row,
    /// not inspected, so an object the patrol never reached is not missing from the protocol;
    /// optional.
    #[serde(default)]
    pub found: Option<String>,
    /// The checklist (TOML, [`checklist::Checklist`]).
    pub checklist: PathBuf,
    /// The verdict rules (TOML, [`rules::RulesConfig`]).
    pub rules: PathBuf,
    /// The folder holding `system.md` and `task.md`.
    pub prompts: PathBuf,
    /// The register of known objects by their label code, for dates; optional.
    #[serde(default)]
    pub register: Option<PathBuf>,
    /// The exported protocol's texts; optional.
    #[serde(default)]
    pub protocol: Option<PathBuf>,
    /// The printed form the protocol and the object pages fill (TOML, [`form::Form`]); optional:
    /// without it a sheet lists the checklist's own items.
    #[serde(default)]
    pub form: Option<PathBuf>,
    /// A folder of object models, one `<name>.json` manifest each ([`models::ModelEntry`]): the
    /// 3D view shows every found object as its closest model, its defective parts tinted;
    /// optional.
    #[serde(default)]
    pub models: Option<PathBuf>,
    /// Ask each checklist item once more on crops of its own parts: the object's closest model
    /// placed at the fitted pose and projected into the frames (`models` with part boxes).
    #[serde(default)]
    pub part_crops: bool,
    /// The topic listing the objects found, for the found count and the pins' poses before a
    /// review exists; optional.
    #[serde(default)]
    pub objects: Option<ObjectsTopic>,
    /// Where the verdict pins are published (`visualization_msgs/msg/MarkerArray`, latched).
    #[serde(default)]
    pub markers: Option<String>,
    /// Where each verdict is published as JSON (`std_msgs/msg/String`, latched).
    #[serde(default)]
    pub verdicts: Option<String>,
    /// The operator's name on decisions, asked once in the window when unset.
    #[serde(default)]
    pub operator: Option<String>,
    /// A decision model (an id in the models file, on Gemini's Decisions API) that answers each
    /// item as a probability beside the screening; none leaves it out.
    #[serde(default)]
    pub decider: Option<String>,
    /// The detail it sees the photos at: `low`, `medium`, `high` or `ultra_high`.
    #[serde(default = "default_resolution")]
    pub decider_resolution: String,
    /// A command run once an object's verdict is written, `{run}` and `{object}` in its words
    /// standing for the run folder and the object's id: a label reader writing the object's
    /// `label.json` for the form, say. Its output goes to the object's `after.log`; it informs
    /// the protocol only, so a failure changes no verdict. Not run on a replay; none by default.
    #[serde(default)]
    pub after_review: Vec<String>,
    /// Starts an object's review by itself when its inspection ends; none leaves reviewing to the
    /// agent's `review_object` and the plan's `ReviewObject` step.
    #[serde(default)]
    pub auto: Option<AutoReview>,
    /// How far off a library model may be and still give its facts to an object's form
    /// ([`models::pick_scored`]'s error): further off, the form says only what was read.
    #[serde(default = "default_match_max_error")]
    pub match_max_error: f64,
    /// How close to the best model another of the agreed type counts as a candidate too; a fact
    /// reaches the form only when every candidate gives it alike ([`models::match_facts`]).
    #[serde(default = "default_match_margin")]
    pub match_margin: f64,
}

/// When a review starts by itself: a mission step ending.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AutoReview {
    /// The skill whose steps are inspections (`InspectLadder`).
    pub skill: String,
    /// Its argument naming the object inspected (`ladder`).
    pub arg: String,
}

fn default_match_max_error() -> f64 {
    0.3
}

fn default_match_margin() -> f64 {
    0.05
}

/// An object of a run's found list.
#[derive(Debug, Clone, Deserialize)]
pub struct FoundObject {
    /// Its id ("L3").
    pub id: String,
    /// Its box's centre in the map, m, and heading, rad: x, y, z, yaw.
    #[serde(default)]
    pub pose: Option<[f64; 4]>,
    /// Its box's length, width and height, m.
    #[serde(default)]
    pub size: Option<[f64; 3]>,
    /// The views no station served, and why.
    #[serde(default)]
    pub gaps: Vec<index::Gap>,
}

/// A topic whose messages hold a list of objects, each with an id field.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ObjectsTopic {
    /// The topic.
    pub topic: String,
    /// Its interface type.
    #[serde(rename = "type")]
    pub msg_type: String,
    /// The field holding the list.
    pub list: String,
    /// The field of each element holding its id.
    pub id: String,
}

fn default_noun() -> String {
    "object".to_owned()
}

fn default_resolution() -> String {
    "high".to_owned()
}

fn default_index() -> String {
    "evidence/{object}/index.json".to_owned()
}

impl ReviewConfig {
    /// The files whose hashes a verdict records: the checklist, the rules and the system prompt.
    pub(crate) fn hashed_files(&self) -> [PathBuf; 3] {
        [
            self.checklist.clone(),
            self.rules.clone(),
            self.prompts.join("system.md"),
        ]
    }

    /// The same config with every path made absolute against `dir`, the profile's folder.
    #[must_use]
    pub fn resolved(mut self, dir: &Path) -> Self {
        let at = |p: &mut PathBuf| {
            if p.is_relative() {
                *p = dir.join(&*p);
            }
        };
        at(&mut self.runs);
        at(&mut self.checklist);
        at(&mut self.rules);
        at(&mut self.prompts);
        for p in [
            &mut self.register,
            &mut self.protocol,
            &mut self.form,
            &mut self.models,
        ]
        .into_iter()
        .flatten()
        {
            at(p);
        }
        self
    }

    /// The image index of `object` in `run`.
    #[must_use]
    pub fn index_path(&self, run: &Path, object: &str) -> PathBuf {
        run.join(self.index.replace("{object}", object))
    }

    /// The objects `run`'s found list names; none without one, or when it cannot be read.
    #[must_use]
    pub fn found(&self, run: &Path) -> Vec<FoundObject> {
        #[derive(Deserialize)]
        struct FoundList {
            objects: Vec<FoundObject>,
        }
        self.found
            .as_ref()
            .and_then(|f| std::fs::read_to_string(run.join(f)).ok())
            .and_then(|t| serde_json::from_str::<FoundList>(&t).ok())
            .map(|l| l.objects)
            .unwrap_or_default()
            .into_iter()
            .filter(|o| safe_id(&o.id))
            .collect()
    }

    /// The objects of `run` that have an image index, by id (`L2` before `L10`).
    #[must_use]
    pub fn objects(&self, run: &Path) -> Vec<String> {
        let Some((before, _)) = self.index.split_once("{object}") else {
            return Vec::new();
        };
        let mut ids: Vec<String> = std::fs::read_dir(run.join(before))
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|e| e.file_name().to_str().map(str::to_owned))
            .filter(|id| safe_id(id) && self.index_path(run, id).exists())
            .collect();
        ids.sort_by_key(|id| (id.len(), id.clone()));
        ids
    }
}

/// A review file that cannot be used.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ReviewError {
    /// A file could not be read.
    #[error("cannot read {path}: {source}")]
    Read {
        /// The file.
        path: String,
        /// The underlying error.
        source: std::io::Error,
    },
    /// A file does not match its format.
    #[error("{path}: {message}")]
    Parse {
        /// The file.
        path: String,
        /// What is wrong, as the parser said.
        message: String,
    },
    /// A file parses but breaks a rule of its format.
    #[error("{path}: {message}")]
    Invalid {
        /// The file.
        path: String,
        /// The rule broken.
        message: String,
    },
}

/// What a review reads besides the images: the profile's review files, read once.
#[derive(Debug)]
pub struct ReviewFiles {
    /// The checklist.
    pub checklist: checklist::Checklist,
    /// The verdict rules.
    pub rules: rules::RulesConfig,
    /// The prompt files.
    pub prompts: ask::Prompts,
    /// The register, if the profile names one.
    pub register: Option<register::Register>,
    /// The printed form, if the profile names one.
    pub form: Option<form::Form>,
    /// The checklist's, the rules' and the system prompt's hashes, for each verdict file.
    pub hashes: Vec<(String, String)>,
}

impl ReviewFiles {
    /// Reads the files a resolved `config` names.
    ///
    /// # Errors
    ///
    /// [`ReviewError`] for a file that is missing or does not parse.
    pub fn load(config: &ReviewConfig) -> Result<Self, ReviewError> {
        let hashes = config
            .hashed_files()
            .iter()
            .map(|p| Ok((p.display().to_string(), store::sha256(read(p)?.as_bytes()))))
            .collect::<Result<_, ReviewError>>()?;
        let checklist = checklist::Checklist::load(&config.checklist)?;
        let ids: Vec<&str> = checklist.items.iter().map(|i| i.id.as_str()).collect();
        let form = config
            .form
            .as_deref()
            .map(|p| form::Form::load(p, &ids))
            .transpose()?;
        Ok(Self {
            checklist,
            rules: read_toml(&config.rules)?,
            prompts: ask::Prompts::load(&config.prompts)?,
            register: config
                .register
                .as_deref()
                .map(register::Register::load)
                .transpose()?,
            form,
            hashes,
        })
    }

    /// Applies the rules again to `object`'s stored findings with its decisions as they are now,
    /// on `today` (the current date when none), and rewrites its `verdict.json`, keeping the
    /// review's calls, cost and time.
    ///
    /// # Errors
    ///
    /// When the object has no image index or no findings, or its verdict cannot be written.
    pub fn reevaluate(
        &self,
        config: &ReviewConfig,
        run: &Path,
        object: &str,
        today: Option<&str>,
    ) -> Result<store::VerdictFile, ReviewError> {
        let path = config.index_path(run, object);
        let index = index::ImageIndex::load(&path)?;
        let dir = store::ObjectDir::create(run, object)?;
        let found = dir.read_findings().ok_or_else(|| ReviewError::Invalid {
            path: dir.path().join("findings.json").display().to_string(),
            message: "no findings yet: review the object first".to_owned(),
        })?;
        let old: Option<store::VerdictFile> = read(&dir.path().join("verdict.json"))
            .ok()
            .and_then(|t| serde_json::from_str(&t).ok());
        let today = today.map_or_else(self::today, str::to_owned);
        let decisions = dir.decisions()?;
        let outcome = rules::evaluate(&rules::Inputs {
            checklist: &self.checklist,
            rules: &self.rules,
            flags: &index.flags,
            type_hint: &index.type_hint,
            types: &found.types,
            findings: &found.findings,
            codes: &index.codes,
            model_parts: models::matched_parts(
                config.models.as_deref(),
                index.matched_model.as_ref(),
                self.rules.model_fit_max_error_m,
            )
            .as_ref(),
            register: self.register.as_ref(),
            decisions: &decisions,
            today: &today,
            complete: rules::is_complete(&found.findings),
        });
        let verdict = store::VerdictFile {
            object: object.to_owned(),
            outcome,
            calls: old.as_ref().map_or(0, |v| v.calls),
            usd: old.as_ref().map_or(0.0, |v| v.usd),
            seconds: old.as_ref().map_or(0.0, |v| v.seconds),
            today,
            hashes: provenance(
                &self.hashes,
                old.as_ref().map(|v| v.hashes.as_slice()),
                &config.rules.display().to_string(),
            ),
            texts: old.as_ref().map(|v| v.texts.clone()).unwrap_or_default(),
        };
        dir.verdict(&verdict)?;
        Ok(verdict)
    }

    /// A reviewer over these files, asking `asker` (or only the call logs, with `replay`), the
    /// rules applied on `today`.
    #[must_use]
    pub fn reviewer<'a>(
        &'a self,
        config: &'a ReviewConfig,
        asker: &'a dyn passes::Asker,
        today: String,
        replay: bool,
    ) -> passes::Reviewer<'a> {
        passes::Reviewer {
            config,
            checklist: &self.checklist,
            rules: &self.rules,
            prompts: &self.prompts,
            register: self.register.as_ref(),
            asker,
            today,
            replay,
            hashes: self.hashes.clone(),
            stop: None,
            decider: None,
        }
    }
}

/// The hashes a re-evaluated verdict records: the rules' own are the ones just applied, every
/// other file's those the findings were made under.
fn provenance(
    now: &[(String, String)],
    old: Option<&[(String, String)]>,
    rules_path: &str,
) -> Vec<(String, String)> {
    now.iter()
        .map(|(path, hash)| {
            let made_under = old
                .filter(|_| path != rules_path)
                .and_then(|v| v.iter().find(|(p, _)| p == path));
            made_under.unwrap_or(&(path.clone(), hash.clone())).clone()
        })
        .collect()
}

/// Whether an object's or a run's id is safe as a folder name: letters, digits, `_` and `-`.
#[must_use]
pub fn safe_id(id: &str) -> bool {
    !id.is_empty()
        && id
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
}

/// Reads a file as text.
pub(crate) fn read(path: &Path) -> Result<String, ReviewError> {
    std::fs::read_to_string(path).map_err(|source| ReviewError::Read {
        path: path.display().to_string(),
        source,
    })
}

/// Reads and parses a TOML file.
pub(crate) fn read_toml<T: serde::de::DeserializeOwned>(path: &Path) -> Result<T, ReviewError> {
    toml::from_str(&read(path)?).map_err(|e| ReviewError::Parse {
        path: path.display().to_string(),
        message: e.to_string(),
    })
}

/// Today's date in UTC as `YYYY-MM-DD`, which compares with the register's dates as text.
#[must_use]
pub fn today() -> String {
    let days = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() / 86_400);
    civil_date(i64::try_from(days).unwrap_or(0))
}

/// Whether `text` is a calendar date written `YYYY-MM-DD`, the one form whose text order is its
/// date order, as the rules compare the register's dates with today.
#[must_use]
pub fn is_iso_date(text: &str) -> bool {
    let shape = text.len() == 10
        && text.bytes().enumerate().all(|(k, c)| {
            if k == 4 || k == 7 {
                c == b'-'
            } else {
                c.is_ascii_digit()
            }
        });
    let num = |from: usize, to: usize| text.get(from..to).and_then(|t| t.parse::<u32>().ok());
    let (Some(year), Some(month), Some(day)) = (num(0, 4), num(5, 7), num(8, 10)) else {
        return false;
    };
    let leap = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
    let days = match month {
        2 if leap => 29,
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        1..=12 => 31,
        _ => 0,
    };
    shape && (1..=days).contains(&day)
}

/// The proleptic Gregorian date `days` after 1970-01-01, as `YYYY-MM-DD` (Howard Hinnant's
/// `civil_from_days`).
fn civil_date(days: i64) -> String {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!("{year:04}-{month:02}-{day:02}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_reevaluated_verdict_keeps_the_hashes_the_findings_were_made_under() {
        let pair = |p: &str, h: &str| (p.to_owned(), h.to_owned());
        let now = [pair("rules.toml", "new-r"), pair("checklist.toml", "new-c")];
        let old = [pair("rules.toml", "old-r"), pair("checklist.toml", "old-c")];
        assert_eq!(
            provenance(&now, Some(&old[..]), "rules.toml"),
            [pair("rules.toml", "new-r"), pair("checklist.toml", "old-c")]
        );
        assert_eq!(provenance(&now, None, "rules.toml"), now);
    }

    #[test]
    fn only_real_iso_dates_pass() {
        for good in ["2026-11-21", "2028-02-29", "2000-02-29", "1999-12-31"] {
            assert!(is_iso_date(good), "{good}");
        }
        for bad in [
            "31.12.2025",
            "2026-02-29",
            "1900-02-29",
            "2026-13-01",
            "2026-04-31",
            "2026-1-01",
            "2026-00-10",
            "2026-01-00",
            "+026-01-01",
            "2026_01_01",
            "",
        ] {
            assert!(!is_iso_date(bad), "{bad}");
        }
    }

    #[test]
    fn civil_dates_match_known_days() {
        assert_eq!(civil_date(0), "1970-01-01");
        assert_eq!(civil_date(19_723), "2024-01-01");
        assert_eq!(civil_date(19_782), "2024-02-29");
        assert_eq!(civil_date(-1), "1969-12-31");
    }

    #[test]
    fn config_paths_resolve_against_the_profile_folder() {
        let config: ReviewConfig = toml::from_str(
            r#"
            runs = "/data/runs"
            checklist = "review/checklist.toml"
            rules = "review/rules.toml"
            prompts = "review/prompts"
            register = "review/register.toml"
            "#,
        )
        .unwrap();
        let config = config.resolved(Path::new("/profile"));
        assert_eq!(config.runs, Path::new("/data/runs"));
        assert_eq!(
            config.checklist,
            Path::new("/profile/review/checklist.toml")
        );
        assert_eq!(
            config.register.as_deref(),
            Some(Path::new("/profile/review/register.toml"))
        );
        assert_eq!(config.noun, "object");
        assert_eq!(
            config.index_path(Path::new("/r"), "L3"),
            Path::new("/r/evidence/L3/index.json")
        );
        assert!(toml::from_str::<ReviewConfig>("runs = 1\nunknown = 2").is_err());
    }
}
