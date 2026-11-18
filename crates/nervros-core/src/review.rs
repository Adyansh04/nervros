//! The review: checks an object's stored images against a checklist with vision models and turns
//! the answers into a verdict by fixed, tested rules. Nothing here names a kind of object: the
//! checklist, the rules, the prompts, the register and where the image index lies come from files
//! the profile's `[review]` names, so a robot that inspects ladders and one that inspects fire
//! extinguishers share this code.

pub mod ask;
pub mod checklist;
pub mod index;
pub mod passes;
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
    /// A cloud shown in the 3D view until an object has its own; optional.
    #[serde(default)]
    pub sample_model: Option<PathBuf>,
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

fn default_index() -> String {
    "evidence/{object}/index.json".to_owned()
}

impl ReviewConfig {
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
            &mut self.sample_model,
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
