//! Evals: a suite of requests put to one or more versions of the agent, each trial judged by what
//! the agent did, and two runs compared.

use std::path::{Path, PathBuf};

use anyhow::{Context as _, Result};
use nervros_core::evalcase::Seen;
use serde::{Deserialize, Serialize};
use serde_json::Value;

pub(crate) mod compare;
mod report;
#[cfg(feature = "ros")]
pub(crate) mod run;
#[cfg(feature = "ros")]
pub(crate) mod worth;

/// One version of the agent under test.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
struct Arm {
    /// The model the routine role runs on alone, by its `models.toml` id; none for the profile's
    /// chain.
    model: Option<String>,
    /// The parts it does without, as [`nervros_core::app::StartOptions::without`] names them.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    without: Vec<String>,
}

impl Arm {
    /// Its name in reports: "qwen3.5-9b-local without critic, nav_*".
    fn label(&self) -> String {
        let model = self.model.as_deref().unwrap_or("chain");
        if self.without.is_empty() {
            model.to_owned()
        } else {
            format!("{model} without {}", self.without.join(", "))
        }
    }
}

/// One case run once on one arm, and how it went.
#[derive(Debug, Clone, Serialize, Deserialize)]
struct Trial {
    case: String,
    /// The suite it is of, by its file's name; its run's provenance keeps it.
    #[serde(skip)]
    suite: String,
    /// What the case asks, shared by cases that ask the same; its id when it stands alone.
    #[serde(default)]
    family: String,
    #[serde(flatten)]
    arm: Arm,
    attempt: usize,
    passed: bool,
    problems: Vec<String>,
    /// What does not fail the trial but is worth a look.
    notes: Vec<String>,
    seen: Seen,
}

/// Where a run came from, so two runs can be told apart.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
struct Provenance {
    started: String,
    nervros: String,
    profile: String,
    suite: String,
    suite_sha256: String,
    /// The scripted robot's files, when the suite ran against one rather than the live graph.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    robot: Vec<PathBuf>,
    repeat: usize,
    /// How many trials the cases that differ or waver ran for, when more than the others.
    #[serde(skip_serializing_if = "Option::is_none")]
    settle: Option<usize>,
    /// The routine role's models as run, each with its provider's settings and server.
    models: Vec<Value>,
}

/// What a run keeps in its folder.
#[derive(Debug, Serialize, Deserialize)]
struct Results {
    provenance: Provenance,
    trials: Vec<Trial>,
}

const RESULTS_FILE: &str = "results.json";

impl Results {
    /// Reads a run's `results.json`.
    fn read(file: &Path) -> Result<Self> {
        let text =
            std::fs::read_to_string(file).with_context(|| format!("reading {}", file.display()))?;
        let mut results: Self =
            serde_json::from_str(&text).with_context(|| format!("parsing {}", file.display()))?;
        let suite = suite_name(Path::new(&results.provenance.suite));
        for trial in &mut results.trials {
            trial.suite.clone_from(&suite);
            if trial.family.is_empty() {
                trial.family.clone_from(&trial.case);
            }
        }
        Ok(results)
    }

    /// Writes `results.json` and `report.md` into `out`, whole or not at all: a run cut short
    /// keeps the results it had.
    fn save(&self, out: &Path) -> Result<()> {
        let results = serde_json::to_string_pretty(self)?;
        nervros_core::write_atomic(&out.join(RESULTS_FILE), results.as_bytes())?;
        nervros_core::write_atomic(&out.join("report.md"), report::text(self).as_bytes())?;
        Ok(())
    }

    /// The arms, in the order they first ran.
    fn arms(&self) -> Vec<&Arm> {
        in_order(self.trials.iter().map(|t| &t.arm))
    }
}

/// A suite file's name without its folder and ending.
fn suite_name(file: &Path) -> String {
    file.file_stem()
        .unwrap_or_default()
        .to_string_lossy()
        .into_owned()
}

/// The items in the order they first appear.
fn in_order<T: PartialEq>(items: impl Iterator<Item = T>) -> Vec<T> {
    items.fold(Vec::new(), |mut seen, item| {
        if !seen.contains(&item) {
            seen.push(item);
        }
        seen
    })
}

fn real(n: impl TryInto<u32>) -> f64 {
    f64::from(n.try_into().unwrap_or(u32::MAX))
}

/// What some trials come to, each case counting once however often it ran: a case repeated because
/// it wavers would otherwise weigh more than the rest.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Tally {
    cases: usize,
    trials: usize,
    /// The mean pass rate.
    rate: f64,
    /// Means over one run of the suite's cases.
    seconds: f64,
    calls: f64,
    model_s: f64,
    /// Prompt tokens sent fresh, read from the provider's cache and written to it, over every
    /// model the agent called.
    fresh: f64,
    cached: f64,
    written: f64,
    output: f64,
    usd: f64,
}

impl Tally {
    fn of(trials: &[&Trial]) -> Self {
        let cases = in_order(trials.iter().map(|t| (t.suite.as_str(), t.case.as_str())));
        let mean = |value: &dyn Fn(&Trial) -> f64| {
            let of_case = |id: &(&str, &str)| {
                let values: Vec<f64> = trials
                    .iter()
                    .filter(|t| (t.suite.as_str(), t.case.as_str()) == *id)
                    .map(|t| value(t))
                    .collect();
                values.iter().sum::<f64>() / real(values.len().max(1))
            };
            cases.iter().map(of_case).sum::<f64>() / real(cases.len().max(1))
        };
        let tokens = |of: &dyn Fn(nervros_core::providers::budget::Tokens) -> u64| {
            mean(&|t| real(of(t.seen.used().tokens)))
        };
        Self {
            cases: cases.len(),
            trials: trials.len(),
            rate: mean(&|t| f64::from(u8::from(t.passed))),
            seconds: mean(&|t| t.seen.seconds),
            calls: mean(&|t| real(t.seen.calls)),
            model_s: mean(&|t| real(t.seen.model_ms) / 1000.0),
            fresh: tokens(&|t| t.fresh()),
            cached: tokens(&|t| t.cached),
            written: tokens(&|t| t.cache_write),
            output: tokens(&|t| t.output),
            usd: mean(&|t| t.seen.used().usd),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A trial of `case` on `model`, for the tests of the modules below.
    pub(super) fn trial(case: &str, model: &str, attempt: usize, passed: bool) -> Trial {
        Trial {
            case: case.into(),
            suite: "suite".into(),
            family: case.into(),
            arm: Arm {
                model: Some(model.into()),
                without: vec![],
            },
            attempt,
            passed,
            problems: if passed {
                vec![]
            } else {
                vec!["timed out".into()]
            },
            notes: vec![],
            seen: Seen {
                calls: 2,
                seconds: 3.0,
                ..Seen::default()
            },
        }
    }

    #[test]
    fn a_case_run_more_often_weighs_no_more() {
        let trials = [
            trial("sure", "m", 1, true),
            trial("wavers", "m", 1, true),
            trial("wavers", "m", 2, false),
            trial("wavers", "m", 3, false),
            trial("wavers", "m", 4, false),
        ];
        let tally = Tally::of(&trials.iter().collect::<Vec<_>>());
        assert_eq!((tally.cases, tally.trials), (2, 5));
        assert!((tally.rate - 0.625).abs() < 1e-12, "{tally:?}");
        assert!((tally.calls - 2.0).abs() < 1e-12);
    }

    #[test]
    fn a_run_of_before_arms_and_usage_still_reads() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join(RESULTS_FILE);
        std::fs::write(
            &file,
            r#"{"provenance": {"suite": "eval/apartment.toml", "repeat": 1},
                "trials": [{"case": "look", "model": null, "attempt": 1, "passed": true,
                  "problems": [], "notes": [], "seen": {"calls": 2, "input_tokens": 9}}]}"#,
        )
        .unwrap();
        let results = Results::read(&file).unwrap();
        let t = &results.trials[0];
        assert_eq!((t.suite.as_str(), t.family.as_str()), ("apartment", "look"));
        assert_eq!(t.arm.label(), "chain");
        assert_eq!(results.arms().len(), 1);
    }
}
