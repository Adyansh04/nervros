//! `nervros-cli review`: reviews a run's objects against the profile's checklist, replays a
//! review from its call logs, or re-runs only the rules over stored findings.

use std::path::{Path, PathBuf};

use anyhow::{Context as _, Result, bail};
use nervros_core::llm::Llm;
use nervros_core::profile::Profile;
use nervros_core::review::passes::{Decider, GeminiDecider};
use nervros_core::review::store::{ReviewEvent, StepState, VerdictFile};
use nervros_core::review::{ReviewConfig, ReviewFiles, is_iso_date, protocol, safe_id, today};

/// `nervros-cli review`'s arguments.
#[derive(Debug, clap::Args)]
#[expect(
    clippy::struct_excessive_bools,
    reason = "clap flags, each choosing a mode"
)]
pub struct Args {
    /// The run's folder.
    run: PathBuf,
    /// Only this object.
    #[arg(long)]
    object: Option<String>,
    /// Answer every call from the run's call logs, never the network, in a copy of the run's
    /// review folders under `<run>/replays/<time>/`: the run's own verdicts stay as they are.
    #[arg(long, conflicts_with = "rules_only")]
    replay: bool,
    /// Only re-run the rules over the stored findings.
    #[arg(long)]
    rules_only: bool,
    /// The date the rules apply on, YYYY-MM-DD (default today).
    #[arg(long, value_parser = iso_date)]
    today: Option<String>,
    /// Write the run's protocol (HTML, a sheet per object) instead of reviewing.
    #[arg(long, conflicts_with_all = ["replay", "rules_only", "verify"])]
    export: bool,
    /// The protocol's language: de or en.
    #[arg(long, default_value = "en", value_parser = ["de", "en"])]
    lang: String,
    /// Check the run's evidence against the list the last export sealed.
    #[arg(long, conflicts_with_all = ["replay", "rules_only"])]
    verify: bool,
}

/// `--today`'s value: a calendar date written YYYY-MM-DD, the form the rules compare.
fn iso_date(text: &str) -> Result<String, String> {
    if is_iso_date(text) {
        Ok(text.to_owned())
    } else {
        Err(format!("{text} is not a YYYY-MM-DD date"))
    }
}

/// What to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// Ask the models.
    Live,
    /// Answer every call from the run's call logs; never the network.
    Replay,
    /// Only re-run the rules over the stored findings.
    RulesOnly,
}

/// Reviews one object (or every object with an image index) of a run.
///
/// # Errors
///
/// A profile without `[review]`, an unreadable review file, or a run with no image index.
pub async fn review(profile_path: &Path, args: Args) -> Result<()> {
    let mode = if args.rules_only {
        Mode::RulesOnly
    } else if args.replay {
        Mode::Replay
    } else {
        Mode::Live
    };
    let run = args.run.as_path();
    let (object, date) = (args.object.as_deref(), args.today);
    let profile = Profile::load(profile_path).context("loading the profile")?;
    let dir = profile_path.parent().unwrap_or(Path::new("."));
    let config: ReviewConfig = profile
        .review
        .clone()
        .context("the profile has no [review]")?
        .resolved(dir);
    let files = ReviewFiles::load(&config)?;
    if args.verify {
        let changed = protocol::verify(run, &config)?;
        if changed.is_empty() {
            println!("the evidence is as the protocol sealed it");
            return Ok(());
        }
        for f in &changed {
            println!("changed: {f}");
        }
        bail!("{} file(s) differ from the sealed list", changed.len());
    }
    if args.export {
        let lang = protocol::Lang::parse(&args.lang).context("--lang is de or en")?;
        let page = protocol::export(run, &config, &files, lang)?;
        println!("{}", page.display());
        return Ok(());
    }
    let objects = match object {
        // An id names a folder that a review clears: nothing outside the run.
        Some(id) if !safe_id(id) => bail!("`{id}` is not an object id"),
        Some(id) => vec![id.to_owned()],
        None => config.objects(run),
    };
    if objects.is_empty() {
        bail!("{} holds no image index ({})", run.display(), config.index);
    }
    // The rules again, or a replay, apply on the date the review ran unless --today says.
    let day = |id: &str| -> String {
        date.clone()
            .or_else(|| {
                (mode != Mode::Live)
                    .then(|| stored_today(run, id))
                    .flatten()
            })
            .unwrap_or_else(today)
    };
    // A replay leaves the run's own verdicts alone: it works in a copy of their call logs.
    let replay_run;
    let run = if mode == Mode::Replay {
        replay_run = replay_folder(run, &config, &objects)?;
        println!("replaying into {}", replay_run.display());
        replay_run.as_path()
    } else {
        run
    };
    let mut failed = Vec::new();
    let llm = Llm::new(super::router(profile_path)?);
    let decider = config.decider.clone().map(|model| GeminiDecider {
        llm: &llm,
        model,
        resolution: config.decider_resolution.clone(),
    });
    for id in &objects {
        let result = if mode == Mode::RulesOnly {
            files
                .reevaluate(&config, run, id, Some(&day(id)))
                .map_err(anyhow::Error::from)
        } else {
            let mut reviewer = files.reviewer(&config, &llm, day(id), mode == Mode::Replay);
            reviewer.decider = decider.as_ref().map(|d| d as &dyn Decider);
            reviewer
                .review_object(run, id, &print)
                .await
                .map_err(anyhow::Error::from)
        };
        // One object's failure must not leave the rest unreviewed.
        match result {
            Ok(verdict) => summary(&verdict),
            Err(e) => {
                eprintln!("{id}: {}", crate::printable(&format!("{e:#}"), " "));
                failed.push(id.as_str());
            }
        }
    }
    if !failed.is_empty() {
        bail!(
            "{} of {} objects failed: {}",
            failed.len(),
            objects.len(),
            failed.join(", ")
        );
    }
    Ok(())
}

/// A folder for replaying `objects` of `run` beside it, `<run>/replays/<time>/`: the evidence
/// linked, each object's review folder (its call logs and decisions) copied.
fn replay_folder(run: &Path, config: &ReviewConfig, objects: &[String]) -> Result<PathBuf> {
    let stamp = nervros_core::unix_secs(std::time::SystemTime::now());
    let to = run.join("replays").join(stamp.to_string());
    std::fs::create_dir_all(&to).with_context(|| format!("creating {}", to.display()))?;
    let run_abs =
        std::fs::canonicalize(run).with_context(|| format!("reading {}", run.display()))?;
    if let Some((evidence, _)) = config.index.split_once("{object}") {
        let evidence = evidence.trim_end_matches('/');
        if !evidence.is_empty() {
            std::os::unix::fs::symlink(run_abs.join(evidence), to.join(evidence))
                .with_context(|| format!("linking {evidence} into {}", to.display()))?;
        }
    }
    for id in objects {
        let from = run.join("review").join(id);
        if from.is_dir() {
            copy_dir(&from, &to.join("review").join(id))?;
        }
    }
    Ok(to)
}

/// Copies a folder and everything in it.
fn copy_dir(from: &Path, to: &Path) -> Result<()> {
    std::fs::create_dir_all(to).with_context(|| format!("creating {}", to.display()))?;
    for entry in std::fs::read_dir(from).with_context(|| format!("reading {}", from.display()))? {
        let entry = entry?;
        let target = to.join(entry.file_name());
        if entry.file_type()?.is_dir() {
            copy_dir(&entry.path(), &target)?;
        } else {
            std::fs::copy(entry.path(), &target)
                .with_context(|| format!("copying {}", entry.path().display()))?;
        }
    }
    Ok(())
}

/// The date `id`'s stored verdict was reached on, if it has one.
fn stored_today(run: &Path, id: &str) -> Option<String> {
    let text = std::fs::read_to_string(run.join("review").join(id).join("verdict.json")).ok()?;
    serde_json::from_str::<VerdictFile>(&text)
        .ok()
        .map(|v| v.today)
}

/// One line per finished step, as the chat card shows it.
pub(crate) fn print(event: &ReviewEvent) {
    if let ReviewEvent::Step {
        object,
        n,
        pass,
        band,
        set,
        model,
        state,
        lines,
        ..
    } = event
        && *state != StepState::Running
    {
        let band = band.as_deref().unwrap_or("all");
        let model = model.as_deref().unwrap_or("none");
        println!("{object} #{n} {pass:?} {band} {set:?} [{model}] {state:?}");
        // A model's words, made safe to print as the chat's are.
        for line in lines {
            println!("    {}", crate::printable(line, "\n      "));
        }
    }
}

fn summary(verdict: &VerdictFile) {
    let o = &verdict.outcome;
    println!(
        "{}: {:?} (final {:?}), {} calls, ${:.4}, {:.0} s",
        verdict.object, o.verdict, o.final_verdict, verdict.calls, verdict.usd, verdict.seconds
    );
    for reason in &o.reasons {
        println!("  fails: {}", crate::printable(reason, " "));
    }
    for unmet in &o.unmet {
        println!("  unmet: {}", crate::printable(&unmet.sentence, " "));
    }
}
