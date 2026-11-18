//! `nervros-cli review`: reviews a run's objects against the profile's checklist, replays a
//! review from its call logs, or re-runs only the rules over stored findings.

use std::path::{Path, PathBuf};

use anyhow::{Context as _, Result, bail};
use nervros_core::llm::Llm;
use nervros_core::profile::Profile;
use nervros_core::review::ask::Prompts;
use nervros_core::review::checklist::Checklist;
use nervros_core::review::index::ImageIndex;
use nervros_core::review::passes::Reviewer;
use nervros_core::review::register::Register;
use nervros_core::review::rules::{self, Inputs, RulesConfig};
use nervros_core::review::store::{ObjectDir, ReviewEvent, StepState, VerdictFile, sha256};
use nervros_core::review::{ReviewConfig, today};

/// `nervros-cli review`'s arguments.
#[derive(Debug, clap::Args)]
pub struct Args {
    /// The run's folder.
    run: PathBuf,
    /// Only this object.
    #[arg(long)]
    object: Option<String>,
    /// Answer every call from the run's call logs, never the network.
    #[arg(long, conflicts_with = "rules_only")]
    replay: bool,
    /// Only re-run the rules over the stored findings.
    #[arg(long)]
    rules_only: bool,
    /// The date the rules apply on, YYYY-MM-DD (default today).
    #[arg(long)]
    today: Option<String>,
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
    let checklist = Checklist::load(&config.checklist)?;
    let rules_text = std::fs::read_to_string(&config.rules)
        .with_context(|| format!("reading {}", config.rules.display()))?;
    let rules: RulesConfig =
        toml::from_str(&rules_text).with_context(|| format!("{}", config.rules.display()))?;
    let prompts = Prompts::load(&config.prompts)?;
    let register = config.register.as_deref().map(Register::load).transpose()?;
    let hashes = [
        &config.checklist,
        &config.rules,
        &config.prompts.join("system.md"),
    ]
    .into_iter()
    .map(|p| {
        let bytes = std::fs::read(p).unwrap_or_default();
        (p.display().to_string(), sha256(&bytes))
    })
    .collect();
    let today = date.unwrap_or_else(today);
    let objects = match object {
        Some(id) => vec![id.to_owned()],
        None => objects(&config, run),
    };
    if objects.is_empty() {
        bail!("{} holds no image index ({})", run.display(), config.index);
    }
    if mode == Mode::RulesOnly {
        for id in &objects {
            let index = ImageIndex::load(&config.index_path(run, id))?;
            let dir = ObjectDir::create(run, id)?;
            let found = dir
                .read_findings()
                .with_context(|| format!("{id} has no findings yet"))?;
            let decisions = dir.decisions();
            let outcome = rules::evaluate(&Inputs {
                checklist: &checklist,
                rules: &rules,
                flags: &index.flags,
                type_hint: &index.type_hint,
                types: &found.types,
                findings: &found.findings,
                codes: &index.codes,
                register: register.as_ref(),
                decisions: &decisions,
                today: &today,
                complete: !found
                    .findings
                    .iter()
                    .any(|f| f.status == rules::Status::NoAnswer),
            });
            let verdict = VerdictFile {
                object: id.clone(),
                outcome,
                calls: 0,
                usd: 0.0,
                seconds: 0.0,
                today: today.clone(),
                hashes: Vec::clone(&hashes),
            };
            dir.verdict(&verdict)?;
            summary(&verdict);
        }
        return Ok(());
    }
    let llm = Llm::new(super::router(profile_path)?);
    let reviewer = Reviewer {
        config: &config,
        checklist: &checklist,
        rules: &rules,
        prompts: &prompts,
        register: register.as_ref(),
        asker: &llm,
        today,
        replay: mode == Mode::Replay,
        hashes,
    };
    for id in &objects {
        let verdict = reviewer.review_object(run, id, &print).await?;
        summary(&verdict);
    }
    Ok(())
}

/// The objects of a run that have an image index, by id.
fn objects(config: &ReviewConfig, run: &Path) -> Vec<String> {
    let Some((before, _)) = config.index.split_once("{object}") else {
        return Vec::new();
    };
    let parent: PathBuf = run.join(before);
    let mut ids: Vec<String> = std::fs::read_dir(&parent)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| e.file_name().to_str().map(str::to_owned))
        .filter(|id| config.index_path(run, id).exists())
        .collect();
    ids.sort_by_key(|id| (id.len(), id.clone()));
    ids
}

/// One line per finished step, as the chat card shows it.
fn print(event: &ReviewEvent) {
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
        for line in lines {
            println!("    {line}");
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
        println!("  fails: {reason}");
    }
    for unmet in &o.unmet {
        println!("  unmet: {}", unmet.sentence);
    }
}
