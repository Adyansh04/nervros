//! `nervros-cli worth`: whether something the robot keeps (a skill it was taught, a program, a note)
//! earns its place. A suite's cases run with it and without it, all but those that ask for what it
//! was made from, and the robot's memory keeps what they showed: the window says it beside the
//! thing, whose removal stays the operator's.

use std::path::Path;
use std::time::Duration;

use anyhow::{Context as _, Result};
use nervros_core::evalcase::{Case, Suite};
use nervros_core::memory::worth::{Gain, Kind, Side, Worth};
use nervros_core::memory::{Kept, Period, journal::Who};
use nervros_core::mission::catalog::Catalog;
use nervros_core::profile::Profile;
use nervros_core::providers::ModelsConfig;

use super::compare::{MARGIN, Verdict, compare, pairs};
use super::run::{self, Given, Pairing, state_of};
use super::{Tally, Trial, in_order, suite_name};

/// How long the robot may take to say what skills it has.
const CATALOG_WAIT: Duration = Duration::from_secs(10);

/// What `worth` takes: the thing, and all that `eval` takes.
#[derive(clap::Args)]
pub(crate) struct Args {
    #[command(flatten)]
    which: Which,
    #[command(flatten)]
    run: run::Args,
}

/// The thing to try.
#[derive(clap::Args)]
#[group(required = true, multiple = false)]
struct Which {
    /// A skill the agent taught the robot, by its name.
    #[arg(long)]
    skill: Option<String>,
    /// A program kept by this name.
    #[arg(long)]
    program: Option<String>,
    /// A note of the agent's memory, by its number.
    #[arg(long)]
    note: Option<u32>,
}

/// The thing on trial.
struct Thing {
    kind: Kind,
    name: String,
    /// What the operator asked for when it was made; none when nothing says.
    made_for: Option<String>,
    given: Option<Given>,
}

impl Thing {
    /// The part that stands for it in a version's name.
    fn part(&self) -> String {
        format!("{}:{}", self.kind.word(), self.name)
    }

    /// Whether `case` asks for what it was made from.
    fn made_from(&self, case: &Case) -> bool {
        let plain = |text: &str| -> Vec<String> {
            text.split(|c: char| !c.is_alphanumeric())
                .filter(|word| !word.is_empty())
                .map(str::to_lowercase)
                .collect()
        };
        let made_for = self.made_for.as_deref().map(plain);
        made_for.is_some_and(|words| case.say.iter().any(|said| plain(said) == words))
    }
}

/// Tries the thing `args` name, says what it is worth, and keeps that in the robot's memory.
///
/// # Errors
///
/// The robot keeps no such thing, the suite cannot be run, or none of its cases used the thing.
pub(crate) async fn worth(profile_path: &Path, args: Args) -> Result<()> {
    anyhow::ensure!(
        args.run.models.len() < 2,
        "a thing is worth what it is worth to one model: name one"
    );
    let profile = crate::load(profile_path)?;
    let kept = nervros_core::app::open_memory(&profile, &nervros_core::app::state_dir())
        .context("opening the robot's memory")?;
    let text = std::fs::read_to_string(&args.run.suite)
        .with_context(|| format!("reading {}", args.run.suite.display()))?;
    let suite: Suite =
        toml::from_str(&text).with_context(|| format!("parsing {}", args.run.suite.display()))?;
    let mut thing = find(&profile, &kept, &args, &suite).await?;
    let pairing = Pairing {
        part: thing.part(),
        given: thing.given.take(),
        neither: match thing.kind {
            Kind::Skill => vec!["teach_skill".to_owned()],
            Kind::Program | Kind::Note => Vec::new(),
        },
        not: suite
            .cases
            .iter()
            .filter(|case| thing.made_from(case))
            .map(|case| case.id.clone())
            .collect(),
    };
    if !pairing.not.is_empty() {
        eprintln!(
            "left out, as it was made from them: {}",
            pairing.not.join(", ")
        );
    }
    let out = args.run.out_dir();
    let trials = run::run(profile_path, &args.run, Some(&pairing), &out).await?;
    let (without, with): (Vec<&Trial>, Vec<&Trial>) = trials
        .iter()
        .partition(|t| t.arm.without.contains(&pairing.part));
    let used = uses(&thing, &profile, &out, &with);
    anyhow::ensure!(
        used.is_none_or(|n| n > 0),
        "none of these tasks used {}: they say nothing about it. Try it on tasks it is for",
        thing.name
    );
    let worth = Worth {
        kind: thing.kind,
        name: thing.name.clone(),
        at: nervros_core::now_s(),
        model: model(&profile, &args.run)?,
        suite: suite_name(&args.run.suite),
        with: side(&with),
        without: side(&without),
        gain: gain(&without, &with)?,
    };
    kept.trials.keep(&worth).map_err(anyhow::Error::msg)?;
    println!("{}", crate::printable(&told(&worth, used), "\n"));
    Ok(())
}

/// The thing `args` name, as the robot keeps it.
async fn find(profile: &Profile, kept: &Kept, args: &Args, suite: &Suite) -> Result<Thing> {
    // The operator asks, and then the agent keeps what came of it.
    let asked_before = |at_s: f64| -> Result<Option<String>> {
        let before = Period {
            from_s: 0.0,
            to_s: at_s,
        };
        let entries = kept.journal.entries(before)?;
        let mut said = entries.into_iter().rev();
        Ok(said.find(|e| e.who == Who::Operator).map(|e| e.text))
    };
    if let Some(name) = &args.which.skill {
        let missions = profile
            .mission
            .as_ref()
            .context("the robot runs no missions")?;
        let reply = run::robot_for(profile, &args.run.robot, suite)
            .await?
            .call(
                &missions.catalog,
                "nervros_interfaces/srv/GetCatalog",
                serde_json::json!({}),
                CATALOG_WAIT,
            )
            .await
            .context("the robot's skill catalog")?;
        let catalog = Catalog::parse(reply["catalog_json"].as_str().unwrap_or_default())
            .context("the robot's skill catalog")?;
        let skill = catalog
            .skill(name)
            .with_context(|| format!("the robot has no skill {name}"))?;
        return Ok(Thing {
            kind: Kind::Skill,
            name: name.clone(),
            made_for: Some(skill.taught_for.clone()).filter(|t| !t.is_empty()),
            given: None,
        });
    }
    if let Some(name) = &args.which.program {
        let programs = nervros_core::app::open_programs(profile, &nervros_core::app::state_dir());
        let mut program = programs
            .get(name)
            .with_context(|| format!("no program is kept as {name}"))?;
        program.runs = 0;
        return Ok(Thing {
            kind: Kind::Program,
            name: program.name.clone(),
            made_for: asked_before(program.saved_s)?,
            given: Some(Given::Program(program)),
        });
    }
    let id = args
        .which
        .note
        .context("name a skill, a program or a note")?;
    let note = kept.notebook.current().into_iter().find(|n| n.id == id);
    let note = note.with_context(|| format!("no note {id} is kept"))?;
    Ok(Thing {
        kind: Kind::Note,
        name: id.to_string(),
        made_for: asked_before(note.at)?,
        given: Some(Given::Note(note)),
    })
}

/// How many times the tasks `with` the thing used it; none for a note, which every one was told.
fn uses(thing: &Thing, profile: &Profile, out: &Path, with: &[&Trial]) -> Option<usize> {
    match thing.kind {
        Kind::Skill => Some(
            with.iter()
                .filter(|t| t.seen.skills.iter().any(|s| step_of(s) == thing.name))
                .count(),
        ),
        Kind::Program => {
            let rounds = in_order(with.iter().map(|t| (&t.arm, t.attempt)));
            let runs = rounds.into_iter().filter_map(|(arm, round)| {
                let state = state_of(out, arm, round);
                nervros_core::app::open_programs(profile, &state).get(&thing.name)
            });
            Some(runs.map(|p| usize::try_from(p.runs).unwrap_or(0)).sum())
        }
        Kind::Note => None,
    }
}

/// The skill of a plan's step as a trial keeps it: `PointAt(object=o1)`.
fn step_of(step: &str) -> &str {
    step.split(['(', ' ']).next().unwrap_or_default()
}

/// The model the tasks ran on: the one named, or the profile's chain.
fn model(profile: &Profile, args: &run::Args) -> Result<String> {
    if let Some(one) = args.models.first() {
        return Ok(one.clone());
    }
    let models = ModelsConfig::load(&profile.resolve(&profile.models.file))?;
    Ok(models.roles.routine.join(" > "))
}

fn side(trials: &[&Trial]) -> Side {
    let count = |n: usize| u32::try_from(n).unwrap_or(u32::MAX);
    Side {
        done: count(trials.iter().filter(|t| t.passed).count()),
        tried: count(trials.len()),
        seconds: Tally::of(trials).seconds,
    }
}

/// What the tasks show of the thing: a gain is one that chance would hardly give.
fn gain(without: &[&Trial], with: &[&Trial]) -> Result<Gain> {
    let comparison = compare(&pairs(without, with), MARGIN)
        .context("no case ran both with it and without it")?;
    Ok(match comparison.verdict {
        Verdict::Better => Gain::Helps,
        Verdict::Worse => Gain::Harms,
        Verdict::Same | Verdict::Inconclusive => Gain::NotShown,
    })
}

/// The result as the operator reads it, and what they can do.
fn told(worth: &Worth, used: Option<usize>) -> String {
    let what = format!("{} {}", worth.kind.word(), worth.name);
    let used = used.map_or_else(String::new, |n| format!(" It was used {n} times."));
    let next = match worth.gain {
        Gain::Helps => "It earns its place.",
        Gain::Harms => "Forget it in the window, or tell the robot to.",
        Gain::NotShown => {
            "Forget it in the window, or tell the robot to; more tasks or trials may still show a \
             gain."
        }
    };
    format!("The {what} {}.{used} {next}", worth.said())
}

#[cfg(test)]
mod tests {
    use super::super::tests::trial;
    use super::*;

    fn thing(made_for: &str) -> Thing {
        Thing {
            kind: Kind::Skill,
            name: "PointAt".to_owned(),
            made_for: Some(made_for.to_owned()),
            given: None,
        }
    }

    #[test]
    fn the_request_it_was_made_from_is_left_out_however_it_is_written() {
        let case = |said: &str| -> Case {
            toml::from_str(&format!("id = \"c\"\nsay = [\"{said}\"]")).unwrap()
        };
        let thing = thing("Point at the red mug.");
        assert!(thing.made_from(&case("point at the red mug")));
        assert!(!thing.made_from(&case("point at the green can")));
        let nobody_knows = Thing {
            made_for: None,
            ..thing
        };
        assert!(!nobody_knows.made_from(&case("point at the red mug")));
    }

    #[test]
    fn a_gain_is_one_that_chance_would_hardly_give() {
        let runs = |passes: usize| -> Vec<Trial> {
            (1..=5).map(|n| trial("t", "m", n, n <= passes)).collect()
        };
        let of = |without: usize, with: usize| {
            let (without, with) = (runs(without), runs(with));
            gain(
                &without.iter().collect::<Vec<_>>(),
                &with.iter().collect::<Vec<_>>(),
            )
            .unwrap()
        };
        assert_eq!(of(0, 5), Gain::Helps);
        assert_eq!(of(5, 0), Gain::Harms);
        assert_eq!(of(4, 5), Gain::NotShown);
        assert_eq!(of(5, 5), Gain::NotShown);
    }

    #[test]
    fn a_step_is_of_the_skill_before_its_arguments() {
        assert_eq!(step_of("PointAt(object=o1) (added)"), "PointAt");
        assert_eq!(step_of("PointAtAll"), "PointAtAll");
    }
}
