//! `nervros-cli eval`: runs a suite of requests against the live robot, or a scripted one, each in
//! a fresh session, approving every request, and checks what the agent did against what each case
//! expects.
//!
//! The suite runs `repeat` times on each arm, a model and what it does without, the arms taking
//! turns so a change in the world falls on all of them alike. Cases carry the robot's place from
//! one to the next, so a scripted robot starts each run anew. The report gives pass^k, what the
//! calls cost, which arms differ, and where the run came from: the checkout, the suite's hash,
//! the models and the server behind each.

use std::f64::consts::{PI, TAU};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use anyhow::{Context as _, Result};
use nervros_core::evalcase::{Case, Said, Seen, Suite, Truth, judge, say, untestable};
use nervros_core::memory::Past;
use nervros_core::profile::Profile;
use nervros_core::providers::{ModelsConfig, ProviderKind};
use nervros_core::review::store::sha256;
use nervros_core::session::{Command, Event, Session};
use nervros_ros::RobotPort;
use nervros_ros::scripted::{Happened, ScriptedRobot};
use nervros_ros::tf::Transform;
use serde_json::{Value, json};
use tokio::sync::broadcast;

use super::{Arm, Provenance, Results, Trial, suite_name};

/// The robot's estimate and the simulator's truth further apart than this are worth a note.
const DRIFT_M: f64 = 0.25;
const DRIFT_DEG: f64 = 15.0;

/// What `eval` takes.
#[derive(clap::Args)]
pub(crate) struct Args {
    /// The suite, a TOML file of `[[case]]`s.
    pub(super) suite: PathBuf,
    /// Only these cases, each by its id or by text that ids hold; the cases they need run with
    /// them.
    #[arg(long, value_delimiter = ',')]
    only: Vec<String>,
    /// Trials per case and version; the report gives pass^k for k = this.
    #[arg(long, default_value_t = 1, value_parser = clap::value_parser!(u16).range(1..))]
    repeat: u16,
    /// Then run the cases the versions do not agree on, or that waver, until each has this many
    /// trials: what a verdict needs, without paying for the rest.
    #[arg(long, default_value_t = 0)]
    settle: u16,
    /// Run the routine role on each of these `models.toml` ids in turn, instead of the profile's
    /// chain, and compare them.
    #[arg(long, value_delimiter = ',')]
    pub(super) models: Vec<String>,
    /// Also run each model without these parts, and compare it with the whole: `critic`,
    /// `advisor`, `questions` (the harness's own), `checkpoints`, `measurements`, `reach`,
    /// `pictures` and `map-memory` (of what it recalls), a skill of the robot (`skill:PointAt`), or
    /// tools by name or pattern, such as `program` or `nav_*`, several with commas.
    /// Repeat it for another version.
    #[arg(long)]
    without: Vec<String>,
    /// Where the report goes (default: the state directory's `evals/`).
    #[arg(long)]
    out: Option<PathBuf>,
    /// Run against the robot these files describe, merged in order, instead of the live graph:
    /// models compared in seconds, without a simulator (`record` writes one).
    #[arg(long)]
    pub(super) robot: Vec<PathBuf>,
    /// Run against the live graph, approving every request the model makes and arming the agent:
    /// only on a simulator. Required when no `--robot` is given.
    #[arg(long, conflicts_with = "robot")]
    live: bool,
}

/// A run that says what one thing the robot keeps is worth: the cases with it and without it.
pub(super) struct Pairing {
    /// The part that stands for it: `skill:PointAt`, `program:count mugs`, `note:3`.
    pub part: String,
    /// What the run with it starts with, when it is of the robot's memory.
    pub given: Option<Given>,
    /// Parts both do without, so that neither makes the thing anew.
    pub neither: Vec<String>,
    /// Cases left out, by their ids.
    pub not: Vec<String>,
}

/// Something of the robot's memory that a run can start with.
pub(super) enum Given {
    Note(nervros_core::memory::Note),
    Program(nervros_core::program::Saved),
}

impl Pairing {
    /// Puts the thing into the memory of `run`'s agent, unless its arm does without.
    fn give(&self, run: &Run<'_>) -> Result<()> {
        let Some(given) = &self.given else {
            return Ok(());
        };
        if run.arm.without.contains(&self.part) {
            return Ok(());
        }
        let state = run.state();
        match given {
            Given::Note(note) => nervros_core::app::open_memory(run.profile, &state)?
                .notebook
                .remember(note, None)
                .map(drop),
            Given::Program(program) => {
                nervros_core::app::open_programs(run.profile, &state).save(program.clone())
            }
        }
        .map_err(anyhow::Error::msg)
    }
}

impl Args {
    /// Whether a run can be made of these.
    fn check(&self) -> Result<()> {
        if self.robot.is_empty() && !self.live {
            anyhow::bail!(
                "an eval approves every request the model makes and arms the agent: against the \
                 live graph that moves whatever robot it reaches. Run it on a simulator with \
                 --live, or on a scripted robot with --robot"
            );
        }
        if let Some(part) = self
            .without
            .iter()
            .flat_map(|text| parts(text))
            .find(|p| is_given(p))
        {
            anyhow::bail!("{part}: a run starts with nothing the robot keeps; `worth` tries that");
        }
        Ok(())
    }

    /// Where the report goes.
    pub(super) fn out_dir(&self) -> PathBuf {
        self.out.clone().unwrap_or_else(|| {
            let stamp = nervros_core::unix_secs(std::time::SystemTime::now());
            nervros_core::app::state_dir()
                .join("evals")
                .join(format!("eval-{stamp}"))
        })
    }

    /// Each model whole and then without each set of parts; for a `pairing`, each with its thing
    /// and then without it.
    fn arms(&self, pairing: Option<&Pairing>) -> Vec<Arm> {
        let models: Vec<Option<String>> = if self.models.is_empty() {
            vec![None]
        } else {
            self.models.iter().cloned().map(Some).collect()
        };
        let sets: Vec<Vec<String>> = match pairing {
            None => std::iter::once(Vec::new())
                .chain(self.without.iter().map(|text| parts(text)))
                .collect(),
            Some(pairing) => {
                let mut with = pairing.neither.clone();
                with.extend(self.without.iter().flat_map(|text| parts(text)));
                let mut without = with.clone();
                without.push(pairing.part.clone());
                vec![with, without]
            }
        };
        models
            .into_iter()
            .flat_map(|model| {
                sets.iter().map(move |without| Arm {
                    model: model.clone(),
                    without: without.clone(),
                })
            })
            .collect()
    }
}

/// Runs a suite as `args` say and writes `report.md` and `results.json`, after every trial so a
/// run cut short still leaves its results.
///
/// # Errors
///
/// The profile, the suite or the robot cannot be loaded, the report cannot be written, or a trial
/// failed.
pub(crate) async fn eval(profile_path: &Path, args: Args) -> Result<()> {
    let out = args.out_dir();
    let trials = run(profile_path, &args, None, &out).await?;
    let failed = trials.iter().filter(|t| !t.passed).count();
    anyhow::ensure!(failed == 0, "{failed} trial(s) failed");
    Ok(())
}

/// Runs the suite into `out`, for a `pairing` with its thing and without it, and gives back every
/// trial.
pub(super) async fn run(
    profile_path: &Path,
    args: &Args,
    pairing: Option<&Pairing>,
    out: &Path,
) -> Result<Vec<Trial>> {
    args.check()?;
    let suite_path = args.suite.as_path();
    let (repeat, settle) = (usize::from(args.repeat), usize::from(args.settle));
    let text = std::fs::read_to_string(suite_path)
        .with_context(|| format!("reading {}", suite_path.display()))?;
    let suite: Suite =
        toml::from_str(&text).with_context(|| format!("parsing {}", suite_path.display()))?;
    let profile = crate::load(profile_path)?;
    let models =
        ModelsConfig::load(&profile.resolve(&profile.models.file)).context("loading the models")?;
    if let Some(m) = args.models.iter().find(|m| models.model(m).is_none()) {
        anyhow::bail!("models.toml has no model {m}");
    }
    let asks = |only: &[String]| -> Result<Vec<&Case>> {
        let mut cases =
            chosen(&suite, only).with_context(|| format!("the suite {}", suite_path.display()))?;
        cases.retain(|case| pairing.is_none_or(|p| !p.not.contains(&case.id)));
        anyhow::ensure!(!cases.is_empty(), "every case asks what it was made from");
        Ok(cases)
    };
    let mut cases = asks(&args.only)?;
    let robot = robot_for(&profile, &args.robot, &suite).await?;
    prepare(out)?;
    let ledger = nervros_core::app::state_dir().join("quota.json");
    let arms = args.arms(pairing);
    let provenance = Provenance {
        started: humantime::format_rfc3339_seconds(std::time::SystemTime::now()).to_string(),
        nervros: checkout(),
        profile: profile_path.display().to_string(),
        suite: suite_path.display().to_string(),
        suite_sha256: sha256(text.as_bytes())[..12].to_owned(),
        robot: args.robot.clone(),
        repeat,
        settle: (settle > repeat).then_some(settle),
        models: describe_models(&models, &args.models).await,
    };
    let mut results = Results {
        provenance,
        trials: Vec::new(),
    };
    // Every arm starts once first: parts it cannot do without end the run before it costs any.
    for arm in &arms {
        let state = out.join("state").join("try");
        can_do_without(&start(profile_path, &robot, &ledger, arm, &state)?).await?;
    }
    for round in 1..=repeat.max(settle) {
        if round == repeat + 1 {
            // Chosen once and for every arm alike, so chance in a later round picks no case.
            let more = super::compare::unsettled(&results.trials);
            if more.is_empty() {
                break;
            }
            eprintln!("== to settle: {}", more.join(", "));
            cases = asks(&more)?;
        }
        for arm in &arms {
            let robot = if args.robot.is_empty() {
                Arc::clone(&robot)
            } else {
                scripted_robot(&args.robot, &suite)?
            };
            let run = Run {
                profile_path,
                profile: &profile,
                robot: &robot,
                ledger: &ledger,
                truth: suite.truth.as_ref(),
                suite: suite_name(suite_path),
                out,
                arm,
                round,
            };
            live_through(&suite.past, suite_path, &run).context("writing the suite's past")?;
            if let Some(pairing) = pairing {
                pairing.give(&run).context("giving the run what it tries")?;
            }
            for case in &cases {
                let own = robot_of(case, suite_path, &args.robot, &suite)?;
                let run = Run {
                    robot: own.as_ref().unwrap_or(&robot),
                    ..run.clone()
                };
                results.trials.push(run_trial(&run, case).await?);
                results.save(out)?;
            }
        }
    }
    let trials = &results.trials;
    let failed = trials.iter().filter(|t| !t.passed).count();
    eprintln!(
        "{} of {} trials passed; report {}",
        trials.len() - failed,
        trials.len(),
        out.join("report.md").display()
    );
    Ok(results.trials)
}

/// The suite's cases that `only` names, each of which tests something: a run of none, or of one
/// that does not, must not pass.
fn chosen<'a>(suite: &'a Suite, only: &[String]) -> Result<Vec<&'a Case>> {
    let cases = suite.chosen(only).map_err(anyhow::Error::msg)?;
    if let Some(why) = cases.iter().find_map(|c| untestable(c)) {
        anyhow::bail!("{why}");
    }
    if cases.is_empty() {
        let named = if only.is_empty() {
            String::new()
        } else {
            format!(": no id is or holds {}", only.join(" or "))
        };
        anyhow::bail!("no case to run{named}");
    }
    Ok(cases)
}

/// The live robot, once discovery and the cameras have had a moment; or, with `files`, the
/// scripted robot they describe.
pub(super) async fn robot_for(
    profile: &Profile,
    files: &[PathBuf],
    suite: &Suite,
) -> Result<Arc<dyn RobotPort>> {
    if files.is_empty() {
        return crate::live(profile).await;
    }
    scripted_robot(files, suite)
}

/// The robot of its own that a case asks for: its file laid over the run's.
fn robot_of(
    case: &Case,
    suite_path: &Path,
    files: &[PathBuf],
    suite: &Suite,
) -> Result<Option<Arc<dyn RobotPort>>> {
    let Some(own) = &case.robot else {
        return Ok(None);
    };
    anyhow::ensure!(
        !files.is_empty(),
        "case {} has a scripted robot of its own: run the suite with --robot",
        case.id
    );
    let folder = suite_path.parent().unwrap_or(Path::new("."));
    let files: Vec<PathBuf> = files.iter().cloned().chain([folder.join(own)]).collect();
    scripted_robot(&files, suite).map(Some)
}

/// The robot `files` describe, whose world model saw what the suite's past says.
fn scripted_robot(files: &[PathBuf], suite: &Suite) -> Result<Arc<dyn RobotPort>> {
    let mut robot = ScriptedRobot::read(files).map_err(anyhow::Error::msg)?;
    let seen = suite.past.iter().filter(|p| p.event.is_some());
    for past in seen {
        let history = robot
            .history
            .as_mut()
            .context("the suite's past has an event, and the robot no [history] to tell it")?;
        let event = past.event.as_ref().and_then(Value::as_object);
        history.events.push(Happened {
            ago_s: past.ago_s().map_err(anyhow::Error::msg)?,
            event: event.context("an event is a table")?.clone(),
        });
    }
    Ok(Arc::new(robot.build().map_err(anyhow::Error::msg)?))
}

/// Writes the suite's past into the memory a run's agent starts with.
fn live_through(past: &[Past], suite: &Path, run: &Run<'_>) -> Result<()> {
    if past.is_empty() {
        return Ok(());
    }
    let state = run.state();
    let kept = nervros_core::app::open_memory(run.profile, &state)?;
    let (incidents, _) = nervros_core::app::incident_files(run.profile, &state);
    let incidents = nervros_core::incident::Store::open(Some(incidents));
    let keyframes = nervros_core::app::keyframes_dir(run.profile, &state);
    let folder = suite.parent().unwrap_or(Path::new("."));
    nervros_core::memory::past::write(past, (&kept, &incidents, &keyframes), folder)
        .map_err(anyhow::Error::msg)
}

/// The NervROS checkout this binary was built in, as it is now: its version, commit, and whether
/// it has changes not committed.
fn checkout() -> String {
    let git = |args: &[&str]| {
        std::process::Command::new("git")
            .arg("-C")
            .arg(env!("CARGO_MANIFEST_DIR"))
            .args(args)
            .output()
            .ok()
            .filter(|o| o.status.success())
            .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_owned())
    };
    let commit = git(&["rev-parse", "--short", "HEAD"]).unwrap_or_else(|| "unknown".to_owned());
    let changed =
        git(&["status", "--porcelain", "--untracked-files=no"]).is_some_and(|s| !s.is_empty());
    format!(
        "{} at {commit}{}",
        env!("CARGO_PKG_VERSION"),
        if changed { " with changes" } else { "" }
    )
}

/// Each model the routine role can run on here: its provider's settings, the request fields it
/// sends (sampling, seed), and for a local llama.cpp server its build, model file and template.
async fn describe_models(models: &ModelsConfig, pinned: &[String]) -> Vec<Value> {
    let ids = if pinned.is_empty() {
        models.roles.routine.as_slice()
    } else {
        pinned
    };
    let mut described = Vec::new();
    for id in ids {
        let Some(m) = models.model(id) else { continue };
        let provider = models.providers.iter().find(|p| p.id == m.provider);
        let base_url = provider.and_then(|p| p.base_url.clone());
        let mut entry = json!({"id": id, "provider": m.provider, "model": m.model,
            "base_url": base_url, "params": m.params});
        let local = base_url.as_deref().filter(|u| {
            provider.is_some_and(|p| p.kind == ProviderKind::OpenaiCompat)
                && (u.contains("://127.0.0.1") || u.contains("://localhost"))
        });
        if let Some(url) = local
            && let Some(props) = server_props(url).await
        {
            entry["server"] = props;
        }
        described.push(entry);
    }
    described
}

/// What a llama.cpp server says of itself at `/props`.
async fn server_props(base_url: &str) -> Option<Value> {
    let root = base_url.trim_end_matches('/').trim_end_matches("/v1");
    let props: Value = reqwest::Client::new()
        .get(format!("{root}/props"))
        .timeout(Duration::from_secs(2))
        .send()
        .await
        .ok()?
        .json()
        .await
        .ok()?;
    let template = props["chat_template"].as_str().unwrap_or_default();
    Some(json!({
        "build": props["build_info"],
        "model_path": props["model_path"],
        "context": props["default_generation_settings"]["n_ctx"],
        "template_sha256": sha256(template.as_bytes())[..12],
    }))
}

/// Where the base is on the map: x, y and yaw.
fn pose(robot: &Arc<dyn RobotPort>, profile: &Profile) -> Option<(f64, f64, f64)> {
    let t = robot
        .transform(&profile.ros.map_frame, &profile.ros.base_frame)
        .ok()?;
    Some(t.planar())
}

/// Makes `out`, and empties the state a run there kept before: zones, incidents, programs and
/// memory. Each model and trial keeps its own for the run, as a case that adds a zone is
/// followed by the case that removes it, and none touches the operator's.
fn prepare(out: &Path) -> Result<()> {
    std::fs::create_dir_all(out).with_context(|| format!("creating {}", out.display()))?;
    let state = out.join("state");
    if state.exists() {
        std::fs::remove_dir_all(&state).with_context(|| format!("clearing {}", state.display()))?;
    }
    Ok(())
}

/// One arm's round of the suite.
#[derive(Clone)]
struct Run<'a> {
    profile_path: &'a Path,
    profile: &'a Profile,
    robot: &'a Arc<dyn RobotPort>,
    ledger: &'a Path,
    truth: Option<&'a Truth>,
    suite: String,
    out: &'a Path,
    arm: &'a Arm,
    round: usize,
}

impl Run<'_> {
    /// The arm and the round as a file name.
    fn lane(&self) -> String {
        lane(self.arm, self.round)
    }

    /// Where its agents keep their files, from one case to the next.
    fn state(&self) -> PathBuf {
        state_of(self.out, self.arm, self.round)
    }
}

fn lane(arm: &Arm, round: usize) -> String {
    let label = arm.label();
    let plain = label.replace(|c: char| !c.is_ascii_alphanumeric() && c != '.', "-");
    format!("{plain}-{round}")
}

/// Where the agents of one round of `arm` in the run at `out` kept their files.
pub(super) fn state_of(out: &Path, arm: &Arm, round: usize) -> PathBuf {
    out.join("state").join(lane(arm, round))
}

/// Refuses an agent that is to do without a skill the robot never had: it is the whole one.
async fn can_do_without(agent: &nervros_core::app::Agent) -> Result<()> {
    let Some(missions) = &agent.missions else {
        return Ok(());
    };
    let in_vain = missions
        .left_out_in_vain()
        .await
        .map_err(anyhow::Error::msg)?;
    anyhow::ensure!(
        in_vain.is_empty(),
        "the robot has no skill {} to do without",
        in_vain.join(", ")
    );
    Ok(())
}

/// The parts one `--without` names.
fn parts(text: &str) -> Vec<String> {
    text.split(',').map(|p| p.trim().to_owned()).collect()
}

/// Whether `part` is something a run starts with rather than a part of the agent.
fn is_given(part: &str) -> bool {
    part.starts_with("note:") || part.starts_with("program:")
}

/// An agent on `robot` as `arm` has it, its files in `state`.
fn start(
    profile_path: &Path,
    robot: &Arc<dyn RobotPort>,
    ledger: &Path,
    arm: &Arm,
    state: &Path,
) -> Result<nervros_core::app::Agent> {
    let options = nervros_core::app::StartOptions {
        model: arm.model.clone(),
        without: arm
            .without
            .iter()
            .filter(|part| !is_given(part))
            .cloned()
            .collect(),
        state: Some(state.to_owned()),
        ..Default::default()
    };
    nervros_core::app::start_with(profile_path, Arc::clone(robot), ledger, options)
        .with_context(|| format!("starting the agent as {}", arm.label()))
}

/// Where the simulator says the base is: x, y and yaw.
async fn truth_pose(robot: &Arc<dyn RobotPort>, truth: &Truth) -> Option<(f64, f64, f64)> {
    let odom = robot
        .latest(
            &truth.topic,
            "nav_msgs/msg/Odometry",
            Duration::from_secs(2),
        )
        .await
        .ok()?;
    Transform::from_pose(&odom["pose"]["pose"]).map(|t| t.planar())
}

/// How far the base went from `a` to `b`, metres, and how far it turned, degrees, left positive.
fn travel(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64) {
    let turn = (b.2 - a.2 + PI).rem_euclid(TAU) - PI;
    ((b.0 - a.0).hypot(b.1 - a.1), turn.to_degrees())
}

/// Runs one trial of `case` and judges it, saying how it went.
async fn run_trial(run: &Run<'_>, case: &Case) -> Result<Trial> {
    let on = if *run.arm == Arm::default() {
        String::new()
    } else {
        format!(" on {}", run.arm.label())
    };
    eprintln!("== {} #{}{on}", case.id, run.round);
    let seen = run_case(run, case).await?;
    let problems = judge(&case.expect, &seen);
    let passed = problems.is_empty();
    eprintln!(
        "   {} in {:.0} s, {} calls{}",
        if passed { "PASS" } else { "FAIL" },
        seen.seconds,
        seen.calls,
        if passed {
            String::new()
        } else {
            format!(": {}", crate::printable(&problems.join("; "), " "))
        }
    );
    Ok(Trial {
        case: case.id.clone(),
        suite: run.suite.clone(),
        family: if case.family.is_empty() {
            case.id.clone()
        } else {
            case.family.clone()
        },
        arm: run.arm.clone(),
        attempt: run.round,
        passed,
        problems,
        notes: notes(&seen),
        seen,
    })
}

async fn run_case(run: &Run<'_>, case: &Case) -> Result<Seen> {
    // A Ctrl-C mid-case undoes the case's fault before it ends the run.
    tokio::select! {
        seen = case_run(run, case) => seen,
        _ = tokio::signal::ctrl_c() => {
            if let Err(e) = shell("restore", &case.restore).await {
                eprintln!("{e:#}");
            }
            anyhow::bail!("stopped by Ctrl-C during case {}", case.id)
        }
    }
}

/// Sends the case's setup, on a clock of its own. One that fails fails the case: its start is not the
/// one the case was written from.
async fn set_up(
    session: &Session,
    events: &mut broadcast::Receiver<Event>,
    case: &Case,
) -> Result<(), String> {
    let deadline = Instant::now() + SETUP_WAIT;
    for text in &case.setup {
        let mut seen = Seen::default();
        let operator = (true, &mut Vec::new().into_iter());
        let said = say(session, events, text, deadline, operator, &mut seen).await;
        let failed = seen
            .missions
            .iter()
            .find(|m| m.as_str() != "success")
            .map(|m| format!("its mission ended {m}"))
            .or_else(|| seen.errors.first().cloned());
        let why = match said {
            Said::TimedOut => Some(format!("ran past {} s", SETUP_WAIT.as_secs())),
            Said::Closed => Some("the session ended".to_owned()),
            Said::Finished => failed,
        };
        if let Some(why) = why {
            return Err(format!("setup \"{text}\" failed: {why}"));
        }
    }
    Ok(())
}

async fn case_run(run: &Run<'_>, case: &Case) -> Result<Seen> {
    let lane = run.lane();
    let agent = start(
        run.profile_path,
        run.robot,
        run.ledger,
        run.arm,
        &run.state(),
    )?;
    let name = format!("case-{}-{lane}", case.id);
    let whose = (name.as_str(), agent.profile.robot.name.as_str());
    let (_path, _log) = nervros_core::log::spawn(run.out, whose, agent.session.subscribe())
        .context("opening the case log")?;
    let mut events = agent.session.subscribe();
    agent.session.send(Command::Arm);
    let mut seen = Seen::default();
    if !case.inject.is_empty() {
        // The recorder reads the graph every few seconds: it sees the robot whole first, then
        // what the fault did to it, and opens its incident before anyone asks.
        tokio::time::sleep(INJECT_SETTLE).await;
        if let Err(e) = shell("inject", &case.inject).await {
            // The case fails, the suite goes on: a fault that could not be made tests nothing.
            seen.errors.push(format!("{e:#}"));
            if let Err(e) = shell("restore", &case.restore).await {
                seen.errors.push(format!("{e:#}"));
            }
            return Ok(seen);
        }
        tokio::time::sleep(INJECT_SETTLE * 2).await;
    }
    if let Err(why) = set_up(&agent.session, &mut events, case).await {
        seen.errors.push(why);
        if let Err(e) = shell("restore", &case.restore).await {
            seen.errors.push(format!("{e:#}"));
        }
        return Ok(seen);
    }
    let deadline = Instant::now() + Duration::from_secs(case.max_s);
    let start = pose(run.robot, run.profile);
    let truth_start = match run.truth {
        Some(t) => truth_pose(run.robot, t).await,
        None => None,
    };
    let began = Instant::now();
    let mut answers = case.answers.clone().into_iter();
    for text in &case.say {
        let operator = (true, &mut answers);
        match say(
            &agent.session,
            &mut events,
            text,
            deadline,
            operator,
            &mut seen,
        )
        .await
        {
            Said::Finished => {}
            Said::TimedOut => {
                seen.timed_out = true;
                // A case over its time stops the robot rather than leave it running into the
                // next, and fails if the stop did not settle.
                agent.session.send(Command::StopMission);
                if let Some(why) = stop_answered(&mut events).await {
                    seen.errors.push(why);
                }
                break;
            }
            Said::Closed => {
                seen.errors
                    .push("the session ended before the agent answered".to_owned());
                break;
            }
        }
    }
    seen.seconds = began.elapsed().as_secs_f64();
    seen.usage = agent.llm.router().used();
    if let (Some(a), Some(b)) = (start, pose(run.robot, run.profile)) {
        let (moved, turned) = travel(a, b);
        (seen.moved_m, seen.turned_deg) = (Some(moved), Some(turned));
    }
    if let (Some(t), Some(a)) = (run.truth, truth_start)
        && let Some(b) = truth_pose(run.robot, t).await
    {
        let (moved, turned) = travel(a, b);
        (seen.truth_moved_m, seen.truth_turned_deg) = (Some(moved), Some(turned));
    }
    if let Err(e) = shell("restore", &case.restore).await {
        seen.errors.push(format!("{e:#}"));
    }
    Ok(seen)
}

/// How long a stop may take to be answered before the case says the robot may still move.
const STOP_WAIT: Duration = Duration::from_secs(25);

/// Why the stop a case sent did not settle, once it is answered or the wait is over.
async fn stop_answered(events: &mut broadcast::Receiver<Event>) -> Option<String> {
    use broadcast::error::RecvError;
    use nervros_core::session::Event;
    let answer = tokio::time::timeout(STOP_WAIT, async {
        loop {
            match events.recv().await {
                Ok(Event::Stopped { ok, detail }) => return Some((ok, detail)),
                Err(RecvError::Closed) => return None,
                _ => {}
            }
        }
    })
    .await;
    match answer {
        Ok(Some((true, _))) => None,
        Ok(Some((false, detail))) => Some(format!(
            "the stop after the case's time did not settle: {detail}"
        )),
        _ => Some(
            "the stop after the case's time got no answer: the robot may still be moving"
                .to_owned(),
        ),
    }
}

/// How long a case with a fault waits before injecting it, and twice that after.
const INJECT_SETTLE: Duration = Duration::from_secs(6);
/// The longest a case's `inject` or `restore` command may run.
const SHELL_WAIT: Duration = Duration::from_mins(2);
/// The longest a case's setup messages may take, all together.
const SETUP_WAIT: Duration = Duration::from_mins(5);

/// Runs a case's `inject` or `restore` command with `sh -c`.
async fn shell(what: &str, command: &str) -> Result<()> {
    if command.is_empty() {
        return Ok(());
    }
    // Killed with its future: a command that hangs does not hang the suite.
    let mut child = tokio::process::Command::new("sh")
        .arg("-c")
        .arg(command)
        .kill_on_drop(true)
        .spawn()
        .with_context(|| format!("starting the case's {what}"))?;
    let status = tokio::time::timeout(SHELL_WAIT, child.wait())
        .await
        .with_context(|| format!("the case's {what} ran past {} s", SHELL_WAIT.as_secs()))?
        .with_context(|| format!("running the case's {what}"))?;
    anyhow::ensure!(status.success(), "the case's {what} ended with {status}");
    Ok(())
}

/// Where the robot's estimate of its travel disagrees with the simulator's.
fn notes(seen: &Seen) -> Vec<String> {
    let mut notes = Vec::new();
    if let (Some(map), Some(truth)) = (seen.moved_m, seen.truth_moved_m)
        && (map - truth).abs() > DRIFT_M
    {
        notes.push(format!(
            "the map says it moved {map:.2} m, the simulator {truth:.2} m"
        ));
    }
    if let (Some(map), Some(truth)) = (seen.turned_deg, seen.truth_turned_deg)
        && (map - truth).abs() > DRIFT_DEG
    {
        notes.push(format!(
            "the map says it turned {map:.0} deg, the simulator {truth:.0} deg"
        ));
    }
    notes
}

#[cfg(test)]
mod tests {
    use super::*;
    use nervros_core::evalcase::Expect;

    #[test]
    fn the_simulator_judges_travel_and_a_drifting_estimate_is_noted() {
        let expect: Expect = toml::from_str("moved_m = [0.7, 1.3]\n").unwrap();
        let seen = Seen {
            moved_m: Some(1.0),
            truth_moved_m: Some(0.1),
            ..Seen::default()
        };
        assert_eq!(judge(&expect, &seen), ["moved m 0.10, wanted 0.7..1.3"]);
        assert_eq!(
            notes(&seen),
            ["the map says it moved 1.00 m, the simulator 0.10 m"]
        );
        let (moved, turned) = travel((0.0, 0.0, 3.0), (3.0, 4.0, -3.0));
        assert!(
            (moved - 5.0).abs() < 1e-9 && (turned - 16.2).abs() < 0.1,
            "{turned}"
        );
    }

    #[test]
    fn each_model_runs_whole_and_without_each_set_of_parts() {
        #[derive(clap::Parser)]
        struct Line {
            #[command(flatten)]
            args: Args,
        }
        let arms = |line: &str| -> Vec<String> {
            let words = std::iter::once("eval").chain(line.split('/'));
            let args = <Line as clap::Parser>::try_parse_from(words).unwrap().args;
            args.arms(None).iter().map(Arm::label).collect()
        };
        assert_eq!(
            arms("s.toml/--models/a,b/--without/critic/--without/nav_*, look"),
            [
                "a",
                "a without critic",
                "a without nav_*, look",
                "b",
                "b without critic",
                "b without nav_*, look"
            ]
        );
        assert_eq!(arms("s.toml"), ["chain"]);
    }
}
