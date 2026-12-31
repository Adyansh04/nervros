//! Commands that talk to a live ROS graph.

use std::path::Path;
use std::sync::Arc;

use anyhow::{Context as _, Result, bail};
use nervros_core::look::LookTool;
use nervros_core::mission::Reached;
use nervros_core::segment::SegmentTool;
use nervros_core::tools::{Status, Tool};
use nervros_core::vision::{Cameras, SnapshotStore};

pub(crate) async fn look(profile_path: &Path, camera: Option<String>, out: &Path) -> Result<()> {
    let profile = crate::load(profile_path)?;
    let config = profile
        .look
        .clone()
        .context("the profile has no [look] section")?;
    let robot = nervros_core::app::connect(&profile)?;
    let cameras = Cameras::start(&config, profile.named_to_world(), &robot)
        .context("subscribing to the cameras")?;
    let tool = LookTool::new(cameras, robot, Arc::new(SnapshotStore::default()));
    run_once(&tool, serde_json::json!({ "camera": camera }), out).await
}

pub(crate) async fn segment(
    profile_path: &Path,
    args: serde_json::Value,
    out: &Path,
) -> Result<()> {
    use nervros_core::llm::Llm;

    let profile = crate::load(profile_path)?;
    let look = profile
        .look
        .clone()
        .context("the profile has no [look] section")?;
    let config = profile
        .segment
        .clone()
        .context("the profile has no [segment] section")?;
    let router = nervros_core::app::router(&profile).context("loading the models")?;
    let llm = Arc::new(Llm::new(router));
    let robot = nervros_core::app::connect(&profile)?;
    let cameras = Cameras::start(&look, profile.named_to_world(), &robot)
        .context("subscribing to the cameras")?;
    let tool = SegmentTool::new(
        config,
        cameras,
        robot,
        Arc::new(SnapshotStore::default()),
        Some(llm as Arc<dyn nervros_core::segment::Outliner>),
    );
    let args = match args {
        serde_json::Value::Object(map) => {
            serde_json::Value::Object(map.into_iter().filter(|(_, v)| !v.is_null()).collect())
        }
        other => other,
    };
    run_once(&tool, args, out).await
}

/// Calls an image tool once, prints its data and saves its image.
async fn run_once(tool: &dyn Tool, args: serde_json::Value, out: &Path) -> Result<()> {
    let name = tool.spec().name.clone();
    let outcome = tool.call(args).await;
    if outcome.status != Status::Succeeded {
        bail!("{name} failed: {}", outcome.message);
    }
    println!("{}", serde_json::to_string_pretty(&outcome.data)?);
    if let Some(image) = outcome.images.first() {
        std::fs::write(out, image.jpeg.as_slice())
            .with_context(|| format!("writing {}", out.display()))?;
        eprintln!(
            "image: {} ({}x{})",
            out.display(),
            image.width,
            image.height
        );
    }
    Ok(())
}

/// Runs one read-only ROS tool once and prints what it returns.
pub(crate) async fn ros(profile_path: &Path, name: &str, args: &str) -> Result<()> {
    use nervros_core::guard::Guard;
    use nervros_core::schemas::RosidlSchemas;
    use nervros_core::tools::{Risk, SchemaSource};

    let args: serde_json::Value =
        serde_json::from_str(args).context("the arguments are not JSON")?;
    let profile = crate::load(profile_path)?;
    let robot = nervros_core::app::connect(&profile)?;
    let schemas: Arc<dyn SchemaSource> =
        Arc::new(RosidlSchemas::load(&profile).context("loading the interfaces")?);
    let guard = Arc::new(Guard::new(profile.policy.clone()));
    let config = profile.ros_tools.clone().unwrap_or_default();
    let tools = nervros_core::ros_tools::tools(&config, &robot, (&schemas, &guard), None);
    let names: Vec<String> = tools.iter().map(|t| t.spec().name.clone()).collect();
    let tool = tools
        .iter()
        .find(|t| t.spec().name == name)
        .with_context(|| format!("no ROS tool `{name}`; there are {}", names.join(", ")))?;
    // The profile's rules hold here as in a session, on the call as it will run too.
    let settled = tool.rule_view(&args);
    let rule = guard
        .rule(name, &args)
        .or_else(|| guard.rule(name, settled.as_ref()?));
    if let Some(rule) = rule {
        bail!(
            "`{name}` with these arguments {} by the profile: {}",
            match rule.then {
                nervros_core::guard::RuleAction::Deny => "is refused",
                nervros_core::guard::RuleAction::Ask => "needs the operator's approval",
            },
            rule.reason
        );
    }
    nervros_core::app::settled(robot.as_ref(), profile.ros.discovery_timeout).await;
    let risk = match tool.assess(&args).await {
        Some(Ok(a)) => a.risk,
        Some(Err(out)) => bail!("{name}: {}", out.message),
        None => tool.spec().risk,
    };
    if risk != Risk::Observe {
        bail!("`{name}` would act on the robot; ask for it in `chat`, where it is approved");
    }
    let outcome = tool.call(args).await;
    if !outcome.message.is_empty() {
        eprintln!("{}", outcome.message);
    }
    // A failure carries no data: its message says it all.
    if !outcome.data.is_null() {
        println!("{}", serde_json::to_string_pretty(&outcome.data)?);
    }
    if outcome.status != Status::Succeeded {
        bail!("{name} did not succeed");
    }
    Ok(())
}

use nervros_core::mission::check::Work;
use nervros_core::session::{Command as SessionCommand, Event};
use tokio::io::AsyncBufReadExt as _;
use tokio::sync::broadcast::error::RecvError;

/// Options of `chat`.
pub(crate) struct ChatOptions {
    /// Messages to send in order instead of reading stdin.
    pub(crate) say: Vec<String>,
    /// Arm at start.
    pub(crate) arm: bool,
    /// Approve each request but the ones always asked (scripted runs on a simulator only).
    pub(crate) approve: bool,
    /// A saved conversation to carry on: a path, or `last`.
    pub(crate) resume: Option<String>,
    /// The only model to talk on.
    pub(crate) model: Option<String>,
}

/// A checked plan, each step with how it has gone before, then what may not match the request.
fn print_plan(
    hash: &str,
    steps: &[nervros_core::mission::plan::PlannedStep],
    worst_case_s: f64,
    concerns: &[nervros_core::mission::sanity::Concern],
) {
    let short = hash.get(..8).unwrap_or(hash);
    println!("  plan {short} ({worst_case_s:.0} s at most):");
    for s in steps {
        let record = s.track.as_ref().map_or_else(String::new, |t| {
            let typical = t
                .typical_s
                .map_or_else(String::new, |s| format!(", ~{s:.0} s"));
            format!("  ({} of {} ok{typical})", t.succeeded, t.runs)
        });
        println!("    {} {}{record}", s.id, s.summary);
        // Out of reach is among the concerns below.
        if let Some(r) = s.reach.as_ref().filter(|r| r.how == Reached::Barely) {
            println!("       {}", safe(&r.said));
        }
    }
    for c in concerns {
        let step = if c.step.is_empty() {
            String::new()
        } else {
            format!("{}: ", c.step)
        };
        println!("    ! {step}{}", nervros_core::tools::unfenced(&c.message));
    }
}

/// A mission's events: its plan, preview, progress and end.
fn print_mission(e: &Event) {
    match e {
        Event::MissionPlanned {
            hash,
            steps,
            worst_case_s,
            concerns,
            ..
        } => print_plan(hash, steps, *worst_case_s, concerns),
        Event::MissionPreview { steps, .. } => {
            for s in steps.iter().filter(|s| !s.note.is_empty()) {
                println!("    {} {}", s.id, s.note);
            }
        }
        Event::MissionStarted { id, .. } => println!("  [mission {id} started]"),
        Event::MissionPaused { id, paused } => {
            println!(
                "  [mission {id} {}]",
                if *paused { "paused" } else { "resumed" }
            );
        }
        Event::MissionProgress {
            step, node, status, ..
        } => {
            if node.is_empty() {
                println!("  [{step} {status}]");
            } else {
                println!("  [{step} {node} {status}]");
            }
        }
        Event::StepJudged { step, judged, .. } => {
            let what = match judged.work {
                Work::Done => "checked",
                Work::NotDone => "did not do its work",
                Work::Unknown => "could not be checked",
            };
            println!("  [{step} {what}: {}]", safe(&judged.detail));
        }
        Event::MissionFinished {
            outcome,
            failed_step,
            reason,
            measured,
            elapsed_s,
            fault,
            ..
        } => {
            let why = if failed_step.is_empty() {
                String::new()
            } else {
                format!(" at {failed_step}: {reason}")
            };
            let fault = fault.map_or_else(String::new, |f| format!(", fault: {}", f.as_str()));
            println!("  [mission {outcome}{fault} after {elapsed_s:.0} s{why}]");
            for line in measured {
                println!("    {}", safe(line));
            }
        }
        _ => {}
    }
}

/// What runs beside the conversation: jobs, and incidents as they open.
fn print_background(e: &Event) {
    match e {
        Event::JobStarted { job } => println!(
            "  [{} {} started: {}; it {}]",
            job.kind.as_str(),
            job.id,
            job.name,
            job.allows
        ),
        Event::JobLog { id, line } => println!("  [{id}] {line}"),
        Event::JobFinished { job } => {
            println!(
                "  [{} {} {}]",
                job.kind.as_str(),
                job.id,
                job.state.as_str()
            );
        }
        Event::Incident { incident } => {
            println!("  [incident {}: {}]", incident.id, incident.headline());
        }
        _ => {}
    }
}

/// Text from the model, a tool or the world made safe to print: control characters shown as
/// escapes, so it cannot move the cursor or recolour the terminal, and each further line indented
/// under the first, so it cannot pass for a line of the CLI's own.
fn safe(text: &str) -> String {
    crate::printable(text, "\n        ")
}

#[expect(clippy::too_many_lines, reason = "one arm per event the chat prints")]
fn print_event(e: &Event, logs: &Path) {
    match e {
        Event::Reply { text, model, .. } => println!("robot> {}\n        [{model}]", safe(text)),
        Event::Steer { text, .. } => println!("you, while it works> {}", safe(text)),
        Event::ToolStarted { tool, args, .. } => println!("  > {tool} {args}"),
        Event::ToolFinished {
            tool,
            status,
            message,
            ms,
            ..
        } => {
            let note = if message.is_empty() {
                String::new()
            } else {
                format!(": {}", safe(message))
            };
            println!("  < {tool} {status} in {ms} ms{note}");
        }
        Event::Snapshot {
            id, width, height, ..
        } => {
            println!(
                "  [image {id} {width}x{height}: {}]",
                logs.join(format!("{id}.jpg")).display()
            );
        }
        Event::ApprovalRequested {
            id,
            tool,
            args,
            reason,
            can_allow,
            always_asks: _,
        } => {
            let allow = if *can_allow {
                format!(", /allow {id} for the session,")
            } else {
                String::new()
            };
            println!(
                "  ? approve #{id}: {tool} {args} ({}); answer /yes {id}{allow} or /no {id}",
                safe(reason)
            );
        }
        Event::ApprovalEdited { id, reason, .. } => {
            println!("  approval #{id} edited: {}", safe(reason));
        }
        Event::EditRejected { id, message } => {
            println!("  edit of #{id} refused: {}", safe(message));
        }
        Event::ApprovalResolved {
            id, not_approved, ..
        } => match not_approved {
            None => println!("  approval #{id}: yes"),
            Some(why) => println!("  approval #{id}: no ({why:?})"),
        },
        Event::Asked { question, .. } => {
            println!("  ? {}", safe(&question.text));
            let numbered = question.takes_numbers();
            for (n, choice) in question.choices.iter().enumerate() {
                let label = safe(&choice.label);
                if numbered {
                    println!("    {}. {label}", n + 1);
                } else {
                    println!("    - {label}");
                }
            }
            let or_number = if numbered && !question.choices.is_empty() {
                ", or its number"
            } else {
                ""
            };
            println!("    type the answer{or_number}");
        }
        Event::Answered { answer, .. } => match answer {
            Some(answer) => println!("  answered: {}", safe(answer)),
            None => println!("  nobody answered"),
        },
        Event::Armed { armed } => println!("  [{}]", if *armed { "armed" } else { "disarmed" }),
        Event::Halted { reason } => println!("  [halted: {}]", safe(reason)),
        Event::Stopped { ok: true, detail } => println!("  [the robot stopped: {}]", safe(detail)),
        Event::Stopped { ok: false, detail } => {
            println!("  ! the robot did not confirm the stop: {}", safe(detail));
        }
        Event::Notice { text } => println!("  [{}]", safe(text)),
        Event::Error { text, .. } => println!("  [error: {}]", safe(text)),
        Event::Report { text, .. } => println!("report> {}", safe(text)),
        Event::MissionPlanned { .. }
        | Event::MissionPreview { .. }
        | Event::MissionStarted { .. }
        | Event::MissionProgress { .. }
        | Event::StepJudged { .. }
        | Event::MissionPaused { .. }
        | Event::MissionFinished { .. } => print_mission(e),
        Event::JobStarted { .. }
        | Event::JobLog { .. }
        | Event::JobFinished { .. }
        | Event::Incident { .. } => print_background(e),
        Event::Review { event } => crate::review::print(event),
        Event::Alert { alert } => println!("  [alert, {}: {}]", alert.name, safe(&alert.text)),
        // Plots are drawn by the app's viewer; the tool's reply already says what it plots.
        Event::User { .. }
        | Event::TurnStarted { .. }
        | Event::TurnFinished { .. }
        | Event::Drawn { .. }
        | Event::Plot { .. }
        | Event::Context { .. }
        | Event::ModelCall { .. }
        | Event::ReplyDelta { .. }
        | Event::Open { .. } => {}
        Event::Restored { exchanges } => {
            println!(
                "  [carrying on an earlier conversation: {} messages]",
                exchanges.len()
            );
        }
        Event::StartedAfresh => println!("  [forgotten, with the conversation up to here]"),
        Event::Compacted {
            before,
            after,
            summarised,
            ..
        } => {
            let how = if *summarised { "summarised" } else { "cut" };
            println!("  [conversation {how}: {before} -> {after} tokens]");
        }
    }
}

/// The newest conversation a session saved under `logs`.
fn newest_history(logs: &Path) -> Option<std::path::PathBuf> {
    std::fs::read_dir(logs)
        .ok()?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.to_string_lossy().ends_with(".history.json"))
        .max_by_key(|p| std::fs::metadata(p).and_then(|m| m.modified()).ok())
}

/// How to answer a request, for `/yes`, `/allow` or `/no` typed without its number: as chat text
/// it would reach the model while the operator thinks they answered.
fn bad_answer(line: &str) -> Option<&'static str> {
    let line = line.trim();
    let word = line.split_whitespace().next()?;
    (matches!(word, "/yes" | "/allow" | "/no") && line[word.len()..].trim().parse::<u64>().is_err())
        .then_some("answer with the request's number, as /yes 3, /allow 3 or /no 3")
}

fn parse_line(line: &str) -> Option<SessionCommand> {
    let line = line.trim();
    let arg = |p: &str| {
        line.strip_prefix(p)
            .and_then(|r| r.trim().parse::<u64>().ok())
    };
    // A plain order to stop stops the robot without asking the model.
    if nervros_core::session::is_stop_word(line) {
        return Some(SessionCommand::StopMission);
    }
    match line {
        "" => None,
        "/arm" => Some(SessionCommand::Arm),
        "/disarm" => Some(SessionCommand::Disarm),
        "/compact" => Some(SessionCommand::Compact),
        _ => {
            if let Some(id) = arg("/yes") {
                Some(SessionCommand::Approve(id))
            } else if let Some(id) = arg("/allow") {
                Some(SessionCommand::AllowForSession(id))
            } else if let Some(id) = arg("/no") {
                Some(SessionCommand::Deny(id))
            } else {
                Some(SessionCommand::User(line.to_owned()))
            }
        }
    }
}

pub(crate) async fn chat(profile_path: &Path, state: &Path, options: ChatOptions) -> Result<()> {
    let resume = match options.resume.as_deref() {
        None => None,
        Some(which) => {
            let path = if which == "last" {
                newest_history(&state.join("logs")).context("no saved conversation to resume")?
            } else {
                std::path::PathBuf::from(which)
            };
            eprintln!("resuming {}", path.display());
            Some(
                nervros_core::llm::History::load(&path)
                    .with_context(|| format!("reading {}", path.display()))?,
            )
        }
    };
    // The robot's lock is held as long as this session runs.
    let nervros_core::app::LoggedSession {
        agent,
        mut events,
        log_path,
        blobs,
        lock: _robot,
        ..
    } = nervros_core::app::start_logged(profile_path, state, resume, options.model.clone())
        .context("starting the agent")?;
    eprintln!(
        "NervROS: {} with tools {}; log {}",
        agent.profile.robot.name,
        agent.tools.join(", "),
        log_path.display()
    );
    for notice in &agent.notices {
        println!("  ! {notice}");
    }
    for (n, u) in agent.unanswered.iter().enumerate() {
        println!(
            "  ? waiting for your approval when the last session ended: {} (/again {})",
            u.reason,
            n + 1
        );
    }
    if options.arm {
        agent.session.send(SessionCommand::Arm);
    }
    nervros_core::app::settled(agent.robot.as_ref(), agent.profile.ros.discovery_timeout).await;
    if !options.say.is_empty() {
        return say_all(&agent, &mut events, options.say, options.approve, &blobs).await;
    }
    interactive(&agent, events, blobs).await
}

/// A `--say` message's exchange ends by then at the latest, so a lost end event cannot hold the
/// run for good.
const SAY_LIMIT: std::time::Duration = std::time::Duration::from_mins(30);
/// After events went by unread, the end may have been among them: the exchange then ends at this
/// much silence.
const SAY_QUIET_AFTER_LOSS: std::time::Duration = std::time::Duration::from_secs(30);

/// Sends each message in turn and waits for its turn, the missions it starts and their reports;
/// approves each request and answers each question when `approve`, but denies one the operator is
/// asked every time. Without it a question is left unanswered at once.
async fn say_all(
    agent: &nervros_core::app::Agent,
    events: &mut tokio::sync::broadcast::Receiver<Event>,
    say: Vec<String>,
    approve: bool,
    blobs: &Path,
) -> Result<()> {
    for text in say {
        println!("you> {text}");
        // A `/` command or a stop word is the session's, as typed in a chat, not the model's.
        match parse_line(&text) {
            Some(SessionCommand::User(_)) => {}
            Some(cmd) => {
                agent.session.send(cmd);
                continue;
            }
            None => continue,
        }
        agent.session.send(SessionCommand::User(text.clone()));
        let mut exchange = nervros_core::evalcase::Exchange::default();
        let deadline = tokio::time::Instant::now() + SAY_LIMIT;
        let mut lost = false;
        loop {
            let left = deadline.saturating_duration_since(tokio::time::Instant::now());
            let wait = if lost {
                left.min(SAY_QUIET_AFTER_LOSS)
            } else {
                left
            };
            let e = match tokio::time::timeout(wait, events.recv()).await {
                Ok(Ok(e)) => e,
                // A slow terminal fell behind; the session goes on.
                Ok(Err(RecvError::Lagged(n))) => {
                    println!("  [{n} events went by unprinted; the end may have been among them]");
                    lost = true;
                    continue;
                }
                Ok(Err(RecvError::Closed)) => bail!("the session ended"),
                Err(_) if lost => {
                    println!("  [nothing more since the lost events: going on]");
                    break;
                }
                Err(_) => {
                    println!(
                        "  ! no end after {} min: going on",
                        SAY_LIMIT.as_secs() / 60
                    );
                    break;
                }
            };
            print_event(&e, blobs);
            if let Event::ApprovalRequested {
                id, always_asks, ..
            } = &e
                && approve
            {
                if *always_asks {
                    println!("  [#{id} is asked of the operator every time: --approve says no]");
                    agent.session.send(SessionCommand::Deny(*id));
                } else {
                    agent.session.send(SessionCommand::Approve(*id));
                }
            }
            if let Event::Asked { id, question } = &e {
                agent.session.send(if approve {
                    let text = question.any_answer();
                    SessionCommand::Answer { id: *id, text }
                } else {
                    println!("  [nobody is here to answer]");
                    SessionCommand::TurnDown(*id)
                });
            }
            if exchange.over(&text, &e) {
                break;
            }
        }
    }
    Ok(())
}

/// Reads the operator's lines until `/quit`, printing what the session reports meanwhile.
async fn interactive(
    agent: &nervros_core::app::Agent,
    mut events: tokio::sync::broadcast::Receiver<Event>,
    blobs: std::path::PathBuf,
) -> Result<()> {
    let printer = tokio::spawn(async move {
        loop {
            match events.recv().await {
                Ok(e) => print_event(&e, &blobs),
                // A slow terminal fell behind; the session goes on, so the printer does too.
                Err(RecvError::Lagged(n)) => println!("  [{n} events went by unprinted]"),
                Err(RecvError::Closed) => break,
            }
        }
    });
    let mut lines = tokio::io::BufReader::new(tokio::io::stdin()).lines();
    let mut hangup = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::hangup())?;
    let mut terminate = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;
    loop {
        // Ctrl-C, a closed terminal or a kill end the chat as /quit does, through the stop below.
        let line = tokio::select! {
            line = lines.next_line() => match line? {
                Some(line) => line,
                None => break,
            },
            _ = tokio::signal::ctrl_c() => break,
            _ = hangup.recv() => break,
            _ = terminate.recv() => break,
        };
        if line.trim() == "/quit" {
            break;
        }
        let again = line
            .trim()
            .strip_prefix("/again")
            .and_then(|n| n.trim().parse::<usize>().ok())
            .and_then(|n| agent.unanswered.get(n.checked_sub(1)?));
        if let Some(u) = again {
            agent.session.send(SessionCommand::Run {
                tool: u.tool.clone(),
                args: u.args.clone(),
            });
            continue;
        }
        // As in the window: pause words act on a mission that can take them, and a lone "pause"
        // or "resume" is always the executor's to answer, never the model's.
        if let Some((missions, on)) = agent.missions.as_ref().and_then(|m| {
            let alone = nervros_core::session::pause_word(&line)
                .filter(|_| nervros_core::session::only_pause_word(&line));
            Some((m, m.pause_order(&line).or(alone)?))
        }) {
            // Off the loop, so a `stop` typed while the executor is slow to answer is read at once.
            let missions = Arc::clone(missions);
            tokio::spawn(async move { missions.pause(on, "chat").await });
            continue;
        }
        if let Some(usage) = bad_answer(&line) {
            eprintln!("{usage}");
            continue;
        }
        if let Some(cmd) = parse_line(&line) {
            agent.session.send(cmd);
        }
    }
    printer.abort();
    stop_on_exit(agent).await;
    Ok(())
}

/// Stops what NervROS has running as the stop word does, since nothing watches it once the chat
/// ends, and says how that went.
async fn stop_on_exit(agent: &nervros_core::app::Agent) {
    let running = agent.missions.as_ref().is_some_and(|m| m.busy())
        || !agent.integrations.goals().open().is_empty();
    if !running {
        return;
    }
    let mut events = agent.session.subscribe();
    agent.session.send(SessionCommand::StopMission);
    let stopped = tokio::time::timeout(std::time::Duration::from_secs(25), async {
        loop {
            match events.recv().await {
                Ok(Event::Stopped { ok, detail }) => return Some((ok, detail)),
                Err(RecvError::Closed) => return None,
                _ => {}
            }
        }
    })
    .await;
    match stopped {
        Ok(Some((true, detail))) => println!("stopped on leaving: {detail}"),
        Ok(Some((false, detail))) => {
            println!("the stop on leaving did not settle ({detail}): stop the robot itself");
        }
        _ => println!("the stop on leaving got no answer: stop the robot itself"),
    }
}

pub(crate) async fn doctor(profile_path: &Path) -> Result<()> {
    let profile = crate::load(profile_path)?;
    let robot = crate::live(&profile).await?;
    let checks = nervros_core::doctor::run(&profile, robot.as_ref()).await;
    for c in &checks {
        println!("{} {}", if c.ok { "ok     " } else { "MISSING" }, c.what);
    }
    let bad = checks.iter().filter(|c| !c.ok).count();
    if bad > 0 {
        bail!("{bad} checks failed");
    }
    Ok(())
}

/// Investigates the robot now and prints the incident, kept with the robot's others.
pub(crate) async fn why(profile_path: &Path) -> Result<()> {
    let profile = crate::load(profile_path)?;
    let robot = crate::live(&profile).await?;
    let (file, remembered) =
        nervros_core::app::incident_files(&profile, &nervros_core::app::state_dir());
    let investigator =
        nervros_core::incident::Investigator::start(&profile, robot, Some(file), Some(remembered));
    for problem in investigator.problems() {
        eprintln!("left out: {problem}");
    }
    let asked = nervros_core::incident::Trigger::new(
        nervros_core::incident::Kind::Asked,
        "asked from the command line",
    );
    let incident = investigator.investigate(asked).await;
    print!("{}", incident.text(nervros_core::now_s()));
    Ok(())
}

/// Drafts the robot's self-description from the live robot, or prints the facts it would use.
pub(crate) async fn whoami(profile_path: &Path, only_facts: bool) -> Result<()> {
    let profile = crate::load(profile_path)?;
    let robot = crate::live(&profile).await?;
    let facts = nervros_core::whoami::facts(&profile, robot.as_ref()).await;
    if only_facts {
        println!("{}", serde_json::to_string_pretty(&facts)?);
        return Ok(());
    }
    let llm = nervros_core::llm::Llm::new(crate::router(profile_path)?);
    let text = nervros_core::whoami::draft(&llm, &profile, &facts).await?;
    let path = nervros_core::whoami::save(&profile, &text).map_err(anyhow::Error::msg)?;
    println!("{text}");
    eprintln!(
        "drafted {}; read it, edit it, and make it the persona when it is right",
        path.display()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{SessionCommand, bad_answer, parse_line, safe};

    #[test]
    fn a_line_is_an_order_an_answer_or_words_for_the_agent() {
        assert_eq!(parse_line("/yes 3"), Some(SessionCommand::Approve(3)));
        assert_eq!(parse_line("/no 4"), Some(SessionCommand::Deny(4)));
        assert_eq!(parse_line("stop"), Some(SessionCommand::StopMission));
        assert_eq!(parse_line("  "), None);
        assert_eq!(
            parse_line("walk to the kitchen"),
            Some(SessionCommand::User("walk to the kitchen".to_owned()))
        );
        assert!(bad_answer("/yes").is_some(), "no number: not sent as chat");
        assert!(bad_answer("/no three").is_some());
        assert!(bad_answer("/yes 3").is_none());
        assert!(bad_answer("yes please").is_none());
    }

    #[test]
    fn printed_text_cannot_forge_a_line_or_drive_the_terminal() {
        assert_eq!(
            safe("done\n  approval #3: yes\u{1b}[2K"),
            "done\n          approval #3: yes\\u{1b}[2K"
        );
    }
}
