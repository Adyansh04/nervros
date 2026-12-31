//! Running a mission: launching it on the executor, watching it, and keeping how it went.

use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant, SystemTime};

use nervros_ros::{Goal, GoalResult, RobotPort, RosError};
use serde_json::{Value, json};
use tracing::Instrument as _;

use super::check::{Judged, Observed, Work};
use super::ledger::{MissionRecord, StepRecord};
use super::measured::Measuring;
use super::plan::{Author as By, Compiled, PlannedStep, arg};
use super::report::Evidence;
use super::rules::Forbidden;
use super::{
    Claim, EXECUTE, Fault, LIVENESS, LOST_AFTER, MissionConfig, Missions, Outcome, Running,
    SERVICE_TIMEOUT, STATE, STATE_FRESH, STATUSES, camera, check, goals, history, inbox, ledger,
};
use crate::lock;
use crate::session::{Command, Event};
use crate::tools::{Status, ToolOutcome};

/// How long stopping a lost mission waits on its goal's cancel, and then on `StopAll`.
const LOST_STOP: Duration = Duration::from_secs(5);
/// How long the executor's state is waited for.
const STATE_WAIT: Duration = Duration::from_secs(1);
/// What the executor may take past its deadman's time to stop a mission and to say so.
const DEADMAN_MARGIN: Duration = Duration::from_millis(1500);

impl Missions {
    /// Runs an approved plan, unless a mission runs or this one just failed the same way.
    pub(super) async fn run(self: &Arc<Self>, args: &Value) -> ToolOutcome {
        let mut compiled = match self.find(args["hash"].as_str().unwrap_or_default()) {
            Ok(c) => c,
            Err(e) => return ToolOutcome::refused(e),
        };
        if let Some(r) = lock(&self.running).as_ref() {
            return ToolOutcome::refused(format!(
                "mission {} is still running; wait for its report or stop it",
                r.id
            ));
        }
        // The operator's own "Run again" is theirs to make; only the model's goes back.
        let by = if args["by"] == "operator" {
            By::Operator
        } else {
            By::Model
        };
        if by == By::Model
            && let Some(refusal) = self.unchanged(&compiled.sha256)
        {
            return refusal;
        }
        let goal = match self.goal_of(args) {
            Ok(goal) => goal,
            Err(e) => return ToolOutcome::refused(e),
        };
        let steps: Vec<String> = compiled
            .steps
            .iter()
            .map(|s| format!("{} {}", s.id, s.summary))
            .collect();
        let message = if by == By::Operator {
            // An edit in the window keeps the model's name for the plan, so the mission is named by
            // the steps that run, here and in its report.
            let steps = steps.join("; ");
            compiled.plan.intent = format!("the operator's steps: {steps}");
            format!(
                "the operator set these steps themselves, in place of any you planned: {steps}. The \
                 mission is running; a report follows when it ends. Tell the operator it started, \
                 saying what these steps do, not what was first asked for."
            )
        } else if compiled.answers.is_empty() {
            "the mission is running; a report follows when it ends. Tell the operator it started."
                .to_owned()
        } else {
            format!(
                "what nobody had said was settled first ({}), and the plan was changed to that: \
                 what runs is in `steps`. A report follows when it ends. Tell the operator it \
                 started, by those steps.",
                compiled.answers.join("; ")
            )
        };
        let mut data = json!({});
        if !compiled.answers.is_empty() {
            data["steps"] = json!(steps);
        }
        match self.launch(compiled, Reported::ToModel, goal).await {
            Ok(id) => {
                data["mission_id"] = json!(id);
                ToolOutcome {
                    status: Status::Accepted,
                    data,
                    message,
                    images: Vec::new(),
                    sight: None,
                }
            }
            Err(e) => ToolOutcome::failed(e),
        }
    }

    /// The goal that a run given `args` serves, when they name one; an error when no such goal is
    /// active.
    pub(super) fn goal_of(&self, args: &Value) -> Result<Option<u32>, String> {
        let Some(n) = args["goal"].as_u64() else {
            return Ok(None);
        };
        let active = |g: &u32| self.goals.get().is_some_and(|goals| goals.active(*g));
        match u32::try_from(n).ok().filter(active) {
            Some(goal) => Ok(Some(goal)),
            None => Err(format!(
                "no active goal {n}; list the goals, or run it without `goal`"
            )),
        }
    }

    /// Sends a checked plan to the executor and watches it; its id. The slot is claimed before the
    /// goal goes out, so two launches at once cannot both pass. `for_goal` is the operator's goal
    /// it works toward, counted when it ends.
    pub(super) async fn launch(
        self: &Arc<Self>,
        mut compiled: Compiled,
        reported: Reported,
        for_goal: Option<u32>,
    ) -> Result<String, String> {
        // Run by its hash or on a schedule, a plan was checked when it was made: a zone or a rule
        // may have been added since, and a straight walk starts from where the robot stands now.
        compiled.forbidden = self.still_clear(&compiled).await?;
        self.same_skills(&compiled).await?;
        // The executor stops a mission whose agent goes quiet only if it hears the agent at all.
        if self.config.heartbeat.is_some() && lock(&self.heartbeat).is_none() {
            return Err(
                "the executor's deadman hears no heartbeat from NervROS yet, so no mission starts: \
                 try again in a moment"
                    .to_owned(),
            );
        }
        let id = uuid::Uuid::now_v7().to_string();
        {
            let mut running = lock(&self.running);
            if let Some(r) = running.as_ref() {
                return Err(format!(
                    "mission {} is still running; wait for its report or stop it",
                    r.id
                ));
            }
            *running = Some(Running {
                id: id.clone(),
                cancel: None,
            });
        }
        let mut claim = Claim {
            missions: self,
            id: id.clone(),
            kept: false,
        };
        // Held until the mission ends; run_mission itself takes none, as it returns at once.
        let held = match self.guard.get() {
            Some(guard) => Some(
                guard
                    .lock(&crate::tools::Resource::ALL)
                    .map_err(|busy| busy.message)?,
            ),
            None => None,
        };
        let goal = json!({
            "mission_id": id,
            "tree_xml": compiled.xml,
            "tree_sha256": compiled.sha256,
            "max_duration_s": 0.0,
            // A mission that asked for a deadman with no beats coming would be stopped at once.
            "heartbeat_timeout_s": if lock(&self.heartbeat).is_some() {
                self.config.heartbeat_timeout_s
            } else {
                0.0
            },
            "heartbeat_client": self.client,
            // The executor turns it away once its skills differ from those it was approved with.
            "catalog_version": compiled.catalog_version,
            "mode": 0
        });
        let goal = self
            .robot
            .send_goal(&self.config.execute, EXECUTE, goal, SERVICE_TIMEOUT)
            .await
            .map_err(|e| format!("the executor did not start the mission: {e}"))?;
        claim.kept = true;
        self.started(&id, &compiled, goal.canceller());
        let before = self
            .vision
            .get()
            .map(camera::Vision::frames)
            .unwrap_or_default();
        let span = crate::telemetry::job("mission", &id, &compiled.plan.intent);
        // What the operator asked for this mission: they may say more while it runs.
        let request = self.request();
        let started_s = crate::now_s();
        let began_s = self.robot.ros_now_s();
        // Kept as running, so a NervROS that stops now leaves a record the next one settles. Not
        // awaited here: from the goal on nothing may cancel this launch before `watch` holds the
        // slot. `watch` waits for it, so the end's record cannot be overtaken by this one.
        let running = MissionRecord {
            id: id.clone(),
            hash: compiled.sha256.clone(),
            intent: compiled.plan.intent.clone(),
            request: request.clone(),
            started: started_s,
            ended: started_s,
            outcome: "running".to_owned(),
            plan: json!(compiled.plan.steps),
            ..MissionRecord::default()
        };
        let launched = self.keep(running);
        let drafts = self.drafts.snapshot();
        tokio::spawn(
            Arc::clone(self)
                .watch(
                    id.clone(),
                    compiled,
                    goal,
                    (before, held, drafts),
                    (request, reported, for_goal),
                    (started_s, began_s, launched),
                )
                .instrument(span),
        );
        Ok(id)
    }

    /// Notes that the executor took mission `id`, which `cancel` cancels, and tells it.
    fn started(&self, id: &str, compiled: &Compiled, cancel: nervros_ros::CancelFn) {
        if let Some(r) = lock(&self.running).as_mut().filter(|r| r.id == id) {
            r.cancel = Some(cancel);
        }
        self.deals_with(compiled);
        self.emit(Event::MissionStarted {
            id: id.to_owned(),
            hash: compiled.sha256.clone(),
        });
    }

    /// Runs a plan a schedule's approval covers: it repeats on purpose, so the guard against an
    /// unchanged rerun does not apply; `label` names the run in its report.
    ///
    /// # Errors
    ///
    /// A mission is running, or the executor did not start it.
    pub async fn run_scheduled(
        self: &Arc<Self>,
        mut compiled: Compiled,
        label: &str,
    ) -> Result<String, String> {
        if let Some(r) = lock(&self.running).as_ref() {
            return Err(format!("mission {} was still running", r.id));
        }
        compiled.plan.intent = label.to_owned();
        self.launch(compiled, Reported::OfSchedule, None).await
    }

    /// Checks a plan for a schedule: its hash, and its steps as the operator reads them.
    ///
    /// # Errors
    ///
    /// The plan's problems, as the tool's outcome.
    pub async fn check(
        &self,
        intent: &str,
        steps: &Value,
    ) -> Result<(String, usize, f64), ToolOutcome> {
        let out = self
            .plan(json!({"intent": intent, "steps": steps}), By::Model)
            .await;
        if out.status != Status::Succeeded {
            return Err(out);
        }
        Ok((
            out.data["hash"].as_str().unwrap_or_default().to_owned(),
            out.data["steps"].as_array().map_or(0, Vec::len),
            out.data["worst_case_s"].as_f64().unwrap_or(0.0),
        ))
    }

    /// Follows mission `id` to its end, then keeps it in the ledger and reports to the model. It
    /// started at `started_s` on the wall's clock, for the ledger, and at `began_s` on the
    /// robot's, for what the world model saw since.
    async fn watch(
        self: Arc<Self>,
        id: String,
        compiled: Compiled,
        goal: Goal,
        (before, held, drafts): (
            camera::Frames,
            Option<crate::guard::ResourceLock>,
            std::collections::BTreeMap<String, Value>,
        ),
        (request, reported, for_goal): (String, Reported, Option<u32>),
        (started_s, began_s, launched): (f64, f64, Option<tokio::task::JoinHandle<()>>),
    ) {
        let started = Instant::now();
        // What the operator corrects is corrected in a plan of their request.
        let corrected = match reported {
            Reported::ToModel => self.corrected(&compiled).await,
            Reported::OfSchedule | Reported::ToJob => Vec::new(),
        };
        let mut times = StepTimes::default();
        let mut measuring = Measuring::default();
        let result = self
            .outcome_of(&id, goal, (&mut times, &mut measuring), &compiled)
            .await;
        let unjudged = times.unjudged(&compiled);
        let outputs = outputs_of(&result);
        let ended = summarise(result, started.elapsed().as_secs_f64());
        let cut = ended.outcome == Outcome::Canceled;
        let steps: Vec<StepRecord> = compiled
            .steps
            .iter()
            .map(|s| times.record(s, &ended.step, &ended.reason, cut))
            .collect();
        let passed_over = passed_over(&compiled, &steps, &ended.step);
        let failed = failed_ids(&compiled, &steps);
        let found = said_found(&outputs, &failed);
        let measured = self.measured_at(&compiled, &ended, measuring).await;
        drop(held);
        self.release(&id);
        tracing::Span::current().record("nervros.outcome", ended.outcome.as_str());
        // The guard against rerunning a plan unchanged is the model's: a job's look that saw
        // nothing does not stand against the model's own plan.
        if reported == Reported::ToModel {
            *lock(&self.last) = Some((compiled.sha256.clone(), ended.how()));
            if ended.outcome == Outcome::Success {
                self.succeeded.store(true, Ordering::SeqCst);
            }
        }
        self.emit(Event::MissionFinished {
            id: id.clone(),
            outcome: ended.outcome,
            failed_step: ended.step.clone(),
            reason: ended.reason.clone(),
            measured: measured.clone(),
            elapsed_s: ended.elapsed_s,
            outputs,
            by_job: reported == Reported::ToJob,
            fault: ended.fault,
        });
        if let Some(launched) = launched {
            let _ = launched.await;
        }
        let kept = self.keep(MissionRecord {
            id: id.clone(),
            hash: compiled.sha256.clone(),
            intent: compiled.plan.intent.clone(),
            request,
            started: started_s,
            ended: crate::now_s(),
            outcome: ended.outcome.as_str().to_owned(),
            failed_step: ended.step.clone(),
            reason: ended.reason.clone(),
            steps,
            plan: json!(compiled.plan.steps),
            fault: ended
                .fault
                .map_or_else(String::new, |f| f.as_str().to_owned()),
        });
        // A taught skill is judged on its runs, this one included.
        if let Some(kept) = kept {
            let _ = kept.await;
        }
        if ended.fault.is_none() {
            self.settle_taught(&compiled, ended.outcome, (&ended.step, &failed), &drafts)
                .await;
        }
        // A job hears its mission end from the event; only the model is sent a report.
        if reported != Reported::ToJob {
            let evidence = (before, found, passed_over, unjudged, measured, began_s);
            let asked = reported == Reported::ToModel;
            self.tell_model(&id, &compiled, &ended, evidence, (for_goal, asked))
                .await;
        }
        if ended.outcome == Outcome::Success && !corrected.is_empty() {
            self.learn_from(corrected).await;
        }
    }

    /// The table of what was measured over the step a mission failed at; empty for any other end.
    async fn measured_at(
        &self,
        compiled: &Compiled,
        ended: &Ended,
        measuring: Measuring,
    ) -> Vec<String> {
        let failed = matches!(ended.outcome, Outcome::Failure | Outcome::Timeout);
        if !failed || ended.fault.is_some() || self.unmeasured.load(Ordering::Relaxed) {
            return Vec::new();
        }
        let Some(step) = compiled.steps.iter().find(|s| s.id == ended.step) else {
            return Vec::new();
        };
        let Some(measured) = measuring.of(&step.id).await else {
            return Vec::new();
        };
        let now = self.observe().await;
        let before = lock(&self.run_failures).clone();
        measured.table(step, ended, &now, &before)
    }

    /// Finds out what the model needs to know of a mission that ended, and sends it the report.
    async fn tell_model(
        self: &Arc<Self>,
        id: &str,
        compiled: &Compiled,
        ended: &Ended,
        (before, found, passed_over, unjudged, measured, began_s): (
            camera::Frames,
            Vec<String>,
            Vec<String>,
            Vec<String>,
            Vec<String>,
            f64,
        ),
        (for_goal, asked): (Option<u32>, bool),
    ) {
        let seen = self.observe_for(&compiled.goal).await;
        // What happened to what the failed step was about: often it was moved, not missed. The
        // robot's own missions with it say so where the world model cannot tell which it is.
        let failed = compiled
            .steps
            .iter()
            .find(|s| s.id == ended.step && ended.outcome != Outcome::Success);
        let object = failed
            .and_then(|s| check::step_object(s, &seen))
            .and_then(|o| o["id"].as_str());
        let story = async {
            match object {
                Some(id) => self.object_story(id).await,
                None => Vec::new(),
            }
        };
        let moves = async {
            match failed.and_then(|s| arg(&s.args, "object_id")) {
                Some(id) => history::moves_of(self, id).await,
                None => Vec::new(),
            }
        };
        let (story, moves, changes) =
            tokio::join!(story, moves, self.world_changes(compiled, began_s));
        let camera = match self
            .vision
            .get()
            .filter(|_| ended.outcome == Outcome::Success)
        {
            Some(vision) => {
                let verdicts = check::check(&compiled.goal, &seen, began_s);
                vision.check(&verdicts, &seen, &before).await
            }
            None => camera::Checked::default(),
        };
        if let Some(image) = &camera.image {
            self.emit(image.into());
        }
        let evidence = Evidence {
            seen: &seen,
            story: &story,
            moves: &moves,
            camera: &camera.lines,
            found: &found,
            passed_over: &passed_over,
            unjudged: &unjudged,
            measured: &measured,
            changes: &changes,
            began_s,
            asked,
        };
        let mut report = self.report(id, compiled, ended, &evidence);
        report.push_str(&self.settle_goals(id, ended, &seen, for_goal).await);
        if let Some(s) = self.session.get() {
            s.send(Command::Report(report));
        }
        self.propose_fix(id, compiled, ended, &seen, &measured);
        let failed =
            ended.fault.is_none() && matches!(ended.outcome, Outcome::Failure | Outcome::Timeout);
        if asked && failed && lock(&self.run_failures).len() > self.config.max_replans as usize {
            self.ask_what_now(ended);
        }
    }

    /// After a step failed again on a fair run, asks the inbox for a fix, off the report's way:
    /// one failure may be bad luck, and a fault is no failure of the step.
    fn propose_fix(
        self: &Arc<Self>,
        id: &str,
        compiled: &Compiled,
        ended: &Ended,
        seen: &Observed,
        measured: &[String],
    ) {
        let (Some(inbox), Some(ledger)) = (self.inbox.get().cloned(), self.ledger.get().cloned())
        else {
            return;
        };
        if ended.fault.is_some() || !matches!(ended.outcome, Outcome::Failure | Outcome::Timeout) {
            return;
        }
        let Some(step) = compiled.steps.iter().find(|s| s.id == ended.step) else {
            return;
        };
        let target = ledger::target_of(&step.args);
        if !inbox.wanted(&step.skill, &target) {
            return;
        }
        let failure = inbox::Failure {
            mission: id.to_owned(),
            intent: compiled.plan.intent.clone(),
            skill: step.skill.clone(),
            target,
            step: format!("{} {}", step.id, step.summary),
            reason: ended.reason.clone(),
            track: ledger::Track {
                runs: 0,
                succeeded: 0,
                typical_s: None,
                last_failure: None,
            },
            does: lock(&self.catalog)
                .as_deref()
                .and_then(|c| c.skill(&step.skill))
                .map_or_else(String::new, |s| s.description.clone()),
            facts: if measured.is_empty() {
                check::last_seen(step, seen).into_iter().collect()
            } else {
                measured.to_vec()
            },
        };
        let me = Arc::clone(self);
        tokio::spawn(async move {
            let key = (failure.skill.clone(), failure.target.clone());
            let track = tokio::task::spawn_blocking(move || ledger.track(&key.0, &key.1))
                .await
                .ok()
                .and_then(Result::ok)
                .flatten();
            // Twice, and a third of its runs at least: a pattern, not bad luck.
            let failing = |t: &ledger::Track| t.runs - t.succeeded;
            let Some(track) = track.filter(|t| failing(t) >= 2 && failing(t) * 3 >= t.runs) else {
                return;
            };
            let Some(proposal) = inbox.propose(&inbox::Failure { track, ..failure }).await else {
                return;
            };
            // The model hears only that one waits: its words come from the world and a model,
            // and are the operator's to read, not instructions for the next turn.
            if let Some(s) = me.session.get() {
                s.send(Command::Note(format!(
                    "proposed fix {} waits for the operator in the Agent tab",
                    proposal.id
                )));
            }
            me.emit(Event::Notice {
                text: format!(
                    "a proposed fix waits for you in the Agent tab. {}",
                    proposal.summary()
                ),
            });
        });
    }

    /// Counts mission `id` for `for_goal`, the goal it worked toward, judges every goal, and says
    /// where the open ones and the ones that just ended stand, as the report's closing lines.
    async fn settle_goals(
        &self,
        id: &str,
        ended: &Ended,
        seen: &Observed,
        for_goal: Option<u32>,
    ) -> String {
        let Some(goals) = self.goals.get().map(Arc::clone) else {
            return String::new();
        };
        // After a stop or a fault, or once the request failed too often, the report says not to
        // run again: its goals wait for the operator too.
        let may_go_on = ended.fault.is_none()
            && ended.outcome != Outcome::Canceled
            && lock(&self.run_failures).len() <= self.replans();
        let (id, counted, seen) = (id.to_owned(), ended.fault.is_none(), seen.clone());
        // Both write the goals file.
        let settled = tokio::task::spawn_blocking(move || {
            if let Some(goal) = for_goal {
                goals.ran(goal, &id, counted);
            }
            goals.settle(&seen, SystemTime::now())
        })
        .await
        .unwrap_or_default();
        goals::report_lines(&settled, may_go_on)
    }

    /// Judges the goals as the robot stands at start, and tells the operator of the open ones and
    /// of any that ended while NervROS was not running.
    pub(super) async fn settle_goals_at_start(&self) {
        let Some(goals) = self.goals.get() else {
            return;
        };
        if goals.all().is_empty() {
            return;
        }
        let seen = self.observe().await;
        let goals = Arc::clone(goals);
        let settled = tokio::task::spawn_blocking(move || goals.settle(&seen, SystemTime::now()))
            .await
            .unwrap_or_default();
        let lines = goals::report_lines(&settled, false);
        if !lines.is_empty() {
            self.emit(Event::Notice {
                text: lines.trim().to_owned(),
            });
        }
    }

    /// How mission `id` ends: its result, or an error once the executor no longer says it runs it.
    /// Its steps' progress goes out as it comes, into `times` too.
    async fn outcome_of(
        self: &Arc<Self>,
        id: &str,
        goal: Goal,
        (times, measuring): (&mut StepTimes, &mut Measuring),
        compiled: &Compiled,
    ) -> Result<GoalResult, RosError> {
        let cancel = goal.canceller();
        let Goal {
            mut feedback,
            result,
            ..
        } = goal;
        tokio::pin!(result);
        let mut alive = tokio::time::interval(LIVENESS);
        alive.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        alive.tick().await;
        let mut unheard = 0;
        let mut paused = false;
        // The executor's run as it ran the mission: a new one says it restarted, and the mission
        // with it.
        let mut boot = None;
        let mut restarted = false;
        // The checkpoints being judged, beside the loop: a look can take seconds.
        let mut judging = tokio::task::JoinSet::new();
        // A zone drawn while it runs is checked against the steps still to come.
        let mut zones = self
            .guard
            .get()
            .and_then(|g| g.zones())
            .map(|z| z.changes());
        let result = loop {
            tokio::select! {
                Some(()) = changed(zones.as_mut()) => {
                    let left = times.left_of(compiled);
                    if let Some(why) = self.fenced_now(&left).await {
                        self.end_for(id, &why, &cancel).await;
                    }
                }
                Some(fb) = feedback.recv() => {
                    if fb["paused"].as_bool().unwrap_or(false) != paused {
                        paused = !paused;
                        times.pause(paused, fb["elapsed_s"].as_f64().unwrap_or(0.0));
                        self.paused.store(paused, Ordering::SeqCst);
                        self.emit(Event::MissionPaused { id: id.to_owned(), paused });
                    }
                    let turned = self.progress(id, &fb, times);
                    if let Some(why) = forbidden_at(crate::now_s(), &compiled.forbidden, &turned) {
                        self.end_for(id, why, &cancel).await;
                    }
                    measuring.follow(self, compiled, &turned);
                    self.judge_steps(id, &fb, compiled, times, &mut judging);
                }
                Some(judged) = judging.join_next(), if !judging.is_empty() => {
                    self.note_judged(id, judged, times);
                }
                r = &mut result => {
                    break r
                        .map_err(|_| RosError::Middleware("the goal was dropped".into()))
                        .and_then(|r| r);
                }
                _ = alive.tick() => {
                    let state = self.executor_state().await;
                    let runs = state.as_ref().is_some_and(|s| s["mission_id"].as_str() == Some(id));
                    let now = state.as_ref().and_then(boot_of);
                    if boot.as_ref().zip(now.as_ref()).is_some_and(|(was, is)| was != is) {
                        restarted = true;
                        break Err(RosError::Middleware(
                            "the executor restarted, and the mission with it".into(),
                        ));
                    }
                    if runs {
                        boot = boot.or(now);
                    }
                    unheard = if runs { 0 } else { unheard + 1 };
                    if unheard >= LOST_AFTER {
                        break Err(RosError::Middleware(format!(
                            "the executor has not said it runs this mission for {} s: it may have \
                             restarted, or the link to it is down",
                            LIVENESS.as_secs() * u64::from(LOST_AFTER)
                        )));
                    }
                }
            }
        };
        self.paused.store(false, Ordering::SeqCst);
        self.pause_asked.store(false, Ordering::SeqCst);
        // Unheard of is not ended: the mission may still drive the robot once its locks are free.
        // One the executor never took, or that restarted with it, runs nowhere.
        if !restarted
            && result
                .as_ref()
                .is_err_and(|e| !matches!(e, RosError::Rejected(_)))
        {
            self.stop_lost(id, &cancel).await;
        }
        // The executor's last word on the steps can come just behind its result.
        while let Ok(Some(fb)) =
            tokio::time::timeout(Duration::from_millis(50), feedback.recv()).await
        {
            let _ = self.progress(id, &fb, times);
        }
        // The answer that ended the mission can come back just behind its result too.
        while let Ok(Some(judged)) =
            tokio::time::timeout(Duration::from_millis(50), judging.join_next()).await
        {
            self.note_judged(id, judged, times);
        }
        result
    }

    /// Judges, beside the mission, the steps whose checkpoints `fb` says have begun to wait.
    fn judge_steps(
        self: &Arc<Self>,
        id: &str,
        fb: &Value,
        compiled: &Compiled,
        times: &StepTimes,
        judging: &mut tokio::task::JoinSet<(String, Judged)>,
    ) {
        let catalog = lock(&self.catalog).clone();
        for step in asked_about(fb, compiled) {
            let next = catalog
                .as_deref()
                .and_then(|c| super::reach::used_from(&compiled.steps, &step.id, c))
                .cloned();
            judging.spawn(Arc::clone(self).answer_checkpoint(
                id.to_owned(),
                (step.clone(), next),
                handed_on(&fb["outputs_json"]),
                times.began_at(&step.id),
            ));
        }
    }

    /// Keeps a step's verdict and tells it.
    fn note_judged(
        &self,
        id: &str,
        judged: Result<(String, Judged), tokio::task::JoinError>,
        times: &mut StepTimes,
    ) {
        let (step, judged) = match judged {
            Ok(judged) => judged,
            Err(e) => {
                tracing::error!(error = %e, "judging a step failed");
                return;
            }
        };
        times.judged.insert(step.clone(), judged.clone());
        self.emit(Event::StepJudged {
            id: id.to_owned(),
            step,
            judged,
        });
    }

    /// Cancels mission `id`, which a zone or a rule no longer lets go on, and tells the operator
    /// why.
    async fn end_for(&self, id: &str, why: &str, cancel: &nervros_ros::CancelFn) {
        self.emit(Event::Notice {
            text: format!("Mission {id} is stopped: {why}"),
        });
        if !matches!(tokio::time::timeout(LOST_STOP, cancel()).await, Ok(Ok(()))) {
            tracing::warn!(mission = %id, "a mission that may not go on did not take its cancel");
        }
    }

    /// Stops mission `id`, which the executor may still run though NervROS lost track of it: its
    /// goal is cancelled and the executor told to stop everything.
    async fn stop_lost(&self, id: &str, cancel: &nervros_ros::CancelFn) {
        if !matches!(tokio::time::timeout(LOST_STOP, cancel()).await, Ok(Ok(()))) {
            tracing::warn!(mission = %id, "the lost mission's goal was not cancelled");
        }
        let stopped = self
            .robot
            .call(
                &self.config.stop,
                "nervros_interfaces/srv/StopAll",
                json!({"reason": format!("NervROS lost track of mission {id}")}),
                LOST_STOP,
            )
            .await;
        if let Err(e) = stopped {
            tracing::warn!(mission = %id, error = %e, "the executor was not told to stop a lost mission");
        }
    }

    /// Writes a finished mission to the ledger, off the async threads; the write, to wait for.
    fn keep(&self, record: MissionRecord) -> Option<tokio::task::JoinHandle<()>> {
        let ledger = self.ledger.get().cloned()?;
        Some(tokio::task::spawn_blocking(move || {
            if let Err(e) = ledger.record(&record) {
                tracing::warn!(error = %e, mission = %record.id, "the mission was not recorded");
            }
        }))
    }

    /// Settles the missions an earlier NervROS left running: the executor's deadman stopped each,
    /// so they are kept as interrupted, and none is followed again. One the executor still runs,
    /// as with no deadman, is left running; `say_orphan` tells the operator of it.
    pub(super) async fn settle_interrupted(&self) {
        let Some(ledger) = self.ledger.get().cloned() else {
            return;
        };
        // Unread is not idle: a mission the executor still runs would be recorded as cut short.
        let config = &self.config;
        let Some(state) = settled_state(self.robot.as_ref(), config, STATE_WAIT).await else {
            tracing::info!(
                "the executor's state is not known yet: the missions left running stay open"
            );
            return;
        };
        let still = state["mission_id"]
            .as_str()
            .filter(|m| !m.is_empty())
            .map(str::to_owned);
        let marked =
            match tokio::task::spawn_blocking(move || ledger.interrupted(still.as_deref())).await {
                Ok(Ok(marked)) => marked,
                Ok(Err(e)) => {
                    tracing::warn!(error = %e, "the missions left running were not settled");
                    return;
                }
                Err(_) => return,
            };
        for m in marked {
            let text = format!(
                "Mission {} ({}) was cut short when NervROS stopped",
                m.id, m.intent
            );
            // The model hears it with the operator's next words, or it answers from nothing.
            if let Some(s) = self.session.get() {
                s.send(Command::Note(text.clone()));
            }
            self.emit(Event::Notice { text });
        }
    }

    /// Maps one feedback message's node events onto steps; what the steps themselves turned to.
    fn progress(
        &self,
        id: &str,
        feedback: &Value,
        times: &mut StepTimes,
    ) -> Vec<(String, &'static str)> {
        let mut turned = Vec::new();
        let elapsed = feedback["elapsed_s"].as_f64().unwrap_or(0.0);
        for e in feedback["events"].as_array().map_or(&[][..], Vec::as_slice) {
            let name = e["name"].as_str().unwrap_or_default();
            let path = e["path"].as_str().unwrap_or_default();
            let Some(step) = step_of(name).or_else(|| step_of(path)) else {
                continue;
            };
            let status = e["status"]
                .as_u64()
                .and_then(|s| STATUSES.get(usize::try_from(s).ok()?))
                .copied()
                .unwrap_or("unknown");
            // Finished nodes are reset to idle afterwards; that would hide how they ended.
            if status == "idle" {
                continue;
            }
            let node = if step_of(name).is_some() {
                times.note(&step, status, elapsed, self.robot.ros_now_s());
                turned.push((step.clone(), status));
                String::new()
            } else {
                name.to_owned()
            };
            self.emit(Event::MissionProgress {
                id: id.to_owned(),
                step,
                node,
                path: path.to_owned(),
                status: status.to_owned(),
                elapsed_s: elapsed,
            });
        }
        turned
    }

    /// The executor's state, if it sent one lately.
    pub(super) async fn executor_state(&self) -> Option<Value> {
        self.robot
            .latest_fresh(&self.config.state, STATE, STATE_WAIT, STATE_FRESH)
            .await
            .ok()
    }
}

/// The executor's state at start, waited for `wait`. While it runs a mission it is read again once
/// the executor's deadman has had its time: a mission no NervROS beats for is over by then.
pub(crate) async fn settled_state(
    robot: &dyn RobotPort,
    config: &MissionConfig,
    wait: Duration,
) -> Option<Value> {
    let read = || robot.latest_fresh(&config.state, STATE, wait, STATE_FRESH);
    let state = read().await.ok()?;
    let runs = state["mission_id"]
        .as_str()
        .is_some_and(|id| !id.is_empty());
    if !runs || config.heartbeat.is_none() {
        return Some(state);
    }
    tokio::time::sleep(Duration::from_secs_f64(config.heartbeat_timeout_s) + DEADMAN_MARGIN).await;
    read().await.ok()
}

/// Why a step that has just begun may not run at the hour of `now_s`, if it may not: the one before it
/// began in time and was left to end.
fn forbidden_at<'c>(
    now_s: f64,
    forbidden: &'c Forbidden,
    turned: &[(String, &'static str)],
) -> Option<&'c str> {
    turned
        .iter()
        .filter(|(_, status)| *status == "running")
        .filter_map(|(step, _)| forbidden.get(step))
        .flatten()
        .find(|(hours, _)| hours.hold(now_s))
        .map(|(_, why)| why.as_str())
}

/// The executor run a state comes from; none from an executor that does not say.
pub(super) fn boot_of(state: &Value) -> Option<String> {
    state["boot_id"]
        .as_str()
        .filter(|b| !b.is_empty())
        .map(str::to_owned)
}

/// Who hears how a mission ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Reported {
    /// The model, which answers the report.
    ToModel,
    /// The model too, of a mission a schedule ran: it is not what the operator asked for now, so
    /// neither its success nor its failure counts for that.
    OfSchedule,
    /// The job that ran it, which reports once it ends: a model answering each of a search's
    /// missions would spend its calls on what the job's own report says.
    ToJob,
}

/// What a mission's steps handed on, from the executor's `outputs_json`; none from an executor
/// that does not send it.
fn outputs_of(result: &Result<GoalResult, RosError>) -> serde_json::Map<String, Value> {
    result
        .as_ref()
        .map(|r| handed_on(&r.result["outputs_json"]))
        .unwrap_or_default()
}

/// What the steps handed on as the model reads it, `s1_target_id = O17` each. A step that `failed`
/// found nothing, whatever it had written by then.
fn said_found(outputs: &serde_json::Map<String, Value>, failed: &[String]) -> Vec<String> {
    let of_failed = |key: &str| {
        let mut rests = failed.iter().filter_map(|id| key.strip_prefix(id.as_str()));
        rests.any(|rest| rest.starts_with('_'))
    };
    let said = |(key, value): (&String, &Value)| {
        value
            .as_str()
            .map(|v| format!("{key} = {}", crate::tools::world_label(v)))
    };
    outputs
        .iter()
        .filter(|(key, _)| !of_failed(key))
        .filter_map(said)
        .collect()
}

/// The keys and values in an `outputs_json`; none where it holds none.
fn handed_on(outputs: &Value) -> serde_json::Map<String, Value> {
    outputs
        .as_str()
        .and_then(|text| serde_json::from_str(text).ok())
        .unwrap_or_default()
}

/// The steps whose checkpoints `feedback` says have begun to wait.
fn asked_about<'c>(
    feedback: &Value,
    compiled: &'c Compiled,
) -> impl Iterator<Item = &'c PlannedStep> {
    feedback["events"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|e| {
            e["status"]
                .as_u64()
                .and_then(|s| STATUSES.get(usize::try_from(s).ok()?))
                == Some(&"running")
        })
        .filter_map(|e| super::checkpoint::judged_by(e["name"].as_str()?))
        .filter_map(|id| compiled.steps.iter().find(|s| s.id == id))
        .collect::<Vec<_>>()
        .into_iter()
}

/// The ids of the steps that failed, those the mission went on past included: a draft taught
/// skill is not proven by a run of them.
fn failed_ids(compiled: &Compiled, steps: &[StepRecord]) -> Vec<String> {
    compiled
        .steps
        .iter()
        .zip(steps)
        .filter(|(_, r)| r.outcome == "failure")
        .map(|(s, _)| s.id.clone())
        .collect()
}

/// Steps that failed while the mission went on, such as a look that saw nothing: its success
/// alone would hide what they did not do.
fn passed_over(compiled: &Compiled, steps: &[StepRecord], failed: &str) -> Vec<String> {
    compiled
        .steps
        .iter()
        .zip(steps)
        .filter(|(s, r)| r.outcome == "failure" && s.id != failed)
        .map(|(s, _)| format!("{} {}", s.id, s.summary))
        .collect()
}

/// How a mission ended, from the executor's result.
pub(super) struct Ended {
    pub(super) outcome: Outcome,
    /// The step it failed or stopped at, or empty.
    pub(super) step: String,
    /// Why, in the executor's words.
    pub(super) reason: String,
    /// The stack's error code, such as `nav2:208`; empty for none.
    pub(super) code: String,
    pub(super) fault: Option<Fault>,
    /// How long it ran.
    pub(super) elapsed_s: f64,
}

impl Ended {
    /// How it went, in a few words, for the guard against an unchanged rerun.
    fn how(&self) -> String {
        match (self.outcome, self.fault) {
            (_, Some(_)) => format!("was cut short: {}", self.reason),
            (Outcome::Success, None) => "succeeded".to_owned(),
            (Outcome::Canceled, None) => "was stopped".to_owned(),
            _ => format!("failed at {}: {}", self.step, self.reason),
        }
    }
}

fn summarise(result: Result<GoalResult, RosError>, elapsed_s: f64) -> Ended {
    match result {
        Ok(r) => {
            let code = r.result["outcome"]
                .as_u64()
                .and_then(|c| usize::try_from(c).ok());
            let fallback = match r.status {
                nervros_ros::GoalStatus::Succeeded => Outcome::Success,
                nervros_ros::GoalStatus::Aborted => Outcome::Failure,
                nervros_ros::GoalStatus::Canceled => Outcome::Canceled,
                nervros_ros::GoalStatus::Unknown => Outcome::Error,
            };
            let outcome = code
                .and_then(|c| Outcome::BY_CODE.get(c))
                .copied()
                .unwrap_or(fallback);
            let text = |k: &str| r.result[k].as_str().unwrap_or_default().to_owned();
            // A rejection lists every problem in its diagnostics, and its failure reason holds the
            // first alone: the model fixes them all at once.
            let problems: Vec<String> = serde_json::from_str::<Value>(&text("diagnostics_json"))
                .ok()
                .and_then(|d| d.as_array().cloned())
                .unwrap_or_default()
                .iter()
                .filter_map(|d| d["message"].as_str().map(str::to_owned))
                .collect();
            let mut reason = if problems.len() > 1 {
                problems.join("; ")
            } else {
                text("failure_reason")
            };
            if reason.is_empty() {
                reason = text("diagnostics_json");
            }
            // A cause this NervROS does not know, or an executor error with none, is still no
            // test of the plan: it is the executor's, not the plan's.
            let cause = r.result["cause"].as_u64().unwrap_or(0);
            let fault = Fault::of_cause(cause).or_else(|| {
                (cause != 0 || outcome == Outcome::Error).then_some(Fault::ExecutorLost)
            });
            Ended {
                outcome,
                step: text("failed_step_id"),
                reason,
                code: text("failure_code"),
                fault,
                elapsed_s,
            }
        }
        Err(e) => Ended {
            outcome: Outcome::Error,
            step: String::new(),
            reason: e.to_string(),
            code: String::new(),
            fault: Some(Fault::ExecutorLost),
            elapsed_s,
        },
    }
}

/// Waits for the zones to change; never, without zones or once they are gone.
async fn changed(zones: Option<&mut tokio::sync::watch::Receiver<u64>>) -> Option<()> {
    match zones {
        Some(rx) => rx.changed().await.ok(),
        None => std::future::pending().await,
    }
}

/// When a step began, in seconds into the mission, and when and how it ended.
#[derive(Debug, Clone, Copy)]
struct StepTime {
    start: f64,
    /// The start on the robot's clock, s.
    began_s: f64,
    end: Option<(f64, &'static str)>,
}

/// Each step's [`StepTime`], from the executor's events, for the ledger; time spent paused is
/// no step's.
#[derive(Debug, Default)]
struct StepTimes {
    steps: std::collections::BTreeMap<String, StepTime>,
    /// What each step's checkpoint found, by step.
    judged: std::collections::BTreeMap<String, Judged>,
    /// Seconds paused so far, and since when it is paused now.
    paused: f64,
    paused_at: Option<f64>,
}

impl StepTimes {
    /// The steps of `compiled` that have not ended.
    fn left_of(&self, compiled: &Compiled) -> Vec<PlannedStep> {
        let steps = compiled.steps.iter();
        steps.filter(|s| !self.ended(&s.id)).cloned().collect()
    }

    /// Notes that the mission paused, or went on, `elapsed` seconds in.
    fn pause(&mut self, on: bool, elapsed: f64) {
        match (on, self.paused_at.take()) {
            (true, at) => self.paused_at = at.or(Some(elapsed)),
            (false, Some(at)) => self.paused += (elapsed - at).max(0.0),
            (false, None) => {}
        }
    }

    /// Whether `step` has ended, well or not.
    fn ended(&self, step: &str) -> bool {
        self.steps.get(step).is_some_and(|t| t.end.is_some())
    }

    /// When `step` began on the robot's clock, s; zero before it has.
    fn began_at(&self, step: &str) -> f64 {
        self.steps.get(step).map_or(0.0, |t| t.began_s)
    }

    /// What `step` left undone, when its checkpoint found that it had not done its work.
    fn not_done(&self, step: &str) -> Option<&str> {
        let judged = self.judged.get(step)?;
        (judged.work == Work::NotDone).then_some(judged.detail.as_str())
    }

    /// The steps that went on with nobody able to say whether they did their work, and why.
    fn unjudged(&self, compiled: &Compiled) -> Vec<String> {
        compiled
            .steps
            .iter()
            .filter_map(|s| Some((s, self.judged.get(&s.id)?)))
            .filter(|(_, judged)| judged.work == Work::Unknown)
            .map(|(s, judged)| {
                if judged.detail.is_empty() {
                    format!("{} {}", s.id, s.summary)
                } else {
                    format!("{} {} ({})", s.id, s.summary, judged.detail)
                }
            })
            .collect()
    }

    /// Notes a step event: its first one starts the step, a success or failure ends it. `now_s` is
    /// the robot's clock.
    fn note(&mut self, step: &str, status: &'static str, elapsed: f64, now_s: f64) {
        let elapsed = elapsed - self.paused;
        let time = self.steps.entry(step.to_owned()).or_insert(StepTime {
            start: elapsed,
            began_s: now_s,
            end: None,
        });
        if status == "running" && time.end.take().is_some() {
            time.began_s = now_s; // Another try.
        }
        if matches!(status, "success" | "failure") {
            time.end = Some((elapsed, status));
        }
    }

    /// A planned step as it went; `failed` is the step the mission failed at, with `reason`, or
    /// with `cut` the one a stop ended.
    fn record(&self, step: &PlannedStep, failed: &str, reason: &str, cut: bool) -> StepRecord {
        // A leaf a stop reaches fails, "stopped": the step it cut is not the skill's failure.
        let stopped = cut && step.id == failed;
        let (seconds, outcome) = match self.steps.get(&step.id) {
            Some(&StepTime {
                start,
                end: Some((end, status)),
                ..
            }) => (
                Some(end - start),
                match status {
                    _ if stopped => "stopped",
                    // Its skill succeeded and its checkpoint did not, also in one that may fail.
                    _ if step.id == failed || self.not_done(&step.id).is_some() => "failure",
                    status => status,
                },
            ),
            _ if stopped => (None, "stopped"),
            _ if step.id == failed => (None, "failure"),
            _ => (None, "skipped"),
        };
        StepRecord {
            id: step.id.clone(),
            skill: step.skill.clone(),
            target: ledger::target_of(&step.args),
            args: Value::Object(
                step.args
                    .iter()
                    .map(|a| (a.name.clone(), Value::String(a.value.clone())))
                    .collect(),
            ),
            seconds,
            outcome: outcome.to_owned(),
            // The mission's reason is the failed step's; an optional step that failed before it
            // has none of its own.
            reason: match outcome {
                "failure" | "stopped" if step.id == failed => reason.to_owned(),
                "failure" => self.not_done(&step.id).map_or_else(
                    || "failed; the mission went on".to_owned(),
                    |why| format!("did not do its work: {why}; the mission went on"),
                ),
                _ => String::new(),
            },
        }
    }
}

/// The `s<N>` a node name or path belongs to: the step subtrees are named `s<N>_<Skill>`.
pub(super) fn step_of(text: &str) -> Option<String> {
    text.split(['/', ':'])
        .filter_map(|seg| {
            let rest = seg.strip_prefix('s')?;
            let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
            (!digits.is_empty() && rest[digits.len()..].starts_with('_'))
                .then(|| format!("s{digits}"))
        })
        .next_back()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn time_spent_paused_is_no_steps() {
        let mut times = StepTimes::default();
        times.note("s1", "running", 1.0, 0.0);
        times.pause(true, 3.0);
        times.pause(false, 303.0);
        times.note("s1", "success", 304.0, 0.0);
        let s1 = &times.steps["s1"];
        let end = s1.end.map_or(f64::NAN, |(at, _)| at);
        assert!((end - s1.start - 3.0).abs() < 1e-9, "{s1:?}");
    }

    #[test]
    fn a_step_that_may_fail_and_did_not_do_its_work_is_not_called_done() {
        let step = PlannedStep {
            id: "s2".to_owned(),
            optional: true,
            ..PlannedStep::default()
        };
        let mut times = StepTimes::default();
        times.note("s2", "running", 1.0, 0.0);
        times.note("s2", "success", 2.0, 0.0);
        assert_eq!(times.record(&step, "", "", false).outcome, "success");
        let not_done = Judged {
            work: Work::NotDone,
            detail: "the left hand holds nothing".to_owned(),
            unseen: false,
        };
        times.judged.insert("s2".to_owned(), not_done);
        let record = times.record(&step, "", "", false);
        assert_eq!(record.outcome, "failure");
        assert_eq!(
            record.reason,
            "did not do its work: the left hand holds nothing; the mission went on"
        );
    }

    #[test]
    fn a_step_that_begins_in_its_forbidden_hours_is_stopped_and_one_under_way_is_not() {
        let hours = |from: u16, to: u16| serde_json::from_value(json!({"from": from, "to": to}));
        let now = jiff::Zoned::now();
        let minute = |plus: i32| {
            let of_day = i32::from(now.hour()) * 60 + i32::from(now.minute());
            u16::try_from((of_day + plus).rem_euclid(1440)).unwrap()
        };
        let forbidden = Forbidden::from([
            (
                "s2".to_owned(),
                vec![(hours(minute(-60), minute(60)).unwrap(), "rule 1".to_owned())],
            ),
            (
                "s3".to_owned(),
                vec![(hours(minute(60), minute(120)).unwrap(), "rule 2".to_owned())],
            ),
        ]);
        let why = |step: &str, status| {
            forbidden_at(crate::now_s(), &forbidden, &[(step.to_owned(), status)])
        };
        assert_eq!(why("s2", "running"), Some("rule 1"));
        assert_eq!(why("s2", "success"), None, "it began in time");
        assert_eq!(why("s3", "running"), None, "its hours are to come");
        assert_eq!(why("s1", "running"), None);
    }
}
