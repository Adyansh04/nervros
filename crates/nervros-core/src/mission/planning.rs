//! Planning: the catalog and the world a plan compiles against, the checks a plan passes, and what
//! the model is told when it fails.

use std::fmt::Write as _;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

use serde_json::{Value, json};

use super::catalog::Catalog;
use super::check::Observed;
use super::execution::boot_of;
use super::plan::{Author as By, Compiled, Plan, PlannedStep, Problem, Thing, World};
use super::rules::Forbidden;
use super::sanity::{Concern, Verdict};
use super::tool::{concern_line, questioned};
use super::{
    CATALOG_RETRY, CRITIC_TIMEOUT, KEPT_PLANS, MAX_PLAN_ATTEMPTS, MIN_HASH_PREFIX, Missions,
    PREVIEW_TIMEOUT, SERVICE_TIMEOUT, STATE, STATE_FRESH, WORLD_WAIT, advice, ledger, plan,
    preview, sanity,
};
use crate::integrations::spots;
use crate::lock;
use crate::session::Event;
use crate::text;
use crate::tools::{Status, ToolOutcome};

impl Missions {
    /// Asks the executor where a checked plan would take the robot, and tells the window: the
    /// approval card shows at once, and the picture follows when the planner has answered.
    pub(super) async fn preview(&self, hash: &str) {
        let Some(service) = &self.config.preview else {
            return;
        };
        let Ok(compiled) = self.find(hash) else {
            return;
        };
        let reply = self
            .robot
            .call(
                service,
                "nervros_interfaces/srv/PreviewMission",
                json!({"tree_xml": compiled.xml}),
                PREVIEW_TIMEOUT,
            )
            .await;
        // The service is optional: an executor without one leaves the card without a route,
        // which needs no word to the operator on every plan.
        if let Err(nervros_ros::RosError::Unavailable(service)) = &reply {
            tracing::debug!(%service, "no preview service");
            return;
        }
        match reply
            .map_err(|e| e.to_string())
            .and_then(|r| preview::parse(&r))
        {
            Ok(mut steps) => {
                self.pose_arms(&compiled, &mut steps).await;
                self.emit(Event::MissionPreview {
                    hash: compiled.sha256,
                    steps,
                });
            }
            // The card shows no route either way: the operator is told why.
            Err(why) => {
                tracing::info!(%why, "no preview of the plan");
                self.emit(Event::Notice {
                    text: format!("No route picture for \"{}\": {why}", compiled.plan.intent),
                });
            }
        }
    }

    /// Adds the joints of the arm to each step that leaves one at a named pose, as its catalog
    /// entry says (`arm_at(arm, pose)`), whoever runs the step.
    pub(super) async fn pose_arms(&self, compiled: &Compiled, steps: &mut [preview::PreviewStep]) {
        let (Some(arms), Some(catalog)) = (self.arms.get(), self.cached_catalog()) else {
            return;
        };
        for step in &compiled.steps {
            let poses = catalog.skill(&step.skill).is_some_and(|k| {
                k.effects
                    .iter()
                    .any(|e| e.replace(' ', "") == "arm_at(arm,pose)")
            });
            let arg = |name: &str| step.args.iter().find(|a| a.name == name);
            let (Some(arm), Some(pose)) = (arg("arm"), arg("pose")) else {
                continue;
            };
            let seen = steps.iter_mut().find(|s| s.id == step.id);
            if let Some(seen) = seen.filter(|_| poses)
                && let Some(joints) = arms.pose_joints(&arm.value, &pose.value).await
            {
                seen.joints = joints;
            }
        }
    }

    /// Why the robot cannot run a plan that walks now, from the executor's own state.
    async fn cannot_walk(&self, compiled: &Compiled, catalog: &Catalog) -> Option<String> {
        let walks = compiled.steps.iter().any(|s| {
            s.skill == "GoToPlace"
                || catalog
                    .skill(&s.skill)
                    .is_some_and(|k| k.resources.iter().any(|r| r == "base"))
        });
        if !walks {
            return None;
        }
        let state = self
            .robot
            .latest_fresh(
                &self.config.state,
                STATE,
                Duration::from_secs(1),
                STATE_FRESH,
            )
            .await
            .ok()?;
        if state["can_move"].as_bool() != Some(false) {
            return None;
        }
        let reason = state["cannot_move_reason"]
            .as_str()
            .filter(|r| !r.is_empty())
            .unwrap_or("the robot says so");
        Some(format!(
            "the robot cannot move now: {reason}. Tell the operator; plan no move until they say it is fixed"
        ))
    }

    /// The catalog, fetched once and kept while the executor that sent it runs: a restarted one
    /// may load another catalog or have lost its drafts.
    pub(crate) async fn catalog(&self) -> Result<Arc<Catalog>, String> {
        let boot = self
            .robot
            .latest(&self.config.state, STATE, Duration::ZERO)
            .await
            .ok()
            .as_ref()
            .and_then(boot_of);
        if let Some(c) = lock(&self.catalog).clone()
            && (boot.is_none() || *lock(&self.catalog_boot) == boot)
        {
            return Ok(c);
        }
        match self.fetch_catalog().await {
            Ok(catalog) => {
                let catalog = Arc::new(self.fitted(catalog));
                *lock(&self.catalog) = Some(Arc::clone(&catalog));
                *lock(&self.catalog_boot) = boot;
                Ok(catalog)
            }
            Err(e) => {
                *lock(&self.catalog_failed) = Some(Instant::now());
                Err(e)
            }
        }
    }

    /// The catalog as the executor has it now.
    async fn fetch_catalog(&self) -> Result<Catalog, String> {
        let reply = self
            .robot
            .call(
                &self.config.catalog,
                "nervros_interfaces/srv/GetCatalog",
                json!({}),
                SERVICE_TIMEOUT,
            )
            .await
            .map_err(|e| format!("the robot's skill catalog is not available: {e}"))?;
        let text = reply["catalog_json"].as_str().unwrap_or_default();
        Catalog::parse(text).map_err(|e| format!("the skill catalog is malformed: {e}"))
    }

    /// `catalog` as these missions plan with it: without the skills left out, and waiting after a
    /// skill only where something takes the verdict; a skill that does not say can be waited after.
    fn fitted(&self, mut catalog: Catalog) -> Catalog {
        let left_out = lock(&self.left_out);
        catalog.skills.retain(|s| !left_out.contains(&s.name));
        let judged = self.config.checkpoint.is_some();
        for skill in &mut catalog.skills {
            skill.checkpoint = Some(judged && skill.checkpoint.unwrap_or(true));
        }
        catalog
    }

    /// Of the skills left out, those the robot does not have: planning without one changes nothing.
    ///
    /// # Errors
    ///
    /// The robot's catalog cannot be had.
    pub async fn left_out_in_vain(&self) -> Result<Vec<String>, String> {
        let left_out = lock(&self.left_out).clone();
        if left_out.is_empty() {
            return Ok(left_out);
        }
        let catalog = self.fetch_catalog().await?;
        let unknown = |name: &String| catalog.skill(name).is_none();
        Ok(left_out.into_iter().filter(unknown).collect())
    }

    /// Waits for the catalog before a turn, unless it is in hand or failed lately.
    pub(super) async fn catalog_ready(&self) {
        let failed_lately = lock(&self.catalog_failed).is_some_and(|t| t.elapsed() < CATALOG_RETRY);
        if lock(&self.catalog).is_some() || failed_lately {
            return;
        }
        let _ = tokio::time::timeout(SERVICE_TIMEOUT / 2, self.catalog()).await;
    }

    /// The newest message on a world topic, or null when it has none.
    async fn latest(&self, topic: Option<&crate::profile::TopicRef>) -> Value {
        match topic {
            Some(t) => self
                .robot
                .latest(&t.topic, &t.msg_type, WORLD_WAIT)
                .await
                .unwrap_or(Value::Null),
            None => Value::Null,
        }
    }

    /// What the plan compiler knows: places, rooms and objects with their positions, where the
    /// robot is and what it holds.
    /// Of `names`, those a walk could not go to: no place by any of its names, no room by its id
    /// or name, no object by its id.
    pub(crate) async fn unknown_places(&self, names: &[String]) -> Vec<String> {
        let world = self.world_of(&self.observe().await);
        names
            .iter()
            .filter(|n| {
                let same = |a: &str| crate::places::same_words(a, n);
                let place = crate::places::find(&world.places, n).is_some();
                let room = world.rooms.iter().any(|r| r.id == **n || same(&r.name));
                !(place || room || world.objects.iter().any(|o| o.id == **n))
            })
            .cloned()
            .collect()
    }

    pub(super) fn world_of(&self, seen: &Observed) -> World {
        let things = |msg: &Value, list: &str, name: fn(&Value) -> &str, at: &str| {
            msg[list]
                .as_array()
                .map(|items| {
                    items
                        .iter()
                        .filter(|o| o["state"].as_u64() != Some(2))
                        .map(|o| {
                            let p = o.pointer(at);
                            let xy = p.and_then(|p| Some((p["x"].as_f64()?, p["y"].as_f64()?)));
                            Thing {
                                id: o["id"].as_str().unwrap_or_default().to_owned(),
                                name: name(o).to_owned(),
                                called: format!("{} {}", text(o, "name"), text(o, "label")),
                                xy,
                                room: o["room_id"].as_str().unwrap_or_default().to_owned(),
                            }
                        })
                        .collect::<Vec<Thing>>()
                })
                .unwrap_or_default()
        };
        let holding = seen
            .hands
            .all(&seen.state)
            .map(|(hand, held)| (hand.to_owned(), held))
            .collect();
        let places = self.places.all();
        let place_rooms = places.iter().filter_map(|p| {
            let room = super::check::room_at(seen, (p.pose.x, p.pose.y))?;
            Some((p.name.clone(), room.to_owned()))
        });
        World {
            place_rooms: place_rooms.collect(),
            places,
            rooms: things(&seen.rooms, "rooms", room_name, "/centroid"),
            objects: things(&seen.objects, "objects", object_name, "/pose/position"),
            robot: seen.pose,
            heading: self.stands().map(|(_, _, yaw)| yaw),
            holding,
            reach: None,
        }
    }

    /// Compiles a plan, has the executor check it, and holds it for the operator's approval.
    pub(super) async fn plan(&self, args: Value, by: By) -> ToolOutcome {
        self.plan_after(args, by, Vec::new()).await
    }

    /// The same for a plan of a job that has done the steps `after` before.
    pub(super) async fn plan_after(
        &self,
        args: Value,
        by: By,
        after: Vec<PlannedStep>,
    ) -> ToolOutcome {
        if by == By::Model
            && let Some(refusal) = self.may_plan()
        {
            return refusal;
        }
        // As sent, for the advisor: the plan below loses what did not parse.
        let sent = args.clone();
        let mut args = args;
        // A plan saved by name runs as its steps, which nobody made up now.
        let mut asks = by == By::Model;
        if let Some(name) = args["template"].as_str().map(str::to_owned) {
            asks = false;
            match self.template(&name).await {
                Ok(saved) => args = json!({"intent": saved.intent, "steps": saved.steps}),
                Err(e) => return ToolOutcome::refused(e),
            }
        }
        // The tool's own switches, not the plan's.
        if let Some(fields) = args.as_object_mut() {
            fields.remove("check_only");
            fields.remove("hash");
            fields.remove("goal");
        }
        let mut plan: Plan = match serde_json::from_value(args) {
            Ok(p) => p,
            Err(e) => {
                return self
                    .rejected(
                        &json!([{"step": "", "field": "", "message": e.to_string()}]),
                        &sent,
                        by,
                    )
                    .await;
            }
        };
        // The local model leaves the label out, and once resent an unchanged plan until refused.
        if plan.intent.trim().is_empty() {
            plan.intent = self.intent_of(&plan);
        }
        let catalog = match self.catalog().await {
            Ok(c) => c,
            Err(e) => return ToolOutcome::failed(e),
        };
        let seen = self.observe().await;
        let mut world = self.world_of(&seen);
        world.reach = self.reach(&seen).await;
        let mut compiled = match self
            .sound(plan, &catalog, (&seen, &world), (by, asks, &sent), after)
            .await
        {
            Ok(compiled) => compiled,
            Err(answer) => return answer,
        };
        let answers = compiled.answers.clone();
        let reply = match self
            .robot
            .call(
                &self.config.validate,
                "nervros_interfaces/srv/ValidateMission",
                json!({"tree_xml": compiled.xml}),
                SERVICE_TIMEOUT,
            )
            .await
        {
            Ok(r) => r,
            Err(e) => {
                return ToolOutcome::failed(format!("the executor could not check the plan: {e}"));
            }
        };
        if reply["ok"].as_bool() != Some(true) {
            let diagnostics = reply["diagnostics_json"]
                .as_str()
                .and_then(|d| serde_json::from_str::<Value>(d).ok())
                .unwrap_or_else(|| json!([{"message": "the executor rejected the plan"}]));
            return with_answers(self.rejected(&diagnostics, &sent, by).await, &answers);
        }
        if by == By::Model {
            self.plan_failures.store(0, Ordering::SeqCst);
        }
        // Not the model's fault, so not counted against its attempts.
        if let Some(why) = self.cannot_walk(&compiled, &catalog).await {
            return ToolOutcome::refused(why);
        }
        let out_of_reach = self.judge_reach(&mut compiled, &catalog, &world).await;
        let mut found = out_of_reach;
        if let Some(rules) = self.rules.get().filter(|_| by == By::Model) {
            found.extend(rules.unlike(&compiled.steps, &self.request(), &world, &catalog));
        }
        let (blocking, concerns) = self.concerns(&compiled, &catalog, found, by).await;
        if blocking && by == By::Model && !self.questioned.swap(true, Ordering::SeqCst) {
            return with_answers(questioned(&concerns), &answers);
        }
        self.add_tracks(&mut compiled.steps).await;
        let mut concerns = concerns;
        if by == By::Model {
            concerns.extend(self.scene_doubts(&compiled, &catalog).await);
        }
        let worst = reply["worst_case_duration_s"]
            .as_f64()
            .filter(|w| *w > 0.0)
            .unwrap_or(compiled.worst_case_s);
        self.checked(compiled, worst, concerns, by)
    }

    /// `plan` compiled and clear of every zone and rule, `after` what its job has done, with what
    /// only the operator knows asked of them when it `asks`; the model's answer when it cannot be.
    async fn sound(
        &self,
        mut plan: Plan,
        catalog: &Catalog,
        (seen, world): (&Observed, &World),
        (by, asks, sent): (By, bool, &Value),
        after: Vec<PlannedStep>,
    ) -> Result<Compiled, ToolOutcome> {
        let mut answers = Vec::new();
        if asks {
            self.name_things(&mut plan, catalog, seen, &mut answers)
                .await?;
        }
        if by == By::Job {
            self.as_always(&mut plan, catalog, world);
        }
        let mut settled = !asks;
        loop {
            let mut compiled = match plan::compile(&plan, catalog, world, by) {
                Ok(c) => c,
                Err(problems) => {
                    let back = self.rejected(&json!(problems), sent, by).await;
                    return Err(with_answers(back, &answers));
                }
            };
            compiled.after.clone_from(&after);
            let mut broken = self.fenced(&compiled, world, catalog);
            broken.extend(self.against_rules(&compiled, world, catalog));
            if !broken.is_empty() {
                let back = self.rejected(&json!(broken), sent, by).await;
                return Err(with_answers(back, &answers));
            }
            // Asked only about a sound plan, and once: with the answers in it, it is checked again.
            if std::mem::replace(&mut settled, true)
                || !self
                    .settle_amounts(&mut plan, catalog, &mut answers)
                    .await?
            {
                // The model named the plan before the operator answered.
                if !answers.is_empty() {
                    compiled.plan.intent = name_from(&self.request());
                }
                compiled.answers = answers;
                return Ok(compiled);
            }
        }
    }

    /// Puts into a job's `plan` how the operator always wants its steps done: there is no model
    /// to send it back to. A wish that leaves the plan unsound is let go.
    fn as_always(&self, plan: &mut Plan, catalog: &Catalog, world: &World) {
        let Some(rules) = self.rules.get().filter(|r| !r.all().is_empty()) else {
            return;
        };
        let Ok(compiled) = plan::compile(plan, catalog, world, By::Job) else {
            return;
        };
        let mut wished = plan.clone();
        let own = compiled.steps.iter().filter(|s| !s.added);
        let unlike = rules.unlike(&compiled.steps, &self.request(), world, catalog);
        for (step, planned) in wished.steps.iter_mut().zip(own) {
            for fix in unlike.iter().filter(|c| c.step == planned.id) {
                let Some(fix) = &fix.fix else { continue };
                for arg in step.args.iter_mut().filter(|a| a.name == fix.name) {
                    arg.value.clone_from(&fix.value);
                }
            }
        }
        if plan::compile(&wished, catalog, world, By::Job).is_ok() {
            *plan = wished;
        }
    }

    /// Why a plan checked earlier may not run now, if it may not: a zone or a rule added since, a
    /// rule's hours, or a straight walk that now starts somewhere else. For one that may, when a
    /// rule forbids each of its steps.
    pub(super) async fn still_clear(&self, compiled: &Compiled) -> Result<Forbidden, String> {
        let rules = self.rules.get().filter(|r| !r.all().is_empty());
        if self.guard.get().and_then(|g| g.zones()).is_none() && rules.is_none() {
            return Ok(Forbidden::new());
        }
        let catalog = self.catalog().await?;
        let world = self.world_of(&self.observe().await);
        let mut broken = self.fenced(compiled, &world, &catalog);
        broken.extend(self.against_rules(compiled, &world, &catalog));
        match broken.first() {
            Some(problem) => Err(problem.message.clone()),
            None => Ok(rules
                .map(|r| r.hours_of(&compiled.steps, &world, &catalog))
                .unwrap_or_default()),
        }
    }

    /// The steps that break one of the operator's rules now.
    fn against_rules(&self, compiled: &Compiled, world: &World, catalog: &Catalog) -> Vec<Problem> {
        let steps = (compiled.after.as_slice(), compiled.steps.as_slice());
        self.rules
            .get()
            .map(|r| r.broken(steps, world, catalog, crate::now_s()))
            .unwrap_or_default()
    }

    /// Why a plan may not run on the robot's skills as they are now: a taught skill defined again
    /// since the plan was made would run a body the operator never approved, under its hash.
    pub(super) async fn same_skills(&self, compiled: &Compiled) -> Result<(), String> {
        let now = self.fitted(self.fetch_catalog().await?);
        if now.catalog_version == compiled.catalog_version {
            return Ok(());
        }
        *lock(&self.catalog) = Some(Arc::new(now));
        *lock(&self.last) = None;
        Err(
            "the robot's skills changed since this plan was made, so it would not run what was \
             approved: plan it again"
                .to_owned(),
        )
    }

    /// The steps of a plan that would take the robot into a keep-out zone.
    fn fenced(&self, compiled: &Compiled, world: &World, catalog: &Catalog) -> Vec<Problem> {
        self.fenced_steps(&compiled.steps, world, catalog)
    }

    /// The steps of `steps` that would take the robot into a keep-out zone, from where it stands.
    fn fenced_steps(
        &self,
        steps: &[PlannedStep],
        world: &World,
        catalog: &Catalog,
    ) -> Vec<Problem> {
        let Some(zones) = self.guard.get().and_then(|g| g.zones()) else {
            return Vec::new();
        };
        super::fence::check(
            steps,
            self.stands(),
            world,
            catalog,
            &self.config.checks,
            zones,
        )
    }

    /// Why `steps`, the ones a running mission has still to do, may not run now that the zones
    /// changed: none when they still keep out of every zone.
    pub(super) async fn fenced_now(&self, steps: &[PlannedStep]) -> Option<String> {
        let catalog = self.catalog().await.ok()?;
        let world = self.world_of(&self.observe().await);
        self.fenced_steps(steps, &world, &catalog)
            .first()
            .map(|p| p.message.clone())
    }

    /// Ways a plan may not do what the operator asked, and whether any is plain enough to send
    /// the plan back: the rules first, then the critic on what they let through.
    async fn concerns(
        &self,
        compiled: &Compiled,
        catalog: &Catalog,
        others: Vec<Concern>,
        by: By,
    ) -> (bool, Vec<Concern>) {
        let request = self.request();
        let mut found = sanity::check(&request, &compiled.steps, &self.config.checks);
        found.extend(others);
        found.extend(sanity::dead_ends(&compiled.steps, catalog));
        if !found.is_empty() {
            return (true, found);
        }
        let none = (false, Vec::new());
        // The operator's own edit needs no second opinion.
        let Some(critic) = self
            .critic
            .get()
            .filter(|_| by == By::Model && !request.is_empty())
        else {
            return none;
        };
        let prompt = sanity::critic_prompt(&request, &compiled.steps, catalog);
        let reply = match tokio::time::timeout(CRITIC_TIMEOUT, critic.judge(&prompt)).await {
            Ok(Ok(reply)) => reply,
            Ok(Err(e)) => {
                tracing::info!(error = %e, "no critic for this plan");
                return none;
            }
            Err(_) => {
                tracing::info!("the critic took too long");
                return none;
            }
        };
        let whole = |message: String| Concern {
            step: String::new(),
            message: if message.is_empty() {
                "the plan checker has doubts".to_owned()
            } else {
                message
            },
            fix: None,
        };
        match sanity::verdict(&reply) {
            Some(Verdict::Reject(why)) => (true, vec![whole(why)]),
            Some(Verdict::Ask(why)) => (false, vec![whole(why)]),
            Some(Verdict::Ok) => none,
            None => {
                tracing::info!(%reply, "the critic gave no verdict");
                none
            }
        }
    }

    /// Doubts about a plan its track records flag, from what the cameras show now: added to the
    /// card, never sending the plan back. None while no step is flagged or no model has the
    /// `scene_check` role, so the scarce model is asked only about plans that have failed before.
    async fn scene_doubts(&self, compiled: &Compiled, catalog: &Catalog) -> Vec<Concern> {
        let Some(vision) = self.vision.get().filter(|v| v.scene_check) else {
            return Vec::new();
        };
        let flags = sanity::flags(&compiled.steps);
        if flags.is_empty() {
            return Vec::new();
        }
        let prompt = format!(
            "{}\nFlagged: {}.",
            sanity::critic_prompt(&self.request(), &compiled.steps, catalog),
            flags.join("; ")
        );
        match tokio::time::timeout(CRITIC_TIMEOUT, vision.doubts(&prompt)).await {
            Ok(Ok(reply)) => sanity::doubts(&reply, &compiled.steps),
            Ok(Err(e)) => {
                tracing::info!(error = %e, "no scene check for this plan");
                Vec::new()
            }
            Err(_) => {
                tracing::info!("the scene check took too long");
                Vec::new()
            }
        }
    }

    /// A plan that passed every check: shown to the window, kept by its hash, and described to
    /// the model with what went wrong before with its steps.
    fn checked(
        &self,
        mut compiled: Compiled,
        worst: f64,
        concerns: Vec<Concern>,
        by: By,
    ) -> ToolOutcome {
        let noted: Vec<String> = concerns.iter().map(concern_line).collect();
        // Kept with the plan: run later by its hash, it is approved with them too.
        compiled.concerns.clone_from(&noted);
        self.emit(Event::MissionPlanned {
            hash: compiled.sha256.clone(),
            intent: compiled.plan.intent.clone(),
            steps: compiled.steps.clone(),
            worst_case_s: worst,
            concerns,
            by_job: by == By::Job,
        });
        let mut out = json!({
            "hash": compiled.sha256,
            "steps": compiled.steps.iter().map(|s| format!("{} {}", s.id, s.summary)).collect::<Vec<_>>(),
            "worst_case_s": worst.round(),
            "next": "only checked: to run it, call run_mission with this hash; the operator approves it then"
        });
        let history: Vec<String> = compiled
            .steps
            .iter()
            .filter_map(|s| {
                let track = s.track.as_ref()?;
                let failed = track.runs - track.succeeded;
                (failed > 0).then(|| {
                    format!(
                        "{} {}: failed {failed} of its last {} runs, last because {}",
                        s.id,
                        s.summary,
                        track.runs,
                        track
                            .last_failure
                            .as_deref()
                            .unwrap_or("of something unknown")
                    )
                })
            })
            .collect();
        if !history.is_empty() {
            out["history"] = json!(history);
        }
        if !noted.is_empty() {
            out["concerns"] = json!(noted);
        }
        let mut planned = lock(&self.planned);
        // The same plan compiles to the same tree: keep one copy, or its hash reads as ambiguous.
        planned.retain(|c| c.sha256 != compiled.sha256);
        planned.push_back(compiled);
        if planned.len() > KEPT_PLANS {
            planned.pop_front();
        }
        ToolOutcome::ok(out)
    }

    /// A plan that failed its checks: the problems for the model, with the advisor's word once it keeps failing.
    async fn rejected(&self, problems: &Value, plan: &Value, by: By) -> ToolOutcome {
        let lines: Vec<String> = problems
            .as_array()
            .map_or(&[][..], Vec::as_slice)
            .iter()
            .filter_map(|p| {
                let message = p["message"].as_str()?;
                Some(match p["step"].as_str().filter(|s| !s.is_empty()) {
                    Some(step) => format!("{step}: {message}"),
                    None => message.to_owned(),
                })
            })
            .collect();
        if by != By::Model {
            return ToolOutcome::failed(if lines.is_empty() {
                "the edited plan failed its checks".to_owned()
            } else {
                lines.join("; ")
            });
        }
        let n = self.plan_failures.fetch_add(1, Ordering::SeqCst) + 1;
        let count = problems.as_array().map_or(1, Vec::len);
        if n == MAX_PLAN_ATTEMPTS {
            // Planning gives up here: what was asked goes in the skill-gap log.
            let why: Vec<&str> = problems
                .as_array()
                .map_or(&[][..], Vec::as_slice)
                .iter()
                .filter_map(|p| p["message"].as_str())
                .take(3)
                .collect();
            self.note_gap(
                &format!("plans kept failing their checks: {}", why.join("; ")),
                "",
            );
        }
        // The problems first: what a reader of the first line most needs.
        let fix = if count == 1 {
            "Fix it".to_owned()
        } else {
            format!("Fix all {count} problems")
        };
        let mut message = if lines.is_empty() {
            format!(
                "the plan has {}. {fix} and call run_mission again (attempt {n} of \
                 {MAX_PLAN_ATTEMPTS})",
                crate::counted(count, "problem")
            )
        } else {
            format!(
                "{}. {fix} and call run_mission again (attempt {n} of {MAX_PLAN_ATTEMPTS})",
                lines.iter().take(2).cloned().collect::<Vec<_>>().join("; ")
            )
        };
        let mut data = json!({"ok": false, "problems": problems});
        // In a field of its own: appended to the message, the cut at 600 characters took its end.
        if n == advice::ADVISE_AFTER
            && let Some(advice) = self.advice(plan, problems).await
        {
            message.push_str(". A stronger model's advice is in `advice`: follow it");
            data["advice"] = Value::String(advice);
        }
        ToolOutcome {
            status: Status::Failed,
            data,
            message,
            images: Vec::new(),
            sight: None,
        }
    }

    /// The advisor's word on a failed plan, when there is an advisor and it answers.
    async fn advice(&self, plan: &Value, problems: &Value) -> Option<String> {
        let advisor = self.advisor.get()?;
        let skills = self.catalog().await.ok()?.describe();
        let request = lock(&self.request).clone();
        let said = advisor
            .advise(&advice::prompt(&request, &skills, plan, problems))
            .await?;
        Some(crate::tools::clip(said.trim(), advice::ADVICE_CHARS))
    }

    /// The checked plan a hash, or a unique prefix of one, names.
    pub(crate) fn find(&self, hash: &str) -> Result<Compiled, String> {
        let hash = hash.trim().to_ascii_lowercase();
        let planned = lock(&self.planned);
        let hits: Vec<&Compiled> = planned
            .iter()
            .filter(|c| hash.len() >= MIN_HASH_PREFIX && c.sha256.starts_with(&hash))
            .collect();
        match hits.as_slice() {
            [one] => Ok((*one).clone()),
            [] => {
                Err("no checked plan has this hash; give run_mission the steps instead".to_owned())
            }
            _ => Err("the hash is ambiguous; use the full hash".to_owned()),
        }
    }

    /// How many plans may follow a request's first failed mission: none when the operator said that a
    /// failure is the end of it.
    pub(super) fn replans(&self) -> usize {
        if sanity::one_try(&lock(&self.request)) {
            0
        } else {
            self.config.max_replans as usize
        }
    }

    /// Why the model may not plan for this request any more, or at all yet.
    fn may_plan(&self) -> Option<ToolOutcome> {
        if self.plan_failures.load(Ordering::SeqCst) >= MAX_PLAN_ATTEMPTS {
            return Some(ToolOutcome::refused(format!(
                "{MAX_PLAN_ATTEMPTS} plans in a row failed their checks; tell the operator what is missing instead"
            )));
        }
        let failed = lock(&self.run_failures).len();
        if failed > self.config.max_replans as usize {
            return Some(ToolOutcome::refused(format!(
                "this request already failed {failed} times; tell the operator what went wrong instead of retrying"
            )));
        }
        // A guess at what "it" is moves the wrong thing; asking costs a sentence.
        let unnamed = sanity::unnamed(&lock(&self.request));
        if let Some(word) = unnamed.filter(|_| self.said.load(Ordering::SeqCst) <= 1) {
            return Some(ToolOutcome::refused(format!(
                "the operator said \"{word}\" and nothing before it says what that is; `ask` \
                 them which thing they mean"
            )));
        }
        None
    }

    /// A name for a plan the model left unnamed: its first reason, else the operator's words.
    fn intent_of(&self, plan: &Plan) -> String {
        let asked = lock(&self.request)
            .trim()
            .trim_end_matches(['.', '!', '?'])
            .to_owned();
        plan.steps
            .iter()
            .map(|s| s.why.trim())
            .find(|w| !w.is_empty())
            .map(str::to_owned)
            .or_else(|| (!asked.is_empty()).then(|| name_from(&asked)))
            .unwrap_or_else(|| "the plan".to_owned())
    }

    /// The refusal for running the plan that just ran and failed, unchanged.
    pub(super) fn unchanged(&self, hash: &str) -> Option<ToolOutcome> {
        let last = lock(&self.last);
        let (_, how) = last.as_ref().filter(|(ran, _)| ran == hash)?;
        Some(ToolOutcome::refused(format!(
            "this exact plan just ran and {how}; running it unchanged would repeat that. Change \
             the plan to deal with what the report said, or tell the operator"
        )))
    }

    /// The plan with hash `hash` as the profile's rules read it: its steps as they will run.
    pub(crate) fn rule_view(&self, hash: &str) -> Option<Value> {
        let compiled = self.find(hash).ok()?;
        let steps: Vec<Value> = compiled.steps.iter().map(PlannedStep::for_rules).collect();
        Some(json!({"intent": compiled.plan.intent, "steps": steps}))
    }

    /// The plan saved as `name`, counted as used.
    async fn template(&self, name: &str) -> Result<ledger::Template, String> {
        let Some(ledger) = self.ledger.get().cloned() else {
            return Err("no plans are saved on this robot".to_owned());
        };
        let wanted = name.to_owned();
        tokio::task::spawn_blocking(move || ledger.use_template(&wanted))
            .await
            .map_err(|e| e.to_string())?
            .map_err(|e| e.to_string())?
            .ok_or_else(|| format!("no plan is saved as \"{name}\"; the plans tool lists them"))
    }

    /// Logs what the operator asked as something no skill could do.
    pub(crate) fn note_gap(&self, reason: &str, nearest: &str) {
        let Some(ledger) = self.ledger.get().cloned() else {
            return;
        };
        let (request, reason, nearest) = (self.request(), reason.to_owned(), nearest.to_owned());
        tokio::task::spawn_blocking(move || {
            if let Err(e) = ledger.note_gap(&request, &reason, &nearest) {
                tracing::warn!(error = %e, "the skill gap was not logged");
            }
        });
    }

    /// Each step's track record from the ledger, read off the async threads.
    async fn add_tracks(&self, steps: &mut [PlannedStep]) {
        let Some(ledger) = self.ledger.get().cloned() else {
            return;
        };
        let keys: Vec<(String, String)> = steps
            .iter()
            .map(|s| (s.skill.clone(), ledger::target_of(&s.args)))
            .collect();
        let tracks = tokio::task::spawn_blocking(move || {
            keys.iter()
                .map(|(skill, target)| ledger.track(skill, target).ok().flatten())
                .collect::<Vec<_>>()
        })
        .await
        .unwrap_or_default();
        for (step, track) in steps.iter_mut().zip(tracks) {
            step.track = track;
        }
    }

    /// Where the robot stands on the map: x, y and heading.
    pub(super) fn stands(&self) -> Option<(f64, f64, f64)> {
        let (map, base) = (&self.profile.ros.map_frame, &self.profile.ros.base_frame);
        self.robot.transform(map, base).ok().map(|t| t.planar())
    }

    /// What [`observe`](Self::observe) reads, and where the robot is to stand for those rooms of
    /// `predicates` that it is not in.
    pub(super) async fn observe_for(&self, predicates: &[String]) -> Observed {
        let mut seen = self.observe().await;
        for room in super::check::rooms_missed(predicates, &seen) {
            if let Some(spot) = spots::before(&self.profile, self.robot.as_ref(), &room).await {
                seen.before.insert(room, spot);
            }
        }
        seen
    }

    /// The executor's state and the world model now, read together.
    pub(crate) async fn observe(&self) -> Observed {
        let world = self.profile.world.as_ref();
        // Read together: with the world model down, each waits its full time.
        // A silent executor's last word on its hands is not what they hold now.
        let state = async {
            self.robot
                .latest_fresh(&self.config.state, STATE, WORLD_WAIT, STATE_FRESH)
                .await
                .unwrap_or(Value::Null)
        };
        let arms = async {
            match self.arms.get() {
                Some(arms) => arms.arm_poses().await,
                None => std::collections::BTreeMap::new(),
            }
        };
        let (rooms, objects, state, arms) = tokio::join!(
            self.latest(world.and_then(|w| w.rooms.as_ref())),
            self.latest(world.and_then(|w| w.objects.as_ref())),
            state,
            arms
        );
        let pose = self.stands().map(|(x, y, _)| (x, y));
        Observed {
            now_s: self.robot.ros_now_s(),
            pose,
            places: self.places.all(),
            rooms,
            objects,
            state,
            hands: self.config.hands.clone(),
            arms,
            before: std::collections::BTreeMap::new(),
        }
    }

    /// The places and the world model's rooms and, with `objects`, its objects: what a program
    /// reads of the world, without the robot's state, arms and pose that [`Self::observe`] waits on.
    pub(crate) async fn world_only(&self, objects: bool) -> Observed {
        let world = self.profile.world.as_ref();
        let (rooms, objects) = tokio::join!(
            self.latest(world.and_then(|w| w.rooms.as_ref())),
            self.latest(world.and_then(|w| w.objects.as_ref()).filter(|_| objects)),
        );
        Observed {
            now_s: self.robot.ros_now_s(),
            places: self.places.all(),
            rooms,
            objects,
            ..Observed::default()
        }
    }
}

/// `outcome` with what the operator was asked on the way to it, which the next plan is to keep.
fn with_answers(mut outcome: ToolOutcome, answers: &[String]) -> ToolOutcome {
    if !answers.is_empty() {
        let _ = write!(
            outcome.message,
            ". Settled already ({}): keep to that",
            answers.join("; ")
        );
        outcome.data["answers"] = json!(answers);
    }
    outcome
}

/// A room canopy only numbered ("room D") goes by what it is, so "the office" finds it.
fn room_name(room: &Value) -> &str {
    crate::places::room_label(room).unwrap_or_default()
}

fn object_name(object: &Value) -> &str {
    object["label"].as_str().unwrap_or_default()
}

/// The operator's words as a plan's name: whole words up to 60 characters, "…" when cut.
fn name_from(asked: &str) -> String {
    const NAME_CHARS: usize = 60;
    if asked.chars().count() <= NAME_CHARS {
        return asked.to_owned();
    }
    let mut name = String::new();
    for word in asked.split_whitespace() {
        if name.chars().count() + word.chars().count() + 1 > NAME_CHARS {
            break;
        }
        if !name.is_empty() {
            name.push(' ');
        }
        name.push_str(word);
    }
    format!("{}…", name.trim_end_matches([',', ';', ':']))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_long_request_names_a_plan_by_whole_words() {
        let asked = "Walk through the hallway to the office desk tray, then pick up the mug and bring it back";
        assert_eq!(
            name_from(asked),
            "Walk through the hallway to the office desk tray, then pick…"
        );
        assert_eq!(name_from("Wave"), "Wave");
    }
}
