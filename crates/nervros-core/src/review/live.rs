//! The review in the agent: the `review_object` and `review_status` tools, the `ReviewObject`
//! mission step, an [`Event::Review`] for every step, the run's `site.json`, and the verdict
//! pins (`[review] markers`) and the verdicts as JSON (`[review] verdicts`), both latched.

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, SystemTime};

use async_trait::async_trait;
use nervros_ros::{Publisher, RobotPort};
use serde_json::{Value, json};

use super::checklist::{Band, Checklist};
use super::passes::{Decider, GeminiDecider};
use super::rules::Verdict;
use super::store::{ReviewEvent, Site, SiteObject, VerdictFile};
use super::{AutoReview, ReviewConfig, ReviewFiles, today};
use crate::integrations::{Control, Integration, NativeSkill};
use crate::llm::Llm;
use crate::mission::plan::{PlannedStep, arg};
use crate::session::{Event, SessionHandle};
use crate::tools::{Risk, Tool, ToolOutcome, ToolSpec};

/// The review, started when the profile has `[review]`.
pub struct Review {
    shared: Arc<Shared>,
}

impl std::fmt::Debug for Review {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Review")
            .field("runs", &self.shared.config.runs)
            .finish_non_exhaustive()
    }
}

struct Shared {
    config: ReviewConfig,
    files: Result<ReviewFiles, String>,
    llm: Arc<Llm>,
    robot: Arc<dyn RobotPort>,
    map_frame: String,
    session: OnceLock<SessionHandle>,
    /// One review at a time: they share the models' quotas.
    busy: tokio::sync::Mutex<()>,
    /// The objects under review or waiting for `busy`, by run and id: a second request for one
    /// is refused, since running it again would wipe the first's results.
    in_flight: Mutex<std::collections::BTreeSet<String>>,
    /// The newest run's summary, as last written.
    site: Mutex<Site>,
    /// The pins' and the verdicts' publishers, once made.
    publishers: tokio::sync::Mutex<Option<(Option<Publisher>, Option<Publisher>)>>,
}

impl Review {
    /// The review of `config` (paths relative to `profile_dir`), asking `llm`, publishing on
    /// `robot`. A review file that does not load leaves its tools answering why.
    #[must_use]
    pub fn start(
        config: &ReviewConfig,
        profile_dir: &std::path::Path,
        llm: Arc<Llm>,
        robot: Arc<dyn RobotPort>,
        map_frame: &str,
    ) -> Arc<Self> {
        let config = config.clone().resolved(profile_dir);
        let files = ReviewFiles::load(&config).map_err(|e| e.to_string());
        if let Err(e) = &files {
            tracing::warn!(error = %e, "the review's files did not load");
        }
        let shared = Arc::new(Shared {
            config,
            files,
            llm,
            robot,
            map_frame: map_frame.to_owned(),
            session: OnceLock::new(),
            busy: tokio::sync::Mutex::new(()),
            in_flight: Mutex::new(std::collections::BTreeSet::new()),
            site: Mutex::new(Site::default()),
            publishers: tokio::sync::Mutex::new(None),
        });
        // Detached, and ending with the review: it publishes the newest run's pins at the start,
        // so a recorded run shows them, and again whenever a verdict or `site.json` changes, such
        // as an operator's decision made in another process.
        let watched = Arc::downgrade(&shared);
        tokio::spawn(async move {
            let mut seen = None;
            while let Some(shared) = watched.upgrade() {
                if let Ok(run) = shared.run_dir(None) {
                    let now = (run.clone(), fingerprint(&run));
                    if seen.as_ref() != Some(&now) {
                        shared.publish(&run).await;
                        seen = Some((run.clone(), fingerprint(&run)));
                    }
                }
                drop(shared);
                tokio::time::sleep(WATCH).await;
            }
        });
        Arc::new(Self { shared })
    }
}

/// How often the newest run's files are checked for a change to publish.
const WATCH: Duration = Duration::from_secs(2);

/// When the recorder last wrote to a run: the newest of its entries other than `review/` and
/// `replays/`, which a review or a replay adds to an older run and so must not make it the newest.
fn activity(run: &Path) -> Option<SystemTime> {
    std::fs::read_dir(run)
        .ok()?
        .flatten()
        .filter(|e| !matches!(e.file_name().to_str(), Some("review" | "replays")))
        .filter_map(|e| e.metadata().ok()?.modified().ok())
        .max()
        .or_else(|| std::fs::metadata(run).ok()?.modified().ok())
}

/// The run folders under `runs`, newest first by [`activity`].
///
/// # Errors
///
/// When `runs` cannot be read.
pub fn runs_newest_first(runs: &Path) -> std::io::Result<Vec<PathBuf>> {
    let mut found: Vec<(Option<SystemTime>, PathBuf)> = std::fs::read_dir(runs)?
        .flatten()
        .filter(|e| e.path().is_dir())
        .map(|e| (activity(&e.path()), e.path()))
        .collect();
    found.sort_by_key(|(active, _)| std::cmp::Reverse(*active));
    Ok(found.into_iter().map(|(_, dir)| dir).collect())
}

/// What a run's published state is read from: how many verdicts it has and when the newest
/// verdict or `site.json` was written.
fn fingerprint(run: &Path) -> (usize, Option<SystemTime>) {
    let modified = |p: PathBuf| std::fs::metadata(p).and_then(|m| m.modified()).ok();
    let review = run.join("review");
    let verdicts: Vec<Option<SystemTime>> = std::fs::read_dir(&review)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| modified(e.path().join("verdict.json")))
        .map(Some)
        .collect();
    let newest = verdicts
        .iter()
        .copied()
        .chain([modified(review.join("site.json"))])
        .max()
        .flatten();
    (verdicts.len(), newest)
}

/// Runs `work` as a task of its own and waits for it: when the wait is dropped (a deadline), the
/// work still ends, instead of stopping half written.
async fn detached<T: Send + 'static>(
    work: impl std::future::Future<Output = T> + Send + 'static,
) -> Result<T, String> {
    tokio::spawn(work)
        .await
        .map_err(|e| format!("the review stopped: {e}"))
}

impl Shared {
    /// A run's folder: `name` under the runs folder, or the newest run.
    fn run_dir(&self, name: Option<&str>) -> Result<PathBuf, String> {
        if let Some(name) = name {
            if !super::safe_id(name) {
                return Err(format!("`{name}` is not a run's folder name"));
            }
            let dir = self.config.runs.join(name);
            return if dir.is_dir() {
                Ok(dir)
            } else {
                Err(format!("no run `{name}` in {}", self.config.runs.display()))
            };
        }
        runs_newest_first(&self.config.runs)
            .map_err(|e| format!("{}: {e}", self.config.runs.display()))?
            .into_iter()
            .next()
            .ok_or_else(|| format!("no run in {}", self.config.runs.display()))
    }

    /// Reviews `object` of `run`, reporting each step to the session, then rewrites the run's
    /// summary and pins.
    async fn review(
        &self,
        run: &std::path::Path,
        object: &str,
        stop: Option<tokio::sync::watch::Receiver<bool>>,
    ) -> Result<VerdictFile, String> {
        let files = self.files.as_ref().map_err(Clone::clone)?;
        if !self.config.index_path(run, object).exists() {
            return Err(format!(
                "{object} has no image index in {}: inspect it first",
                run.display()
            ));
        }
        let Some(_listed) = InFlight::enter(&self.in_flight, format!("{}/{object}", run.display()))
        else {
            return Err(format!(
                "{object} is under review already: its verdict comes when that review ends"
            ));
        };
        let _one = self.busy.lock().await;
        let decider = self.config.decider.clone().map(|model| GeminiDecider {
            llm: self.llm.as_ref(),
            model,
            resolution: self.config.decider_resolution.clone(),
        });
        let mut reviewer = files.reviewer(&self.config, self.llm.as_ref(), today(), false);
        reviewer.stop = stop;
        reviewer.decider = decider.as_ref().map(|d| d as &dyn Decider);
        let session = self.session.get().cloned();
        let open = Open::default();
        let emit = |e: &ReviewEvent| {
            open.note(e);
            if let Some(s) = &session {
                s.emit(Event::Review {
                    event: Box::new(e.clone()),
                });
            }
        };
        let began = std::time::Instant::now();
        let verdict = reviewer.review_object(run, object, &emit).await;
        // A review that failed after it started never says it ended: close its card.
        if verdict.is_err()
            && let Some(object) = open.unfinished()
        {
            emit(&ReviewEvent::Finished {
                object,
                calls: 0,
                usd: 0.0,
                seconds: began.elapsed().as_secs_f64(),
            });
        }
        // Also after a failure: its row then says NEEDS_REVIEW instead of an old verdict.
        self.publish(run).await;
        verdict.map_err(|e| e.to_string())
    }

    /// Rewrites `site.json` from the run's verdicts and, for the newest run only, publishes the
    /// pins and the verdicts: an older run's review must not replace what the live run shows.
    async fn publish(&self, run: &std::path::Path) {
        let site = Site::gather(run, &self.config);
        if let Err(e) = site.write(run) {
            tracing::warn!(error = %e, "the review's site summary was not written");
        }
        if !self.run_dir(None).is_ok_and(|newest| newest == run) {
            return;
        }
        *crate::lock(&self.site) = site.clone();
        let mut publishers = self.publishers.lock().await;
        if publishers.is_none() {
            let make = |topic: Option<&String>, ty: &'static str| {
                let robot = Arc::clone(&self.robot);
                let topic = topic.cloned();
                async move {
                    robot
                        .latched_publisher(topic.as_deref()?, ty)
                        .await
                        .inspect_err(
                            |e| tracing::warn!(error = %e, "a review topic is not published"),
                        )
                        .ok()
                }
            };
            *publishers = Some((
                make(
                    self.config.markers.as_ref(),
                    "visualization_msgs/msg/MarkerArray",
                )
                .await,
                make(self.config.verdicts.as_ref(), "std_msgs/msg/String").await,
            ));
        }
        if let Some((markers, verdicts)) = publishers.as_ref() {
            if let Some(p) = markers {
                let checklist = self.files.as_ref().ok().map(|f| &f.checklist);
                p.send(pins(&site, &self.map_frame, checklist));
            }
            if let Some(p) = verdicts {
                p.send(json!({ "data": serde_json::to_string(&site).unwrap_or_default() }));
            }
        }
    }

    fn noun(&self) -> &str {
        &self.config.noun
    }

    /// Reviews each object whose inspection ends, from the session's mission events, one at a
    /// time (`busy` queues them); an object reviewed since its evidence last changed is left.
    async fn review_inspected(
        self: Arc<Self>,
        auto: AutoReview,
        mut events: tokio::sync::broadcast::Receiver<Event>,
    ) {
        let mut seen = Inspections::default();
        loop {
            let event = match events.recv().await {
                Ok(e) => e,
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => continue,
                Err(_) => return,
            };
            let Some(object) = seen.ended(&auto, &event) else {
                continue;
            };
            let shared = Arc::clone(&self);
            tokio::spawn(async move {
                let Ok(run) = shared.run_dir(None) else {
                    return;
                };
                let index = shared.config.index_path(&run, &object);
                if reviewed_since(&index, &run, &object) {
                    return;
                }
                if let Err(e) = shared.review(&run, &object, None).await {
                    tracing::warn!(object = %object, error = %e, "the automatic review");
                }
            });
        }
    }
}

/// Whether the object's verdict is newer than its image index, so its evidence is reviewed.
fn reviewed_since(index: &std::path::Path, run: &std::path::Path, object: &str) -> bool {
    let modified = |p: &std::path::Path| std::fs::metadata(p).and_then(|m| m.modified()).ok();
    let verdict = modified(&run.join("review").join(object).join("verdict.json"));
    verdict.zip(modified(index)).is_some_and(|(v, i)| v > i)
}

/// The plans and missions seen on the event stream, to tell which step of which skill ended.
#[derive(Default)]
struct Inspections {
    plans: std::collections::VecDeque<(String, Vec<PlannedStep>)>,
    missions: BTreeMap<String, String>,
}

impl Inspections {
    /// The object an inspection step of `auto.skill` just ended on (success or failure: a cut-off
    /// inspection leaves evidence to review), when `event` says so.
    fn ended(&mut self, auto: &AutoReview, event: &Event) -> Option<String> {
        match event {
            Event::MissionPlanned { hash, steps, .. } => {
                self.plans.retain(|(h, _)| h != hash);
                self.plans.push_back((hash.clone(), steps.clone()));
                if self.plans.len() > 16 {
                    self.plans.pop_front();
                }
            }
            Event::MissionStarted { id, hash } => {
                self.missions.insert(id.clone(), hash.clone());
            }
            Event::MissionProgress {
                id,
                step,
                node,
                status,
                ..
            } if node.is_empty() && matches!(status.as_str(), "success" | "failure") => {
                let hash = self.missions.get(id)?;
                let steps = &self.plans.iter().find(|(h, _)| h == hash)?.1;
                let planned = steps.iter().find(|s| &s.id == step)?;
                let object = arg(&planned.args, &auto.arg)?;
                return (planned.skill == auto.skill && super::safe_id(object))
                    .then(|| object.to_owned());
            }
            _ => {}
        }
        None
    }
}

/// Which review a stream of events has started and not finished.
#[derive(Default)]
struct Open(Mutex<Option<String>>);

impl Open {
    fn note(&self, event: &ReviewEvent) {
        match event {
            ReviewEvent::Started { object, .. } => *crate::lock(&self.0) = Some(object.clone()),
            ReviewEvent::Finished { .. } => *crate::lock(&self.0) = None,
            _ => {}
        }
    }

    fn unfinished(&self) -> Option<String> {
        crate::lock(&self.0).clone()
    }
}

/// An object listed as under review until this is dropped, however its review ends.
struct InFlight<'a> {
    set: &'a Mutex<std::collections::BTreeSet<String>>,
    key: String,
}

impl<'a> InFlight<'a> {
    /// Lists `key`; none when it is listed already.
    fn enter(set: &'a Mutex<std::collections::BTreeSet<String>>, key: String) -> Option<Self> {
        // The lock is released before an InFlight exists: one dropped under it would deadlock.
        let fresh = crate::lock(set).insert(key.clone());
        fresh.then(|| Self { set, key })
    }
}

impl Drop for InFlight<'_> {
    fn drop(&mut self) {
        crate::lock(self.set).remove(&self.key);
    }
}

/// The pin number of each object of `site`, below 2^20: [`pin_id`], moved on to the next free
/// number when another object has it. Objects are taken in name order, so the numbers do not
/// depend on the rows' order and a click on a pin published earlier still names its object.
#[must_use]
pub fn pin_ids(site: &Site) -> BTreeMap<&str, usize> {
    let names: BTreeSet<&str> = site.objects.iter().map(|o| o.object.as_str()).collect();
    let mut taken = BTreeSet::new();
    names
        .into_iter()
        .map(|name| {
            let mut k = pin_id(name);
            while !taken.insert(k) {
                k = (k + 1) & 0xf_ffff;
            }
            (name, k)
        })
        .collect()
}

/// An object's first choice of pin number, below 2^20.
fn pin_id(object: &str) -> usize {
    // FNV-1a, folded to 20 bits; a defect marker's 100 k + n stays inside an i32.
    let hash = object.bytes().fold(0x811c_9dc5_u32, |h, b| {
        (h ^ u32::from(b)).wrapping_mul(0x0100_0193)
    });
    usize::try_from((hash >> 20) ^ (hash & 0xf_ffff)).unwrap_or(0) & 0xf_ffff
}

/// A pin per reviewed object in its verdict's colour, 0.4 m above its box, with its id and
/// verdict as text, and a red marker per defect at its item's band height (a band, not a found
/// spot: the answers cite frames, not pixels), numbered `100 k + n` for the object's pin number
/// `k` ([`pin_ids`]); the first marker clears what an earlier set left.
fn pins(site: &Site, frame: &str, checklist: Option<&Checklist>) -> Value {
    let header = json!({ "frame_id": frame, "stamp": { "sec": 0, "nanosec": 0 } });
    let mut markers = vec![json!({ "header": header, "action": 3 })];
    let ids = pin_ids(site);
    for o in &site.objects {
        let k = ids[o.object.as_str()];
        let (Some([px, py, pz, yaw]), Some([_, _, height])) = (o.pose, o.size) else {
            continue;
        };
        let top = pz + height / 2.0 + 0.4;
        let (red, green, blue) = match o.final_verdict {
            Verdict::Pass => (0.243, 0.780, 0.541),
            Verdict::Fail => (0.949, 0.376, 0.365),
            Verdict::NeedsReview => (0.953, 0.651, 0.169),
        };
        let at = |height_m: f64| {
            json!({ "position": { "x": px, "y": py, "z": height_m },
                    "orientation": { "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0 } })
        };
        let id = i32::try_from(k).unwrap_or(i32::MAX);
        markers.push(json!({
            "header": header, "ns": "verdict", "id": id, "type": 2, "action": 0, "pose": at(top),
            "scale": { "x": 0.25, "y": 0.25, "z": 0.25 },
            "color": { "r": red, "g": green, "b": blue, "a": 1.0 },
        }));
        markers.push(json!({
            "header": header, "ns": "verdict_text", "id": id, "type": 9, "action": 0,
            "pose": at(top + 0.3), "scale": { "x": 0.0, "y": 0.0, "z": 0.2 },
            "color": { "r": 1.0, "g": 1.0, "b": 1.0, "a": 1.0 },
            "text": format!("{} {}", o.object, word(o.final_verdict)),
        }));
        let (c, s) = (yaw.cos(), yaw.sin());
        for (n, item) in o.defects.iter().enumerate() {
            let Some(z) = checklist.and_then(|list| band_height(list, item, pz, height)) else {
                continue;
            };
            // A quarter metre apart along the object's long side, so two defects do not overlap.
            #[expect(clippy::cast_precision_loss, reason = "a handful of defects")]
            let step = 0.25 * n as f64;
            let at = json!({ "position": { "x": px + step * c, "y": py + step * s, "z": z },
                             "orientation": { "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0 } });
            let above = json!({ "position": { "x": px + step * c, "y": py + step * s, "z": z + 0.2 },
                                "orientation": { "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0 } });
            let defect_id = k
                .checked_mul(100)
                .and_then(|m| m.checked_add(n))
                .and_then(|m| i32::try_from(m).ok())
                .unwrap_or(i32::MAX);
            markers.push(json!({
                "header": header, "ns": "defect", "id": defect_id, "type": 2, "action": 0,
                "pose": at, "scale": { "x": 0.18, "y": 0.18, "z": 0.18 },
                "color": { "r": 0.949, "g": 0.376, "b": 0.365, "a": 1.0 },
            }));
            markers.push(json!({
                "header": header, "ns": "defect_text", "id": defect_id, "type": 9, "action": 0,
                "pose": above, "scale": { "x": 0.0, "y": 0.0, "z": 0.15 },
                "color": { "r": 1.0, "g": 0.85, "b": 0.85, "a": 1.0 }, "text": item,
            }));
        }
    }
    json!({ "markers": markers })
}

/// The height of the middle of an item's first band on an object centred at `centre_z`, m.
fn band_height(checklist: &Checklist, item: &str, centre_z: f64, height: f64) -> Option<f64> {
    let band = *checklist
        .items
        .iter()
        .find(|i| i.id == item)?
        .bands
        .first()?;
    let (bottom, top) = (centre_z - height / 2.0, centre_z + height / 2.0);
    let b = &checklist.bands;
    Some(match band {
        Band::Bottom => bottom + b.bottom_m.min(height) / 2.0,
        Band::Top => top - b.top_m.min(height) / 2.0,
        Band::Middle => f64::midpoint(bottom + b.bottom_m, top - b.top_m),
    })
}

fn word(v: Verdict) -> &'static str {
    match v {
        Verdict::Pass => "PASS",
        Verdict::Fail => "FAIL",
        Verdict::NeedsReview => "NEEDS_REVIEW",
    }
}

/// A verdict as the model reads it.
fn summary(v: &VerdictFile) -> Value {
    let o = &v.outcome;
    json!({
        "object": v.object,
        "verdict": word(o.verdict),
        "final": word(o.final_verdict),
        "decided_by": o.decided_by,
        "fails_because": o.reasons,
        "pass_lacks": o.unmet.iter().map(|u| &u.sentence).collect::<Vec<_>>(),
        "calls": v.calls,
        "usd": v.usd,
    })
}

fn line(o: &SiteObject) -> String {
    let why = o.reasons.first().or_else(|| o.unmet.first());
    match why {
        Some(why) => format!("{}: {} ({why})", o.object, word(o.final_verdict)),
        None => format!("{}: {}", o.object, word(o.final_verdict)),
    }
}

const ID_RULE: &str = "`object` must be an id of letters, digits, `-` and `_`";

fn object_arg(args: &Value) -> Result<&str, String> {
    args.get("object")
        .and_then(Value::as_str)
        .filter(|id| super::safe_id(id))
        .ok_or_else(|| ID_RULE.to_owned())
}

/// `review_object`.
struct ReviewTool {
    shared: Arc<Shared>,
    spec: ToolSpec,
}

#[async_trait]
impl Tool for ReviewTool {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        let object = match object_arg(&args) {
            Ok(id) => id,
            Err(e) => return ToolOutcome::failed(e),
        };
        let run = args.get("run").and_then(Value::as_str);
        let reviewed = match self.shared.run_dir(run) {
            // Its own task, so a turn stopped at its time limit does not stop the review half
            // way: that would leave the object with no verdict, the last one cleared at the start.
            Ok(dir) => {
                let (shared, object) = (Arc::clone(&self.shared), object.to_owned());
                detached(async move { shared.review(&dir, &object, None).await })
                    .await
                    .and_then(|reviewed| reviewed)
            }
            Err(e) => Err(e),
        };
        match reviewed {
            Ok(v) => {
                let site = crate::lock(&self.shared.site).clone();
                let message = site
                    .objects
                    .iter()
                    .find(|o| o.object == v.object)
                    .map_or_else(|| word(v.outcome.final_verdict).to_owned(), line);
                let mut out = ToolOutcome::ok(summary(&v));
                out.message = message;
                out
            }
            Err(e) => ToolOutcome::failed(e),
        }
    }
}

/// `review_status`.
struct StatusTool {
    shared: Arc<Shared>,
    spec: ToolSpec,
}

#[async_trait]
impl Tool for StatusTool {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        let run = match self.shared.run_dir(args.get("run").and_then(Value::as_str)) {
            Ok(dir) => dir,
            Err(e) => return ToolOutcome::failed(e),
        };
        let config = &self.shared.config;
        let site = Site::gather(&run, config);
        let wanted = args.get("object").and_then(Value::as_str);
        let objects: Vec<&SiteObject> = site
            .objects
            .iter()
            .filter(|o| wanted.is_none_or(|w| w == o.object))
            .collect();
        if let (Some(w), true) = (wanted, objects.is_empty()) {
            return ToolOutcome::ok(json!({ "object": w, "verdict": "not reviewed yet" }));
        }
        let mut out = ToolOutcome::ok(json!({
            "run": run.file_name().map(|n| n.to_string_lossy().into_owned()),
            "objects": objects,
            "calls": site.calls,
            "usd": site.usd,
        }));
        out.message = objects
            .iter()
            .map(|o| line(o))
            .collect::<Vec<_>>()
            .join("; ");
        out
    }
}

/// `ReviewObject`, the mission step.
struct ReviewStep {
    shared: Arc<Shared>,
}

#[async_trait]
impl NativeSkill for ReviewStep {
    fn skill(&self) -> Value {
        let noun = self.shared.noun();
        let max = self
            .shared
            .files
            .as_ref()
            .map_or(600, |f| f.rules.object_timeout_s)
            + 60;
        json!({
            "name": "ReviewObject",
            "description": format!(
                "Review an inspected {noun}'s photos against the checklist and give its verdict \
                 (PASS, FAIL or NEEDS_REVIEW) with the reasons. Run it after the {noun}'s \
                 inspection views; it does not move the robot."
            ),
            "args": [{ "name": "object", "type": "string",
                       "description": format!("The {noun}'s id.") }],
            "outputs": [{ "name": "verdict", "type": "string",
                          "description": "PASS, FAIL or NEEDS_REVIEW." }],
            "requires": [], "effects": [], "resources": [], "risk": "observe",
            "idempotent": true, "max_duration_s": max, "template": "ReviewObject",
            "native": "Review",
        })
    }

    async fn run(
        &self,
        args: &BTreeMap<String, String>,
        ctl: &Control,
    ) -> Result<BTreeMap<String, String>, crate::integrations::Failed> {
        let object = args
            .get("object")
            .filter(|id| super::safe_id(id))
            .ok_or_else(|| ID_RULE.to_owned())?;
        let run = self.shared.run_dir(None)?;
        // Its own task: a deadline that drops this step must not cancel the review half written.
        let (shared, object, stop) = (Arc::clone(&self.shared), object.clone(), ctl.stop.clone());
        let verdict =
            detached(async move { shared.review(&run, &object, Some(stop)).await }).await??;
        Ok(BTreeMap::from([(
            "verdict".to_owned(),
            word(verdict.outcome.final_verdict).to_owned(),
        )]))
    }
}

#[async_trait]
impl Integration for Review {
    fn id(&self) -> &'static str {
        "review"
    }

    fn tools(&self) -> Vec<Arc<dyn Tool>> {
        let noun = self.shared.noun();
        let timeout = self
            .shared
            .files
            .as_ref()
            .map_or(600, |f| f.rules.object_timeout_s)
            + 30;
        let mut review = ToolSpec::new(
            "review_object",
            &format!(
                "Review a {noun}'s stored photos against the checklist with vision models and \
                 give its verdict, PASS, FAIL or NEEDS_REVIEW, with the reasons. Use it once the \
                 {noun}'s inspection views are taken. A verdict comes only from this tool or \
                 review_status, never from your own reading of the photos."
            ),
            json!({
                "type": "object",
                "properties": {
                    "object": { "type": "string", "description": format!("The {noun}'s id.") },
                    "run": { "type": "string", "description": "A run's folder name; the newest run when left out." },
                },
                "required": ["object"],
            }),
            Risk::Observe,
        );
        review.timeout = Duration::from_secs(timeout);
        let status = ToolSpec::new(
            "review_status",
            &format!(
                "The verdicts given so far in the newest run (or a named one): per {noun} its \
                 verdict, why it fails or what a pass still lacks, and the cost. With an \
                 object id, that one only."
            ),
            json!({
                "type": "object",
                "properties": {
                    "object": { "type": "string", "description": format!("A {noun}'s id.") },
                    "run": { "type": "string", "description": "A run's folder name; the newest run when left out." },
                },
            }),
            Risk::Observe,
        );
        vec![
            Arc::new(ReviewTool {
                shared: Arc::clone(&self.shared),
                spec: review,
            }),
            Arc::new(StatusTool {
                shared: Arc::clone(&self.shared),
                spec: status,
            }),
        ]
    }

    fn status(&self) -> Vec<String> {
        if let Err(e) = &self.shared.files {
            return vec![format!("Review: off ({e})")];
        }
        let site = crate::lock(&self.shared.site);
        let count = |v: Verdict| site.objects.iter().filter(|o| o.final_verdict == v).count();
        vec![format!(
            "Review: {} {}s reviewed, {} FAIL, {} NEEDS_REVIEW, {} PASS",
            site.objects.len(),
            self.shared.noun(),
            count(Verdict::Fail),
            count(Verdict::NeedsReview),
            count(Verdict::Pass),
        )]
    }

    async fn stop(&self) -> Vec<String> {
        Vec::new()
    }

    fn attach(&self, session: &SessionHandle) {
        let _ = self.shared.session.set(session.clone());
        if let Some(auto) = self.shared.config.auto.clone() {
            let shared = Arc::clone(&self.shared);
            tokio::spawn(shared.review_inspected(auto, session.subscribe()));
        }
    }

    fn natives(&self) -> Vec<Arc<dyn NativeSkill>> {
        vec![Arc::new(ReviewStep {
            shared: Arc::clone(&self.shared),
        })]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_ended_inspection_step_names_the_object_to_review() {
        let auto = AutoReview {
            skill: "InspectLadder".to_owned(),
            arg: "ladder".to_owned(),
        };
        let step = |id: &str, skill: &str, ladder: &str| PlannedStep {
            id: id.to_owned(),
            skill: skill.to_owned(),
            args: vec![crate::mission::plan::StepArg {
                name: "ladder".to_owned(),
                value: ladder.to_owned(),
            }],
            ..PlannedStep::default()
        };
        let progress = |step: &str, node: &str, status: &str| Event::MissionProgress {
            id: "m1".to_owned(),
            step: step.to_owned(),
            node: node.to_owned(),
            path: String::new(),
            status: status.to_owned(),
            elapsed_s: 1.0,
        };
        let mut seen = Inspections::default();
        seen.ended(
            &auto,
            &Event::MissionPlanned {
                hash: "h".to_owned(),
                intent: String::new(),
                steps: vec![
                    step("s1", "GoToLadder", "L1"),
                    step("s2", "InspectLadder", "L2"),
                ],
                worst_case_s: 1.0,
                concerns: Vec::new(),
                by_job: false,
            },
        );
        seen.ended(
            &auto,
            &Event::MissionStarted {
                id: "m1".to_owned(),
                hash: "h".to_owned(),
            },
        );
        assert_eq!(seen.ended(&auto, &progress("s2", "", "running")), None);
        assert_eq!(seen.ended(&auto, &progress("s2", "Wait", "success")), None);
        assert_eq!(seen.ended(&auto, &progress("s1", "", "success")), None);
        assert_eq!(
            seen.ended(&auto, &progress("s2", "", "success")),
            Some("L2".to_owned())
        );
    }

    #[test]
    fn a_second_review_of_an_object_under_review_is_refused_until_it_ends() {
        let set = Mutex::new(std::collections::BTreeSet::new());
        let first = InFlight::enter(&set, "run/L3".to_owned());
        assert!(first.is_some());
        assert!(InFlight::enter(&set, "run/L3".to_owned()).is_none());
        assert!(InFlight::enter(&set, "run/L4".to_owned()).is_some());
        drop(first);
        assert!(InFlight::enter(&set, "run/L3".to_owned()).is_some());
    }

    #[test]
    fn pins_take_the_verdicts_colour_and_skip_objects_without_a_pose() {
        let object = |id: &str, v: Verdict, pose: Option<[f64; 4]>| SiteObject {
            object: id.to_owned(),
            verdict: v,
            final_verdict: v,
            decided_by: None,
            reasons: Vec::new(),
            unmet: Vec::new(),
            calls: 3,
            usd: 0.0,
            unreviewed: false,
            model: None,
            pose,
            size: Some([1.0, 0.6, 2.0]),
            overview: None,
            defects: Vec::new(),
            kind: None,
        };
        let site = Site {
            objects: vec![
                object("L2", Verdict::Fail, Some([1.0, 2.0, 1.0, 0.0])),
                object("L5", Verdict::Pass, None),
            ],
            calls: 6,
            usd: 0.0,
        };
        let msg = pins(&site, "map", None);
        let markers = msg["markers"].as_array().unwrap();
        assert_eq!(
            markers.len(),
            3,
            "a clear, then the sphere and the text of L2"
        );
        assert_eq!(markers[0]["action"], 3);
        assert_eq!(markers[1]["ns"], "verdict");
        assert!((markers[1]["pose"]["position"]["z"].as_f64().unwrap() - 2.4).abs() < 1e-9);
        assert!((markers[1]["color"]["r"].as_f64().unwrap() - 0.949).abs() < 1e-9);
        assert_eq!(markers[2]["text"], "L2 FAIL");
        assert_eq!(line(&site.objects[0]), "L2: FAIL");
    }

    #[test]
    fn defects_sit_at_their_bands_height_and_skip_unknown_items() {
        let checklist: Checklist = toml::from_str(crate::review::checklist::tests::SMALL).unwrap();
        let site = Site {
            objects: vec![SiteObject {
                object: "L2".to_owned(),
                verdict: Verdict::Fail,
                final_verdict: Verdict::Fail,
                decided_by: None,
                reasons: Vec::new(),
                unmet: Vec::new(),
                calls: 3,
                usd: 0.0,
                unreviewed: false,
                model: None,
                pose: Some([1.0, 2.0, 1.0, 0.0]),
                size: Some([1.0, 0.6, 2.0]),
                overview: None,
                defects: vec![
                    "feet".to_owned(),
                    "spreaders".to_owned(),
                    "nonsense".to_owned(),
                ],
                kind: None,
            }],
            calls: 3,
            usd: 0.0,
        };
        let msg = pins(&site, "map", Some(&checklist));
        let defects: Vec<&Value> = msg["markers"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|m| m["ns"] == "defect")
            .collect();
        assert_eq!(
            defects.len(),
            2,
            "feet and spreaders; an unknown item has no band"
        );
        // Box from z 0 to 2: the bottom band (0.4 m) centres at 0.2, the middle at 1.0.
        assert_eq!(defects[0]["pose"]["position"]["z"], json!(0.2));
        assert_eq!(defects[1]["pose"]["position"]["z"], json!(1.0));
        assert_eq!(defects[1]["pose"]["position"]["x"], json!(1.25));
        let k = pin_ids(&site)["L2"];
        assert_eq!(defects[1]["id"], json!(k * 100 + 1));
        assert!(k < 1 << 20);
    }

    #[test]
    fn a_review_that_started_and_did_not_finish_is_unfinished() {
        let open = Open::default();
        assert_eq!(open.unfinished(), None);
        open.note(&ReviewEvent::Started {
            object: "L1".to_owned(),
            run: PathBuf::from("/r"),
        });
        assert_eq!(open.unfinished(), Some("L1".to_owned()));
        open.note(&ReviewEvent::Finished {
            object: "L1".to_owned(),
            calls: 1,
            usd: 0.0,
            seconds: 1.0,
        });
        assert_eq!(open.unfinished(), None);
    }

    fn row(id: &str) -> SiteObject {
        SiteObject {
            object: id.to_owned(),
            verdict: Verdict::Pass,
            final_verdict: Verdict::Pass,
            decided_by: None,
            reasons: Vec::new(),
            unmet: Vec::new(),
            calls: 0,
            usd: 0.0,
            unreviewed: false,
            model: None,
            pose: None,
            size: None,
            overview: None,
            defects: Vec::new(),
            kind: None,
        }
    }

    #[test]
    fn two_objects_whose_hashes_collide_get_different_pins_whatever_the_row_order() {
        let mut seen = BTreeMap::new();
        let (a, b) = (0..)
            .find_map(|i| {
                let name = format!("o{i}");
                seen.insert(pin_id(&name), name.clone())
                    .map(|first| (first, name))
            })
            .expect("a collision among 2^20 numbers");
        let site = |first: &str, second: &str| Site {
            objects: vec![row(first), row(second)],
            calls: 0,
            usd: 0.0,
        };
        let (forward, backward) = (site(&a, &b), site(&b, &a));
        let ids = pin_ids(&forward);
        assert_ne!(ids[a.as_str()], ids[b.as_str()]);
        assert_eq!(ids, pin_ids(&backward));
    }

    #[test]
    fn a_review_or_replay_folder_does_not_make_an_older_run_the_newest() {
        let runs = tempfile::tempdir().unwrap();
        let at = |secs: u64| SystemTime::UNIX_EPOCH + Duration::from_secs(secs);
        let record = |run: &str, secs: u64| {
            let dir = runs.path().join(run);
            std::fs::create_dir_all(&dir).unwrap();
            let file = std::fs::File::create(dir.join("events.jsonl")).unwrap();
            file.set_modified(at(secs)).unwrap();
        };
        record("old", 1_000);
        record("new", 2_000);
        // Written last, so the old run's folder is the most recently modified.
        std::fs::create_dir(runs.path().join("old/review")).unwrap();
        std::fs::create_dir(runs.path().join("old/replays")).unwrap();
        let found = runs_newest_first(runs.path()).unwrap();
        assert_eq!(found, [runs.path().join("new"), runs.path().join("old")]);
    }

    #[test]
    fn a_changed_verdict_changes_the_fingerprint() {
        let run = tempfile::tempdir().unwrap();
        let dir = run.path().join("review/L1");
        std::fs::create_dir_all(&dir).unwrap();
        let verdict = std::fs::File::create(dir.join("verdict.json")).unwrap();
        let before = fingerprint(run.path());
        verdict
            .set_modified(SystemTime::now() + Duration::from_mins(1))
            .unwrap();
        assert_ne!(fingerprint(run.path()), before);
    }

    #[tokio::test]
    async fn detached_work_ends_when_the_wait_for_it_is_dropped() {
        let (tx, rx) = tokio::sync::oneshot::channel();
        let work = detached(async move {
            tokio::time::sleep(Duration::from_millis(50)).await;
            let _ = tx.send(7);
        });
        assert!(
            tokio::time::timeout(Duration::from_millis(1), work)
                .await
                .is_err()
        );
        assert_eq!(rx.await, Ok(7));
    }
}
