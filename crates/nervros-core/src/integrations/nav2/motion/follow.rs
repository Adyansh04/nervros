//! Following something that moves, at a set distance behind it.
//!
//! The robot walks along the target's own trail: where the target went is free floor, and leads
//! round corners. Each stretch is a walk that Nav2 plans, sent anew as the target moves on, so its
//! costmaps, the zones and the speed limits hold as on any other walk.

use std::collections::VecDeque;
use std::f64::consts::TAU;
use std::time::Duration;

use nervros_ros::GoalStatus;
use serde_json::{Value, json};
use tokio::sync::oneshot;
use tokio::time::Instant;

use super::{DRAWN_Z, Motions, ended, spin};
use crate::integrations::{Control, Failed, PAUSE_SETTLE, Underway};
use crate::profile::{TrackConfig, WorldConfig};

/// How often it looks where the target is, and what that asks of the robot.
const TICK: Duration = Duration::from_millis(200);
/// How old a place of the target may be and still be where it is.
const FRESH: Duration = Duration::from_secs(1);
/// How long the world model is asked to keep the target in sight, and how often that is renewed.
const KEEP_S: f64 = 10.0;
const RENEW_EVERY: Duration = Duration::from_secs(4);
const ASK_WAIT: Duration = Duration::from_secs(3);

/// Unseen for this long, a target that was walking is out of sight, s; one that stood may only be
/// hidden for a moment, or too near for the cameras.
const GONE_WALKING_S: f64 = 1.5;
const GONE_STANDING_S: f64 = 5.0;
/// How far the target moves before its trail gets a new point, m: more than the sightings of a
/// standing one waver by.
const TRAIL_STEP_M: f64 = 0.15;
/// Unseen for longer than this, s, and seen again farther off than this, m, nobody knows its way.
const GAP_S: f64 = 2.0;
const GAP_M: f64 = 1.0;
const TRAIL_MAX: usize = 200;
/// The last of its points are drawn, no more often than this: each drawing goes into the session's
/// log.
const DRAWN_POINTS: usize = 40;
const DRAW_EVERY: Duration = Duration::from_secs(1);
/// Its trail this far back from where it is says which way it goes, m.
const WAY_M: f64 = 0.3;
/// Its trail gets a point this often at least while it walks, s.
const WALKING_S: f64 = 1.0;
/// The robot is at a point this near to it, m: past Nav2's goal tolerance, within which a walk ends
/// as soon as it is sent.
const THERE_M: f64 = 0.6;
/// How much farther off than asked the target is when the robot sets out, and how much nearer when
/// it stops short, m: Nav2 slows down on its own towards the end of the way.
const AGAIN_M: f64 = THERE_M;
const TOO_NEAR_M: f64 = 0.2;
/// How far to a side of its heading the target may be before the robot turns to it, rad: well
/// inside a camera's view.
const FACE_RAD: f64 = 0.35;
/// How far before a zone the target went into the robot stops, m.
const ZONE_MARGIN_M: f64 = 0.5;
/// How long the target stands before it counts as having stopped, s, and how far it went first, m.
const STOPPED_S: f64 = 10.0;
const SET_OUT_M: f64 = 1.0;
/// With every way to find it tried, the robot looks round again this often, s: it may come back.
const LOOK_AGAIN_S: f64 = 15.0;

/// A walk is sent anew once its end has moved this far, m, and no more often than this.
const RESEND_M: f64 = 0.25;
const RESEND_EVERY: Duration = Duration::from_secs(1);
/// How long after a failed motion the next one is sent, and how many walks may fail one after the
/// other from one spot.
const RETRY_AFTER: Duration = Duration::from_secs(2);
const MAX_FAILURES: u32 = 5;
/// A walk has failed when the robot has not come this far, m, in this time: Nav2 tries for longer to
/// reach a place that something stands on, and a moving target is gone by then.
const HEADWAY_M: f64 = 0.2;
const HEADWAY_IN: Duration = Duration::from_secs(8);

/// A point on the map, m.
type Point = (f64, f64);

fn dist(a: Point, b: Point) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// The point `metres` from `from` towards `to`.
fn towards(from: Point, to: Point, metres: f64) -> Point {
    let share = metres / dist(from, to).max(1e-6);
    (
        from.0 + (to.0 - from.0) * share,
        from.1 + (to.1 - from.1) * share,
    )
}

fn heading(from: Point, to: Point) -> f64 {
    (to.1 - from.1).atan2(to.0 - from.0)
}

/// `angle` as a turn of at most half a circle, rad.
fn turn(angle: f64) -> f64 {
    let turn = angle.rem_euclid(TAU);
    if turn > TAU / 2.0 { turn - TAU } else { turn }
}

/// What to follow, and how.
#[derive(Debug, Clone, Copy)]
pub(super) struct Wanted<'a> {
    /// What it is in words, its id in the world model, or a TF frame that tracks it.
    pub(super) target: &'a str,
    /// How far to stay from it, m.
    pub(super) distance_m: f64,
    /// How long at most, s.
    pub(super) seconds: f64,
    /// Ends also once the target has stopped.
    pub(super) until_it_stops: bool,
}

/// What the robot does about the target.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Act {
    Stand,
    /// Walks to a pose on the map: x, y, heading.
    Walk(f64, f64, f64),
    /// Turns to the target by this much, rad, positive left.
    Face(f64),
    /// Turns once round to find it, starting to this side.
    LookRound(f64),
}

/// What is known of the target, and what that asks of the robot.
#[derive(Debug)]
struct Pursuit {
    distance_m: f64,
    /// Its clock, s from its start, which stands while the mission is paused.
    now_s: f64,
    /// Where the target was last seen, and when.
    seen: Option<(Point, f64)>,
    /// Where it was seen first, until it has gone from there.
    began: Option<Point>,
    /// Where it went, each point [`TRAIL_STEP_M`] or more from the one before, and when.
    trail: VecDeque<(Point, f64)>,
    /// The robot is on its way to the target.
    walking: bool,
    /// What is left to try for a target out of sight, while it is.
    search: Option<VecDeque<Act>>,
    /// When the last of that was tried.
    tried_s: f64,
}

impl Pursuit {
    fn new(distance_m: f64) -> Self {
        Self {
            distance_m,
            now_s: 0.0,
            seen: None,
            began: None,
            trail: VecDeque::new(),
            walking: false,
            search: None,
            tried_s: 0.0,
        }
    }

    /// The target is at `at` now.
    fn sighted(&mut self, at: Point) {
        if self.seen.is_none() {
            self.began = Some(at);
        }
        self.began = self.began.filter(|from| dist(*from, at) < SET_OUT_M);
        // Out of sight it may have gone round a corner: a line across the gap may lie in a wall.
        let gap =
            |(last, last_s): (Point, f64)| self.now_s - last_s > GAP_S && dist(last, at) > GAP_M;
        if self.seen.is_some_and(gap) {
            self.trail.clear();
        }
        self.seen = Some((at, self.now_s));
        self.search = None;
        let last = self.trail.back();
        if last.is_none_or(|(last, _)| dist(*last, at) >= TRAIL_STEP_M) {
            if self.trail.len() == TRAIL_MAX {
                self.trail.pop_front();
            }
            self.trail.push_back((at, self.now_s));
        }
    }

    /// The end of the target's trail, to draw, to the centimetre.
    fn drawn(&self) -> Vec<[f64; 3]> {
        let cm = |v: f64| (v * 100.0).round() / 100.0;
        let earlier = self.trail.len().saturating_sub(DRAWN_POINTS);
        self.trail
            .iter()
            .skip(earlier)
            .map(|((x, y), _)| [cm(*x), cm(*y), DRAWN_Z])
            .collect()
    }

    /// Why the pursuit of `target` ends without it.
    fn lost(&self, target: &str) -> String {
        match self.seen {
            None => format!("it has seen no `{target}` in {:.0} s", self.now_s),
            Some(((x, y), _)) => format!(
                "it lost sight of `{target}` {:.0} s ago, last seen at ({x:.1}, {y:.1})",
                self.unseen_s()
            ),
        }
    }

    /// How long the target has not been seen, from the start when it never was, s.
    fn unseen_s(&self) -> f64 {
        self.now_s - self.seen.map_or(0.0, |(_, at)| at)
    }

    /// Whether the target has walked and stopped, as far as its sightings go, and the robot with it.
    fn has_stopped(&self) -> bool {
        let stood = self.seen.zip(self.trail.back());
        !self.walking
            && self.began.is_none()
            && stood.is_some_and(|((_, seen), (_, moved))| seen - moved >= STOPPED_S)
    }

    /// Which way the target was going when it was last seen, rad; none when it stood.
    fn way(&self) -> Option<f64> {
        let ((at, seen), (_, moved)) = self.seen.zip(self.trail.back())?;
        if seen - moved > WALKING_S {
            return None;
        }
        let from = |(p, _): &&(Point, f64)| dist(*p, at) >= WAY_M;
        let (from, _) = self.trail.iter().rev().find(from)?;
        Some(heading(*from, at))
    }

    /// The motion for `act` has ended by itself.
    fn done(&mut self, act: Act) {
        match &mut self.search {
            Some(left) if left.front() == Some(&act) => {
                left.pop_front();
                self.tried_s = self.now_s;
            }
            _ if matches!(act, Act::Walk(..)) => self.walking = false,
            _ => {}
        }
    }

    /// What the robot, at x, y and heading `robot`, does now, going nowhere `allowed` says no to.
    fn next(&mut self, robot: (f64, f64, f64), allowed: impl Fn(Point) -> bool) -> Act {
        let here = (robot.0, robot.1);
        let gone = match self.seen {
            Some(_) if self.way().is_none() => self.unseen_s() > GONE_STANDING_S && !self.walking,
            _ => self.unseen_s() > GONE_WALKING_S,
        };
        if !gone {
            return self.keep_up(robot, &allowed);
        }
        self.walking = false;
        let mut left = match self.search.take() {
            Some(left) => left,
            None => self.ways_to_find_it(robot),
        };
        // A walk to where it stands already, or to where it may not go, shows nothing new.
        while let Some(Act::Walk(x, y, _)) = left.front()
            && (dist(here, (*x, *y)) <= THERE_M || !allowed((*x, *y)))
        {
            left.pop_front();
        }
        if left.is_empty() && self.now_s - self.tried_s > LOOK_AGAIN_S {
            left.push_back(Act::LookRound(TAU));
        }
        let act = left.front().copied().unwrap_or(Act::Stand);
        self.search = Some(left);
        act
    }

    /// Follows a target in sight.
    fn keep_up(&mut self, robot: (f64, f64, f64), allowed: &impl Fn(Point) -> bool) -> Act {
        let Some((at, _)) = self.seen else {
            return Act::Stand;
        };
        let here = (robot.0, robot.1);
        let off = dist(here, at);
        let stand_off = self.stand_off(here, allowed);
        if off < self.distance_m - TOO_NEAR_M {
            self.walking = false;
        } else if off > self.distance_m + AGAIN_M {
            // At the edge of a zone the target is in, the robot is as near as it may get.
            self.walking |= stand_off.is_some_and(|p| dist(here, p) > THERE_M);
        }
        if let Some(p) = stand_off.filter(|_| self.walking) {
            return Act::Walk(p.0, p.1, heading(p, at));
        }
        let aside = turn(heading(here, at) - robot.2);
        if aside.abs() > FACE_RAD {
            Act::Face(aside)
        } else {
            Act::Stand
        }
    }

    /// Where to stand for the target: where its trail was last the set distance from it. Straight
    /// back towards the robot when it has not come that far, or came this way and its trail lies
    /// behind it. When it is in a zone, a little before the place where it went in.
    fn stand_off(&self, here: Point, allowed: &impl Fn(Point) -> bool) -> Option<Point> {
        let (at, _) = self.seen?;
        let point = self
            .behind()
            .filter(|p| dist(here, *p) < dist(here, at))
            .unwrap_or_else(|| towards(at, here, self.distance_m));
        if allowed(point) {
            return Some(point);
        }
        let mut before = self
            .trail
            .iter()
            .rev()
            .map(|(p, _)| *p)
            .skip_while(|p| !allowed(*p));
        let edge = before.next()?;
        before.find(|p| dist(*p, edge) >= ZONE_MARGIN_M && allowed(*p))
    }

    /// The last point of the trail that lies the set distance from the target; none when all of it is
    /// nearer. Measured straight, not along the trail, which a target that turns back folds.
    fn behind(&self) -> Option<Point> {
        let (at, _) = self.seen?;
        let mut nearer = at;
        for (past, _) in self.trail.iter().rev() {
            let (off, off_nearer) = (dist(at, *past), dist(at, nearer));
            if off >= self.distance_m {
                let share = (self.distance_m - off_nearer) / (off - off_nearer).max(1e-6);
                return Some(towards(nearer, *past, share * dist(nearer, *past)));
            }
            nearer = *past;
        }
        None
    }

    /// What to try for a target out of sight, in order.
    fn ways_to_find_it(&self, robot: (f64, f64, f64)) -> VecDeque<Act> {
        let here = (robot.0, robot.1);
        let round = |to: Point| {
            let aside = turn(heading(here, to) - robot.2);
            Act::LookRound(TAU.copysign(aside))
        };
        let Some((last, _)) = self.seen else {
            return [Act::LookRound(TAU)].into();
        };
        // One that stood is likely there still: it is looked for, never walked up to.
        let Some(way) = self.way() else {
            return [round(last)].into();
        };
        let round = round((last.0 + way.cos(), last.1 + way.sin()));
        let on = Act::Walk(last.0, last.1, way);
        if dist(here, last) <= self.distance_m {
            // It went from beside the robot, so a turn shows it before a walk does.
            [round, on, round].into()
        } else {
            [on, round].into()
        }
    }
}

/// Where the places of the target come from.
enum Eyes {
    /// A TF frame something keeps on it.
    Frame(String),
    /// The world model, whose cameras look for it.
    World {
        topic: String,
        /// The stamp of the last place taken, s.
        taken_s: f64,
        looking: Looking,
    },
}

/// Asks the world model to look for a target, again and again until it is dropped.
struct Looking {
    until: oneshot::Sender<()>,
    task: tokio::task::JoinHandle<()>,
}

impl Looking {
    /// Lets go of the target, so that the cameras look for everything again.
    async fn end(self) {
        let Self { until, task } = self;
        drop(until);
        let _ = tokio::time::timeout(ASK_WAIT, task).await;
    }
}

/// How the world model is asked, by the robot it calls `asker`, to look for `target` for `for_s`; an
/// empty target ends it.
fn track(asker: &str, target: &str, for_s: f64) -> Value {
    json!({"target": target, "robot": asker, "for_s": for_s})
}

impl Eyes {
    /// The source of `target`'s places.
    ///
    /// # Errors
    ///
    /// Nothing tells where it is, in words for the operator.
    async fn open(m: &Motions, target: &str) -> Result<Self, String> {
        if m.has_frame(target) {
            return Ok(Self::Frame(target.to_owned()));
        }
        let TrackConfig { service, topic } = m.tracker(target)?.clone();
        let robot = std::sync::Arc::clone(&m.robot);
        let types = WorldConfig::TRACK_TYPE;
        let asker = m.profile.named_to_world().to_owned();
        let answer = robot
            .call(&service, types, track(&asker, target, KEEP_S), ASK_WAIT)
            .await
            .map_err(|e| format!("the world model was not asked to look for `{target}`: {e}"))?;
        if answer["success"].as_bool() != Some(true) {
            return Err(format!(
                "the world model cannot look for `{target}`: {}",
                crate::text(&answer, "message")
            ));
        }
        let (until, mut gone) = oneshot::channel();
        let target = target.to_owned();
        // It ends with the step: however that ends, it drops the sender.
        let task = tokio::spawn(async move {
            while tokio::time::timeout(RENEW_EVERY, &mut gone).await.is_err() {
                let again = track(&asker, &target, KEEP_S);
                if let Err(e) = robot.call(&service, types, again, ASK_WAIT).await {
                    tracing::warn!(%target, error = %e, "the world model was not asked again to look for it");
                }
            }
            let end = track(&asker, "", 0.0);
            let _ = robot.call(&service, types, end, ASK_WAIT).await;
        });
        Ok(Self::World {
            topic,
            taken_s: f64::NEG_INFINITY,
            looking: Looking { until, task },
        })
    }

    /// Where the target is in the map, when something new says so.
    ///
    /// # Errors
    ///
    /// The world model tracks it in another frame.
    async fn look(&mut self, m: &Motions) -> Result<Option<Point>, String> {
        let map = &m.profile.ros.map_frame;
        match self {
            Self::Frame(frame) => {
                let links = m.robot.tf_links();
                let fresh = links
                    .iter()
                    .any(|l| l.child == *frame && (l.is_static || l.age <= FRESH));
                let at = m.robot.transform(map, frame).ok().filter(|_| fresh);
                Ok(at.map(|at| (at.translation[0], at.translation[1])))
            }
            Self::World { topic, taken_s, .. } => {
                let types = "geometry_msgs/msg/PoseStamped";
                let said = m
                    .robot
                    .latest_fresh_shared(topic, types, Duration::ZERO, FRESH);
                let Ok(said) = said.await else {
                    return Ok(None);
                };
                crate::zones::in_map_frame(&said, map)?;
                let stamp_s = crate::stamp_s(&said["header"]["stamp"]);
                let new = stamp_s > *taken_s;
                *taken_s = stamp_s.max(*taken_s);
                let at = &said["pose"]["position"];
                Ok(at["x"].as_f64().zip(at["y"].as_f64()).filter(|_| new))
            }
        }
    }

    async fn close(self) {
        if let Self::World { looking, .. } = self {
            looking.end().await;
        }
    }
}

/// A motion on its way, for an [`Act`].
struct Moving {
    act: Act,
    sent: Instant,
    goal: Underway,
}

impl Moving {
    /// Whether it does for `next` too, as it is.
    fn does_for(&self, next: Act) -> bool {
        match (self.act, next) {
            (Act::Walk(x, y, yaw), Act::Walk(nx, ny, next_yaw)) => {
                let same =
                    dist((x, y), (nx, ny)) < RESEND_M && turn(next_yaw - yaw).abs() < FACE_RAD;
                same || self.sent.elapsed() < RESEND_EVERY
            }
            (Act::Face(_), Act::Face(_) | Act::Stand) | (Act::LookRound(_), Act::LookRound(_)) => {
                true
            }
            _ => false,
        }
    }
}

/// The base's motions, one after another: a newer walk takes the place of the one on its way, and
/// anything else waits until that has ended.
struct Legs<'a> {
    m: &'a Motions,
    moving: Option<Moving>,
    /// Nothing is sent before then: the last motion failed.
    not_before: Instant,
    /// The walks that failed one after the other, and where the robot stood at the first.
    failures: (u32, Point),
    /// Where the robot was when it last got on, and when.
    headway: (Point, Instant),
}

impl<'a> Legs<'a> {
    fn new(m: &'a Motions) -> Self {
        Self {
            m,
            moving: None,
            not_before: Instant::now(),
            failures: (0, (0.0, 0.0)),
            headway: ((0.0, 0.0), Instant::now()),
        }
    }

    /// Reads the feedback of the motion on its way, which nobody needs, for as long as it is
    /// polled: unread it fills its channel, and each message more is an error in the log.
    async fn listen(&mut self) {
        if let Some(moving) = &mut self.moving {
            while moving.goal.feedback.recv().await.is_some() {}
        }
        std::future::pending::<()>().await;
    }

    /// Ends the motion on its way, if any, and waits a moment for the base to be let go of.
    async fn halt(&mut self) -> Result<(), String> {
        let Some(Moving { mut goal, .. }) = self.moving.take() else {
            return Ok(());
        };
        let cancelled = goal.open.cancel().await;
        // One that ended a moment ago has nothing left to cancel, and says so.
        let ended = tokio::time::timeout(PAUSE_SETTLE, goal.result)
            .await
            .is_ok();
        match cancelled {
            Err(e) if !ended => Err(format!(
                "a walk's cancel was not confirmed ({e}); it is retried"
            )),
            _ => Ok(()),
        }
    }

    /// Does `act` from `here`, unless what is on its way does for it.
    ///
    /// # Errors
    ///
    /// A motion could not be stopped, or too many walks failed in a row.
    async fn go(&mut self, act: Act, here: Point) -> Result<(), Failed> {
        if self.moving.as_ref().is_some_and(|m| m.does_for(act)) {
            return Ok(());
        }
        let ((name, action_type), goal) = match act {
            Act::Stand => return Ok(self.halt().await?),
            Act::Walk(x, y, yaw) => (
                ("navigate_to_pose", "nav2_msgs/action/NavigateToPose"),
                json!({"pose": self.m.pose(x, y, yaw), "behavior_tree": ""}),
            ),
            Act::Face(by) | Act::LookRound(by) => (("spin", "nav2_msgs/action/Spin"), spin(by)),
        };
        // Nav2 swaps a walk for a newer one as it goes; two servers would drive at once.
        let walks = |m: &Moving| matches!((m.act, act), (Act::Walk(..), Act::Walk(..)));
        if !self.moving.as_ref().is_some_and(walks) {
            self.halt().await?;
        }
        if Instant::now() < self.not_before {
            return Ok(());
        }
        if self.moving.is_none() {
            self.headway = (here, Instant::now());
        }
        let action = self.m.config.name(name);
        let types = (action.as_str(), action_type);
        match Underway::send(self.m.robot.as_ref(), &self.m.goals, types, goal).await {
            Ok(goal) => {
                let sent = Instant::now();
                if let Some(mut old) = self.moving.replace(Moving { act, sent, goal }) {
                    old.goal.open.ended();
                }
                Ok(())
            }
            Err(why) => self.failed(act, why.into(), here),
        }
    }

    /// The motion that ended since the last call, by itself or for making no headway.
    ///
    /// # Errors
    ///
    /// As [`Self::go`], or the walk was cancelled from outside.
    async fn ended(&mut self, here: Point) -> Result<Option<Act>, Failed> {
        let Some(moving) = &mut self.moving else {
            return Ok(None);
        };
        let act = moving.act;
        if dist(self.headway.0, here) >= HEADWAY_M || !matches!(act, Act::Walk(..)) {
            self.headway = (here, Instant::now());
        }
        let result = match moving.goal.result.try_recv() {
            Err(oneshot::error::TryRecvError::Empty) => {
                if self.headway.1.elapsed() < HEADWAY_IN {
                    return Ok(None);
                }
                self.halt().await?;
                self.failed(act, "a walk to it made no headway".into(), here)?;
                return Ok(Some(act));
            }
            Ok(result) => {
                moving.goal.open.ended();
                result.map_err(|e| e.to_string())
            }
            // Its state is unknown: dropped, it is cancelled, and open until that is answered.
            Err(oneshot::error::TryRecvError::Closed) => Err("Nav2 went away".to_owned()),
        };
        self.moving = None;
        // Not by this step, which waits for its own cancels: somebody wants the robot to stand.
        if let Ok(r) = &result
            && r.status == GoalStatus::Canceled
        {
            return Err("the walk was cancelled from outside".into());
        }
        match result.map_err(Failed::from).and_then(ended) {
            Ok(_) if matches!(act, Act::Walk(..)) => {
                self.failures.0 = 0;
                self.not_before = Instant::now() + RESEND_EVERY;
            }
            Ok(_) => {}
            Err(why) => self.failed(act, why, here)?,
        }
        Ok(Some(act))
    }

    /// Notes that `act` failed from `here`, so that the next motion waits a little.
    fn failed(&mut self, act: Act, why: Failed, here: Point) -> Result<(), Failed> {
        tracing::info!(why = %why.why, ?act, "a motion of the pursuit failed");
        self.not_before = Instant::now() + RETRY_AFTER;
        if !matches!(act, Act::Walk(..)) {
            return Ok(());
        }
        if self.failures.0 == 0 || dist(self.failures.1, here) > THERE_M {
            self.failures = (0, here);
        }
        self.failures.0 += 1;
        if self.failures.0 < MAX_FAILURES {
            Ok(())
        } else {
            Err(why)
        }
    }
}

impl Motions {
    /// Whether something keeps a TF frame called `name`.
    pub(super) fn has_frame(&self, name: &str) -> bool {
        self.robot.tf_links().iter().any(|l| l.child == name)
    }

    /// What finds `target` when it is no TF frame.
    ///
    /// # Errors
    ///
    /// Nothing does, in words for the operator.
    pub(super) fn tracker(&self, target: &str) -> Result<&TrackConfig, String> {
        let world = self.profile.world.as_ref();
        world.and_then(|w| w.track.as_ref()).ok_or_else(|| {
            format!(
                "`{target}` is no TF frame, and this robot's profile names nothing that keeps a \
                 thing in sight (`[world] track`)"
            )
        })
    }

    /// Follows a target until the time is over or it has stopped, as `wanted` says: where it was
    /// last seen.
    ///
    /// # Errors
    ///
    /// It is lost or was never seen, the world model tracks it in another frame, Nav2 finds no way
    /// to it, a walk was cancelled from outside, or the mission was stopped.
    pub(super) async fn follow(
        &self,
        wanted: Wanted<'_>,
        ctl: &Control,
    ) -> Result<Option<Point>, Failed> {
        let mut eyes = Eyes::open(self, wanted.target).await?;
        let followed = self.pursue(&mut eyes, wanted, ctl).await;
        eyes.close().await;
        followed
    }

    async fn pursue(
        &self,
        eyes: &mut Eyes,
        wanted: Wanted<'_>,
        ctl: &Control,
    ) -> Result<Option<Point>, Failed> {
        let label = format!("behind {}", wanted.target);
        let _shown = self.show(&label, &[]);
        let mut pursuit = Pursuit::new(wanted.distance_m);
        let mut legs = Legs::new(self);
        let mut tick = tokio::time::interval(TICK);
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        let mut before = Instant::now();
        let (mut drew, mut drawn) = (before, Vec::new());
        loop {
            tokio::select! {
                biased;
                () = ctl.until_stopped() => {
                    let halted = legs.halt().await;
                    return Err(halted.err().map_or("stopped".to_owned(), |e| format!("stopped, but {e}")).into());
                }
                _ = tick.tick() => {}
                () = legs.listen() => {}
            }
            let passed_s = std::mem::replace(&mut before, Instant::now())
                .elapsed()
                .as_secs_f64();
            if let Some(at) = eyes.look(self).await? {
                pursuit.sighted(at);
            }
            if drew.elapsed() >= DRAW_EVERY && pursuit.drawn() != drawn {
                (drew, drawn) = (Instant::now(), pursuit.drawn());
                self.draw(&label, drawn.clone());
            }
            if *ctl.paused.borrow() {
                legs.halt().await?;
                continue;
            }
            pursuit.now_s += passed_s;
            let Some(robot) = self.here() else {
                legs.halt().await?;
                continue;
            };
            if let Some(act) = legs.ended((robot.0, robot.1)).await? {
                pursuit.done(act);
            }
            let over =
                pursuit.now_s >= wanted.seconds || (wanted.until_it_stops && pursuit.has_stopped());
            if over {
                legs.halt().await?;
                // Nobody was followed who was never seen.
                return match pursuit.seen {
                    Some((at, _)) => Ok(Some(at)),
                    None => Err(pursuit.lost(wanted.target).into()),
                };
            }
            if pursuit.unseen_s() > self.config.follow.lost_s {
                legs.halt().await?;
                return Err(pursuit.lost(wanted.target).into());
            }
            let act = pursuit.next(robot, |(x, y)| self.zones.at(x, y).is_none());
            legs.go(act, (robot.0, robot.1)).await?;
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;
    use std::sync::Arc;

    use nervros_ros::fake::{FakeRobot, OnEnd, ScriptedRun};
    use nervros_ros::{RobotPort, Transform};

    use super::*;
    use crate::integrations::nav2::Nav2Config;
    use crate::integrations::nav2::shapes::tests::before_and_after;
    use crate::integrations::{Goals, NativeSkill};
    use crate::places::Places;
    use crate::profile::Profile;
    use crate::zones::Zones;

    const ANYWHERE: fn(Point) -> bool = |_| true;

    /// A pursuit at 1.5 m of a target that went through `trail`, a point each half second, and was
    /// last seen at the end of it.
    fn after(trail: &[Point]) -> Pursuit {
        let mut pursuit = Pursuit::new(1.5);
        for at in trail {
            pursuit.now_s += 0.5;
            pursuit.sighted(*at);
        }
        pursuit
    }

    /// Points a quarter of a metre apart along x from `from` to `to`, at `y`.
    fn along_x(from: f64, to: f64, y: f64) -> Vec<Point> {
        let steps = ((to - from).abs() / 0.25).round();
        (0..=100)
            .map(f64::from)
            .take_while(|i| *i <= steps)
            .map(|i| (from + (to - from) * i / steps, y))
            .collect()
    }

    fn walk_of(act: Act) -> (f64, f64, f64) {
        match act {
            Act::Walk(x, y, yaw) => {
                let round = |v: f64| (v * 1e3).round() / 1e3;
                (round(x), round(y), round(yaw))
            }
            other => panic!("{other:?} is no walk"),
        }
    }

    #[test]
    fn round_a_corner_it_heads_for_the_targets_trail() {
        // East for 3 m, then north for 1 m: the set distance off lies before the corner.
        let mut trail = along_x(1.0, 4.0, 0.0);
        trail.extend([(4.0, 0.25), (4.0, 0.5), (4.0, 0.75), (4.0, 1.0)]);
        let act = after(&trail).next((0.0, 0.0, 0.0), ANYWHERE);
        let (x, y, yaw) = walk_of(act);
        assert!((dist((x, y), (4.0, 1.0)) - 1.5).abs() < 0.01, "({x}, {y})");
        assert!((y - 0.0).abs() < 1e-9, "({x}, {y}) is off the trail");
        assert!((yaw - heading((x, y), (4.0, 1.0))).abs() < 1e-3, "{yaw}");
    }

    #[test]
    fn a_target_first_seen_from_afar_is_walked_up_to_straight() {
        let act = after(&[(4.0, 0.0)]).next((0.0, 0.0, 0.0), ANYWHERE);
        assert_eq!(walk_of(act), (2.5, 0.0, 0.0));
    }

    #[test]
    fn a_target_that_comes_closer_is_waited_for_never_walked_round() {
        let mut pursuit = Pursuit::new(1.5);
        for at in along_x(4.0, 1.0, 0.0) {
            pursuit.now_s += 0.5;
            pursuit.sighted(at);
            if let Act::Walk(x, y, _) = pursuit.next((0.0, 0.0, 0.0), ANYWHERE) {
                assert!(x < at.0 && y.abs() < 1e-9, "({x}, {y}) lies behind {at:?}");
            }
        }
        assert_eq!(pursuit.next((0.0, 0.0, 0.0), ANYWHERE), Act::Stand);
    }

    #[test]
    fn a_target_that_turns_back_keeps_its_distance() {
        // It went 6 m off and came 1 m back: the set distance along the trail would lie beside it.
        let mut trail = along_x(1.0, 6.0, 0.0);
        trail.extend(along_x(5.75, 5.0, 0.0));
        let act = after(&trail).next((0.0, 0.0, 0.0), ANYWHERE);
        assert_eq!(walk_of(act), (3.5, 0.0, 0.0));
    }

    #[test]
    fn it_sets_out_and_stops_with_some_room_between() {
        let mut pursuit = after(&[(2.0, 0.0)]);
        let here = (0.0, 0.0, 0.0);
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
        pursuit.sighted((2.2, 0.0));
        assert!(matches!(pursuit.next(here, ANYWHERE), Act::Walk(..)));
        // On its way it goes on to the set distance, and past it stops short.
        pursuit.sighted((1.6, 0.0));
        assert!(matches!(pursuit.next(here, ANYWHERE), Act::Walk(..)));
        pursuit.sighted((1.2, 0.0));
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
        // Once there, it does not set out for the same place again.
        pursuit.sighted((2.5, 0.0));
        let walk = pursuit.next(here, ANYWHERE);
        pursuit.done(walk);
        assert_eq!(pursuit.next((0.5, 0.0, 0.0), ANYWHERE), Act::Stand);
    }

    #[test]
    fn beside_a_target_it_turns_to_it() {
        let mut pursuit = after(&[(0.0, 1.2)]);
        let Act::Face(by) = pursuit.next((0.0, 0.0, 0.0), ANYWHERE) else {
            panic!("it does not turn");
        };
        assert!((by - TAU / 4.0).abs() < 1e-9);
        let facing = (0.0, 0.0, TAU / 4.0 - 0.3);
        assert_eq!(pursuit.next(facing, ANYWHERE), Act::Stand);
    }

    #[test]
    fn a_target_that_walked_out_of_sight_is_looked_for_where_it_went() {
        // It went from left to right, and was last seen 3 m ahead.
        let trail = [(3.0, 1.0), (3.0, 0.5), (3.0, 0.0)];
        let mut pursuit = after(&trail);
        let here = (0.0, 0.0, 0.0);
        pursuit.now_s += GONE_WALKING_S + 0.1;
        let on = pursuit.next(here, ANYWHERE);
        assert_eq!(walk_of(on), (3.0, 0.0, -1.571));
        pursuit.done(on);
        // It looks round the way the target was going first, once, and then waits.
        let round = pursuit.next((2.9, 0.0, 0.0), ANYWHERE);
        assert_eq!(round, Act::LookRound(-TAU));
        pursuit.done(round);
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
        assert!(pursuit.lost("cart").contains("last seen at (3.0, 0.0)"));
        pursuit.now_s += LOOK_AGAIN_S + 0.1;
        assert!(matches!(pursuit.next(here, ANYWHERE), Act::LookRound(_)));
        // Seen again, it is followed again.
        pursuit.sighted((3.0, -2.0));
        assert!(matches!(pursuit.next(here, ANYWHERE), Act::Walk(..)));
    }

    #[test]
    fn a_target_that_went_from_beside_it_is_looked_for_before_it_walks() {
        let mut pursuit = after(&[(1.0, -0.5), (1.0, 0.0), (1.0, 0.5)]);
        pursuit.now_s += GONE_WALKING_S + 0.1;
        let here = (0.0, 0.0, 0.0);
        let round = pursuit.next(here, ANYWHERE);
        assert_eq!(round, Act::LookRound(TAU));
        pursuit.done(round);
        assert_eq!(walk_of(pursuit.next(here, ANYWHERE)), (1.0, 0.5, 1.571));
    }

    #[test]
    fn a_target_that_stood_is_not_walked_up_to_when_it_is_hidden() {
        let mut pursuit = after(&[(1.5, 0.0); 4]);
        let here = (0.0, 0.0, 0.0);
        pursuit.now_s += GONE_WALKING_S + 0.1;
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
        pursuit.now_s += GONE_STANDING_S;
        let round = pursuit.next(here, ANYWHERE);
        assert!(matches!(round, Act::LookRound(_)));
        pursuit.done(round);
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
    }

    #[test]
    fn a_target_never_seen_is_looked_for_once_round() {
        let mut pursuit = Pursuit::new(1.5);
        let here = (0.0, 0.0, 0.0);
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
        pursuit.now_s = 2.0;
        assert_eq!(pursuit.next(here, ANYWHERE), Act::LookRound(TAU));
        pursuit.done(Act::LookRound(TAU));
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
        assert!(!pursuit.has_stopped());
        assert_eq!(pursuit.lost("cart"), "it has seen no `cart` in 2 s");
    }

    #[test]
    fn it_waits_outside_a_zone_its_target_goes_into() {
        let zone_from_3 = |(x, _): Point| x < 3.0;
        let mut pursuit = after(&along_x(1.0, 6.0, 0.0));
        let act = pursuit.next((0.0, 0.0, 0.0), zone_from_3);
        assert_eq!(walk_of(act), (2.25, 0.0, 0.0));
        // There, it stands and faces the target; the target gone from sight, it does not go in.
        pursuit.done(act);
        let there = (2.2, 0.0, 0.0);
        assert_eq!(pursuit.next(there, zone_from_3), Act::Stand);
        pursuit.now_s += GONE_WALKING_S + 0.1;
        assert!(matches!(
            pursuit.next(there, zone_from_3),
            Act::LookRound(_)
        ));
    }

    #[test]
    fn a_target_that_has_not_set_out_yet_has_not_stopped() {
        let mut pursuit = after(&[(1.8, 0.0); 60]);
        pursuit.next((0.0, 0.0, 0.0), ANYWHERE);
        assert!(pursuit.unseen_s() < 0.1 && !pursuit.has_stopped());
    }

    #[test]
    fn a_target_has_stopped_once_it_stood_a_while_and_the_robot_is_there() {
        let mut pursuit = after(&along_x(1.0, 3.0, 0.0));
        let here = (0.0, 0.0, 0.0);
        let walk = pursuit.next(here, ANYWHERE);
        for _ in 0..30 {
            pursuit.now_s += 0.5;
            // A standing thing's sightings waver.
            pursuit.sighted((3.05, 0.03));
        }
        assert!(!pursuit.has_stopped(), "the robot is still on its way");
        pursuit.done(walk);
        assert!(pursuit.has_stopped());
        pursuit.sighted((3.5, 0.0));
        assert!(!pursuit.has_stopped());
    }

    #[test]
    fn a_walk_goes_on_until_its_end_has_moved() {
        let moving = |act| {
            let (_, feedback) = tokio::sync::mpsc::channel(1);
            let (_, result) = oneshot::channel();
            let open = crate::integrations::Unfinished(None);
            Moving {
                act,
                sent: Instant::now().checked_sub(RESEND_EVERY * 2).unwrap(),
                goal: Underway {
                    open,
                    feedback,
                    result,
                },
            }
        };
        let walk = moving(Act::Walk(1.0, 0.0, 0.0));
        assert!(walk.does_for(Act::Walk(1.1, 0.0, 0.1)));
        assert!(!walk.does_for(Act::Walk(1.5, 0.0, 0.0)));
        assert!(!walk.does_for(Act::Stand));
        let face = moving(Act::Face(0.5));
        assert!(face.does_for(Act::Stand) && face.does_for(Act::Face(-0.4)));
        assert!(!face.does_for(Act::Walk(1.0, 0.0, 0.0)));
        assert!(!moving(Act::LookRound(TAU)).does_for(Act::Face(0.5)));
    }

    /// The step on a robot at the origin whose walks take `walk`, with a world model that tracks.
    fn robot(track: bool, walk: Duration) -> (Arc<dyn NativeSkill>, Arc<FakeRobot>) {
        let track = if track {
            r#"track = { service = "/track", topic = "/tracked" }"#
        } else {
            ""
        };
        let toml = format!(
            "[robot]\nname = \"t\"\n[world]\n{track}\n[models]\nfile = \"m.toml\"\n\
             [nav2.follow]\nlost_s = 2.0\n"
        );
        let path = std::path::Path::new("nervros.toml");
        let profile = Profile::from_toml(&toml, path).unwrap();
        let config: Nav2Config = profile.nav2.clone().unwrap();
        let run = move |_: &Value| ScriptedRun {
            step: walk,
            on_end: Some(OnEnd(Arc::new(|| {}))),
            ..ScriptedRun::default()
        };
        let base = profile.ros.base_frame.clone();
        let fake = Arc::new(
            FakeRobot::new()
                .with_service("/track", |_| Ok(json!({"success": true, "label": "cart"})))
                .with_action("/navigate_to_pose", run)
                .with_action("/spin", run)
                .with_transform("map", &base, Transform::IDENTITY),
        );
        let port = Arc::clone(&fake) as Arc<dyn RobotPort>;
        let goals = Goals::published(Arc::clone(&port), None);
        let parts = (
            port,
            Places::new(&profile, None),
            &goals,
            Zones::new(&profile, None),
        );
        let (_, natives) = Motions::natives(&config, &profile, parts, before_and_after()[0]);
        let follow = natives.into_iter().find(|n| n.skill()["name"] == "Follow");
        (follow.unwrap(), fake)
    }

    fn args(target: &str, seconds: &str) -> BTreeMap<String, String> {
        [
            ("target", target),
            ("distance_m", "1.5"),
            ("seconds", seconds),
            ("until", "told"),
        ]
        .map(|(name, value)| (name.to_owned(), value.to_owned()))
        .into()
    }

    fn tracked(x: f64, stamp: u32) -> Value {
        json!({"header": {"stamp": {"sec": stamp, "nanosec": 0}, "frame_id": "map"},
               "pose": {"position": {"x": x, "y": 0.0, "z": 0.4}}})
    }

    fn sent(fake: &FakeRobot, name: &str) -> Vec<Value> {
        let calls = fake.calls().into_iter();
        calls.filter(|(n, _)| n == name).map(|(_, v)| v).collect()
    }

    #[tokio::test]
    async fn it_walks_after_the_target_and_lets_go_of_it_when_the_time_is_over() {
        let (follow, fake) = robot(true, Duration::from_mins(1));
        assert_eq!(follow.check(&args("cart", "1")).await, None);
        fake.set_topic("/tracked", tracked(4.0, 1));
        let (_stop, stop) = tokio::sync::watch::channel(false);
        let (_pause, paused) = tokio::sync::watch::channel(false);
        let moves = Arc::clone(&fake);
        let target = tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(1500)).await;
            moves.set_topic("/tracked", tracked(5.0, 2));
        });
        let done = follow
            .run(&args("cart", "2.5"), &Control { stop, paused })
            .await;
        target.await.unwrap();
        let last_seen = BTreeMap::from([("target_at".to_owned(), "5.0;0.0".to_owned())]);
        assert_eq!(done, Ok(last_seen));
        // The newer walk took the first one's place; only the last had to be cancelled.
        let ends: Vec<f64> = sent(&fake, "/navigate_to_pose")
            .iter()
            .filter_map(|g| g["pose"]["pose"]["position"]["x"].as_f64())
            .collect();
        assert_eq!(ends, [2.5, 3.5]);
        assert_eq!(fake.cancels(), 1);
        let asked = sent(&fake, "/track");
        assert_eq!(asked[0]["target"], "cart");
        assert_eq!(asked.last().unwrap()["target"], "");
    }

    #[tokio::test]
    async fn a_stop_ends_the_walk_and_a_pause_holds_it() {
        let (follow, fake) = robot(true, Duration::from_mins(1));
        fake.set_topic("/tracked", tracked(4.0, 1));
        let (stop_tx, stop) = tokio::sync::watch::channel(false);
        let (pause_tx, paused) = tokio::sync::watch::channel(false);
        let ctl = Control { stop, paused };
        let running = tokio::spawn(async move { follow.run(&args("cart", "60"), &ctl).await });
        tokio::time::sleep(Duration::from_millis(500)).await;
        assert_eq!(fake.cancels(), 0);
        pause_tx.send_replace(true);
        tokio::time::sleep(Duration::from_millis(1200)).await;
        assert_eq!(fake.cancels(), 1);
        assert_eq!(sent(&fake, "/navigate_to_pose").len(), 1);
        stop_tx.send_replace(true);
        assert_eq!(running.await.unwrap(), Err("stopped".into()));
        assert_eq!(sent(&fake, "/track").last().unwrap()["target"], "");
    }

    #[tokio::test]
    async fn a_frame_is_followed_without_a_world_model_and_a_lost_one_is_said() {
        let (follow, fake) = robot(false, Duration::from_millis(20));
        let why = follow.check(&args("cart", "60")).await.unwrap();
        assert!(why.contains("[world] track"), "{why}");
        let at = Transform::from_yaw([3.0, 0.0, 0.0], 0.0);
        fake.set_transform("map", "cart", at);
        assert_eq!(follow.check(&args("cart", "60")).await, None);
        let (_stop, stop) = tokio::sync::watch::channel(false);
        let (_pause, paused) = tokio::sync::watch::channel(false);
        // Its publisher stops at once: the last place it had is walked up to, then it is lost.
        let lost = follow
            .run(&args("cart", "60"), &Control { stop, paused })
            .await
            .unwrap_err();
        assert!(lost.why.contains("lost sight of `cart`"), "{lost:?}");
        assert!(!sent(&fake, "/navigate_to_pose").is_empty());
        assert!(sent(&fake, "/track").is_empty());
    }
}
