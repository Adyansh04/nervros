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
use crate::integrations::nav2::check::{can_stand, costmap_service};
use crate::integrations::nav2::shapes::costs_in;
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
/// How much of the end of its trail the costmap is asked about, points, and how long for.
const ASKED_POINTS: usize = 40;
const COST_WAIT: Duration = Duration::from_secs(1);
/// How long its answer holds, s: the target has marked the places it was last at, and they read as
/// taken until it has left and the robot has looked there again.
const COSTS_HOLD_S: f64 = 2.0;
/// How long the robot looks towards where the target was last seen, from the distance it keeps, before
/// it walks up to there, s: a detector takes a moment over a picture.
const WATCH_S: f64 = 3.0;
/// How far off a straight line the trail may run for the robot to see along it, m: the target walked
/// there, so nothing stands within its own breadth.
const STRAIGHT_M: f64 = 0.25;
/// With every way to find it tried, the robot looks round again this often, s: it may come back. A
/// walk that did not get there is not tried again sooner, either.
const LOOK_AGAIN_S: f64 = 15.0;

/// A walk is sent anew once its end has moved this far, m, and no more often than this.
const RESEND_M: f64 = 0.25;
const RESEND_EVERY: Duration = Duration::from_secs(1);
/// How long after a failed motion the next one is sent, and how many walks may fail one after the
/// other from one spot.
const RETRY_AFTER: Duration = Duration::from_secs(2);
const MAX_FAILURES: u32 = 5;
/// A walk has failed when the robot has not come this far, m, in this time: Nav2 tries for longer to
/// reach a place that something stands on, and a moving target is gone by then. But its own first
/// help, to clear its costmaps and plan anew, comes after 10 s unless it is set otherwise.
const HEADWAY_M: f64 = 0.2;
const HEADWAY_IN: Duration = Duration::from_secs(14);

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

/// A walk after a target out of sight, to a place on its trail.
#[derive(Debug, Clone, Copy)]
struct Onward {
    to: Point,
    facing: f64,
    /// How much of the trail lies beyond it, m.
    left: f64,
    /// The last sighting is in view from there, at the distance the robot keeps.
    in_view: bool,
}

/// What the robot has done to find a target out of sight.
#[derive(Debug, Default)]
struct Search {
    /// The target went from beside the robot, so a turn shows it before a walk does.
    turns_first: bool,
    /// The walk it is on.
    walk: Option<Onward>,
    /// Where walks led that did not get there, and when they ended.
    missed: Vec<(Point, f64)>,
    /// Until when it looks towards the last sighting from where that is in view, s; none before it is
    /// there.
    watched_to: Option<f64>,
    /// It has looked round since its last walk.
    looked: bool,
    /// When it last ended something it tried.
    tried_s: f64,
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
    /// The points at the end of its trail where the robot cannot stand, asked for while the target is
    /// out of sight, and when they were.
    barred: Option<(Vec<Point>, f64)>,
    /// The robot is on its way to the target.
    walking: bool,
    /// What is done for a target out of sight, while it is.
    search: Option<Search>,
}

impl Pursuit {
    fn new(distance_m: f64) -> Self {
        Self {
            distance_m,
            now_s: 0.0,
            seen: None,
            began: None,
            trail: VecDeque::new(),
            barred: None,
            walking: false,
            search: None,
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
        self.barred = None;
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

    /// The motion for `act` has ended, with the robot at `here`.
    fn done(&mut self, act: Act, here: Point) {
        let Some(search) = &mut self.search else {
            self.walking &= !matches!(act, Act::Walk(..));
            return;
        };
        match act {
            // Not one from before the search, or from before its end moved on.
            Act::Walk(x, y, _)
                if let Some(walk) = search.walk
                    && dist((x, y), walk.to) < RESEND_M =>
            {
                search.walk = None;
                search.looked = false;
                if dist(here, walk.to) > THERE_M {
                    search.missed.push((walk.to, self.now_s));
                } else if walk.in_view {
                    search.watched_to.get_or_insert(self.now_s + WATCH_S);
                }
            }
            Act::LookRound(_) => {
                search.looked = true;
                search.turns_first = false;
            }
            _ => return,
        }
        search.tried_s = self.now_s;
    }

    /// Whether the target is out of sight, and not hidden for a moment.
    fn is_gone(&self) -> bool {
        match self.seen {
            Some(_) if self.way().is_none() => self.unseen_s() > GONE_STANDING_S && !self.walking,
            _ => self.unseen_s() > GONE_WALKING_S,
        }
    }

    /// The end of the trail of a target that walked out of sight, the last first, while there is more
    /// of it ahead of the robot at `here` and nobody has said lately where on it the robot can stand;
    /// empty otherwise.
    fn unchecked(&self, here: Point) -> Vec<Point> {
        let lately = |(_, at): &(Vec<Point>, f64)| self.now_s - at <= COSTS_HOLD_S;
        if !self.is_gone()
            || self.way().is_none()
            || self.barred.as_ref().is_some_and(lately)
            || self.ahead_of(here) <= THERE_M
        {
            return Vec::new();
        }
        self.back().map(|(p, _)| p).take(ASKED_POINTS).collect()
    }

    /// The costmap has said where at the end of the trail the robot cannot stand. When it has not
    /// answered, what it said last holds on.
    fn told(&mut self, barred: Option<Vec<Point>>) {
        let before = self.barred.take().map(|(points, _)| points);
        self.barred = Some((barred.or(before).unwrap_or_default(), self.now_s));
    }

    /// Back along the trail from where the target was last seen, each place with how much of the
    /// trail lies beyond it, m.
    fn back(&self) -> impl Iterator<Item = (Point, f64)> {
        let last = self.seen.map(|(at, _)| at);
        let trail = self.trail.iter().rev().map(|(p, _)| *p);
        last.into_iter()
            .chain(trail.filter(move |p| Some(*p) != last))
            .scan(
                (None, 0.0),
                |(beyond, left): &mut (Option<Point>, f64), p| {
                    *left += beyond.replace(p).map_or(0.0, |beyond| dist(beyond, p));
                    Some((p, *left))
                },
            )
    }

    /// How much of the trail lies ahead of the robot at `here`, m; no end of it when the robot is not
    /// on the trail.
    fn ahead_of(&self, here: Point) -> f64 {
        self.back()
            .map(|(p, left)| (dist(p, here), left))
            .min_by(|(one, _), (other, _)| one.total_cmp(other))
            .filter(|(off, _)| *off <= THERE_M)
            .map_or(f64::INFINITY, |(_, left)| left)
    }

    /// What the robot, at x, y and heading `robot`, does now, going nowhere `allowed` says no to.
    fn next(&mut self, robot: (f64, f64, f64), allowed: impl Fn(Point) -> bool) -> Act {
        let here = (robot.0, robot.1);
        if !self.is_gone() {
            return self.keep_up(robot, &allowed);
        }
        self.walking = false;
        let (now_s, round) = (self.now_s, self.round(robot));
        let (ahead, (view, up_to)) = (self.ahead_of(here), self.walks_on(&allowed));
        // Once the target has left a place that read as taken, there is more to see from there than
        // from here. From behind the robot there is not.
        let is_there = |on: Onward| dist(here, on.to) <= THERE_M || ahead - on.left <= THERE_M;
        let off = self
            .seen
            .map_or(f64::INFINITY, |(last, _)| dist(here, last));
        let beside = off <= self.distance_m;
        // On the trail a corner may lie between the two, when it could see from nearer by.
        let corner =
            ahead.is_finite() && view.is_some_and(|view: Onward| view.left + RESEND_M < off);
        let in_view = view.is_some_and(is_there) || (beside && !corner);
        let search = self.search.get_or_insert_with(|| Search {
            turns_first: beside && in_view,
            ..Search::default()
        });
        // It has been looking there, and nobody shows any more.
        if in_view && view.is_some() && search.walk.is_none() {
            search.watched_to.get_or_insert(now_s);
        }
        let watches = search.watched_to.is_some_and(|to| now_s < to);
        let missed = |to| {
            let lately =
                |(at, when): &(Point, f64)| dist(*at, to) < THERE_M && now_s - when <= LOOK_AGAIN_S;
            search.missed.iter().any(lately)
        };
        let view = view.filter(|view| search.watched_to.is_none() && !missed(view.to));
        let farther = |on: &Onward| search.walk.is_none_or(|w| on.left + RESEND_M <= w.left);
        let on = view
            .or(up_to)
            .filter(|on| !watches && !is_there(*on) && farther(on) && !missed(on.to));
        search.walk = on.or(search.walk).filter(|walk| allowed(walk.to));
        match search.walk {
            Some(Onward { to, facing, .. }) if !search.turns_first => Act::Walk(to.0, to.1, facing),
            _ if watches => Act::Stand,
            _ if !search.looked => round,
            _ if now_s - search.tried_s > LOOK_AGAIN_S => Act::LookRound(TAU),
            _ => Act::Stand,
        }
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

    /// The places on the target's trail where the robot can stand and is `allowed` to, the last first,
    /// each with how much of the trail lies beyond it, m: from where it was last seen, unless a zone is
    /// there, which the robot stays a little before, or an obstacle, as when a poor sighting lies in a
    /// wall.
    fn stands(&self, allowed: &impl Fn(Point) -> bool) -> Vec<(Point, f64)> {
        let mut back = self.back().skip_while(|(p, _)| !allowed(*p)).peekable();
        let Some(&(edge, beyond)) = back.peek() else {
            return Vec::new();
        };
        let margin_m = if beyond > 0.0 { ZONE_MARGIN_M } else { 0.0 };
        let barred = self.barred.as_ref().map_or(&[][..], |(points, _)| points);
        back.filter(|(p, _)| dist(*p, edge) >= margin_m && allowed(*p) && !barred.contains(p))
            .collect()
    }

    /// The walks after a target out of sight: to where the place it was last seen at is in view from
    /// the distance it is followed at, if the robot can stand anywhere there, and up to that place, or
    /// as near to it as it can stand. None for one that stood: it is likely there still, and never
    /// walked up to.
    fn walks_on(&self, allowed: &impl Fn(Point) -> bool) -> (Option<Onward>, Option<Onward>) {
        let Some(((last, _), way)) = self.seen.zip(self.way()) else {
            return (None, None);
        };
        let stands = self.stands(allowed);
        let walk = |&(to, left): &(Point, f64), in_view| {
            let facing = if left > 0.0 { heading(to, last) } else { way };
            Onward {
                to,
                facing,
                left,
                in_view,
            }
        };
        let sees_it = |(p, left): &&(Point, f64)| {
            dist(*p, last) <= self.distance_m && self.is_straight(*p, *left)
        };
        // One poor sighting hides no more than the places it lies between.
        let view = stands.iter().rfind(sees_it);
        (
            view.map(|at| walk(at, true)),
            stands.first().map(|at| walk(at, false)),
        )
    }

    /// Whether the trail runs straight from `from`, with `left` of it beyond, m, to where the target was
    /// last seen: no corner hides that place from there.
    fn is_straight(&self, from: Point, left: f64) -> bool {
        let Some((last, _)) = self.seen else {
            return false;
        };
        let (sin, cos) = heading(from, last).sin_cos();
        self.back()
            .take_while(|(_, beyond)| *beyond < left)
            .all(|(p, _)| ((p.0 - from.0) * sin - (p.1 - from.1) * cos).abs() <= STRAIGHT_M)
    }

    /// A turn once round, starting to the side where the target went, or where it stood.
    fn round(&self, robot: (f64, f64, f64)) -> Act {
        let Some((last, _)) = self.seen else {
            return Act::LookRound(TAU);
        };
        let to = self
            .way()
            .map_or(last, |way| (last.0 + way.cos(), last.1 + way.sin()));
        let aside = turn(heading((robot.0, robot.1), to) - robot.2);
        Act::LookRound(TAU.copysign(aside))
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

    /// Does `act` from `here`, unless what is on its way does for it. A walk that takes the place of
    /// another has what is left of its time to get on, as a target in sight moves its end with every
    /// step; in a `search` it leads farther, and has its own.
    ///
    /// # Errors
    ///
    /// A motion could not be stopped, or too many walks failed in a row.
    async fn go(&mut self, act: Act, here: Point, search: bool) -> Result<(), Failed> {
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
        if self.moving.is_none() || search {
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

    /// Those of `points` where the robot cannot stand, by Nav2's costmap; none when it does not
    /// answer.
    async fn barred(&self, points: &[Point]) -> Option<Vec<Point>> {
        let costmap = self.config.costmaps.first()?;
        let service = self.config.name(&costmap_service(costmap, "get_cost"));
        let requests = self.shapes.costs_at(&self.profile.ros.map_frame, points);
        let asked = requests.into_iter().map(|(ty, request)| {
            let answer = self.robot.call(&service, ty, request, COST_WAIT);
            async { answer.await.map(|a| costs_in(&a)) }
        });
        let costs = futures::future::try_join_all(asked)
            .await
            .inspect_err(|e| {
                tracing::info!(error = %e, "Nav2's costmap does not say where the robot can stand");
            })
            .ok()?;
        let places = points.iter().zip(costs.into_iter().flatten());
        let barred = places.filter(|(_, cost)| !can_stand(*cost));
        Some(barred.map(|(point, _)| *point).collect())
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
            let here = (robot.0, robot.1);
            if let Some(act) = legs.ended(here).await? {
                pursuit.done(act, here);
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
            let trail = pursuit.unchecked(here);
            if !trail.is_empty() {
                pursuit.told(self.barred(&trail).await);
            }
            let act = pursuit.next(robot, |(x, y)| self.zones.at(x, y).is_none());
            legs.go(act, here, pursuit.search.is_some()).await?;
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};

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
        pursuit.done(walk, (1.0, 0.0));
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
        // First along its way from behind, and when nobody shows, up to there.
        let view = pursuit.next(here, ANYWHERE);
        assert_eq!(walk_of(view), (3.0, 1.0, -1.571));
        let on = watched(&mut pursuit, view, (3.0, 1.0, -1.571));
        assert_eq!(walk_of(on), (3.0, 0.0, -1.571));
        let there = (2.9, 0.0, 0.0);
        pursuit.done(on, (2.9, 0.0));
        // It looks round the way the target was going first, once, and then waits.
        let round = pursuit.next(there, ANYWHERE);
        assert_eq!(round, Act::LookRound(-TAU));
        pursuit.done(round, (2.9, 0.0));
        assert_eq!(pursuit.next(there, ANYWHERE), Act::Stand);
        assert!(pursuit.lost("cart").contains("last seen at (3.0, 0.0)"));
        pursuit.now_s += LOOK_AGAIN_S + 0.1;
        assert_looks_round(pursuit.next(there, ANYWHERE));
        // Seen again, it is followed again.
        pursuit.sighted((3.0, -2.5));
        assert!(matches!(pursuit.next(there, ANYWHERE), Act::Walk(..)));
    }

    #[test]
    fn a_last_sighting_in_a_wall_is_looked_for_from_the_trail_before_it() {
        // East along a corridor; then its sighting jumps to the wall behind a door frame.
        let mut trail = along_x(1.0, 3.0, 0.0);
        trail.extend([(3.6, 0.8), (3.8, 1.0)]);
        let mut pursuit = after(&trail);
        let (here, at) = ((0.0, 0.0, 0.0), (0.0, 0.0));
        assert!(pursuit.unchecked(at).is_empty(), "it is in sight");
        pursuit.now_s += GONE_WALKING_S + 0.1;
        let asked = pursuit.unchecked(at);
        assert_eq!(asked[..3], [(3.8, 1.0), (3.6, 0.8), (3.0, 0.0)]);
        pursuit.told(Some(asked.into_iter().filter(|(x, _)| *x > 3.1).collect()));
        assert!(pursuit.unchecked(at).is_empty(), "asked a moment ago");
        assert_eq!(walk_of(pursuit.next(here, ANYWHERE)), (2.75, 0.0, 0.761));
        // Seen again, nobody has said anything of where it is now.
        pursuit.sighted((3.5, 0.0));
        assert_eq!(pursuit.barred, None);
    }

    #[test]
    fn a_target_gone_into_a_zone_is_looked_for_from_a_little_before_it() {
        let mut pursuit = after(&along_x(1.0, 6.0, 0.0));
        pursuit.now_s += GONE_WALKING_S + 0.1;
        let act = pursuit.next((0.0, 0.0, 0.0), |(x, _)| x < 3.0);
        assert_eq!(walk_of(act), (2.25, 0.0, 0.0));
    }

    #[test]
    fn a_target_that_went_from_beside_it_is_looked_for_before_it_walks() {
        let mut pursuit = after(&[(1.0, -0.5), (1.0, 0.0), (1.0, 0.5)]);
        pursuit.now_s += GONE_WALKING_S + 0.1;
        let here = (0.0, 0.0, 0.0);
        let round = pursuit.next(here, ANYWHERE);
        assert_eq!(round, Act::LookRound(TAU));
        pursuit.done(round, (0.0, 0.0));
        assert_eq!(walk_of(pursuit.next(here, ANYWHERE)), (1.0, 0.5, 1.571));
    }

    /// A pursuit whose target walked from x = 1 to 4.5 m and is gone. Its own marks bar the trail
    /// beyond 2.9 m.
    fn marked() -> Pursuit {
        let mut pursuit = after(&along_x(1.0, 4.5, 0.0));
        pursuit.now_s += GONE_WALKING_S - COSTS_HOLD_S;
        bar(&mut pursuit, |(x, _)| x > 2.9);
        pursuit
    }

    /// The costmap is asked the next time, and bars the trail where `barred` says so.
    fn bar(pursuit: &mut Pursuit, barred: impl Fn(Point) -> bool) {
        pursuit.now_s += COSTS_HOLD_S + 0.1;
        let asked = pursuit.unchecked((0.0, 0.0));
        assert!(!asked.is_empty(), "nobody asks the costmap");
        pursuit.told(Some(asked.into_iter().filter(|p| barred(*p)).collect()));
    }

    fn assert_looks_round(act: Act) {
        assert!(matches!(act, Act::LookRound(_)), "{act:?}");
    }

    /// The robot has come to where `view` led and watches there: what it does once nobody showed.
    fn watched(pursuit: &mut Pursuit, view: Act, robot: (f64, f64, f64)) -> Act {
        pursuit.done(view, (robot.0, robot.1));
        assert_eq!(pursuit.next(robot, ANYWHERE), Act::Stand, "it watches");
        pursuit.now_s += WATCH_S + 0.1;
        pursuit.next(robot, ANYWHERE)
    }

    /// Out of a door and round its frame, as a low camera of a second robot tracked a person who then
    /// stood at (4.9, 3.4). The robot was still before the door, at (2.2, 1.8).
    const ROUND_THE_FRAME: [Point; 20] = [
        (1.94, 0.75),
        (2.01, 0.99),
        (2.07, 1.28),
        (2.13, 1.44),
        (2.17, 1.58),
        (2.22, 1.81),
        (2.24, 2.03),
        (2.33, 2.17),
        (2.4, 2.41),
        (2.35, 2.65),
        (2.26, 2.86),
        (2.27, 3.08),
        (2.31, 3.26),
        (2.58, 3.34),
        (2.86, 3.32),
        (3.11, 3.31),
        (3.32, 3.33),
        (3.47, 3.42),
        (3.63, 3.48),
        (3.68, 3.49),
    ];

    #[test]
    fn it_looks_from_behind_the_last_corner_before_it_walks_up_to_the_last_sighting() {
        // At either distance: a corner lies between the two however near they are.
        for distance_m in [2.0, 2.5] {
            let mut pursuit = after(&ROUND_THE_FRAME);
            pursuit.distance_m = distance_m;
            pursuit.now_s += GONE_WALKING_S + 0.1;
            let view = pursuit.next((2.2, 1.8, 1.5), ANYWHERE);
            assert_eq!(walk_of(view), (2.27, 3.08, 0.283));
            // Whoever stands a little farther on is not too near for a camera there.
            assert!(dist((2.27, 3.08), (4.9, 3.4)) > 2.0);
            let on = watched(&mut pursuit, view, (2.3, 3.0, 0.3));
            assert_eq!(walk_of(on), (3.68, 3.49, 0.418));
            pursuit.done(on, (3.6, 3.5));
            assert_looks_round(pursuit.next((3.6, 3.5, 0.4), ANYWHERE));
        }
    }

    #[test]
    fn a_place_before_the_corner_is_no_view_when_it_is_all_that_is_free() {
        let mut pursuit = after(&ROUND_THE_FRAME);
        pursuit.distance_m = 2.0;
        pursuit.now_s += GONE_WALKING_S + 0.1;
        // The target's marks bar the door and the hallway.
        bar(&mut pursuit, |(_, y)| y > 2.3);
        let on = pursuit.next((2.1, 1.4, 1.4), ANYWHERE);
        let (x, y, _) = walk_of(on);
        assert_eq!((x, y), (2.33, 2.17));
        pursuit.done(on, (2.3, 2.1));
        let here = (2.3, 2.1, 1.0);
        assert_looks_round(pursuit.next(here, ANYWHERE));
        bar(&mut pursuit, |_| false);
        assert_eq!(walk_of(pursuit.next(here, ANYWHERE)), (2.27, 3.08, 0.283));
    }

    #[test]
    fn a_robot_that_has_had_the_last_sighting_in_view_goes_there_at_once() {
        let mut pursuit = after(&along_x(1.0, 4.5, 0.0));
        pursuit.now_s += GONE_WALKING_S + 0.1;
        let on = pursuit.next((2.8, 0.0, 0.0), ANYWHERE);
        assert_eq!(walk_of(on), (4.5, 0.0, 0.0));
    }

    #[test]
    fn it_goes_up_to_the_last_sighting_when_it_cannot_get_to_where_that_is_in_view() {
        let mut pursuit = after(&along_x(1.0, 4.5, 0.0));
        pursuit.now_s += GONE_WALKING_S + 0.1;
        let here = (1.0, 0.0, 0.0);
        let view = pursuit.next(here, ANYWHERE);
        assert_eq!(walk_of(view), (3.0, 0.0, 0.0));
        pursuit.done(view, (1.1, 0.0));
        assert_eq!(walk_of(pursuit.next(here, ANYWHERE)), (4.5, 0.0, 0.0));
    }

    #[test]
    fn it_walks_on_once_the_target_has_left_the_place_it_marked() {
        let (mut pursuit, here) = (marked(), (2.6, 0.0, 0.0));
        assert_looks_round(pursuit.next(here, ANYWHERE));
        // The walk to where it was last seen comes before the rest of that turn, and goes on to its
        // end, however near the last sighting the robot is by then.
        bar(&mut pursuit, |_| false);
        let on = pursuit.next(here, ANYWHERE);
        assert_eq!(walk_of(on), (4.5, 0.0, 0.0));
        assert_eq!(pursuit.next((3.5, 0.0, 0.0), ANYWHERE), on);
        pursuit.done(on, (4.4, 0.0));
        pursuit.now_s += COSTS_HOLD_S + 0.1;
        assert!(pursuit.unchecked((4.4, 0.0)).is_empty(), "no farther to go");
        let round = pursuit.next((4.4, 0.0, 0.0), ANYWHERE);
        assert_looks_round(round);
        pursuit.done(round, (4.4, 0.0));
        assert_eq!(pursuit.next((4.4, 0.0, 0.0), ANYWHERE), Act::Stand);
    }

    #[test]
    fn a_walk_after_it_moves_on_with_what_is_free_and_never_back() {
        let (mut pursuit, here) = (marked(), (1.0, 0.0, 0.0));
        let first = pursuit.next(here, ANYWHERE);
        assert_eq!(walk_of(first), (2.75, 0.0, 0.0));
        bar(&mut pursuit, |(x, _)| x > 3.6);
        let view = pursuit.next(here, ANYWHERE);
        assert_eq!(walk_of(view), (3.0, 0.0, 0.0));
        // The end of a walk from before is no end of this one.
        pursuit.done(Act::Walk(2.5, 0.0, 0.0), (2.4, 0.0));
        assert_eq!(pursuit.next(here, ANYWHERE), view);
        bar(&mut pursuit, |(x, _)| x > 2.0);
        assert_eq!(pursuit.next(here, ANYWHERE), view);
        // Nor is there more to see from behind the place where it failed.
        pursuit.done(view, (2.3, 0.0));
        bar(&mut pursuit, |(x, _)| x > 1.6);
        assert_looks_round(pursuit.next((2.3, 0.0, 0.0), ANYWHERE));
    }

    #[test]
    fn farther_is_along_the_trail_however_near_its_end_is_through_a_wall() {
        // Round the end of a wall, and back along its other side.
        let mut trail = along_x(1.0, 5.0, 0.0);
        trail.extend(along_x(5.0, 1.5, 1.5));
        let mut pursuit = after(&trail);
        let here = (0.0, 0.0, 0.0);
        bar(&mut pursuit, |(x, y)| y > 0.1 || x > 2.1);
        assert_eq!(walk_of(pursuit.next(here, ANYWHERE)), (2.0, 0.0, 1.893));
        bar(&mut pursuit, |(_, y)| y > 0.1);
        assert_eq!(walk_of(pursuit.next(here, ANYWHERE)), (5.0, 0.0, 2.737));
        // From the other side it looks along that, round the corner.
        bar(&mut pursuit, |_| false);
        let (x, y, _) = walk_of(pursuit.next(here, ANYWHERE));
        assert_eq!((x, y), (3.0, 1.5));
    }

    #[test]
    fn it_does_not_walk_to_where_it_stands_however_far_that_is_along_the_trail() {
        // The target turned round and was last seen beside the robot, half a metre from the way out.
        let mut trail = along_x(1.0, 4.0, 0.0);
        trail.extend(along_x(4.0, 2.5, 0.5));
        let mut pursuit = after(&trail);
        pursuit.now_s += GONE_WALKING_S + 0.1;
        let here = (2.5, 0.0, 0.0);
        let round = pursuit.next(here, ANYWHERE);
        assert_looks_round(round);
        pursuit.done(round, (2.5, 0.0));
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
    }

    #[test]
    fn a_target_that_turned_back_beside_it_is_turned_to_first() {
        let mut trail = along_x(1.0, 4.0, 0.0);
        trail.extend(along_x(4.0, 2.5, 0.5));
        let mut pursuit = after(&trail);
        pursuit.now_s += GONE_WALKING_S + 0.1;
        assert_looks_round(pursuit.next((2.5, -0.2, 0.0), ANYWHERE));
    }

    #[test]
    fn sightings_that_waver_do_not_bring_it_nearer() {
        let waver = |(n, (x, _)): (usize, Point)| (x, if n % 2 == 0 { 0.13 } else { -0.13 });
        let trail = along_x(1.0, 4.5, 0.0).into_iter().enumerate().map(waver);
        let mut pursuit = after(&trail.collect::<Vec<_>>());
        pursuit.now_s += GONE_WALKING_S + 0.1;
        let (x, ..) = walk_of(pursuit.next((0.0, 0.0, 0.0), ANYWHERE));
        assert!((3.0..3.5).contains(&x), "{x}");
    }

    #[test]
    fn walks_that_did_not_get_there_are_tried_again_a_while_later() {
        let (mut pursuit, here) = (marked(), (1.0, 0.0, 0.0));
        let first = pursuit.next(here, ANYWHERE);
        pursuit.done(first, (1.1, 0.0));
        bar(&mut pursuit, |_| false);
        let second = pursuit.next(here, ANYWHERE);
        assert_eq!(walk_of(second), (4.5, 0.0, 0.0));
        pursuit.done(second, (1.1, 0.0));
        // The costmap takes the end of it for taken again, and then not.
        bar(&mut pursuit, |(x, _)| x > 2.9);
        let round = pursuit.next(here, ANYWHERE);
        assert_looks_round(round);
        pursuit.done(round, (1.1, 0.0));
        bar(&mut pursuit, |_| false);
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
        pursuit.now_s += LOOK_AGAIN_S + 0.1;
        assert_eq!(walk_of(pursuit.next(here, ANYWHERE)), (3.0, 0.0, 0.0));
    }

    #[test]
    fn a_costmap_that_does_not_answer_frees_nothing() {
        let (mut pursuit, here) = (marked(), (1.0, 0.0, 0.0));
        pursuit.now_s += COSTS_HOLD_S + 0.1;
        pursuit.told(None);
        assert_eq!(walk_of(pursuit.next(here, ANYWHERE)), (2.75, 0.0, 0.0));
        assert!(pursuit.unchecked((1.0, 0.0)).is_empty(), "asked just now");
    }

    #[test]
    fn a_target_that_stood_is_not_walked_up_to_when_it_is_hidden() {
        let mut pursuit = after(&[(1.5, 0.0); 4]);
        let here = (0.0, 0.0, 0.0);
        pursuit.now_s += GONE_WALKING_S + 0.1;
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
        pursuit.now_s += GONE_STANDING_S;
        let round = pursuit.next(here, ANYWHERE);
        assert_looks_round(round);
        assert!(pursuit.unchecked((0.0, 0.0)).is_empty(), "nothing to ask");
        pursuit.done(round, (0.0, 0.0));
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
    }

    #[test]
    fn a_target_never_seen_is_looked_for_once_round() {
        let mut pursuit = Pursuit::new(1.5);
        let here = (0.0, 0.0, 0.0);
        assert_eq!(pursuit.next(here, ANYWHERE), Act::Stand);
        pursuit.now_s = 2.0;
        assert_eq!(pursuit.next(here, ANYWHERE), Act::LookRound(TAU));
        pursuit.done(Act::LookRound(TAU), (0.0, 0.0));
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
        pursuit.done(act, (2.2, 0.0));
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
        pursuit.done(walk, (1.5, 0.0));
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

    /// The step on a robot at the origin whose walks take `walk`, with a world model that tracks, and
    /// a wall from x = 4 m on.
    fn robot(track: bool, walk: Duration) -> (Arc<dyn NativeSkill>, Arc<FakeRobot>) {
        robot_on_a_map(track, walk, 2.0, |x| x > 4.0)
    }

    /// The same, which gives up a target unseen for `lost_s`, where something stands at each x that
    /// `solid` names.
    fn robot_on_a_map(
        track: bool,
        walk: Duration,
        lost_s: f64,
        solid: impl Fn(f64) -> bool + Send + Sync + 'static,
    ) -> (Arc<dyn NativeSkill>, Arc<FakeRobot>) {
        let track = if track {
            r#"track = { service = "/track", topic = "/tracked" }"#
        } else {
            ""
        };
        let toml = format!(
            "[robot]\nname = \"t\"\n[world]\n{track}\n[models]\nfile = \"m.toml\"\n\
             [nav2.follow]\nlost_s = {lost_s:.1}\n"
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
                .with_service("/global_costmap/get_cost_global_costmap", move |asked| {
                    let solid = asked["x"].as_f64().is_some_and(&solid);
                    Ok(json!({"cost": if solid { 254.0 } else { 0.0 }}))
                })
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

    #[tokio::test(start_paused = true)]
    async fn a_target_lost_in_a_wall_is_looked_for_where_nav2_lets_the_robot_stand() {
        let (follow, fake) = robot_on_a_map(true, Duration::from_millis(20), 6.0, |x| x > 3.1);
        let (_stop, stop) = tokio::sync::watch::channel(false);
        let (_pause, paused) = tokio::sync::watch::channel(false);
        let moves = Arc::clone(&fake);
        let target = tokio::spawn(async move {
            for (n, x) in (0_u32..).zip([3.0, 3.4, 3.8, 4.2, 4.6]) {
                moves.set_topic("/tracked", tracked(x, n + 1));
                tokio::time::sleep(Duration::from_millis(250)).await;
            }
        });
        let lost = follow
            .run(&args("cart", "60"), &Control { stop, paused })
            .await;
        target.await.unwrap();
        assert!(lost.unwrap_err().why.contains("lost sight of `cart`"));
        let walks = sent(&fake, "/navigate_to_pose");
        let end = walks.last().unwrap()["pose"]["pose"]["position"]["x"].as_f64();
        assert_eq!(end, Some(3.0), "the last place the costmap has as free");
        let asked = sent(&fake, "/global_costmap/get_cost_global_costmap");
        assert_eq!(asked.len(), 15, "the trail's five points every 2 s");
    }

    #[tokio::test(start_paused = true)]
    async fn a_target_that_marked_its_own_place_is_looked_for_there_once_it_has_left() {
        // The costmap holds the target itself when it is asked first, about each of five points.
        let asked = AtomicUsize::new(0);
        let (follow, fake) = robot_on_a_map(true, Duration::from_millis(20), 6.0, move |_| {
            asked.fetch_add(1, Ordering::Relaxed) < 5
        });
        let (_stop, stop) = tokio::sync::watch::channel(false);
        let (_pause, paused) = tokio::sync::watch::channel(false);
        let moves = Arc::clone(&fake);
        let target = tokio::spawn(async move {
            for (n, x) in (0_u32..).zip([3.0, 3.4, 3.8, 4.2, 4.6]) {
                moves.set_topic("/tracked", tracked(x, n + 1));
                tokio::time::sleep(Duration::from_millis(250)).await;
            }
        });
        let lost = follow
            .run(&args("cart", "60"), &Control { stop, paused })
            .await;
        target.await.unwrap();
        assert!(lost.unwrap_err().why.contains("lost sight of `cart`"));
        let walks = sent(&fake, "/navigate_to_pose");
        let end = walks.last().unwrap()["pose"]["pose"]["position"]["x"].as_f64();
        assert_eq!(end, Some(4.6), "where it was last seen");
    }

    #[tokio::test(start_paused = true)]
    async fn a_walk_that_leads_farther_in_a_search_has_its_own_time_to_get_on() {
        // The target's marks bar the end of its trail, and the robot's way, for the first 6 asks
        // about each of five points: 12 s.
        let asked = AtomicUsize::new(0);
        let (follow, fake) = robot_on_a_map(true, Duration::from_mins(2), 30.0, move |x| {
            asked.fetch_add(1, Ordering::Relaxed) < 30 && x > 3.0
        });
        let (_stop, stop) = tokio::sync::watch::channel(false);
        let (_pause, paused) = tokio::sync::watch::channel(false);
        let moves = Arc::clone(&fake);
        let world = tokio::spawn(async move {
            for (n, x) in (0_u32..).zip([2.2, 2.8, 3.4, 4.0, 4.6]) {
                moves.set_topic("/tracked", tracked(x, n + 1));
                tokio::time::sleep(Duration::from_millis(250)).await;
            }
            // Nav2 takes a while to set out.
            tokio::time::sleep(Duration::from_secs(19)).await;
            for step in 0_u32..40 {
                let x = f64::from(step) * 0.1;
                let at = Transform::from_yaw([x, 0.0, 0.0], 0.0);
                moves.set_transform("map", "base_footprint", at);
                tokio::time::sleep(Duration::from_millis(250)).await;
            }
        });
        let lost = follow
            .run(&args("cart", "60"), &Control { stop, paused })
            .await;
        world.await.unwrap();
        assert!(lost.unwrap_err().why.contains("lost sight of `cart`"));
        let walks = sent(&fake, "/navigate_to_pose");
        let end = walks.last().unwrap()["pose"]["pose"]["position"]["x"].as_f64();
        assert_eq!(end, Some(3.4), "where the last sighting is in view");
        assert_eq!(fake.cancels(), 1, "only the last, when the target is lost");
    }

    #[tokio::test(start_paused = true)]
    async fn a_robot_that_is_stuck_is_left_to_nav2_until_that_has_cleared_its_costmaps() {
        let (follow, fake) = robot(true, Duration::from_mins(1));
        fake.set_topic("/tracked", tracked(4.0, 1));
        let (_stop, stop) = tokio::sync::watch::channel(false);
        let (_pause, paused) = tokio::sync::watch::channel(false);
        let moves = Arc::clone(&fake);
        let nav2 = tokio::spawn(async move {
            for tick in 0_u32..80 {
                moves.set_topic("/tracked", tracked(4.0, tick + 2));
                // Nav2 takes the robot for stuck after 10 s, and then it gets on.
                let x = f64::from(tick.saturating_sub(48)) * 0.05;
                moves.set_transform(
                    "map",
                    "base_footprint",
                    Transform::from_yaw([x, 0.0, 0.0], 0.0),
                );
                tokio::time::sleep(Duration::from_millis(250)).await;
            }
        });
        let done = follow
            .run(&args("cart", "19"), &Control { stop, paused })
            .await;
        nav2.abort();
        assert!(done.is_ok(), "{done:?}");
        assert_eq!(
            sent(&fake, "/navigate_to_pose").len(),
            1,
            "one walk, all the way"
        );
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
