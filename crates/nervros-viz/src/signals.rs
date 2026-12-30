//! Numbers that change over time, kept for the window's plots: the newest minutes of each in
//! memory, read in place, so a plot costs no query of the recording.

use std::collections::VecDeque;
use std::sync::Mutex;

use nervros_ros::lock;

/// How much of each is kept, seconds.
pub const KEPT_S: f64 = 1200.0;

/// Where a number belongs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Group {
    /// The robot itself: how fast it moves, how often its camera sends.
    Robot,
    /// The world model as a building is mapped.
    Exploring,
    /// What the operator or the agent asked to plot.
    Asked,
}

/// One number over time.
#[derive(Debug, Clone)]
pub struct Series {
    /// Its name, as plotted.
    pub name: String,
    /// Its unit; empty for a count.
    pub unit: String,
    /// Where it belongs.
    pub group: Group,
    /// Seconds since 1970 and the value, oldest first.
    points: VecDeque<(f64, f32)>,
}

impl Series {
    /// The newest value.
    #[must_use]
    pub fn last(&self) -> Option<f32> {
        self.points.back().map(|p| p.1)
    }

    /// The value at `at_s`: the last one until then.
    #[must_use]
    pub fn at(&self, at_s: f64) -> Option<f32> {
        let after = self.points.partition_point(|p| p.0 <= at_s);
        self.points.get(after.checked_sub(1)?).map(|p| p.1)
    }

    /// The points from `from_s` to `to_s`, thinned to at most `most` by keeping the lowest and the
    /// highest of each stretch, so no peak is lost; times as shares of the span.
    #[must_use]
    pub fn between(&self, from_s: f64, to_s: f64, most: usize) -> Vec<(f32, f32)> {
        let start = self.points.partition_point(|p| p.0 < from_s);
        let end = self.points.partition_point(|p| p.0 <= to_s);
        let span = (to_s - from_s).max(f64::EPSILON);
        #[expect(clippy::cast_possible_truncation, reason = "a share of 1")]
        let place = |p: &(f64, f32)| (((p.0 - from_s) / span) as f32, p.1);
        let count = end.saturating_sub(start);
        if count <= most.max(4) {
            return self.points.range(start..end).map(place).collect();
        }
        let each = count.div_ceil(most / 2);
        let mut out = Vec::with_capacity(most + 2);
        let mut at = start;
        while at < end {
            let stretch = self.points.range(at..(at + each).min(end));
            let (mut low, mut high) = (None::<&(f64, f32)>, None::<&(f64, f32)>);
            for p in stretch {
                if low.is_none_or(|l| p.1 < l.1) {
                    low = Some(p);
                }
                if high.is_none_or(|h| p.1 >= h.1) {
                    high = Some(p);
                }
            }
            if let (Some(low), Some(high)) = (low, high) {
                let (first, second) = if low.0 <= high.0 {
                    (low, high)
                } else {
                    (high, low)
                };
                out.push(place(first));
                if first.0 < second.0 {
                    out.push(place(second));
                }
            }
            at += each;
        }
        out
    }

    /// Seconds since 1970 of the oldest point kept.
    #[must_use]
    pub fn since(&self) -> Option<f64> {
        self.points.front().map(|p| p.0)
    }
}

/// Every number kept, in the order they came.
#[derive(Debug, Default)]
pub struct Signals(Mutex<Vec<Series>>);

impl Signals {
    /// Keeps `value` for `name`, now.
    pub fn push(&self, group: Group, name: &str, unit: &str, value: f64) {
        self.push_at(group, (name, unit), nervros_core::now_s(), value);
    }

    fn push_at(&self, group: Group, (name, unit): (&str, &str), at_s: f64, value: f64) {
        if !value.is_finite() {
            return;
        }
        #[expect(clippy::cast_possible_truncation, reason = "drawn in f32")]
        let value = value as f32;
        let mut all = lock(&self.0);
        let found = all.iter().position(|s| s.name == name && s.group == group);
        let at = found.unwrap_or_else(|| {
            all.push(Series {
                name: name.to_owned(),
                unit: unit.to_owned(),
                group,
                points: VecDeque::new(),
            });
            all.len() - 1
        });
        let points = &mut all[at].points;
        // A clock set back would put a point before the last one.
        if points.back().is_some_and(|p| p.0 > at_s) {
            points.clear();
        }
        points.push_back((at_s, value));
        while points.front().is_some_and(|p| at_s - p.0 > KEPT_S) {
            points.pop_front();
        }
    }

    /// Forgets `name`, as when a plot asked for again starts over.
    pub fn forget(&self, group: Group, name: &str) {
        lock(&self.0).retain(|s| s.group != group || s.name != name);
    }

    /// Reads the numbers of `group` in place.
    pub fn read<R>(&self, group: Group, with: impl FnOnce(&[&Series]) -> R) -> R {
        let all = lock(&self.0);
        let of: Vec<&Series> = all.iter().filter(|s| s.group == group).collect();
        with(&of)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn filled(n: u32) -> Signals {
        let signals = Signals::default();
        for k in 0..n {
            let value = if k == 700 { 50.0 } else { f64::from(k % 10) };
            signals.push_at(Group::Robot, ("speed", "m/s"), f64::from(k) * 0.1, value);
        }
        signals
    }

    #[test]
    fn a_thinned_curve_keeps_its_peak() {
        let signals = filled(1000);
        signals.read(Group::Robot, |s| {
            let curve = s[0].between(0.0, 100.0, 80);
            assert!(curve.len() <= 82, "{}", curve.len());
            assert!(curve.iter().any(|p| (p.1 - 50.0).abs() < 1e-6));
            assert!(curve.windows(2).all(|w| w[0].0 <= w[1].0));
        });
    }

    #[test]
    fn a_value_is_read_as_it_was_then() {
        let signals = filled(30);
        signals.read(Group::Robot, |s| {
            assert_eq!(s[0].at(0.55), Some(5.0));
            assert_eq!(s[0].at(-1.0), None);
            assert_eq!(s[0].last(), Some(9.0));
        });
    }

    #[test]
    fn old_points_go_and_a_clock_set_back_starts_over() {
        let signals = Signals::default();
        for at in [0.0, 10.0, KEPT_S + 5.0] {
            signals.push_at(Group::Asked, ("x", ""), at, 1.0);
        }
        signals.read(Group::Asked, |s| assert_eq!(s[0].since(), Some(10.0)));
        signals.push_at(Group::Asked, ("x", ""), 3.0, 2.0);
        signals.read(Group::Asked, |s| assert_eq!(s[0].since(), Some(3.0)));
        signals.push_at(Group::Asked, ("x", ""), 4.0, f64::NAN);
        signals.read(Group::Asked, |s| assert_eq!(s[0].last(), Some(2.0)));
        signals.forget(Group::Asked, "x");
        signals.read(Group::Asked, |s| assert!(s.is_empty()));
    }
}
