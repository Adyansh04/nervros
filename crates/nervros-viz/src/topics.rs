//! The robot's topics as the window lists them: what each carries, and for those looked at how
//! often it comes and how much. Nothing is read from the robot while the list is closed.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use futures::StreamExt as _;
use nervros_ros::{RobotPort, lock};
use tokio::task::{AbortHandle, JoinSet};

/// How many of the last seconds a topic's curve shows.
pub const CURVE: usize = 60;
/// How often the graph is read again while the list is open.
const GRAPH_PERIOD: Duration = Duration::from_secs(3);
/// How many topics are counted at once: each is a subscription.
const COUNTED: usize = 16;

/// One topic of the graph.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Topic {
    /// Its name, `/scan`.
    pub name: String,
    /// What it carries, `sensor_msgs/msg/LaserScan`.
    pub msg_type: String,
}

/// How a topic comes in.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Rate {
    /// Messages in each of the last seconds, oldest first.
    pub per_second: VecDeque<f32>,
    /// Bytes in the last second.
    pub bytes: u64,
}

impl Rate {
    /// Messages a second, over the last few.
    #[must_use]
    pub fn hz(&self) -> f32 {
        let last = self.per_second.len().min(5);
        if last == 0 {
            return 0.0;
        }
        #[expect(clippy::cast_precision_loss, reason = "at most five")]
        let n = last as f32;
        self.per_second.iter().rev().take(last).sum::<f32>() / n
    }

    fn second(&mut self, messages: f32, bytes: u64) {
        if self.per_second.len() == CURVE {
            self.per_second.pop_front();
        }
        self.per_second.push_back(messages);
        self.bytes = bytes;
    }
}

/// The list, kept while someone looks at it.
#[derive(Debug, Default)]
pub struct Topics {
    open: AtomicBool,
    all: Mutex<Vec<Topic>>,
    /// The topics on screen, which are counted.
    wanted: Mutex<BTreeSet<String>>,
    rates: Mutex<BTreeMap<String, Rate>>,
}

impl Topics {
    /// Opens or closes the list; closed, nothing is subscribed to.
    pub fn open(&self, on: bool) {
        self.open.store(on, Ordering::Relaxed);
    }

    /// Every topic, by name.
    #[must_use]
    pub fn all(&self) -> Vec<Topic> {
        lock(&self.all).clone()
    }

    /// Says which topics are on screen: these are counted, up to [`COUNTED`].
    pub fn want(&self, names: impl IntoIterator<Item = String>) {
        let names: BTreeSet<String> = names.into_iter().take(COUNTED).collect();
        let mut wanted = lock(&self.wanted);
        if *wanted != names {
            *wanted = names;
        }
    }

    /// How `name` comes in, once it was counted.
    #[must_use]
    pub fn rate(&self, name: &str) -> Option<Rate> {
        lock(&self.rates).get(name).cloned()
    }
}

/// Messages and bytes since they were last read.
type Tally = Arc<Mutex<(u32, u64)>>;

/// Keeps `topics` current while its list is open, and calls `changed` when it is.
pub(super) async fn follow(robot: Arc<dyn RobotPort>, topics: Arc<Topics>, changed: impl Fn()) {
    let mut second = tokio::time::interval(Duration::from_secs(1));
    let mut read = None::<tokio::time::Instant>;
    let mut counting: BTreeMap<String, (AbortHandle, Tally)> = BTreeMap::new();
    let mut tasks = JoinSet::new();
    loop {
        second.tick().await;
        while tasks.try_join_next().is_some() {}
        if !topics.open.load(Ordering::Relaxed) {
            for (_, (task, _)) in std::mem::take(&mut counting) {
                task.abort();
            }
            read = None;
            continue;
        }
        if read.is_none_or(|at| at.elapsed() >= GRAPH_PERIOD)
            && let Ok(graph) = robot.graph().await
        {
            read = Some(tokio::time::Instant::now());
            let mut all: Vec<Topic> = graph
                .topics
                .into_iter()
                .map(|(name, types)| Topic {
                    name,
                    msg_type: types.into_iter().next().unwrap_or_default(),
                })
                .collect();
            all.sort_by(|a, b| a.name.cmp(&b.name));
            *lock(&topics.all) = all;
        }
        let wanted = lock(&topics.wanted).clone();
        counting.retain(|name, (task, _)| {
            let keep = wanted.contains(name) && !task.is_finished();
            if !keep {
                task.abort();
            }
            keep
        });
        for name in wanted {
            if counting.contains_key(&name) {
                continue;
            }
            let known = lock(&topics.all).iter().find(|t| t.name == name).cloned();
            let Some(topic) = known else {
                continue;
            };
            let count = Arc::new(Mutex::new((0u32, 0u64)));
            let (robot, tally) = (Arc::clone(&robot), Arc::clone(&count));
            let task = tasks.spawn(async move {
                let Ok(mut sizes) = robot.arrivals(&topic.name, &topic.msg_type).await else {
                    return;
                };
                while let Some(size) = sizes.next().await {
                    let mut t = lock(&tally);
                    t.0 += 1;
                    t.1 += u64::try_from(size).unwrap_or(0);
                }
            });
            counting.insert(name, (task, count));
        }
        let mut rates = lock(&topics.rates);
        for (name, (_, count)) in &counting {
            let (messages, bytes) = std::mem::take(&mut *lock(count));
            #[expect(clippy::cast_precision_loss, reason = "messages in a second")]
            let messages = messages as f32;
            rates
                .entry(name.clone())
                .or_default()
                .second(messages, bytes);
        }
        drop(rates);
        changed();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_rate_is_the_mean_of_the_last_seconds_and_the_curve_stays_short() {
        let mut rate = Rate::default();
        assert!(rate.hz().abs() < 1e-6);
        for n in 0..100u8 {
            rate.second(if n < 95 { 0.0 } else { 10.0 }, 7);
        }
        assert!((rate.hz() - 10.0).abs() < 1e-6);
        assert_eq!(rate.per_second.len(), CURVE);
    }

    #[test]
    fn only_so_many_topics_are_counted_at_once() {
        let topics = Topics::default();
        topics.want((0..40).map(|n| format!("/t{n:02}")));
        assert_eq!(lock(&topics.wanted).len(), COUNTED);
    }
}
