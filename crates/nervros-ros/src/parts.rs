//! Topics whose messages may each hold a part of the whole: where an arm, its hand and the base
//! publish their joints apart, one joint state never holds them all. Their parts are kept and read
//! together, as `robot_state_publisher` and the diagnostic aggregator read them.

use std::collections::HashMap;
use std::collections::hash_map::Entry;
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::Value;

/// The oldest a part may be: what its publisher said before it went quiet is not the state now.
const FRESH: Duration = Duration::from_secs(15);
/// How long after a topic's first message its reads wait for the publishers not heard yet.
const SETTLE: Duration = Duration::from_secs(1);
/// The most parts kept, against a publisher that names something else each time.
const MOST: usize = 64;

/// How a type lists what its messages hold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Lists {
    /// Names, and lists of values in the same order, each of which may be empty.
    Columns {
        names: &'static str,
        values: &'static [&'static str],
    },
    /// Items that each have a `name`.
    Items(&'static str),
}

impl Lists {
    fn of(ty: &str) -> Option<Self> {
        match ty {
            "sensor_msgs/msg/JointState" => Some(Self::Columns {
                names: "name",
                values: &["position", "velocity", "effort"],
            }),
            "diagnostic_msgs/msg/DiagnosticArray" => Some(Self::Items("status")),
            _ => None,
        }
    }

    fn names<'a>(&self, message: &'a Value) -> Vec<&'a str> {
        let named = |v: &'a Value| v.as_str().unwrap_or_default();
        match self {
            Self::Columns { names, .. } => items(message, names).iter().map(named).collect(),
            Self::Items(list) => items(message, list)
                .iter()
                .map(|item| named(&item["name"]))
                .collect(),
        }
    }
}

fn items<'a>(message: &'a Value, list: &str) -> &'a [Value] {
    message[list].as_array().map_or(&[], Vec::as_slice)
}

/// The parts of one topic, a message for each set of names, in the order they were first heard.
#[derive(Debug)]
pub(crate) struct Parts {
    lists: Lists,
    heard: Vec<(Instant, Arc<Value>)>,
    publishers: usize,
    since: Option<Instant>,
}

impl Parts {
    /// The parts of a topic of `ty` with that many publishers; none for a type whose messages
    /// are each the whole.
    pub(crate) fn of(ty: &str, publishers: usize) -> Option<Self> {
        Some(Self {
            lists: Lists::of(ty)?,
            heard: Vec::new(),
            publishers,
            since: None,
        })
    }

    /// Takes a message that came at `at`, and gives what the topic says with it: the message
    /// itself while it holds all there is.
    pub(crate) fn add(&mut self, at: Instant, message: Arc<Value>) -> Arc<Value> {
        self.since.get_or_insert(at);
        self.heard
            .retain(|(then, _)| at.saturating_duration_since(*then) <= FRESH);
        let names = self.lists.names(&message);
        let same = self
            .heard
            .iter()
            .position(|(_, m)| self.lists.names(m) == names);
        if let Some(i) = same {
            self.heard[i] = (at, Arc::clone(&message));
        } else {
            if self.heard.len() == MOST
                && let Some(oldest) = (0..MOST).min_by_key(|&i| self.heard[i].0)
            {
                self.heard.remove(oldest);
            }
            self.heard.push((at, Arc::clone(&message)));
        }
        if self.heard.len() == 1 {
            return message;
        }
        Arc::new(self.together(&message))
    }

    /// Until when a read waits for publishers not heard yet: none once there is a part for each.
    pub(crate) fn settles(&self) -> Option<Instant> {
        self.since
            .filter(|_| self.heard.len() < self.publishers)
            .map(|since| since + SETTLE)
    }

    /// Each name with its newest value, in the order the names were first heard; the rest is as in
    /// `newest`.
    fn together(&self, newest: &Value) -> Value {
        let mut order: Vec<(&str, &Value, usize)> = Vec::new();
        let mut known: HashMap<&str, (usize, Instant)> = HashMap::new();
        for (at, message) in &self.heard {
            for (i, name) in self.lists.names(message).into_iter().enumerate() {
                match known.entry(name) {
                    Entry::Vacant(e) => {
                        e.insert((order.len(), *at));
                        order.push((name, message, i));
                    }
                    Entry::Occupied(mut e) if e.get().1 <= *at => {
                        let place = e.get().0;
                        order[place] = (name, message, i);
                        e.insert((place, *at));
                    }
                    Entry::Occupied(_) => {}
                }
            }
        }
        let mut whole = newest.clone();
        match self.lists {
            Lists::Columns { names, values } => {
                whole[names] = order.iter().map(|(name, ..)| *name).collect();
                for list in values {
                    // A list no part fills stays empty; one that some fill lines up with the names.
                    let filled = self.heard.iter().any(|(_, m)| !items(m, list).is_empty());
                    let value = |(_, m, i): &(&str, &Value, usize)| {
                        items(m, list).get(*i).cloned().unwrap_or_default()
                    };
                    whole[*list] = order.iter().filter(|_| filled).map(value).collect();
                }
            }
            Lists::Items(list) => {
                whole[list] = order.iter().map(|(_, m, i)| m[list][*i].clone()).collect();
            }
        }
        whole
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    const JOINTS: &str = "sensor_msgs/msg/JointState";

    fn after(start: Instant, seconds: f64) -> Instant {
        start + Duration::from_secs_f64(seconds)
    }

    #[test]
    fn joints_published_apart_are_read_together_each_with_its_newest_value() {
        let mut parts = Parts::of(JOINTS, 2).unwrap();
        let t = Instant::now();
        let wheels = json!({"header": {"stamp": 1}, "name": ["left", "right"],
            "position": [7.0, 8.0], "velocity": [0.5, 0.6], "effort": []});
        let arm = json!({"header": {"stamp": 2}, "name": ["elbow"],
            "position": [1.5], "velocity": [], "effort": []});
        parts.add(t, Arc::new(wheels));
        assert_eq!(
            *parts.add(after(t, 0.1), Arc::new(arm)),
            json!({"header": {"stamp": 2}, "name": ["left", "right", "elbow"],
                "position": [7.0, 8.0, 1.5], "velocity": [0.5, 0.6, null], "effort": []})
        );
        let moved = json!({"header": {"stamp": 3}, "name": ["left", "right"],
            "position": [7.5, 8.5], "velocity": [0.0, 0.0], "effort": []});
        assert_eq!(
            parts.add(after(t, 0.2), Arc::new(moved))["position"],
            json!([7.5, 8.5, 1.5]),
            "each joint stays in its place"
        );
        // A joint that two nodes send has the value of the one that spoke last.
        let all = json!({"name": ["elbow", "left"], "position": [2.0, 9.0]});
        assert_eq!(
            parts.add(after(t, 0.3), Arc::new(all))["position"],
            json!([9.0, 8.5, 2.0])
        );
    }

    #[test]
    fn a_message_that_holds_everything_is_passed_on_as_it_is() {
        let mut parts = Parts::of(JOINTS, 1).unwrap();
        let t = Instant::now();
        for i in 0..3 {
            let message = Arc::new(json!({"name": ["a", "b"], "position": [i]}));
            let read = parts.add(after(t, f64::from(i)), Arc::clone(&message));
            assert!(Arc::ptr_eq(&read, &message));
        }
        assert!(Parts::of("sensor_msgs/msg/Imu", 2).is_none());
    }

    #[test]
    fn a_part_nobody_sends_any_more_is_left_out() {
        let mut parts = Parts::of(JOINTS, 2).unwrap();
        let t = Instant::now();
        let one = |name: &str| Arc::new(json!({"name": [name], "position": [1.0]}));
        parts.add(t, one("gripper"));
        let read = |parts: &mut Parts, s| parts.add(after(t, s), one("elbow"))["name"].clone();
        assert_eq!(read(&mut parts, 14.0), json!(["gripper", "elbow"]));
        assert_eq!(read(&mut parts, 16.0), json!(["elbow"]));
    }

    #[test]
    fn reads_wait_until_each_publisher_was_heard_or_had_its_time() {
        let mut parts = Parts::of(JOINTS, 2).unwrap();
        assert_eq!(parts.settles(), None, "nothing heard: nothing to complete");
        let t = Instant::now();
        let one = |name: &str| Arc::new(json!({"name": [name], "position": [1.0]}));
        parts.add(t, one("elbow"));
        parts.add(after(t, 0.5), one("elbow"));
        assert_eq!(parts.settles(), Some(t + SETTLE));
        parts.add(after(t, 0.6), one("wheel"));
        assert_eq!(parts.settles(), None);
    }

    #[test]
    fn the_statuses_of_several_nodes_are_read_together() {
        let mut parts = Parts::of("diagnostic_msgs/msg/DiagnosticArray", 2).unwrap();
        let t = Instant::now();
        let from = |name: &str, level: u8| {
            Arc::new(json!({"status": [{"name": name, "level": level, "values": []}]}))
        };
        parts.add(t, from("motors", 0));
        parts.add(t, from("camera", 0));
        let read = parts.add(after(t, 1.0), from("motors", 2));
        let levels: Vec<_> = items(&read, "status")
            .iter()
            .map(|s| (s["name"].as_str().unwrap(), s["level"].as_u64().unwrap()))
            .collect();
        assert_eq!(levels, [("motors", 2), ("camera", 0)]);
    }

    #[test]
    fn a_publisher_that_names_something_else_each_time_is_bounded() {
        let mut parts = Parts::of(JOINTS, 1).unwrap();
        let t = Instant::now();
        for i in 0..500 {
            parts.add(t, Arc::new(json!({"name": [i.to_string()]})));
        }
        assert_eq!(parts.heard.len(), MOST);
        // Neither names nor lists: read as it is.
        let odd = Arc::new(json!({"name": 3}));
        let mut parts = Parts::of(JOINTS, 1).unwrap();
        assert!(Arc::ptr_eq(&parts.add(t, Arc::clone(&odd)), &odd));
    }
}
