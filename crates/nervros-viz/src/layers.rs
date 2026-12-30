//! What the viewer draws, layer by layer: the switches the operator hides each with, how each
//! comes in, and why one is not on the map.

use std::collections::{BTreeSet, VecDeque};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, MutexGuard};
use std::time::{Duration, Instant};

use nervros_ros::lock;
use tokio::sync::watch;

/// How long the rate of a layer's messages is counted over.
const COUNTED: Duration = Duration::from_secs(3);

/// One layer: its name, whether it is shown, and for one that draws a topic how that comes in.
#[derive(Debug, Clone, Default)]
struct Entry {
    name: String,
    shown: bool,
    topic: Option<String>,
    group: Option<String>,
    note: Option<String>,
    came: VecDeque<Instant>,
}

/// A layer as the window lists it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LayerState {
    /// What the list calls it.
    pub name: String,
    /// Whether it is on.
    pub shown: bool,
    /// The topic it draws, for a layer that draws one topic.
    pub topic: Option<String>,
    /// The heading it was given when it was made.
    pub group: Option<String>,
    /// Its messages a second.
    pub hz: Option<f32>,
    /// Why it is not on the map, though it is shown.
    pub note: Option<String>,
}

/// Every layer the viewer draws, in order, each shown or hidden by the operator.
#[derive(Debug, Default)]
pub struct Layers {
    list: Mutex<Vec<Entry>>,
    /// Counts the switches made, so that a layer's task starts and stops at once.
    switched: watch::Sender<u64>,
    /// The labels leave the world model's ids out, as before an audience.
    plain: AtomicBool,
}

impl Layers {
    /// Leaves the ids out of the labels on the map, or puts them back, from the next message on.
    pub fn plain(&self, on: bool) {
        self.plain.store(on, Ordering::Relaxed);
    }

    pub(super) fn without_ids(&self) -> bool {
        self.plain.load(Ordering::Relaxed)
    }

    fn lock(&self) -> MutexGuard<'_, Vec<Entry>> {
        lock(&self.list)
    }

    /// Adds a layer at the end, unless one has that name.
    pub fn add(&self, name: &str, shown: bool) {
        self.add_topic(name, (None, None), shown);
    }

    /// Adds the layer that draws `topic`, listed under `group`.
    pub(crate) fn add_topic(
        &self,
        name: &str,
        (topic, group): (Option<&str>, Option<&str>),
        shown: bool,
    ) {
        let mut list = self.lock();
        if !list.iter().any(|e| e.name == name) {
            list.push(Entry {
                name: name.to_owned(),
                shown,
                topic: topic.map(str::to_owned),
                group: group.map(str::to_owned),
                ..Entry::default()
            });
        }
    }

    /// The layers and whether each is shown.
    #[must_use]
    pub fn list(&self) -> Vec<(String, bool)> {
        let list = self.lock();
        list.iter().map(|e| (e.name.clone(), e.shown)).collect()
    }

    /// The layers and how each comes in.
    #[must_use]
    pub fn states(&self) -> Vec<LayerState> {
        let now = Instant::now();
        let list = self.lock();
        let state = |e: &Entry| {
            let counted = e
                .came
                .iter()
                .filter(|at| now.duration_since(**at) < COUNTED)
                .count();
            #[expect(clippy::cast_precision_loss, reason = "messages in a few seconds")]
            let hz = counted as f32 / COUNTED.as_secs_f32();
            LayerState {
                name: e.name.clone(),
                shown: e.shown,
                topic: e.topic.clone(),
                group: e.group.clone(),
                hz: (e.shown && counted > 0).then_some(hz),
                note: e.note.clone().filter(|_| e.shown),
            }
        };
        list.iter().map(state).collect()
    }

    /// Whether the layer that draws `topic` is shown; none when no layer does.
    #[must_use]
    pub fn of_topic(&self, topic: &str) -> Option<bool> {
        let list = self.lock();
        let of = list.iter().find(|e| e.topic.as_deref() == Some(topic))?;
        Some(of.shown)
    }

    /// Shows the layer that draws `topic` if it is hidden, hides it if it is shown; false when no
    /// layer does.
    pub(crate) fn turn_topic(&self, topic: &str) -> bool {
        let mut list = self.lock();
        let of = list.iter_mut().find(|e| e.topic.as_deref() == Some(topic));
        let found = of.map(|e| e.shown = !e.shown).is_some();
        drop(list);
        self.switched.send_modify(|n| *n += 1);
        found
    }

    /// Shows or hides a layer.
    pub fn set(&self, name: &str, shown: bool) {
        if let Some(entry) = self.lock().iter_mut().find(|e| e.name == name) {
            entry.shown = shown;
        }
        self.switched.send_modify(|n| *n += 1);
    }

    /// Whether a layer is shown; one never added is.
    #[must_use]
    pub fn shown(&self, name: &str) -> bool {
        self.lock()
            .iter()
            .find(|e| e.name == name)
            .is_none_or(|e| e.shown)
    }

    /// Changes each time a layer is shown or hidden.
    pub(crate) fn switched(&self) -> watch::Receiver<u64> {
        self.switched.subscribe()
    }

    /// Says why a layer is not on the map, or that it is.
    pub(crate) fn tell(&self, name: &str, note: Option<String>) {
        if let Some(entry) = self.lock().iter_mut().find(|e| e.name == name)
            && entry.note != note
        {
            entry.note = note;
        }
    }

    /// Counts a message of a layer's topic.
    pub(crate) fn came(&self, name: &str) {
        /// Enough for any rate a person tells apart.
        const KEPT: usize = 300;
        if let Some(entry) = self.lock().iter_mut().find(|e| e.name == name) {
            if entry.came.len() == KEPT {
                entry.came.pop_front();
            }
            entry.came.push_back(Instant::now());
        }
    }
}

/// An entity path segment from a name: lowercase letters, digits and underscores; `_` for an
/// empty name, which would leave an empty segment.
pub(crate) fn slug(name: &str) -> String {
    let s: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() {
                c.to_ascii_lowercase()
            } else {
                '_'
            }
        })
        .collect();
    if s.is_empty() { "_".to_owned() } else { s }
}

/// [`slug`] of `name`, numbered when `used` holds it already, so names that differ only in what
/// a slug drops keep their own entity. Records the result in `used`.
pub(crate) fn unique_slug(name: &str, used: &mut BTreeSet<String>) -> String {
    let base = slug(name);
    let (mut s, mut n) = (base.clone(), 1);
    while !used.insert(s.clone()) {
        n += 1;
        s = format!("{base}_{n}");
    }
    s
}

/// An id as one entity path segment: letters, digits, `_` and `-` kept, the rest `_`, so an id
/// holding `/` or a space neither nests nor merges entities. Case is kept, as ids are shown.
pub(crate) fn path_part(id: &str) -> String {
    let s: String = id
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if s.is_empty() { "_".to_owned() } else { s }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_layer_never_added_is_shown_and_a_hidden_one_says_so() {
        let layers = Layers::default();
        layers.add("Scan", true);
        layers.add("Walls", false);
        layers.add("Scan", false);
        assert_eq!(
            layers.list(),
            [("Scan".to_owned(), true), ("Walls".to_owned(), false)]
        );
        layers.set("Scan", false);
        assert!(!layers.shown("Scan"));
        assert!(layers.shown("never added"));
    }

    #[test]
    fn names_become_entity_paths() {
        assert_eq!(slug("Floor plan (canopy)"), "floor_plan__canopy_");
        assert_eq!(slug(""), "_", "an empty name is no empty segment");
    }

    #[test]
    fn names_a_slug_merges_keep_their_own_entity() {
        let mut used = BTreeSet::new();
        assert_eq!(unique_slug("Local costmap", &mut used), "local_costmap");
        assert_eq!(unique_slug("Local-costmap", &mut used), "local_costmap_2");
        assert_eq!(unique_slug("local costmap", &mut used), "local_costmap_3");
    }

    #[test]
    fn an_id_is_one_path_segment() {
        assert_eq!(path_part("O12"), "O12");
        assert_eq!(path_part("a/b c"), "a_b_c");
        assert_eq!(path_part(""), "_");
    }

    #[test]
    fn a_layer_says_how_it_comes_in_and_why_it_does_not() {
        let layers = Layers::default();
        layers.add_topic("Plan", (Some("/plan"), Some("Navigation")), true);
        let mut switched = layers.switched();
        layers.came("Plan");
        layers.tell(
            "Plan",
            Some("TF does not place `odom` on the map".to_owned()),
        );
        let state = &layers.states()[0];
        assert!(state.hz.is_some_and(|hz| hz > 0.0) && state.note.is_some());
        assert_eq!(state.group.as_deref(), Some("Navigation"));
        assert!(!switched.has_changed().unwrap());
        assert!(layers.turn_topic("/plan") && !layers.turn_topic("/other"));
        assert!(switched.has_changed().unwrap());
        switched.mark_unchanged();
        let state = &layers.states()[0];
        assert_eq!(
            (state.shown, state.hz, state.note.clone()),
            (false, None, None)
        );
    }
}
