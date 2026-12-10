//! Alerts on topics (`[[alert]]`): conditions on each element of a list in a topic's messages,
//! raised once per element's key as an [`Event::Alert`] with a note for the model, and drawn as a
//! pin on a marker topic until the key has stopped meeting them for a while. An alert says something the operator should know now, such as a cart
//! lying on the floor; it decides nothing.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use async_trait::async_trait;
use nervros_ros::{Publisher, RobotPort};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use crate::integrations::Integration;
use crate::session::{Command, Event, SessionHandle};
use crate::tools::Tool;

/// How often each alert's topic is read.
const POLL: Duration = Duration::from_secs(1);

/// One `[[alert]]` of the profile.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AlertConfig {
    /// Its name, as the window shows it ("fallen cart").
    pub name: String,
    /// The topic.
    pub topic: String,
    /// Its interface type.
    #[serde(rename = "type")]
    pub msg_type: String,
    /// The field holding the list (dotted path); empty for the message as the one element.
    #[serde(default)]
    pub each: String,
    /// The element's field that names it (dotted path).
    pub key: String,
    /// What an element must meet, every condition; none raises every element once.
    #[serde(default)]
    pub when: Vec<Condition>,
    /// The words, `{field}` standing for an element's field ("Cart {id} is lying").
    pub text: String,
    /// The element's field holding a position with `x`, `y` and `z`; none draws no pin.
    pub position: Option<String>,
    /// How much it matters; a word the profile misspells is refused when it loads.
    #[serde(default)]
    pub severity: Severity,
    /// Where the pins are published (`visualization_msgs/msg/MarkerArray`, latched); optional.
    pub markers: Option<String>,
    /// How long an element's key must stop meeting the conditions before it can raise again; its
    /// pin goes then. A key flickering at a threshold within this raises once.
    #[serde(
        default = "default_rearm",
        deserialize_with = "crate::config::profile::duration"
    )]
    pub rearm_after: Duration,
}

/// Long enough that an element lost for a few polls is not a new event, short enough that a cart
/// lying again a minute later is one.
fn default_rearm() -> Duration {
    Duration::from_secs(30)
}

/// How much an alert matters: its colour in the window and on the pins.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Severity {
    /// For the record.
    Info,
    /// The operator should look.
    #[default]
    Warning,
    /// The operator should act.
    Error,
}

/// One condition on an element's field.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Condition {
    /// The field (dotted path).
    pub field: String,
    /// It equals this; numbers compare by value.
    pub equals: Option<Value>,
    /// It is a number of at least this.
    pub at_least: Option<f64>,
    /// It is a number of at most this.
    pub at_most: Option<f64>,
}

impl Condition {
    fn met(&self, element: &Value) -> bool {
        let Some(v) = field(element, &self.field) else {
            return false;
        };
        let number = v.as_f64();
        self.equals
            .as_ref()
            .is_none_or(|e| match (number, e.as_f64()) {
                (Some(a), Some(b)) => (a - b).abs() < 1e-9,
                _ => v == e,
            })
            && self.at_least.is_none_or(|m| number.is_some_and(|x| x >= m))
            && self.at_most.is_none_or(|m| number.is_some_and(|x| x <= m))
    }
}

/// An alert as raised.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Alert {
    /// The `[[alert]]`'s name.
    pub name: String,
    /// The element's key.
    pub key: String,
    /// The filled-in words.
    pub text: String,
    /// How much it matters.
    pub severity: Severity,
    /// Where, in `frame`, m; none when the element has no position.
    pub position: Option<[f64; 3]>,
    /// The message's frame.
    pub frame: String,
}

/// The value at a dotted path.
fn field<'v>(v: &'v Value, path: &str) -> Option<&'v Value> {
    path.split('.').try_fold(v, |v, k| v.get(k))
}

/// A value as text: a string without its quotes.
fn plain(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        Value::Null => String::new(),
        other => other.to_string(),
    }
}

/// `text` with each `{path}` replaced by the element's field; an unknown one is left as it is.
fn fill(text: &str, element: &Value) -> String {
    let mut out = String::new();
    let mut rest = text;
    while let Some(open) = rest.find('{') {
        let Some(len) = rest[open..].find('}') else {
            break;
        };
        out.push_str(&rest[..open]);
        let token = &rest[open..=open + len];
        match field(element, &token[1..token.len() - 1]) {
            Some(v) => out.push_str(&plain(v)),
            None => out.push_str(token),
        }
        rest = &rest[open + len + 1..];
    }
    out.push_str(rest);
    out
}

/// The keys one alert has raised, each with when it last met every condition.
type Raised = BTreeMap<String, Instant>;

/// What one message changes for an alert.
#[derive(Debug, Default)]
pub(crate) struct Checked {
    /// The alerts it raises.
    pub(crate) raised: Vec<Alert>,
    /// The keys that have not met the conditions for `rearm_after`: they may raise again.
    pub(crate) cleared: Vec<String>,
}

/// What `msg` changes at `now`: an element meeting every condition raises its alert unless its
/// key is raised, and keeps the key raised; a key that has not met them for `rearm_after` clears.
pub(crate) fn check(
    config: &AlertConfig,
    msg: &Value,
    raised: &mut Raised,
    now: Instant,
) -> Checked {
    let elements: Vec<&Value> = if config.each.is_empty() {
        vec![msg]
    } else {
        field(msg, &config.each)
            .and_then(Value::as_array)
            .map(|a| a.iter().collect())
            .unwrap_or_default()
    };
    let frame = plain(&msg["header"]["frame_id"]);
    let mut out = Checked::default();
    for element in elements
        .into_iter()
        .filter(|e| config.when.iter().all(|c| c.met(e)))
    {
        let Some(key) = field(element, &config.key).map(plain) else {
            continue;
        };
        if raised.insert(key.clone(), now).is_none() {
            out.raised.push(Alert {
                name: config.name.clone(),
                key,
                text: fill(&config.text, element),
                severity: config.severity,
                position: config
                    .position
                    .as_deref()
                    .and_then(|p| field(element, p))
                    .and_then(|p| Some([p["x"].as_f64()?, p["y"].as_f64()?, p["z"].as_f64()?])),
                frame: frame.clone(),
            });
        }
    }
    raised.retain(|key, met| {
        let holds = now.saturating_duration_since(*met) <= config.rearm_after;
        if !holds {
            out.cleared.push(key.clone());
        }
        holds
    });
    out
}

/// A pin per alert with a position, in its severity's colour, 0.6 m above it, with its words; the
/// first marker clears what an earlier set left.
fn pins(alerts: &[&Alert]) -> Value {
    let mut markers = vec![json!({ "action": 3 })];
    for (k, a) in alerts.iter().enumerate() {
        let Some([x, y, z]) = a.position else {
            continue;
        };
        let header = json!({ "frame_id": a.frame, "stamp": { "sec": 0, "nanosec": 0 } });
        let (red, green, blue) = match a.severity {
            Severity::Error => (0.949, 0.376, 0.365),
            Severity::Info => (0.400, 0.600, 0.950),
            Severity::Warning => (0.953, 0.651, 0.169),
        };
        let at = |height_m: f64| {
            json!({ "position": { "x": x, "y": y, "z": z + height_m },
                    "orientation": { "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0 } })
        };
        let id = i32::try_from(k).unwrap_or(i32::MAX);
        markers.push(json!({
            "header": header, "ns": "alert", "id": id, "type": 2, "action": 0, "pose": at(0.6),
            "scale": { "x": 0.4, "y": 0.4, "z": 0.4 },
            "color": { "r": red, "g": green, "b": blue, "a": 1.0 },
        }));
        markers.push(json!({
            "header": header, "ns": "alert_text", "id": id, "type": 9, "action": 0,
            "pose": at(1.0), "scale": { "x": 0.0, "y": 0.0, "z": 0.2 },
            "color": { "r": 1.0, "g": 1.0, "b": 1.0, "a": 1.0 }, "text": a.text,
        }));
    }
    json!({ "markers": markers })
}

/// The alerts, started when the profile has any `[[alert]]`; dropping it stops the watchers.
pub struct Alerts {
    shared: Arc<Shared>,
    watchers: Vec<tokio::task::JoinHandle<()>>,
}

impl Drop for Alerts {
    fn drop(&mut self) {
        for w in &self.watchers {
            w.abort();
        }
    }
}

impl std::fmt::Debug for Alerts {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Alerts").finish_non_exhaustive()
    }
}

struct Shared {
    robot: Arc<dyn RobotPort>,
    session: OnceLock<SessionHandle>,
    /// Each raised alert with its marker topic.
    raised: Mutex<Vec<(Option<String>, Alert)>>,
    publishers: tokio::sync::Mutex<BTreeMap<String, Publisher>>,
}

impl Alerts {
    /// Watches each alert's topic on `robot`. Must run inside a tokio runtime.
    #[must_use]
    pub fn start(configs: &[AlertConfig], robot: Arc<dyn RobotPort>) -> Arc<Self> {
        let shared = Arc::new(Shared {
            robot,
            session: OnceLock::new(),
            raised: Mutex::new(Vec::new()),
            publishers: tokio::sync::Mutex::new(BTreeMap::new()),
        });
        let watchers = configs
            .iter()
            .map(|c| tokio::spawn(watch(c.clone(), Arc::clone(&shared))))
            .collect();
        Arc::new(Self { shared, watchers })
    }
}

/// Reads one alert's topic for as long as the process runs.
async fn watch(config: AlertConfig, shared: Arc<Shared>) {
    let mut raised = Raised::new();
    loop {
        tokio::time::sleep(POLL).await;
        // Nothing is raised before the session can hear it.
        let Some(session) = shared.session.get() else {
            continue;
        };
        let Ok(msg) = shared
            .robot
            .latest_shared(&config.topic, &config.msg_type, POLL)
            .await
        else {
            continue;
        };
        // Checked on every poll, not only when it changes: a topic published on change sends
        // nothing new while its keys still hold, and they must not clear for that.
        let checked = check(&config, &msg, &mut raised, Instant::now());
        if !checked.cleared.is_empty() {
            tracing::info!(alert = %config.name, keys = ?checked.cleared, "cleared");
            crate::lock(&shared.raised)
                .retain(|(_, a)| a.name != config.name || !checked.cleared.contains(&a.key));
        }
        let changed = !checked.raised.is_empty() || !checked.cleared.is_empty();
        for alert in checked.raised {
            tracing::warn!(alert = %alert.name, key = %alert.key, "{}", alert.text);
            session.send(Command::Note(format!(
                "Alert ({}): {}",
                alert.name, alert.text
            )));
            session.emit(Event::Alert {
                alert: Box::new(alert.clone()),
            });
            crate::lock(&shared.raised).push((config.markers.clone(), alert));
        }
        if changed && let Some(topic) = &config.markers {
            shared.publish(topic).await;
        }
    }
}

impl Shared {
    /// Publishes the pins of every alert raised on `topic`.
    async fn publish(&self, topic: &str) {
        let raised = crate::lock(&self.raised).clone();
        let mine: Vec<&Alert> = raised
            .iter()
            .filter(|(t, _)| t.as_deref() == Some(topic))
            .map(|(_, a)| a)
            .collect();
        let mut publishers = self.publishers.lock().await;
        if !publishers.contains_key(topic) {
            match self
                .robot
                .latched_publisher(topic, "visualization_msgs/msg/MarkerArray")
                .await
            {
                Ok(p) => {
                    publishers.insert(topic.to_owned(), p);
                }
                Err(e) => {
                    tracing::warn!(error = %e, topic, "the alerts' pins are not published");
                    return;
                }
            }
        }
        if let Some(p) = publishers.get(topic) {
            p.send(pins(&mine));
        }
    }
}

#[async_trait]
impl Integration for Alerts {
    fn id(&self) -> &'static str {
        "alerts"
    }

    fn tools(&self) -> Vec<Arc<dyn Tool>> {
        Vec::new()
    }

    fn status(&self) -> Vec<String> {
        crate::lock(&self.shared.raised)
            .iter()
            .map(|(_, a)| format!("Alert ({}): {}", a.name, a.text))
            .collect()
    }

    async fn stop(&self) -> Vec<String> {
        Vec::new()
    }

    fn attach(&self, session: &SessionHandle) {
        let _ = self.shared.session.set(session.clone());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fallen() -> AlertConfig {
        toml::from_str(
            r#"
            name = "fallen cart"
            topic = "/carts"
            type = "my_msgs/msg/CartArray"
            each = "carts"
            key = "id"
            when = [{ field = "stance", equals = 2 }, { field = "stance_confidence", at_least = 0.6 }]
            text = "Cart {id} is lying on the floor"
            position = "pose.position"
            severity = "error"
            markers = "/nervros/alerts"
            "#,
        )
        .unwrap()
    }

    fn carts(stances: &[(&str, u8, f64)]) -> Value {
        let list: Vec<Value> = stances
            .iter()
            .map(|(id, stance, confidence)| {
                json!({ "id": id, "stance": stance, "stance_confidence": confidence,
                        "pose": { "position": { "x": 6.2, "y": 5.6, "z": 0.05 } } })
            })
            .collect();
        json!({ "header": { "frame_id": "map" }, "carts": list })
    }

    #[test]
    fn a_key_raises_once_and_only_when_every_condition_holds() {
        let config = fallen();
        let mut raised = Raised::new();
        let now = Instant::now();
        let first = check(
            &config,
            &carts(&[("L1", 1, 0.9), ("L7", 2, 0.8), ("L9", 2, 0.5)]),
            &mut raised,
            now,
        )
        .raised;
        assert_eq!(first.len(), 1, "{first:?}");
        assert_eq!(first[0].key, "L7");
        assert_eq!(first[0].text, "Cart L7 is lying on the floor");
        assert_eq!(first[0].position, Some([6.2, 5.6, 0.05]));
        assert_eq!(first[0].frame, "map");
        assert!(
            check(&config, &carts(&[("L7", 2, 0.9)]), &mut raised, now)
                .raised
                .is_empty()
        );
        let later = check(
            &config,
            &carts(&[("L7", 2, 0.9), ("L9", 2, 0.7)]),
            &mut raised,
            now,
        )
        .raised;
        assert_eq!(
            later.iter().map(|a| a.key.as_str()).collect::<Vec<_>>(),
            ["L9"]
        );
    }

    #[test]
    fn a_missing_field_or_list_raises_nothing() {
        let config = fallen();
        let mut raised = Raised::new();
        let now = Instant::now();
        let none = json!({ "carts": [{ "id": "L2" }] });
        assert!(check(&config, &none, &mut raised, now).raised.is_empty());
        assert!(
            check(&config, &json!({}), &mut raised, now)
                .raised
                .is_empty()
        );
        assert!(raised.is_empty());
    }

    #[test]
    fn the_message_itself_is_the_element_without_each() {
        let config: AlertConfig = toml::from_str(
            r#"
            name = "battery"
            topic = "/battery"
            type = "sensor_msgs/msg/BatteryState"
            key = "header.frame_id"
            when = [{ field = "percentage", at_most = 0.15 }]
            text = "Battery at {percentage}, {missing} kept"
            "#,
        )
        .unwrap();
        let mut raised = Raised::new();
        let msg = json!({ "header": { "frame_id": "battery" }, "percentage": 0.1 });
        let alerts = check(&config, &msg, &mut raised, Instant::now()).raised;
        assert_eq!(alerts.len(), 1);
        assert_eq!(alerts[0].text, "Battery at 0.1, {missing} kept");
        assert_eq!(alerts[0].severity, Severity::Warning);
        let typo = toml::from_str::<AlertConfig>(
            "name = \"n\"\ntopic = \"/t\"\ntype = \"m\"\nkey = \"k\"\ntext = \"t\"\nseverity = \"warn\"",
        );
        assert!(typo.is_err());
        assert_eq!(alerts[0].position, None);
        let negative = toml::from_str::<AlertConfig>(
            "name = \"n\"\ntopic = \"/t\"\ntype = \"m\"\nkey = \"k\"\ntext = \"t\"\nrearm_after = -1",
        );
        assert!(negative.is_err());
    }

    #[test]
    fn a_key_raises_again_only_once_it_has_been_clear_for_rearm_after() {
        let config = AlertConfig {
            rearm_after: Duration::from_secs(30),
            ..fallen()
        };
        assert_eq!(fallen().rearm_after, Duration::from_secs(30), "the default");
        let mut raised = Raised::new();
        let start = Instant::now();
        let at = |s: u64| start + Duration::from_secs(s);
        let lying = carts(&[("L7", 2, 0.8)]);
        let unsure = carts(&[("L7", 2, 0.5)]);
        assert_eq!(check(&config, &lying, &mut raised, at(0)).raised.len(), 1);
        let flicker = check(&config, &unsure, &mut raised, at(10));
        assert!(
            flicker.cleared.is_empty(),
            "a flicker within 30 s keeps the key"
        );
        let back = check(&config, &lying, &mut raised, at(20));
        assert!(back.raised.is_empty(), "and does not raise it again");
        let gone = check(&config, &unsure, &mut raised, at(51));
        assert_eq!(gone.cleared, ["L7"]);
        assert_eq!(
            check(&config, &lying, &mut raised, at(60)).raised.len(),
            1,
            "clear for 30 s, it raises again"
        );
        let quick: AlertConfig = toml::from_str(
            "name = \"n\"\ntopic = \"/t\"\ntype = \"m\"\nkey = \"k\"\ntext = \"t\"\nrearm_after = \"5s\"",
        )
        .unwrap();
        assert_eq!(quick.rearm_after, Duration::from_secs(5));
    }

    #[test]
    fn pins_clear_first_and_skip_alerts_without_a_position() {
        let config = fallen();
        let mut raised = Raised::new();
        let mut alerts = check(
            &config,
            &carts(&[("L7", 2, 0.8)]),
            &mut raised,
            Instant::now(),
        )
        .raised;
        alerts.push(Alert {
            position: None,
            ..alerts[0].clone()
        });
        let markers = pins(&alerts.iter().collect::<Vec<_>>());
        let list = markers["markers"].as_array().unwrap();
        assert_eq!(list.len(), 3);
        assert_eq!(list[0]["action"], 3);
        assert_eq!(list[1]["ns"], "alert");
        assert_eq!(list[1]["pose"]["position"]["z"], json!(0.65));
        assert_eq!(list[2]["text"], "Cart L7 is lying on the floor");
    }
}
