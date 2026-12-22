//! The port on a live ROS graph without a robot: what only the middleware can show. Ignored by
//! default; run in a sourced environment, with a Zenoh router up where the RMW needs one:
//!
//! ```text
//! source scripts/ros-env.sh && cargo test -p nervros-ros --test graph -- --ignored
//! ```

#![expect(
    clippy::unwrap_used,
    reason = "a live check: any failure should stop it loudly"
)]

use std::time::{Duration, Instant};

use nervros_ros::{R2rConfig, R2rPort, RobotPort};
use serde_json::{Value, json};

const JOINTS: &str = "sensor_msgs/msg/JointState";
/// Longer than the port gives discovery.
const DISCOVERED: Duration = Duration::from_millis(3500);

fn port(name: &str) -> R2rPort {
    R2rPort::start(R2rConfig {
        node_name: name.to_owned(),
        ..R2rConfig::default()
    })
    .unwrap()
}

/// A node of its own that sends one joint's state every `period`, until the task is aborted.
fn joint(name: &'static str, topic: String, period: Duration) -> tokio::task::JoinHandle<()> {
    tokio::spawn(async move {
        let node = port(&format!("{name}_driver"));
        let publisher = node.publisher(&topic, JOINTS).await.unwrap();
        loop {
            publisher.send(json!({"name": [name], "position": [1.0]}));
            tokio::time::sleep(period).await;
        }
    })
}

fn names(state: &Value) -> Vec<&str> {
    let mut names: Vec<&str> = state["name"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(Value::as_str)
        .collect();
    names.sort_unstable();
    names
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs a ROS graph"]
async fn joints_sent_by_several_nodes_are_read_together_from_the_first_read_on() {
    let topic = format!("/nervros_graph_{}/joint_states", std::process::id());
    let _arm = joint("elbow", topic.clone(), Duration::from_millis(10));
    let hand = joint("finger", topic.clone(), Duration::from_millis(400));
    let reader = port("reader");
    tokio::time::sleep(DISCOVERED).await;
    let read = || reader.latest(&topic, JOINTS, Duration::from_secs(3));

    let first = read().await.unwrap();
    assert_eq!(names(&first), ["elbow", "finger"]);
    let start = Instant::now();
    assert_eq!(names(&read().await.unwrap()), ["elbow", "finger"]);
    assert!(start.elapsed() < Duration::from_millis(100), "read at once");

    hand.abort();
    tokio::time::sleep(Duration::from_secs(16)).await;
    assert_eq!(names(&read().await.unwrap()), ["elbow"], "the hand is gone");
}
