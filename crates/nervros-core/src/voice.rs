//! Push-to-talk: the robot's speech node listens while the operator holds the talk button, and
//! what it heard becomes their message.
//!
//! NervROS reaches the node through the robot port only: `std_srvs/srv/SetBool` on the listen
//! service switches listening on and off, and the words arrive as `hri_msgs/msg/LiveSpeech`. Any
//! speech node with that pair works; `nervros-speech` is one.

use std::sync::Arc;
use std::time::Duration;

use futures::StreamExt as _;
use futures::stream::BoxStream;
use nervros_ros::{RobotPort, RosError};
use serde::Deserialize;
use serde_json::{Value, json};

const SET_BOOL: &str = "std_srvs/srv/SetBool";
const LIVE_SPEECH: &str = "hri_msgs/msg/LiveSpeech";
/// Switching on is answered at once: longer, and the node is not there.
const ON_ANSWER: Duration = Duration::from_secs(3);
/// Switching off is answered once the words are out: about 0.1 s for 5 s of speech on a CPU,
/// longer for a node that loads its model late or asks a server.
const OFF_ANSWER: Duration = Duration::from_secs(20);
/// How long the words may trail the answer, for a node that answers before it publishes.
const TRAIL: Duration = Duration::from_secs(15);

/// The `[voice]` profile section: the robot's speech node.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VoiceConfig {
    /// Switches listening on and off, `std_srvs/srv/SetBool`.
    #[serde(default = "default_listen")]
    pub listen_service: String,
    /// What the node heard, `hri_msgs/msg/LiveSpeech`.
    #[serde(default = "default_transcript")]
    pub transcript_topic: String,
}

fn default_listen() -> String {
    "/speech/listen".to_owned()
}

fn default_transcript() -> String {
    "/speech/transcript".to_owned()
}

/// Why nothing was heard.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum VoiceError {
    /// The node could not be reached.
    #[error(transparent)]
    Ros(#[from] RosError),
    /// The node said no, and why: no speech heard, no microphone.
    #[error("{0}")]
    Refused(String),
    /// The node said it heard words that never arrived.
    #[error("no words came on {0}")]
    Lost(String),
}

/// The robot's speech node, switched by the talk button.
pub struct Voice {
    robot: Arc<dyn RobotPort>,
    config: VoiceConfig,
    /// The words, followed from the press: a follow begun at the release could miss them.
    words: tokio::sync::Mutex<Option<BoxStream<'static, Result<Value, RosError>>>>,
}

impl std::fmt::Debug for Voice {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Voice")
            .field("config", &self.config)
            .finish_non_exhaustive()
    }
}

impl Voice {
    /// The speech node `config` names, on `robot`.
    #[must_use]
    pub fn new(robot: Arc<dyn RobotPort>, config: VoiceConfig) -> Self {
        Self {
            robot,
            config,
            words: tokio::sync::Mutex::default(),
        }
    }

    /// Switches listening on.
    ///
    /// # Errors
    ///
    /// The node could not be reached or refused.
    pub async fn listen(&self) -> Result<(), VoiceError> {
        let words = self
            .robot
            .messages(&self.config.transcript_topic, LIVE_SPEECH)
            .await?;
        *self.words.lock().await = Some(words);
        self.switch(true).await
    }

    /// All the words so far, each time a node that tells them while it listens has more; waits
    /// for good with one that does not. Dropped half way, it loses none.
    pub async fn so_far(&self) -> String {
        let mut words = self.words.lock().await;
        if let Some(words) = words.as_mut() {
            while let Some(Ok(message)) = words.next().await {
                let text = message["incremental"].as_str().unwrap_or_default().trim();
                if !text.is_empty() {
                    return text.to_owned();
                }
            }
        }
        std::future::pending().await
    }

    /// Switches listening off and returns the words heard since [`Voice::listen`].
    ///
    /// # Errors
    ///
    /// The node could not be reached, heard no speech, or its words never arrived.
    pub async fn hear(&self) -> Result<String, VoiceError> {
        let words = self.words.lock().await.take();
        self.switch(false).await?;
        let lost = || VoiceError::Lost(self.config.transcript_topic.clone());
        let mut words = words.ok_or_else(lost)?;
        let said = tokio::time::timeout(TRAIL, async {
            // Partial results come as `incremental` with `final` empty: only the final counts.
            while let Some(message) = words.next().await {
                let text = message?["final"]
                    .as_str()
                    .unwrap_or_default()
                    .trim()
                    .to_owned();
                if !text.is_empty() {
                    return Ok(Some(text));
                }
            }
            Ok::<_, VoiceError>(None)
        })
        .await
        .map_err(|_| lost())??;
        said.ok_or_else(lost)
    }

    async fn switch(&self, on: bool) -> Result<(), VoiceError> {
        let answer = if on { ON_ANSWER } else { OFF_ANSWER };
        let reply = self
            .robot
            .call(
                &self.config.listen_service,
                SET_BOOL,
                json!({"data": on}),
                answer,
            )
            .await?;
        if reply["success"].as_bool() == Some(true) {
            Ok(())
        } else {
            let why = reply["message"].as_str().unwrap_or_default();
            Err(VoiceError::Refused(why.to_owned()))
        }
    }
}

#[cfg(test)]
mod tests {
    use nervros_ros::fake::FakeRobot;

    use super::*;

    fn config() -> VoiceConfig {
        toml::from_str("").expect("the defaults")
    }

    /// A speech node that heard `said`, or refuses with `refusal`.
    fn node(said: &str, refusal: Option<&'static str>) -> Arc<FakeRobot> {
        let words = said.to_owned();
        Arc::new(
            FakeRobot::new()
                .with_service("/speech/listen", move |request| {
                    Ok(match (request["data"].as_bool(), refusal) {
                        (Some(false), Some(why)) => json!({"success": false, "message": why}),
                        (Some(true), _) => json!({"success": true, "message": "listening"}),
                        _ => json!({"success": true, "message": words}),
                    })
                })
                .with_topic(
                    "/speech/transcript",
                    json!({"incremental": "", "final": said, "confidence": 0.0, "locale": ""}),
                ),
        )
    }

    #[tokio::test(start_paused = true)]
    async fn the_words_heard_between_the_press_and_the_release_come_back() {
        let robot = node("Walk to the kitchen.", None);
        let voice = Voice::new(Arc::clone(&robot) as Arc<dyn RobotPort>, config());
        voice.listen().await.expect("listening");
        assert_eq!(voice.hear().await.expect("heard"), "Walk to the kitchen.");
        let switched: Vec<Value> = robot.calls().into_iter().map(|(_, r)| r).collect();
        assert_eq!(
            switched,
            vec![json!({"data": true}), json!({"data": false})]
        );
    }

    #[tokio::test(start_paused = true)]
    async fn a_refusal_says_why() {
        let voice = Voice::new(node("", Some("no speech heard")), config());
        voice.listen().await.expect("listening");
        let error = voice.hear().await.expect_err("refused");
        assert_eq!(error.to_string(), "no speech heard");
    }

    #[tokio::test(start_paused = true)]
    async fn words_that_never_come_are_lost_not_awaited_forever() {
        let voice = Voice::new(node("", None), config());
        voice.listen().await.expect("listening");
        assert!(matches!(voice.hear().await, Err(VoiceError::Lost(_))));
        // A release with no press before it has nothing to follow.
        assert!(matches!(voice.hear().await, Err(VoiceError::Lost(_))));
    }

    #[tokio::test(start_paused = true)]
    async fn a_robot_without_the_node_is_an_error() {
        let voice = Voice::new(Arc::new(FakeRobot::new()), config());
        assert!(matches!(voice.listen().await, Err(VoiceError::Ros(_))));
    }

    #[test]
    fn the_section_names_its_own_node() {
        let c: VoiceConfig = toml::from_str(
            "listen_service = \"/g1/speech/listen\"\ntranscript_topic = \"/g1/speech/heard\"",
        )
        .expect("parse");
        assert_eq!(c.listen_service, "/g1/speech/listen");
        assert_eq!(c.transcript_topic, "/g1/speech/heard");
        assert!(toml::from_str::<VoiceConfig>("listen = \"/x\"").is_err());
    }
}
