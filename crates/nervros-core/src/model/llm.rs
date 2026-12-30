//! The only module that imports `rig`.
//!
//! It turns a model from `models.toml` into a rig agent builder, and runs one prompt against the
//! router's candidates in order: a 429 or a server that does not answer parks the model, a busy
//! one (5xx) is asked once more, any other failure moves on, and the answer names the model that
//! gave it.

use std::time::Duration;

use base64::Engine as _;
use rig::completion::Message;
use rig::message::{ImageMediaType, UserContent};

use crate::providers::router::Skip;
use crate::providers::{Role, free_only};
use crate::secret::SecretError;

pub use rig::AgentBuilder;
pub use rig::tool::DynamicTool;

mod client;
mod history;
mod roles;
#[cfg(test)]
mod tests;
mod turn;

pub use crate::providers::ModelSettings;
pub use client::Llm;
use client::describe;
pub use history::{History, RESERVE_TOKENS, tokens_of};
pub(crate) use history::{REPORT_MARK, with_fitting_tools};
pub use roles::summarise;
pub use turn::{
    AgentSource, CallCost, LoopTool, OnCall, OnDelta, ToolFuture, ToolReply, TurnSetup, chat,
    definition_chars, fixed_cost, fixed_tokens,
};

/// The longest side of a frame a vision model gets: enough to read a label across a room, and
/// a fraction of the tokens a full 1280 px frame costs.
pub const MODEL_EDGE_PX: u32 = 768;

/// An image attached to a prompt.
#[derive(Debug, Clone)]
pub struct ImageInput {
    /// Encoded image bytes.
    pub bytes: Vec<u8>,
    /// JPEG or PNG.
    pub format: ImageFormat,
}

impl ImageInput {
    /// `img` as a JPEG, its longest side cut to [`MODEL_EDGE_PX`].
    ///
    /// # Errors
    ///
    /// The encoder failed.
    pub fn jpeg(img: &image::RgbImage) -> Result<Self, String> {
        let small = nervros_ros::image::capped(img, MODEL_EDGE_PX);
        Ok(Self {
            bytes: crate::vision::jpeg(&small)?,
            format: ImageFormat::Jpeg,
        })
    }

    /// As rig sends it: its bytes in base64 and their type.
    fn encoded(&self) -> (String, ImageMediaType) {
        let media = match self.format {
            ImageFormat::Jpeg => ImageMediaType::JPEG,
            ImageFormat::Png => ImageMediaType::PNG,
        };
        let data = base64::engine::general_purpose::STANDARD.encode(&self.bytes);
        (data, media)
    }
}

/// An image and the words said just before it, such as "head camera, at the start": several in
/// one request let a model compare frames, as a start and an end, or follow a clip.
#[derive(Debug, Clone)]
pub struct Shot {
    /// Said before the image; empty for nothing.
    pub label: String,
    /// The image.
    pub image: ImageInput,
}

impl Shot {
    /// `image` with nothing said before it.
    #[must_use]
    pub fn bare(image: ImageInput) -> Self {
        Self {
            label: String::new(),
            image,
        }
    }
}

/// Encodings the providers all accept.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageFormat {
    /// `image/jpeg`.
    Jpeg,
    /// `image/png`.
    Png,
}

/// One prompt to run.
#[derive(Debug, Clone)]
pub struct Ask<'a> {
    /// Which role's chain to use.
    pub role: Role,
    /// The system prompt.
    pub preamble: &'a str,
    /// The user text.
    pub prompt: &'a str,
    /// Images, each after its label; none for a text prompt.
    pub images: Vec<Shot>,
    /// The JSON schema the reply must fill, where the provider can enforce one (rig sends it as
    /// Anthropic's `output_config` or OpenAI's `response_format`); the caller still validates.
    pub schema: Option<&'a schemars::Schema>,
}

/// A model's reply and which model gave it.
#[derive(Debug, Clone)]
pub struct Answer {
    /// The reply text.
    pub text: String,
    /// The model id from `models.toml`.
    pub model: String,
    /// Prompt tokens, as the provider reported them.
    pub input_tokens: u64,
    /// Reply tokens, as the provider reported them.
    pub output_tokens: u64,
    /// Of the prompt tokens, read from the provider's prompt cache.
    pub cached_tokens: u64,
    /// Of the prompt tokens, written to the provider's prompt cache.
    pub cache_write_tokens: u64,
}

/// Why no model answered.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum LlmError {
    /// Every candidate was skipped or failed.
    #[error("no model could answer: {}", describe(.skipped, .failed))]
    NoModel {
        /// Models passed over and why.
        skipped: Vec<(String, Skip)>,
        /// Models tried and their errors.
        failed: Vec<(String, String)>,
    },
    /// A provider key could not be loaded.
    #[error("provider `{provider}`: {source}")]
    Key {
        /// The provider id.
        provider: String,
        /// The load error.
        source: SecretError,
    },
    /// A client could not be built.
    #[error("provider `{provider}`: {message}")]
    Client {
        /// The provider id.
        provider: String,
        /// What went wrong.
        message: String,
    },
    /// A model broke the free-only rule at request time.
    #[error(transparent)]
    NotFree(#[from] free_only::FreeOnlyError),
    /// The model or provider failed during a turn.
    #[error("{model}: {message}")]
    Turn {
        /// The model id.
        model: String,
        /// What went wrong.
        message: String,
        /// What the failure says about the model, when it says anything.
        setback: Option<Setback>,
        /// The request did not fit the model's context window.
        overflowed: bool,
    },
}

impl LlmError {
    /// What a turn's failure says about the model that failed it.
    #[must_use]
    pub fn setback(&self) -> Option<Setback> {
        match self {
            Self::Turn { setback, .. } => *setback,
            _ => None,
        }
    }

    /// Whether a turn failed because its request did not fit the model's context window.
    #[must_use]
    pub fn overflowed(&self) -> bool {
        matches!(
            self,
            Self::Turn {
                overflowed: true,
                ..
            }
        )
    }
}

/// What a failed call says about the model that made it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Setback {
    /// The provider answered 429: set the model aside this long.
    Limited(Duration),
    /// The provider answered with a server error, as Gemini's 503 under load: it often answers a
    /// moment later.
    Busy,
    /// Nothing answered, as from a local server that is not running.
    Unreachable,
}

/// How long a model whose server does not answer is tried last: its turns go to the next model
/// without announcing the same failure each time.
const UNREACHABLE_PARK: Duration = Duration::from_mins(1);

/// How long before a busy model is asked once more.
pub const BUSY_RETRY: Duration = Duration::from_secs(2);

/// How long a turn waits before each new try of a busy model: a provider's spike of 503s often
/// lasts longer than one short wait.
pub const BUSY_BACKOFF: [Duration; 3] = [
    Duration::from_secs(2),
    Duration::from_secs(5),
    Duration::from_secs(10),
];

/// The longest a turn waits for a model's per-minute limit or 429 to lift, when every model is
/// held back: free tiers count requests a minute, and a burst of calls spends them all.
pub const MINUTE_WAIT: Duration = Duration::from_mins(1);

/// A user message with its images, the images first as most vision models prefer, or after the
/// text when `text_first`.
#[must_use]
pub fn user_message(text: &str, shots: &[Shot], text_first: bool) -> Message {
    let mut content = Vec::with_capacity(1 + 2 * shots.len());
    for shot in shots {
        if !shot.label.is_empty() {
            content.push(UserContent::text(&shot.label));
        }
        let (data, media) = shot.image.encoded();
        content.push(UserContent::image_base64(data, Some(media), None));
    }
    if text_first {
        content.insert(0, UserContent::text(text));
    } else {
        content.push(UserContent::text(text));
    }
    Message::User { content }
}
