//! Model providers and models, declared in `models.toml`.
//!
//! A provider is an endpoint with an auth method; a model is one model on a provider with its
//! capabilities, limits and privacy terms; roles are ordered chains of models. Nothing outside this
//! file names a model, so switching provider is a config edit.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::Path;

use serde::Deserialize;

use crate::secret::KeySource;
use budget::{BudgetConfig, Price};

pub mod budget;
pub mod free_only;
pub mod ledger;
pub mod openrouter;
pub mod router;

/// The whole `models.toml`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModelsConfig {
    /// Endpoints.
    #[serde(rename = "provider", default)]
    pub providers: Vec<ProviderConfig>,
    /// Models on those endpoints.
    #[serde(rename = "model", default)]
    pub models: Vec<ModelConfig>,
    /// Shared request budgets, such as OpenRouter's account-wide free pool.
    #[serde(default)]
    pub pools: BTreeMap<String, PoolConfig>,
    /// Ordered model chains per role.
    pub roles: RolesConfig,
}

/// How a provider is spoken to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum ProviderKind {
    /// OpenAI Chat Completions: llama.cpp, OpenRouter, Groq and similar.
    OpenaiCompat,
    /// Google's Gemini Interactions API, which sends the key only in the `x-goog-api-key` header.
    GeminiInteractions,
    /// Anthropic's Messages API, which sends the key in `x-api-key`. Paid, so it needs a budget.
    Anthropic,
}

/// One endpoint.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProviderConfig {
    /// Referenced by models.
    pub id: String,
    /// Wire protocol.
    pub kind: ProviderKind,
    /// Base URL: required for `openai_compat`; for the others, a gateway or proxy in place of the
    /// provider's own.
    pub base_url: Option<String>,
    /// API key source; absent for keyless local servers.
    pub key: Option<KeySource>,
    /// Whether only free models may run here (see [`free_only`]). OpenRouter is always held to
    /// it, so `false` is refused there; elsewhere nothing can check it, so `true` is refused.
    #[serde(default)]
    pub free_only: Option<bool>,
    /// Extra HTTP headers sent with every request.
    #[serde(default)]
    pub headers: BTreeMap<String, String>,
    /// Seconds a call may take: the whole reply, or each silence in a streamed one.
    #[serde(default = "default_timeout_s")]
    pub timeout_s: u64,
    /// The most a paid key may spend in all, across runs and processes; its models need a price.
    pub budget: Option<BudgetConfig>,
}

fn default_timeout_s() -> u64 {
    60
}

impl ProviderConfig {
    /// Whether it is OpenRouter, whose model ids say whether a model is free.
    #[must_use]
    pub fn is_openrouter(&self) -> bool {
        // Any spelling of its host: the free-only rule must not hang on letter case.
        self.base_url
            .as_deref()
            .is_some_and(|url| url.to_ascii_lowercase().contains("openrouter.ai"))
    }
}

/// Request limits of one model. A missing field means unlimited.
#[derive(Debug, Clone, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limits {
    /// Requests per minute.
    pub rpm: Option<u32>,
    /// Requests per day for this model alone.
    pub rpd: Option<u32>,
    /// A shared pool from `[pools]` this model also draws on.
    pub pool: Option<String>,
}

/// Data terms of one model.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Privacy {
    /// Runs on this machine.
    #[serde(default)]
    pub local: bool,
    /// The provider may train on or have people read prompts.
    #[serde(default)]
    pub trains: bool,
}

/// One model on one provider.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
#[expect(
    clippy::struct_excessive_bools,
    reason = "each is a key of the models file, true or false by itself"
)]
pub struct ModelConfig {
    /// Referenced by roles.
    pub id: String,
    /// The provider's `id`.
    pub provider: String,
    /// The provider's model name.
    pub model: String,
    /// Accepts images.
    #[serde(default)]
    pub vision: bool,
    /// Calls tools.
    #[serde(default)]
    pub tools: bool,
    /// Request limits.
    #[serde(default)]
    pub limits: Limits,
    /// Data terms.
    #[serde(default)]
    pub privacy: Privacy,
    /// Request fields passed to the provider as they are, such as Gemini's
    /// `{ generation_config = { thinking_level = "low" } }`.
    pub params: Option<serde_json::Value>,
    /// Its context window in tokens; the conversation is compacted to stay inside it. Unset,
    /// nothing is cut.
    pub context: Option<usize>,
    /// Its replies stream to the window word by word.
    #[serde(default)]
    pub stream: bool,
    /// What its tokens cost, for a provider with a budget.
    pub price: Option<Price>,
    /// The longest reply it may give, in tokens, where the API needs a figure (Anthropic's does).
    pub max_tokens: Option<u64>,
    /// The request field `max_tokens` goes out in, where the API names it otherwise: OpenAI's
    /// reasoning models take only `max_completion_tokens`.
    pub max_tokens_field: Option<String>,
    /// The agent's tools it is given, by name or pattern (`nav_*`), for a model that chooses badly
    /// among many; all of them when empty.
    #[serde(default)]
    pub tool_list: Vec<String>,
    /// It can look up the tools `tool_list` leaves out, and call them.
    #[serde(default = "yes")]
    pub tool_search: bool,
    /// What it is told beyond the rules every model gets: what it, or this robot with it, gets
    /// wrong.
    #[serde(default)]
    pub advice: String,
    /// Requests and the calls they should lead to, told after `advice`.
    #[serde(default)]
    pub examples: Vec<Example>,
}

fn yes() -> bool {
    true
}

/// A request and what the model should do with it.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Example {
    /// What the operator says.
    pub ask: String,
    /// The call, or calls, as the model writes them: `recall {"query": "keys"}`.
    pub call: String,
}

/// How the agent works with one model: its tools, and what it is told beyond the shared rules.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ModelSettings {
    /// As [`ModelConfig::tool_list`].
    pub tool_list: Vec<String>,
    /// As [`ModelConfig::tool_search`].
    pub tool_search: bool,
    /// The advice and the examples, as the model reads them; empty for none.
    pub advice: String,
}

impl From<&ModelConfig> for ModelSettings {
    fn from(model: &ModelConfig) -> Self {
        let mut advice = model.advice.trim().to_owned();
        if !model.examples.is_empty() {
            if !advice.is_empty() {
                advice.push_str("\n\n");
            }
            advice.push_str("What the operator says, and what you call:");
            for example in &model.examples {
                let _ = write!(advice, "\n- \"{}\": {}", example.ask, example.call);
            }
        }
        Self {
            tool_list: model.tool_list.clone(),
            tool_search: model.tool_search,
            advice,
        }
    }
}

/// A shared daily budget.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PoolConfig {
    /// Requests per day across every model in the pool.
    pub rpd: u32,
}

/// What a model call is for. Each role has its own ordered chain.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Role {
    /// Conversation and tool calls.
    Routine,
    /// Advice when the routine model's plans keep failing their checks; only the models listed.
    Plan,
    /// Spatial checks and pointing.
    VisionCheck,
    /// Captions and summaries.
    Summarise,
    /// Outlining what a prompt names in a camera frame, for `segment`.
    Segment,
    /// A second opinion on a plan before the operator approves it; off while its chain is empty.
    PlanCheck,
    /// Whether frames from before and after a mission show its goals met.
    Witness,
    /// Which of a run of timestamped frames shows a moment the operator asks about.
    Moment,
    /// Whether a camera frame shows what a watch waits for, asked every few seconds.
    Watch,
    /// A plan the checks flagged, against what the cameras show; off while its chain is empty.
    /// Apart from `plan_check`, which never sees a frame, so text in the scene cannot reach it.
    SceneCheck,
    /// Checking stored images of an object against a checklist, for the review; only the models
    /// listed, off while its chain is empty.
    Review,
    /// A second, independent check of what `review` found sound before a verdict can pass; only
    /// the models listed, none of them also in `review`.
    ReviewConfirm,
}

impl Role {
    /// Every role.
    pub const ALL: [Self; 12] = [
        Self::Routine,
        Self::Plan,
        Self::VisionCheck,
        Self::Summarise,
        Self::Segment,
        Self::PlanCheck,
        Self::Witness,
        Self::Moment,
        Self::Watch,
        Self::SceneCheck,
        Self::Review,
        Self::ReviewConfirm,
    ];

    /// Its key in `models.toml`'s `[roles]`, such as `vision_check`.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Routine => "routine",
            Self::Plan => "plan",
            Self::VisionCheck => "vision_check",
            Self::Summarise => "summarise",
            Self::Segment => "segment",
            Self::PlanCheck => "plan_check",
            Self::Witness => "witness",
            Self::Moment => "moment",
            Self::Watch => "watch",
            Self::SceneCheck => "scene_check",
            Self::Review => "review",
            Self::ReviewConfirm => "review_confirm",
        }
    }
}

impl std::str::FromStr for Role {
    type Err = String;

    fn from_str(name: &str) -> Result<Self, String> {
        Self::ALL
            .into_iter()
            .find(|r| r.name() == name)
            .ok_or_else(|| format!("no role `{name}`"))
    }
}

/// Ordered model ids per role; the first usable one is tried first.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RolesConfig {
    /// See [`Role::Routine`].
    #[serde(default)]
    pub routine: Vec<String>,
    /// See [`Role::Plan`].
    #[serde(default)]
    pub plan: Vec<String>,
    /// See [`Role::VisionCheck`].
    #[serde(default)]
    pub vision_check: Vec<String>,
    /// See [`Role::Summarise`].
    #[serde(default)]
    pub summarise: Vec<String>,
    /// See [`Role::Segment`].
    #[serde(default)]
    pub segment: Vec<String>,
    /// See [`Role::PlanCheck`].
    #[serde(default)]
    pub plan_check: Vec<String>,
    /// See [`Role::Witness`]; empty, the `vision_check` chain.
    #[serde(default)]
    pub witness: Vec<String>,
    /// See [`Role::Moment`]; empty, the `vision_check` chain.
    #[serde(default)]
    pub moment: Vec<String>,
    /// See [`Role::Watch`]; empty, the `vision_check` chain.
    #[serde(default)]
    pub watch: Vec<String>,
    /// See [`Role::SceneCheck`].
    #[serde(default)]
    pub scene_check: Vec<String>,
    /// See [`Role::Review`].
    #[serde(default)]
    pub review: Vec<String>,
    /// See [`Role::ReviewConfirm`].
    #[serde(default)]
    pub review_confirm: Vec<String>,
    /// Only the routine models listed answer, with no local model after them: set for an eval's
    /// arm, whose answers must be that model's.
    #[serde(skip)]
    pub routine_only: bool,
}

impl RolesConfig {
    /// The chain for a role. The vision roles a profile leaves out look through `vision_check`,
    /// so a profile names them only to spend a scarcer model on them alone.
    #[must_use]
    pub fn chain(&self, role: Role) -> &[String] {
        match role {
            Role::Routine => &self.routine,
            Role::Plan => &self.plan,
            Role::VisionCheck => &self.vision_check,
            Role::Summarise => &self.summarise,
            Role::Segment => &self.segment,
            Role::PlanCheck => &self.plan_check,
            Role::Witness => or(&self.witness, &self.vision_check),
            Role::Moment => or(&self.moment, &self.vision_check),
            Role::Watch => or(&self.watch, &self.vision_check),
            Role::SceneCheck => &self.scene_check,
            Role::Review => &self.review,
            Role::ReviewConfirm => &self.review_confirm,
        }
    }
}

/// `own`, or `fallback` when `own` is empty.
fn or<'a>(own: &'a [String], fallback: &'a [String]) -> &'a [String] {
    if own.is_empty() { fallback } else { own }
}

/// A `models.toml` that cannot be used.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ConfigError {
    /// The file could not be read.
    #[error("cannot read {path}: {source}")]
    Read {
        /// The file.
        path: String,
        /// The underlying error.
        source: std::io::Error,
    },
    /// The TOML does not match the schema.
    #[error("invalid models config: {0}")]
    Parse(#[from] toml::de::Error),
    /// Two providers or two models share an id.
    #[error("duplicate {kind} id `{id}`")]
    Duplicate {
        /// `provider` or `model`.
        kind: &'static str,
        /// The repeated id.
        id: String,
    },
    /// A reference names nothing.
    #[error("{from} refers to unknown {kind} `{id}`")]
    Unknown {
        /// Where the reference is.
        from: String,
        /// `provider`, `model` or `pool`.
        kind: &'static str,
        /// The missing id.
        id: String,
    },
    /// An `openai_compat` provider has no base URL.
    #[error("provider `{0}` needs a base_url")]
    NoBaseUrl(String),
    /// A model breaks its provider's free-only rule.
    #[error(transparent)]
    NotFree(#[from] free_only::FreeOnlyError),
    /// A paid provider without a budget.
    #[error("provider `{0}` is paid: give it a budget, the most its key may spend")]
    Unbudgeted(String),
    /// A budget that is not a positive amount.
    #[error("provider `{0}`: the budget must be a positive number of dollars")]
    BadBudget(String),
    /// A model on a budgeted provider without a valid price.
    #[error("model `{0}` runs against a budget: give it a price, finite and not negative")]
    Unpriced(String),
    /// An Anthropic model without `max_tokens`.
    #[error("model `{0}` needs max_tokens: the Messages API takes no reply without a cap")]
    NoMaxTokens(String),
    /// A model in both review chains, so the confirming answer could come from the reviewer.
    #[error("`{0}` is in both review and review_confirm: the confirming model must be another")]
    SharedReviewModel(String),
}

impl ModelsConfig {
    /// Parses and validates a `models.toml` file.
    ///
    /// # Errors
    ///
    /// [`ConfigError`] for unreadable files, schema errors and every check in [`Self::validate`].
    pub fn load(path: &Path) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path).map_err(|source| ConfigError::Read {
            path: path.display().to_string(),
            source,
        })?;
        Self::parse(&text)
    }

    /// Parses and validates TOML text.
    ///
    /// # Errors
    ///
    /// As [`Self::load`].
    pub fn parse(text: &str) -> Result<Self, ConfigError> {
        let config: Self = toml::from_str(text)?;
        config.validate()?;
        Ok(config)
    }

    /// Checks ids, references, base URLs and the free-only rule.
    ///
    /// # Errors
    ///
    /// The first problem found, as a [`ConfigError`].
    pub fn validate(&self) -> Result<(), ConfigError> {
        let mut providers = BTreeSet::new();
        for p in &self.providers {
            if !providers.insert(p.id.as_str()) {
                return Err(ConfigError::Duplicate {
                    kind: "provider",
                    id: p.id.clone(),
                });
            }
            if p.kind == ProviderKind::OpenaiCompat && p.base_url.is_none() {
                return Err(ConfigError::NoBaseUrl(p.id.clone()));
            }
            match &p.budget {
                None if p.kind == ProviderKind::Anthropic => {
                    return Err(ConfigError::Unbudgeted(p.id.clone()));
                }
                Some(b) if !(b.usd.is_finite() && b.usd > 0.0) => {
                    return Err(ConfigError::BadBudget(p.id.clone()));
                }
                _ => {}
            }
        }
        let mut models = BTreeSet::new();
        for m in &self.models {
            if !models.insert(m.id.as_str()) {
                return Err(ConfigError::Duplicate {
                    kind: "model",
                    id: m.id.clone(),
                });
            }
            if !providers.contains(m.provider.as_str()) {
                return Err(ConfigError::Unknown {
                    from: format!("model `{}`", m.id),
                    kind: "provider",
                    id: m.provider.clone(),
                });
            }
            let provider = self.providers.iter().find(|p| p.id == m.provider);
            if provider.is_some_and(|p| p.budget.is_some())
                && !m.price.as_ref().is_some_and(Price::is_valid)
            {
                return Err(ConfigError::Unpriced(m.id.clone()));
            }
            if provider.is_some_and(|p| p.kind == ProviderKind::Anthropic) && m.max_tokens.is_none()
            {
                return Err(ConfigError::NoMaxTokens(m.id.clone()));
            }
            if let Some(pool) = &m.limits.pool
                && !self.pools.contains_key(pool)
            {
                return Err(ConfigError::Unknown {
                    from: format!("model `{}`", m.id),
                    kind: "pool",
                    id: pool.clone(),
                });
            }
        }
        for role in Role::ALL {
            for id in self.roles.chain(role) {
                if !models.contains(id.as_str()) {
                    return Err(ConfigError::Unknown {
                        from: format!("role {role:?}"),
                        kind: "model",
                        id: id.clone(),
                    });
                }
            }
        }
        self.check_review_chains()?;
        free_only::check_ids(self)?;
        Ok(())
    }

    /// Two ids for one underlying model count as one: the confirming answer must come from
    /// another model than every screening one.
    fn check_review_chains(&self) -> Result<(), ConfigError> {
        let screening: BTreeSet<&str> = self
            .roles
            .review
            .iter()
            .map(|id| self.underlying(id))
            .collect();
        match self
            .roles
            .review_confirm
            .iter()
            .find(|id| screening.contains(self.underlying(id)))
        {
            Some(id) => Err(ConfigError::SharedReviewModel(id.clone())),
            None => Ok(()),
        }
    }

    /// The provider's name for the model behind `id`, or `id` when no model has it.
    fn underlying<'a>(&'a self, id: &'a str) -> &'a str {
        self.model(id).map_or(id, |m| m.model.as_str())
    }

    /// The provider a model runs on.
    #[must_use]
    pub fn provider_of(&self, model: &ModelConfig) -> Option<&ProviderConfig> {
        self.providers.iter().find(|p| p.id == model.provider)
    }

    /// A model by id.
    #[must_use]
    pub fn model(&self, id: &str) -> Option<&ModelConfig> {
        self.models.iter().find(|m| m.id == id)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// The example profile's models file, shared by the provider tests.
    pub(crate) const EXAMPLE: &str = include_str!("../../../../profiles/example/models.toml");

    #[test]
    fn the_example_file_is_valid() {
        let config = ModelsConfig::parse(EXAMPLE).unwrap();
        assert!(!config.roles.routine.is_empty());
        let local = config.model("qwen3.5-9b-local").unwrap();
        assert!(local.privacy.local && local.vision && local.tools);
    }

    const CLAUDE: &str = r#"
        [[provider]]
        id = "anthropic"
        kind = "anthropic"
        key = { env = "NONE" }
        budget = { usd = 95.0, spent_file = "/tmp/spend.json" }

        [[model]]
        id = "haiku"
        provider = "anthropic"
        model = "claude-haiku-5-5"
        tools = true
        max_tokens = 16000
        price = { input = 0.10, output = 0.50, cache_read = 0.01, cache_write = 0.125 }

        [roles]
        routine = ["haiku"]
    "#;

    #[test]
    fn a_paid_provider_needs_a_budget_and_its_models_a_price_and_a_reply_cap() {
        let config = ModelsConfig::parse(CLAUDE).unwrap();
        let haiku = config.model("haiku").unwrap();
        assert_eq!(haiku.max_tokens, Some(16_000));
        assert!(config.provider_of(haiku).unwrap().budget.is_some());

        let unbudgeted = CLAUDE.replace(
            "budget = { usd = 95.0, spent_file = \"/tmp/spend.json\" }",
            "",
        );
        assert!(matches!(
            ModelsConfig::parse(&unbudgeted),
            Err(ConfigError::Unbudgeted(_))
        ));
        let nothing = CLAUDE.replace("usd = 95.0", "usd = 0.0");
        assert!(matches!(
            ModelsConfig::parse(&nothing),
            Err(ConfigError::BadBudget(_))
        ));
        let unpriced = CLAUDE.replace(
            "price = { input = 0.10, output = 0.50, cache_read = 0.01, cache_write = 0.125 }",
            "",
        );
        assert!(matches!(
            ModelsConfig::parse(&unpriced),
            Err(ConfigError::Unpriced(_))
        ));
        let uncapped = CLAUDE.replace("max_tokens = 16000", "");
        assert!(matches!(
            ModelsConfig::parse(&uncapped),
            Err(ConfigError::NoMaxTokens(_))
        ));
    }

    #[test]
    fn a_vision_role_left_out_looks_through_vision_check() {
        let mut roles = RolesConfig {
            vision_check: vec!["v".to_owned()],
            ..RolesConfig::default()
        };
        assert_eq!(roles.chain(Role::Witness), ["v"]);
        roles.witness = vec!["w".to_owned()];
        assert_eq!(roles.chain(Role::Witness), ["w"]);
        assert!(roles.chain(Role::PlanCheck).is_empty());
        assert!(roles.chain(Role::Review).is_empty());
    }

    #[test]
    fn the_review_roles_parse_and_must_not_share_a_model() {
        let file = |confirm: &str| {
            format!(
                r#"
                [[provider]]
                id = "a"
                kind = "openai_compat"
                base_url = "http://x"
                [[model]]
                id = "lite"
                provider = "a"
                model = "flash-lite"
                [[model]]
                id = "lite-again"
                provider = "a"
                model = "flash-lite"
                [[model]]
                id = "strong"
                provider = "a"
                model = "flash"
                [roles]
                review = ["lite"]
                review_confirm = ["{confirm}"]
            "#
            )
        };
        let config = ModelsConfig::parse(&file("strong")).unwrap();
        assert_eq!(config.roles.chain(Role::ReviewConfirm), ["strong"]);
        assert_eq!("review_confirm".parse::<Role>(), Ok(Role::ReviewConfirm));
        for shared in ["lite", "lite-again"] {
            assert!(matches!(
                ModelsConfig::parse(&file(shared)),
                Err(ConfigError::SharedReviewModel(id)) if id == shared
            ));
        }
    }

    #[test]
    fn rejects_unknown_references_and_duplicates() {
        let dup = r#"
            [[provider]]
            id = "a"
            kind = "openai_compat"
            base_url = "http://x"
            [[provider]]
            id = "a"
            kind = "openai_compat"
            base_url = "http://y"
            [roles]
        "#;
        assert!(matches!(
            ModelsConfig::parse(dup),
            Err(ConfigError::Duplicate { .. })
        ));
        let unknown = r#"
            [[provider]]
            id = "a"
            kind = "openai_compat"
            base_url = "http://x"
            [[model]]
            id = "m"
            provider = "b"
            model = "x"
            [roles]
        "#;
        assert!(matches!(
            ModelsConfig::parse(unknown),
            Err(ConfigError::Unknown { .. })
        ));
        let role = r#"
            [roles]
            routine = ["ghost"]
        "#;
        assert!(matches!(
            ModelsConfig::parse(role),
            Err(ConfigError::Unknown { .. })
        ));
    }

    #[test]
    fn openai_compat_needs_a_base_url() {
        let text = r#"
            [[provider]]
            id = "a"
            kind = "openai_compat"
            [roles]
        "#;
        assert!(matches!(
            ModelsConfig::parse(text),
            Err(ConfigError::NoBaseUrl(_))
        ));
    }
}
