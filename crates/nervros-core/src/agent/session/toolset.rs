//! A turn's tools, and which of them each model is given. A small model chooses better among few:
//! its entry in the models file names the ones it sees, and it looks up the rest by what they do
//! (`find_tool`) and calls them through one more (`use_tool`). What a model sees stays the same
//! from call to call, so its server's prompt cache holds.

use std::borrow::Cow;
use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::sync::Arc;

use async_trait::async_trait;
use serde_json::{Value, json};

use super::Shared;
use super::calls::Caller;
use super::turn::TurnFlags;
use crate::contain::contained;
use crate::guard::glob_match;
use crate::llm::{AgentSource, LoopTool, ModelSettings, ToolReply};
use crate::mission::check::content_words;
use crate::tools::{Registry, Risk, Status, Tool, ToolOutcome, ToolSpec};

/// The tool that looks up the ones a short list leaves out.
pub(crate) const FIND_TOOL: &str = "find_tool";
/// How many tools one search gives at most, and how long their definitions may be together: a
/// result past the session's limit reaches the model cut.
const MOST_FOUND: usize = 3;
const MOST_CHARS: usize = 5000;
/// What a word asked for is worth in a tool's name and in its arguments, against one in its
/// description.
const IN_NAME: f64 = 2.5;
const IN_ARGUMENTS: f64 = 0.5;
/// A tool that fits what the operator asks this well is named to the model with the request: one
/// rare word in its name, or two in its description.
const WORTH_NAMING: f64 = 4.5;
/// How long the definitions named so may be together: they stay in the conversation.
const NAMED_CHARS: usize = 2500;

/// A turn's tools, ready to be called in it.
pub(super) struct Toolset {
    shared: Arc<Shared>,
    turn: u64,
    flags: Arc<TurnFlags>,
    all: Vec<LoopTool>,
}

/// What one model is given.
pub(super) struct Given {
    /// The rules every model gets, then what this one is told besides.
    pub(super) preamble: String,
    /// The tools it sees.
    pub(super) tools: Vec<LoopTool>,
    /// Looks up the others.
    finder: Option<Arc<FindTool>>,
}

impl Given {
    /// `said`, what the model reads, with those of its other tools that fit what the operator
    /// `asked`: a small model seldom looks for what it does not see.
    pub(super) fn with_fitting_tools(&self, said: String, asked: Option<&str>) -> String {
        let search = self.finder.as_ref().zip(asked);
        match search.map(|(finder, asked)| finder.found(asked, WORTH_NAMING, NAMED_CHARS)) {
            Some(tools) if !tools.is_empty() => crate::llm::with_fitting_tools(&said, tools),
            _ => said,
        }
    }

    /// Whether it can look up tools it does not see, and call them.
    pub(super) fn looks_up(&self) -> bool {
        self.finder.is_some()
    }
}

impl Toolset {
    pub(super) fn new(
        registry: &Registry,
        shared: &Arc<Shared>,
        turn: u64,
        flags: &Arc<TurnFlags>,
    ) -> Self {
        let mut set = Self {
            shared: Arc::clone(shared),
            turn,
            flags: Arc::clone(flags),
            all: Vec::new(),
        };
        set.all = registry.iter().map(|t| set.offered(t)).collect();
        set
    }

    pub(super) fn is_empty(&self) -> bool {
        self.all.is_empty()
    }

    /// A tool as the model loop calls it: checked, logged and shown as every call is.
    fn offered(&self, tool: &Arc<dyn Tool>) -> LoopTool {
        let tool = Arc::clone(tool);
        let (shared, flags, turn) = (Arc::clone(&self.shared), Arc::clone(&self.flags), self.turn);
        let spec = tool.spec().into_owned();
        LoopTool {
            name: spec.name,
            description: spec.description,
            parameters: spec.parameters,
            invoke: Arc::new(move |args| {
                let (tool, shared, flags) =
                    (Arc::clone(&tool), Arc::clone(&shared), Arc::clone(&flags));
                Box::pin(async move {
                    let call = shared.invoke(&tool, turn, args, &flags, Caller::Model);
                    contained(call).await.unwrap_or_else(|why| crashed(&why))
                })
            }),
        }
    }

    /// What `model` is given of the turn's tools, and what it is told.
    pub(super) fn given(&self, source: &dyn AgentSource, model: &str) -> Given {
        let settings = source.settings(model);
        let (mut tools, hidden): (Vec<LoopTool>, Vec<LoopTool>) = self
            .all
            .iter()
            .cloned()
            .partition(|t| sees(&settings, &t.name));
        let mut finder = None;
        if settings.tool_search && !hidden.is_empty() {
            let search = Arc::new(FindTool::new(&hidden));
            finder = Some(Arc::clone(&search));
            let search: Arc<dyn Tool> = search;
            tools.push(self.offered(&search));
            tools.push(use_tool(hidden));
        }
        Given {
            preamble: told(&self.shared, &settings),
            tools,
            finder,
        }
    }
}

/// Tools every model has, whatever its list says: to stop the robot, and to ask instead of guessing.
const ALWAYS: [&str; 2] = ["stop", "ask"];

/// Whether a model with these settings sees the tool `name` itself.
pub(super) fn sees(settings: &ModelSettings, name: &str) -> bool {
    settings.tool_list.is_empty()
        || ALWAYS.contains(&name)
        || settings.tool_list.iter().any(|p| glob_match(p, name))
}

/// The rules every model gets, then what one with these settings is told besides.
pub(super) fn told(shared: &Shared, settings: &ModelSettings) -> String {
    let rules = &shared.config.preamble;
    if settings.advice.is_empty() {
        return rules.clone();
    }
    format!("{rules}\n\n{}", settings.advice)
}

/// What the model reads of a call that crashed.
fn crashed(why: &str) -> ToolReply {
    tracing::error!(why, "a tool crashed");
    json!({
        "status": Status::Failed.as_str(),
        "message": format!(
            "the tool crashed ({why}), so what it did is not known: check before trying it again"
        ),
    })
    .into()
}

/// Calls one of the tools a short list leaves out; the call is that tool's own, so the log and the
/// window name it.
fn use_tool(hidden: Vec<LoopTool>) -> LoopTool {
    let names: Vec<&str> = hidden.iter().map(|t| t.name.as_str()).collect();
    let parameters = json!({"type": "object", "properties": {
        "tool": {"type": "string", "enum": names},
        "args": {"type": "object", "description": "Its arguments, as `find_tool` gives them."}
    }, "required": ["tool", "args"], "additionalProperties": false});
    LoopTool {
        name: "use_tool".to_owned(),
        description: "Calls one of your other tools with its own arguments. Look it up with \
                      `find_tool` first, unless you have in this conversation."
            .to_owned(),
        parameters,
        invoke: Arc::new(move |args| {
            let name = args["tool"].as_str().unwrap_or_default();
            if let Some(tool) = hidden.iter().find(|t| t.name == name) {
                return (tool.invoke)(args["args"].clone());
            }
            let why = format!("there is no tool `{name}` here: `find_tool` looks them up");
            let reply = json!({"status": Status::Failed.as_str(), "message": why});
            Box::pin(async move { ToolReply::from(reply) })
        }),
    }
}

/// One of the tools a short list leaves out, with the words it is found by.
struct Entry {
    name: String,
    description: String,
    parameters: Value,
    in_name: BTreeSet<String>,
    in_description: BTreeSet<String>,
    in_arguments: BTreeSet<String>,
}

impl Entry {
    fn new(tool: &LoopTool) -> Self {
        let mut arguments = String::new();
        let properties = tool.parameters["properties"].as_object();
        for (name, argument) in properties.into_iter().flatten() {
            let about = argument["description"].as_str().unwrap_or_default();
            let _ = write!(arguments, "{name} {about} {} ", argument["enum"]);
        }
        Self {
            name: tool.name.clone(),
            description: tool.description.clone(),
            parameters: tool.parameters.clone(),
            in_name: content_words(&tool.name).into_iter().collect(),
            in_description: content_words(&tool.description).into_iter().collect(),
            in_arguments: content_words(&arguments).into_iter().collect(),
        }
    }

    /// What a word asked for is worth where this tool has it; 0 where it does not.
    fn weight(&self, word: &str) -> f64 {
        if self.in_name.contains(word) {
            IN_NAME
        } else if self.in_description.contains(word) {
            1.0
        } else if self.in_arguments.contains(word) {
            IN_ARGUMENTS
        } else {
            0.0
        }
    }

    fn definition(&self) -> Value {
        json!({"tool": self.name, "does": self.description, "args": self.parameters})
    }
}

/// Looks up the tools a short list leaves out, by what they do.
struct FindTool {
    spec: ToolSpec,
    entries: Vec<Entry>,
}

impl FindTool {
    fn new(hidden: &[LoopTool]) -> Self {
        let names: Vec<&str> = hidden.iter().map(|t| t.name.as_str()).collect();
        let description = format!(
            "Looks up your other tools by what you want to do, and says what each does and takes; \
             you call them through `use_tool`. Try it before you say that you cannot do something. \
             The others: {}.",
            names.join(", ")
        );
        let parameters = json!({"type": "object", "properties": {
            "need": {
                "type": "string",
                "description": "What you want to do, in a few words, or a tool's name."
            }
        }, "required": ["need"], "additionalProperties": false});
        Self {
            spec: ToolSpec::new(FIND_TOOL, &description, parameters, Risk::Observe),
            entries: hidden.iter().map(Entry::new).collect(),
        }
    }

    /// The tools that fit `need` best, whole, up to `most_chars` of them: the one it names, if it
    /// names one, else those that score past `least`. A word that few tools have scores more.
    fn found(&self, need: &str, least: f64, most_chars: usize) -> Vec<Value> {
        if let Some(named) = self.entries.iter().find(|e| e.name == need.trim()) {
            return vec![named.definition()];
        }
        let count = |n: usize| f64::from(u32::try_from(n).unwrap_or(u32::MAX));
        let mut scores = vec![0.0; self.entries.len()];
        for word in content_words(need).into_iter().collect::<BTreeSet<_>>() {
            let weights: Vec<f64> = self.entries.iter().map(|e| e.weight(&word)).collect();
            let having = weights.iter().filter(|w| **w > 0.0).count();
            if having > 0 {
                let rare = (count(self.entries.len()) / count(having)).ln_1p();
                for (score, weight) in scores.iter_mut().zip(weights) {
                    *score += rare * weight;
                }
            }
        }
        let mut fitting: Vec<(f64, &Entry)> = scores.into_iter().zip(&self.entries).collect();
        fitting.retain(|(score, _)| *score > least);
        fitting.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut chars = 0;
        fitting
            .into_iter()
            .take(MOST_FOUND)
            .map(|(_, entry)| entry.definition())
            .take_while(|definition| {
                let first = chars == 0;
                chars += definition.to_string().len();
                first || chars <= most_chars
            })
            .collect()
    }
}

#[async_trait]
impl Tool for FindTool {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        let need = args["need"].as_str().unwrap_or_default();
        let tools = self.found(need, 0.0, MOST_CHARS);
        if tools.is_empty() {
            return ToolOutcome::failed(format!("no other tool fits \"{need}\": say it otherwise"));
        }
        ToolOutcome::ok(json!({"tools": tools}))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tool(name: &str, description: &str) -> LoopTool {
        let called = name.to_owned();
        LoopTool {
            name: name.to_owned(),
            description: description.to_owned(),
            parameters: json!({"type": "object"}),
            invoke: Arc::new(move |args| {
                let reply = json!({"called": called, "with": args});
                Box::pin(async move { ToolReply::from(reply) })
            }),
        }
    }

    fn hidden() -> Vec<LoopTool> {
        vec![
            tool(
                "nav_status",
                "Whether navigation is up and how sure localization is.",
            ),
            tool(
                "nav_check",
                "Whether the robot can get to a place, and how far it is.",
            ),
            tool("arm_check", "Whether a hand reaches an object."),
            tool("bag", "Records topics to a file."),
        ]
    }

    /// The names of the tools a search for `need` gives.
    fn found(finder: &FindTool, need: &str) -> Vec<String> {
        let found = finder.found(need, 0.0, MOST_CHARS);
        let name = |t: &Value| t["tool"].as_str().unwrap().to_owned();
        found.iter().map(name).collect()
    }

    #[test]
    fn a_tool_is_found_by_its_words_or_its_name() {
        let finder = FindTool::new(&hidden());
        assert_eq!(
            found(&finder, "how sure is the localization")[0],
            "nav_status"
        );
        assert_eq!(found(&finder, "how far is the kitchen")[0], "nav_check");
        assert_eq!(found(&finder, "record two topics")[0], "bag");
        assert_eq!(
            found(&finder, "arm_check"),
            ["arm_check"],
            "its name gives it alone"
        );
        assert!(found(&finder, "bake a cake").is_empty());
        let others = "nav_status, nav_check, arm_check, bag.";
        assert!(finder.spec.description.contains(others));
    }

    #[test]
    fn a_search_gives_whole_tools_up_to_a_size() {
        let long = "topic ".repeat(MOST_CHARS / 8);
        let tools: Vec<LoopTool> = ["a1", "b1", "c1"].map(|n| tool(n, &long)).into();
        let found = FindTool::new(&tools).found("topics", 0.0, MOST_CHARS);
        assert_eq!(found.len(), 1, "the second would not fit");
        assert_eq!(found[0]["does"], long);
    }

    #[test]
    fn a_request_comes_with_the_tools_that_fit_it_well() {
        let given = |finder| Given {
            preamble: String::new(),
            tools: Vec::new(),
            finder,
        };
        let short = given(Some(Arc::new(FindTool::new(&hidden()))));
        let read = |asked: &str| short.with_fitting_tools(asked.to_owned(), Some(asked));
        let said = read("Record a file of two topics");
        assert!(
            said.starts_with("Record a file of two topics\n\n<fitting-tools>"),
            "{said}"
        );
        assert!(
            said.contains(r#""tool":"bag""#) && !said.contains("nav_"),
            "{said}"
        );
        assert_eq!(read("Dance for me"), "Dance for me", "none fits it");
        let report = short.with_fitting_tools("the file is full".to_owned(), None);
        assert_eq!(report, "the file is full");
        let whole = given(None).with_fitting_tools("a file".to_owned(), Some("a file"));
        assert_eq!(
            whole, "a file",
            "a model that sees every tool needs no search"
        );
    }

    #[tokio::test]
    async fn a_found_tool_is_called_with_its_own_arguments() {
        let call = use_tool(hidden()).invoke;
        let reply = call(json!({"tool": "bag", "args": {"topics": ["/odom"]}})).await;
        let expected = json!({"called": "bag", "with": {"topics": ["/odom"]}});
        assert_eq!(reply.data, expected);
        let wrong = call(json!({"tool": "look", "args": {}})).await;
        assert_eq!(
            wrong.data["status"], "failed",
            "the listed ones are called directly"
        );
    }

    #[test]
    fn a_model_sees_its_own_list() {
        let settings = |list: &[&str]| ModelSettings {
            tool_list: list.iter().map(|t| (*t).to_owned()).collect(),
            ..ModelSettings::default()
        };
        assert!(sees(&settings(&[]), "bag"), "no list, no limit");
        assert!(sees(&settings(&["look", "nav_*"]), "nav_check"));
        assert!(!sees(&settings(&["look", "nav_*"]), "bag"));
        assert!(sees(&settings(&["look"]), "stop") && sees(&settings(&["look"]), "ask"));
    }
}
