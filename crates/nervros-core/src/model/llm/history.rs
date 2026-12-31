//! The conversation: its messages, their size in tokens, and how it is cut, condensed and kept.

use std::borrow::Borrow;

use rig::completion::Message;
use rig::message::{AssistantContent, ToolResultContent, UserContent};

/// The conversation so far, tool calls and results included, in rig's message form.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct History(pub(super) Vec<Message>);

/// A standing note as the model reads it, about something it is told of as it changes.
pub(crate) fn note(note: &dyn crate::memory::Notes) -> String {
    let tag = if note.is_operators_wish() {
        OPERATOR_WISHES
    } else {
        ROBOT_NOTES
    };
    let text = note.text();
    let text = if text.is_empty() { NO_NOTE } else { &text };
    format!(
        "<{tag} about=\"{}\">{}</{tag}>",
        note.about(),
        crate::tools::fence_text(text, tag)
    )
}

/// What a note says once nothing is left to say of what it is about.
const NO_NOTE: &str = "Nothing now.";
const ROBOT_NOTES: &str = "robot-notes";
const OPERATOR_WISHES: &str = "operator-wishes";
const FITTING_TOOLS: &str = "fitting-tools";
const NOTES: &[&str] = &[ROBOT_NOTES, OPERATOR_WISHES];
/// All a message tells beside the words said.
const TOLD: &[&str] = &[ROBOT_NOTES, OPERATOR_WISHES, FITTING_TOOLS];

/// `said` with the definitions of the `tools` that fit it, of those the model calls through
/// `use_tool`.
pub(crate) fn with_fitting_tools(said: &str, tools: Vec<serde_json::Value>) -> String {
    let tools = serde_json::Value::Array(tools).to_string();
    format!(
        "{said}\n\n<{FITTING_TOOLS}>Of your other tools these may fit; call them through \
         `use_tool`: {}</{FITTING_TOOLS}>",
        crate::tools::fence_text(&tools, FITTING_TOOLS)
    )
}

/// The parts of a message's text fenced with one of `tags`, each with its fence, in order.
fn fenced<'t>(text: &'t str, tags: &'static [&'static str]) -> impl Iterator<Item = &'t str> {
    let mut rest = text;
    std::iter::from_fn(move || {
        let (at, tag) = tags
            .iter()
            .filter_map(|tag| Some((rest.find(&format!("<{tag}"))?, tag)))
            .min()?;
        let close = format!("</{tag}>");
        let end = at + rest[at..].find(&close)? + close.len();
        let part = &rest[at..end];
        rest = &rest[end..];
        Some(part)
    })
}

/// A message's text without what is fenced with one of `tags`.
fn without(text: &str, tags: &'static [&'static str]) -> String {
    fenced(text, tags)
        .fold(text.to_owned(), |text, part| text.replacen(part, "", 1))
        .trim()
        .to_owned()
}

impl History {
    /// `text`, to be said next, with each of `notes` that the conversation has not told as it is
    /// now. What was said before stays as it was: a model's reasoning and its provider's cache hold
    /// only while it does.
    #[must_use]
    pub(crate) fn with_notes(
        &self,
        text: &str,
        notes: &[std::sync::Arc<dyn crate::memory::Notes>],
    ) -> String {
        let mut out = text.to_owned();
        for n in notes {
            let now = note(n.as_ref());
            let told = self.told(n.about());
            if told != Some(now.as_str()) && (told.is_some() || !n.text().is_empty()) {
                out.push_str("\n\n");
                out.push_str(&now);
            }
        }
        out
    }

    /// The newest note about `about` in the conversation.
    fn told(&self, about: &str) -> Option<&str> {
        let marked = format!(" about=\"{about}\">");
        self.0.iter().rev().find_map(|m| {
            let Message::User { content } = m else {
                return None;
            };
            content.iter().rev().find_map(|c| match c {
                UserContent::Text(t) => fenced(&t.text, NOTES)
                    .filter(|note| note.contains(&marked))
                    .last(),
                _ => None,
            })
        })
    }

    /// Drops the oldest messages beyond `max`, starting at a user message so no tool result is
    /// left without its call.
    pub fn trim(&mut self, max: usize) {
        if self.0.len() <= max {
            return;
        }
        // A summary of what came before stays: it is all that is left of it.
        let keep = summary_len(&self.0);
        let mut start = (self.0.len() - max).max(keep);
        while start < self.0.len() && !is_user_text(&self.0[start]) {
            start += 1;
        }
        self.0.drain(keep..start);
    }
}

impl History {
    /// How many messages it holds.
    #[must_use]
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// Whether it holds no message.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// Drops the messages past the first `len`, as a try that is made again needs.
    pub fn truncate(&mut self, len: usize) {
        self.0.truncate(len);
    }

    /// Roughly how many tokens it takes.
    #[must_use]
    pub fn size(&self) -> usize {
        size(&self.0)
    }

    /// The part a summary would replace, as text, and how many messages it is: everything
    /// before the newest exchanges that fit `keep` tokens. `None` when that is nothing.
    #[must_use]
    pub fn older(&self, keep: usize) -> Option<(usize, String)> {
        let starts: Vec<usize> = (0..self.0.len())
            .filter(|&i| is_user_text(&self.0[i]))
            .collect();
        // What the messages from each one on take, each message measured once.
        let mut from = vec![0; self.0.len() + 1];
        for (i, m) in self.0.iter().enumerate().rev() {
            from[i] = from[i + 1] + size(std::slice::from_ref(m));
        }
        let split = starts
            .iter()
            .copied()
            .find(|&i| from[i] <= keep)
            .unwrap_or_else(|| starts.last().copied().unwrap_or(0));
        (split > 0).then(|| (split, transcript(&self.0[..split])))
    }

    /// The part before the operator's last `keep` messages, as [`Self::older`] gives it: "condense
    /// up to here". `None` when there is nothing before them.
    #[must_use]
    pub fn before_last(&self, keep: usize) -> Option<(usize, String)> {
        let operator: Vec<usize> = (0..self.0.len())
            .filter(|&i| is_operator(&self.0[i]))
            .collect();
        let split = match keep {
            0 => self.0.len(),
            k => operator[operator.len().checked_sub(k)?],
        };
        (split > 0).then(|| (split, transcript(&self.0[..split])))
    }

    /// Cuts every tool result and image before the operator's newest message to a line. What was
    /// said and called stays word for word, which serves a later turn about as well as a summary
    /// and costs no model call; the reasoning of a model that checks what came before it does not
    /// ([`super::AgentSource::binds_reasoning`]).
    pub fn mask(&mut self) {
        let newest = self.0.iter().rposition(is_operator).unwrap_or(0);
        self.0 = cut_old(&self.0, self.0.len() - newest);
    }

    /// Leaves a word in place of each image, for a model that takes none or may not have them.
    pub fn drop_images(&mut self) {
        for message in &mut self.0 {
            let Message::User { content } = message else {
                continue;
            };
            for part in content {
                match part {
                    UserContent::Image(_) => *part = UserContent::text(EARLIER_IMAGE),
                    UserContent::ToolResult(r) => {
                        for shown in &mut r.content {
                            if matches!(shown, ToolResultContent::Image(_)) {
                                *shown = ToolResultContent::text(EARLIER_IMAGE);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
    }

    /// Drops the tools that earlier requests came with, for a model that has no `use_tool`.
    pub(crate) fn drop_fitting_tools(&mut self) {
        for message in &mut self.0 {
            let Message::User { content } = message else {
                continue;
            };
            for part in content {
                if let UserContent::Text(t) = part
                    && t.text.contains(FITTING_TOOLS)
                {
                    t.text = without(&t.text, &[FITTING_TOOLS]);
                }
            }
        }
    }

    /// Drops the reasoning in it, for a model that did not give it: Gemma answers 400 to Gemini's
    /// thoughts, while Gemini fails more often without its own.
    pub fn drop_reasoning(&mut self) {
        for message in &mut self.0 {
            if let Message::Assistant(turn) = message {
                turn.content
                    .retain(|part| !matches!(part, AssistantContent::Reasoning(_)));
            }
        }
        // A turn left with nothing in it is refused as empty.
        self.0
            .retain(|m| !matches!(m, Message::Assistant(turn) if turn.content.is_empty()));
    }

    /// Replaces the first `n` messages with a summary of them.
    pub fn summarised(&mut self, n: usize, summary: &str) {
        let kept = self.0.split_off(n.min(self.0.len()));
        self.0 = vec![
            Message::User {
                content: vec![UserContent::text(format!(
                    "{SUMMARY_MARK}\n{}",
                    summary.trim()
                ))],
            },
            Message::assistant("Noted."),
        ];
        self.0.extend(kept);
    }

    /// Cuts old results and images and drops the oldest exchanges until it fits `budget`.
    pub fn squeeze(&mut self, budget: usize) {
        self.0 = fit(cut_old(&self.0, 4), budget);
    }

    /// Records a request whose reply was lost after the tools had acted on it: the request, and
    /// what was done, as the reply.
    pub(crate) fn lost_reply(&mut self, request: &str, done: &[String]) {
        self.0.push(Message::User {
            content: vec![UserContent::text(request)],
        });
        self.0.push(Message::assistant(format!(
            "(My reply was lost after I acted: {}.)",
            done.join("; ")
        )));
    }

    /// Keeps a turn that was cut off before its reply, by a stop or its time limit: what was
    /// asked, and what it had done, or the next turn might ask for it again.
    pub(crate) fn cut_off(&mut self, request: &str, done: &[String]) {
        self.0.push(Message::User {
            content: vec![UserContent::text(request)],
        });
        self.0.push(Message::assistant(if done.is_empty() {
            "(I was stopped before I replied.)".to_owned()
        } else {
            format!(
                "(I was stopped before I replied, after I acted: {}.)",
                done.join("; ")
            )
        }));
    }

    /// Writes it as JSON, for a later session to resume.
    ///
    /// # Errors
    ///
    /// The file cannot be written.
    pub fn save(&self, path: &std::path::Path) -> std::io::Result<()> {
        crate::persist::write_atomic(path, &serde_json::to_vec(&self.0)?)
    }

    /// Reads one [`Self::save`] wrote.
    ///
    /// # Errors
    ///
    /// The file cannot be read or is not a saved history, as one an earlier version saved in a
    /// form this one cannot read; the file is left as it is.
    pub fn load(path: &std::path::Path) -> std::io::Result<Self> {
        serde_json::from_slice(&std::fs::read(path)?)
            .map(Self)
            .map_err(|e| {
                std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    format!("not a conversation this version can resume: {e}"),
                )
            })
    }

    /// The operator's messages and the replies, in order, for showing a resumed conversation; a
    /// robot's report or a summary comes as text of the robot's, not as the operator's words.
    #[must_use]
    pub fn exchanges(&self) -> Vec<(bool, String)> {
        self.0
            .iter()
            .filter_map(|m| match m {
                Message::User { content } if is_user_text(m) => Some((
                    is_operator(m),
                    content
                        .iter()
                        .filter_map(|c| match c {
                            UserContent::Text(t) => Some(without(&t.text, TOLD)),
                            _ => None,
                        })
                        .collect::<Vec<_>>()
                        .join(" "),
                )),
                Message::Assistant(turn) => {
                    let text: Vec<&str> = turn
                        .content
                        .iter()
                        .filter_map(|c| match c {
                            AssistantContent::Text(t) => Some(t.text.as_str()),
                            _ => None,
                        })
                        .collect();
                    (!text.is_empty()).then(|| (false, text.join(" ")))
                }
                _ => None,
            })
            .collect()
    }
}

#[cfg(test)]
impl History {
    /// `n` exchanges whose replies are `chars` long.
    pub(crate) fn sample(n: usize, chars: usize) -> Self {
        Self(
            (0..n)
                .flat_map(|i| {
                    [
                        Message::User {
                            content: vec![UserContent::text(format!("request {i}"))],
                        },
                        Message::assistant("x".repeat(chars)),
                    ]
                })
                .collect(),
        )
    }
}

pub(super) fn is_user_text(m: &Message) -> bool {
    matches!(m, Message::User { content } if content.iter().all(|c| matches!(c, UserContent::Text(_))))
}

/// How a robot's report starts, as the model gets it.
pub(crate) const REPORT_MARK: &str = "[Report from the robot, not the operator]";

/// How a summary of the earlier conversation starts.
const SUMMARY_MARK: &str = "[The earlier conversation, summarised]";

/// How a tool result cut to save room starts.
pub(super) const CUT_MARK: &str = "[an earlier result, cut to save room]";
/// What stands in an image's place once it is cut.
const EARLIER_IMAGE: &str = "[an earlier image]";
/// Characters of an earlier result its cut keeps.
const CUT_KEEP: usize = 160;

/// The operator's own words: not a robot's report or a summary, which come as user text too.
fn is_operator(m: &Message) -> bool {
    let Message::User { content } = m else {
        return false;
    };
    is_user_text(m)
        && !content.iter().any(|c| {
            matches!(c, UserContent::Text(t) if t.text.starts_with(REPORT_MARK) || t.text.starts_with(SUMMARY_MARK))
        })
}

/// Characters per token: JSON-heavy text runs about three, so this errs high.
const CHARS_PER_TOKEN: usize = 3;

/// A camera frame, whatever its bytes: a model sizes an image by its tiles, not its base64.
const IMAGE_TOKENS: usize = 800;

/// What a reply, and the next tool call with its arguments, need on top of the request.
pub const RESERVE_TOKENS: usize = 2048;

/// Roughly how many tokens text of `chars` characters takes.
#[must_use]
pub fn tokens_of(chars: usize) -> usize {
    chars.div_ceil(CHARS_PER_TOKEN)
}

fn json_len<T: serde::Serialize>(value: &T) -> usize {
    serde_json::to_string(value).map_or(0, |s| s.len())
}

/// Roughly how many tokens messages take on the wire.
pub(super) fn size<M: Borrow<Message>>(messages: &[M]) -> usize {
    let (mut chars, mut images) = (0, 0);
    for m in messages {
        match m.borrow() {
            Message::System { content } => chars += content.len(),
            Message::User { content } => {
                for c in content {
                    match c {
                        UserContent::Image(_) => images += 1,
                        UserContent::ToolResult(r) => {
                            for part in &r.content {
                                match part {
                                    ToolResultContent::Image(_) => images += 1,
                                    other => chars += json_len(other),
                                }
                            }
                        }
                        other => chars += json_len(other),
                    }
                }
            }
            Message::Assistant(turn) => {
                for c in &turn.content {
                    match c {
                        AssistantContent::Image(_) => images += 1,
                        other => chars += json_len(other),
                    }
                }
            }
        }
    }
    tokens_of(chars) + images * IMAGE_TOKENS
}

/// A tool result's text, its JSON as JSON and its images as a word.
pub(super) fn result_text(parts: &[ToolResultContent]) -> String {
    parts
        .iter()
        .map(|p| match p {
            ToolResultContent::Text(t) => t.text.clone(),
            ToolResultContent::Json { value } => value.to_string(),
            ToolResultContent::Image(_) => "[an image]".to_owned(),
        })
        .collect::<Vec<_>>()
        .join(" ")
}

/// The messages with every tool result and image before the last `keep` cut to a line; one cut
/// before stays as it is.
pub(super) fn cut_old<M: Borrow<Message>>(messages: &[M], keep: usize) -> Vec<Message> {
    let edge = messages.len().saturating_sub(keep);
    let cut = |c: &UserContent| match c {
        // One already as short as its cut stays as it is: the cut would only make it longer.
        UserContent::ToolResult(r)
            if r.content
                .iter()
                .any(|p| matches!(p, ToolResultContent::Image(_)))
                || (!result_text(&r.content).starts_with(CUT_MARK)
                    && result_text(&r.content).chars().count() > CUT_KEEP + CUT_MARK.len()) =>
        {
            let mut r = r.clone();
            r.content = vec![ToolResultContent::text(format!(
                "{CUT_MARK} {}",
                crate::tools::clip(&result_text(&r.content), CUT_KEEP)
            ))];
            UserContent::ToolResult(r)
        }
        UserContent::Image(_) => UserContent::text(EARLIER_IMAGE),
        other => other.clone(),
    };
    messages
        .iter()
        .enumerate()
        .map(|(i, m)| match m.borrow() {
            Message::User { content } if i < edge => Message::User {
                content: content.iter().map(cut).collect(),
            },
            other => other.clone(),
        })
        .collect()
}

/// The newest messages that fit `budget`, from an operator's message on so that no tool result
/// is left without its call; the last exchange stays whatever its size.
pub(super) fn fit(mut messages: Vec<Message>, budget: usize) -> Vec<Message> {
    let keep = summary_len(&messages);
    // Each message measured once, not the whole history again per exchange dropped.
    let mut sizes: Vec<usize> = messages
        .iter()
        .map(|m| size(std::slice::from_ref(m)))
        .collect();
    let mut total: usize = sizes.iter().sum();
    while total > budget {
        let Some(next) = messages.iter().skip(keep + 1).position(is_user_text) else {
            break;
        };
        total -= sizes.drain(keep..=keep + next).sum::<usize>();
        messages.drain(keep..=keep + next);
    }
    messages
}

/// How many leading messages are a summary of the earlier conversation and its reply: kept when
/// the oldest are dropped, as the summary is all that is left of them.
fn summary_len(messages: &[Message]) -> usize {
    let summarised = matches!(messages.first(), Some(Message::User { content })
        if content.iter().any(|c| matches!(c, UserContent::Text(t) if t.text.starts_with(SUMMARY_MARK))));
    if summarised { messages.len().min(2) } else { 0 }
}

/// Messages as plain text, for a summary.
pub(super) fn transcript(messages: &[Message]) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();
    for m in messages {
        match m {
            Message::User { content } => {
                for c in content {
                    match c {
                        UserContent::Text(t) => {
                            let who = if t.text.starts_with(REPORT_MARK) {
                                "Robot report"
                            } else if t.text.starts_with(SUMMARY_MARK) {
                                "Earlier summary"
                            } else {
                                "Operator"
                            };
                            // What stands is told again after the summary; what was noticed once is not.
                            let _ = writeln!(out, "{who}: {}", without(&t.text, TOLD));
                            for note in fenced(&t.text, NOTES).filter(|n| !n.contains(" about=")) {
                                let _ = writeln!(out, "Robot noticed: {note}");
                            }
                        }
                        UserContent::ToolResult(r) => {
                            let text = crate::tools::clip(&result_text(&r.content), 300);
                            let _ = writeln!(out, "  {} returned: {text}", r.name);
                        }
                        UserContent::Image(_) => out.push_str("  (an image)\n"),
                        _ => {}
                    }
                }
            }
            Message::Assistant(turn) => {
                for c in &turn.content {
                    match c {
                        AssistantContent::Text(t) => {
                            let _ = writeln!(out, "Assistant: {}", t.text);
                        }
                        AssistantContent::ToolCall(call) => {
                            let args = crate::tools::clip(&call.function.raw_arguments(), 200);
                            let _ = writeln!(out, "  called {} {args}", call.function.name);
                        }
                        _ => {}
                    }
                }
            }
            Message::System { .. } => {}
        }
    }
    out
}
