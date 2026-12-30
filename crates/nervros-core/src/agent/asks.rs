//! Questions to the operator, each with answers to choose from.
//!
//! The model asks through the `ask` tool. The harness asks by itself where a rule says that only
//! the operator knows: several things fit their words, an amount was never given, a request has
//! failed as often as it may. A model asked to choose between acting and asking mostly acts.

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use async_trait::async_trait;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use tokio::sync::oneshot;

use crate::lock;
use crate::session::{Event, SessionHandle, is_yes};
use crate::tools::{Risk, Tool, ToolOutcome, ToolSpec};

/// The most answers a question offers: a list to read, not to search.
const MOST_CHOICES: usize = 6;
/// How long a question is held back for the pictures of its choices.
const PICTURE_WAIT: Duration = Duration::from_secs(1);

/// An answer to choose.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Choice {
    /// The answer, as its button says it: "the red mug on the dining table".
    pub label: String,
    /// The world model's object it means, by id, for its picture and its place on the map.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub object: String,
    /// A picture of that object, JPEG, when there is one; not logged.
    #[serde(skip)]
    pub picture: Option<Arc<Vec<u8>>>,
}

/// Where the pictures of objects come from.
#[async_trait]
pub trait Pictures: Send + Sync {
    /// Object `id` as it was last seen well, JPEG; none without a picture of it.
    async fn picture(&self, id: &str) -> Option<Vec<u8>>;
}

/// Why the operator is asked.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Why {
    /// The model asks.
    Model,
    /// Several things fit what the operator said.
    SeveralFit,
    /// A plan needs an amount nobody gave.
    NotSaid,
    /// The request failed as often as it may.
    RetriesUsed,
    /// They made the same correction before.
    Repeated,
}

/// A question for the operator.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Question {
    /// What is asked.
    pub text: String,
    /// The answers to choose from; the operator may always answer in words of their own.
    pub choices: Vec<Choice>,
    /// Why it is asked.
    pub why: Why,
}

impl Question {
    /// What a typed answer means: "2" is the second choice, unless a number can be the answer
    /// itself. Anything that means no choice is as typed.
    fn read(&self, typed: &str) -> String {
        let typed = typed.trim();
        if !self.takes_numbers() {
            return typed.to_owned();
        }
        let chosen = match typed.parse::<usize>() {
            Ok(n) => n.checked_sub(1).and_then(|n| self.choices.get(n)),
            Err(_) => self.meant(typed),
        };
        chosen.map_or_else(|| typed.to_owned(), |c| c.label.clone())
    }

    /// Whether a typed number picks the choice in that place, rather than being the answer itself.
    #[must_use]
    pub fn takes_numbers(&self) -> bool {
        let amount = |c: &Choice| c.label.starts_with(|c: char| c.is_ascii_digit());
        self.why != Why::NotSaid && !self.choices.iter().any(amount)
    }

    /// The choice words mean: the one they say whole, or of the harness's own choices "the kitchen
    /// one", the only one that says kitchen.
    fn meant(&self, typed: &str) -> Option<&Choice> {
        let bare = |text: &str| text.trim_end_matches(['.', '!']).to_lowercase();
        let whole = self.choices.iter().find(|c| bare(&c.label) == bare(typed));
        whole.or_else(|| match self.why {
            // The model's choices may be things to do, where words in common prove nothing: "keep
            // it out" is no yes to "remove the keep-out zone".
            Why::Model => None,
            // Kept from now on: the first choice covers the least.
            Why::Repeated if is_yes(typed) => self.choices.first(),
            _ => self.only_one_saying(typed),
        })
    }

    /// The one choice whose label has every telling word of `typed`.
    fn only_one_saying(&self, typed: &str) -> Option<&Choice> {
        const TELL_NOTHING: [&str; 12] = [
            "the", "one", "in", "on", "at", "of", "a", "an", "that", "please", "is", "it",
        ];
        let words = |text: &str| -> Vec<String> {
            text.to_lowercase()
                .split(|c: char| !c.is_alphanumeric())
                .filter(|w| !w.is_empty() && !TELL_NOTHING.contains(w))
                .map(str::to_owned)
                .collect()
        };
        let telling = words(typed);
        let mut saying = self.choices.iter().filter(|c| {
            let label = words(&c.label);
            !telling.is_empty() && telling.iter().all(|w| label.contains(w))
        });
        let first = saying.next()?;
        saying.next().is_none().then_some(first)
    }

    /// An answer for a run with no operator, as an eval's: the first choice, or to go on; but no
    /// further try of what has failed as often as it may.
    #[must_use]
    pub fn any_answer(&self) -> String {
        let choice = match self.why {
            Why::RetriesUsed => self.choices.last(),
            _ => self.choices.first(),
        };
        choice.map_or_else(
            || "whatever you think is best".to_owned(),
            |c| c.label.clone(),
        )
    }
}

/// A question that waits: what was asked, and who waits for the answer.
type Waiting = (Question, oneshot::Sender<String>);

/// The questions waiting on the operator.
pub struct Asks {
    session: OnceLock<SessionHandle>,
    pictures: Option<Arc<dyn Pictures>>,
    open: Mutex<BTreeMap<u64, Waiting>>,
    asked: AtomicU64,
    /// Milliseconds spent waiting since [`Self::take_waited`] last asked.
    waited_ms: AtomicU64,
    /// How long a question waits for its answer.
    wait: Duration,
}

impl std::fmt::Debug for Asks {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Asks")
            .field("open", &lock(&self.open).len())
            .field("wait", &self.wait)
            .finish_non_exhaustive()
    }
}

/// Closes a question however its wait ends: answered, run out, or dropped by a stop.
struct Asking<'a> {
    asks: &'a Asks,
    id: u64,
    since: Instant,
    answer: Option<String>,
}

impl Drop for Asking<'_> {
    fn drop(&mut self) {
        lock(&self.asks.open).remove(&self.id);
        let waited = u64::try_from(self.since.elapsed().as_millis()).unwrap_or(u64::MAX);
        self.asks.waited_ms.fetch_add(waited, Ordering::Relaxed);
        self.asks.emit(Event::Answered {
            id: self.id,
            answer: self.answer.take(),
        });
    }
}

impl Asks {
    /// None waiting; each will wait `wait` for its answer.
    #[must_use]
    pub fn new(wait: Duration) -> Self {
        Self {
            session: OnceLock::new(),
            pictures: None,
            open: Mutex::default(),
            asked: AtomicU64::new(0),
            waited_ms: AtomicU64::new(0),
            wait,
        }
    }

    /// Shows the objects of a question's choices by `pictures`.
    #[must_use]
    pub fn with_pictures(mut self, pictures: Option<Arc<dyn Pictures>>) -> Self {
        self.pictures = pictures;
        self
    }

    /// Puts a picture to each choice that names an object, as far as they come in time.
    async fn illustrate(&self, choices: &mut [Choice]) {
        let Some(pictures) = &self.pictures else {
            return;
        };
        let shown = choices.iter_mut().filter(|c| !c.object.is_empty());
        futures::future::join_all(shown.map(|choice| async {
            let picture = tokio::time::timeout(PICTURE_WAIT, pictures.picture(&choice.object));
            choice.picture = picture.await.ok().flatten().map(Arc::new);
        }))
        .await;
    }

    /// Shows questions in the session behind `session`.
    pub fn attach(&self, session: SessionHandle) {
        let _ = self.session.set(session);
    }

    fn emit(&self, event: Event) {
        if let Some(session) = self.session.get() {
            session.emit(event);
        }
    }

    /// Asks the operator and waits; their answer, or `None` when nobody answered in time or
    /// nobody could be asked.
    pub async fn ask(&self, mut question: Question) -> Option<String> {
        self.session.get()?;
        self.illustrate(&mut question.choices).await;
        let id = self.asked.fetch_add(1, Ordering::Relaxed) + 1;
        let (answer, answered) = oneshot::channel();
        lock(&self.open).insert(id, (question.clone(), answer));
        let mut asking = Asking {
            asks: self,
            id,
            since: Instant::now(),
            answer: None,
        };
        self.emit(Event::Asked { id, question });
        let answer = tokio::time::timeout(self.wait, answered).await.ok()?.ok()?;
        asking.answer = Some(answer.clone());
        Some(answer)
    }

    /// Answers question `id`, or the newest one with none given: the answer as it was taken, with
    /// what it answers; none when no such question waits.
    pub fn answer(&self, id: Option<u64>, answer: &str) -> Option<String> {
        let (question, asker) = {
            let mut open = lock(&self.open);
            let id = id.or_else(|| open.keys().next_back().copied())?;
            open.remove(&id)?
        };
        let answer = question.read(answer);
        let said = in_answer(&question.text, &answer);
        asker.send(answer).ok().map(|()| said)
    }

    /// Closes question `id` unanswered, as its time running out does.
    pub fn turn_down(&self, id: u64) {
        // Its answer can no longer come, which ends the wait.
        lock(&self.open).remove(&id);
    }

    /// Whether a question waits on the operator.
    #[must_use]
    pub fn waiting(&self) -> bool {
        !lock(&self.open).is_empty()
    }

    /// The questions that wait, oldest first, for a window that fell behind.
    pub(crate) fn open(&self) -> Vec<(u64, Question)> {
        let open = lock(&self.open);
        open.iter().map(|(id, (q, _))| (*id, q.clone())).collect()
    }

    /// Drops every question, as a stop does: nothing waits for its answer any more.
    pub fn drop_all(&self) {
        lock(&self.open).clear();
    }

    /// The time spent waiting for answers since it was last asked, ms.
    pub(crate) fn take_waited(&self) -> u64 {
        self.waited_ms.swap(0, Ordering::Relaxed)
    }
}

/// `ask`: the model's own questions.
pub(crate) struct AskTool {
    asks: Arc<Asks>,
    spec: ToolSpec,
}

impl AskTool {
    pub(crate) fn new(asks: Arc<Asks>) -> Self {
        let spec = ToolSpec {
            // The wait for a person is the question's own, not the tool's.
            timeout: asks.wait + Duration::from_secs(5),
            ..ToolSpec::new(
                "ask",
                "Asks the operator a question and waits for the answer. Use it before acting when \
                 only they can know: several things fit what they said, an amount or a choice is \
                 missing, or a plan failed and there are two ways on. Do not ask what a tool can \
                 tell you, what they already said, or whether to go ahead: a plan is shown to them \
                 anyway. Offer the answers you can foresee.",
                json!({
                    "type": "object",
                    "properties": {
                        "question": {"type": "string", "description": "One short question"},
                        "choices": {
                            "type": "array",
                            "maxItems": MOST_CHOICES,
                            "description": "Answers to choose from; they can also answer in their own words",
                            "items": {
                                "type": "object",
                                "properties": {
                                    "label": {"type": "string", "description": "The answer, such as \"the mug on the dining table\""},
                                    "object": {"type": "string", "description": "The object it means, by its id: shown with its picture"},
                                },
                                "required": ["label"],
                                "additionalProperties": false,
                            },
                        },
                    },
                    "required": ["question"],
                    "additionalProperties": false,
                }),
                Risk::Observe,
            )
        };
        Self { asks, spec }
    }
}

#[async_trait]
impl Tool for AskTool {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        let text = args["question"].as_str().unwrap_or_default().trim();
        if text.is_empty() {
            return ToolOutcome::failed("give the question");
        }
        let mut choices: Vec<Choice> =
            serde_json::from_value(args["choices"].clone()).unwrap_or_default();
        choices.retain(|c| !c.label.trim().is_empty());
        choices.truncate(MOST_CHOICES);
        for choice in choices.iter_mut().filter(|c| c.object.is_empty()) {
            choice.object = id_in(&choice.label);
        }
        let question = Question {
            text: text.to_owned(),
            choices,
            why: Why::Model,
        };
        match self.asks.ask(question).await {
            Some(answer) => ToolOutcome::ok(json!({"operator": answer})),
            None => unanswered(),
        }
    }
}

/// The object a choice's own words name by its id, as "the mug in the kitchen (O19)" does; empty
/// for none.
fn id_in(label: &str) -> String {
    label
        .split(|c: char| !c.is_ascii_alphanumeric())
        .rfind(|word| {
            let number = word.strip_prefix(|c: char| c.is_ascii_uppercase());
            number.is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
        })
        .unwrap_or_default()
        .to_owned()
}

/// An answer with the question it is to, so that "the blue one" still says something later.
pub(crate) fn in_answer(question: &str, answer: &str) -> String {
    format!("{answer} (asked: {question})")
}

/// What the model is told of a question nobody answered.
pub(crate) fn unanswered() -> ToolOutcome {
    ToolOutcome::refused(
        "nobody answered: do not guess and do not go on; tell the operator what you need to know",
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Questions shown in a session of bare channels, whose events come out of the receiver.
    fn asks(wait: Duration) -> (Arc<Asks>, tokio::sync::broadcast::Receiver<Event>) {
        let (tx, _) = tokio::sync::mpsc::unbounded_channel();
        let (events, rx) = tokio::sync::broadcast::channel(16);
        let asks = Arc::new(Asks::new(wait));
        asks.attach(SessionHandle::for_tests(&tx, events));
        (asks, rx)
    }

    #[tokio::test]
    async fn the_models_question_waits_for_the_operators_answer() {
        let (asks, mut events) = asks(Duration::from_secs(5));
        let tool = AskTool::new(Arc::clone(&asks));
        let call = tokio::spawn(async move {
            tool.call(json!({"question": "Which mug?", "choices": [
                {"label": "the red one", "object": "O17"}, {"label": " "}]}))
                .await
        });
        let Ok(Event::Asked { id, question }) = events.recv().await else {
            panic!("nothing was asked")
        };
        assert_eq!(question.text, "Which mug?");
        assert_eq!(question.choices.len(), 1, "an empty choice is none");
        assert!(asks.waiting());
        assert_eq!(asks.answer(Some(id + 1), "the blue one"), None);
        // Typed rather than chosen, an answer is for the newest question.
        let said = asks.answer(None, "the red one");
        assert_eq!(said.unwrap(), "the red one (asked: Which mug?)");
        let out = call.await.unwrap();
        assert_eq!(out.data["operator"], "the red one");
        assert!(matches!(
            events.recv().await,
            Ok(Event::Answered { answer: Some(a), .. }) if a == "the red one"
        ));
        assert!(!asks.waiting());
    }

    #[test]
    fn a_choice_that_names_its_object_in_words_only_still_shows_it() {
        assert_eq!(id_in("The mug in the kitchen (O19)"), "O19");
        assert_eq!(id_in("O7, the one on tray O31"), "O31");
        assert_eq!(id_in("The 2nd shelf, USB and all"), "");
    }

    fn question(labels: &[&str], why: Why) -> Question {
        Question {
            text: String::new(),
            choices: labels
                .iter()
                .map(|label| Choice {
                    label: (*label).to_owned(),
                    ..Choice::default()
                })
                .collect(),
            why,
        }
    }

    #[test]
    fn a_number_picks_a_choice_unless_it_is_an_answer() {
        let mugs = question(&["the red one", "the blue one"], Why::SeveralFit);
        assert_eq!(mugs.read(" 2 "), "the blue one");
        assert_eq!(mugs.read("3"), "3");
        assert_eq!(mugs.read("the blue one please"), "the blue one");
        assert_eq!(mugs.read("the one on the desk"), "the one on the desk");
        assert_eq!(mugs.read("the one"), "the one", "which says nothing");
        assert_eq!(question(&["0.5 m", "1 m"], Why::NotSaid).read("2"), "2");
        assert_eq!(question(&["2 cups", "3 cups"], Why::Model).read("2"), "2");
        assert_eq!(mugs.any_answer(), "the red one");
        assert!(mugs.takes_numbers());
        assert!(!question(&["0.5 m", "1 m"], Why::NotSaid).takes_numbers());
        let failed = question(&["Try it once more", "Leave it for now"], Why::RetriesUsed);
        assert_eq!(failed.any_answer(), "Leave it for now");
    }

    #[tokio::test]
    async fn a_question_turned_down_ends_its_wait_at_once() {
        let (asks, mut events) = asks(Duration::from_mins(10));
        let waiting = Arc::clone(&asks);
        let wait = tokio::spawn(async move { waiting.ask(question(&["one"], Why::Model)).await });
        let Ok(Event::Asked { id, .. }) = events.recv().await else {
            panic!("nothing was asked")
        };
        asks.turn_down(id);
        assert_eq!(wait.await.unwrap(), None);
        assert!(matches!(
            events.recv().await,
            Ok(Event::Answered { answer: None, .. })
        ));
    }

    #[test]
    fn words_in_common_with_a_deed_are_no_yes_to_it() {
        let remove = "Remove the bedroom keep-out zone and go to the bedroom";
        let zone = question(&[remove, "Keep the zone; don't go there"], Why::Model);
        assert_eq!(zone.read("Keep it out."), "Keep it out.");
        assert_eq!(zone.read("the bedroom"), "the bedroom");
        assert_eq!(zone.read(&format!("{}.", remove.to_lowercase())), remove);
        assert_eq!(zone.read("1"), remove);
    }

    #[test]
    fn a_yes_to_a_rule_keeps_the_least_of_it() {
        let least = "Always for a mug";
        let again = question(&[least, "Always", "No, only when I say so"], Why::Repeated);
        assert_eq!(again.read("Yes please."), least);
        assert_eq!(again.read("always for the mug"), least);
        assert_eq!(again.read("always"), "Always");
        assert_eq!(again.read("no"), "No, only when I say so");
    }

    #[tokio::test(start_paused = true)]
    async fn without_an_answer_the_model_is_told_not_to_guess() {
        let (asks, mut events) = asks(Duration::from_secs(30));
        let out = AskTool::new(Arc::clone(&asks))
            .call(json!({"question": "How far?"}))
            .await;
        assert_eq!(out.status, crate::tools::Status::Refused);
        assert!(out.message.contains("do not guess"), "{}", out.message);
        assert!(asks.take_waited() < 1000, "tokio's clock is not the wall's");
        assert!(matches!(events.recv().await, Ok(Event::Asked { .. })));
        assert!(matches!(
            events.recv().await,
            Ok(Event::Answered { answer: None, .. })
        ));
    }

    #[tokio::test]
    async fn a_stop_ends_the_wait() {
        let (asks, _events) = asks(Duration::from_secs(30));
        let waiting = Arc::clone(&asks);
        let question = Question {
            text: "Which?".to_owned(),
            choices: Vec::new(),
            why: Why::SeveralFit,
        };
        let asked = tokio::spawn(async move { waiting.ask(question).await });
        while !asks.waiting() {
            tokio::task::yield_now().await;
        }
        asks.drop_all();
        assert_eq!(asked.await.unwrap(), None);
    }
}
