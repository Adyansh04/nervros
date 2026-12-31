//! The model's context window: what fits, how full it is, and condensing to fit.

use std::sync::Arc;

use super::Shared;
use super::event::Event;
use super::toolset::{Given, Toolset, sees, told};
use crate::llm;
use crate::llm::{AgentSource, History};
use crate::lock;
use crate::providers::Role;
use crate::providers::router::Need;
use crate::tools::Registry;

/// Before a turn, condenses a history past half the first candidate's window, or of more messages
/// than the session keeps. Rarely, and then by much: what is condensed costs the model the
/// reasoning it had before, and its provider's cache.
pub(super) async fn fit_window(
    shared: &Shared,
    source: &Arc<dyn AgentSource>,
    candidates: &[String],
    tools: &Toolset,
    history: &mut History,
) {
    let room = candidates.first().and_then(|model| {
        let window = source.context(model)?;
        Some(room_in(&tools.given(source.as_ref(), model), window))
    });
    if history.len() > shared.config.history_max {
        let room = room.unwrap_or(COMPACT_ROOM);
        compact(shared, source, history, room, Condense::Now).await;
        history.trim(shared.config.history_max / 2);
    } else if let Some(room) = room.filter(|room| history.size() > room / 2) {
        compact(shared, source, history, room, Condense::ToFit).await;
    }
}

/// After a model refused a request as too long for its window, as `why` says: tells the operator,
/// and condenses the history below half the room the estimate gave it, or to [`COMPACT_ROOM`] when
/// the window is unknown.
pub(super) async fn condense_after_overflow(
    shared: &Shared,
    source: &Arc<dyn AgentSource>,
    (given, window): (&Given, Option<usize>),
    history: &mut History,
    why: &impl std::fmt::Display,
) {
    shared.emit(Event::Notice {
        text: format!("{why}; condensing the conversation and asking again"),
    });
    let room = window.map_or(COMPACT_ROOM, |w| room_in(given, w) / 2);
    compact(shared, source, history, room, Condense::Now).await;
}

/// Room for the history in a window of `window` tokens, once what the model is given and a reply
/// are counted.
fn room_in(given: &Given, window: usize) -> usize {
    window.saturating_sub(llm::fixed_cost(&given.preamble, &given.tools) + llm::RESERVE_TOKENS)
}

/// Tells the UI how full the model's window was: as the provider counted, or as estimated.
pub(super) fn report_context(
    shared: &Shared,
    given: &Given,
    history: &History,
    counted: u64,
    window: usize,
) {
    let estimated = llm::fixed_cost(&given.preamble, &given.tools) + history.size();
    shared.emit(Event::Context {
        used: if counted > 0 {
            counted
        } else {
            u64::try_from(estimated).unwrap_or(u64::MAX)
        },
        window: u64::try_from(window).unwrap_or(u64::MAX),
    });
}

/// Room for the history when the model's window is unknown, for an operator's compaction.
pub(super) const COMPACT_ROOM: usize = 12_000;

/// Room left for the history in the first routine model's window, if the models file gives it.
pub(super) fn room_for(
    shared: &Shared,
    source: &Arc<dyn AgentSource>,
    registry: &Registry,
) -> Option<usize> {
    let need = Need {
        tools: true,
        ..Need::default()
    };
    let model = source.candidates(Role::Routine, need).into_iter().next()?;
    let window = source.context(&model)?;
    let settings = source.settings(&model);
    let given = registry.iter().filter(|t| sees(&settings, &t.spec().name));
    let fixed = llm::fixed_tokens(
        &told(shared, &settings),
        given.map(|t| {
            let spec = t.spec();
            llm::definition_chars(&spec.name, &spec.description, &spec.parameters)
        }),
    );
    Some(window.saturating_sub(fixed + llm::RESERVE_TOKENS))
}

/// How far a compaction goes.
#[derive(Debug, Clone, Copy)]
pub(super) enum Condense {
    /// Past half the window: old results cut first, and a summary when that leaves more than a
    /// quarter.
    ToFit,
    /// The operator's `/compact`: old results cut, and the older part summarised.
    Now,
    /// "Condense up to here": all but the operator's last `n` messages summarised.
    UpTo(usize),
}

/// Condenses the history to about a quarter of `room`: the older part summarised by a model,
/// or, when none answers, old results cut and the oldest exchanges dropped.
pub(super) async fn compact(
    shared: &Shared,
    source: &Arc<dyn AgentSource>,
    history: &mut History,
    room: usize,
    how: Condense,
) {
    let before = history.size();
    history.mask();
    let older = match how {
        Condense::ToFit if history.size() <= room / 4 => None,
        Condense::ToFit | Condense::Now => history.older(room / 4),
        Condense::UpTo(keep) => history.before_last(keep),
    };
    let mut summarised = false;
    if let Some((n, text)) = older
        && let Some(summary) = llm::summarise(source, &text).await
    {
        history.summarised(n, &summary);
        summarised = true;
    }
    if history.size() > room / 2 {
        history.squeeze(room / 4);
    }
    // What came before the reasoning still in it is no longer as it was.
    let theirs = lock(&shared.answered_by).clone();
    if theirs.is_some_and(|model| source.binds_reasoning(&model)) {
        history.drop_reasoning();
    }
    let asked = !matches!(how, Condense::ToFit);
    // A fit that freed nothing is not news; the operator's own request always hears back.
    if !summarised && history.size() >= before && !asked {
        return;
    }
    shared.emit(Event::Compacted {
        before: u64::try_from(before).unwrap_or(u64::MAX),
        after: u64::try_from(history.size()).unwrap_or(u64::MAX),
        summarised,
        asked,
    });
}
