//! What trials showed of something the robot keeps (a taught skill, a program, a note): one that
//! shows no gain stands out beside its **Forget**.

use nervros_core::memory::worth::{Gain, Kind, Trials};

use crate::kit::Tone;

/// What the trials of one thing come to.
pub struct Shown {
    pub tone: Tone,
    /// One or two words for it.
    pub word: &'static str,
    /// The numbers, what they were tried on, and what to do about it.
    pub said: String,
}

/// For the `kind` called `name`, made or last changed at `made_s`; none where it was never tried
/// since.
pub fn of(trials: &Trials, kind: Kind, name: &str, made_s: f64) -> Option<Shown> {
    let worth = trials.of(kind, name, made_s)?;
    let (tone, word, advice) = match worth.gain {
        Gain::Helps => (Tone::Good, "helps", "It earns its place."),
        Gain::Harms => (Tone::Bad, "harms", "Forgetting it would help."),
        Gain::NotShown => (
            Tone::Warn,
            "no gain shown",
            "Forget it, or try it on more tasks: what does not help still costs the model \
             attention.",
        ),
    };
    Some(Shown {
        tone,
        word,
        said: format!(
            "{}. Tried on the tasks of {} with {}, all but those it was made from. {advice}",
            worth.said(),
            worth.suite,
            worth.model
        ),
    })
}
