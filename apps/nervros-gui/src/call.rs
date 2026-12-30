//! How the window calls the operator: a short sound, and a desktop notice while it is not in
//! front, when it waits for them or something failed.

use std::path::PathBuf;
use std::process::{Command, Stdio};

use rerun::external::egui;

/// What it calls for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Call {
    /// It waits for an approval or an answer.
    Waits,
    /// Something failed or fell.
    Failed,
    /// A mission is done.
    Done,
}

impl Call {
    /// The notes of its sound, Hz, one after the other.
    const fn notes(self) -> &'static [f32] {
        match self {
            Self::Waits => &[660.0, 880.0],
            Self::Failed => &[440.0, 330.0, 262.0],
            Self::Done => &[523.0, 659.0, 784.0],
        }
    }

    const fn file(self) -> &'static str {
        match self {
            Self::Waits => "waits.wav",
            Self::Failed => "failed.wav",
            Self::Done => "done.wav",
        }
    }
}

const RATE: u32 = 22_050;
/// How long a note is, seconds.
const NOTE_S: f32 = 0.13;

/// The sound as a WAV file: soft bells, each fading into the next.
fn wav(notes: &[f32]) -> Vec<u8> {
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss,
        reason = "a few thousand samples"
    )]
    let samples: Vec<i16> = {
        let rate = RATE as f32;
        let tail = 0.25;
        let length = ((notes.len() as f32 * NOTE_S + tail) * rate) as usize;
        let level = |n: usize| {
            let t = n as f32 / rate;
            let sum: f32 = notes
                .iter()
                .enumerate()
                .map(|(i, hz)| {
                    let since = t - i as f32 * NOTE_S;
                    if since < 0.0 {
                        return 0.0;
                    }
                    let attack = (since / 0.006).min(1.0);
                    let wave = (std::f32::consts::TAU * hz * since).sin();
                    attack * (-since * 14.0).exp() * wave
                })
                .sum();
            (sum * 0.28 * f32::from(i16::MAX)) as i16
        };
        (0..length).map(level).collect()
    };
    let bytes = u32::try_from(samples.len() * 2).unwrap_or(0);
    let mut out = Vec::with_capacity(44 + samples.len() * 2);
    out.extend(b"RIFF");
    out.extend((36 + bytes).to_le_bytes());
    out.extend(b"WAVEfmt ");
    out.extend(16u32.to_le_bytes());
    // Uncompressed, one channel.
    out.extend(1u16.to_le_bytes());
    out.extend(1u16.to_le_bytes());
    out.extend(RATE.to_le_bytes());
    out.extend((RATE * 2).to_le_bytes());
    out.extend(2u16.to_le_bytes());
    out.extend(16u16.to_le_bytes());
    out.extend(b"data");
    out.extend(bytes.to_le_bytes());
    out.extend(samples.iter().flat_map(|s| s.to_le_bytes()));
    out
}

/// Calls through the desktop's own programs; a desktop without them stays silent.
#[derive(Debug, Default)]
pub struct Caller {
    /// Where the sounds are written once; none calls nobody, as in a test.
    dir: Option<PathBuf>,
}

impl Caller {
    pub fn new(dir: Option<PathBuf>) -> Self {
        Self { dir }
    }

    /// Calls for `why`, `words` in the notice.
    pub fn call(&self, ctx: &egui::Context, why: Call, words: &str, (sound, notice): (bool, bool)) {
        let Some(dir) = self.dir.clone() else {
            return;
        };
        let away = !ctx.input(|i| i.viewport().focused.unwrap_or(true));
        if away {
            let kind = egui::UserAttentionType::Informational;
            ctx.send_viewport_cmd(egui::ViewportCommand::RequestUserAttention(kind));
        }
        // A finished mission is no reason to disturb who is looking.
        let sound = sound && (away || why != Call::Done);
        let words = words.to_owned();
        let told = std::thread::Builder::new()
            .name("nervros-call".to_owned())
            .spawn(move || {
                if notice && away {
                    let urgency = if why == Call::Done {
                        "normal"
                    } else {
                        "critical"
                    };
                    run(
                        "notify-send",
                        &[
                            "--app-name=NervROS",
                            "--urgency",
                            urgency,
                            "NervROS",
                            &words,
                        ],
                    );
                }
                if sound {
                    let file = dir.join(why.file());
                    if !file.is_file() && std::fs::write(&file, wav(why.notes())).is_err() {
                        return;
                    }
                    let file = file.display().to_string();
                    let _ = ["pw-play", "paplay", "aplay"]
                        .iter()
                        .any(|p| run(p, &[&file]));
                }
            });
        if let Err(e) = told {
            tracing::debug!(error = %e, "the operator was not called");
        }
    }
}

/// Whether the program is there and did it.
fn run(program: &str, args: &[&str]) -> bool {
    Command::new(program)
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|s| s.success())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sound_is_a_wav_of_its_length_that_never_clips() {
        for call in [Call::Waits, Call::Failed, Call::Done] {
            let bytes = wav(call.notes());
            assert_eq!((&bytes[..4], &bytes[8..12]), (&b"RIFF"[..], &b"WAVE"[..]));
            let told = u32::from_le_bytes(bytes[40..44].try_into().unwrap());
            assert_eq!(usize::try_from(told).unwrap(), bytes.len() - 44);
            let (samples, _) = bytes[44..].as_chunks::<2>();
            let loudest = samples
                .iter()
                .map(|s| i16::from_le_bytes(*s).unsigned_abs())
                .max();
            assert!((3000..30_000).contains(&loudest.unwrap()), "{call:?}");
        }
    }
}
