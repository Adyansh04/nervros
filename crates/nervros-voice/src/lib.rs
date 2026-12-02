//! Speech to text for NervROS, with no ROS in it: 16-bit PCM in, a transcript out.
//!
//! [`Transcriber`] runs an offline recognizer (Parakeet-TDT-0.6B-v3 through sherpa-onnx) on one
//! utterance at a time; [`speech_only`] keeps the voiced parts of a recording, found by Silero
//! voice activity detection, so silence never reaches the recognizer; [`pcm_s16le_mono`] and
//! [`to_model_rate`] bring a microphone's samples to the models' layout.

use std::path::{Path, PathBuf};

use sherpa_onnx::{
    LinearResampler, OfflineRecognizer, OfflineRecognizerConfig, OfflineTransducerModelConfig,
    SileroVadModelConfig, VadModelConfig, VoiceActivityDetector,
};

/// The rate every stage here works at, Hz: the models' own.
pub const SAMPLE_RATE: i32 = 16_000;

/// Silero's window at [`SAMPLE_RATE`], samples.
const VAD_WINDOW: usize = 512;

/// Why speech could not be turned into text.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum VoiceError {
    /// A model file is missing.
    #[error("no {0}: download the speech models first")]
    MissingFile(PathBuf),
    /// The recognizer or the detector would not load its model.
    #[error("{0} would not load its model")]
    Load(&'static str),
    /// A sample rate no resampler takes.
    #[error("cannot resample from {0} Hz")]
    Rate(u32),
}

/// What was said.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Transcript {
    /// The words, with punctuation; empty when nothing was understood.
    pub text: String,
    /// The language the recognizer reported, such as `de`; empty when it reports none.
    pub lang: String,
}

/// An offline speech recognizer: one utterance in, its transcript out.
pub struct Transcriber {
    recognizer: OfflineRecognizer,
}

impl std::fmt::Debug for Transcriber {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Transcriber").finish_non_exhaustive()
    }
}

impl Transcriber {
    /// Loads a Parakeet transducer from `model_dir` (`encoder.int8.onnx`, `decoder.int8.onnx`,
    /// `joiner.int8.onnx` and `tokens.txt`), decoding on `threads` CPU threads.
    ///
    /// # Errors
    ///
    /// A missing model file, or a model the runtime would not load.
    pub fn new(model_dir: &Path, threads: i32) -> Result<Self, VoiceError> {
        let file = |name: &str| -> Result<String, VoiceError> {
            let path = model_dir.join(name);
            if path.is_file() {
                Ok(path.to_string_lossy().into_owned())
            } else {
                Err(VoiceError::MissingFile(path))
            }
        };
        let mut config = OfflineRecognizerConfig::default();
        config.model_config.transducer = OfflineTransducerModelConfig {
            encoder: Some(file("encoder.int8.onnx")?),
            decoder: Some(file("decoder.int8.onnx")?),
            joiner: Some(file("joiner.int8.onnx")?),
        };
        config.model_config.tokens = Some(file("tokens.txt")?);
        config.model_config.model_type = Some("nemo_transducer".into());
        config.model_config.num_threads = threads;
        let recognizer =
            OfflineRecognizer::create(&config).ok_or(VoiceError::Load("the recognizer"))?;
        Ok(Self { recognizer })
    }

    /// Transcribes one utterance of mono samples in [-1, 1] taken at `sample_rate` Hz.
    #[must_use]
    pub fn transcribe(&self, samples: &[f32], sample_rate: i32) -> Transcript {
        let stream = self.recognizer.create_stream();
        stream.accept_waveform(sample_rate, samples);
        self.recognizer.decode(&stream);
        stream
            .get_result()
            .map_or_else(Transcript::default, |result| Transcript {
                text: result.text.trim().to_owned(),
                lang: result.lang,
            })
    }
}

/// Silero voice activity detection settings.
#[derive(Debug, Clone)]
pub struct VadSettings {
    /// The Silero model file.
    pub model: PathBuf,
    /// Speech probability above which a window counts as speech.
    pub threshold: f32,
    /// Silence that ends a segment, seconds.
    pub min_silence_s: f32,
    /// Shorter segments are dropped, seconds.
    pub min_speech_s: f32,
}

/// The voiced parts of `samples` (mono, [`SAMPLE_RATE`]) joined in order; empty when there is
/// no speech.
///
/// # Errors
///
/// A missing model file, or a model the runtime would not load.
pub fn speech_only(settings: &VadSettings, samples: &[f32]) -> Result<Vec<f32>, VoiceError> {
    if !settings.model.is_file() {
        return Err(VoiceError::MissingFile(settings.model.clone()));
    }
    let config = VadModelConfig {
        silero_vad: SileroVadModelConfig {
            model: Some(settings.model.to_string_lossy().into_owned()),
            threshold: settings.threshold,
            min_silence_duration: settings.min_silence_s,
            min_speech_duration: settings.min_speech_s,
            window_size: 512,
            max_speech_duration: 30.0,
        },
        sample_rate: SAMPLE_RATE,
        num_threads: 1,
        ..VadModelConfig::default()
    };
    // Room for a whole push-to-talk recording, seconds.
    let vad = VoiceActivityDetector::create(&config, 60.0)
        .ok_or(VoiceError::Load("the voice activity detector"))?;
    for window in samples.chunks(VAD_WINDOW) {
        vad.accept_waveform(window);
    }
    vad.flush();
    let mut voiced = Vec::new();
    while let Some(segment) = vad.front() {
        voiced.extend_from_slice(segment.samples());
        vad.pop();
    }
    Ok(voiced)
}

/// Interleaved little-endian signed 16-bit PCM of `channels` channels as mono samples in [-1, 1],
/// each frame the mean of its channels; a trailing partial frame is dropped.
#[must_use]
pub fn pcm_s16le_mono(bytes: &[u8], channels: usize) -> Vec<f32> {
    let channels = channels.max(1);
    // Exact in f32: at most 255 channels (AudioInfo's u8).
    let scale = 32_768.0 * f32::from(u8::try_from(channels).unwrap_or(u8::MAX));
    bytes
        .chunks_exact(2 * channels)
        .map(|frame| {
            frame
                .chunks_exact(2)
                .map(|pair| f32::from(i16::from_le_bytes([pair[0], pair[1]])))
                .sum::<f32>()
                / scale
        })
        .collect()
}

/// Mono samples taken at `rate` Hz, at [`SAMPLE_RATE`].
///
/// # Errors
///
/// A rate no resampler takes, such as 0.
pub fn to_model_rate(samples: &[f32], rate: u32) -> Result<Vec<f32>, VoiceError> {
    let from = i32::try_from(rate)
        .ok()
        .filter(|from| *from > 0)
        .ok_or(VoiceError::Rate(rate))?;
    if from == SAMPLE_RATE {
        return Ok(samples.to_vec());
    }
    let resampler = LinearResampler::create(from, SAMPLE_RATE).ok_or(VoiceError::Rate(rate))?;
    Ok(resampler.resample(samples, true))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pcm_maps_the_extremes_and_drops_a_partial_frame() {
        let samples = pcm_s16le_mono(&[0x00, 0x80, 0xff, 0x7f, 0x00, 0x00, 0x12], 1);
        assert_eq!(samples.len(), 3);
        assert!((samples[0] + 1.0).abs() < f32::EPSILON);
        assert!((samples[1] - 32_767.0 / 32_768.0).abs() < f32::EPSILON);
        assert!(samples[2].abs() < f32::EPSILON);
    }

    #[test]
    fn pcm_of_two_channels_is_their_mean() {
        // Left -16384, right 0 in the first frame; a lone left sample after it is dropped.
        let samples = pcm_s16le_mono(&[0x00, 0xc0, 0x00, 0x00, 0x00, 0x40], 2);
        assert_eq!(samples, vec![-0.25]);
        assert!(pcm_s16le_mono(&[], 2).is_empty());
    }

    #[test]
    fn a_rate_is_brought_to_the_models() {
        let second = vec![0.0; 48_000];
        assert_eq!(
            to_model_rate(&second, 48_000).expect("resample").len(),
            16_000
        );
        assert_eq!(
            to_model_rate(&second[..16_000], 16_000)
                .expect("same")
                .len(),
            16_000
        );
        assert!(matches!(
            to_model_rate(&second, 0),
            Err(VoiceError::Rate(0))
        ));
    }

    #[test]
    fn a_missing_model_is_named() {
        let error = Transcriber::new(Path::new("/nonexistent"), 1).err();
        assert!(matches!(error, Some(VoiceError::MissingFile(_))));
    }

    /// Needs the models: `NERVROS_STT_MODEL` (the Parakeet folder, with its `test_wavs`) and
    /// `NERVROS_VAD_MODEL` (`silero_vad.onnx`). Skipped without them.
    #[test]
    fn german_comes_through_the_detector_and_the_recognizer() {
        let (Ok(model), Ok(vad)) = (
            std::env::var("NERVROS_STT_MODEL"),
            std::env::var("NERVROS_VAD_MODEL"),
        ) else {
            return;
        };
        let model = PathBuf::from(model);
        let transcriber = Transcriber::new(&model, 4).expect("load the recognizer");
        let settings = VadSettings {
            model: vad.into(),
            threshold: 0.5,
            min_silence_s: 0.5,
            min_speech_s: 0.25,
        };
        let wave = sherpa_onnx::Wave::read(&model.join("test_wavs/de.wav").to_string_lossy())
            .expect("read de.wav");
        let rate = u32::try_from(wave.sample_rate()).expect("a positive rate");
        let at_16k = to_model_rate(wave.samples(), rate).expect("resample");
        let voiced = speech_only(&settings, &at_16k).expect("detect speech");
        assert!(!voiced.is_empty());
        let transcript = transcriber.transcribe(&voiced, SAMPLE_RATE);
        assert!(transcript.text.contains("Wurst"), "{transcript:?}");
        // Silence alone carries no speech, so nothing reaches the recognizer.
        assert!(
            speech_only(&settings, &vec![0.0; 32_000])
                .expect("detect")
                .is_empty()
        );
    }
}
