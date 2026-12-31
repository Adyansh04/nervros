//! The speech node: push-to-talk speech to text for any ROS 2 microphone.
//!
//! It hears `audio/raw` (`audio_common_msgs/msg/AudioDataStamped`, 16-bit PCM laid out as the
//! latched `audio/info` says, mono at 16 kHz when nothing does). While `~/listen`
//! (`std_srvs/srv/SetBool`) is on it keeps what it hears; switched off, it transcribes that,
//! publishes the words on `speech/transcript` (`hri_msgs/msg/LiveSpeech`) and then answers. While
//! it listens it tells what it has so far there too, as `incremental`.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::time::{Duration, Instant};

use anyhow::Context as _;
use futures::StreamExt as _;
use futures::channel::oneshot;
use futures::executor::LocalPool;
use futures::future::ready;
use futures::task::LocalSpawnExt as _;
use nervros_voice::{SAMPLE_RATE, Transcriber, Transcript, VadSettings, VoiceError};
use r2r::QosProfile;
use r2r::audio_common_msgs::msg::{AudioDataStamped, AudioInfo};
use r2r::hri_msgs::msg::LiveSpeech;
use r2r::std_msgs::msg::Header;
use r2r::std_srvs::srv::SetBool;
use signal_hook::consts::{SIGINT, SIGTERM};

/// Audio kept from before the button went down, in tenths of a second: the first word is often
/// begun as it is pressed.
const BEFORE_TENTHS: u32 = 3;
/// The longest utterance kept, in tenths of a second; a button held longer keeps the start.
const LONGEST_TENTHS: u32 = 300;

/// How often what was said so far is told while listening, when the recognizer has time.
const SO_FAR_EVERY: Duration = Duration::from_millis(600);
/// Less than this is no word yet, in tenths of a second.
const FIRST_WORD_TENTHS: u32 = 5;

/// How a source lays out its samples.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Interleaved channels, mixed down to one.
    pub channels: usize,
    /// Samples per second of each channel.
    pub rate: u32,
}

impl Default for Layout {
    /// Mono at the models' rate: the layout of a source that says nothing.
    fn default() -> Self {
        Self {
            channels: 1,
            rate: SAMPLE_RATE.unsigned_abs(),
        }
    }
}

impl Layout {
    /// The layout an `audio_common_msgs/msg/AudioInfo` gives, when the node can read it:
    /// uncompressed (`wave`) signed 16-bit little-endian samples.
    ///
    /// # Errors
    ///
    /// What the node cannot read, for the log and the operator.
    pub fn from_info(
        coding: &str,
        sample_format: &str,
        channels: u8,
        rate: u32,
    ) -> Result<Self, String> {
        if !(coding.is_empty() || coding.eq_ignore_ascii_case("wave")) {
            return Err(format!("the microphone sends {coding} audio, not wave"));
        }
        if !(sample_format.is_empty() || sample_format.eq_ignore_ascii_case("S16LE")) {
            return Err(format!(
                "the microphone sends {sample_format} samples, not S16LE"
            ));
        }
        if channels == 0 || rate == 0 {
            return Err(format!(
                "the microphone sends {channels} channels at {rate} Hz"
            ));
        }
        Ok(Self {
            channels: usize::from(channels),
            rate,
        })
    }

    fn samples(self, tenths: u32) -> usize {
        usize::try_from(u64::from(self.rate) * u64::from(tenths) / 10).unwrap_or(usize::MAX)
    }
}

/// What the node keeps of the microphone: a moment of it while idle, the utterance while
/// listening, as mono samples at the source's rate.
#[derive(Debug)]
pub struct Recorder {
    layout: Result<Layout, String>,
    listening: bool,
    before: VecDeque<f32>,
    utterance: Vec<f32>,
}

impl Default for Recorder {
    fn default() -> Self {
        Self {
            layout: Ok(Layout::default()),
            listening: false,
            before: VecDeque::new(),
            utterance: Vec::new(),
        }
    }
}

impl Recorder {
    /// Takes the source's layout, or why its audio cannot be read; a change drops what was kept.
    pub fn set_layout(&mut self, layout: Result<Layout, String>) {
        if layout != self.layout {
            self.layout = layout;
            self.before.clear();
            self.utterance.clear();
        }
    }

    /// Keeps a chunk of PCM: in the utterance while listening, else in the moment before.
    pub fn hear(&mut self, pcm: &[u8]) {
        let Ok(layout) = self.layout else {
            return;
        };
        let samples = nervros_voice::pcm_s16le_mono(pcm, layout.channels);
        if self.listening {
            let room = layout
                .samples(LONGEST_TENTHS)
                .saturating_sub(self.utterance.len());
            self.utterance.extend(samples.into_iter().take(room));
        } else {
            self.before.extend(samples);
            let excess = self
                .before
                .len()
                .saturating_sub(layout.samples(BEFORE_TENTHS));
            self.before.drain(..excess);
        }
    }

    /// Starts an utterance with the moment before it; one already started goes on.
    pub fn start(&mut self) {
        if !self.listening {
            self.listening = true;
            self.utterance.clear();
            self.utterance.extend(self.before.drain(..));
        }
    }

    /// What was said so far and its rate, while listening and once it may hold a word.
    #[must_use]
    pub fn so_far(&self) -> Option<(Vec<f32>, u32)> {
        let layout = self.layout.as_ref().ok().filter(|_| self.listening)?;
        let enough = self.utterance.len() >= layout.samples(FIRST_WORD_TENTHS);
        enough.then(|| (self.utterance.clone(), layout.rate))
    }

    /// Ends the utterance: `None` when none was started, else its samples and their rate, or
    /// why the microphone's audio could not be read.
    pub fn stop(&mut self) -> Option<Result<(Vec<f32>, u32), String>> {
        if !std::mem::take(&mut self.listening) {
            return None;
        }
        let utterance = std::mem::take(&mut self.utterance);
        Some(self.layout.clone().map(|layout| (utterance, layout.rate)))
    }
}

/// What the node is told by its parameters (`config/speech.yaml`).
struct Settings {
    model: PathBuf,
    threads: i32,
    vad: VadSettings,
}

impl Settings {
    fn read(node: &r2r::Node) -> anyhow::Result<Self> {
        let path = |name: &str, default: &str| -> anyhow::Result<PathBuf> {
            let value = node
                .get_parameter::<Option<String>>(name)?
                .filter(|v| !v.is_empty());
            Ok(expand_home(value.as_deref().unwrap_or(default)))
        };
        let threads = node.get_parameter::<Option<i64>>("threads")?.unwrap_or(4);
        let threshold = node
            .get_parameter::<Option<f64>>("vad_threshold")?
            .unwrap_or(0.5);
        Ok(Self {
            model: path(
                "model_dir",
                "~/.cache/nervros/speech/sherpa-onnx-nemo-parakeet-tdt-0.6b-v3-int8",
            )?,
            threads: i32::try_from(threads).context("threads")?,
            vad: VadSettings {
                model: path("vad_model", "~/.cache/nervros/speech/silero_vad.onnx")?,
                threshold: narrow(threshold),
                min_silence_s: 0.5,
                min_speech_s: 0.25,
            },
        })
    }
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "a probability, which f32 holds as well as f64"
)]
fn narrow(x: f64) -> f32 {
    x as f32
}

/// `~/` at the start of a path is the home folder, as in a shell.
fn expand_home(path: &str) -> PathBuf {
    match (path.strip_prefix("~/"), std::env::var_os("HOME")) {
        (Some(rest), Some(home)) => Path::new(&home).join(rest),
        _ => PathBuf::from(path),
    }
}

/// An utterance for the recognizer, and where its answer goes.
struct Job {
    samples: Vec<f32>,
    rate: u32,
    /// The stamp and frame of its last audio.
    header: Header,
    /// None for one that goes on: its words so far are told, and nobody waits for them.
    done: Option<oneshot::Sender<(bool, String)>>,
}

/// A flag SIGINT or SIGTERM sets; a second signal while it is set ends the process at once.
fn stop_on_signals() -> std::io::Result<Arc<AtomicBool>> {
    let stop = Arc::new(AtomicBool::new(false));
    for signal in [SIGINT, SIGTERM] {
        signal_hook::flag::register_conditional_shutdown(signal, 1, Arc::clone(&stop))?;
        signal_hook::flag::register(signal, Arc::clone(&stop))?;
    }
    Ok(stop)
}

/// Runs the node until SIGINT or SIGTERM, then lets the recognizer finish the utterance it holds;
/// a second signal ends the process at once.
///
/// # Errors
///
/// ROS would not start the node, a parameter has the wrong type, the speech model will not load,
/// the signals cannot be handled, or the recognizer panicked.
#[expect(clippy::too_many_lines, reason = "the node's parts, each set up once")]
pub fn run() -> anyhow::Result<()> {
    let stop = stop_on_signals()?;
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "speech", "")?;
    let logger = node.logger().to_owned();
    let settings = Settings::read(&node)?;
    // Loaded before the service is offered: the first press must not wait for it.
    let transcriber = Transcriber::new(&settings.model, settings.threads)
        .context("scripts/speech-models.sh downloads the models")?;
    anyhow::ensure!(
        settings.vad.model.is_file(),
        "no {}: scripts/speech-models.sh downloads it",
        settings.vad.model.display()
    );
    // Best effort hears a reliable source as well as a best-effort one.
    let audio =
        node.subscribe::<AudioDataStamped>("audio/raw", QosProfile::sensor_data().keep_last(100))?;
    let info = node.subscribe::<AudioInfo>(
        "audio/info",
        QosProfile::default()
            .keep_last(1)
            .reliable()
            .transient_local(),
    )?;
    let requests =
        node.create_service::<SetBool::Service>("~/listen", QosProfile::services_default())?;
    let transcripts =
        node.create_publisher::<LiveSpeech>("speech/transcript", QosProfile::default())?;
    let (jobs, queue) = mpsc::channel::<Job>();
    // Set while the recognizer has what was said so far: a second would wait behind it, and make
    // the whole wait at the release.
    let busy = Arc::new(AtomicBool::new(false));
    let worker_logger = logger.clone();
    let vad = settings.vad;
    let worker = std::thread::Builder::new()
        .name("speech-recognizer".to_owned())
        .spawn({
            let busy = Arc::clone(&busy);
            move || {
                recognize(
                    &transcriber,
                    &vad,
                    &transcripts,
                    (&queue, &busy),
                    &worker_logger,
                );
            }
        })?;
    r2r::log_info!(&logger, "ready: hold ~/listen on to speak");
    let stop_logger = logger.clone();

    let recorder = Rc::new(RefCell::new(Recorder::default()));
    let last_header = Rc::new(RefCell::new(Header::default()));
    let mut pool = LocalPool::new();
    let spawner = pool.spawner();
    {
        let (recorder, last_header) = (Rc::clone(&recorder), Rc::clone(&last_header));
        spawner.spawn_local(audio.for_each(move |msg| {
            recorder.borrow_mut().hear(&msg.audio.data);
            *last_header.borrow_mut() = msg.header;
            ready(())
        }))?;
    }
    {
        let (recorder, logger) = (Rc::clone(&recorder), logger.clone());
        spawner.spawn_local(info.for_each(move |info| {
            let layout = Layout::from_info(
                &info.coding_format,
                &info.sample_format,
                info.channels,
                info.sample_rate,
            );
            if let Err(why) = &layout {
                r2r::log_warn!(&logger, "{why}");
            }
            recorder.borrow_mut().set_layout(layout);
            ready(())
        }))?;
    }
    let so_far = {
        let (recorder, last_header) = (Rc::clone(&recorder), Rc::clone(&last_header));
        let jobs = jobs.clone();
        let mut told = Instant::now();
        move || {
            if told.elapsed() < SO_FAR_EVERY || busy.load(Ordering::Relaxed) {
                return;
            }
            told = Instant::now();
            if let Some((samples, rate)) = recorder.borrow().so_far() {
                busy.store(true, Ordering::Relaxed);
                let header = last_header.borrow().clone();
                // Fails only once the recognizer has stopped, which the next press reports.
                let _ = jobs.send(Job {
                    samples,
                    rate,
                    header,
                    done: None,
                });
            }
        }
    };
    let mut so_far = Some(so_far);
    let answers = spawner.clone();
    spawner.spawn_local(requests.for_each(move |request| {
        let header = last_header.borrow().clone();
        let answer = listen(
            request.message.data,
            &mut recorder.borrow_mut(),
            header,
            &jobs,
        );
        match answer {
            Answer::Now(success, message) => respond(request, success, message, &logger),
            Answer::Later(reply) => {
                let task_logger = logger.clone();
                let later = answers.spawn_local(async move {
                    let (success, message) = reply.await.unwrap_or_else(|_| stopped());
                    respond(request, success, message, &task_logger);
                });
                if let Err(e) = later {
                    r2r::log_warn!(&logger, "listen not answered: {e}");
                }
            }
        }
        ready(())
    }))?;
    while !stop.load(Ordering::Relaxed) {
        node.spin_once(Duration::from_millis(10));
        pool.run_until_stalled();
        if let Some(so_far) = &mut so_far {
            so_far();
        }
    }
    drop(so_far.take());
    r2r::log_info!(
        &stop_logger,
        "stopping: the recognizer finishes what it holds"
    );
    // The pool's tasks hold the only sender of the recognizer's queue: dropped, the queue ends.
    drop(pool);
    worker
        .join()
        .map_err(|_| anyhow::anyhow!("the speech recognizer stopped with a panic"))
}

/// How `~/listen` is answered: at once, or once the recognizer is done.
enum Answer {
    Now(bool, String),
    Later(oneshot::Receiver<(bool, String)>),
}

/// Switches listening on or off; off hands the utterance to the recognizer.
fn listen(on: bool, recorder: &mut Recorder, header: Header, jobs: &mpsc::Sender<Job>) -> Answer {
    if on {
        recorder.start();
        return Answer::Now(true, "listening".to_owned());
    }
    match recorder.stop() {
        None => Answer::Now(false, "not listening".to_owned()),
        Some(Err(why)) => Answer::Now(false, why),
        Some(Ok((samples, _))) if samples.is_empty() => Answer::Now(
            false,
            "no audio came on audio/raw: is a microphone source running?".to_owned(),
        ),
        Some(Ok((samples, rate))) => {
            let (done, reply) = oneshot::channel();
            let job = Job {
                samples,
                rate,
                header,
                done: Some(done),
            };
            if jobs.send(job).is_ok() {
                Answer::Later(reply)
            } else {
                let (success, message) = stopped();
                Answer::Now(success, message)
            }
        }
    }
}

fn stopped() -> (bool, String) {
    (false, "the recognizer has stopped".to_owned())
}

fn respond(
    request: r2r::ServiceRequest<SetBool::Service>,
    success: bool,
    message: String,
    logger: &str,
) {
    if let Err(e) = request.respond(SetBool::Response { success, message }) {
        r2r::log_warn!(logger, "listen not answered: {e}");
    }
}

/// Transcribes each utterance in turn, publishes what was said and answers with it; of one that
/// goes on it tells the words so far, and clears `busy`.
fn recognize(
    transcriber: &Transcriber,
    vad: &VadSettings,
    transcripts: &r2r::Publisher<LiveSpeech>,
    (queue, busy): (&mpsc::Receiver<Job>, &AtomicBool),
    logger: &str,
) {
    for job in queue {
        let Some(done) = job.done else {
            if let Ok(Some(said)) = heard(transcriber, vad, &job.samples, job.rate) {
                let message = LiveSpeech {
                    header: job.header,
                    incremental: said.text,
                    locale: said.lang,
                    ..LiveSpeech::default()
                };
                if let Err(e) = transcripts.publish(&message) {
                    r2r::log_warn!(logger, "the words so far were not published: {e}");
                }
            }
            busy.store(false, Ordering::Relaxed);
            continue;
        };
        let reply = match heard(transcriber, vad, &job.samples, job.rate) {
            Ok(Some(said)) => {
                r2r::log_info!(logger, "heard: {}", said.text);
                let message = LiveSpeech {
                    header: job.header,
                    final_: said.text.clone(),
                    locale: said.lang,
                    ..LiveSpeech::default()
                };
                match transcripts.publish(&message) {
                    Ok(()) => (true, said.text),
                    Err(e) => (false, format!("the transcript was not published: {e}")),
                }
            }
            Ok(None) => (false, "no speech heard".to_owned()),
            Err(e) => {
                r2r::log_error!(logger, "{e}");
                (false, e.to_string())
            }
        };
        // The answering task holds the receiver until this arrives.
        let _ = done.send(reply);
    }
}

/// What was said in an utterance, `None` when it held no speech.
fn heard(
    transcriber: &Transcriber,
    vad: &VadSettings,
    samples: &[f32],
    rate: u32,
) -> Result<Option<Transcript>, VoiceError> {
    let at_model_rate = nervros_voice::to_model_rate(samples, rate)?;
    let voiced = nervros_voice::speech_only(vad, &at_model_rate)?;
    if voiced.is_empty() {
        return Ok(None);
    }
    let said = transcriber.transcribe(&voiced, SAMPLE_RATE);
    Ok(Some(said).filter(|s| !s.text.is_empty()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `n` frames of one 16-bit sample value, in `channels` channels.
    fn pcm(n: usize, channels: usize, value: i16) -> Vec<u8> {
        value.to_le_bytes().repeat(n * channels)
    }

    #[test]
    fn audio_info_of_wave_s16le_is_read_and_other_audio_refused() {
        assert_eq!(
            Layout::from_info("wave", "S16LE", 2, 48_000),
            Ok(Layout {
                channels: 2,
                rate: 48_000
            })
        );
        assert_eq!(Layout::from_info("", "", 1, 16_000), Ok(Layout::default()));
        assert!(Layout::from_info("mp3", "S16LE", 1, 16_000).is_err());
        assert!(Layout::from_info("wave", "F32LE", 1, 16_000).is_err());
        assert!(Layout::from_info("wave", "S16LE", 0, 16_000).is_err());
        assert!(Layout::from_info("wave", "S16LE", 1, 0).is_err());
    }

    #[test]
    fn an_utterance_begins_with_the_moment_before_the_press() {
        let mut r = Recorder::default();
        // A second of silence while idle keeps only the last 0.3 s.
        r.hear(&pcm(16_000, 1, 0));
        r.start();
        r.hear(&pcm(1_600, 1, 16_384));
        let (samples, rate) = r.stop().expect("started").expect("readable");
        assert_eq!(rate, 16_000);
        assert_eq!(samples.len(), 4_800 + 1_600);
        assert!(samples[..4_800].iter().all(|s| *s == 0.0));
        assert!(
            samples[4_800..]
                .iter()
                .all(|s| (*s - 0.5).abs() < f32::EPSILON)
        );
        assert!(r.stop().is_none(), "a second stop has nothing to end");
    }

    #[test]
    fn an_utterance_is_capped_and_mixed_down() {
        let mut r = Recorder::default();
        r.set_layout(Layout::from_info("wave", "S16LE", 2, 8_000));
        r.start();
        for _ in 0..40 {
            r.hear(&pcm(8_000, 2, 1_000));
        }
        let (samples, rate) = r.stop().expect("started").expect("readable");
        assert_eq!(rate, 8_000);
        assert_eq!(samples.len(), 8_000 * 30, "30 s kept of 40");
    }

    #[test]
    fn unreadable_audio_says_why() {
        let mut r = Recorder::default();
        r.set_layout(Layout::from_info("mp3", "S16LE", 1, 16_000));
        r.start();
        r.hear(&pcm(1_000, 1, 1));
        let why = r.stop().expect("started").expect_err("unreadable");
        assert!(why.contains("mp3"), "{why}");
    }

    #[test]
    fn a_new_layout_drops_what_was_kept() {
        let mut r = Recorder::default();
        r.start();
        r.hear(&pcm(1_000, 1, 1));
        r.set_layout(Layout::from_info("wave", "S16LE", 1, 48_000));
        let (samples, rate) = r.stop().expect("started").expect("readable");
        assert!(samples.is_empty());
        assert_eq!(rate, 48_000);
    }

    #[test]
    fn listen_answers_at_once_or_hands_the_utterance_on() {
        let (jobs, queue) = mpsc::channel();
        let mut r = Recorder::default();
        let header = Header::default();
        assert!(matches!(
            listen(false, &mut r, header.clone(), &jobs),
            Answer::Now(false, m) if m == "not listening"
        ));
        assert!(matches!(
            listen(true, &mut r, header.clone(), &jobs),
            Answer::Now(true, _)
        ));
        assert!(matches!(
            listen(false, &mut r, header.clone(), &jobs),
            Answer::Now(false, m) if m.contains("no audio came")
        ));
        listen(true, &mut r, header.clone(), &jobs);
        r.hear(&pcm(1_600, 1, 100));
        let Answer::Later(_reply) = listen(false, &mut r, header.clone(), &jobs) else {
            panic!("an utterance goes to the recognizer");
        };
        let job = queue.try_recv().expect("a job");
        assert_eq!((job.samples.len(), job.rate), (1_600, 16_000));
        drop(queue);
        listen(true, &mut r, header.clone(), &jobs);
        r.hear(&pcm(1_600, 1, 100));
        assert!(matches!(
            listen(false, &mut r, header, &jobs),
            Answer::Now(false, m) if m.contains("stopped")
        ));
    }

    #[test]
    fn a_home_path_is_expanded() {
        let home = std::env::var_os("HOME").expect("HOME");
        assert_eq!(expand_home("~/x"), Path::new(&home).join("x"));
        assert_eq!(expand_home("/x/~/y"), PathBuf::from("/x/~/y"));
    }
}
