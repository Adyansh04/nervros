//! The node on a live graph: a recording played on `audio/raw` while `~/listen` is on comes back
//! as words, in the answer and on `speech/transcript`.
//!
//! Needs the models: `NERVROS_STT_MODEL` (the Parakeet folder, with its `test_wavs`) and
//! `NERVROS_VAD_MODEL` (`silero_vad.onnx`). Skipped without them.

use std::process::Child;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use futures::StreamExt as _;
use r2r::QosProfile;
use r2r::audio_common_msgs::msg::{AudioData, AudioDataStamped, AudioInfo};
use r2r::hri_msgs::msg::LiveSpeech;
use r2r::std_srvs::srv::SetBool;
use tokio::time::timeout;

/// Ends the node however the test ends.
struct Running(Child);

impl Drop for Running {
    fn drop(&mut self) {
        // Already gone is as good as ended.
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "a sample in [-1, 1] scaled into i16's range"
)]
fn to_s16le(samples: &[f32]) -> Vec<u8> {
    samples
        .iter()
        .flat_map(|s| ((s.clamp(-1.0, 1.0) * 32_767.0).round() as i16).to_le_bytes())
        .collect()
}

#[tokio::test]
async fn a_recording_played_while_listening_is_transcribed() {
    let (Ok(model), Ok(vad)) = (
        std::env::var("NERVROS_STT_MODEL"),
        std::env::var("NERVROS_VAD_MODEL"),
    ) else {
        return;
    };
    // At its own 22.05 kHz, so the node resamples it.
    let wave = sherpa_onnx::Wave::read(&format!("{model}/test_wavs/de.wav")).expect("de.wav");
    let rate = u32::try_from(wave.sample_rate()).expect("a positive rate");
    let pcm = to_s16le(wave.samples());
    // A namespace of its own, so another graph's speech node is never the one answering.
    let ns = format!("/speech_test_{}", std::process::id());
    let _node = Running(
        std::process::Command::new(env!("CARGO_BIN_EXE_nervros-speech"))
            .args(["--ros-args", "-r", &format!("__ns:={ns}")])
            .args(["-p", &format!("model_dir:={model}")])
            .args(["-p", &format!("vad_model:={vad}")])
            .spawn()
            .expect("start the node"),
    );
    let mut test =
        r2r::Node::create(r2r::Context::create().expect("context"), "test", &ns).expect("node");
    let audio = test
        .create_publisher::<AudioDataStamped>("audio/raw", QosProfile::default())
        .expect("audio publisher");
    let info = test
        .create_publisher::<AudioInfo>(
            "audio/info",
            QosProfile::default()
                .keep_last(1)
                .reliable()
                .transient_local(),
        )
        .expect("info publisher");
    let listen = test
        .create_client::<SetBool::Service>("speech/listen", QosProfile::services_default())
        .expect("client");
    let mut transcripts = test
        .subscribe::<LiveSpeech>("speech/transcript", QosProfile::default())
        .expect("subscription");
    let available = r2r::Node::is_available(&listen).expect("availability");
    let hears = audio
        .wait_for_inter_process_subscribers()
        .expect("subscribers");
    let stop = Arc::new(AtomicBool::new(false));
    let spinner = {
        let stop = Arc::clone(&stop);
        std::thread::spawn(move || {
            while !stop.load(Ordering::Relaxed) {
                test.spin_once(Duration::from_millis(5));
            }
        })
    };
    let wait = Duration::from_mins(1);
    timeout(wait, available)
        .await
        .expect("the node offers listen")
        .expect("listen");
    timeout(wait, hears)
        .await
        .expect("the node hears audio/raw")
        .expect("audio/raw");
    info.publish(&AudioInfo {
        channels: 1,
        sample_rate: rate,
        sample_format: "S16LE".to_owned(),
        coding_format: "wave".to_owned(),
        ..AudioInfo::default()
    })
    .expect("publish info");
    // The layout must land before the utterance starts: a new one drops what was kept.
    tokio::time::sleep(Duration::from_secs(1)).await;
    let switch = |data: bool| listen.request(&SetBool::Request { data }).expect("request");
    let on = timeout(wait, switch(true))
        .await
        .expect("answered")
        .expect("reply");
    assert!(on.success, "{}", on.message);
    // 20 ms chunks, four times faster than spoken.
    for chunk in pcm.chunks(2 * usize::try_from(rate / 50).expect("chunk")) {
        let message = AudioDataStamped {
            audio: AudioData {
                data: chunk.to_vec(),
            },
            ..AudioDataStamped::default()
        };
        audio.publish(&message).expect("publish audio");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let off = timeout(wait, switch(false))
        .await
        .expect("answered")
        .expect("reply");
    assert!(off.success, "{}", off.message);
    assert!(off.message.contains("Wurst"), "{}", off.message);
    let said = timeout(Duration::from_secs(5), transcripts.next())
        .await
        .expect("a transcript")
        .expect("the stream");
    assert_eq!(said.final_, off.message);
    stop.store(true, Ordering::Relaxed);
    spinner.join().expect("the spinner");
}
