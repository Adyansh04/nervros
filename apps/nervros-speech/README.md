# nervros-speech

Push-to-talk speech to text as a ROS 2 node, for any microphone on the graph. While its listen
service is on it keeps what the microphone hears; switched off, it publishes the words on
`speech/transcript`. The window's **Talk** button switches it (the profile's
[`[voice]`](../../docs/profile.md#voice) section).

It understands the 25 European languages of NVIDIA's Parakeet-TDT-0.6B-v3, English and German
among them, on the CPU: a 5 s sentence takes about 0.1 s on four threads. It is Rust like the rest
of NervROS and runs the model in its own process through sherpa-onnx's crate, with no Python and
no server beside it.

## Running it

From the repository root:

```bash
./scripts/speech-models.sh               # once: the models into ~/.cache/nervros/speech
source scripts/ros-env.sh
cargo run -p nervros-speech
```

The first build downloads sherpa-onnx's prebuilt static library from its GitHub releases;
`SHERPA_ONNX_ARCHIVE_DIR` points it at a downloaded copy for a build offline.

Any node that publishes the microphone as below is a source. `audio_capture` from
[audio_common](https://github.com/ros-drivers/audio_common) covers a laptop microphone, a headset
and a USB microphone array (`sudo apt install ros-lyrical-audio-capture`):

```bash
ros2 run audio_capture audio_capture_node --ros-args -p format:=wave \
  -r audio_stamped:=/audio/raw -r audio_info:=/audio/info
```

It records the system's default input; `-p device:=hw:1,0` takes another ALSA device
(`arecord -l` lists them). A robot's own microphone needs a node that publishes it the same way.

## Topics and services

| Name | Type | What |
|---|---|---|
| `audio/raw` (in) | `audio_common_msgs/msg/AudioDataStamped` | The microphone: signed 16-bit little-endian PCM, channels interleaved. Subscribed best effort, so a reliable source is heard too. |
| `audio/info` (in) | `audio_common_msgs/msg/AudioInfo` | The source's channels and rate, latched; without it, mono at 16 kHz. Channels are mixed down and the rate brought to 16 kHz. |
| `~/listen` | `std_srvs/srv/SetBool` | `true` starts an utterance, with the 0.3 s before it. `false` ends it and answers once it is transcribed: `success` with the words, or not and why (no speech heard, no audio came). |
| `speech/transcript` (out) | `hri_msgs/msg/LiveSpeech` | The words in `final`, stamped with the utterance's last audio. `confidence` stays 0: Parakeet gives none. |

An utterance is cut at 30 s. Silero VAD removes silence and noise before the recognizer, so a press
with no speech in it gives no words.

## Parameters

[`config/speech.yaml`](config/speech.yaml) holds them, passed with
`--ros-args --params-file apps/nervros-speech/config/speech.yaml`: `model_dir` and `vad_model`
(where `speech-models.sh` puts the models), `threads` (4) and `vad_threshold` (0.5; raise it in a
loud room).

## Tests

```bash
cargo test -p nervros-speech -p nervros-voice
```

With `NERVROS_STT_MODEL` (the Parakeet folder) and `NERVROS_VAD_MODEL` (`silero_vad.onnx`) set, the
tests also run the models, and `tests/listen.rs` starts the node on the live graph and plays it a
German recording.

## Credits

- [Parakeet-TDT-0.6B-v3](https://huggingface.co/nvidia/parakeet-tdt-0.6b-v3) by NVIDIA, in the int8
  export of [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx/releases/tag/asr-models).
- [Silero VAD](https://github.com/snakers4/silero-vad).
- [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx), its Rust crate.
- [audio_common](https://github.com/ros-drivers/audio_common) for the message types and
  `audio_capture`, and [ROS4HRI](https://github.com/ros4hri/hri_msgs) for `LiveSpeech`.
