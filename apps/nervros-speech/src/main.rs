//! `nervros-speech`: push-to-talk speech to text as a ROS 2 node (see the README).

fn main() -> anyhow::Result<()> {
    nervros_speech::run()
}
