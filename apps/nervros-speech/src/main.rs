//! `nervros-speech`: push-to-talk speech to text as a ROS 2 node (see the README).

fn main() -> anyhow::Result<()> {
    // A thread that crashed ends the node, rather than leave it listening to nothing.
    let report = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        report(info);
        std::process::abort();
    }));
    nervros_speech::run()
}
