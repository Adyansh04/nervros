//! The talk button: hold it, or Ctrl+M, to speak to the robot; what its speech node heard is sent
//! as the operator's message.

use std::sync::{Arc, Mutex};

use nervros_core::profile::Profile;
use nervros_core::voice::Voice;
use nervros_ros::{RobotPort, lock};
use rerun::external::egui;
use tokio::sync::watch;

/// Where push-to-talk is.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Phase {
    /// Waiting for a press.
    #[default]
    Idle,
    /// The speech node listens while the button is held.
    Listening,
    /// Released: the node turns what it heard into words.
    Hearing,
}

#[derive(Debug, Default)]
struct State {
    phase: Phase,
    /// What is being said, as far as the node has it.
    so_far: String,
    /// Words heard and not yet sent.
    heard: Option<String>,
    /// Why the last press heard nothing, until it is shown.
    note: Option<String>,
}

/// Push-to-talk through the speech node the profile's `[voice]` names.
pub struct Talk {
    voice: Arc<Voice>,
    runtime: tokio::runtime::Handle,
    state: Arc<Mutex<State>>,
    /// Ends the press in flight: its task waits on it before it switches listening off.
    release: Option<watch::Sender<bool>>,
}

impl Talk {
    /// When the profile names a speech node.
    pub fn new(
        profile: &Profile,
        robot: Arc<dyn RobotPort>,
        runtime: tokio::runtime::Handle,
    ) -> Option<Self> {
        let config = profile.voice.clone()?;
        Some(Self {
            voice: Arc::new(Voice::new(robot, config)),
            runtime,
            state: Arc::default(),
            release: None,
        })
    }

    /// Where push-to-talk is now.
    pub fn phase(&self) -> Phase {
        lock(&self.state).phase
    }

    /// What is being said, as far as the node has it; empty while nobody speaks.
    pub fn so_far(&self) -> String {
        lock(&self.state).so_far.clone()
    }

    /// Follows the button and the key, `held` this frame: a press starts listening and its release
    /// ends it. Returns words heard, to send, or why nothing was heard, to show.
    pub fn follow(&mut self, ctx: &egui::Context, held: bool) -> Option<Result<String, String>> {
        match (held, self.release.is_some()) {
            (true, false) if self.phase() == Phase::Idle => self.press(ctx),
            (false, true) => {
                if let Some(release) = self.release.take() {
                    // A press whose task already ended has no one to tell.
                    let _ = release.send(false);
                }
            }
            _ => {}
        }
        let mut state = lock(&self.state);
        if let Some(words) = state.heard.take() {
            return Some(Ok(words));
        }
        state.note.take().map(Err)
    }

    fn press(&mut self, ctx: &egui::Context) {
        let (release, mut released) = watch::channel(true);
        self.release = Some(release);
        lock(&self.state).phase = Phase::Listening;
        ctx.request_repaint();
        let (voice, state, ctx) = (
            Arc::clone(&self.voice),
            Arc::clone(&self.state),
            ctx.clone(),
        );
        // Detached: it ends at the release (or when the window drops the sender), and the
        // node's calls bound each step.
        self.runtime.spawn(async move {
            let heard = async {
                voice.listen().await?;
                loop {
                    tokio::select! {
                        _ = released.wait_for(|held| !held) => break,
                        words = voice.so_far() => {
                            lock(&state).so_far = words;
                            ctx.request_repaint();
                        }
                    }
                }
                lock(&state).phase = Phase::Hearing;
                ctx.request_repaint();
                voice.hear().await
            }
            .await;
            let mut s = lock(&state);
            s.phase = Phase::Idle;
            s.so_far.clear();
            match heard {
                Ok(words) => s.heard = Some(words),
                Err(e) => s.note = Some(e.to_string()),
            }
            ctx.request_repaint();
        });
    }
}

/// Ctrl+M held: the talk key, wherever the keyboard is.
pub fn key_held(ctx: &egui::Context) -> bool {
    ctx.input(|i| i.modifiers.command && !i.modifiers.shift && i.key_down(egui::Key::M))
}
