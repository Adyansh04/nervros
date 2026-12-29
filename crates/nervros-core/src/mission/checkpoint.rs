//! Whether each step of a running mission did its work, judged as the step ends.
//!
//! A skill's success says that its goal was reached, not that the world agrees: a hand closes on
//! nothing, and a cup misses the table. After a step that should leave something behind, the tree
//! waits at a `Checkpoint` (`super::plan` puts it there), and what is asked here is whether it did.
//! What holds goes on, what plainly does not ends the mission there, for the model to plan the rest,
//! and what nobody can tell goes on and is said.

use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::{Map, Value, json};

use super::check::{self, Judged, Work};
use super::plan::{CHECKPOINT_NAME, PlannedStep};
use super::{Missions, SERVICE_TIMEOUT};

pub(super) const CHECKPOINT: &str = "nervros_interfaces/srv/Checkpoint";
/// How long a verdict waits for a camera to see what a step put down, and how often it looks.
/// Well within the executor's own wait for the answer.
const LOOK_AGAIN: Duration = Duration::from_secs(3);
const LOOK_EVERY: Duration = Duration::from_millis(250);

/// The step a tree node called `name` judges, when it is a checkpoint.
pub(super) fn judged_by(name: &str) -> Option<&str> {
    name.strip_prefix(CHECKPOINT_NAME)
}

impl Missions {
    /// Judges `step` of mission `id`, which began at `since_s` on the robot's clock, by what the
    /// steps so far handed on, and answers the checkpoint that waits for it. A walk has not done its
    /// work when the step that uses a hand from there, `next`, does not get to its thing.
    pub(super) async fn answer_checkpoint(
        self: Arc<Self>,
        id: String,
        (step, next): (PlannedStep, Option<PlannedStep>),
        outputs: Map<String, Value>,
        since_s: f64,
    ) -> (String, Judged) {
        let mut judged = self.judge_work(&step, &outputs, since_s).await;
        if let (Work::Done, Some(next)) = (judged.work, &next)
            && let Some(why) = self.out_of_reach_here(next).await
        {
            judged.work = Work::NotDone;
            judged.detail = why;
        }
        let request = json!({
            "mission_id": id,
            "step_id": step.id,
            "verdict": match judged.work {
                Work::Done => 0,
                Work::NotDone => 1,
                Work::Unknown => 2,
            },
            "reason": format!("it reported success, but {}", judged.detail),
        });
        let service = self.config.checkpoint.as_deref().unwrap_or_default();
        match self
            .robot
            .call(service, CHECKPOINT, request, SERVICE_TIMEOUT)
            .await
        {
            Ok(r) if r["ok"].as_bool() == Some(true) => {}
            Ok(r) => tracing::warn!(
                step = %step.id,
                why = %r["message"],
                "the checkpoint did not take its answer"
            ),
            Err(e) => tracing::warn!(step = %step.id, error = %e, "a checkpoint was not answered"),
        }
        (step.id, judged)
    }

    /// Whether `step` did its work. What it put down is there once a camera has seen it, which can
    /// take a moment.
    async fn judge_work(
        &self,
        step: &PlannedStep,
        outputs: &Map<String, Value>,
        since_s: f64,
    ) -> Judged {
        let until = Instant::now() + LOOK_AGAIN;
        loop {
            let seen = self.observe_for(&step.expect).await;
            let judged = check::judge(&step.expect, outputs, &seen, since_s);
            if !judged.unseen || Instant::now() >= until {
                return judged;
            }
            tokio::time::sleep(LOOK_EVERY).await;
        }
    }
}
