//! The Library tab's programs: those running, each with Stop, and those kept by name, to run
//! again or forget.

use nervros_core::job::{JobKind, JobState, Jobs};
use nervros_core::memory::worth::{Kind, Trials};
use nervros_core::program::Store;
use nervros_core::session::Command;
use rerun::external::egui;
use serde_json::json;

use crate::chat::Action;
use crate::kit::{self, Group, Tile, Tone};
use crate::{icons, worth};

/// "never run", "ran once", "ran 3 times".
pub fn times(runs: u32) -> String {
    match runs {
        0 => "never run".to_owned(),
        1 => "ran once".to_owned(),
        n => format!("ran {n} times"),
    }
}

/// The running and kept programs, with what `trials` showed of those kept.
pub fn show(
    ui: &mut egui::Ui,
    store: &Store,
    trials: &Trials,
    jobs: &Jobs,
    actions: &mut Vec<Action>,
) {
    let running: Vec<_> = jobs
        .list()
        .into_iter()
        .filter(|j| j.kind == JobKind::Program && j.state == JobState::Running)
        .collect();
    let kept = store.list();
    let group =
        Group::new(&icons::PROGRAM, Tone::Mind, "Programs").count(running.len() + kept.len());
    group.show(ui, |ui| {
        if kept.is_empty() && running.is_empty() {
            kit::empty(
                ui,
                "None yet: ask for something that takes counting or a loop, such as \"count the \
                 mugs in every room\", and keep the program that did it by name.",
            );
            return;
        }
        let mut tiles: Vec<Tile<'_>> = running
            .iter()
            .map(|job| Tile {
                name: &job.name,
                colour: Some(Tone::Info.colour()),
                kind: "running",
                about: job.id.clone(),
                facts: vec![("It may", job.allows.clone())],
                actions: vec![("Stop", "End this job")],
                ..Tile::default()
            })
            .collect();
        tiles.extend(kept.iter().map(|program| {
            let lines = program
                .source
                .lines()
                .filter(|l| !l.trim().is_empty())
                .count();
            let tried = worth::of(trials, Kind::Program, &program.name, program.saved_s);
            Tile {
                name: &program.name,
                colour: Some(tried.as_ref().map_or(Tone::Mind, |w| w.tone).colour()),
                kind: tried.as_ref().map_or("", |w| w.word),
                about: format!(
                    "{lines} line{}, at most {} min, {}",
                    if lines == 1 { "" } else { "s" },
                    program.max_minutes,
                    times(program.runs)
                ),
                facts: tried.map(|w| ("Tried", w.said)).into_iter().collect(),
                code: &program.source,
                actions: vec![
                    (
                        "Run",
                        "You approve it, with what it may run, before it starts",
                    ),
                    ("Forget", "Ask to forget it"),
                ],
                ..Tile::default()
            }
        }));
        let Some((n, button)) = kit::tiles(ui, "programs", &tiles) else {
            return;
        };
        if let Some(job) = running.get(n) {
            actions.push(Action::StopJob(job.id.clone()));
        } else if let Some(program) = kept.get(n - running.len()) {
            // As the operator's call, so the guard and the log see it as any other.
            let action = if button == 0 { "run" } else { "forget" };
            actions.push(Action::Send(Command::Run {
                tool: "program".to_owned(),
                args: json!({"action": action, "name": program.name}),
            }));
        }
    });
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use nervros_core::guard::{Guard, Policy};
    use nervros_core::job::{Approval, Envelope};
    use nervros_core::program::Saved;

    use super::*;
    use crate::theme;

    #[test]
    fn snapshot_programs() {
        let runtime = tokio::runtime::Runtime::new().unwrap();
        let _inside = runtime.enter();
        let jobs = Jobs::new(Arc::new(Guard::new(Policy::default())));
        let approval = Approval {
            envelope: Envelope::new(["GoToPlace".to_owned(), "FindInView".to_owned()], 10),
            moves: true,
            text: "may move the base (GoToPlace) and look (FindInView), for at most 10 min"
                .to_owned(),
        };
        jobs.spawn(
            JobKind::Program,
            "look for a tray in each room",
            approval,
            |ctx| async move {
                ctx.until_stopped().await;
                Ok(String::new())
            },
        )
        .unwrap();
        let store = Store::open(None);
        store
            .save(Saved {
                name: "count chairs".to_owned(),
                source: "let n = #{};\nfor r in rooms() { n[r.name] = objects(\"chair\", r.id).len(); }\nn"
                    .to_owned(),
                max_minutes: 10,
                saved_s: 0.0,
                runs: 3,
            })
            .unwrap();
        let trials = Trials::new(nervros_core::memory::Store::in_memory().unwrap()).unwrap();
        let mut harness = crate::testkit::harness(egui::vec2(380.0, 300.0), move |ui| {
            egui::Frame::new()
                .fill(theme::pan())
                .inner_margin(egui::Margin::same(12))
                .show(ui, |ui| show(ui, &store, &trials, &jobs, &mut Vec::new()));
        });
        harness.run_steps(2);
        harness.fit_contents();
        crate::testkit::compare(
            &mut harness,
            "programs",
            &egui_kittest::SnapshotOptions::new(),
        );
    }
}
