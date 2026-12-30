//! The Library tab's taught skills: each skill the agent taught the robot, whether it has proven
//! itself yet, what it was taught for, and a way to forget it.

use nervros_core::memory::worth::{Kind, Trials};
use nervros_core::mission::catalog::Catalog;
use nervros_core::session::Command;
use rerun::external::egui;
use serde_json::json;

use crate::chat::Action;
use crate::kit::{self, Group, Tile, Tone};
use crate::{icons, worth};

/// The taught skills, when the robot's executor takes taught skills, with what `trials` showed of
/// them.
pub fn show(ui: &mut egui::Ui, catalog: &Catalog, trials: &Trials, actions: &mut Vec<Action>) {
    if catalog.learnable.is_none() {
        return;
    }
    let taught: Vec<_> = catalog
        .skills
        .iter()
        .filter(|s| !s.learned.is_empty())
        .collect();
    let group = Group::new(&icons::TAUGHT, Tone::Good, "Taught skills").count(taught.len());
    group.show(ui, |ui| {
        if taught.is_empty() {
            kit::empty(
                ui,
                "None yet: ask for something no skill does, such as \"point at the red mug\", and \
                 the agent can teach the robot a skill for it.",
            );
            return;
        }
        let tiles: Vec<Tile<'_>> = taught
            .iter()
            .map(|skill| {
                // A draft may have been tried and failed: it is kept only once a mission with it
                // works.
                let draft = skill.learned == "draft";
                let tried = worth::of(trials, Kind::Skill, &skill.name, skill.taught_s);
                let (tone, word) = match &tried {
                    Some(w) => (w.tone, w.word),
                    None if draft => (Tone::Plain, "not kept yet"),
                    None => (Tone::Good, "kept"),
                };
                let mut facts = vec![("Does", skill.description.clone())];
                if !skill.taught_for.is_empty() {
                    facts.push(("Taught for", format!("\"{}\"", skill.taught_for)));
                }
                if let Some(w) = tried {
                    facts.push(("Tried", w.said));
                }
                Tile {
                    name: &skill.name,
                    colour: Some(tone.colour()),
                    kind: word,
                    about: skill.taught_for.clone(),
                    facts,
                    actions: vec![(
                        "Forget",
                        "You approve it before the robot forgets the skill",
                    )],
                    ..Tile::default()
                }
            })
            .collect();
        if let Some((n, _)) = kit::tiles(ui, "taught", &tiles) {
            actions.push(Action::Send(Command::Run {
                tool: "teach_skill".to_owned(),
                args: json!({"action": "forget", "name": taught[n].name}),
            }));
        }
    });
}

#[cfg(test)]
mod tests {
    use nervros_core::memory::Store;
    use nervros_core::memory::worth::{Gain, Side, Worth};

    use super::*;
    use crate::theme;

    #[test]
    fn snapshot_taught() {
        let catalog = Catalog::parse(
            r#"{"catalog_version": "v1", "skills": [
              {"name": "GoToTarget", "max_duration_s": 120, "template": ""},
              {"name": "PointAt", "description": "Points a hand at an object.", "max_duration_s": 30,
               "template": "", "learned": "kept", "taught_for": "point at the red mug"},
              {"name": "WaveHello", "description": "Waves the right hand.", "max_duration_s": 20,
               "template": "", "learned": "draft", "taught_for": "wave at me"}],
             "learnable": {"leaves": {}, "max_duration_s": 300, "max_nodes": 40}}"#,
        )
        .unwrap();
        let trials = Trials::new(Store::in_memory().unwrap()).unwrap();
        for (name, with, gain) in [
            ("PointAt", 15, Gain::Helps),
            ("WaveHello", 9, Gain::NotShown),
        ] {
            let side = |done, seconds| Side {
                done,
                tried: 15,
                seconds,
            };
            let worth = Worth {
                kind: Kind::Skill,
                name: name.to_owned(),
                at: 1.0,
                model: "claude-haiku".to_owned(),
                suite: "pointing".to_owned(),
                with: side(with, 31.0),
                without: side(8, 74.0),
                gain,
            };
            trials.keep(&worth).unwrap();
        }
        let mut harness = crate::testkit::harness(egui::vec2(380.0, 300.0), move |ui| {
                egui::Frame::new()
                    .fill(theme::pan())
                    .inner_margin(egui::Margin::same(12))
                    .show(ui, |ui| show(ui, &catalog, &trials, &mut Vec::new()));
            });
        harness.run_steps(2);
        harness.fit_contents();
        crate::testkit::compare(
            &mut harness,
            "taught",
            &egui_kittest::SnapshotOptions::new(),
        );
    }
}
