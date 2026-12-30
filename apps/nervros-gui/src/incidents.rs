//! The Doctor tab's incidents: what went wrong lately, each with its likely causes, what they rest
//! on and the fix, what was ruled out and the minutes before it; and a check of the robot now.

use nervros_core::incident::Incident;
use nervros_core::session::Command;
use rerun::external::egui::{self, RichText};

use crate::chat::Action;
use crate::kit::{self, Boxed, Group, Head, Lead, Row, Tone};
use crate::{icons, theme};

/// Incidents listed, the newest.
const SHOWN: usize = 12;
/// Timeline lines shown under an incident, the newest.
const TIMELINE: usize = 12;

/// The incidents, newest first. Returns whether "Check now" was clicked; `checking` shows that a
/// check runs.
pub fn show(
    ui: &mut egui::Ui,
    incidents: &[Incident],
    now_s: f64,
    checking: bool,
    actions: &mut Vec<Action>,
) -> bool {
    let mut group =
        Group::new(&icons::DOCTOR, Tone::Bad, "Incidents").count(incidents.len().min(SHOWN));
    if !checking {
        let about = "Runs every known check on the robot as it is, and keeps what it finds";
        group = group.action("Check now", about, false);
    }
    group.show(ui, |ui| {
        if checking {
            ui.horizontal(|ui| {
                crate::chat::spinner(ui);
                ui.label("Checking the robot");
            });
        }
        if incidents.is_empty() {
            kit::empty(
                ui,
                "None yet. A failed mission, a watched topic going quiet, a node stopping or a \
                 burst of errors opens one: the robot's last minutes, checked against what is \
                 known to go wrong on it.",
            );
        }
        for (n, incident) in incidents.iter().rev().take(SHOWN).enumerate() {
            row(ui, incident, now_s, n == 0, actions);
        }
    })
}

fn row(
    ui: &mut egui::Ui,
    incident: &Incident,
    now_s: f64,
    newest: bool,
    actions: &mut Vec<Action>,
) {
    let ago = nervros_core::ago(now_s - incident.opened_s);
    let (tone, cause) = match incident.causes.first() {
        Some(c) => (Tone::Warn, c.title.clone()),
        None => (Tone::Plain, "No known cause matched".to_owned()),
    };
    let mut incident_box =
        Boxed::new(("incident", &incident.id), tone, &icons::WARN, &cause).head(|h| {
            h.about(&incident.trigger)
                .right(ago)
                .chip(&incident.id, tone)
        });
    // The newest opens by itself, as what the operator came to read; a toggle of theirs stays.
    if !newest {
        incident_box = incident_box.folded();
    }
    incident_box.show(ui, |b| {
        b.body(|ui| {
            for c in &incident.causes {
                let mut facts = vec![
                    ("Likely cause", c.title.clone()),
                    ("Seen", c.verdict.clone()),
                ];
                facts.extend(c.evidence.iter().map(|e| ("", e.clone())));
                facts.push(("Fix", c.fix.clone()));
                kit::well(ui, |ui| kit::facts(ui, &facts));
            }
            if !incident.ruled_out.is_empty() {
                let titles: Vec<&str> = incident
                    .ruled_out
                    .iter()
                    .map(|v| v.title.as_str())
                    .collect();
                let text = format!("Ruled out: {}", titles.join(", "));
                ui.label(RichText::new(text).size(12.5).color(theme::dim()))
                    .on_hover_text(
                        incident
                            .ruled_out
                            .iter()
                            .map(|v| format!("{}: {}", v.title, v.evidence.join("; ")))
                            .collect::<Vec<_>>()
                            .join("\n"),
                    );
            }
            if !incident.timeline.is_empty() {
                let skip = incident.timeline.len().saturating_sub(TIMELINE);
                let head = Head::new(Lead::None, "The minutes before").size(13.0);
                let id = ("before", &incident.id);
                kit::fold(ui, id, head, Row::Own(None), newest, |ui| {
                    ui.spacing_mut().item_spacing.y = 4.0;
                    for line in &incident.timeline[skip..] {
                        let line = RichText::new(line).monospace().size(12.0);
                        ui.add(egui::Label::new(line.color(theme::dim())).wrap());
                    }
                });
            }
        });
        b.foot(|ui| {
            if ui
                .add(kit::quiet("Ask the agent"))
                .on_hover_text("The agent explains it from the evidence, in the chat")
                .clicked()
            {
                actions.push(Action::Send(Command::Begin(format!(
                    "Explain incident {}: what went wrong, and what should I do?",
                    incident.id
                ))));
            }
        });
    });
}

#[cfg(test)]
mod tests {
    use nervros_core::incident::{Kind, Verdict};

    use super::*;

    #[test]
    fn snapshot_incidents() {
        let verdict = |title: &str, evidence: &str| Verdict {
            playbook: title.to_lowercase(),
            title: title.to_owned(),
            verdict: "AMCL settled far from where the robot stands, so every walk ends somewhere \
                      else."
                .to_owned(),
            fix: "Set the robot's pose again (2D Pose Estimate), or restart the stack.".to_owned(),
            procedure: String::new(),
            evidence: vec![evidence.to_owned()],
        };
        let incidents = vec![
            Incident {
                id: "i1".into(),
                opened_s: 400.0,
                kind: Kind::TopicSilent,
                trigger: "head camera (/head_camera/color/image_raw) went quiet".into(),
                mission: String::new(),
                causes: Vec::new(),
                ruled_out: vec![verdict("Stale shared memory", "head camera: 0.0 Hz")],
                unchecked: Vec::new(),
                timeline: vec!["4 s before: head camera went quiet: 0.0 Hz, from 15.0 Hz".into()],
            },
            Incident {
                id: "i2".into(),
                opened_s: 880.0,
                kind: Kind::MissionFailed,
                trigger: "mission m7 ended, failure at s1: the goal was aborted".into(),
                mission: "m7".into(),
                causes: vec![verdict(
                    "The robot is lost on the map",
                    "map to pelvis: 1.24 m and 91 degrees from /g1_sensor_relay/base_state",
                )],
                ruled_out: vec![verdict("The robot fell", "tilt_deg is 2.1")],
                unchecked: Vec::new(),
                timeline: vec![
                    "48 s before: mission m7 started".into(),
                    "20 s before: WARN controller_server: Failed to make progress (x3)".into(),
                    "2 s before: mission m7 ended, failure at s1: the goal was aborted".into(),
                ],
            },
        ];
        let mut harness = crate::testkit::harness(egui::vec2(420.0, 600.0), move |ui| {
            egui::Frame::new()
                .fill(theme::pan())
                .inner_margin(egui::Margin::same(12))
                .show(ui, |ui| {
                    show(ui, &incidents, 1000.0, false, &mut Vec::new())
                });
        });
        harness.run_steps(3);
        harness.fit_contents();
        crate::testkit::compare(
            &mut harness,
            "incidents",
            &egui_kittest::SnapshotOptions::new(),
        );
    }
}
