//! A past written for a robot that has none: what it remembers when an eval asks it, given as
//! what happened and how long ago.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use super::journal::{Entry, Stand, Who};
use super::{Kept, Note, clock};
use crate::incident::{Incident, Kind, Store as Incidents};
use crate::mission::ledger::{MissionRecord, StepRecord};
use crate::vision::millis;

/// One thing that happened, some time before now: any of its fields but `ago` may be left out.
#[derive(Debug, Clone, Default, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Past {
    /// How long ago, such as `26h`, `90 min` or `2 days`.
    pub ago: String,
    /// The room the robot stands in from then until another entry says where, by its id.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub room: String,
    /// What the operator said.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub said: String,
    /// What the agent answered.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub answered: String,
    /// What a model saw through the camera `camera`.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub saw: String,
    /// The camera's name, for `saw` and `picture`.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub camera: String,
    /// A frame the camera kept, a JPEG beside the suite.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub picture: Option<PathBuf>,
    /// A mission that ran.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mission: Option<PastMission>,
    /// What an incident was opened for.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub incident: String,
    /// A note the operator had it keep.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub noted: String,
    /// Until when the note holds, seen from then.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub until: String,
    /// The note takes the place of the one before it.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub replaces: bool,
    /// What the world model saw happen to an object: the fields of its `ObjectEvent` but the
    /// stamp. A scripted robot's `[history]` gives it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub event: Option<Value>,
}

/// A mission of the past.
#[derive(Debug, Clone, Default, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PastMission {
    /// What it was for.
    pub intent: String,
    /// How it ended, as the ledger says it: `success`, `failure`, `canceled`.
    pub outcome: String,
    /// Its steps, such as `PickObject(object_id=O12, arm=left)`; the last is the one it failed
    /// at, when it failed.
    #[serde(default)]
    pub steps: Vec<String>,
    /// Why it failed.
    #[serde(default)]
    pub reason: String,
}

impl Past {
    /// How long ago it was, s.
    ///
    /// # Errors
    ///
    /// `ago` is no length of time.
    pub fn ago_s(&self) -> Result<f64, String> {
        clock::seconds_in(&self.ago)
    }
}

/// Writes `past` into the robot's records as if it had lived through it, seen from now; pictures
/// are read from `folder` and kept under `keyframes`.
///
/// # Errors
///
/// An entry cannot be read or written; the text says which.
pub fn write(
    past: &[Past],
    (kept, incidents, keyframes): (&Kept, &Incidents, &Path),
    folder: &Path,
) -> Result<(), String> {
    let now_s = crate::now_s();
    let mut all: Vec<(f64, &Past)> = past
        .iter()
        .map(|p| Ok((now_s - p.ago_s()?, p)))
        .collect::<Result<_, String>>()?;
    all.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut stand: Option<Stand> = None;
    let mut last_note = None;
    for (at_s, p) in all {
        let wrong = |e: &dyn std::fmt::Display| format!("[[past]] {} ago: {e}", p.ago);
        if !p.room.is_empty() {
            if let Some(ended) = stand.take() {
                kept.journal
                    .stood(&Stand {
                        until_s: at_s,
                        ..ended
                    })
                    .map_err(|e| wrong(&e))?;
            }
            stand = Some(Stand {
                since_s: at_s,
                until_s: now_s,
                room: p.room.clone(),
                ..Stand::default()
            });
        }
        let words = [
            (Who::Operator, &p.said),
            (Who::Agent, &p.answered),
            (Who::Camera(p.camera.clone()), &p.saw),
        ];
        for (who, text) in words.into_iter().filter(|(_, text)| !text.is_empty()) {
            let text = text.clone();
            kept.journal
                .write(&Entry { at_s, who, text })
                .map_err(|e| wrong(&e))?;
        }
        if let Some(mission) = &p.mission {
            kept.ledger
                .record(&mission.record(at_s))
                .map_err(|e| wrong(&e))?;
        }
        if !p.incident.is_empty() {
            incidents.add(Incident {
                id: incidents.next_id(),
                opened_s: at_s,
                kind: Kind::Asked,
                trigger: p.incident.clone(),
                mission: String::new(),
                causes: Vec::new(),
                ruled_out: Vec::new(),
                unchecked: Vec::new(),
                timeline: Vec::new(),
            });
        }
        if !p.noted.is_empty() {
            let until = Some(p.until.as_str()).filter(|u| !u.is_empty());
            let note = Note {
                text: p.noted.clone(),
                until: until.map(|u| clock::deadline(u, at_s)).transpose()?,
                ..Note::default()
            };
            let replaces = last_note.filter(|_| p.replaces);
            last_note = Some(kept.notebook.kept_at(&note, replaces, at_s)?);
        }
        if let Some(picture) = &p.picture {
            let to = keyframes.join(&p.camera);
            let name = format!("{0}_{0}.jpg", millis(at_s));
            std::fs::create_dir_all(&to)
                .and_then(|()| std::fs::copy(folder.join(picture), to.join(name)))
                .map_err(|e| wrong(&format!("{}: {e}", picture.display())))?;
        }
    }
    stand.map_or(Ok(()), |s| {
        kept.journal.stood(&s).map_err(|e| e.to_string())
    })
}

impl PastMission {
    fn record(&self, started: f64) -> MissionRecord {
        let last = self.steps.len();
        let steps: Vec<StepRecord> = self
            .steps
            .iter()
            .enumerate()
            .map(|(i, text)| {
                let failed = self.outcome != "success" && i + 1 == last;
                let (skill, args) = text.split_once('(').unwrap_or((text, ""));
                let args: serde_json::Map<String, Value> = args
                    .trim_end_matches(')')
                    .split(", ")
                    .filter_map(|a| a.split_once('='))
                    .map(|(name, value)| (name.trim().to_owned(), json!(value.trim())))
                    .collect();
                StepRecord {
                    id: format!("s{}", i + 1),
                    skill: skill.trim().to_owned(),
                    args: Value::Object(args),
                    outcome: if failed { "failure" } else { "success" }.to_owned(),
                    reason: if failed {
                        self.reason.clone()
                    } else {
                        String::new()
                    },
                    ..StepRecord::default()
                }
            })
            .collect();
        MissionRecord {
            id: format!("past-{}", millis(started)),
            intent: self.intent.clone(),
            request: self.intent.clone(),
            started,
            ended: started + 60.0,
            outcome: self.outcome.clone(),
            failed_step: if self.outcome == "failure" {
                format!("s{last}")
            } else {
                String::new()
            },
            reason: self.reason.clone(),
            steps,
            ..MissionRecord::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory::Period;

    #[test]
    fn a_written_past_is_found_where_it_would_have_been_kept() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("door.jpg"), b"jpeg").unwrap();
        let suite: crate::evalcase::Suite = toml::from_str(
            r#"
            [[past]]
            ago = "3h"
            room = "R2"
            mission = { intent = "Fetch the mug", outcome = "failure", reason = "no usable grasp",
                        steps = ["GoToPlace(place=O12)", "PickObject(object_id=O12, arm=left)"] }
            [[past]]
            ago = "26h"
            room = "R1"
            said = "The plumber comes on Friday."
            noted = "The plumber comes on Friday at four."
            [[past]]
            ago = "25 h"
            noted = "The plumber comes on Friday at five."
            replaces = true
            picture = "door.jpg"
            camera = "chest"
            [[past]]
            ago = "2h"
            incident = "the lidar went quiet"
        "#,
        )
        .unwrap();
        let kept = Kept::in_memory().unwrap();
        let incidents = Incidents::open(None);
        let frames = dir.path().join("frames");
        write(&suite.past, (&kept, &incidents, &frames), dir.path()).unwrap();

        let rooms: Vec<String> = kept
            .journal
            .stands(Period::ALWAYS)
            .unwrap()
            .into_iter()
            .map(|s| s.room)
            .collect();
        assert_eq!(rooms, ["R1", "R2"]);
        let mission = &kept.ledger.recent(1).unwrap()[0];
        assert_eq!(
            (mission.failed_step.as_str(), mission.steps.len()),
            ("s2", 2)
        );
        assert_eq!(mission.steps[1].args["arm"], "left");
        assert_eq!(kept.notebook.current().len(), 1);
        assert!(kept.notebook.current()[0].text.ends_with("at five."));
        assert!(kept.notebook.all()[0].at < crate::now_s() - 25.0 * 3600.0);
        assert_eq!(incidents.list().len(), 1);
        assert_eq!(std::fs::read_dir(frames.join("chest")).unwrap().count(), 1);
    }
}
