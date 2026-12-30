//! Named places: the profile's, and the ones the operator has the robot remember where it stands
//! ("remember this spot as the reading corner"), kept in the state directory across sessions.
//! `list_places` and the plan compiler read both; `tag_place` and `forget_place` change the second.

use std::borrow::Cow;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, MutexGuard};

use async_trait::async_trait;
use nervros_ros::RobotPort;
use serde_json::{Value, json};

use crate::profile::{PlaceConfig, PlacePose, Profile};
use crate::tools::{Assessment, Risk, Tool, ToolOutcome, ToolSpec};

/// Every named place.
#[derive(Debug)]
pub struct Places {
    fixed: Vec<PlaceConfig>,
    tagged: Mutex<Vec<PlaceConfig>>,
    file: Option<PathBuf>,
}

fn to_json(p: &PlaceConfig) -> Value {
    json!({"name": p.name, "aliases": p.aliases, "frame": p.frame,
           "pose": {"x": p.pose.x, "y": p.pose.y, "yaw": p.pose.yaw}})
}

impl Places {
    /// The profile's places, and those remembered in `file` when it exists.
    #[must_use]
    pub fn new(profile: &Profile, file: Option<PathBuf>) -> Arc<Self> {
        let tagged: Vec<PlaceConfig> = file
            .as_deref()
            .map(crate::persist::read_or_default)
            .unwrap_or_default();
        Arc::new(Self {
            fixed: profile.places.clone(),
            tagged: Mutex::new(tagged),
            file,
        })
    }

    fn lock(&self) -> MutexGuard<'_, Vec<PlaceConfig>> {
        crate::lock(&self.tagged)
    }

    /// The profile's places, then the remembered ones.
    #[must_use]
    pub fn all(&self) -> Vec<PlaceConfig> {
        let mut all = self.fixed.clone();
        all.extend(self.lock().iter().cloned());
        all
    }

    /// Whether a place was remembered rather than written in the profile.
    #[must_use]
    pub fn is_tagged(&self, name: &str) -> bool {
        self.lock().iter().any(|p| p.name == name)
    }

    fn save(&self, tagged: &[PlaceConfig]) -> Result<(), String> {
        let Some(file) = &self.file else {
            return Ok(());
        };
        crate::persist::write_json(file, &tagged.iter().map(to_json).collect::<Vec<_>>())
    }

    /// Remembers a place, replacing one remembered under that name before.
    ///
    /// # Errors
    ///
    /// The profile already has a place of that name, or the file cannot be written.
    pub fn tag(&self, place: PlaceConfig) -> Result<(), String> {
        if self.fixed.iter().any(|p| p.name == place.name) {
            return Err(format!(
                "`{}` is one of the profile's places; pick another name",
                place.name
            ));
        }
        if ![place.pose.x, place.pose.y, place.pose.yaw]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err("where the robot stands is not a number, so no place is kept".to_owned());
        }
        let mut tagged = self.lock();
        // An alias another place answers to would take that place's walks.
        let taken = place.aliases.iter().find_map(|alias| {
            self.fixed
                .iter()
                .chain(tagged.iter())
                .filter(|p| p.name != place.name)
                .find(|p| {
                    crate::places::same_words(alias, &p.name)
                        || p.aliases
                            .iter()
                            .any(|a| crate::places::same_words(alias, a))
                })
                .map(|p| (alias, p.name.clone()))
        });
        if let Some((alias, other)) = taken {
            return Err(format!(
                "`{alias}` already names the place `{other}`: pick another alias"
            ));
        }
        let mut next = tagged.clone();
        next.retain(|p| p.name != place.name);
        next.push(place);
        // Kept first, so what is remembered is what the file says.
        self.save(&next)?;
        *tagged = next;
        Ok(())
    }

    /// Forgets a remembered place; `false` when there was none of that name.
    ///
    /// # Errors
    ///
    /// The file cannot be written.
    pub fn forget(&self, name: &str) -> Result<bool, String> {
        let mut tagged = self.lock();
        let mut next = tagged.clone();
        next.retain(|p| p.name != name);
        if next.len() == tagged.len() {
            return Ok(false);
        }
        self.save(&next)?;
        *tagged = next;
        Ok(true)
    }
}

/// What to call a room from the world model, by its `name` and `type`.
#[must_use]
pub fn room_label(room: &serde_json::Value) -> Option<&str> {
    let text = |key: &str| room[key].as_str().unwrap_or_default();
    Some(room_called(text("name"), text("type"))).filter(|called| !called.is_empty())
}

/// What to call a room with that name and of that type: its name, or its type while the name is
/// only canopy's placeholder, such as "room C" or, past the alphabet, "room 354".
#[must_use]
pub fn room_called<'a>(name: &'a str, kind: &'a str) -> &'a str {
    let placeholder = name.strip_prefix("room ").is_some_and(|rest| {
        rest.chars().all(|c| c.is_ascii_uppercase()) || rest.chars().all(|c| c.is_ascii_digit())
    });
    if (placeholder || name.is_empty()) && !kind.is_empty() {
        kind
    } else {
        name
    }
}

/// The place among `places` called `name`, by its name or an alias, as every lookup finds one.
pub(crate) fn find<'p>(places: &'p [PlaceConfig], name: &str) -> Option<&'p PlaceConfig> {
    let same = |a: &str| same_words(a, name);
    places
        .iter()
        .find(|p| same(&p.name) || p.aliases.iter().any(|a| same(a)))
}

/// Two names for one thing: "living room" and canopy's `living_room`, in any case.
pub(crate) fn same_words(a: &str, b: &str) -> bool {
    a.replace('_', " ")
        .eq_ignore_ascii_case(&b.replace('_', " "))
}

/// Lowercase letters, digits and underscores.
pub(crate) fn slug(text: &str) -> String {
    let name: String = text
        .trim()
        .to_lowercase()
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
        .collect();
    name.trim_matches('_').to_owned()
}

/// A place name plans can use.
fn place_name(text: &str) -> Option<String> {
    let name = slug(text);
    (!name.is_empty() && name.len() <= 40).then_some(name)
}

/// The `tag_place` tool.
pub struct TagPlace {
    spec: ToolSpec,
    places: Arc<Places>,
    robot: Arc<dyn RobotPort>,
    frames: (String, String),
}

impl TagPlace {
    /// Remembers where the robot stands, in the profile's map frame.
    #[must_use]
    pub fn new(profile: &Profile, places: Arc<Places>, robot: Arc<dyn RobotPort>) -> Self {
        let spec = ToolSpec::new(
            "tag_place",
            "Remembers where the robot stands now, and which way it faces, as a named place, for \
             plans to go back to (\"remember this spot as the reading corner\"). It is kept \
             across sessions; list_places lists it.",
            json!({"type": "object", "properties": {
                "name": {"type": "string", "description": "The place's name, such as reading_corner."},
                "aliases": {"type": "array", "items": {"type": "string"}, "description": "Other names for it, such as \"the reading corner\"."}
            }, "required": ["name"], "additionalProperties": false}),
            Risk::Annotate,
        );
        Self {
            spec,
            places,
            robot,
            frames: (
                profile.ros.map_frame.clone(),
                profile.ros.base_frame.clone(),
            ),
        }
    }
}

#[async_trait]
impl Tool for TagPlace {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    /// The approval says what it keeps and where, not only that a memory changes.
    async fn assess(&self, args: &Value) -> Option<Result<Assessment, ToolOutcome>> {
        let Some(name) = args["name"].as_str().and_then(place_name) else {
            return Some(Err(ToolOutcome::failed(
                "`name` is a short name, such as reading_corner",
            )));
        };
        let (map, base) = &self.frames;
        let at = self
            .robot
            .transform(map, base)
            .map(|t| format!(" ({:.1}, {:.1})", t.translation[0], t.translation[1]))
            .unwrap_or_default();
        Some(Ok(Assessment {
            risk: Risk::Annotate,
            resources: Vec::new(),
            reason: format!("remembers where the robot stands{at} as the place `{name}`"),
            args: None,
        }))
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        let Some(name) = args["name"].as_str().and_then(place_name) else {
            return ToolOutcome::failed("`name` is a short name, such as reading_corner");
        };
        let (map, base) = &self.frames;
        let at = match self.robot.transform(map, base) {
            Ok(t) => t,
            Err(e) => return ToolOutcome::failed(format!("where the robot is is unknown: {e}")),
        };
        let aliases = args["aliases"]
            .as_array()
            .map(|a| {
                a.iter()
                    .filter_map(Value::as_str)
                    .map(str::to_owned)
                    .collect()
            })
            .unwrap_or_default();
        let round = |v: f64| (v * 1000.0).round() / 1000.0;
        let place = PlaceConfig {
            near: Vec::new(),
            name: name.clone(),
            aliases,
            frame: map.clone(),
            pose: PlacePose {
                x: round(at.translation[0]),
                y: round(at.translation[1]),
                yaw: round(at.yaw()),
            },
        };
        let data = to_json(&place);
        match self.places.tag(place) {
            Ok(()) => {
                let mut out = ToolOutcome::ok(data);
                out.message = format!("remembered {name}");
                out
            }
            Err(why) => ToolOutcome::failed(why),
        }
    }
}

/// The `forget_place` tool.
pub struct ForgetPlace {
    spec: ToolSpec,
    places: Arc<Places>,
}

impl ForgetPlace {
    /// Forgets remembered places, never the profile's.
    #[must_use]
    pub fn new(places: Arc<Places>) -> Self {
        let spec = ToolSpec::new(
            "forget_place",
            "Forgets a place tag_place remembered. The profile's own places stay.",
            json!({"type": "object", "properties": {
                "name": {"type": "string"}
            }, "required": ["name"], "additionalProperties": false}),
            Risk::Annotate,
        );
        Self { spec, places }
    }
}

#[async_trait]
impl Tool for ForgetPlace {
    fn spec(&self) -> Cow<'_, ToolSpec> {
        Cow::Borrowed(&self.spec)
    }

    /// A place nobody remembered is refused before the operator is asked to approve forgetting
    /// it, which then only failed.
    async fn assess(&self, args: &Value) -> Option<Result<Assessment, ToolOutcome>> {
        let name = args["name"]
            .as_str()
            .and_then(place_name)
            .unwrap_or_default();
        if self.places.is_tagged(&name) {
            Some(Ok(Assessment {
                risk: Risk::Annotate,
                resources: Vec::new(),
                reason: format!("forgets the remembered place `{name}`"),
                args: None,
            }))
        } else {
            Some(Err(ToolOutcome::failed(format!(
                "no remembered place `{name}`"
            ))))
        }
    }

    async fn call(&self, args: Value) -> ToolOutcome {
        let name = args["name"]
            .as_str()
            .and_then(place_name)
            .unwrap_or_default();
        match self.places.forget(&name) {
            Ok(true) => ToolOutcome::ok(json!({"forgot": name})),
            Ok(false) => ToolOutcome::failed(format!("no remembered place `{name}`")),
            Err(why) => ToolOutcome::failed(why),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nervros_ros::Transform;
    use nervros_ros::fake::FakeRobot;

    fn profile() -> Profile {
        toml::from_str(
            "[robot]\nname = \"r\"\n[models]\nfile = \"m.toml\"\n\
             [[place]]\nname = \"dock\"\npose = { x = 0.0, y = 0.0 }\n",
        )
        .unwrap()
    }

    #[test]
    fn a_room_goes_by_its_type_while_its_name_is_a_placeholder() {
        let room = |name: &str| serde_json::json!({"name": name, "type": "living_room"});
        assert_eq!(room_label(&room("room C")), Some("living_room"));
        assert_eq!(room_label(&room("room 354")), Some("living_room"));
        assert_eq!(room_label(&room("Grandma's room")), Some("Grandma's room"));
        assert_eq!(
            room_label(&room("room 3B")),
            Some("room 3B"),
            "an operator's own name"
        );
    }

    #[tokio::test]
    async fn a_tagged_place_is_kept_across_sessions_and_forgotten() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("places").join("r.json");
        let robot: Arc<dyn RobotPort> = Arc::new(FakeRobot::new().with_transform(
            "map",
            "base_footprint",
            Transform {
                translation: [1.5, -2.0, 0.0],
                rotation: [
                    0.0,
                    0.0,
                    std::f64::consts::FRAC_1_SQRT_2,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
            },
        ));
        let places = Places::new(&profile(), Some(file.clone()));
        let tag = TagPlace::new(&profile(), Arc::clone(&places), Arc::clone(&robot));
        let out = tag
            .call(json!({"name": "Reading corner", "aliases": ["the reading corner"]}))
            .await;
        assert_eq!(out.message, "remembered reading_corner");
        assert!(
            (out.data["pose"]["yaw"].as_f64().unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-3
        );
        let again = Places::new(&profile(), Some(file.clone()));
        let names: Vec<String> = again.all().into_iter().map(|p| p.name).collect();
        assert_eq!(names, ["dock", "reading_corner"]);
        assert!(again.is_tagged("reading_corner") && !again.is_tagged("dock"));
        let clash = tag.call(json!({"name": "dock"})).await;
        assert!(
            clash.message.contains("profile's places"),
            "{}",
            clash.message
        );
        let forget = ForgetPlace::new(Arc::clone(&again));
        // Nothing to forget is said before anyone is asked to approve it.
        assert!(matches!(
            forget.assess(&json!({"name": "secret lab"})).await,
            Some(Err(_))
        ));
        assert!(matches!(
            forget.assess(&json!({"name": "reading_corner"})).await,
            Some(Ok(a)) if a.reason.contains("reading_corner")
        ));
        assert_eq!(
            forget.call(json!({"name": "reading_corner"})).await.status,
            crate::tools::Status::Succeeded
        );
        assert_eq!(Places::new(&profile(), Some(file)).all().len(), 1);
    }
}
