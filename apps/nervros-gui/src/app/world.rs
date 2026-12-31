//! The World and Layers tabs: the world model's rooms and what is in them, the zones, the places,
//! and what the viewer draws.

use std::fmt::Write as _;

use nervros_core::profile::PlaceConfig;
use nervros_core::session::Command;
use nervros_core::zones::{Rule, Zone};
use rerun::external::egui::{self, Color32, RichText, Sense, WidgetInfo, WidgetType, pos2, vec2};
use serde_json::Value;

use super::live::Thing;
use super::{EXPLORE_REQUEST, Gui, Picked};
use crate::chat::Action;
use crate::kit::{self, Group, Head, Lead, Row, Tile, Tone};
use crate::{icons, theme};

/// From here on a room counts as seen, and from here on as half seen.
const SEEN: f64 = 0.9;
const HALF_SEEN: f64 = 0.5;

impl Gui {
    pub(super) fn world_tab(&mut self, ui: &mut egui::Ui) {
        let mut actions = Vec::new();
        let picked = {
            let live = self.live();
            if let Some(rooms) = &live.rooms {
                rooms_group(ui, rooms, &live.things, &mut actions)
            } else {
                kit::empty(
                    ui,
                    "No world model yet. With one running, its rooms, what is in them and how \
                     much of each the camera has seen appear here.",
                );
                None
            }
        };
        if picked.is_some() {
            self.picked.replace(picked);
        }
        let in_force = self.agent.zones.in_force();
        zones_group(ui, &self.agent.zones.all(), &in_force, &mut actions);
        places_group(ui, &self.agent.places.all(), &mut actions);
        self.act(ui.ctx(), actions);
    }

    pub(super) fn layers_tab(&mut self, ui: &mut egui::Ui) {
        let config = self
            .agent
            .profile
            .viz
            .as_ref()
            .map_or(&[][..], |v| v.layers.as_slice());
        if layers_view(ui, &self.bridge.layers, config) {
            self.open_strip(super::strip::Tab::Topics);
            self.topic_search.start();
        }
    }
}

/// The named places, the profile's and the operator's, each with a button that puts a walk there
/// in the composer.
pub(super) fn places_group(ui: &mut egui::Ui, places: &[PlaceConfig], actions: &mut Vec<Action>) {
    let group = Group::new(&icons::MISSION, Tone::Accent, "Places").count(places.len());
    group.show(ui, |ui| {
        if places.is_empty() {
            kit::empty(
                ui,
                "None yet: ask the agent to remember where the robot stands.",
            );
            return;
        }
        let names: Vec<String> = places.iter().map(|p| p.name.replace('_', " ")).collect();
        let tiles: Vec<Tile<'_>> = places
            .iter()
            .zip(&names)
            .map(|(place, name)| {
                let mut facts = vec![(
                    "Where",
                    format!("x {:.2}, y {:.2}", place.pose.x, place.pose.y),
                )];
                if !place.aliases.is_empty() {
                    facts.push(("Also", place.aliases.join(", ")));
                }
                if !place.near.is_empty() {
                    facts.push(("Near", place.near.join(", ")));
                }
                Tile {
                    name,
                    colour: Some(Tone::Accent.colour()),
                    about: format!("{:.1}, {:.1}", place.pose.x, place.pose.y),
                    facts,
                    actions: vec![("Go", "Ask for it in the message field")],
                    ..Tile::default()
                }
            })
            .collect();
        if let Some((n, _)) = kit::tiles(ui, "places", &tiles) {
            actions.push(Action::Prefill(format!("Go to {}.", names[n])));
        }
    });
}

/// The world model's rooms by number, R2 before R10: canopy lists them in the order it segmented
/// them.
fn by_number(rooms: &Value) -> Vec<Value> {
    let mut list = rooms["rooms"].as_array().cloned().unwrap_or_default();
    list.sort_by_cached_key(|r| {
        let id = r["id"].as_str().unwrap_or_default();
        let number = id
            .trim_start_matches(|c: char| !c.is_ascii_digit())
            .parse::<u32>();
        (number.unwrap_or(u32::MAX), id.to_owned())
    });
    list
}

/// How much of a room the camera has seen, as a tone.
fn seen_tone(share: f64) -> Tone {
    if share >= SEEN {
        Tone::Good
    } else if share >= HALF_SEEN {
        Tone::Warn
    } else {
        Tone::Bad
    }
}

/// The world model's rooms, how much of each the camera has seen, and under each what is in it; a
/// button asks the agent to explore. What was clicked in it, to do something with.
pub(super) fn rooms_group(
    ui: &mut egui::Ui,
    rooms: &Value,
    things: &[Thing],
    actions: &mut Vec<Action>,
) -> Option<Picked> {
    let list = by_number(rooms);
    let mut picked = None;
    let about = "Ask the robot to explore the building. You approve the mission it plans.";
    let asked = Group::new(&icons::ROOM, Tone::Robot, "Rooms")
        .count(list.len())
        .action("Explore", about, true)
        .show(ui, |ui| {
            if list.is_empty() {
                kit::empty(
                    ui,
                    "None yet: the robot has not seen enough walls to tell rooms.",
                );
            }
            ui.spacing_mut().item_spacing.y = 6.0;
            for room in &list {
                if let Some(p) = room_row(ui, room, things) {
                    picked = Some(p);
                }
            }
        });
    if asked {
        actions.push(Action::Begin(EXPLORE_REQUEST.to_owned()));
    }
    picked
}

/// One room: its name, how much of it was seen and how much is in it; under it the facts and each
/// thing, to pick.
fn room_row(ui: &mut egui::Ui, room: &Value, things: &[Thing]) -> Option<Picked> {
    let id = room["id"].as_str().unwrap_or_default();
    // As the 3D view names it: its type while its name is canopy's "room C".
    let name = nervros_core::room_label(room)
        .map_or_else(|| id.to_owned(), |label| label.replace('_', " "));
    let share = |k: &str| room[k].as_f64().map(|v| v.clamp(0.0, 1.0));
    let floor = share("floor_coverage");
    let tone = floor.map_or(Tone::Plain, seen_tone);
    let inside: Vec<&Thing> = things.iter().filter(|t| t.room == id).collect();
    let count = room["object_count"]
        .as_u64()
        .and_then(|n| usize::try_from(n).ok())
        .unwrap_or(inside.len());
    let mut head = Head::new(Lead::Icon(&icons::ROOM, tone), &name)
        .size(13.5)
        .one_row()
        .count(count);
    if let Some(floor) = floor {
        #[expect(clippy::cast_possible_truncation, reason = "a share of 1")]
        let bar = floor as f32;
        head = head
            .bar(bar, tone)
            .right(format!("{:>3.0} %", floor * 100.0));
    }
    let mut picked = None;
    kit::fold(ui, ("room", id), head, Row::Own(None), false, |ui| {
        let mut facts = vec![("Room", id.to_owned())];
        if let Some(floor) = floor {
            facts.push(("Floor seen", format!("{:.0} %", floor * 100.0)));
        }
        if let Some(walls) = share("face_coverage") {
            facts.push(("Walls seen", format!("{:.0} %", walls * 100.0)));
        }
        if let Some(area) = room["area"].as_f64().filter(|a| *a > 0.0) {
            facts.push(("Size", format!("{area:.1} m²")));
        }
        ui.spacing_mut().item_spacing.y = 4.0;
        kit::facts(ui, &facts);
        if thing_line(ui, &icons::POINT, "The room itself", "") {
            picked = Some(Picked::Room(id.to_owned()));
        }
        let now = nervros_core::now_s();
        for thing in inside {
            let seen = thing
                .seen_s
                .map_or_else(String::new, |at| nervros_core::ago((now - at).max(0.0)));
            if thing_line(
                ui,
                &icons::MARK,
                &thing.name,
                &format!("{}  {seen}", thing.id),
            ) {
                picked = Some(Picked::Object(thing.id.clone()));
            }
        }
    });
    picked
}

/// A thing on a line of its own, to pick; true once pressed.
fn thing_line(
    ui: &mut egui::Ui,
    icon: &rerun::external::re_ui::Icon,
    name: &str,
    right: &str,
) -> bool {
    let size = vec2(ui.available_width(), 25.0);
    let (rect, response) = ui.allocate_exact_size(size, Sense::click());
    response.widget_info(|| WidgetInfo::labeled(WidgetType::Button, true, name));
    if ui.is_rect_visible(rect) {
        let painter = ui.painter();
        if response.hovered() {
            painter.rect_filled(rect.expand2(vec2(5.0, 0.0)), 6, theme::head());
        }
        let y = rect.center().y;
        let square = egui::Rect::from_center_size(pos2(rect.left() + 7.0, y), vec2(14.0, 14.0));
        kit::icon_at(ui, square, icon, theme::robot());
        let at = pos2(rect.left() + 22.0, y);
        let left = egui::Align2::LEFT_CENTER;
        painter.text(at, left, name, theme::body(13.0), theme::text());
        painter.text(
            pos2(rect.right(), y),
            egui::Align2::RIGHT_CENTER,
            right,
            theme::body(12.0),
            theme::dim(),
        );
    }
    response
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .on_hover_text("Choose it: what can be done with it shows over the message field")
        .clicked()
}

/// The zones' buttons, each asking the agent; they wrap onto a second row in a narrow dock rather
/// than squeeze their labels.
fn zone_buttons(ui: &mut egui::Ui, actions: &mut Vec<Action>) {
    let geofence = |action: &str| {
        Action::Send(Command::Run {
            tool: "geofence".to_owned(),
            args: serde_json::json!({"action": action}),
        })
    };
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = vec2(6.0, 6.0);
        for (label, about, action) in [
            (
                "Keep out",
                "Say where the robot must not go: a room, an object, a place, or corners on the \
                 map",
                Action::Prefill("Keep the robot out of ".to_owned()),
            ),
            (
                "Slow zone",
                "Say where the robot must slow down, and how much: a room, an object, a place, or \
                 corners on the map",
                Action::Prefill("Make a slow zone at 30% around ".to_owned()),
            ),
            (
                "Site boundary",
                "Draw a keep-in zone round the space mapped so far, its openings cut; the chat \
                 shows its corners to approve, or redraw as corners of your own",
                geofence("propose"),
            ),
            (
                "Approve boundary",
                "Add the proposed site boundary as the keep-in zone `site`",
                geofence("approve"),
            ),
            (
                "Redraw",
                "Give the site boundary's corners yourself",
                Action::Prefill(
                    "Keep the robot inside the zone `site` with the corners ".to_owned(),
                ),
            ),
        ] {
            if ui.add(kit::quiet(label)).on_hover_text(about).clicked() {
                actions.push(action);
            }
        }
    });
}

/// The zones, the profile's and the operator's: keep-out zones in red, slow zones in amber with
/// their speed. Zones change only through the agent, so the buttons ask it: removing one lets the
/// robot go where or as fast as it could not, and the operator approves that.
pub(super) fn zones_group(
    ui: &mut egui::Ui,
    zones: &[Zone],
    in_force: &[Zone],
    actions: &mut Vec<Action>,
) {
    let group = Group::new(&icons::WORLD, Tone::Bad, "Zones").count(zones.len());
    group.show(ui, |ui| {
        zone_buttons(ui, actions);
        if zones.is_empty() {
            kit::empty(
                ui,
                "None: the robot may go anywhere on the map, at full speed.",
            );
            return;
        }
        let tiles: Vec<Tile<'_>> = zones.iter().map(|z| zone_tile(z, in_force)).collect();
        if let Some((n, _)) = kit::tiles(ui, "zones", &tiles) {
            // A tool call with the name as its argument: a name in the operator's own sentence
            // could say more than a name.
            actions.push(Action::Send(Command::Run {
                tool: "geofence".to_owned(),
                args: serde_json::json!({"action": "remove", "name": zones[n].name}),
            }));
        }
    });
}

fn zone_tile<'a>(zone: &'a Zone, in_force: &[Zone]) -> Tile<'a> {
    // The tile's colour is the 3D view's for the zone.
    let (tone, kind) = match zone.rule {
        Rule::KeepOut => (Tone::Bad, "keep-out"),
        Rule::KeepIn => (Tone::Good, "keep-in"),
        Rule::Slow(_) => (Tone::Warn, "slow"),
    };
    let mut about = String::new();
    if let Rule::Slow(limit) = zone.rule {
        let _ = write!(about, "at most {}, ", limit.words());
    }
    if zone.rooms.is_empty() {
        let _ = write!(about, "{:.1} m²", zone.area());
    } else {
        let _ = write!(about, "every {}", zone.rooms);
    }
    let when = zone.when();
    let _ = write!(about, "{when}");
    let corners = zone
        .polygon
        .iter()
        .map(|[x, y]| format!("({x:.2}, {y:.2})"))
        .collect::<Vec<_>>()
        .join(" ");
    let mut facts = Vec::new();
    if !corners.is_empty() {
        facts.push(("Corners", corners));
    }
    if !when.is_empty() {
        let now = in_force.iter().any(|z| z.name == zone.name);
        facts.push(("In force now", if now { "yes" } else { "no" }.to_owned()));
    }
    if matches!(zone.rule, Rule::Slow(_)) {
        facts.push((
            "Kept by",
            "Nav2, which slows the robot to it inside".to_owned(),
        ));
    }
    Tile {
        name: &zone.name,
        colour: Some(tone.colour()),
        kind,
        about,
        facts,
        actions: if zone.fixed {
            Vec::new()
        } else {
            vec![("Remove", "Ask the agent to remove it; you approve")]
        },
        note: "from the profile",
        ..Tile::default()
    }
}

/// The headings of the Layers tab, in order.
const GROUPS: [&str; 7] = [
    "Robot",
    "Navigation",
    "Arms",
    "World model",
    "Sensors",
    "Other",
    nervros_viz::YOURS,
];

/// What the layers say of themselves, each once with those that say it.
fn notes<'a>(rows: &[&'a nervros_viz::LayerState]) -> Vec<(&'a str, Vec<&'a str>)> {
    let mut all: Vec<(&str, Vec<&str>)> = Vec::new();
    for layer in rows {
        let Some(note) = layer.note.as_deref() else {
            continue;
        };
        match all.iter_mut().find(|(said, _)| *said == note) {
            Some((_, names)) => names.push(&layer.name),
            None => all.push((note, vec![&layer.name])),
        }
    }
    all
}

/// The heading a layer goes under, and its colour when it has one of its own: the word of the
/// profile or of whoever added it, else what its type or name says.
fn group_of<'a>(
    layer: &'a nervros_viz::LayerState,
    config: &'a [nervros_core::profile::LayerConfig],
) -> (&'a str, Option<[u8; 3]>) {
    if let Some(c) = config.iter().find(|c| c.name == layer.name) {
        let costmap = c.style.as_deref() == Some("costmap");
        let package = c.msg_type.split('/').next().unwrap_or_default();
        let by_type = match (package, c.msg_type.as_str()) {
            _ if costmap => "Navigation",
            (_, "geometry_msgs/msg/PolygonStamped") | ("nav2_msgs", _) => "Navigation",
            (_, "nav_msgs/msg/OccupancyGrid") => "World model",
            ("nav_msgs", _) => "Navigation",
            ("moveit_msgs", _) => "Arms",
            ("sensor_msgs", _) => "Sensors",
            _ => "World model",
        };
        // A costmap is a gradient; its swatch is the inscribed radius's violet.
        let colour = c.color.or(costmap.then_some([150, 95, 235]));
        return (c.group.as_deref().unwrap_or(by_type), colour);
    }
    if let Some(group) = &layer.group {
        return (group, None);
    }
    let group = match layer.name.as_str() {
        "Robot model" | "Trail" | "Plan" | nervros_viz::GHOST_LAYER | nervros_viz::BESIDE_LAYER => {
            "Robot"
        }
        "Zones" => "Navigation",
        "Arm obstacles" => "Arms",
        "Map" | "Rooms" | "Objects" | "Object names" | "Camera coverage" => "World model",
        "Detections" => "Sensors",
        _ => "Other",
    };
    let colour = match layer.name.as_str() {
        "Zones" => Some([226, 76, 76]),
        "Plan" => Some([255, 120, 200]),
        "Arm obstacles" => Some([150, 120, 255]),
        _ => None,
    };
    (group, colour)
}

/// The Layers tab: what the views draw, under its heading, each with a switch, its colour and how
/// it comes in, and why one that is on is not on the map. True for a wish to see the list of
/// topics.
pub(super) fn layers_view(
    ui: &mut egui::Ui,
    layers: &nervros_viz::Layers,
    config: &[nervros_core::profile::LayerConfig],
) -> bool {
    let list = layers.states();
    if list.is_empty() {
        kit::empty(ui, "The profile gives the viewer nothing to draw.");
        return false;
    }
    // The profile may name headings of its own: they follow the known ones.
    let mut groups: Vec<&str> = GROUPS.to_vec();
    for layer in &list {
        let group = group_of(layer, config).0;
        if !groups.contains(&group) {
            groups.push(group);
        }
    }
    let mut topics = false;
    for group in groups {
        let rows: Vec<&nervros_viz::LayerState> = list
            .iter()
            .filter(|l| group_of(l, config).0 == group)
            .collect();
        let yours = group == nervros_viz::YOURS;
        if rows.is_empty() && !yours {
            continue;
        }
        let (icon, tone) = match group {
            "Robot" => (&icons::ROBOT, Tone::Good),
            "Navigation" => (&icons::WORLD, Tone::Info),
            "Arms" => (&icons::ARM, Tone::Mind),
            "World model" => (&icons::ROOM, Tone::Robot),
            "Sensors" => (&icons::CAMERA, Tone::Warn),
            _ => (&icons::TOPIC, Tone::Kept),
        };
        let mut head = Group::new(icon, tone, group).count(rows.len());
        if yours {
            head = head.action(
                "Add a topic",
                "Every topic of the robot, each drawn at a press",
                false,
            );
        }
        topics |= head.show(ui, |ui| {
            if rows.is_empty() {
                kit::empty(ui, "Any topic can be drawn here, as RViz would.");
                return;
            }
            let switches: Vec<kit::Switch<'_>> = rows
                .iter()
                .map(|layer| {
                    let colour = group_of(layer, config).1;
                    kit::Switch {
                        name: &layer.name,
                        colour: colour.map(|[r, g, b]| Color32::from_rgb(r, g, b)),
                        on: layer.shown,
                        tail: layer.hz.map(|hz| {
                            if hz >= 1.0 {
                                format!("{hz:.0} Hz")
                            } else {
                                "live".to_owned()
                            }
                        }),
                        about: layer.topic.as_deref(),
                    }
                })
                .collect();
            if let Some((n, on)) = kit::switches(ui, &switches) {
                layers.set(switches[n].name, on);
            }
            for (note, names) in notes(&rows) {
                let ink = if note == nervros_viz::NO_MESSAGE {
                    theme::dim()
                } else {
                    theme::warn()
                };
                let text = format!("{}: {note}", names.join(", "));
                ui.label(RichText::new(text).size(12.0).color(ink));
            }
        });
    }
    ui.label(
        RichText::new("What is off is not read from the robot, and costs nothing.")
            .size(12.5)
            .color(theme::dim()),
    );
    topics
}
