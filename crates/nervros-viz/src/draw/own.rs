//! Types without a drawing of their own, one of another project's included: drawn by the poses,
//! points and sizes their definition holds, which the profile may name field by field.

use nervros_core::profile::{LayerConfig, LayerShape};
use nervros_ros::Transform;
use rosidl_schema::{Array, FieldType, Interface, Kind, Registry, TypeName};

use crate::cdr::Val;
use crate::draw::{
    Blank, Canvas, Done, Draw, Look, frame_of, points, pose, poses, quaternion, tf, xyz,
};
use crate::f32s;
use crate::objects::object_colour;

/// How deep in a message a pose is looked for.
const DEEP: usize = 4;

/// Which fields of a type make its drawing.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct Fields {
    /// The list with an entry for each shape; the message itself is the one entry without.
    each: Option<String>,
    /// An entry's pose, position or points.
    pose: String,
    size: Option<String>,
    label: Option<String>,
    shape: Option<LayerShape>,
}

impl Fields {
    /// What the profile's lines say, and for the rest what the type's definition holds.
    ///
    /// # Errors
    ///
    /// The type is not installed, or there is no pose or point in it.
    pub(crate) fn of(registry: &Registry, config: &LayerConfig) -> Result<Self, String> {
        let name: TypeName = config.msg_type.parse().map_err(|e| format!("{e}"))?;
        let found = Self::find(registry, &name, config.each.as_deref());
        let mut fields = match (found, &config.pose) {
            (Some(found), _) => found,
            (None, Some(_)) => Self {
                each: config.each.clone(),
                ..Self::default()
            },
            (None, None) => return Err(format!("no pose or point in {}", config.msg_type)),
        };
        if let Some(pose) = &config.pose {
            fields.pose.clone_from(pose);
        }
        if config.size.is_some() {
            fields.size.clone_from(&config.size);
        }
        if config.label.is_some() {
            fields.label.clone_from(&config.label);
        }
        fields.shape = config.draw;
        Ok(fields)
    }

    /// Whether a type holds something to draw.
    pub(crate) fn any(registry: &Registry, msg_type: &str) -> bool {
        let name = msg_type.parse::<TypeName>();
        name.is_ok_and(|n| Self::find(registry, &n, None).is_some())
    }

    /// Looks in the type for a list of entries with poses (`each`, or the first that has them),
    /// and without one for a pose of the message itself.
    fn find(registry: &Registry, name: &TypeName, each: Option<&str>) -> Option<Self> {
        let Some(Interface::Message(message)) = registry.get(name) else {
            return None;
        };
        for field in &message.fields {
            let FieldType::Nested(inner) = &field.ty else {
                continue;
            };
            let wanted = each.is_none_or(|e| e == field.name);
            if field.array == Array::Scalar || !wanted {
                continue;
            }
            // A list of poses or points is itself what is drawn.
            if let Some(entry) = Self::entry(registry, &message_of(inner)) {
                return Some(Self {
                    each: Some(field.name.clone()),
                    ..entry
                });
            }
        }
        each.is_none()
            .then(|| Self::entry(registry, name))
            .flatten()
    }

    /// What makes one entry of type `name`.
    fn entry(registry: &Registry, name: &TypeName) -> Option<Self> {
        let pose = place_in(registry, name, DEEP)?;
        let Some(Interface::Message(message)) = registry.get(name) else {
            return None;
        };
        let named = |names: &[&str], plain: &dyn Fn(&FieldType) -> bool| {
            let of = |n: &&str| {
                let alike = |f: &&rosidl_schema::Field| f.name.to_lowercase() == **n;
                let fits = |f: &&rosidl_schema::Field| f.array == Array::Scalar && plain(&f.ty);
                message.fields.iter().filter(fits).find(alike)
            };
            names.iter().find_map(of).map(|f| f.name.clone())
        };
        let vector =
            |t: &FieldType| matches!(t, FieldType::Nested(n) if n.package == "geometry_msgs");
        let number = |t: &FieldType| matches!(t, FieldType::F32 | FieldType::F64);
        let word = |t: &FieldType| matches!(t, FieldType::String(_));
        let whole = |t: &FieldType| t.integer_range().is_some();
        Some(Self {
            each: None,
            pose,
            size: named(
                &[
                    "size",
                    "dimensions",
                    "dims",
                    "extent",
                    "extents",
                    "scale",
                    "shape",
                ],
                &vector,
            )
            .or_else(|| named(&["size", "radius", "diameter"], &number)),
            label: named(
                &[
                    "label",
                    "name",
                    "class_name",
                    "class_id",
                    "category",
                    "text",
                    "id",
                ],
                &word,
            )
            .or_else(|| named(&["id", "track_id", "uid"], &whole)),
            shape: None,
        })
    }
}

fn message_of(name: &TypeName) -> TypeName {
    TypeName {
        kind: Kind::Msg,
        ..name.clone()
    }
}

/// The path of the first pose, position or list of points in a type; empty for the type itself.
fn place_in(registry: &Registry, name: &TypeName, deep: usize) -> Option<String> {
    let geometry = name.package == "geometry_msgs";
    if geometry
        && matches!(
            name.name.as_str(),
            "Pose" | "Point" | "Point32" | "Transform" | "Pose2D"
        )
    {
        return Some(String::new());
    }
    let Some(Interface::Message(message)) = registry.get(name) else {
        return None;
    };
    // A place told by its coordinates.
    let float = |n: &str| {
        message.fields.iter().any(|f| {
            f.name == n
                && f.array == Array::Scalar
                && matches!(f.ty, FieldType::F32 | FieldType::F64)
        })
    };
    if float("x") && float("y") && !geometry {
        return Some(String::new());
    }
    if deep == 0 {
        return None;
    }
    // What a field is named may say more than its type: a velocity is a vector too.
    let vectors = [
        "position",
        "center",
        "centre",
        "centroid",
        "location",
        "translation",
        "origin",
    ];
    message.fields.iter().find_map(|field| {
        let FieldType::Nested(inner) = &field.ty else {
            return None;
        };
        let vector = inner.package == "geometry_msgs" && inner.name == "Vector3";
        if vector && !vectors.contains(&field.name.as_str()) {
            return None;
        }
        let below = if vector {
            String::new()
        } else {
            place_in(registry, &message_of(inner), deep - 1)?
        };
        // Points in a list are an entry's outline or its way; deeper lists are not looked into.
        if field.array != Array::Scalar && !below.is_empty() {
            return None;
        }
        Some(if below.is_empty() {
            field.name.clone()
        } else {
            format!("{}.{below}", field.name)
        })
    })
}

/// A place read from whatever holds one: a pose, a transform, a point, or coordinates with a
/// heading.
fn place(v: &Val) -> Option<Transform> {
    if v["position"] != Val::Null {
        return Some(pose(v));
    }
    if v["translation"] != Val::Null {
        return Some(tf(v));
    }
    v["x"].as_f64()?;
    let heading = ["theta", "yaw", "heading"]
        .iter()
        .find_map(|n| v[n].as_f64());
    let at = xyz(v);
    at.iter().all(|x| x.is_finite()).then(|| {
        heading.map_or(
            Transform {
                translation: at,
                ..Transform::IDENTITY
            },
            |yaw| Transform::from_yaw(at, yaw),
        )
    })
}

/// Whether a value says which way it faces.
fn faces(v: &Val) -> bool {
    ["orientation", "rotation", "theta", "yaw", "heading"]
        .iter()
        .any(|n| v[n] != Val::Null)
}

pub(crate) struct Own {
    look: Look,
    fields: Fields,
}

impl Own {
    pub(crate) fn new(look: Look, fields: Fields) -> Self {
        Self { look, fields }
    }
}

/// One entry of a message, ready to draw.
struct Entry {
    at: Transform,
    faces: bool,
    /// The places of an entry that is a line.
    line: Vec<[f32; 3]>,
    size: Option<[f64; 3]>,
    label: Option<String>,
}

impl Own {
    fn entry(&self, v: &Val) -> Option<Entry> {
        let at = v.at(&self.fields.pose);
        let size = self.fields.size.as_ref().and_then(|s| {
            let size = v.at(s);
            // A radius is half of a size.
            let whole = if s.ends_with("radius") { 2.0 } else { 1.0 };
            match size.as_f64() {
                Some(one) => Some([whole * one; 3]),
                None => (*size != Val::Null).then(|| xyz(size)),
            }
        });
        let label = self.fields.label.as_ref().map(|l| match v.at(l) {
            Val::Str(s) => s.clone(),
            other => other.as_i64().map_or_else(String::new, |n| n.to_string()),
        });
        let line: Vec<[f32; 3]> = match at {
            Val::Rows(..) => points(at),
            Val::List(all) => all
                .iter()
                .filter_map(place)
                .map(|t| f32s(t.translation))
                .collect(),
            _ => Vec::new(),
        };
        let first = line.first().map(|p| Transform {
            translation: p.map(f64::from),
            ..Transform::IDENTITY
        });
        Some(Entry {
            at: place(at).or(first)?,
            faces: faces(at),
            line,
            size: size.filter(|s| s.iter().any(|v| *v > 0.0)),
            label: label.filter(|l| !l.is_empty()),
        })
    }

    /// The shape that shows most of what the entries hold.
    fn shape(&self, entries: &[Entry]) -> LayerShape {
        self.fields.shape.unwrap_or_else(|| {
            if entries.iter().any(|e| e.line.len() > 1) {
                LayerShape::Lines
            } else if entries.iter().any(|e| e.size.is_some()) {
                LayerShape::Boxes
            } else if entries.iter().any(|e| e.faces) {
                LayerShape::Arrows
            } else {
                LayerShape::Points
            }
        })
    }
}

impl Draw for Own {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        let list = self.fields.each.as_ref().map(|e| msg.at(e));
        let entries: Vec<Entry> = match list {
            Some(list) => list
                .entries()
                .iter()
                .filter_map(|v| self.entry(v))
                .collect(),
            None => self.entry(&msg).into_iter().collect(),
        };
        // A list's entries may carry the header the message has not.
        let framed = match list.and_then(|l| l.list().first()) {
            Some(first) if frame_of(&msg).is_empty() => first,
            _ => &msg,
        };
        on.place(framed)?;
        if entries.is_empty() {
            on.clear("shapes");
            on.clear("names");
            return if list.is_some() {
                Ok(())
            } else {
                Err(Blank::Nothing(format!("nothing at `{}`", self.fields.pose)))
            };
        }
        let colours: Vec<rerun::Color> = entries
            .iter()
            .map(|e| match &e.label {
                Some(label) if !self.look.chosen => object_colour(label, 255),
                _ => self.look.rgb(),
            })
            .collect();
        let at = entries.iter().map(|e| f32s(e.at.translation));
        let half = |e: &Entry| f32s(e.size.unwrap_or([0.1; 3]).map(|v| v / 2.0));
        let turns = || entries.iter().map(|e| quaternion(&e.at));
        let shape = self.shape(&entries);
        match shape {
            LayerShape::Boxes => on.put(
                "shapes",
                &rerun::Boxes3D::from_centers_and_half_sizes(at, entries.iter().map(half))
                    .with_quaternions(turns())
                    .with_colors(colours.iter().copied()),
            ),
            LayerShape::Spheres => on.put(
                "shapes",
                &rerun::Ellipsoids3D::from_centers_and_half_sizes(at, entries.iter().map(half))
                    .with_quaternions(turns())
                    .with_colors(colours.iter().copied()),
            ),
            LayerShape::Lines => on.put(
                "shapes",
                &rerun::LineStrips3D::new(entries.iter().map(|e| e.line.clone()))
                    .with_radii([0.02])
                    .with_colors(colours.iter().copied()),
            ),
            LayerShape::Arrows | LayerShape::Axes => {
                let look = Look {
                    style: (shape == LayerShape::Axes).then(|| "axes".to_owned()),
                    ..self.look.clone()
                };
                let all: Vec<Transform> = entries.iter().map(|e| e.at).collect();
                poses::draw(on, &look, "shapes", &all, 0.3);
            }
            LayerShape::Points => {
                let radius = |e: &Entry| f32s([e.size.map_or(0.05, |s| s[0] / 2.0)])[0];
                on.put(
                    "shapes",
                    &rerun::Points3D::new(at)
                        .with_radii(entries.iter().map(radius))
                        .with_colors(colours.iter().copied()),
                );
            }
            LayerShape::Text => {}
        }
        if entries.iter().any(|e| e.label.is_some()) {
            let over = |e: &Entry| {
                let [x, y, z] = f32s(e.at.translation);
                let [up] = f32s([e.size.map_or(0.1, |s| s[2] / 2.0 + 0.05)]);
                [x, y, z + up]
            };
            on.put(
                "names",
                &rerun::Points3D::new(entries.iter().map(over))
                    .with_radii([0.005])
                    .with_labels(entries.iter().map(|e| e.label.clone().unwrap_or_default()))
                    .with_show_labels(true)
                    .with_colors(colours),
            );
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    const GEOMETRY: [(&str, &str); 5] = [
        ("geometry_msgs/msg/Point", "float64 x\nfloat64 y\nfloat64 z"),
        (
            "geometry_msgs/msg/Quaternion",
            "float64 x\nfloat64 y\nfloat64 z\nfloat64 w",
        ),
        (
            "geometry_msgs/msg/Pose",
            "Point position\nQuaternion orientation",
        ),
        (
            "geometry_msgs/msg/Vector3",
            "float64 x\nfloat64 y\nfloat64 z",
        ),
        ("std_msgs/msg/Header", "string frame_id"),
    ];

    fn registry(own: &[(&str, &str)]) -> std::sync::Arc<Registry> {
        crate::cdr::tests::registry(&[&GEOMETRY, own].concat())
    }

    fn fields(registry: &Registry, config: &LayerConfig) -> Result<Fields, String> {
        Fields::of(registry, config)
    }

    fn typed(msg_type: &str) -> LayerConfig {
        LayerConfig {
            msg_type: msg_type.to_owned(),
            ..LayerConfig::default()
        }
    }

    #[test]
    fn a_tracker_of_another_project_is_read_by_its_definition() {
        let r = registry(&[
            (
                "my_msgs/msg/State",
                "geometry_msgs/Vector3 velocity\ngeometry_msgs/Pose pose",
            ),
            (
                "my_msgs/msg/Track",
                "uint32 id\nstring class_name\nmy_msgs/State state\ngeometry_msgs/Vector3 size",
            ),
            (
                "my_msgs/msg/Tracks",
                "std_msgs/Header header\nmy_msgs/Track[] tracks",
            ),
        ]);
        let found = fields(&r, &typed("my_msgs/msg/Tracks")).unwrap();
        assert_eq!(found.each.as_deref(), Some("tracks"));
        assert_eq!(
            found.pose, "state.pose",
            "the velocity before it is no place"
        );
        assert_eq!(found.size.as_deref(), Some("size"));
        assert_eq!(found.label.as_deref(), Some("class_name"));
        assert!(Fields::any(&r, "my_msgs/msg/Tracks"));
    }

    #[test]
    fn the_profile_overrides_what_was_found() {
        let r = registry(&[(
            "my_msgs/msg/Goal",
            "std_msgs/Header header\ngeometry_msgs/Pose pose\nstring note\nfloat32 radius",
        )]);
        let mut config = typed("my_msgs/msg/Goal");
        config.label = Some("note".to_owned());
        config.draw = Some(LayerShape::Spheres);
        let found = fields(&r, &config).unwrap();
        assert_eq!((found.each, found.pose.as_str()), (None, "pose"));
        assert_eq!(
            (found.label.as_deref(), found.size.as_deref()),
            (Some("note"), Some("radius"))
        );
        assert_eq!(found.shape, Some(LayerShape::Spheres));
    }

    #[test]
    fn a_type_without_a_place_says_so() {
        let r = registry(&[
            (
                "my_msgs/msg/Level",
                "float32 percent\ngeometry_msgs/Vector3 current",
            ),
            ("my_msgs/msg/Flat", "float32 x\nfloat32 y\nfloat32 theta"),
        ]);
        assert!(
            fields(&r, &typed("my_msgs/msg/Level"))
                .unwrap_err()
                .contains("no pose")
        );
        assert!(!Fields::any(&r, "my_msgs/msg/Gone"));
        let flat = fields(&r, &typed("my_msgs/msg/Flat")).unwrap();
        assert_eq!(flat.pose, "", "coordinates of its own");
        let at = place(&Val::from(&json!({"x": 1.0, "y": 2.0, "theta": 1.5}))).unwrap();
        assert!((at.yaw() - 1.5).abs() < 1e-9);
    }

    #[test]
    fn entries_become_the_shape_that_shows_most() {
        let own = Own::new(
            Look::default(),
            Fields {
                pose: "pose".to_owned(),
                size: Some("radius".to_owned()),
                label: Some("id".to_owned()),
                ..Fields::default()
            },
        );
        let v =
            json!({"id": 7, "radius": 0.2, "pose": {"position": {"x": 1.5, "y": 0.5, "z": 0.5}}});
        let entry = own.entry(&Val::from(&v)).unwrap();
        assert_eq!(
            (entry.size, entry.label.as_deref()),
            (Some([0.4; 3]), Some("7"))
        );
        assert_eq!(own.shape(&[entry]), LayerShape::Boxes);
        let way = json!({"pose": [{"x": 1.5, "y": 0.5, "z": 0.5}, {"x": 2.5, "y": 0.5, "z": 0.5}]});
        let entry = own.entry(&Val::from(&way)).unwrap();
        assert_eq!(own.shape(&[entry]), LayerShape::Lines);
    }
}
