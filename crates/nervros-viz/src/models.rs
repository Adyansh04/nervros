//! The review's object models in the world (`[review] models`): every found object drawn at its
//! fitted pose as the model its label's register entry names, or else the library's closest, and
//! once reviewed, its defective parts in red.
//! A picture of the type, not a scan of the object.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use nervros_core::review::ReviewConfig;
use nervros_core::review::models::{self, ModelEntry};
use nervros_ros::RobotPort;
use rerun::RecordingStream;
use serde_json::Value;

use crate::spawner::Layer;
use crate::{f32s, put_static};

const PERIOD: Duration = Duration::from_secs(2);

/// One object as the topics give it: its box centre and yaw in the map frame (m, rad), its box
/// (m), the review's type, the items found defective and the model its label's register entry
/// names.
#[derive(Debug, Clone, Default, PartialEq)]
struct Object {
    centre: [f64; 3],
    yaw: f64,
    size: [f64; 3],
    kind: Option<String>,
    defects: Vec<String>,
    model: Option<String>,
}

/// The value at a dotted path.
fn field<'v>(v: &'v Value, path: &str) -> Option<&'v Value> {
    path.split('.').try_fold(v, |v, k| v.get(k))
}

/// The objects a found-objects message lists, by id: `pose` (`geometry_msgs/Pose`) and `size`
/// (`geometry_msgs/Vector3`) on each element.
fn found(msg: &Value, list: &str, id: &str) -> BTreeMap<String, Object> {
    let xyz = |v: &Value| Some([v["x"].as_f64()?, v["y"].as_f64()?, v["z"].as_f64()?]);
    field(msg, list)
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|e| {
            let key = field(e, id)?.as_str()?.to_owned();
            let centre = xyz(&e["pose"]["position"])?;
            let size = xyz(&e["size"])?;
            let quat = &e["pose"]["orientation"];
            let [qx, qy, qz, qw] = [
                quat["x"].as_f64()?,
                quat["y"].as_f64()?,
                quat["z"].as_f64()?,
                quat["w"].as_f64()?,
            ];
            let yaw = (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz));
            Some((
                key,
                Object {
                    centre,
                    yaw,
                    size,
                    ..Object::default()
                },
            ))
        })
        .collect()
}

/// The reviewed objects of a verdicts message (the run's site summary as JSON in `data`).
fn reviewed(msg: &Value) -> BTreeMap<String, Object> {
    let site: Value = msg["data"]
        .as_str()
        .and_then(|t| serde_json::from_str(t).ok())
        .unwrap_or(Value::Null);
    site["objects"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|o| {
            let key = o["object"].as_str()?.to_owned();
            let nums = |v: &Value| -> Option<Vec<f64>> {
                v.as_array()?.iter().map(Value::as_f64).collect()
            };
            let placed = nums(&o["pose"]).unwrap_or_default();
            let extent = nums(&o["size"]).unwrap_or_default();
            let mut object = Object {
                kind: o["kind"].as_str().map(str::to_owned),
                model: o["model"].as_str().map(str::to_owned),
                defects: o["defects"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .filter_map(|d| d.as_str().map(str::to_owned))
                    .collect(),
                ..Object::default()
            };
            if let ([x, y, z, yaw], [sx, sy, sz]) = (placed.as_slice(), extent.as_slice()) {
                object.centre = [*x, *y, *z];
                object.yaw = *yaw;
                object.size = [*sx, *sy, *sz];
            }
            Some((key, object))
        })
        .collect()
}

/// Draws one object's model and its defective parts under `root`.
fn draw(rec: &RecordingStream, root: &str, dir: &Path, entry: &ModelEntry, object: &Object) {
    put_static(rec, root, &rerun::Clear::recursive());
    let (rotation, translation) = models::placement(entry, object.centre, object.yaw, object.size);
    put_static(
        rec,
        root,
        &rerun::Transform3D::from_translation_rotation(
            f32s(translation),
            rerun::Quaternion::from_xyzw(f32s(rotation)),
        ),
    );
    match rerun::Asset3D::from_file_path(dir.join(&entry.model)) {
        Ok(asset) => put_static(rec, &format!("{root}/model"), &asset),
        Err(err) => {
            tracing::warn!(error = %err, model = %entry.name, "an object model did not load");
        }
    }
    for item in &object.defects {
        let Some(part) = entry.parts.get(item) else {
            continue;
        };
        if let Ok(asset) = rerun::Asset3D::from_file_path(dir.join(part)) {
            let red = rerun::Rgba32::from_unmultiplied_rgba(230, 60, 60, 255);
            put_static(
                rec,
                &format!("{root}/defect_{item}"),
                &asset.with_albedo_factor(red),
            );
        }
    }
}

/// Keeps the models in step with the found objects and their reviews.
pub(super) async fn object_models(
    rec: RecordingStream,
    robot: Arc<dyn RobotPort>,
    review: ReviewConfig,
    dir: PathBuf,
    layer: Layer,
) {
    let library = models::load(&dir);
    if library.is_empty() {
        tracing::warn!(dir = %dir.display(), "no object models in the library");
        return;
    }
    let mut shown: BTreeMap<String, (String, Object)> = BTreeMap::new();
    let mut tick = tokio::time::interval(PERIOD);
    loop {
        tick.tick().await;
        // Hidden, the models are cleared and drawn again when shown.
        if !layer.shown() {
            if !shown.is_empty() {
                layer.clear(&rec);
                shown.clear();
            }
            continue;
        }
        let mut objects = match &review.objects {
            // A read that fails keeps what is drawn: no message is not an empty list.
            Some(t) => match robot.latest_shared(&t.topic, &t.msg_type, PERIOD).await {
                Ok(msg) => found(&msg, &t.list, &t.id),
                Err(_) => continue,
            },
            None => BTreeMap::new(),
        };
        if let Some(topic) = &review.verdicts
            && let Ok(msg) = robot
                .latest_shared(topic, "std_msgs/msg/String", PERIOD)
                .await
        {
            for (id, r) in reviewed(&msg) {
                let o = objects.entry(id).or_insert_with(|| r.clone());
                o.kind = r.kind;
                o.defects = r.defects;
                o.model = r.model;
            }
        }
        let ids: BTreeSet<String> = objects.keys().cloned().collect();
        for (id, o) in &objects {
            if o.size.iter().any(|s| *s <= 0.0) {
                continue;
            }
            // The label's register entry names the object itself; the closest by size otherwise.
            let named = o
                .model
                .as_deref()
                .and_then(|name| library.iter().find(|m| m.name == name));
            let Some(m) = named.or_else(|| models::pick(&library, o.size, o.kind.as_deref()))
            else {
                continue;
            };
            let moved = shown.get(id).is_none_or(|(name, was)| {
                name != &m.name
                    || was.defects != o.defects
                    || (0..3).any(|k| (was.centre[k] - o.centre[k]).abs() > 0.05)
                    || (was.yaw - o.yaw).abs() > 0.05
            });
            if moved {
                // The model files are megabytes: read them off the async workers.
                let (rec, path, dir, m, o) = (
                    rec.clone(),
                    format!("{}/{id}", layer.path),
                    dir.clone(),
                    m.clone(),
                    o.clone(),
                );
                let name = m.name.clone();
                let drawn = o.clone();
                if let Err(err) =
                    tokio::task::spawn_blocking(move || draw(&rec, &path, &dir, &m, &o)).await
                {
                    tracing::warn!(error = %err, "drawing an object model failed");
                }
                shown.insert(id.clone(), (name, drawn));
            }
        }
        for gone in shown
            .keys()
            .filter(|k| !ids.contains(*k))
            .cloned()
            .collect::<Vec<_>>()
        {
            put_static(
                &rec,
                &format!("{}/{gone}", layer.path),
                &rerun::Clear::recursive(),
            );
            shown.remove(&gone);
        }
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    #[test]
    fn found_objects_take_their_box_and_yaw() {
        let msg = json!({ "ladders": [
            { "id": "L1", "pose": { "position": { "x": 1.0, "y": 2.0, "z": 0.9 },
                                    "orientation": { "x": 0.0, "y": 0.0, "z": std::f64::consts::FRAC_1_SQRT_2, "w": std::f64::consts::FRAC_1_SQRT_2 } },
              "size": { "x": 1.1, "y": 0.6, "z": 1.8 } },
            { "id": "L2" }
        ]});
        let all = found(&msg, "ladders", "id");
        assert_eq!(all.len(), 1);
        let l1 = &all["L1"];
        assert!((l1.yaw - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        assert!(
            l1.size
                .iter()
                .zip([1.1, 0.6, 1.8])
                .all(|(a, b)| (a - b).abs() < 1e-9)
        );
    }

    #[test]
    fn reviewed_objects_bring_their_type_and_defects() {
        let site = json!({ "objects": [{ "object": "L2", "kind": "stehleiter", "defects": ["feet"],
                                         "pose": [1.0, 2.0, 0.9, 0.3], "size": [1.1, 0.6, 1.8],
                                         "model": "step_alu_5" }] });
        let all = reviewed(&json!({ "data": site.to_string() }));
        assert_eq!(all["L2"].kind.as_deref(), Some("stehleiter"));
        assert_eq!(all["L2"].model.as_deref(), Some("step_alu_5"));
        assert_eq!(all["L2"].defects, ["feet"]);
        assert!((all["L2"].yaw - 0.3).abs() < 1e-9);
    }
}
