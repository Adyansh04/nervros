//! Boxes a detector or a tracker found in space (`vision_msgs`).

use nervros_ros::Transform;

use crate::cdr::Val;
use crate::draw::{Canvas, Done, Look, pose, quaternion, xyz};
use crate::f32s;
use crate::objects::object_colour;

/// One box, its name and how sure its finder is.
struct Found {
    at: Transform,
    size: [f64; 3],
    name: Option<String>,
}

/// Every box of a list, or of a message that is one: named and coloured by its class.
pub(crate) fn boxes(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let found: Vec<Found> = match (&msg["detections"], &msg["boxes"], &msg["bbox"]) {
        (Val::List(all), ..) => all.iter().map(detection).collect(),
        (_, Val::List(all), _) => all.iter().map(|b| found(b, None)).collect(),
        (_, _, Val::Obj(_)) => vec![detection(msg)],
        _ => vec![found(msg, None)],
    };
    on.place(msg)?;
    let any_named = found.iter().any(|f| f.name.is_some());
    let colour = |f: &Found| match &f.name {
        Some(name) if !look.chosen => object_colour(name.split(' ').next().unwrap_or(name), 255),
        _ => look.rgb(),
    };
    let mut drawn = rerun::Boxes3D::from_centers_and_half_sizes(
        found.iter().map(|f| f32s(f.at.translation)),
        found.iter().map(|f| f32s(f.size.map(|v| v / 2.0))),
    )
    .with_quaternions(found.iter().map(|f| quaternion(&f.at)))
    .with_colors(found.iter().map(colour));
    if any_named {
        let names = found.iter().map(|f| f.name.clone().unwrap_or_default());
        drawn = drawn.with_labels(names).with_show_labels(true);
    }
    on.put("boxes", &drawn);
    Ok(())
}

fn found(bbox: &Val, name: Option<String>) -> Found {
    Found {
        at: pose(&bbox["center"]),
        size: xyz(&bbox["size"]),
        name,
    }
}

fn detection(d: &Val) -> Found {
    let best = d["results"].list().iter().max_by(|a, b| {
        let score = |r: &Val| r["hypothesis"]["score"].as_f64().unwrap_or(0.0);
        score(a).total_cmp(&score(b))
    });
    let name = best.map(|r| {
        let class = r["hypothesis"]["class_id"].as_str().unwrap_or_default();
        let score = r["hypothesis"]["score"].as_f64().unwrap_or(0.0);
        format!("{class} {:.0} %", 100.0 * score)
    });
    found(&d["bbox"], name)
}
