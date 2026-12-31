//! What range sensors see: laser scans and point clouds, as points.

use crate::cdr::Val;
use crate::draw::{Blank, Canvas, Done, Look, colour, num, points, rainbow, spread};
use crate::f32s;

/// The most points of a cloud on screen; a larger one is thinned evenly on the way in.
const MOST: usize = 60_000;
/// A point's radius on screen, in points: a cloud reads the same from near and far.
const DOT: f32 = 1.4;

/// Points with what colours them.
struct Dots {
    at: Vec<[f32; 3]>,
    colours: Colours,
}

enum Colours {
    One,
    /// From blue to red over the range most of them are in.
    By(Vec<f32>),
    Own(Vec<rerun::Color>),
}

fn put(on: &Canvas<'_>, look: &Look, dots: Dots) {
    let colours = match dots.colours {
        Colours::One => vec![look.rgb()],
        Colours::Own(own) => own,
        Colours::By(values) => {
            let (low, high) = spread(&values);
            let shade = |v: &f32| rainbow((v - low) / (high - low));
            values.iter().map(shade).collect()
        }
    };
    on.put(
        "points",
        &rerun::Points3D::new(dots.at)
            .with_radii([rerun::Radius::new_ui_points(DOT)])
            .with_colors(colours),
    );
}

/// A laser scan, every echo of one that has several.
pub(crate) fn scan(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let (min, step) = (num(&msg["angle_min"]), num(&msg["angle_increment"]));
    let (near, far) = (num(&msg["range_min"]), num(&msg["range_max"]));
    let bright = look.style() == "intensity";
    let (mut at, mut values) = (Vec::new(), Vec::new());
    let mut echo = |i: u32, range: f64, intensity: Option<f64>| {
        if range.is_finite() && range >= near && range <= far {
            let a = min + step * f64::from(i);
            at.push(f32s([range * a.cos(), range * a.sin(), 0.0]));
            if bright {
                let [v] = f32s([intensity.unwrap_or(0.0)]);
                values.push(v);
            }
        }
    };
    let ranges = &msg["ranges"];
    if let Val::List(beams) = ranges {
        for (i, beam) in (0u32..).zip(beams) {
            for range in beam["echoes"].floats().iter() {
                echo(i, *range, None);
            }
        }
    } else {
        let intensities = msg["intensities"].floats();
        for (i, range) in (0u32..).zip(ranges.floats().iter()) {
            let k = usize::try_from(i).unwrap_or(usize::MAX);
            echo(i, *range, intensities.get(k).copied());
        }
    }
    on.place(msg)?;
    let colours = if bright {
        Colours::By(values)
    } else {
        Colours::One
    };
    put(on, look, Dots { at, colours });
    Ok(())
}

/// `sensor_msgs/PointCloud`, points as messages, with a channel to colour them.
pub(crate) fn old_cloud(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let all = points(&msg["points"]);
    let every = all.len().div_ceil(MOST).max(1);
    let at: Vec<[f32; 3]> = all.into_iter().step_by(every).collect();
    let values = msg["channels"].list().first().map(|c| c["values"].floats());
    let colours = match values {
        Some(v) if !look.chosen && !v.is_empty() => {
            Colours::By(v.iter().step_by(every).map(|v| f32s([*v])[0]).collect())
        }
        _ => Colours::One,
    };
    on.place(msg)?;
    put(on, look, Dots { at, colours });
    Ok(())
}

/// Where a field of a cloud's point lies and what number it is (`sensor_msgs/PointField`).
#[derive(Clone, Copy)]
struct Field {
    at: usize,
    kind: u64,
}

impl Field {
    fn named(msg: &Val, name: &str) -> Option<Self> {
        let of = msg["fields"]
            .list()
            .iter()
            .find(|f| f["name"].as_str() == Some(name))?;
        Some(Self {
            at: usize::try_from(of["offset"].as_u64()?).ok()?,
            kind: of["datatype"].as_u64()?,
        })
    }

    fn size(self) -> usize {
        match self.kind {
            1 | 2 => 1,
            3 | 4 => 2,
            5..=7 => 4,
            _ => 8,
        }
    }

    /// The number in one point's bytes; 0 for a kind that is none.
    #[inline]
    fn read(self, point: &[u8], big: bool) -> f32 {
        macro_rules! number {
            ($ty:ty, $size:literal) => {{
                let mut raw = [0u8; $size];
                raw.copy_from_slice(&point[self.at..self.at + $size]);
                if big {
                    <$ty>::from_be_bytes(raw)
                } else {
                    <$ty>::from_le_bytes(raw)
                }
            }};
        }
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_precision_loss,
            reason = "the viewer draws in f32"
        )]
        match self.kind {
            1 => f32::from(number!(i8, 1)),
            2 => f32::from(number!(u8, 1)),
            3 => f32::from(number!(i16, 2)),
            4 => f32::from(number!(u16, 2)),
            5 => number!(i32, 4) as f32,
            6 => number!(u32, 4) as f32,
            7 => number!(f32, 4),
            8 => number!(f64, 8) as f32,
            _ => 0.0,
        }
    }
}

/// A `sensor_msgs/PointCloud2`, read from its bytes: coloured by its `rgb`, else its intensity,
/// else its height, or by the field the layer's `style` names.
pub(crate) fn cloud(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let size = |name: &str| usize::try_from(msg[name].as_u64().unwrap_or(0)).unwrap_or(0);
    let (width, height) = (size("width"), size("height"));
    let (step, row_step) = (size("point_step"), size("row_step"));
    let big = msg["is_bigendian"].as_bool().unwrap_or(false);
    let data = msg["data"].bytes();
    let axes = ["x", "y", "z"].map(|n| Field::named(msg, n));
    let [Some(x), Some(y), Some(z)] = axes else {
        return Err(Blank::Nothing("a cloud without x, y and z".to_owned()));
    };
    let of_value = match look.style() {
        "flat" => None,
        "height" => Some(z),
        "" if look.chosen => None,
        "" => Field::named(msg, "intensity").or(Some(z)),
        name => Field::named(msg, name),
    };
    let rgb = ["rgb", "rgba"].iter().find_map(|n| Field::named(msg, n));
    let rgb = rgb.filter(|_| look.style().is_empty() && !look.chosen);
    let reach = [Some(x), Some(y), Some(z), of_value, rgb]
        .into_iter()
        .flatten();
    let least = reach.map(|f| f.at + f.size()).max().unwrap_or(0);
    let rows_fit = height == 0 || row_step * (height - 1) + step * width <= data.len();
    if step < least || !rows_fit {
        return Err(Blank::Nothing("a cloud with bytes missing".to_owned()));
    }
    let total = width * height;
    let every = total.div_ceil(MOST).max(1);
    let room = total / every + 1;
    let mut at = Vec::with_capacity(room);
    let mut values = Vec::with_capacity(if rgb.is_none() && of_value.is_some() {
        room
    } else {
        0
    });
    let mut own = Vec::with_capacity(if rgb.is_some() { room } else { 0 });
    for i in (0..total).step_by(every) {
        let from = (i / width) * row_step + (i % width) * step;
        let point = &data[from..from + step];
        let p = [x.read(point, big), y.read(point, big), z.read(point, big)];
        if !p.iter().all(|v| v.is_finite()) {
            continue;
        }
        at.push(p);
        if let Some(rgb) = rgb {
            // Blue, green, red: the packed number's low byte first.
            let own_colour = &point[rgb.at..rgb.at + 3];
            own.push(rerun::Color::from_rgb(
                own_colour[2],
                own_colour[1],
                own_colour[0],
            ));
        } else if let Some(field) = of_value {
            values.push(field.read(point, big));
        }
    }
    on.place(msg)?;
    let colours = match (rgb, of_value) {
        (Some(_), _) => Colours::Own(own),
        (None, Some(_)) => Colours::By(values),
        (None, None) => Colours::One,
    };
    put(on, look, Dots { at, colours });
    Ok(())
}

/// The colour a cell's or a point's own four shares give.
pub(crate) fn own_colours(v: &Val) -> Vec<rerun::Color> {
    v.rows(["r", "g", "b", "a"])
        .into_iter()
        .map(colour)
        .collect()
}
