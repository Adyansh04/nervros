//! Grids on the floor: occupancy grids, costmaps, cells and height maps.

use crate::cdr::Val;
use crate::draw::{Blank, Canvas, Done, Draw, Look, frame_of, num, points, pose, rainbow, spread};
use crate::f32s;
use crate::grid::{Raster, put_grid};

/// An occupancy grid as its layer asks: a costmap's gradient, or the occupied cells in the
/// layer's colour. Patches sent on `<topic>_updates` are laid into it.
pub(crate) fn occupancy(look: Look) -> Box<dyn Draw> {
    Box::new(Occupancy { look, held: None })
}

struct Occupancy {
    look: Look,
    /// The last whole grid, to lay patches into.
    held: Option<Val>,
}

impl Draw for Occupancy {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        if msg["info"] == Val::Null {
            let held = self.held.as_mut();
            if !held.is_some_and(|whole| patch(whole, &msg)) {
                return Ok(());
            }
        } else {
            self.held = Some(msg);
        }
        let Some(whole) = &self.held else {
            return Ok(());
        };
        let lift = self.look.lift;
        let raster = if self.look.style() == "costmap" {
            Raster::of(whole, cost)
        } else {
            let [r, g, b] = self.look.colour;
            let taken = |v: i8| if v >= 50 { [r, g, b, 190] } else { [0; 4] };
            Raster::of(whole, taken)
        };
        let raster =
            raster.ok_or_else(|| Blank::Nothing("a grid with cells missing".to_owned()))?;
        on.place(whole)?;
        on.put("cells", &put_grid(raster, lift));
        Ok(())
    }

    fn beside(&self) -> Vec<(String, &'static str)> {
        vec![(
            format!("{}_updates", self.look.topic),
            "map_msgs/msg/OccupancyGridUpdate",
        )]
    }
}

/// Lays a `map_msgs/OccupancyGridUpdate` into the grid it is for; false when it does not fit.
fn patch(whole: &mut Val, update: &Val) -> bool {
    let size = |v: &Val| usize::try_from(v.as_i64().unwrap_or(-1)).ok();
    let (Some(width), Some(height)) = (
        size(&whole["info"]["width"]),
        size(&whole["info"]["height"]),
    ) else {
        return false;
    };
    let [Some(x), Some(y), Some(w), Some(h)] =
        ["x", "y", "width", "height"].map(|n| size(&update[n]))
    else {
        return false;
    };
    let new = update["data"].cells();
    let Some(Val::Cells(cells)) = whole.field_mut("data") else {
        return false;
    };
    if x + w > width || y + h > height || new.len() != w * h || cells.len() != width * height {
        return false;
    }
    for (row, new) in new.chunks_exact(w.max(1)).enumerate() {
        let from = (y + row) * width + x;
        cells[from..from + w].copy_from_slice(new);
    }
    true
}

/// A Nav2 cost as a colour over the map: inflation from a faint blue to indigo as the cost rises,
/// the robot's inscribed radius in violet and the obstacles in coral; free and unknown are clear.
fn cost(v: i8) -> [u8; 4] {
    let shade = |from: i16, to: i16| {
        u8::try_from(from + (to - from) * i16::from(v) / 98).unwrap_or(u8::MAX)
    };
    // Faint where the cost is low, so the map stays readable under a costmap.
    match v {
        100 => [235, 85, 95, 190],
        99 => [150, 95, 235, 120],
        1..=98 => [
            shade(60, 130),
            shade(140, 90),
            shade(250, 235),
            shade(10, 90),
        ],
        _ => [0; 4],
    }
}

/// Nav2's own `Costmap`, whose costs run to 255, as its publisher turns them into a grid.
pub(crate) fn costmap(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let of = &msg["metadata"];
    let cells: Vec<i8> = msg["data"]
        .bytes()
        .iter()
        .map(|c| match c {
            0 => 0,
            253 => 99,
            254 => 100,
            255 => -1,
            c => i8::try_from(1 + 97 * (i32::from(*c) - 1) / 251).unwrap_or(98),
        })
        .collect();
    let size = |n: &str| usize::try_from(of[n].as_u64().unwrap_or(0)).unwrap_or(0);
    let raster = Raster::new(
        &cells,
        (size("size_x"), size("size_y")),
        num(&of["resolution"]),
        &pose(&of["origin"]),
        cost,
    );
    let raster = raster.ok_or_else(|| Blank::Nothing("a costmap with cells missing".to_owned()))?;
    on.place(msg)?;
    on.put("cells", &put_grid(raster, look.lift));
    Ok(())
}

/// Cells of one size by their centres.
pub(crate) fn cells(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let [w, h] = f32s([num(&msg["cell_width"]), num(&msg["cell_height"])]);
    let at = points(&msg["cells"]);
    let half = [w / 2.0, h / 2.0, 0.005];
    on.place(msg)?;
    on.put(
        "cells",
        &rerun::Boxes3D::from_centers_and_half_sizes(
            at.iter().map(|[x, y, z]| [*x, *y, z + look.lift]),
            [half],
        )
        .with_fill_mode(rerun::components::FillMode::Solid)
        .with_colors([look.rgba(150)]),
    );
    Ok(())
}

/// A `grid_map`'s layer as a surface: the one the layer's `style` names, else `elevation`, else
/// its first.
pub(crate) fn heights(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let info = &msg["info"];
    let names: Vec<&str> = msg["layers"]
        .list()
        .iter()
        .filter_map(Val::as_str)
        .collect();
    let place = |n: &str| names.iter().position(|l| *l == n);
    let chosen = if look.style().is_empty() {
        place("elevation").or(Some(0))
    } else {
        place(look.style())
    };
    let layer = chosen.and_then(|i| msg["data"].list().get(i));
    let Some(layer) = layer else {
        return Err(Blank::Nothing(format!(
            "no layer `{}` in it, only {}",
            look.style(),
            names.join(", ")
        )));
    };
    let values = layer["data"].floats();
    let sides = layer["layout"]["dim"].list();
    let side = |i: usize| {
        let of = sides.get(i).and_then(|d| d["size"].as_u64());
        usize::try_from(of.unwrap_or(0)).unwrap_or(0)
    };
    // Column by column, each from the map's far edge back; a ring buffer that starts elsewhere.
    let (columns, rows) = (side(0), side(1));
    let res = num(&info["resolution"]);
    if res <= 0.0 || rows < 2 || columns < 2 || values.len() != rows * columns {
        return Err(Blank::Nothing("a height map with cells missing".to_owned()));
    }
    let start = |n: &str| usize::try_from(msg[n].as_u64().unwrap_or(0)).unwrap_or(0);
    let (first_row, first_column) = (start("outer_start_index"), start("inner_start_index"));
    let height = |r: usize, c: usize| {
        let (r, c) = ((r + first_row) % rows, (c + first_column) % columns);
        f32s([values[c * rows + r]])[0]
    };
    let (long, wide) = (num(&info["length_x"]) / 2.0, num(&info["length_y"]) / 2.0);
    let mut at = Vec::with_capacity(rows * columns);
    for r in 0..rows {
        for c in 0..columns {
            #[expect(clippy::cast_precision_loss, reason = "a cell's place in the grid")]
            let (x, y) = (long - (r as f64 + 0.5) * res, wide - (c as f64 + 0.5) * res);
            let [x, y] = f32s([x, y]);
            at.push([x, y, height(r, c)]);
        }
    }
    let known: Vec<f32> = at.iter().map(|p| p[2]).filter(|z| z.is_finite()).collect();
    let (low, high) = spread(&known);
    let colours = at.iter().map(|p| rainbow((p[2] - low) / (high - low)));
    let colours: Vec<rerun::Color> = colours.collect();
    let index = |r: usize, c: usize| u32::try_from(r * columns + c).unwrap_or(0);
    let mut faces = Vec::with_capacity(2 * rows * columns);
    for r in 0..rows - 1 {
        for c in 0..columns - 1 {
            let corners = [
                index(r, c),
                index(r, c + 1),
                index(r + 1, c),
                index(r + 1, c + 1),
            ];
            let seen = |i: u32| at[usize::try_from(i).unwrap_or(0)][2].is_finite();
            if corners.into_iter().all(seen) {
                let [a, b, d, e] = corners;
                faces.push([a, d, b]);
                faces.push([b, d, e]);
            }
        }
    }
    for p in &mut at {
        if !p[2].is_finite() {
            p[2] = 0.0;
        }
    }
    // An older message holds its header in `info`.
    let framed = if frame_of(msg).is_empty() { info } else { msg };
    on.place(framed)?;
    on.pose("surface", &pose(&info["pose"]));
    on.put(
        "surface",
        &rerun::Mesh3D::new(at)
            .with_triangle_indices(faces)
            .with_vertex_colors(colours),
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    #[test]
    fn a_patch_is_laid_into_the_grid_it_is_for() {
        let mut whole = Val::from(&json!({"info": {"width": 3, "height": 2, "resolution": 1.0}}));
        whole.set("data", Val::Cells(vec![0; 6]));
        let update = |x: i64, w: u64| {
            let mut u = Val::from(&json!({"x": x, "y": 1, "width": w, "height": 1}));
            u.set("data", Val::Cells(vec![100; usize::try_from(w).unwrap()]));
            u
        };
        assert!(patch(&mut whole, &update(1, 2)));
        assert_eq!(whole["data"], Val::Cells(vec![0, 0, 0, 0, 100, 100]));
        assert!(!patch(&mut whole, &update(2, 2)), "past the edge");
        assert!(!patch(&mut whole, &update(-1, 2)));
    }

    #[test]
    fn costs_deepen_toward_an_obstacle() {
        assert_eq!(cost(0)[3], 0);
        assert_eq!(cost(-1)[3], 0);
        assert!(cost(1)[3] < cost(60)[3] && cost(60)[3] < cost(99)[3]);
        assert!(cost(100)[0] > 200);
    }
}
