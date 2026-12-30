//! Occupancy grids drawn as images on the floor: the map, and what the camera has covered.

use nervros_ros::Transform;
use rerun::RecordingStream;
use serde_json::Value;

use crate::blueprint::WORLD_BACKGROUND;
use crate::cdr::Val;
use crate::draw::{num, pose};
use crate::{TO_SEE, WRITTEN_OFF, f32s, put, put_static};

/// A grid as an image, top row first as images are: only the part that holds something, since a
/// map's unknown margin can be many times the building.
#[derive(Debug, PartialEq)]
pub(super) struct Raster {
    /// Four bytes a cell.
    pub(super) bytes: Vec<u8>,
    pub(super) size: [u32; 2],
    pub(super) cell_m: f32,
    /// The lower-left corner of the image in the message's frame, and its turn there.
    pub(super) corner: Transform,
}

impl Raster {
    /// A `nav_msgs/msg/OccupancyGrid`, each cell's value coloured by `cell`. None when cells are
    /// missing.
    pub(super) fn of(msg: &Val, cell: impl Fn(i8) -> [u8; 4]) -> Option<Self> {
        let info = &msg["info"];
        let size = |n: &str| usize::try_from(info[n].as_u64()?).ok();
        Self::new(
            &msg["data"].cells(),
            (size("width")?, size("height")?),
            num(&info["resolution"]),
            &pose(&info["origin"]),
            cell,
        )
    }

    pub(super) fn new(
        cells: &[i8],
        (width, height): (usize, usize),
        cell_m: f64,
        origin: &Transform,
        cell: impl Fn(i8) -> [u8; 4],
    ) -> Option<Self> {
        if cell_m <= 0.0 || width == 0 || height == 0 || cells.len() != width * height {
            return None;
        }
        // Each value's colour once, not once a cell.
        let shades: Vec<[u8; 4]> = (i8::MIN..=i8::MAX).map(cell).collect();
        let shade = |v: i8| shades[usize::from(v.cast_unsigned().wrapping_add(128))];
        let held = |v: &i8| shade(*v)[3] != 0;
        let ([c0, r0], [c1, r1]) = extent(cells, width, held).unwrap_or(([0, 0], [1, 1]));
        let (w, h) = (c1 - c0, r1 - r0);
        let mut bytes = Vec::with_capacity(w * h * 4);
        // ROS rows start at the origin, the bottom of the map; image rows start at the top.
        for row in cells.chunks_exact(width).take(r1).skip(r0).rev() {
            for v in &row[c0..c1] {
                bytes.extend_from_slice(&shade(*v));
            }
        }
        #[expect(clippy::cast_precision_loss, reason = "cell counts far below 2^52")]
        let from = [c0 as f64 * cell_m, r0 as f64 * cell_m, 0.0];
        Some(Self {
            bytes,
            size: [u32::try_from(w).ok()?, u32::try_from(h).ok()?],
            cell_m: f32s([cell_m])[0],
            corner: Transform {
                translation: origin.apply(from),
                rotation: origin.rotation,
            },
        })
    }
}

/// The columns and rows that hold every cell for which `held` is true: the first and one past the
/// last.
fn extent(
    cells: &[i8],
    width: usize,
    held: impl Fn(&i8) -> bool,
) -> Option<([usize; 2], [usize; 2])> {
    let mut found: Option<([usize; 2], [usize; 2])> = None;
    for (r, row) in cells.chunks_exact(width).enumerate() {
        let Some(first) = row.iter().position(&held) else {
            continue;
        };
        let last = row.iter().rposition(&held).unwrap_or(first) + 1;
        let (from, to) = found.get_or_insert(([first, r], [last, r + 1]));
        (from[0], to[0], to[1]) = (from[0].min(first), to[0].max(last), r + 1);
    }
    found
}

impl Raster {
    /// Fills the clear cells with `colour`, so that nothing of it is see-through.
    fn over(mut self, [r, g, b]: [u8; 3]) -> Self {
        let (cells, _) = self.bytes.as_chunks_mut::<4>();
        for cell in cells.iter_mut().filter(|c| c[3] == 0) {
            *cell = [r, g, b, 255];
        }
        self
    }
}

/// The raster as the viewer lays it on the floor, `lift` above it.
pub(super) fn put_grid(grid: Raster, lift: f32) -> rerun::GridMap {
    let format = rerun::components::ImageFormat::from_color_model(
        grid.size,
        rerun::ColorModel::RGBA,
        rerun::ChannelDatatype::U8,
    );
    let [x, y, z] = f32s(grid.corner.translation);
    // Below full opacity the viewer blends a grid with what is under it; at full opacity it draws
    // the clear cells black.
    rerun::GridMap::new(grid.bytes, format, grid.cell_m)
        .with_translation([x, y, z + lift])
        .with_quaternion(rerun::Quaternion::from_xyzw(f32s(grid.corner.rotation)))
        .with_opacity(0.999)
}

/// ROS occupancy (-1 unknown, 0 free, 100 occupied) for a dark view: the floor a shade above the
/// background, walls light, and the unknown clear, so the map reads as the building alone.
pub(super) fn map_colour(v: i8) -> [u8; 4] {
    match v {
        ..0 => [0, 0, 0, 0],
        0..50 => [0x2e, 0x35, 0x40, 255],
        _ => [0xc9, 0xcf, 0xd8, 255],
    }
}

/// canopy's coverage values as colours over the map: still to see a strong amber, as it is what
/// the operator looks for, and written off a faint grey; what was seen is the map as it is, so a
/// well-seen building stays a plan and does not turn into a green field.
pub(super) fn coverage_colour(v: i8) -> [u8; 4] {
    match v {
        TO_SEE => [240, 160, 40, 150],
        WRITTEN_OFF => [130, 130, 130, 50],
        _ => [0, 0, 0, 0],
    }
}

/// Where a grid has known cells, free or occupied: `[x0, y0, x1, y1]` in the map frame. Unknown
/// cells can reach far past the building and would frame a view on nothing.
pub(super) fn known_extent(msg: &Val) -> Option<[f32; 4]> {
    let info = &msg["info"];
    let res = num(&info["resolution"]);
    let width = usize::try_from(info["width"].as_u64()?).ok()?;
    if res <= 0.0 || width == 0 {
        return None;
    }
    let ([c0, r0], [c1, r1]) = extent(&msg["data"].cells(), width, |v| *v >= 0)?;
    let origin = pose(&info["origin"]);
    #[expect(clippy::cast_precision_loss, reason = "cell counts far below 2^52")]
    let at = |cell: usize| cell as f64 * res;
    // The box of the known cells' corners, which the origin's turn can slant.
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for (c, r) in [(c0, r0), (c1, r0), (c0, r1), (c1, r1)] {
        let [x, y, _] = origin.apply([at(c), at(r), 0.0]);
        (lo, hi) = ([lo[0].min(x), lo[1].min(y)], [hi[0].max(x), hi[1].max(y)]);
    }
    Some(f32s([lo[0], lo[1], hi[0], hi[1]]))
}

/// Draws the map; returns where it has known cells and how many bytes it took.
pub(super) fn draw_map(
    rec: &RecordingStream,
    path: &str,
    msg: &Value,
) -> Option<(Option<[f32; 4]>, u64)> {
    let msg = Val::from(msg);
    let grid = Raster::of(&msg, map_colour)?;
    let bytes = u64::try_from(grid.bytes.len()).unwrap_or(u64::MAX);
    // Nothing of the map is see-through: the viewer draws what is so from the far end to the near,
    // and a map that was would cover every such thing beyond its own middle.
    let whole = put_grid(grid.over(WORLD_BACKGROUND), 0.0).with_opacity(1.0);
    put(rec, path, &whole);
    Some((known_extent(&msg), bytes))
}

pub(super) fn draw_coverage(rec: &RecordingStream, path: &str, msg: &Value) {
    if let Some(grid) = Raster::of(&Val::from(msg), coverage_colour) {
        // Static: only the newest is kept, where one a second would pile up.
        put_static(rec, path, &put_grid(grid, 0.01));
    }
}

/// How much of a room the camera has seen, the mean of its floor and walls (canopy's fields).
pub(super) fn seen(room: &Value) -> Option<f64> {
    let floor = room["floor_coverage"].as_f64()?;
    let faces = room["face_coverage"].as_f64().unwrap_or(floor);
    Some(f64::midpoint(floor, faces).clamp(0.0, 1.0))
}

/// Red for unseen through amber to green for seen.
pub(super) fn seen_colour(seen: f64) -> rerun::Color {
    let lerp = |a: u8, b: u8, t: f64| {
        let v = f64::from(a) + (f64::from(b) - f64::from(a)) * t;
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "v is within 0..=255"
        )]
        let byte = v.round().clamp(0.0, 255.0) as u8;
        byte
    };
    let (from, to, t) = if seen < 0.5 {
        ((220, 80, 60), (235, 170, 40), seen * 2.0)
    } else {
        ((235, 170, 40), (70, 180, 90), (seen - 0.5) * 2.0)
    };
    rerun::Color::from_rgb(
        lerp(from.0, to.0, t),
        lerp(from.1, to.1, t),
        lerp(from.2, to.2, t),
    )
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    fn turned_grid(yaw_z: f64, yaw_w: f64) -> Val {
        Val::from(&json!({"info": {"resolution": 1.0, "width": 2, "height": 1,
            "origin": {"position": {"x": 1.0, "y": 0.0, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": yaw_z, "w": yaw_w}}},
            "data": [0, 0]}))
    }

    #[test]
    fn an_origin_turn_places_the_grid_and_its_extent() {
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let msg = turned_grid(half, half);
        let grid = Raster::of(&msg, |_| [9; 4]).expect("a grid");
        assert!((grid.corner.yaw() - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        let [x0, y0, x1, y1] = known_extent(&msg).expect("an extent");
        // Turned 90 degrees about (1, 0), the two cells run up the y axis from x = 0 to 1.
        for (got, want) in [x0, y0, x1, y1].into_iter().zip([0.0, 0.0, 1.0, 2.0]) {
            assert!((got - want).abs() < 1e-4, "{got} vs {want}");
        }
    }

    #[test]
    fn an_unturned_extent_is_the_known_cells() {
        assert_eq!(
            known_extent(&turned_grid(0.0, 1.0)),
            Some([1.0, 0.0, 3.0, 1.0])
        );
    }

    #[test]
    #[expect(clippy::float_cmp, reason = "halves are exact")]
    fn a_raster_holds_only_the_part_with_something_in_it() {
        // 4 x 3 cells, known in the middle two columns of the upper two rows.
        let cells = [-1, -1, -1, -1, -1, 0, 100, -1, -1, 0, -1, -1];
        let grid = Raster::new(&cells, (4, 3), 0.5, &Transform::IDENTITY, map_colour).unwrap();
        assert_eq!(grid.size, [2, 2]);
        assert_eq!(
            grid.corner.translation,
            [0.5, 0.5, 0.0],
            "moved to the first known cell"
        );
        let [floor, clear, wall] = [0, -1, 100].map(map_colour);
        assert_eq!(
            grid.bytes,
            [floor, clear, floor, wall].concat(),
            "the top row first"
        );
        let none = Raster::new(&[-1; 12], (4, 3), 0.5, &Transform::IDENTITY, map_colour).unwrap();
        assert_eq!((none.size, none.bytes.as_slice()), ([1, 1], &[0u8; 4][..]));
        assert!(Raster::new(&[0; 5], (4, 3), 0.5, &Transform::IDENTITY, map_colour).is_none());
    }
}
