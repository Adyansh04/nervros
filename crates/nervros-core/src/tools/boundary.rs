//! The outline of a mapped space, proposed as a keep-in zone: the free floor the robot can reach
//! on the map, cut at its openings up to a width when they lead on, grown by a margin, traced and
//! simplified to a polygon in the map frame.

use std::collections::VecDeque;

use serde_json::Value;

/// How a space's outline is drawn from its map.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutlineRule {
    /// The widest opening cut across where the floor runs on beyond it, m.
    pub close_m: f64,
    /// Added round the floor's edge, m: the walls and a little beyond.
    pub margin_m: f64,
    /// Corners nearer the outline than this are dropped, m.
    pub simplify_m: f64,
    /// The share of the floor's edge that may border unmapped cells for the space to count as
    /// closed (pockets behind furniture, a door's frame).
    pub max_open_share: f64,
}

impl Default for OutlineRule {
    fn default() -> Self {
        Self {
            close_m: 3.0,
            margin_m: 0.3,
            simplify_m: 0.15,
            max_open_share: 0.1,
        }
    }
}

/// A map as `nav_msgs/OccupancyGrid` holds it: row-major cells from the origin, -1 unknown,
/// 0 to 100 occupied.
#[derive(Debug, Clone)]
pub struct Grid {
    /// A cell's side, m.
    pub resolution: f64,
    /// The first cell's corner in the map frame, m.
    pub origin: [f64; 2],
    /// Cells along x.
    pub width: usize,
    /// Cells along y.
    pub height: usize,
    /// `width` x `height` values.
    pub data: Vec<i8>,
}

impl Grid {
    /// The map a `nav_msgs/OccupancyGrid` as JSON holds.
    ///
    /// # Errors
    ///
    /// It is turned on its origin: its cells would have to be turned too, and maps are not in
    /// practice.
    pub fn read(map: &Value) -> Result<Self, String> {
        let info = &map["info"];
        let number = |v: &Value| v.as_f64().unwrap_or(0.0);
        if number(&info["origin"]["orientation"]["z"]).abs() > 1e-6 {
            return Err("the map is turned on its origin".to_owned());
        }
        let size = |key: &str| {
            info[key]
                .as_u64()
                .and_then(|v| usize::try_from(v).ok())
                .unwrap_or(0)
        };
        let position = &info["origin"]["position"];
        Ok(Self {
            resolution: number(&info["resolution"]),
            origin: [number(&position["x"]), number(&position["y"])],
            width: size("width"),
            height: size("height"),
            data: map["data"]
                .as_array()
                .into_iter()
                .flatten()
                .map(|v| v.as_i64().and_then(|v| i8::try_from(v).ok()).unwrap_or(-1))
                .collect(),
        })
    }

    /// Whether nothing solid on the map lies between two points, each on the map.
    fn clear(&self, from: [f64; 2], to: [f64; 2]) -> bool {
        let [dx, dy] = [to[0] - from[0], to[1] - from[1]];
        let steps = (dx.hypot(dy) / self.resolution).ceil().max(1.0);
        let mut at = 0.0;
        while at <= steps {
            let share = at / steps;
            let point = [from[0] + dx * share, from[1] + dy * share];
            let wall = cell_of(self, point)
                .and_then(|c| self.data.get(c))
                .is_none_or(|v| *v >= WALL_FROM);
            if wall {
                return false;
            }
            at += 1.0;
        }
        true
    }

    /// Whether a camera at `from` that looks along `facing` (rad, on the map) could show floor of
    /// the space `outline` encloses, at most `within_m` away; one whose heading nobody knows, any
    /// way it looked.
    #[must_use]
    pub fn in_view(
        &self,
        from: [f64; 2],
        facing: Option<f64>,
        outline: &[[f64; 2]],
        within_m: f64,
    ) -> bool {
        const EVERY_M: f64 = 0.5;
        // Half of the widest camera a robot carries, and its heading's error.
        const HALF_VIEW: f64 = std::f64::consts::FRAC_PI_3;
        let ahead = |dx: f64, dy: f64| {
            facing.is_none_or(|facing| {
                let off = (dy.atan2(dx) - facing).rem_euclid(std::f64::consts::TAU);
                off.min(std::f64::consts::TAU - off) <= HALF_VIEW
            })
        };
        if self.resolution <= 0.0 || outline.len() < 3 {
            return false;
        }
        let bounds = |axis: usize| {
            outline
                .iter()
                .fold((f64::MAX, f64::MIN), |(low, high), corner| {
                    (low.min(corner[axis]), high.max(corner[axis]))
                })
        };
        let ((x0, x1), (y0, y1)) = (bounds(0), bounds(1));
        let mut y = y0 + EVERY_M / 2.0;
        while y < y1 {
            let mut x = x0 + EVERY_M / 2.0;
            while x < x1 {
                let (dx, dy) = (x - from[0], y - from[1]);
                if dx.hypot(dy) <= within_m
                    && ahead(dx, dy)
                    && crate::builtins::inside([x, y], outline)
                    && self.clear(from, [x, y])
                {
                    return true;
                }
                x += EVERY_M;
            }
            y += EVERY_M;
        }
        false
    }
}

const FREE_UP_TO: i8 = 25;
const WALL_FROM: i8 = 65;
/// The eight neighbours clockwise from west, rows growing southward as in the raster.
const STEPS: [(isize, isize); 8] = [
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
];

/// The outline of the space the robot stands in, as a polygon of map corners (m), in order.
///
/// # Errors
///
/// When the robot is off the map or not on free floor, when the space stays open at more than
/// `max_open_share` of its edge after every cut up to `close_m`, or when too little is left.
pub fn outline(grid: &Grid, robot: [f64; 2], rule: &OutlineRule) -> Result<Vec<[f64; 2]>, String> {
    let cells = grid.width * grid.height;
    if grid.resolution <= 0.0 || grid.data.len() < cells || cells == 0 {
        return Err("the map is empty or its size does not match its cells".to_owned());
    }
    let free: Vec<bool> = grid.data[..cells]
        .iter()
        .map(|v| (0..=FREE_UP_TO).contains(v))
        .collect();
    let unknown: Vec<bool> = grid.data[..cells]
        .iter()
        .map(|v| *v < 0 || (FREE_UP_TO < *v && *v < WALL_FROM))
        .collect();
    let start = cell_of(grid, robot)
        .and_then(|c| nearest(grid, &free, c))
        .ok_or("the robot does not stand on free floor of the map")?;
    let floor = fill(grid, &free, start);
    // Cut necks only as wide as it takes: an opening onto more floor, then wider.
    let step_cells = (0.25 / grid.resolution).max(1.0);
    let max_cells = rule.close_m / 2.0 / grid.resolution;
    let mut half = 0.0;
    loop {
        let region = if half == 0.0 {
            floor.clone()
        } else {
            let opened = opened(grid, &floor, half);
            match nearest(grid, &opened, start) {
                Some(seed) => fill(grid, &opened, seed),
                None => return Err("no floor is left once its openings are cut".to_owned()),
            }
        };
        if open_share(grid, &region, &unknown) <= rule.max_open_share {
            return polygon(grid, &region, rule);
        }
        half += step_cells;
        if half > max_cells + 1e-9 {
            return Err(format!(
                "the mapped space is still open (an opening wider than {:.1} m, or not yet \
                 explored): explore more, or draw the boundary",
                rule.close_m
            ));
        }
    }
}

fn cell_of(grid: &Grid, [x, y]: [f64; 2]) -> Option<usize> {
    let i = ((x - grid.origin[0]) / grid.resolution).floor();
    let j = ((y - grid.origin[1]) / grid.resolution).floor();
    #[expect(clippy::cast_precision_loss, reason = "map sizes are far below 2^52")]
    let inside = i >= 0.0 && j >= 0.0 && i < grid.width as f64 && j < grid.height as f64;
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "checked to lie on the map"
    )]
    inside.then(|| j as usize * grid.width + i as usize)
}

/// The 4-neighbours of a cell on the grid.
fn neighbours(grid: &Grid, cell: usize) -> impl Iterator<Item = usize> + use<> {
    let (cols, rows) = (grid.width, grid.height);
    let (i, j) = (cell % cols, cell / cols);
    [
        (i > 0).then(|| cell - 1),
        (i + 1 < cols).then(|| cell + 1),
        (j > 0).then(|| cell - cols),
        (j + 1 < rows).then(|| cell + cols),
    ]
    .into_iter()
    .flatten()
}

/// The cell of `mask` nearest `from` over the grid (itself when it is in the mask).
fn nearest(grid: &Grid, mask: &[bool], from: usize) -> Option<usize> {
    let mut seen = vec![false; mask.len()];
    let mut queue = VecDeque::from([from]);
    seen[from] = true;
    while let Some(c) = queue.pop_front() {
        if mask[c] {
            return Some(c);
        }
        for n in neighbours(grid, c) {
            if !seen[n] {
                seen[n] = true;
                queue.push_back(n);
            }
        }
    }
    None
}

/// The cells of `mask` connected to `seed`.
fn fill(grid: &Grid, mask: &[bool], seed: usize) -> Vec<bool> {
    let mut region = vec![false; mask.len()];
    let mut queue = VecDeque::from([seed]);
    region[seed] = true;
    while let Some(c) = queue.pop_front() {
        for n in neighbours(grid, c) {
            if mask[n] && !region[n] {
                region[n] = true;
                queue.push_back(n);
            }
        }
    }
    region
}

/// Each cell's distance to the nearest cell of `from`, in cells (chamfer 3-4, two passes).
fn distance(grid: &Grid, from: &[bool]) -> Vec<f64> {
    let (cols, rows) = (grid.width, grid.height);
    let far = f64::from(u32::MAX);
    let mut dist: Vec<f64> = from.iter().map(|f| if *f { 0.0 } else { far }).collect();
    let (straight, diagonal) = (1.0, std::f64::consts::SQRT_2);
    for j in 0..rows {
        for i in 0..cols {
            let cell = j * cols + i;
            let mut best = dist[cell];
            if i > 0 {
                best = best.min(dist[cell - 1] + straight);
            }
            if j > 0 {
                best = best.min(dist[cell - cols] + straight);
                if i > 0 {
                    best = best.min(dist[cell - cols - 1] + diagonal);
                }
                if i + 1 < cols {
                    best = best.min(dist[cell - cols + 1] + diagonal);
                }
            }
            dist[cell] = best;
        }
    }
    for j in (0..rows).rev() {
        for i in (0..cols).rev() {
            let cell = j * cols + i;
            let mut best = dist[cell];
            if i + 1 < cols {
                best = best.min(dist[cell + 1] + straight);
            }
            if j + 1 < rows {
                best = best.min(dist[cell + cols] + straight);
                if i + 1 < cols {
                    best = best.min(dist[cell + cols + 1] + diagonal);
                }
                if i > 0 {
                    best = best.min(dist[cell + cols - 1] + diagonal);
                }
            }
            dist[cell] = best;
        }
    }
    dist
}

/// `region` opened by a disc of `half` cells: what is narrower than twice that is cut away.
fn opened(grid: &Grid, region: &[bool], half: f64) -> Vec<bool> {
    let outside: Vec<bool> = region.iter().map(|r| !r).collect();
    let core: Vec<bool> = distance(grid, &outside).iter().map(|d| *d > half).collect();
    distance(grid, &core)
        .iter()
        .zip(region)
        .map(|(d, r)| *r && *d <= half)
        .collect()
}

/// The share of the region's edge cells that border unmapped cells.
fn open_share(grid: &Grid, region: &[bool], unknown: &[bool]) -> f64 {
    let (mut edge, mut open) = (0_usize, 0_usize);
    for c in (0..region.len()).filter(|c| region[*c]) {
        let outer: Vec<usize> = neighbours(grid, c).filter(|n| !region[*n]).collect();
        if !outer.is_empty() {
            edge += 1;
            open += usize::from(outer.iter().any(|n| unknown[*n]));
        }
    }
    #[expect(clippy::cast_precision_loss, reason = "cell counts are far below 2^52")]
    let share = if edge == 0 {
        0.0
    } else {
        open as f64 / edge as f64
    };
    share
}

/// The region grown by the margin, traced round its outside and simplified, in the map frame.
fn polygon(grid: &Grid, region: &[bool], rule: &OutlineRule) -> Result<Vec<[f64; 2]>, String> {
    let margin = rule.margin_m / grid.resolution;
    let grown: Vec<bool> = distance(grid, region)
        .iter()
        .map(|d| *d <= margin)
        .collect();
    let ring = trace(grid, &grown).ok_or("the outline could not be traced")?;
    #[expect(
        clippy::cast_precision_loss,
        reason = "cell indices are far below 2^52"
    )]
    let points: Vec<[f64; 2]> = ring
        .iter()
        .map(|c| {
            let (i, j) = (c % grid.width, c / grid.width);
            [
                grid.origin[0] + (i as f64 + 0.5) * grid.resolution,
                grid.origin[1] + (j as f64 + 0.5) * grid.resolution,
            ]
        })
        .collect();
    let simple = simplify(&points, rule.simplify_m);
    if simple.len() < 3 || crate::builtins::area(&simple) < 1.0 {
        return Err("too little floor is mapped for an outline".to_owned());
    }
    Ok(simple)
}

/// The outer boundary of the mask's component holding its first cell in raster order, as cells
/// in order round it (Moore neighbour tracing).
fn trace(grid: &Grid, mask: &[bool]) -> Option<Vec<usize>> {
    let cols = isize::try_from(grid.width).ok()?;
    let rows = isize::try_from(grid.height).ok()?;
    let start = mask.iter().position(|m| *m)?;
    let index = |(i, j): (isize, isize)| -> Option<usize> {
        (i >= 0 && j >= 0 && i < cols && j < rows)
            .then(|| usize::try_from(j * cols + i).ok())
            .flatten()
    };
    let at = |ij: (isize, isize)| index(ij).is_some_and(|cell| mask[cell]);
    let to_ij = |cell: usize| -> (isize, isize) {
        let cell = isize::try_from(cell).unwrap_or(0);
        (cell % cols, cell / cols)
    };
    let mut ring = vec![start];
    let mut current = to_ij(start);
    // The cell before the start in raster order is outside: begin the search from there.
    let mut from_dir = 0_usize;
    for _ in 0..(4 * mask.len()) {
        let mut moved = false;
        for k in 0..8 {
            let dir = (from_dir + k) % 8;
            let (di, dj) = STEPS[dir];
            let next = (current.0 + di, current.1 + dj);
            if at(next) {
                current = next;
                // Search the next cell from the one after the backtrack direction.
                from_dir = (dir + 6) % 8;
                moved = true;
                break;
            }
        }
        if !moved {
            return Some(ring); // a lone cell
        }
        let cell = index(current)?;
        if cell == start {
            return Some(ring);
        }
        ring.push(cell);
    }
    None
}

/// The points of a closed ring, those nearer than `tolerance` to the outline dropped
/// (Douglas-Peucker, split at the point farthest from the first).
fn simplify(points: &[[f64; 2]], tolerance: f64) -> Vec<[f64; 2]> {
    if points.len() < 4 {
        return points.to_vec();
    }
    let far = (1..points.len())
        .max_by(|a, b| {
            let d = |k: usize| (points[k][0] - points[0][0]).hypot(points[k][1] - points[0][1]);
            d(*a).total_cmp(&d(*b))
        })
        .unwrap_or(1);
    let mut first = douglas(&points[..=far], tolerance);
    let mut back: Vec<[f64; 2]> = points[far..].to_vec();
    back.push(points[0]);
    let second = douglas(&back, tolerance);
    first.extend_from_slice(&second[1..second.len() - 1]);
    first
}

fn douglas(points: &[[f64; 2]], tolerance: f64) -> Vec<[f64; 2]> {
    let (a, b) = (points[0], points[points.len() - 1]);
    let along = (b[0] - a[0]).hypot(b[1] - a[1]);
    let off = |p: &[f64; 2]| {
        if along < 1e-12 {
            (p[0] - a[0]).hypot(p[1] - a[1])
        } else {
            ((b[0] - a[0]) * (a[1] - p[1]) - (a[0] - p[0]) * (b[1] - a[1])).abs() / along
        }
    };
    let worst = (1..points.len().saturating_sub(1))
        .max_by(|x, y| off(&points[*x]).total_cmp(&off(&points[*y])));
    match worst {
        Some(k) if off(&points[k]) > tolerance => {
            let mut left = douglas(&points[..=k], tolerance);
            let right = douglas(&points[k..], tolerance);
            left.extend_from_slice(&right[1..]);
            left
        }
        _ => vec![a, b],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 10 x 8 m hall at 0.1 m cells inside a 30 x 20 m map, walls 0.2 m thick, with an opening
    /// `gap_m` wide in its east wall onto a strip of mapped floor 6 m long that ends in the
    /// unknown.
    fn hall(gap_cells: usize) -> Vec<i8> {
        let cols = 300_usize;
        let mut data = vec![-1_i8; cols * 200];
        let gap = (90 - gap_cells / 2)..(90 + gap_cells / 2);
        // Walls at columns 50-51 and 150-151, rows 50-51 and 130-131; the floor between.
        for i in 50..152 {
            for j in 50..132 {
                let wall = !(52..150).contains(&i) || !(52..130).contains(&j);
                let in_gap = i >= 150 && gap.contains(&j);
                data[j * cols + i] = if wall && !in_gap { 100 } else { 0 };
            }
        }
        // The floor beyond the opening, mapped 6 m east, then unknown.
        for i in 152..212 {
            for j in gap.clone() {
                data[j * cols + i] = 0;
            }
        }
        data
    }

    fn grid(data: &[i8]) -> Grid {
        Grid {
            resolution: 0.1,
            origin: [0.0, 0.0],
            width: 300,
            height: 200,
            data: data.to_vec(),
        }
    }

    #[test]
    fn a_hall_with_a_doorway_is_outlined_inside_its_walls_and_not_beyond() {
        let data = hall(20);
        let polygon = outline(&grid(&data), [8.0, 9.0], &OutlineRule::default()).unwrap();
        let inside = |p: [f64; 2]| crate::builtins::inside(p, &polygon);
        assert!(inside([8.0, 9.0]) && inside([14.5, 12.5]) && inside([5.6, 5.6]));
        assert!(
            !inside([18.0, 9.0]),
            "the floor beyond the doorway is left out"
        );
        let area = crate::builtins::area(&polygon);
        assert!(
            (70.0..=100.0).contains(&area),
            "{area} m² for a 9.6 x 7.6 m floor"
        );
        assert!(polygon.len() <= 24, "{} corners", polygon.len());
    }

    #[test]
    fn an_opening_wider_than_the_cut_leaves_the_space_open() {
        let data = hall(50);
        let err = outline(&grid(&data), [8.0, 9.0], &OutlineRule::default()).unwrap_err();
        assert!(err.contains("still open"), "{err}");
        let wide = OutlineRule {
            close_m: 6.0,
            ..OutlineRule::default()
        };
        assert!(outline(&grid(&data), [8.0, 9.0], &wide).is_ok());
        assert!(
            outline(&grid(&data), [40.0, 9.0], &wide).is_err(),
            "off the map"
        );
    }

    #[test]
    fn a_simplified_square_keeps_its_four_corners() {
        let mut square = Vec::new();
        for k in 0..10 {
            square.push([f64::from(k), 0.0]);
        }
        for k in 0..10 {
            square.push([10.0, f64::from(k)]);
        }
        for k in 0..10 {
            square.push([10.0 - f64::from(k), 10.0]);
        }
        for k in 0..10 {
            square.push([0.0, 10.0 - f64::from(k)]);
        }
        let simple = simplify(&square, 0.1);
        assert_eq!(simple.len(), 4, "{simple:?}");
    }
}
