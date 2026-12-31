//! Occupied space as cubes: Nav2's voxel layer and `OctoMap`'s trees.

use crate::cdr::Val;
use crate::draw::{Blank, Canvas, Done, Look, num, pose, rainbow, spread, xyz};
use crate::f32s;

/// The most cubes on screen; past it the finest level of a tree is left out.
const MOST: usize = 120_000;
/// An `OcTree`'s levels, and the middle of its keys.
const DEPTH: u32 = 16;
const MIDDLE: i32 = 1 << (DEPTH - 1);

/// Cubes of one size by their places in a grid of it, coloured by height, or in the layer's own.
fn put(on: &Canvas<'_>, look: &Look, child: &str, cells: &[[i32; 3]], size: [f32; 3]) {
    let colours: Vec<rerun::Color> = if look.chosen {
        vec![look.rgb()]
    } else {
        #[expect(clippy::cast_precision_loss, reason = "a height in cells")]
        let heights: Vec<f32> = cells.iter().map(|c| c[2] as f32).collect();
        let (low, high) = spread(&heights);
        heights
            .iter()
            .map(|h| rainbow((h - low) / (high - low)))
            .collect()
    };
    on.put(
        child,
        &rerun::VoxelGridMap::new(cells.iter().copied(), size).with_colors(colours),
    );
}

/// Nav2's `voxel_grid`: a column of up to 16 cells in each number.
pub(crate) fn voxel_grid(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let Val::Ints(columns) = &msg["data"] else {
        return Err(Blank::Nothing("a voxel grid without cells".to_owned()));
    };
    let [w, h] = ["size_x", "size_y"].map(|n| msg[n].as_u64().unwrap_or(0));
    let levels = msg["size_z"].as_u64().unwrap_or(0).min(16);
    if w == 0 || u64::try_from(columns.len()).ok() != Some(w * h) {
        return Err(Blank::Nothing("a voxel grid with cells missing".to_owned()));
    }
    let mut cells = Vec::new();
    for (i, column) in (0u64..).zip(columns) {
        for z in 0..levels {
            // Both bits of a cell say marked; the lower alone says unknown.
            let marked = (1 << (z + 16)) | (1 << z);
            if column & marked == marked {
                let place = [i % w, i / w, z].map(|v| i32::try_from(v).unwrap_or(0));
                cells.push(place);
            }
        }
    }
    on.place(msg)?;
    let corner = f32s(xyz(&msg["origin"]));
    on.put("cells", &rerun::Transform3D::from_translation(corner));
    put(
        on,
        look,
        "cells/cubes",
        &cells,
        f32s(xyz(&msg["resolutions"])),
    );
    Ok(())
}

/// The occupied leaves of an `OctoMap`, its own bytes unpacked, each level as cubes of its size.
pub(crate) fn octomap(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let (map, origin) = match &msg["octomap"] {
        Val::Obj(_) => (&msg["octomap"], pose(&msg["origin"])),
        _ => (msg, nervros_ros::Transform::IDENTITY),
    };
    let res = num(&map["resolution"]);
    if res <= 0.0 {
        return Err(Blank::Nothing("an octomap without a resolution".to_owned()));
    }
    let data = map["data"].bytes();
    let id = map["id"].as_str().unwrap_or_default();
    let leaves = if map["binary"].as_bool().unwrap_or(false) {
        Tree::new(&data).binary()
    } else {
        // A coloured tree's node holds its colour after its value.
        let extra = usize::from(id == "ColorOcTree") * 3;
        Tree::new(&data).full(extra)
    };
    let leaves = leaves.ok_or_else(|| Blank::Nothing(format!("a tree of `{id}` cut short")))?;
    on.place(msg)?;
    on.pose("tree", &origin);
    let mut count = 0;
    for (up, cells) in (0u32..).zip(&leaves) {
        // From the largest leaves down, so that what is left out is the finest.
        let level = DEPTH - up;
        count += cells.len();
        let child = format!("tree/l{level}");
        if cells.is_empty() || (count > MOST && up > 0) {
            on.clear(&child);
            continue;
        }
        #[expect(clippy::cast_possible_truncation, reason = "the viewer draws in f32")]
        let size = (res * f64::from(1u32 << up)) as f32;
        put(on, look, &child, cells, [size; 3]);
    }
    Ok(())
}

/// The bytes of a tree, node after node, the deepest first.
struct Tree<'a> {
    bytes: &'a [u8],
    at: usize,
    /// The occupied leaves of each level, the finest first, as places in a grid of their size.
    leaves: Vec<Vec<[i32; 3]>>,
}

impl<'a> Tree<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        let levels = usize::try_from(DEPTH).unwrap_or(0) + 1;
        Self {
            bytes,
            at: 0,
            leaves: vec![Vec::new(); levels],
        }
    }

    fn next(&mut self) -> Option<u8> {
        let byte = *self.bytes.get(self.at)?;
        self.at += 1;
        Some(byte)
    }

    /// An occupied leaf `up` levels over the finest, its corner's key at the finest level.
    fn leaf(&mut self, up: u32, key: [i32; 3]) {
        if let Some(level) = usize::try_from(up)
            .ok()
            .and_then(|u| self.leaves.get_mut(u))
        {
            level.push(key.map(|k| (k - MIDDLE) >> up));
        }
    }

    fn corner(key: [i32; 3], child: i32, up: u32) -> [i32; 3] {
        let half = 1 << up;
        [0, 1, 2].map(|axis| key[axis] + ((child >> axis) & 1) * half)
    }

    /// Two bits a child: free, occupied, or a node that follows.
    fn binary(mut self) -> Option<Vec<Vec<[i32; 3]>>> {
        if !self.bytes.is_empty() {
            self.binary_node(DEPTH, [0; 3])?;
        }
        Some(self.leaves)
    }

    fn binary_node(&mut self, up: u32, key: [i32; 3]) -> Option<()> {
        let bits = u16::from_le_bytes([self.next()?, self.next()?]);
        let below = up.checked_sub(1)?;
        for child in 0..8 {
            if (bits >> (2 * child)) & 3 == 2 {
                self.leaf(below, Self::corner(key, child, below));
            }
        }
        // A node's children are all told before the first of them is.
        for child in 0..8 {
            if (bits >> (2 * child)) & 3 == 3 {
                self.binary_node(below, Self::corner(key, child, below))?;
            }
        }
        Some(())
    }

    /// A node's value, `extra` bytes, then a bit for each child that follows.
    fn full(mut self, extra: usize) -> Option<Vec<Vec<[i32; 3]>>> {
        if !self.bytes.is_empty() {
            self.full_node(extra, DEPTH, [0; 3])?;
        }
        Some(self.leaves)
    }

    fn full_node(&mut self, extra: usize, up: u32, key: [i32; 3]) -> Option<()> {
        let value = self.bytes.get(self.at..self.at + 4)?;
        let odds = f32::from_le_bytes(value.try_into().ok()?);
        self.at += 4 + extra;
        let children = self.next()?;
        if children == 0 {
            if odds > 0.0 {
                self.leaf(up, key);
            }
            return Some(());
        }
        let below = up.checked_sub(1)?;
        for child in 0..8 {
            if children & (1 << child) != 0 {
                self.full_node(extra, below, Self::corner(key, child, below))?;
            }
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_binary_tree_gives_its_occupied_leaves_where_they_are() {
        // The root's first child free, its last (the corner x, y, z all up) occupied.
        let bits: u16 = 0b01 | (0b10 << 14);
        let [a, b] = bits.to_le_bytes();
        let leaves = Tree::new(&[a, b]).binary().unwrap();
        assert_eq!(
            leaves[15],
            [[0, 0, 0]],
            "a leaf half the tree wide, from the middle up"
        );
        assert_eq!(leaves.iter().map(Vec::len).sum::<usize>(), 1);
        assert!(Tree::new(&[a]).binary().is_none(), "cut short");
    }

    #[test]
    fn a_full_tree_keeps_the_nodes_that_are_likely_taken() {
        let mut bytes = Vec::new();
        bytes.extend(0.5f32.to_le_bytes());
        bytes.push(0b11);
        for odds in [-2.0f32, 1.2] {
            bytes.extend(odds.to_le_bytes());
            bytes.push(0);
        }
        let leaves = Tree::new(&bytes).full(0).unwrap();
        // The second child: up along x, below the middle in y and z.
        assert_eq!(leaves[15], [[0, -1, -1]]);
    }
}
