//! An object's model parts projected into its saved frames: where one checklist item's parts lie
//! in a photo, so a crop can show that part alone (the review's part pass).

use super::index::Frame;
use super::models::{self, PartBox};
use super::select::{self, Rect};

/// The nearest a part may lie to the camera, m: closer, the pinhole projection blows up.
const MIN_DEPTH_M: f64 = 0.1;
/// The smallest crop worth asking about, pixels on a side.
const MIN_SIDE_PX: u32 = 24;

/// Where `boxes` (one checklist item's meshes, in the model's frame) lie in `frame`, the model
/// placed in the map by `placement` (rotation, translation: [`models::placement`]): the bounding
/// rectangle of their projected corners, grown by `margin` of its size on every side, inside the
/// image.
///
/// None when a corner lies behind or within `MIN_DEPTH_M` of the camera, when less than half of
/// the rectangle falls inside the image, or when the crop is under `MIN_SIDE_PX` on a side.
#[must_use]
pub fn part_rect(
    boxes: &[PartBox],
    placement: ([f64; 4], [f64; 3]),
    frame: &Frame,
    margin: f64,
) -> Option<Rect> {
    let [lo0, lo1, hi0, hi1] = project(boxes, placement, frame)?;
    let (lo, hi) = ([lo0, lo1], [hi0, hi1]);
    let lens = &frame.intrinsics;
    let (width, height) = (f64::from(lens.width), f64::from(lens.height));
    let area = (hi[0] - lo[0]) * (hi[1] - lo[1]);
    let inside = (hi[0].min(width) - lo[0].max(0.0)).max(0.0)
        * (hi[1].min(height) - lo[1].max(0.0)).max(0.0);
    if !area.is_finite() || area <= 0.0 || inside < area / 2.0 {
        return None;
    }
    let grow = [(hi[0] - lo[0]) * margin, (hi[1] - lo[1]) * margin];
    let crop = select::rect(
        lo[0] - grow[0],
        lo[1] - grow[1],
        hi[0] + grow[0],
        hi[1] + grow[1],
        width,
        height,
    );
    (crop.2 >= MIN_SIDE_PX && crop.3 >= MIN_SIDE_PX).then_some(crop)
}

/// The pixel bounds `[x0, y0, x1, y1]` of `boxes` projected into `frame`, the model placed in the
/// map by `placement`, unclipped to the image; None when a corner lies behind or within
/// `MIN_DEPTH_M` of the camera.
#[must_use]
pub fn project(
    boxes: &[PartBox],
    placement: ([f64; 4], [f64; 3]),
    frame: &Frame,
) -> Option<[f64; 4]> {
    let (rotation, translation) = placement;
    let pose = frame.camera_pose_map;
    let origin = [pose[0][3], pose[1][3], pose[2][3]];
    let lens = &frame.intrinsics;
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for corner in boxes.iter().flat_map(corners) {
        let turned = models::rotate(rotation, corner);
        let rel = [
            turned[0] + translation[0] - origin[0],
            turned[1] + translation[1] - origin[1],
            turned[2] + translation[2] - origin[2],
        ];
        // Into the optical frame (z forward, x right, y down): the transpose of its rotation.
        let cam = [
            pose[0][0] * rel[0] + pose[1][0] * rel[1] + pose[2][0] * rel[2],
            pose[0][1] * rel[0] + pose[1][1] * rel[1] + pose[2][1] * rel[2],
            pose[0][2] * rel[0] + pose[1][2] * rel[1] + pose[2][2] * rel[2],
        ];
        if cam[2].is_nan() || cam[2] <= MIN_DEPTH_M {
            return None;
        }
        let px = [
            lens.fx * cam[0] / cam[2] + lens.cx,
            lens.fy * cam[1] / cam[2] + lens.cy,
        ];
        lo = [lo[0].min(px[0]), lo[1].min(px[1])];
        hi = [hi[0].max(px[0]), hi[1].max(px[1])];
    }
    let bounds = [lo[0], lo[1], hi[0], hi[1]];
    bounds.iter().all(|v| v.is_finite()).then_some(bounds)
}

/// The part of a box between the heights `lo_m` and `hi_m` (the model's z), or None when it lies
/// wholly outside them.
#[must_use]
pub fn clip_z(b: &PartBox, lo_m: f64, hi_m: f64) -> Option<PartBox> {
    let low = b.min_m[2].max(lo_m);
    let high = (b.min_m[2] + b.size_m[2]).min(hi_m);
    (high > low).then_some(PartBox {
        min_m: [b.min_m[0], b.min_m[1], low],
        size_m: [b.size_m[0], b.size_m[1], high - low],
    })
}

/// A box's eight corners.
fn corners(b: &PartBox) -> [[f64; 3]; 8] {
    let (lo, s) = (b.min_m, b.size_m);
    let mut out = [[0.0; 3]; 8];
    for (n, c) in out.iter_mut().enumerate() {
        for axis in 0..3 {
            c[axis] = lo[axis] + if n >> axis & 1 == 1 { s[axis] } else { 0.0 };
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::super::index::Side;
    use super::*;

    /// A 640 x 480 camera at the map origin looking along +x (optical z), its x to map -y and its
    /// y to map -z, row-major.
    fn looking_along_x() -> Frame {
        let mut frame = super::super::index::tests::frame("A-001", Side::Front, "neutral");
        frame.intrinsics.fx = 500.0;
        frame.intrinsics.fy = 500.0;
        frame.intrinsics.cx = 320.0;
        frame.intrinsics.cy = 240.0;
        frame.intrinsics.width = 640;
        frame.intrinsics.height = 480;
        frame.camera_pose_map = [
            [0.0, 0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        frame
    }

    const IDENTITY: ([f64; 4], [f64; 3]) = ([0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0]);

    #[test]
    fn a_part_ahead_projects_to_its_pinhole_box() {
        // 0.2 m wide and high, its near face 2 m ahead: +-0.1 m at 2 m is +-25 px about the centre.
        let part = PartBox {
            min_m: [2.0, -0.1, -0.1],
            size_m: [0.2, 0.2, 0.2],
        };
        assert_eq!(
            part_rect(&[part], IDENTITY, &looking_along_x(), 0.0),
            Some((295, 215, 50, 50))
        );
        // A 20 % margin grows each side by a fifth of the box.
        assert_eq!(
            part_rect(&[part], IDENTITY, &looking_along_x(), 0.2),
            Some((285, 205, 70, 70))
        );
    }

    #[test]
    fn a_part_behind_too_small_or_off_the_image_gets_no_crop() {
        let frame = looking_along_x();
        let behind = PartBox {
            min_m: [-2.2, -0.1, -0.1],
            size_m: [0.2, 0.2, 0.2],
        };
        assert_eq!(part_rect(&[behind], IDENTITY, &frame, 0.0), None);
        let tiny = PartBox {
            min_m: [20.0, -0.05, -0.05],
            size_m: [0.1, 0.1, 0.1],
        };
        assert_eq!(part_rect(&[tiny], IDENTITY, &frame, 0.0), None);
        // Far to the left: its projection lies wholly outside the image.
        let aside = PartBox {
            min_m: [2.0, 3.0, -0.1],
            size_m: [0.2, 0.2, 0.2],
        };
        assert_eq!(part_rect(&[aside], IDENTITY, &frame, 0.0), None);
    }

    #[test]
    fn a_box_is_cut_to_a_band_of_heights() {
        // A 1.8 m stile, its bottom band 0 to 0.4 m and its top band 1.4 to 1.8 m.
        let stile = PartBox {
            min_m: [0.1, -0.3, 0.0],
            size_m: [0.05, 0.08, 1.8],
        };
        let bottom = clip_z(&stile, 0.0, 0.4).expect("the stile reaches the floor");
        assert!(bottom.min_m[2].abs() < 1e-12 && (bottom.min_m[0] - 0.1).abs() < 1e-12);
        assert!((bottom.size_m[2] - 0.4).abs() < 1e-12, "{bottom:?}");
        let top = clip_z(&stile, 1.4, 1.8).expect("the stile reaches the top");
        assert!((top.min_m[2] - 1.4).abs() < 1e-12 && (top.size_m[2] - 0.4).abs() < 1e-12);
        // A foot 5 cm high has no part in the middle band.
        let foot = PartBox {
            min_m: [0.0, 0.0, 0.0],
            size_m: [0.06, 0.06, 0.05],
        };
        assert_eq!(clip_z(&foot, 0.4, 1.4), None);
    }

    #[test]
    fn the_placement_moves_the_model_before_the_projection() {
        // The model's part at its origin, the model moved 2 m along +x.
        let part = PartBox {
            min_m: [0.0, -0.1, -0.1],
            size_m: [0.2, 0.2, 0.2],
        };
        let moved = ([0.0, 0.0, 0.0, 1.0], [2.0, 0.0, 0.0]);
        assert_eq!(
            part_rect(&[part], moved, &looking_along_x(), 0.0),
            Some((295, 215, 50, 50))
        );
    }
}
