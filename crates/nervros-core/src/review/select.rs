//! Which frames each model call sees: the two image sets that share no frame, the frames that
//! show a height band best, the whole-object frames, and the crops cut from them.

use std::collections::BTreeSet;

use super::checklist::Band;
use super::index::{BandShares, Frame, ImageIndex, Side};
use super::rules::RulesConfig;

/// A band counts as shown from this share of it in view.
const MIN_BAND_SHARE: f64 = 0.2;

/// The frames the review may use: those that show the object, minus the kinds the rules leave
/// out.
#[must_use]
pub fn usable<'a>(index: &'a ImageIndex, rules: &RulesConfig) -> Vec<&'a Frame> {
    index
        .frames
        .iter()
        .filter(|f| {
            f.box_px.is_some()
                && !rules
                    .skip_frames
                    .iter()
                    .any(|s| s.camera == f.camera && s.posture == f.posture)
        })
        .collect()
}

/// Splits frames into two sets that share no frame. Four sides: front and left, then back and
/// right. Three: the side opposite the missing one is split by camera (the first camera by name
/// in the first set), the other two go one to each set. Fewer: every side is split by camera.
#[must_use]
pub fn split<'a>(frames: &[&'a Frame]) -> (Vec<&'a Frame>, Vec<&'a Frame>) {
    let sides: BTreeSet<Side> = frames.iter().map(|f| f.side).collect();
    let first_camera = frames
        .iter()
        .map(|f| f.camera.as_str())
        .min()
        .unwrap_or_default();
    let by_camera = |f: &&Frame| f.camera == first_camera;
    let of = |side: Side| frames.iter().copied().filter(move |f| f.side == side);
    match sides.len() {
        4 => (
            of(Side::Front).chain(of(Side::Left)).collect(),
            of(Side::Back).chain(of(Side::Right)).collect(),
        ),
        3 => {
            let missing = [Side::Front, Side::Left, Side::Back, Side::Right]
                .into_iter()
                .find(|s| !sides.contains(s))
                .unwrap_or(Side::Back);
            let split = opposite(missing);
            let mut others = sides.iter().copied().filter(|s| *s != split);
            let (one, two) = (others.next(), others.next());
            let mut a: Vec<&Frame> = of(split).filter(by_camera).collect();
            let mut b: Vec<&Frame> = of(split).filter(|f| !by_camera(f)).collect();
            a.extend(one.into_iter().flat_map(of));
            b.extend(two.into_iter().flat_map(of));
            (a, b)
        }
        _ => frames.iter().copied().partition(by_camera),
    }
}

/// The side across the object.
#[must_use]
pub fn opposite(side: Side) -> Side {
    match side {
        Side::Front => Side::Back,
        Side::Back => Side::Front,
        Side::Left => Side::Right,
        Side::Right => Side::Left,
    }
}

fn share(bands: &BandShares, band: Band) -> f64 {
    match band {
        Band::Bottom => bands.bottom,
        Band::Middle => bands.middle,
        Band::Top => bands.top,
    }
}

/// Up to `n` frames of a set that show `band` best (by share in view, then sharpness), each
/// showing at least a fifth of it.
#[must_use]
pub fn for_band<'a>(set: &[&'a Frame], band: Band, n: usize) -> Vec<&'a Frame> {
    let mut shown: Vec<&Frame> = set
        .iter()
        .copied()
        .filter(|f| share(&f.bands, band) >= MIN_BAND_SHARE)
        .collect();
    shown.sort_by(|a, b| {
        share(&b.bands, band)
            .total_cmp(&share(&a.bands, band))
            .then(b.sharpness.total_cmp(&a.sharpness))
    });
    spread(shown, n)
}

/// Up to `n` frames of a set that show the most of the object.
#[must_use]
pub fn overview<'a>(set: &[&'a Frame], n: usize) -> Vec<&'a Frame> {
    let total = |f: &Frame| f.bands.bottom + f.bands.middle + f.bands.top;
    let mut all: Vec<&Frame> = set.to_vec();
    all.sort_by(|a, b| {
        total(b)
            .total_cmp(&total(a))
            .then(b.sharpness.total_cmp(&a.sharpness))
    });
    spread(all, n)
}

/// The first `n` of `ranked`, taking one per side before a second of any side.
fn spread(ranked: Vec<&Frame>, n: usize) -> Vec<&Frame> {
    let mut seen = BTreeSet::new();
    let (first, rest): (Vec<&Frame>, Vec<&Frame>) =
        ranked.into_iter().partition(|f| seen.insert(f.side));
    first.into_iter().chain(rest).take(n).collect()
}

/// A rectangle (x, y, width, height) in pixels.
pub type Rect = (u32, u32, u32, u32);

/// The object's box grown by `margin` of its size on every side, inside the image; the whole
/// image when the frame has no box.
#[must_use]
pub fn crop_rect(frame: &Frame, margin: f64) -> Rect {
    let (w, h) = (
        f64::from(frame.intrinsics.width),
        f64::from(frame.intrinsics.height),
    );
    let [u0, v0, u1, v1] = frame.box_px.unwrap_or([0.0, 0.0, w, h]);
    let (mu, mv) = ((u1 - u0) * margin, (v1 - v0) * margin);
    rect(u0 - mu, v0 - mv, u1 + mu, v1 + mv, w, h)
}

/// A zoom: a box the model gave in 0 to 1000 units of the image it was sent (`sent`, a crop of
/// the frame), as a rectangle of the original frame, grown `grow` times about its centre and at
/// least `min_px` on a side.
#[must_use]
pub fn zoom_rect(
    sent: Rect,
    box1000: [u32; 4],
    grow: f64,
    min_px: f64,
    width: u32,
    height: u32,
) -> Rect {
    let (sx, sy, sw, sh) = (
        f64::from(sent.0),
        f64::from(sent.1),
        f64::from(sent.2),
        f64::from(sent.3),
    );
    let at = |v: u32, size: f64| f64::from(v.min(1000)) / 1000.0 * size;
    let (u0, v0) = (sx + at(box1000[0], sw), sy + at(box1000[1], sh));
    let (u1, v1) = (sx + at(box1000[2], sw), sy + at(box1000[3], sh));
    let (cu, cv) = (f64::midpoint(u0, u1), f64::midpoint(v0, v1));
    let half_w = ((u1 - u0).abs() * grow).max(min_px) / 2.0;
    let half_h = ((v1 - v0).abs() * grow).max(min_px) / 2.0;
    rect(
        cu - half_w,
        cv - half_h,
        cu + half_w,
        cv + half_h,
        f64::from(width),
        f64::from(height),
    )
}

/// Corners clamped into a `w` x `h` image, as a rectangle at least one pixel on a side.
pub(super) fn rect(u0: f64, v0: f64, u1: f64, v1: f64, w: f64, h: f64) -> Rect {
    let px = |v: f64, max: f64| {
        let v = v.clamp(0.0, (max - 1.0).max(0.0)).floor();
        // Clamped into the image above, so the value fits.
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "clamped to 0..max"
        )]
        let v = v as u32;
        v
    };
    let (x0, y0) = (px(u0, w), px(v0, h));
    let (x1, y1) = (px(u1, w).max(x0 + 1), px(v1, h).max(y0 + 1));
    (x0, y0, x1 - x0, y1 - y0)
}

#[cfg(test)]
mod tests {
    use super::super::index::tests::frame;
    use super::*;

    fn named(id: &str, side: Side, camera: &str) -> Frame {
        let mut f = frame(id, side, "neutral");
        camera.clone_into(&mut f.camera);
        f
    }

    fn ids(frames: &[&Frame]) -> Vec<String> {
        frames.iter().map(|f| f.id.clone()).collect()
    }

    #[test]
    fn four_sides_split_into_two_pairs_three_split_the_opposite_by_camera() {
        let all = [
            named("f1", Side::Front, "a"),
            named("f2", Side::Front, "b"),
            named("l1", Side::Left, "a"),
            named("b1", Side::Back, "a"),
            named("r1", Side::Right, "b"),
        ];
        let refs: Vec<&Frame> = all.iter().collect();
        let (a, b) = split(&refs);
        assert_eq!(ids(&a), ["f1", "f2", "l1"]);
        assert_eq!(ids(&b), ["b1", "r1"]);

        // The back is missing: the front is split by camera, left and right go one to each set.
        let three: Vec<&Frame> = refs
            .iter()
            .copied()
            .filter(|f| f.side != Side::Back)
            .collect();
        let (a, b) = split(&three);
        assert_eq!(ids(&a), ["f1", "l1"]);
        assert_eq!(ids(&b), ["f2", "r1"]);
        assert!(a.iter().all(|f| !b.iter().any(|g| g.id == f.id)));

        let two: Vec<&Frame> = refs
            .iter()
            .copied()
            .filter(|f| f.side == Side::Front)
            .collect();
        let (a, b) = split(&two);
        assert_eq!(
            (ids(&a), ids(&b)),
            (vec!["f1".to_owned()], vec!["f2".to_owned()])
        );
    }

    #[test]
    fn bands_pick_the_frames_that_show_them_one_side_first() {
        let mut low = named("low", Side::Front, "a");
        low.bands = BandShares {
            bottom: 1.0,
            middle: 0.1,
            top: 0.0,
        };
        let mut low2 = named("low2", Side::Front, "a");
        low2.bands = BandShares {
            bottom: 0.9,
            middle: 0.0,
            top: 0.0,
        };
        let mut side = named("side", Side::Left, "a");
        side.bands = BandShares {
            bottom: 0.5,
            middle: 0.5,
            top: 0.5,
        };
        let set = [&low, &low2, &side];
        assert_eq!(ids(&for_band(&set, Band::Bottom, 2)), ["low", "side"]);
        assert_eq!(ids(&for_band(&set, Band::Top, 3)), ["side"]);
        assert_eq!(ids(&overview(&set, 1)), ["side"]);
    }

    #[test]
    fn crops_stay_inside_the_image() {
        let mut f = frame("x", Side::Front, "neutral");
        f.box_px = Some([100.0, 100.0, 300.0, 500.0]);
        assert_eq!(crop_rect(&f, 0.15), (70, 40, 260, 520));
        f.box_px = Some([0.0, 0.0, 1280.0, 720.0]);
        assert_eq!(crop_rect(&f, 0.15), (0, 0, 1279, 719));
        // The middle tenth of a crop at (100, 100) sized 400 x 400, grown 1.5 times, at least 256.
        assert_eq!(
            zoom_rect(
                (100, 100, 400, 400),
                [450, 450, 550, 550],
                1.5,
                256.0,
                1280,
                720
            ),
            (172, 172, 256, 256)
        );
    }
}
