//! Drawing on a frame: numbered marks, tints, close-ups, and the marks as JSON.

use image::{Rgb, RgbImage};
use serde_json::{Value, json};

/// A close-up's long side at least.
pub(crate) const CLOSE_UP_PX: u32 = 384;

use super::detect::Instance;

/// Distinct colours for marks, readable on camera images.
pub(crate) const PALETTE: [[u8; 3]; 12] = [
    [230, 25, 75],
    [60, 180, 75],
    [255, 225, 25],
    [0, 130, 200],
    [245, 130, 48],
    [145, 30, 180],
    [70, 240, 240],
    [240, 50, 230],
    [210, 245, 60],
    [250, 190, 212],
    [0, 128, 128],
    [170, 110, 40],
];

/// 5x7 digit glyphs, one bit per pixel, top row first.
const DIGITS: [[u8; 7]; 10] = [
    [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
    [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
    [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
    [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
    [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
    [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
    [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
    [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
    [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
    [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
];

fn put(img: &mut RgbImage, at: (i64, i64), colour: [u8; 3]) {
    if let (Ok(x), Ok(y)) = (u32::try_from(at.0), u32::try_from(at.1))
        && x < img.width()
        && y < img.height()
    {
        img.put_pixel(x, y, Rgb(colour));
    }
}

/// A rectangle in pixels; may lie partly outside the image.
#[derive(Debug, Clone, Copy)]
struct Rect {
    left: i64,
    top: i64,
    width: i64,
    height: i64,
}

fn fill(img: &mut RgbImage, r: Rect, colour: [u8; 3]) {
    for row in r.top..r.top + r.height {
        for col in r.left..r.left + r.width {
            put(img, (col, row), colour);
        }
    }
}

/// Draws a number as a filled badge with white digits, scaled so digits are about 21 px tall.
pub(crate) fn badge(img: &mut RgbImage, at: (i64, i64), number: usize, colour: [u8; 3]) {
    const SCALE: i64 = 3;
    let digits: Vec<usize> = number
        .to_string()
        .bytes()
        .map(|b| usize::from(b - b'0'))
        .collect();
    let count = i64::try_from(digits.len()).unwrap_or(1);
    let size = Rect {
        left: at.0,
        top: at.1,
        width: count * 6 * SCALE + 2 * SCALE,
        height: 9 * SCALE,
    };
    fill(img, size, colour);
    for (i, digit) in digits.iter().enumerate() {
        let origin = at.0 + SCALE + i64::try_from(i).unwrap_or(0) * 6 * SCALE;
        for (row, bits) in (0_i64..).zip(DIGITS[*digit]) {
            for col in 0..5 {
                if bits & (0x10 >> col) != 0 {
                    let dot = Rect {
                        left: origin + col * SCALE,
                        top: at.1 + SCALE + row * SCALE,
                        width: SCALE,
                        height: SCALE,
                    };
                    fill(img, dot, [255, 255, 255]);
                }
            }
        }
    }
}

/// Blends a mask colour into the pixels a mask covers: three parts image, two parts colour.
pub(crate) fn tint(img: &mut RgbImage, inst: &Instance, colour: [u8; 3]) {
    let Some(mask) = &inst.mask else { return };
    let (bx, by, bw, bh) = inst.bbox;
    for row in 0..bh {
        for col in 0..bw {
            if mask[(row * bw + col) as usize] == 0 {
                continue;
            }
            let (x, y) = (bx + col, by + row);
            if x < img.width() && y < img.height() {
                let pixel = img.get_pixel_mut(x, y);
                for (channel, c) in pixel.0.iter_mut().zip(colour) {
                    *channel = u8::try_from((u16::from(*channel) * 3 + u16::from(c) * 2) / 5)
                        .unwrap_or(u8::MAX);
                }
            }
        }
    }
}

/// Whether a region covers a pixel: its mask, or its box where it has none.
pub(crate) fn inside(region: &Instance, x: u32, y: u32) -> bool {
    let (bx, by, bw, bh) = region.bbox;
    if x < bx || y < by || x >= bx.saturating_add(bw) || y >= by.saturating_add(bh) {
        return false;
    }
    region
        .mask
        .as_ref()
        .is_none_or(|m| m[((y - by) * bw + (x - bx)) as usize] != 0)
}

/// Pixels on a region's edge: inside, with a pixel one or two away along a row or a column that
/// is not. Eight looks a pixel rather than the 25 of the whole square, for the same outline.
fn edge(region: &Instance, x: u32, y: u32) -> bool {
    const AROUND: [(i64, i64); 8] = [
        (-1, 0),
        (1, 0),
        (0, -1),
        (0, 1),
        (-2, 0),
        (2, 0),
        (0, -2),
        (0, 2),
    ];
    AROUND.iter().any(|(dx, dy)| {
        match (
            u32::try_from(i64::from(x) + dx),
            u32::try_from(i64::from(y) + dy),
        ) {
            (Ok(nx), Ok(ny)) => !inside(region, nx, ny),
            _ => true,
        }
    })
}

/// Draws a region's edge, two pixels wide, and gives back its topmost pixel. What it covers keeps its own
/// colour, which a model may be asked for.
pub(crate) fn outline(
    img: &mut RgbImage,
    region: &Instance,
    colour: [u8; 3],
) -> Option<(u32, u32)> {
    let (bx, by, bw, bh) = region.bbox;
    let mut top = None;
    for y in by..by.saturating_add(bh).min(img.height()) {
        for x in bx..bx.saturating_add(bw).min(img.width()) {
            if inside(region, x, y) {
                top.get_or_insert((x, y));
                if edge(region, x, y) {
                    img.put_pixel(x, y, Rgb(colour));
                }
            }
        }
    }
    top
}

/// Makes what a region covers unrecognisable: every block of the image it reaches into takes one colour, its
/// mean, so that the blocks at its edge hide a rim round it as well.
pub(crate) fn blur(img: &mut RgbImage, region: &Instance) {
    let (bx, by, bw, bh) = region.bbox;
    // An eighth of somebody standing is about as much as their head.
    let block = (bw.max(bh) / 8).max(12);
    let right = bx.saturating_add(bw).min(img.width());
    let bottom = by.saturating_add(bh).min(img.height());
    for y0 in (by - by % block..bottom).step_by(block as usize) {
        for x0 in (bx - bx % block..right).step_by(block as usize) {
            let xs = x0..(x0 + block).min(img.width());
            let ys = y0..(y0 + block).min(img.height());
            let pixels = || ys.clone().flat_map(|y| xs.clone().map(move |x| (x, y)));
            if !pixels().any(|(x, y)| inside(region, x, y)) {
                continue;
            }
            let count = (xs.len() * ys.len()) as u64;
            let sums = pixels().fold([0_u64; 3], |mut sums, (x, y)| {
                for (sum, channel) in sums.iter_mut().zip(img.get_pixel(x, y).0) {
                    *sum += u64::from(channel);
                }
                sums
            });
            let mean = Rgb(sums.map(|sum| u8::try_from(sum / count).unwrap_or(u8::MAX)));
            for (x, y) in pixels() {
                img.put_pixel(x, y, mean);
            }
        }
    }
}

/// Draws the marks: the edge of its mask where there is one, a box, and a numbered badge.
pub fn draw_marks(img: &mut RgbImage, instances: &[Instance]) {
    for (i, inst) in instances.iter().enumerate() {
        let colour = PALETTE[i % PALETTE.len()];
        if inst.mask.is_some() {
            outline(img, inst, colour);
        }
        let (bx, by, bw, bh) = inst.bbox;
        let (left, top) = (i64::from(bx), i64::from(by));
        // Drawn within the image only, however large the box.
        let (right, bottom) = (
            (left + i64::from(bw)).min(i64::from(img.width())),
            (top + i64::from(bh)).min(i64::from(img.height())),
        );
        for t in 0..2 {
            for col in left..=right {
                put(img, (col, top + t), colour);
                put(img, (col, bottom - t), colour);
            }
            for row in top..=bottom {
                put(img, (left + t, row), colour);
                put(img, (right - t, row), colour);
            }
        }
        badge(img, (left, (top - 27).max(0)), i + 1, colour);
    }
}

/// A mark's box with a quarter of its size around it, at least 48 px a side, and enlarged so its
/// long side has at least `CLOSE_UP_PX`: a small mug's label is a few pixels in the full frame.
pub(crate) fn close_up(img: &RgbImage, (x, y, w, h): (u32, u32, u32, u32)) -> RgbImage {
    let margin = |side: u32| (side / 4).max(24);
    let (mx, my) = (margin(w), margin(h));
    // A box past the frame's edge crops to nothing rather than below zero.
    let x0 = x.saturating_sub(mx).min(img.width());
    let y0 = y.saturating_sub(my).min(img.height());
    let x1 = x.saturating_add(w).saturating_add(mx).min(img.width());
    let y1 = y.saturating_add(h).saturating_add(my).min(img.height());
    let crop = image::imageops::crop_imm(img, x0, y0, x1 - x0, y1 - y0).to_image();
    let long = crop.width().max(crop.height()).max(1);
    if long >= CLOSE_UP_PX {
        return crop;
    }
    let scale = f64::from(CLOSE_UP_PX) / f64::from(long);
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "a positive size of a few hundred pixels"
    )]
    let size = |side: u32| (f64::from(side) * scale).round() as u32;
    image::imageops::resize(
        &crop,
        size(crop.width()),
        size(crop.height()),
        image::imageops::FilterType::CatmullRom,
    )
}

/// Marks as the model reads them: number, label, score and box.
pub(crate) fn marks_json(instances: &[Instance]) -> Vec<Value> {
    instances
        .iter()
        .enumerate()
        .map(|(i, inst)| {
            let (x, y, w, h) = inst.bbox;
            let score = (f64::from(inst.score) * 100.0).round() / 100.0;
            json!({"mark": i + 1, "label": inst.label, "score": score, "box": [x, y, w, h]})
        })
        .collect()
}
