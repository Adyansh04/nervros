//! Pictures from any image topic: a view of its own for each, and with the camera's lens beside it
//! the picture in the world too, a depth image as the points it saw.

use rerun::ChannelDatatype::{F32, U8, U16};
use rerun::ColorModel::{BGR, BGRA, L, RGB, RGBA};

use crate::cdr::Val;
use crate::draw::{Blank, Canvas, Done, Draw, Look};
use crate::f32s;
use crate::layers::slug;

/// How many pictures wait for the camera's lens before one is drawn without.
const PATIENCE: u32 = 10;

struct Picture {
    /// Where its view shows it when there is no lens to place it by.
    flat: String,
    info: String,
    lens: Option<rerun::Pinhole>,
    waited: u32,
    /// The entity the view shows, once it is drawn.
    shown: Option<String>,
}

#[expect(clippy::needless_pass_by_value, reason = "as every drawer is made")]
pub(crate) fn image(look: Look) -> Box<dyn Draw> {
    // The lens is sent beside the picture: `/camera/color/image_raw` and `/camera/color/camera_info`.
    let folder = look.topic.trim_end_matches("/compressed");
    let folder = folder.trim_end_matches("/compressedDepth");
    let folder = folder.rsplit_once('/').map_or("", |(f, _)| f);
    Box::new(Picture {
        flat: format!("/pictures/{}", slug(look.topic.trim_start_matches('/'))),
        info: format!("{folder}/camera_info"),
        lens: None,
        waited: 0,
        shown: None,
    })
}

impl Draw for Picture {
    fn draw(&mut self, on: &Canvas<'_>, msg: Val) -> Done {
        if msg["k"] != Val::Null {
            self.lens = pinhole(&msg);
            return Ok(());
        }
        let picture = decode(&msg)?;
        if self.lens.is_none() && self.waited < PATIENCE {
            self.waited += 1;
            return Ok(());
        }
        let placed = self.lens.is_some() && on.place(&msg).is_ok();
        let path = if placed {
            on.path.to_owned()
        } else {
            self.flat.clone()
        };
        if self.shown.as_deref() != Some(&path) {
            if let Some(lens) = self.lens.as_ref().filter(|_| placed) {
                on.put("", lens);
            }
            self.shown = Some(path.clone());
        }
        match &picture {
            Shown::Whole(p) => crate::put_static(on.rec, &path, p),
            Shown::Packed(p) => crate::put_static(on.rec, &path, p),
            Shown::Depth(p) => crate::put_static(on.rec, &path, p),
            Shown::PackedDepth(p) => crate::put_static(on.rec, &path, p),
        }
        Ok(())
    }

    fn beside(&self) -> Vec<(String, &'static str)> {
        vec![(self.info.clone(), "sensor_msgs/msg/CameraInfo")]
    }

    fn picture(&self) -> Option<String> {
        self.shown.clone()
    }

    fn cleared(&mut self) {
        self.shown = None;
    }
}

enum Shown {
    Whole(rerun::Image),
    Packed(rerun::EncodedImage),
    Depth(rerun::DepthImage),
    PackedDepth(rerun::archetypes::EncodedDepthImage),
}

/// The lens a `CameraInfo` describes; none for a camera that is not calibrated.
pub(crate) fn pinhole(msg: &Val) -> Option<rerun::Pinhole> {
    let k = msg["k"].floats();
    let (w, h) = (msg["width"].as_f64()?, msg["height"].as_f64()?);
    if k.len() != 9 || k[0] <= 0.0 || w <= 0.0 || h <= 0.0 {
        return None;
    }
    let [fx, fy, cx, cy] = f32s([k[0], k[4], k[2], k[5]]);
    Some(
        rerun::Pinhole::from_focal_length_and_resolution([fx, fy], f32s([w, h]))
            .with_principal_point([cx, cy])
            .with_image_plane_distance(0.4),
    )
}

/// The picture of an `Image` or a `CompressedImage`, as the viewer takes it.
fn decode(msg: &Val) -> Result<Shown, Blank> {
    if let Some(format) = msg["format"].as_str() {
        let data = msg["data"].bytes().into_owned();
        // `image_transport` puts 12 bytes of its own before a packed depth image.
        if format.contains("compressedDepth") {
            let packed = data.get(12..).unwrap_or_default().to_vec();
            let meter = if format.starts_with("32FC1") {
                1.0
            } else {
                1000.0
            };
            return Ok(Shown::PackedDepth(
                rerun::archetypes::EncodedDepthImage::from_file_contents(packed).with_meter(meter),
            ));
        }
        return Ok(Shown::Packed(rerun::EncodedImage::from_file_contents(data)));
    }
    let size = ["width", "height"].map(|n| {
        let pixels = msg[n].as_u64().and_then(|v| u32::try_from(v).ok());
        pixels.unwrap_or(0)
    });
    let encoding = msg["encoding"].as_str().unwrap_or_default();
    let (model, sort) = match encoding {
        "rgb8" | "8UC3" => (RGB, U8),
        "bgr8" => (BGR, U8),
        "rgba8" => (RGBA, U8),
        "bgra8" | "8UC4" => (BGRA, U8),
        "mono8" | "8UC1" => (L, U8),
        "mono16" => (L, U16),
        // Bayer patterns read as grey: every pixel is there, its colour is not.
        e if e.starts_with("bayer") && e.ends_with('8') => (L, U8),
        "16UC1" => (L, U16),
        "32FC1" => (L, F32),
        _ => return Err(Blank::Nothing(format!("a picture encoded as `{encoding}`"))),
    };
    let deep = matches!(encoding, "16UC1" | "32FC1");
    let bytes = rows(msg, size, sort.bits() / 8 * model.num_channels())
        .ok_or_else(|| Blank::Nothing("a picture with rows missing".to_owned()))?;
    if deep {
        let meter = if sort == U16 { 1000.0 } else { 1.0 };
        return Ok(Shown::Depth(
            rerun::DepthImage::from_data_type_and_bytes(bytes, size, sort).with_meter(meter),
        ));
    }
    Ok(Shown::Whole(rerun::Image::from_color_model_and_bytes(
        bytes, size, model, sort,
    )))
}

/// The picture's bytes without what pads each row, `pixel` bytes a pixel, in this machine's order.
fn rows(msg: &Val, [width, height]: [u32; 2], pixel: usize) -> Option<Vec<u8>> {
    let data = msg["data"].bytes();
    let line = usize::try_from(width).ok()? * pixel;
    let step = usize::try_from(msg["step"].as_u64()?).ok()?;
    let height = usize::try_from(height).ok()?;
    if line == 0 || step < line || data.len() < step * height.saturating_sub(1) + line {
        return None;
    }
    if step == line {
        return Some(data[..line * height].to_vec());
    }
    Some(
        data.chunks(step)
            .take(height)
            .flat_map(|r| &r[..line])
            .copied()
            .collect(),
    )
}

/// A camera's lens where the camera is, as the frustum it sees.
pub(crate) fn lens(on: &Canvas<'_>, look: &Look, msg: &Val) -> Done {
    let Some(pinhole) = pinhole(msg) else {
        return Err(Blank::Nothing("a camera that is not calibrated".to_owned()));
    };
    on.place(msg)?;
    on.put("lens", &pinhole.with_color(look.rgb()));
    Ok(())
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    #[test]
    fn a_padded_picture_loses_its_padding() {
        let mut msg = Val::from(&json!({"width": 2, "height": 2, "step": 3, "encoding": "mono8"}));
        msg.set("data", Val::Bytes(vec![1, 2, 0, 3, 4]));
        assert_eq!(rows(&msg, [2, 2], 1).unwrap(), [1, 2, 3, 4]);
        assert!(matches!(decode(&msg), Ok(Shown::Whole(_))));
        msg.set("data", Val::Bytes(vec![1, 2]));
        assert!(decode(&msg).is_err());
        msg.set("encoding", Val::Str("yuv_odd".to_owned()));
        assert!(decode(&msg).is_err());
    }

    #[test]
    fn a_camera_info_gives_the_lens() {
        let info = |k: f64| json!({"width": 848, "height": 480, "k": [k, 0.0, 424.0, 0.0, k, 240.0, 0.0, 0.0, 1.0]});
        assert!(pinhole(&Val::from(&info(600.5))).is_some());
        assert!(pinhole(&Val::from(&info(0.0))).is_none(), "not calibrated");
    }

    #[test]
    fn the_lens_is_looked_for_beside_the_picture() {
        let beside = |topic: &str| {
            let look = Look {
                topic: topic.to_owned(),
                ..Look::default()
            };
            image(look).beside()[0].0.clone()
        };
        assert_eq!(
            beside("/camera/color/image_raw"),
            "/camera/color/camera_info"
        );
        assert_eq!(beside("/cam/image_raw/compressed"), "/cam/camera_info");
        assert_eq!(beside("/image"), "/camera_info");
    }
}
