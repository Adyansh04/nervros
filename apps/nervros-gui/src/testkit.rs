//! What the window's tests share: the viewer's style, and snapshots that tolerate CI's renderer.

use rerun::external::egui;

/// A window of `size` that draws `draw` in the app's style, run once.
pub fn harness<'a>(
    size: egui::Vec2,
    mut draw: impl FnMut(&mut egui::Ui) + 'a,
) -> egui_kittest::Harness<'a> {
    let mut styled = false;
    let mut harness = egui_kittest::Harness::builder()
        .wgpu()
        .with_size(size)
        .build_ui(move |ui| {
            // The letters are there from the frame after they are installed.
            if styled {
                crate::theme::apply(ui);
                draw(ui);
            } else {
                style_for_tests(ui.ctx());
                styled = true;
            }
        });
    // Not until it rests: what runs keeps asking for the next frame.
    harness.run_steps(3);
    harness
}

/// Applies `re_ui`'s style for tests that draw widgets without the viewer.
fn style_for_tests(ctx: &egui::Context) {
    rerun::external::re_ui::apply_style_and_install_loaders(ctx);
    crate::theme::install(ctx);
}

/// How far CI's software rasterizer may differ from the GPU the snapshots come from: its
/// anti-aliasing moves edge pixels a little, while a moved or missing element moves many.
const CI_THRESHOLD: f32 = 4.0;
/// Pixels CI's renderer may draw past [`CI_THRESHOLD`]: the edges of text and rounded corners.
const CI_PIXELS: usize = 2000;

/// Compares a render with its stored snapshot. CI draws with the lavapipe software rasterizer,
/// which anti-aliases differently: there the match is looser, but a changed screen still fails.
pub fn compare<S>(
    harness: &mut egui_kittest::Harness<'_, S>,
    name: &str,
    options: &egui_kittest::SnapshotOptions,
) {
    if std::env::var_os("CI").is_some() {
        let loose = options
            .clone()
            .threshold(CI_THRESHOLD)
            .max_failed_pixels(CI_PIXELS);
        harness.try_snapshot_options(name, &loose).unwrap();
    } else {
        harness.try_snapshot_options(name, options).unwrap();
    }
}
