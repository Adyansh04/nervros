//! Keeps the whole map in view as the panels around the views change their shape, until the
//! operator turns or moves a view by hand.

use rerun::external::egui::{self, Rect, Vec2};

use super::Gui;

/// Views this much wider or narrower than those the map was framed in frame it anew.
const CHANGED: f32 = 0.1;
/// How many frames the views keep a shape before the map is framed in it: a panel that unfolds or
/// is dragged wider passes through many.
const SETTLED: u8 = 4;

#[derive(Debug, Default)]
pub(super) struct Framing {
    /// The views' width over their height when the map was framed.
    framed: Option<f32>,
    /// Their shape in the last frame, and for how many frames they have had it.
    last: (f32, u8),
    /// The operator has turned or moved a view, which then stays as they have it.
    touched: bool,
}

impl Framing {
    /// Takes the shape of views of `size`, while a button is `held` or not. Whether the map is to
    /// be framed anew in them, and whether that waits for the shape to settle.
    fn takes(&mut self, size: Vec2, held: bool) -> (bool, bool) {
        if size.x < 1.0 || size.y < 1.0 {
            return (false, false);
        }
        let shape = size.x / size.y;
        let kept = (shape / self.last.0 - 1.0).abs() < 0.005 && !held;
        self.last = (
            shape,
            if kept {
                self.last.1.saturating_add(1)
            } else {
                0
            },
        );
        let framed = *self.framed.get_or_insert(shape);
        if (shape / framed - 1.0).abs() < CHANGED || self.touched {
            return (false, false);
        }
        let settled = self.last.1 >= SETTLED;
        if settled {
            self.framed = Some(shape);
        }
        (settled, !settled)
    }
}

impl Gui {
    /// Frames the map anew once the views at `area` have kept a new shape.
    pub(super) fn keep_framed(&mut self, ui: &egui::Ui, area: Rect) {
        let (held, by_hand) = ui.input(|i| {
            let from = i.pointer.press_origin();
            let dragged =
                i.pointer.is_decidedly_dragging() && from.is_some_and(|p| within(area, p));
            let over = i.pointer.latest_pos().is_some_and(|p| within(area, p));
            let rolled =
                over && (i.smooth_scroll_delta().y != 0.0 || (i.zoom_delta() - 1.0).abs() > 1e-3);
            (i.pointer.any_down(), dragged || rolled)
        });
        self.framing.touched |= by_hand;
        let (due, waits) = self.framing.takes(area.size(), held);
        if due {
            self.bridge.reset_layout();
        }
        if waits {
            ui.ctx().request_repaint();
        }
    }

    /// Puts the views' panes back and frames the map, or the followed robot, in them.
    pub(super) fn views_back(&mut self) {
        self.bridge.reset_layout();
        self.framing = Framing::default();
    }

    pub(super) fn follow_robot(&mut self, on: bool) {
        self.bridge.follow(on);
        self.framing = Framing::default();
    }
}

/// Whether `p` is in the views, their edges left out: a press there drags a panel wider.
fn within(area: Rect, p: egui::Pos2) -> bool {
    area.shrink(8.0).contains(p)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// How often the map is framed anew over these sizes, one a frame.
    fn framed(framing: &mut Framing, sizes: &[(f32, bool)], frames: usize) -> usize {
        sizes
            .iter()
            .flat_map(|s| std::iter::repeat_n(*s, frames))
            .filter(|(width, held)| framing.takes(Vec2::new(*width, 400.0), *held).0)
            .count()
    }

    #[test]
    fn a_new_shape_that_holds_is_framed_once() {
        let mut framing = Framing::default();
        assert_eq!(
            framed(&mut framing, &[(800.0, false)], 10),
            0,
            "as it began"
        );
        assert_eq!(
            framed(&mut framing, &[(820.0, false)], 10),
            0,
            "hardly another"
        );
        assert_eq!(framed(&mut framing, &[(500.0, false)], 10), 1);
    }

    #[test]
    fn an_edge_that_is_dragged_frames_when_it_is_let_go() {
        let mut framing = Framing::default();
        framed(&mut framing, &[(800.0, false)], 10);
        let dragged: Vec<(f32, bool)> = (0u8..30)
            .map(|n| (800.0 - 10.0 * f32::from(n), true))
            .collect();
        assert_eq!(framed(&mut framing, &dragged, 6), 0);
        assert_eq!(framed(&mut framing, &[(510.0, false)], 10), 1);
    }

    #[test]
    fn a_view_turned_by_hand_stays() {
        let mut framing = Framing::default();
        framed(&mut framing, &[(800.0, false)], 10);
        framing.touched = true;
        assert_eq!(framed(&mut framing, &[(500.0, false)], 10), 0);
    }
}
