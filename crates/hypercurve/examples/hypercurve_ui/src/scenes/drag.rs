//! Primary-button editing and panning shared by single and compound plots.

use crate::geometry::{Polyline, Vertex};
use crate::plotting::{PlotScale, find_near_vertex};
use egui::{PointerButton, Vec2};
use egui_plot::{PlotTransform, PlotUi};

/// One gesture owned by the plot, with a diagnostic retained through release.
#[derive(Default)]
pub(super) struct DragState {
    /// The original selection and scale until the plot loses the drag.
    capture: Option<Capture>,
    /// Most recent rejected move, cleared by the next accepted move.
    pub(super) error: Option<String>,
}

/// Anchor each move to the press so rejected steps do not accumulate drift.
struct Capture {
    /// Maps the total displacement using the axes at drag start.
    transform: PlotTransform,
    /// Conversion used for both the initial hit and all subsequent edits.
    scale: PlotScale,
    /// A press outside every visible handle pans the original bounds.
    target: Option<Handle>,
}

/// One table slot in the displayed operand and role order.
struct Handle {
    /// Index of the loop list, distinguishing operands and holes.
    group: usize,
    /// Loop index inside that list.
    wire: usize,
    /// Flattened handle index in the selected loop.
    index: usize,
    /// Position before applying any part of this gesture.
    origin: Vertex,
}

impl DragState {
    /// Only the primary drag of this plot can change visible sources.
    /// Resolve ties in display order. Empty lists still allow panning.
    pub(super) fn update(
        &mut self,
        plot: &mut PlotUi<'_>,
        scale: PlotScale,
        groups: &mut [&mut [Polyline]],
    ) {
        let response = plot.response();
        if !response.dragged_by(PointerButton::Primary) {
            self.capture = None;
            return;
        }
        if response.drag_started() {
            let Some(pos) = plot.ctx().input(|i| i.pointer.press_origin()) else {
                return;
            };
            let target = groups.iter().enumerate().find_map(|(group, wires)| {
                let (wire, index) = find_near_vertex(plot, scale, pos, wires)?;
                Some(Handle {
                    group,
                    wire,
                    index,
                    origin: wires[wire].handle(index)?,
                })
            });
            self.capture = Some(Capture {
                transform: *plot.transform(),
                scale,
                target,
            });
        }
        if let (Some(capture), Some(delta)) = (&self.capture, response.total_drag_delta()) {
            self.error = capture.apply(plot, groups, delta).err();
        }
    }
}

impl Capture {
    /// Convert screen points as a fraction of each signed axis span.
    /// Narrowing a plot slope to binary32 can erase a finite displacement
    /// or turn even a stationary coordinate into NaN.
    fn apply(
        &self,
        plot: &mut PlotUi<'_>,
        groups: &mut [&mut [Polyline]],
        delta: Vec2,
    ) -> Result<(), String> {
        let frame = self.transform.frame();
        let mut bounds = *self.transform.bounds();
        let [sx, sy] = self.transform.dpos_dvalue();
        let dx = f64::from(delta.x) / f64::from(frame.width()) * bounds.width().copysign(sx);
        let dy = f64::from(delta.y) / f64::from(frame.height()) * bounds.height().copysign(sy);
        if !dx.is_finite()
            || !dy.is_finite()
            || (delta.x != 0. && dx == 0.)
            || (delta.y != 0. && dy == 0.)
        {
            return Err("Drag displacement is outside the display coordinate range".into());
        }
        if let Some(h) = &self.target {
            let wire = groups
                .get_mut(h.group)
                .and_then(|group| group.get_mut(h.wire))
                .ok_or("Missing drag loop")?;
            let [x, y] = self.scale.moved([h.origin.x, h.origin.y], [dx, dy]);
            if (dx != 0. && x == h.origin.x) || (dy != 0. && y == h.origin.y) {
                return Err("Drag is smaller than the coordinate spacing".into());
            }
            wire.drag_handle(h.index, x, y)?;
        } else {
            bounds.translate((-dx, -dy));
            if !bounds.is_valid() || !bounds.width().is_finite() || !bounds.height().is_finite() {
                return Err("Pan would exceed the plot range".into());
            }
            plot.set_plot_bounds(bounds);
        }
        Ok(())
    }
}

#[cfg(test)]
mod pointer_tests {
    //! Exercise capture and conversion on real egui frames without a display server.
    use super::*;
    use egui::{Event, PointerButton, Pos2, Vec2};
    use egui_plot::{Plot, PlotPoint, PlotTransform};

    /// Run one frame of a plot with fixed initial ranges and no axes.
    fn frame(
        ctx: &egui::Context,
        drag: &mut DragState,
        groups: &mut [&mut [Polyline]],
        extent: f64,
        events: Vec<Event>,
    ) -> PlotTransform {
        let mut transform = None;
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, Vec2::splat(528.0))),
            events,
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let response = Plot::new("drag")
                    .allow_drag(false)
                    .show_axes(false)
                    .show_grid(false)
                    .default_x_bounds(-extent, extent)
                    .default_y_bounds(-extent, extent)
                    .show(ui, |plot| {
                        drag.update(plot, PlotScale::MODEL, groups);
                    });
                transform = Some(response.transform);
            });
        });
        transform.unwrap()
    }

    /// One primary pointer transition at a known screen coordinate.
    fn button(pos: Pos2, pressed: bool) -> Event {
        Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        }
    }

    /// Recover a finite coordinate change even when plot units per
    /// screen point overflow or underflow binary32.
    fn check_scale(extent: f64) {
        let mut wire = Polyline::new();
        wire.add(0., 0., 0.);
        wire.add(extent, extent, 0.);
        let groups = &mut [std::slice::from_mut(&mut wire)];
        let ctx = egui::Context::default();
        let mut drag = DragState::default();
        let transform = frame(&ctx, &mut drag, groups, extent, vec![]);
        let origin = transform.position_from_point(&PlotPoint::new(0., 0.));
        let next = origin + egui::vec2(32., 0.);
        frame(
            &ctx,
            &mut drag,
            groups,
            extent,
            vec![Event::PointerMoved(origin), button(origin, true)],
        );
        frame(
            &ctx,
            &mut drag,
            groups,
            extent,
            vec![Event::PointerMoved(next)],
        );
        let moved = groups[0][0].handle(0).unwrap();
        let expected = 32.0 * transform.bounds().width() / f64::from(transform.frame().width());
        assert!(
            (moved.x / expected - 1.).abs() <= 2.0 * f64::EPSILON,
            "{moved:?}, expected {expected}"
        );
        assert_eq!(moved.y, 0.);
        frame(&ctx, &mut drag, groups, extent, vec![button(next, false)]);
        wire.validate_editor_record(false).unwrap();
    }

    /// Wide bounds previously narrowed a finite slope to zero.
    #[test]
    fn pointer_drag_crosses_a_wide_chart() {
        check_scale(1e100);
    }

    /// Narrow bounds previously narrowed a finite slope to infinity.
    #[test]
    fn pointer_drag_crosses_a_narrow_chart() {
        check_scale(1e-100);
    }

    /// A rejected collapsed edge leaves both operands alone. Recovery
    /// uses the press origin in the second operand's hole list.
    #[test]
    fn pointer_drag_retries_in_the_captured_group() {
        let mut first = Polyline::closed(&[(-3., 0., 0.), (-2., 0., 0.), (-2., 2., 0.)]);
        let original = first.clone();
        let mut hole = Polyline::closed(&[(0., 0., 0.), (1., 0., 0.), (1., 2., 0.)]).marked_hole();
        let before = hole.clone();
        let groups = &mut [
            std::slice::from_mut(&mut first),
            &mut [],
            &mut [],
            std::slice::from_mut(&mut hole),
        ];
        let ctx = egui::Context::default();
        let mut drag = DragState::default();
        let transform = frame(&ctx, &mut drag, groups, 8., vec![]);
        let origin = transform.position_from_point(&PlotPoint::new(0., 0.));
        let end = origin + egui::vec2(64., 32.);
        frame(
            &ctx,
            &mut drag,
            groups,
            8.,
            vec![Event::PointerMoved(origin), button(origin, true)],
        );
        frame(
            &ctx,
            &mut drag,
            groups,
            8.,
            vec![Event::PointerMoved(origin + egui::vec2(32., 0.))],
        );
        assert!(drag.error.is_some());
        assert_eq!(groups[3][0], before);
        frame(&ctx, &mut drag, groups, 8., vec![Event::PointerMoved(end)]);
        assert!(drag.error.is_none());
        frame(&ctx, &mut drag, groups, 8., vec![button(end, false)]);
        assert!(drag.capture.is_none());
        assert_eq!(first, original);
        assert_eq!(hole.handle(0), Some(Vertex::new(2., -1., 0.)));
        assert!(hole.is_hole);
        hole.validate_editor_record(true).unwrap();
    }

    /// With no editable layers, move the viewport at either scale and
    /// preserve the original span through multiple frames.
    #[test]
    fn pointer_drag_pans_without_editable_sources() {
        for extent in [1e100, 1e-100] {
            let ctx = egui::Context::default();
            let mut drag = DragState::default();
            let initial = frame(&ctx, &mut drag, &mut [], extent, vec![]);
            let origin = initial.frame().center();
            frame(
                &ctx,
                &mut drag,
                &mut [],
                extent,
                vec![Event::PointerMoved(origin), button(origin, true)],
            );
            for steps in [1., 2.] {
                let pos = origin + egui::vec2(32., -32.) * steps;
                let current = frame(
                    &ctx,
                    &mut drag,
                    &mut [],
                    extent,
                    vec![Event::PointerMoved(pos)],
                );
                assert!(drag.error.is_none());
                for v in current.bounds().min() {
                    assert!((v / extent + 1. + f64::from(steps) / 8.).abs() < 1e-14);
                }
                for v in current.bounds().max() {
                    assert!((v / extent - 1. + f64::from(steps) / 8.).abs() < 1e-14);
                }
            }
        }
    }

    /// A secondary press over a handle must not claim an editor gesture.
    #[test]
    fn pointer_drag_ignores_secondary_button() {
        let mut wire = Polyline::closed(&[(0., 0., 0.), (1., 0., 0.), (1., 2., 0.)]);
        let original = wire.clone();
        let groups = &mut [std::slice::from_mut(&mut wire)];
        let ctx = egui::Context::default();
        let mut drag = DragState::default();
        let origin = frame(&ctx, &mut drag, groups, 8., vec![]).frame().center();
        frame(
            &ctx,
            &mut drag,
            groups,
            8.,
            vec![
                Event::PointerMoved(origin),
                Event::PointerButton {
                    pos: origin,
                    button: PointerButton::Secondary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        frame(
            &ctx,
            &mut drag,
            groups,
            8.,
            vec![Event::PointerMoved(origin + egui::vec2(64., 0.))],
        );
        assert!(drag.capture.is_none());
        assert_eq!(wire, original);
    }

    /// Hit an actual displayed endpoint after auto-fit. Moving it must
    /// undo the display scale before the editor lifts the new coordinate.
    #[test]
    fn pointer_drag_inverts_the_automatic_scale() {
        use crate::plotting::show_editor;
        for extent in [2.0_f64.powi(-1010), 2.0_f64.powi(1010)] {
            let ctx = egui::Context::default();
            let mut drag = DragState::default();
            let mut wire = Polyline::new();
            wire.add(-extent, -extent, 0.);
            wire.add(extent, extent, 0.);
            let mut render = |events| {
                let mut result = None;
                let input = egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, Vec2::splat(700.))),
                    events,
                    ..Default::default()
                };
                let _ = ctx.run(input, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        let plot = show_editor(ui, "scaled", |plot, layers, scale| {
                            drag.update(plot, scale, &mut [std::slice::from_mut(&mut wire)]);
                            layers.polyline(
                                "source",
                                &wire,
                                egui::Color32::WHITE,
                                None,
                                Some(egui::Color32::WHITE),
                            );
                            plot.screen_from_plot(PlotPoint::from(scale.project([extent, extent])))
                        });
                        result = Some((plot.inner, plot.transform));
                    });
                });
                result.unwrap()
            };
            render(vec![]);
            render(vec![]);
            let (origin, transform) = render(vec![]);
            assert!(transform.frame().contains(origin));
            let delta = (transform.frame().center() - origin) * 0.5;
            render(vec![Event::PointerMoved(origin), button(origin, true)]);
            render(vec![Event::PointerMoved(origin + delta)]);
            assert!(drag.error.is_none(), "{:?}", drag.error);
            let moved = wire.handle(1).unwrap();
            for component in [moved.x, moved.y] {
                assert!(
                    (component / extent - 0.5).abs() < 1e-5,
                    "{moved:?}, extent {extent}"
                );
            }
            assert_eq!(wire.handle(0), Some(Vertex::new(-extent, -extent, 0.)));
            wire.validate_editor_record(false).unwrap();
        }
    }
}
