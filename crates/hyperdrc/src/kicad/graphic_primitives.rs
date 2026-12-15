//! Shared KiCad graphical primitive geometry.
//!
//! KiCad reuses rectangle, circle, and polygon graphics in custom pads and
//! footprint copper. This module keeps fill/stroke interpretation in one place
//! so those parser paths do not drift apart.

use crate::geometry::{
    Polygon, arc_line_polygons, circle_polygon, line_polygon, polygon_from_points,
};
use crate::sexp::Sexp;

/// Accept the literal fill atoms `yes`, `solid` and `true`. Every other
/// readable atom disables fill. Use the caller's default only when the
/// first fill field has no readable value.
pub(super) fn fill_enabled(item: &Sexp, default_filled: bool) -> bool {
    item.named_child("fill")
        .and_then(|fill| fill.atom_at(1))
        .map(|fill| matches!(fill, "yes" | "solid" | "true"))
        .unwrap_or(default_filled)
}

/// Use opposite corners to form an axis-aligned ring. Filled figures
/// ignore the stroke width. Otherwise stroke each usable side separately.
pub(super) fn rect_polygons(
    start: [f64; 2],
    end: [f64; 2],
    width: f64,
    filled: bool,
) -> Vec<Polygon<f64>> {
    let corners = [start, [end[0], start[1]], end, [start[0], end[1]]];
    if filled {
        return vec![polygon_from_points(corners.to_vec())];
    }

    closed_stroke_polygons(&corners, width)
}

/// Estimate the radius from projected points. A filled circle uses this
/// binary value as its native radius. An unfilled positive-radius circle
/// starts on the positive X axis and requests at least sixteen chords.
/// Rounded norms and start coordinates can collapse or overflow. Chords
/// carry no containment guarantee. Check each emitted polygon for failure.
pub(super) fn circle_polygons(
    center: [f64; 2],
    end: [f64; 2],
    width: f64,
    filled: bool,
    segments: usize,
) -> Vec<Polygon<f64>> {
    let radius = distance(center, end);
    if filled {
        return vec![circle_polygon(center, radius, segments.max(16))];
    }
    if radius <= 0.0 {
        return Vec::new();
    }

    arc_line_polygons(
        center,
        [center[0] + radius, center[1]],
        360.0,
        width,
        segments.max(16),
    )
}

/// Require three positions for a filled polygon. Otherwise stroke
/// the supplied path, closing it only for three or more positions.
pub(super) fn polygon_polygons(points: &[[f64; 2]], width: f64, filled: bool) -> Vec<Polygon<f64>> {
    if filled {
        if points.len() < 3 {
            return Vec::new();
        }
        return vec![polygon_from_points(points.to_vec())];
    }

    closed_stroke_polygons(points, width)
}

/// Stroke consecutive pairs with positive finite width. Skip unusable
/// segments, keep a two-point line open and avoid a second closing edge.
/// Rectangular strokes can leave gaps at turns.
fn closed_stroke_polygons(points: &[[f64; 2]], width: f64) -> Vec<Polygon<f64>> {
    if points.len() < 2 || width <= 0.0 || !width.is_finite() {
        return Vec::new();
    }

    let mut polygons = points
        .windows(2)
        .filter_map(|edge| line_polygon(edge[0], edge[1], width))
        .collect::<Vec<_>>();

    if points.len() >= 3
        && let (Some(first), Some(last)) = (points.first(), points.last())
        && first != last
        && let Some(closing) = line_polygon(*last, *first, width)
    {
        polygons.push(closing);
    }

    polygons
}

/// Binary64 norm of the projected displacement. The sum of squares
/// can overflow or underflow even when the distance is representable.
fn distance(start: [f64; 2], end: [f64; 2]) -> f64 {
    let dx = end[0] - start[0];
    let dy = end[1] - start[1];
    (dx * dx + dy * dy).sqrt()
}
