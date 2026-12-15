//! Shared KiCad graphical primitive geometry.
//!
//! KiCad reuses rectangle, circle, and polygon graphics in custom pads and
//! footprint copper. This module keeps fill/stroke interpretation in one place
//! so those parser paths do not drift apart.

use super::exact_xy_from_child;
use crate::geometry::{
    Polygon, arc_line_polygons, line_polygon, place_polygon, polygon_from_points, source_circle,
    stroke_polygon,
};
use crate::sexp::Sexp;
use crate::{PcbGeometryUncertainty, Scalar};

/// Read decimal endpoints and stroke a source line before placement.
/// Skip missing endpoint pairs, coincident points and nonpositive widths.
/// An unreadable width falls through to the nested width or the default.
pub(super) fn source_line(item: &Sexp) -> Option<(Polygon, [Scalar; 2])> {
    let a = exact_xy_from_child(item, "start")?;
    let b = exact_xy_from_child(item, "end")?;
    if a == b {
        return None;
    }
    let read =
        |node: &Sexp| crate::scalar::parse_source_scalar(node.named_child("width")?.atom_at(1)?);
    let width = read(item)
        .or_else(|| item.named_child("stroke").and_then(read))
        .unwrap_or_else(|| crate::scalar::scalar("0.01"));
    let anchor = super::midpoint_scalar(&a, &b);
    match crate::scalar::try_compare(&width, &Scalar::zero()) {
        Ok(order) if order.is_gt() => Some((stroke_polygon(&a, &b, &width), anchor)),
        Ok(_) => None,
        Err(error) => Some((failed(error), anchor)),
    }
}

/// Carry an unavailable graphic through aggregation without a fabricated drawing.
fn failed(error: PcbGeometryUncertainty) -> Polygon {
    Polygon::from_exact_region(
        hypercurve::CurveRegion2::empty(),
        Default::default(),
        vec![],
    )
    .with_exact_construction_error(error.to_string())
}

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

/// Compute the radius from the squared source displacement. A filled
/// disk needs no projected radius. Unfilled circles retain the historical
/// chord approximation with at least sixteen steps. Sample around the
/// local origin before translating to avoid swallowing a small radius.
/// Failure to project a positive radius cannot certify an empty graphic.
pub(super) fn circle_polygons(
    center: &[Scalar; 2],
    end: &[Scalar; 2],
    width: f64,
    filled: bool,
    segments: usize,
) -> Vec<Polygon> {
    let op = "graphic-circle-radius";
    let radius = crate::operations::evaluate(op, None, || {
        let point = |p: &[Scalar; 2]| hypercurve::Point2::new(p[0].clone(), p[1].clone());
        point(center)
            .distance_squared(&point(end))
            .sqrt()
            .map_err(|error| crate::operations::failure(op, None, error))
    });
    let radius = match radius {
        Ok(v) => v,
        Err(error) => return vec![failed(error)],
    };
    if filled {
        return vec![source_circle(center, &radius, segments)];
    }
    if radius == Scalar::zero() {
        return Vec::new();
    }
    let Some(r) = radius.to_f64_lossy().filter(|v| v.is_finite() && *v > 0.) else {
        return vec![failed(crate::operations::failure(
            op,
            None,
            "unrepresentable chord radius",
        ))];
    };
    arc_line_polygons([0., 0.], [r, 0.], 360., width, segments.max(16))
        .into_iter()
        .map(|p| place_polygon(&p, center, &Scalar::zero()))
        .collect()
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
