//! Shared KiCad graphical primitive geometry.
//!
//! KiCad reuses rectangle, circle, and polygon graphics in custom pads and
//! footprint copper. This module keeps fill/stroke interpretation in one place
//! so those parser paths do not drift apart.

use super::exact_xy_from_child;
use crate::geometry::{Polygon, arc_line_polygons, place_polygon, source_circle, stroke_polygon};
use crate::sexp::Sexp;
use crate::{PcbGeometryUncertainty, Scalar};

/// Read both defining points of a line, rectangle or circle. A missing
/// or invalid coordinate prevents construction and anchor selection.
pub(super) fn source_pair(
    item: &Sexp,
    first: &str,
) -> Result<[[Scalar; 2]; 2], PcbGeometryUncertainty> {
    let read = |field: &str| {
        exact_xy_from_child(item, field).ok_or_else(|| {
            crate::operations::failure(
                "kicad-graphic",
                item.list_name(),
                format!("missing or invalid {field} point"),
            )
        })
    };
    Ok([read(first)?, read("end")?])
}

/// Stroke a source line before placement. Skip coincident points and
/// nonpositive widths. An unreadable width falls through to the nested
/// width or the default.
pub(super) fn source_line(item: &Sexp, a: &[Scalar; 2], b: &[Scalar; 2]) -> Option<Polygon> {
    if a == b {
        return None;
    }
    let width = source_width(item, "0.01");
    match crate::scalar::try_compare(&width, &Scalar::zero()) {
        Ok(order) if order.is_gt() => Some(stroke_polygon(a, b, &width)),
        Ok(_) => None,
        Err(error) => Some(failed(error)),
    }
}

/// Read an exact direct or nested stroke width before using a trusted
/// decimal default. A malformed width retains the historical fallback.
pub(super) fn source_width(item: &Sexp, default: &str) -> Scalar {
    let read =
        |node: &Sexp| crate::scalar::parse_source_scalar(node.named_child("width")?.atom_at(1)?);
    read(item)
        .or_else(|| item.named_child("stroke").and_then(read))
        .unwrap_or_else(|| crate::scalar::scalar(default))
}

/// Carry an unavailable graphic through aggregation without a fabricated drawing.
pub(super) fn failed(error: PcbGeometryUncertainty) -> Polygon {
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

/// Use opposite decimal corners to define an axis-aligned ring. Filled
/// figures ignore the stroke width. Otherwise stroke each usable side.
pub(super) fn rect_polygons(
    start: &[Scalar; 2],
    end: &[Scalar; 2],
    item: &Sexp,
    filled: bool,
) -> Vec<Polygon> {
    let corners = [
        start.clone(),
        [end[0].clone(), start[1].clone()],
        end.clone(),
        [start[0].clone(), end[1].clone()],
    ];
    polygon_polygons(&corners, item, filled)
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

/// Read every xy record in order from all point lists. One invalid
/// pair invalidates the path so its neighbors cannot acquire a new edge.
pub(super) fn vertices(item: &Sexp) -> Result<Vec<[Scalar; 2]>, PcbGeometryUncertainty> {
    item.named_children("pts")
        .flat_map(|pts| pts.named_children("xy"))
        .enumerate()
        .map(|(i, xy)| {
            super::source_xy(xy)
                .map(|pair| pair.map(|v| v.value))
                .ok_or_else(|| {
                    crate::operations::failure(
                        "kicad-polygon",
                        None,
                        format!("invalid xy at vertex {}", i + 1),
                    )
                })
        })
        .collect()
}

/// Require three positions for a filled polygon. For an unfilled path,
/// stroke the source sides with perpendicular ends and a positive width.
/// Keep a two-point line open. Close longer paths once, skipping repeated
/// neighbors. Separate rectangles can leave gaps at turns.
pub(super) fn polygon_polygons(points: &[[Scalar; 2]], item: &Sexp, filled: bool) -> Vec<Polygon> {
    if filled {
        return if points.len() < 3 {
            vec![]
        } else {
            vec![Polygon::from_source_ring(points)]
        };
    }
    if points.len() < 2 {
        return vec![];
    }
    let width = source_width(item, "0.01");
    match crate::scalar::try_compare(&width, &Scalar::zero()) {
        Ok(order) if order.is_gt() => {}
        Ok(_) => return vec![],
        Err(error) => return vec![failed(error)],
    }
    let count = if points.len() == 2 { 1 } else { points.len() };
    points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .take(count)
        .filter(|(a, b)| a != b)
        .map(|(a, b)| stroke_polygon(a, b, &width))
        .collect()
}
