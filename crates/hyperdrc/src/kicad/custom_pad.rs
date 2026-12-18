//! KiCad custom-pad primitive parsing.
//!
//! Collect individual graphics in source order. The local polygon
//! approximations have no certified error or containment guarantee.
//! The pad loader applies native board placement after collection.

use crate::geometry::{
    Polygon, arc_line_polygons, bezier_line_polygons, place_polygon, transform_polygon,
};
use crate::sexp::Sexp;

use super::graphic_primitives::{
    Stroke, circle_polygons as circle_graphic_polygons, fill_enabled,
    polygon_polygons as polygon_graphic_polygons, rect_polygons as rect_graphic_polygons,
};
use super::{
    arcs::arc_center_start_angle_source, points_from_pts, text::text_bbox_polygon,
    xy_from_child_source,
};

/// Read the first primitives list using a default stroke width of
/// 0.01 mm. Closed figures default to filled. Unfilled circles request
/// 48 chords, arcs and complete cubic spans request 16, and text uses
/// an estimated box rotated about its local insertion. Lines, rectangles,
/// polygons and filled disks use source coordinates before placement.
/// Arc orientation uses the decimal triple before sampling the projected arc.
///
/// A malformed line, rectangle, circle, polygon vertex or text placement
/// blocks the pad. A consumed invalid width or a failed width projection also blocks
/// the pad. Unrecognized primitives, unusable arcs and skipped curve
/// points can omit or alter geometry. The caller uses the pad size as
/// a rectangular fallback for an empty list. A failed polygon in a
/// nonempty list reaches checked aggregation and can block the pad.
pub(super) fn custom_pad_polygons(
    pad: &Sexp,
    location: [f64; 2],
    angle_degrees: f64,
) -> Vec<Polygon<f64>> {
    let mut polygons = Vec::new();
    let Some(primitives) = pad.named_child("primitives") else {
        return polygons;
    };

    for primitive in primitives.children().iter().skip(1) {
        match primitive.list_name() {
            Some(kind @ ("gr_rect" | "gr_circle" | "gr_line")) => {
                let first = if kind == "gr_circle" {
                    "center"
                } else {
                    "start"
                };
                let [a, b] = match super::graphic_primitives::source_pair(primitive, first) {
                    Ok(points) => points,
                    Err(error) => {
                        polygons.push(super::graphic_primitives::failed(error));
                        continue;
                    }
                };
                let parts = match kind {
                    "gr_rect" => {
                        rect_graphic_polygons(&a, &b, primitive, fill_enabled(primitive, true))
                    }
                    "gr_circle" => circle_graphic_polygons(
                        &a,
                        &b,
                        primitive,
                        fill_enabled(primitive, true),
                        48,
                    ),
                    _ => super::graphic_primitives::source_line(primitive, &a, &b)
                        .into_iter()
                        .collect(),
                };
                polygons.extend(
                    parts
                        .into_iter()
                        .map(|polygon| transform_polygon(&polygon, location, angle_degrees)),
                );
            }
            Some("gr_arc") => {
                let Some(start) = xy_from_child_source(primitive, "start") else {
                    continue;
                };
                let Some(mid) = xy_from_child_source(primitive, "mid") else {
                    continue;
                };
                let Some(end) = xy_from_child_source(primitive, "end") else {
                    continue;
                };

                // Custom-pad arc polygons remain a compatibility approximation
                // for finite report consumers, but the arc degeneracy
                // predicate now consumes retained decimal-token `Real`
                // coordinates before sampling, separating certified topology
                // decisions from approximation edges.
                let Some((arc_center, arc_start, angle)) =
                    arc_center_start_angle_source(&start, &mid, &end)
                else {
                    continue;
                };
                let arc_polygons = Stroke::Copper.sample(primitive, |width| {
                    arc_line_polygons(arc_center, arc_start, angle, width, 16)
                });
                log::trace!(
                    "parsed KiCad custom-pad arc primitive: location=({:.3},{:.3}) segments={}",
                    location[0],
                    location[1],
                    arc_polygons.len()
                );
                polygons.extend(
                    arc_polygons
                        .into_iter()
                        .map(|polygon| transform_polygon(&polygon, location, angle_degrees)),
                );
            }
            Some("gr_poly") => {
                let filled = fill_enabled(primitive, true);
                let poly_polygons = match super::graphic_primitives::vertices(primitive) {
                    Ok(points) => polygon_graphic_polygons(&points, primitive, filled),
                    Err(error) => vec![super::graphic_primitives::failed(error)],
                };
                polygons.extend(
                    poly_polygons
                        .into_iter()
                        .map(|polygon| transform_polygon(&polygon, location, angle_degrees)),
                );
            }
            Some("bezier" | "fp_curve" | "gr_curve") => {
                let points = points_from_pts(primitive);

                let curve_polygons = Stroke::Copper
                    .sample(primitive, |width| bezier_line_polygons(&points, width, 16));
                log::trace!(
                    "parsed KiCad custom-pad Bezier primitive: location=({:.3},{:.3}) control_points={} segments={}",
                    location[0],
                    location[1],
                    points.len(),
                    curve_polygons.len()
                );
                polygons.extend(
                    curve_polygons
                        .into_iter()
                        .map(|polygon| transform_polygon(&polygon, location, angle_degrees)),
                );
            }
            Some("gr_text" | "fp_text") => {
                if let Some(polygon) = text_bbox_polygon(primitive) {
                    let placed = match super::pads::Placement::parse(primitive, "text at") {
                        Ok(at) => place_polygon(&polygon, &at.center, &(-at.angle)),
                        Err(error) => super::graphic_primitives::failed(error),
                    };
                    polygons.push(transform_polygon(&placed, location, angle_degrees));
                }
            }
            _ => {}
        }
    }

    polygons
}
