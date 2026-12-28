//! Shared KiCad graphical primitive geometry.
//!
//! KiCad reuses rectangle, circle, and polygon graphics in custom pads and
//! footprint copper. This module keeps fill/stroke interpretation in one place
//! so those parser paths do not drift apart.

use super::exact_xy_from_child;
use crate::geometry::{
    Polygon, arc_line_polygons, bezier_line_polygons, place_polygon, source_circle, stroke_polygon,
};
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

/// Distinguish copper strokes from the minimum width of a board screen.
pub(super) enum Stroke {
    /// Footprint and custom-pad artwork defaults to 0.01 mm. Zero has no area.
    Copper,
    /// Panel lines and sampled board curves default to 0.05 mm with a 0.01 mm floor.
    Board,
}

impl Stroke {
    /// Select the direct declaration before nested stroke widths. A missing
    /// declaration uses the role default. Reject duplicate declarations at
    /// the selected level, extra operands, malformed scalars and negative
    /// widths before applying any minimum.
    pub(super) fn width(&self, item: &Sexp) -> Result<Scalar, PcbGeometryUncertainty> {
        let invalid =
            |detail| crate::operations::failure("kicad-graphic-width", item.list_name(), detail);
        let mut direct = item.named_children("width");
        let mut nested = item
            .named_children("stroke")
            .flat_map(|s| s.named_children("width"));
        let (field, duplicate) = if let Some(field) = direct.next() {
            (field, direct.next())
        } else if let Some(field) = nested.next() {
            (field, nested.next())
        } else {
            return Ok(crate::scalar::scalar(match self {
                Self::Copper => "0.01",
                Self::Board => "0.05",
            }));
        };
        if duplicate.is_some() || field.children().len() != 2 {
            return Err(invalid("expected one width with a single value"));
        }
        let width = field
            .atom_at(1)
            .and_then(crate::scalar::parse_source_scalar)
            .ok_or_else(|| invalid("invalid width"))?;
        if crate::scalar::try_compare(&width, &Scalar::zero())?.is_lt() {
            return Err(invalid("negative width"));
        }
        if let Self::Board = self {
            let floor = crate::scalar::scalar("0.01");
            if crate::scalar::try_compare(&width, &floor)?.is_lt() {
                return Ok(floor);
            }
        }
        Ok(width)
    }

    /// Board profiles and pad primitives need no footprint marker.
    /// Keep failures in the polygon list so aggregation cannot drop
    /// the graphic or substitute the pad rectangle.
    pub(super) fn curve_polygons(&self, item: &Sexp) -> Vec<Polygon> {
        match self.sample_curve(item) {
            Ok((_, strokes)) => strokes,
            Err(error) => vec![failed(error)],
        }
    }

    /// Sample a three-point arc or a chain of connected cubics. Board
    /// graphics request 24 chords per span, copper requests 16. A broken
    /// span invalidates the whole graphic. Board graphics omit proved
    /// collinear arcs. Copper arcs require a unique circumcircle.
    /// Return the exact chord midpoint or first control for placement.
    /// Chords have no certified error or topology guarantee.
    pub(super) fn sample_curve(
        &self,
        item: &Sexp,
    ) -> Result<([Scalar; 2], Vec<Polygon>), PcbGeometryUncertainty> {
        let segments = match self {
            Self::Board => 24,
            Self::Copper => 16,
        };
        let invalid = |detail| crate::operations::failure("kicad-curve", item.list_name(), detail);
        if matches!(item.list_name(), Some("fp_arc" | "gr_arc")) {
            let point = |name| {
                let mut fields = item.named_children(name);
                if fields
                    .next()
                    .is_none_or(|field| field.children().len() != 3)
                    || fields.next().is_some()
                {
                    return Err(invalid(format!("expected one {name} pair")));
                }
                super::xy_from_child_source(item, name)
                    .ok_or_else(|| invalid(format!("missing or invalid {name} point")))
            };
            let first = if matches!(self, Self::Board) && item.named_child("start").is_none() {
                "center"
            } else {
                "start"
            };
            let start = point(first)?;
            let mid = point("mid")?;
            let end = point("end")?;
            let anchor = super::midpoint_scalar(&start.exact, &end.exact);
            let Some((center, from, sweep)) =
                super::arcs::arc_center_start_angle_source(&start, &mid, &end)?
            else {
                return match self {
                    Self::Board => Ok((anchor, vec![])),
                    Self::Copper => Err(invalid("collinear copper arc".to_string())),
                };
            };
            return Ok((
                anchor,
                self.sample(item, |width| {
                    arc_line_polygons(center, from, sweep, width, segments)
                }),
            ));
        }
        self.sample_cubics(item, segments)
    }

    /// Require 3n+1 controls for n connected spans. Reject malformed
    /// pairs before collecting vertices. A nonconstant span whose four
    /// controls coincide after rounding cannot supply a drawing.
    fn sample_cubics(
        &self,
        item: &Sexp,
        segments: usize,
    ) -> Result<([Scalar; 2], Vec<Polygon>), PcbGeometryUncertainty> {
        let invalid = |detail| crate::operations::failure("kicad-curve", item.list_name(), detail);
        for list in item.named_children("pts") {
            if list
                .children()
                .iter()
                .skip(1)
                .any(|xy| xy.list_name() != Some("xy") || xy.children().len() != 3)
            {
                return Err(invalid(
                    "expected cubic controls with two coordinates".to_string(),
                ));
            }
        }
        let controls = vertices(item).map_err(|e| invalid(e.detail))?;
        if controls.len() < 4 || controls.len() % 3 != 1 {
            return Err(invalid(format!(
                "incomplete cubic chain with {} controls",
                controls.len()
            )));
        }
        let mut projected =
            crate::operations::buffer(controls.len(), "kicad-curve", item.list_name())?;
        for point in &controls {
            projected.push(crate::projection::report_point(point)?);
        }
        for i in (0..controls.len() - 1).step_by(3) {
            if projected[i..=i + 3].iter().all(|p| *p == projected[i])
                && controls[i..=i + 3].iter().any(|p| *p != controls[i])
            {
                return Err(invalid(format!(
                    "cubic span {} collapsed in projection",
                    i / 3 + 1
                )));
            }
        }
        let strokes = self.sample(item, |width| {
            bezier_line_polygons(&projected, width, segments)
        });
        Ok((controls[0].clone(), strokes))
    }

    /// Project only at the chord sampler. A nonzero width that overflows
    /// or rounds to zero must leave a failed source in the profile.
    fn sample(&self, item: &Sexp, draw: impl FnOnce(f64) -> Vec<Polygon>) -> Vec<Polygon> {
        let width = match self.width(item) {
            Ok(width) => width,
            Err(error) => return vec![failed(error)],
        };
        if width == Scalar::zero() {
            return vec![];
        }
        match width.to_f64_lossy().filter(|w| w.is_finite() && *w > 0.) {
            Some(w) => draw(w),
            None => vec![failed(crate::operations::failure(
                "kicad-graphic-width",
                item.list_name(),
                "positive width outside the finite sampler range",
            ))],
        }
    }
}

/// Stroke a source line before placement. Skip coincident points and
/// zero widths. Retain width failures for checked aggregation.
pub(super) fn source_line(item: &Sexp, a: &[Scalar; 2], b: &[Scalar; 2]) -> Option<Polygon> {
    if a == b {
        return None;
    }
    match Stroke::Copper.width(item) {
        Ok(width) if width == Scalar::zero() => None,
        Ok(width) => Some(stroke_polygon(a, b, &width)),
        Err(error) => Some(failed(error)),
    }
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
    item: &Sexp,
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
    Stroke::Copper
        .sample(item, |width| {
            arc_line_polygons([0., 0.], [r, 0.], 360., width, segments.max(16))
        })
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
/// neighbors. Separate rectangles can leave gaps at turns. A short
/// path leaves a failed source so a pad cannot use its fallback size
/// or publish only the other primitives.
pub(super) fn polygon_polygons(points: &[[Scalar; 2]], item: &Sexp, filled: bool) -> Vec<Polygon> {
    if filled {
        return vec![Polygon::from_source_ring(points)];
    }
    if points.len() < 2 {
        return vec![failed(crate::operations::failure(
            "kicad-polygon",
            item.list_name(),
            "a stroked path requires at least two positions",
        ))];
    }
    let width = match Stroke::Copper.width(item) {
        Ok(width) if width == Scalar::zero() => return vec![],
        Ok(width) => width,
        Err(error) => return vec![failed(error)],
    };
    let count = if points.len() == 2 { 1 } else { points.len() };
    points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .take(count)
        .filter(|(a, b)| a != b)
        .map(|(a, b)| stroke_polygon(a, b, &width))
        .collect()
}
