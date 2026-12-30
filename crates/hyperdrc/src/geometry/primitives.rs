//! Primitive polygon constructors.
//!
//! Constructors promote finite parser coordinates into exact Hypercurve-backed
//! profiles immediately. Polygon inputs retain the original line traversal.

use std::f64::consts::PI;

use super::types::transform_exact_region;
use super::{Coord, LineString, Polygon};

/// Reserve the full sample or stroke count before the first step.
/// Reject count overflow, invalid layouts and allocator refusal. This
/// cannot predict system overcommit or bound the native work per stroke.
pub(super) fn sample_buffer<T>(
    count: Option<usize>,
    operation: &'static str,
) -> Result<Vec<T>, crate::PcbGeometryUncertainty> {
    let count = count
        .ok_or_else(|| crate::operations::failure(operation, None, "sampling count overflow"))?;
    crate::operations::buffer(count, operation, None)
}

/// Construct an authoritative native circle and a finite report ring.
///
/// The finite center and radius are imported exactly as dyadics. `segments`
/// controls only the report ring, with a minimum of sixteen samples; every
/// positive-radius circle is constructed from two exact semicircles, which the
/// kernel may subdivide when regularizing its boundary. A
/// negative radius retains the historical report phase and denotes the same
/// region as its absolute value. A zero radius denotes the empty regularized
/// region with a collapsed report ring. Invalid inputs fail native handoff.
/// An unrepresentable or refused drawing allocation leaves the native
/// region intact. The exterior is then empty and a required report fails.
pub fn circle_polygon(center: [f64; 2], radius: f64, segments: usize) -> Polygon<f64> {
    if !(center[0].is_finite() && center[1].is_finite() && radius.is_finite()) {
        return Polygon::new(LineString(vec![]), vec![]);
    }

    let native = super::circle_region(
        &center.map(super::exact_real),
        &super::exact_real(radius.abs()),
    );
    Polygon::from_sampled_region(native, circle_report(center, radius, segments.max(16)))
}

/// Keep the source center and radius for native measurement. A missing
/// projection only prevents the requested drawing.
pub(crate) fn source_circle(
    center: &[crate::Scalar; 2],
    radius: &crate::Scalar,
    segments: usize,
) -> Polygon {
    let native = super::circle_region(center, radius);
    let report = match (
        center[0].to_f64_lossy(),
        center[1].to_f64_lossy(),
        radius.to_f64_lossy(),
    ) {
        (Some(x), Some(y), Some(r)) if all_finite([x, y]) && r.is_finite() => {
            circle_report([x, y], r, segments.max(16))
        }
        _ => Err(crate::operations::failure(
            "report-projection",
            None,
            "unavailable circle parameters",
        )),
    };
    Polygon::from_sampled_region(native, report)
}

/// Sample the requested phase and repeat the first vertex for closure.
fn circle_report(
    center: [f64; 2],
    radius: f64,
    segments: usize,
) -> Result<LineString, crate::PcbGeometryUncertainty> {
    let mut coords = sample_buffer(segments.checked_add(1), "report-sampling")?;
    for index in 0..segments {
        let theta = 2.0 * PI * (index as f64) / (segments as f64);
        coords.push(Coord {
            x: center[0] + radius * theta.cos(),
            y: center[1] + radius * theta.sin(),
        });
    }
    coords.push(coords[0]);
    Ok(LineString(coords))
}

/// Construct a rectangular stroke with perpendicular ends at the two
/// input points. Import finite binary64 coordinates and width exactly
/// before computing the normal. The butt caps add no longitudinal length.
///
/// Return `None` for coincident endpoints, nonpositive width or nonfinite
/// input. A native construction failure stays on the returned polygon.
/// Check [`Polygon::try_exact_region`] before use. The report ring is
/// unavailable if two corners round together or a coordinate fails
/// checked projection, even when the native area is positive.
pub fn line_polygon(start: [f64; 2], end: [f64; 2], width: f64) -> Option<Polygon> {
    if !all_finite(start) || !all_finite(end) || !width.is_finite() || width <= 0. || start == end {
        return None;
    }
    Some(stroke_polygon(
        &start.map(super::exact_real),
        &end.map(super::exact_real),
        &super::exact_real(width),
    ))
}

/// Stroke distinct source points with a positive width under STRICT.
/// Exact input values survive even when the report frame cannot resolve
/// the displacement or the half-width.
pub(crate) fn stroke_polygon(
    start: &[crate::Scalar; 2],
    end: &[crate::Scalar; 2],
    width: &crate::Scalar,
) -> Polygon {
    use hypercurve::{CurvePath2, CurveRegion2, LineSeg2, OffsetCap, OffsetCornerStyle2, Point2};
    let op = "line-stroke";
    let native = crate::operations::evaluate(op, None, || {
        let point = |p: &[crate::Scalar; 2]| Point2::new(p[0].clone(), p[1].clone());
        let line = LineSeg2::try_new(point(start), point(end))
            .and_then(hypercurve::Curve2::try_from)
            .map_err(|e| crate::operations::failure(op, None, e))?;
        let path =
            CurvePath2::try_new(vec![line]).map_err(|e| crate::operations::failure(op, None, e))?;
        CurveRegion2::stroke_path(
            &path,
            crate::scalar::half(width),
            &OffsetCornerStyle2::Round,
            OffsetCap::Butt,
        )
        .map_err(|e| crate::operations::failure(op, None, e))
    });
    let report = match &native {
        Ok(region) => stroke_report(region),
        Err(error) => Err(error.clone()),
    };
    Polygon::from_sampled_region(native, report)
}

/// Round each native corner once in drawing order, starting on the
/// left at the start cap. Hypercurve lists the right side first.
/// Refuse a missing contour or coincident displayed corners. Distinct
/// finite corners alone give no topology or containment guarantee.
fn stroke_report(
    native: &hypercurve::CurveRegion2,
) -> Result<LineString, crate::PcbGeometryUncertainty> {
    let op = "report-projection";
    let missing = || crate::operations::failure(op, None, "unavailable line stroke corners");
    let view = native
        .native_contours_fast_path()
        .map_err(|error| crate::operations::failure(op, None, error))?
        .ok_or_else(missing)?;
    let [ring] = view.material_contours() else {
        return Err(missing());
    };
    let [right, _, left, _] = ring.segments() else {
        return Err(missing());
    };
    let mut points = crate::operations::buffer(5, op, None)?;
    for p in [left.end(), left.start(), right.end(), right.start()] {
        let [x, y] = crate::projection::report_point(&[p.x().clone(), p.y().clone()])?;
        let corner = Coord { x, y };
        if points.contains(&corner) {
            return Err(crate::operations::failure(
                op,
                None,
                "distinct stroke corners coincide in the report",
            ));
        }
        points.push(corner);
    }
    points.push(points[0]);
    Ok(LineString(points))
}

/// Form a strip for an already sampled chord. Decline a squared length
/// or half-width outside the normal range, nonfinite corners or a
/// collapsed edge so the caller can try
/// the native strip on the two finite samples.
fn projected_stroke_corners(start: [f64; 2], end: [f64; 2], width: f64) -> Option<[[f64; 2]; 4]> {
    let dx = end[0] - start[0];
    let dy = end[1] - start[1];
    let squared = dx * dx + dy * dy;
    // Gradual underflow can change the width even if all corners remain distinct.
    if !squared.is_normal() || !(width * 0.5).is_normal() {
        return None;
    }
    let length = squared.sqrt();

    let nx = -dy / length * width / 2.0;
    let ny = dx / length * width / 2.0;
    let corners = [
        [start[0] + nx, start[1] + ny],
        [end[0] + nx, end[1] + ny],
        [end[0] - nx, end[1] - ny],
        [start[0] - nx, start[1] - ny],
    ];
    (corners.iter().copied().all(all_finite)
        && corners.windows(2).all(|pair| pair[0] != pair[1])
        && corners[0] != corners[3])
        .then_some(corners)
}

/// Retain the original finite corners of the sampled curve screen.
/// If the normal is unavailable, a corner overflows or an edge
/// disappears, construct the strip on the two samples natively.
/// Neither route recovers the unsampled source.
fn sampled_chord(start: [f64; 2], end: [f64; 2], width: f64) -> Option<Polygon> {
    if start == end {
        return None;
    }
    if let Some(corners) = projected_stroke_corners(start, end, width) {
        return Some(polygon_from_points(corners.to_vec()));
    }
    line_polygon(start, end, width)
}

/// Build a polygon from finite dyadic coordinates in traversal order.
/// Close an open ring. Nonfinite input supplies a failed empty ring to
/// [`Polygon::new`]. The checked native handoff reports the failure.
pub fn polygon_from_points(points: Vec<[f64; 2]>) -> Polygon<f64> {
    if points
        .iter()
        .any(|point| !point[0].is_finite() || !point[1].is_finite())
    {
        return Polygon::new(LineString(vec![]), vec![]);
    }

    let mut coords = points
        .into_iter()
        .map(|point| Coord {
            x: point[0],
            y: point[1],
        })
        .collect::<Vec<_>>();

    if coords.first() != coords.last()
        && let Some(first) = coords.first().copied()
    {
        coords.push(first);
    }

    Polygon::new(LineString(coords), vec![])
}

/// Rotate and translate the authoritative region under STRICT, with separate
/// finite report rings. Failed source construction, unresolved native geometry
/// and exhausted shared budgets remain attached to the result; checked queries
/// return that failure. Retry from the original polygon in a fresh budget.
///
/// Original line contacts and corners remain available in their input
/// frame. Their markers use the exact composed placement, even after
/// several calls. Generated profiles retain native boundary authority.
///
/// Finite parameters are imported exactly from their binary64 values. Non-finite
/// parameters retain the input report view and record a construction failure.
pub fn transform_polygon(
    polygon: &Polygon<f64>,
    origin: [f64; 2],
    angle_degrees: f64,
) -> Polygon<f64> {
    if !origin[0].is_finite() || !origin[1].is_finite() || !angle_degrees.is_finite() {
        return polygon
            .clone()
            .with_exact_construction_error("affine transform contains a non-finite parameter");
    }

    place_polygon(
        polygon,
        &origin.map(super::exact_real),
        &super::exact_real(angle_degrees),
    )
}

/// Rotate and translate in native coordinates. Project parameters
/// only for the drawing. Missing finite parameters leave the exterior
/// unavailable while preserving a successful native placement.
pub(crate) fn place_polygon(
    polygon: &Polygon,
    origin: &[crate::Scalar; 2],
    degrees: &crate::Scalar,
) -> Polygon {
    let angle =
        (degrees * crate::Scalar::pi() / crate::Scalar::from(180_u16)).expect("180 is nonzero");
    let rotation = [angle.clone().cos(), angle.sin()];
    let translation = origin.clone();
    let exact = transform_exact_region(
        polygon,
        rotation[0].clone(),
        rotation[1].clone(),
        translation[0].clone(),
        translation[1].clone(),
    );
    let report = match (
        origin[0].to_f64_lossy(),
        origin[1].to_f64_lossy(),
        degrees.to_f64_lossy(),
    ) {
        (Some(x), Some(y), Some(degrees)) => Some(([x, y], degrees)),
        _ => None,
    };
    let project = |ring: &LineString| {
        let Some((offset, angle)) = report else {
            return LineString::default();
        };
        LineString(
            ring.coords()
                .map(|coord| {
                    let [x, y] = rotate_translate([coord.x, coord.y], offset, angle);
                    Coord { x, y }
                })
                .collect(),
        )
    };
    let exterior = project(polygon.exterior());
    let interiors = polygon.interiors().iter().map(project).collect();
    match exact {
        Ok(exact) => Polygon::from_exact_region(exact, exterior, interiors).with_outline_placement(
            polygon,
            rotation,
            translation,
        ),
        Err(error) => {
            Polygon::from_exact_region(hypercurve::CurveRegion2::empty(), exterior, interiors)
                .with_exact_construction_error(error.to_string())
        }
    }
}

/// Sample the signed circular sweep in degrees at uniform angular
/// intervals. Stroke each chord with binary64 corners. When the squared
/// length or half-width is subnormal, zero or nonfinite, a corner
/// overflows or a side collapses, use [`line_polygon`]
/// on the sampled endpoints. Exactness is relative to the finite ring
/// or, for the fallback, to the chord and width.
/// Use at least four steps. Nonfinite arguments yield no polygons.
/// Zero radius, zero sweep and nonpositive widths yield no strokes.
/// Skip individual coincident samples. If every chord collapses for a
/// nonzero arc, return a failed polygon.
/// The separate rectangles can overlap or leave gaps. Neither a radial
/// error bound nor preservation of circular topology is certified.
/// Reserve one possible polygon per step. A failed reservation returns
/// one failed polygon. Its checked queries and profile assembly report
/// the failure. A nonfinite intermediate sample also fails the entire
/// request, even when earlier steps produced valid strokes.
pub fn arc_line_polygons(
    center: [f64; 2],
    start: [f64; 2],
    angle_degrees: f64,
    width: f64,
    segments: usize,
) -> Vec<Polygon<f64>> {
    if !all_finite([center[0], center[1]])
        || !all_finite([start[0], start[1]])
        || !width.is_finite()
        || !angle_degrees.is_finite()
        || width <= 0.0
        || angle_degrees == 0.0
        || center == start
    {
        return Vec::new();
    }

    let segments = segments.max(4);
    let start_vector = [start[0] - center[0], start[1] - center[1]];
    sample_strokes(
        1,
        segments,
        width,
        |_| false,
        |_, index| {
            let theta = angle_degrees.to_radians() * (index as f64) / (segments as f64);
            let cos = theta.cos();
            let sin = theta.sin();
            [
                center[0] + start_vector[0] * cos - start_vector[1] * sin,
                center[1] + start_vector[0] * sin + start_vector[1] * cos,
            ]
        },
    )
}

/// Approximate cubic Bezier curves as stroked line polygons.
///
/// KiCad stores board and footprint curve graphics as four-point cubic Bezier
/// curves. This helper samples each complete cubic span, then turns each
/// adjacent sample pair into a rectangular stroke using the finite
/// corners and fallback of [`arc_line_polygons`].
/// When callers pass a longer point list, connected
/// spans are read as `p0,p1,p2,p3`, then `p3,p4,p5,p6`, matching the common
/// contiguous cubic-path convention while still accepting KiCad's documented
/// four-point form.
///
/// Use at least four intervals per span. Ignore an incomplete final
/// span. Nonfinite inputs and nonpositive widths return no polygons.
/// Skip coincident sample pairs. A constant cubic contributes no stroke.
/// If all samples of a nonconstant cubic coincide, fail the whole path.
/// Reserve one possible polygon per step per span. Count overflow or a
/// refused reservation returns one failed polygon as for [`arc_line_polygons`].
/// A nonfinite sample invalidates the entire path, including earlier spans.
/// The strokes certify no error or topology bound.
///
/// The evaluation uses de Casteljau subdivision, the stable geometric
/// construction presented in Farin, *Curves and Surfaces for CAGD: A Practical
/// Guide*, 5th ed., Academic Press, 2002.
pub fn bezier_line_polygons(points: &[[f64; 2]], width: f64, segments: usize) -> Vec<Polygon<f64>> {
    if points.len() < 4
        || points.iter().any(|point| !all_finite(*point))
        || !width.is_finite()
        || width <= 0.0
    {
        return Vec::new();
    }

    let segments = segments.max(4);
    let controls = |span: usize| {
        let index = 3 * span;
        [
            points[index],
            points[index + 1],
            points[index + 2],
            points[index + 3],
        ]
    };
    sample_strokes(
        (points.len() - 1) / 3,
        segments,
        width,
        |span| {
            let [a, b, c, d] = controls(span);
            a == b && a == c && a == d
        },
        |span, step| cubic_bezier_point(controls(span), step as f64 / segments as f64),
    )
}

/// Stream chords in source order. Each span starts from its own
/// evaluated endpoint, so rounding cannot bridge two different spans.
/// If no stroke survived, only a source proof of constancy permits an
/// empty span. Failure discards earlier strokes, as for a failed reservation.
fn sample_strokes(
    spans: usize,
    segments: usize,
    width: f64,
    is_constant: impl Fn(usize) -> bool,
    sample: impl Fn(usize, usize) -> [f64; 2],
) -> Vec<Polygon> {
    let mut polygons = match sample_buffer(spans.checked_mul(segments), "stroke-sampling") {
        Ok(buffer) => buffer,
        Err(error) => return failed_stroke(error),
    };
    for span in 0..spans {
        let before = polygons.len();
        let mut start = sample(span, 0);
        for step in 1..=segments {
            let end = sample(span, step);
            if !all_finite(start) || !all_finite(end) {
                return failed_stroke(crate::operations::failure(
                    "stroke-sampling",
                    None,
                    format!("non-finite sampling result on span {span}, chord {step}"),
                ));
            }
            if let Some(stroke) = sampled_chord(start, end, width) {
                polygons.push(stroke);
            }
            start = end;
        }
        if polygons.len() == before && !is_constant(span) {
            return failed_stroke(crate::operations::failure(
                "stroke-sampling",
                None,
                format!("all samples of nonconstant span {span} coincide"),
            ));
        }
    }
    polygons
}

/// Represent a failed path as one failed source so even an otherwise
/// empty profile cannot pass a checked native handoff.
fn failed_stroke(error: crate::PcbGeometryUncertainty) -> Vec<Polygon> {
    vec![Polygon::from_sampled_region(
        Err(error),
        Ok(LineString::default()),
    )]
}

/// Evaluate the cubic by three rounds of binary64 interpolation on the unit interval.
fn cubic_bezier_point(control: [[f64; 2]; 4], t: f64) -> [f64; 2] {
    let a = lerp_point(control[0], control[1], t);
    let b = lerp_point(control[1], control[2], t);
    let c = lerp_point(control[2], control[3], t);
    let d = lerp_point(a, b, t);
    let e = lerp_point(b, c, t);
    lerp_point(d, e, t)
}

/// Interpolate without clamping. Large opposite coordinates may overflow the subtraction.
fn lerp_point(start: [f64; 2], end: [f64; 2], t: f64) -> [f64; 2] {
    [
        start[0] + (end[0] - start[0]) * t,
        start[1] + (end[1] - start[1]) * t,
    ]
}

/// Require both coordinates to be finite before sampling or applying a stroke.
fn all_finite(point: [f64; 2]) -> bool {
    point[0].is_finite() && point[1].is_finite()
}

/// Rotate about the origin in degrees, then translate the report point. Rounding and overflow affect this display view.
fn rotate_translate(point: [f64; 2], center: [f64; 2], angle_degrees: f64) -> [f64; 2] {
    let theta = angle_degrees.to_radians();
    let cos = theta.cos();
    let sin = theta.sin();
    [
        center[0] + point[0] * cos - point[1] * sin,
        center[1] + point[0] * sin + point[1] * cos,
    ]
}
