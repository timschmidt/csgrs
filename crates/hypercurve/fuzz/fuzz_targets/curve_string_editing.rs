//! Exercises trimming, extension, linking and simplification on open integer
//! polylines. Valid paths also exercise rectangle clipping, chord-setback chamfer
//! and circular fillet at the first interior vertex with trimming only.
//! The first sixteen bytes encode six points and four dimensions. The
//! first four and last four points share one directed edge.
//! Rejected strings skip their dependent edits. Edits may fail or remain
//! undecided. The positive-size clipping rectangle must be admitted.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

mod support;

use hypercurve::{
    BulgeVertex2, Classification, Curve2, CurveCornerMode2, CurvePath2, CurveRegion2, CurveString2,
    CurveStringEndpoint2, CurveStringTrimPoint2, FillRule, Point2, PredicatePolicy, Real, Segment2,
};
use libfuzzer_sys::fuzz_target;

/// Embeds an integer fixture coordinate or coefficient exactly into `Real`.
fn r(value: i32) -> Real {
    value.into()
}

/// Chooses an interior parameter or positive corner dimension in sixteenths from 1/16 through 15/16.
fn q(numerator: u8) -> Real {
    (Real::from((numerator % 15) as i32 + 1) / Real::from(16_i32)).unwrap()
}

/// Builds a planar control or vertex from two byte coordinates centered at 128.
fn point(x: u8, y: u8) -> Point2 {
    Point2::new(r(x as i32 - 128), r(y as i32 - 128))
}

/// Builds an open string with zero outgoing bulges, skipping rejected vertex sequences.
fn curve_from_points(points: &[Point2]) -> Option<CurveString2> {
    let vertices = points
        .iter()
        .cloned()
        .map(|point| BulgeVertex2::new(point, Real::zero()))
        .collect::<Vec<_>>();
    CurveString2::from_bulge_vertices(&vertices).ok()
}

/// Builds a nonzero-fill clipping rectangle extending one to sixteen units along each positive axis.
fn rectangle_region(origin: Point2, width: u8, height: u8) -> CurveRegion2 {
    let width = r((width % 16) as i32 + 1);
    let height = r((height % 16) as i32 + 1);
    let min_x = origin.x().clone();
    let min_y = origin.y().clone();
    let max_x = &min_x + &width;
    let max_y = &min_y + &height;
    let vertices = [
        BulgeVertex2::new(Point2::new(min_x.clone(), min_y.clone()), Real::zero()),
        BulgeVertex2::new(Point2::new(max_x.clone(), min_y), Real::zero()),
        BulgeVertex2::new(Point2::new(max_x, max_y.clone()), Real::zero()),
        BulgeVertex2::new(Point2::new(min_x, max_y), Real::zero()),
    ];
    let contour = hypercurve::Contour2::try_new_with_fill_rule(
        vertices
            .iter()
            .zip(vertices.iter().cycle().skip(1))
            .take(vertices.len())
            .map(|(start, end)| start.segment_to(end).expect("positive side length"))
            .collect(),
        FillRule::NonZero,
    )
    .expect("closed rectangle");
    CurveRegion2::try_from_native_material_contours(vec![contour]).expect("material rectangle")
}

/// Exercises line cleanup and, on a nonempty string, trimming and endpoint extension
/// using the first six input bytes. The caller supplies at least six bytes.
fn touch_curve(curve: &CurveString2, policy: &PredicatePolicy, data: &[u8]) {
    let _ = support::under_classified_result(policy, || curve.merge_adjacent_collinear_lines());
    let _ = curve.remove_adjacent_reversed_duplicates();

    if !curve.is_empty() {
        let start = CurveStringTrimPoint2::new(0, q(data[0]));
        let end = CurveStringTrimPoint2::new(curve.len() - 1, q(data[1]));
        let _ =
            support::under_classified_result(policy, || curve.trim_between_parameters(start, end));

        let _ = support::under_classified_result(policy, || {
            curve.extend_endpoint_to_point(CurveStringEndpoint2::Start, point(data[2], data[3]))
        });
        let _ = support::under_classified_result(policy, || {
            curve.extend_endpoint_to_point(CurveStringEndpoint2::End, point(data[4], data[5]))
        });
    }
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 16 {
        return;
    }
    let policy = PredicatePolicy::STRICT;
    let points = data
        .chunks(2)
        .take(6)
        .filter(|chunk| chunk.len() == 2)
        .map(|chunk| point(chunk[0], chunk[1]))
        .collect::<Vec<_>>();
    let Some(curve) = curve_from_points(&points[0..4]) else {
        return;
    };

    touch_curve(&curve, &policy, data);

    if let Some(other) = curve_from_points(&points[2..6]) {
        let _ =
            support::under_classified_result(&policy, || curve.link_connected_endpoints(&other));
        let _ = support::under_classified_result(&policy, || {
            curve.connect_nearest_endpoints_with_line(&other)
        });
        let _ = support::under_classified_result(&policy, || {
            curve.trim_between_curve_intersections(&other, &other)
        });
    }

    let curves = curve
        .segments()
        .iter()
        .map(|segment| match segment {
            Segment2::Line(line) => Curve2::try_from(line.clone()).unwrap(),
            Segment2::Arc(arc) => Curve2::try_from(arc.clone()).unwrap(),
        })
        .collect();
    if let Ok(path) = CurvePath2::try_new(curves) {
        let region = rectangle_region(points[0].clone(), data[12], data[13]);
        let _ = support::under(&policy, || path.trim_inside_region(&region));
        let _ = support::under(&policy, || {
            path.chamfer_vertex_by_setbacks(1, q(data[14]), q(data[15]), CurveCornerMode2::TrimOnly)
        });
        let _ = support::under(&policy, || {
            path.fillet_vertex(
                1,
                &hypercurve::CurveFillet2::new(q(data[14])),
                CurveCornerMode2::TrimOnly,
            )
        });
    }

    if let Ok(Classification::Decided(linked)) = support::under_classified_result(&policy, || {
        CurveString2::link_connected_endpoints(&curve, &curve)
    }) {
        let _ = linked.as_ref().map(CurveString2::len);
    }
});
