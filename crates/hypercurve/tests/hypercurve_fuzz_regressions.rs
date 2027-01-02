//! Reduced segment, regularized rectangle and clamped spline fuzz cases.

/// Decode the shortest complete control nets with the same checks used by the spline driver.
#[path = "support/spline_bytes.rs"]
mod spline_bytes;

/// Compare contact seeds against the same open sectors used by the rectangle driver.
#[path = "support/rectangle_boolean.rs"]
mod rectangle_boolean;

/// Policy-scoped entry points shared with the public integration tests.
mod support;
use hypercurve::{
    LineArcIntersection, LineSeg2, Point2, PredicatePolicy, Real, Segment2, SegmentIntersection,
};

/// Represent an integer fixture coordinate or bulge exactly.
fn s(value: i32) -> Real {
    value.into()
}

/// Build a Cartesian endpoint from two exact integers.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Require certified predicates for the finite-segment regression.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// The positive unit bulge traces the lower semicircle with center (−8, 16)
/// and radius 21. The segment stays at y ≥ 17. A supporting-line root must
/// therefore be discarded before a finite contact is reported.
#[test]
fn fuzz_line_arc_candidate_outside_finite_line_is_rejected() {
    let arc = Segment2::from_bulge(p(-29, 16), p(13, 16), s(1)).unwrap();
    let line = Segment2::Line(LineSeg2::try_new(p(9, 41), p(-15, 17)).unwrap());

    let intersection =
        crate::support::under_value(&policy(), || arc.intersect_segment(&line)).unwrap();
    match &intersection {
        SegmentIntersection::LineArc {
            result: LineArcIntersection::None,
            ..
        } => {}
        SegmentIntersection::LineArc {
            result: LineArcIntersection::Point(hit),
            ..
        } => panic!(
            "outside hit retained at line_param={:?}, arc_param={:?}, point={:?}",
            hit.line_param.to_f64_lossy(),
            hit.arc_param.to_f64_lossy(),
            [hit.point.x().to_f64_lossy(), hit.point.y().to_f64_lossy()]
        ),
        _ => panic!("unexpected line/arc relation"),
    }
}

/// Keep the original ten-byte shared-edge case. Moving the second square
/// up changes the seam into a corner contact. Coincident squares cancel
/// for difference and XOR, and two crossing sides retain a boundary in
/// every operation. A query on just one side can also be inside the other.
#[test]
fn rectangle_boolean_boundary_queries() {
    use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
    for (data, expected) in [
        (
            [128, 128, 1, 1, 130, 128, 1, 1, 130, 129],
            [Inside, Outside, Boundary, Inside],
        ),
        (
            [128, 128, 1, 1, 130, 130, 1, 1, 130, 130],
            [Boundary, Outside, Boundary, Boundary],
        ),
        (
            [128, 128, 1, 1, 128, 128, 1, 1, 130, 129],
            [Boundary, Boundary, Outside, Outside],
        ),
        ([128, 128, 1, 1, 129, 129, 1, 1, 130, 129], [Boundary; 4]),
        (
            [128, 128, 1, 1, 129, 128, 1, 1, 130, 129],
            [Inside, Boundary, Outside, Boundary],
        ),
    ] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            assert_eq!(rectangle_boolean::check_rectangles(data, policy), expected);
        }
    }
}

/// The shortest quadratic seed supplies four pairs without padding. The
/// two middle controls have equal weights, so their average (3/2, 2) is
/// the point at the simple interior knot. Cubics need one more pair.
#[test]
fn complete_spline_seeds_need_no_padding() {
    let mut data = [0, 128, 128, 129, 130, 130, 130, 131, 128, 132, 128];
    assert!(spline_bytes::check_splines(&data[..8]).is_none());
    let quadratic = spline_bytes::check_splines(&data[..9]).unwrap();
    assert_eq!(quadratic.degree(), 2);
    assert_eq!(
        quadratic.point_at(&s(1)).unwrap(),
        Point2::new((s(3) / s(2)).unwrap(), s(2))
    );
    data[0] = 1;
    assert!(spline_bytes::check_splines(&data[..10]).is_none());
    let cubic = spline_bytes::check_splines(&data).unwrap();
    assert_eq!(cubic.degree(), 3);
    assert_eq!(cubic.point_at(&s(2)).unwrap(), p(4, 0));
}
