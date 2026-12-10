//! Reduced finite-domain intersection cases from the segment fuzz corpus.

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
