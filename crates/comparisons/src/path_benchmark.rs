//! Retain directed segments, points and full circles before measuring.
//! Every call checks the selected geometry. Invalid setup, undecided
//! classification, approximate equality or a wrong result panics.

use crate::{certified, planar_benchmark::point as p};
use hyperlimit::PredicatePolicy;
use hyperpath::{
    ArcDirection, Axis, ExplicitArcPointClassification, ExplicitCircleRelationClass,
    ExplicitCircleRelationReport, ExplicitCircularArc, LineExplicitArcIntersectionClass,
    LineExplicitArcIntersectionReport, LinePathSegment, SegmentParameterOrder,
};
use hyperreal::Real;

/// Construct a nondegenerate directed segment on integer inputs.
fn line(x: i64, y: i64, u: i64, v: i64, policy: PredicatePolicy) -> LinePathSegment {
    LinePathSegment::new(p(x, y), p(u, v), policy).unwrap()
}

/// Equal east endpoints select one counterclockwise turn of radius five.
/// Require certified incidence and coincidence at either fixed center.
fn circle(x: i64, policy: PredicatePolicy) -> ExplicitCircularArc {
    let arc = ExplicitCircularArc::new(
        p(x, 0),
        Real::from(5),
        p(x + 5, 0),
        p(x + 5, 0),
        ArcDirection::Ccw,
        policy,
    )
    .unwrap();
    assert!(arc.facts().has_certified_endpoints() && arc.facts().known_full_circle);
    arc
}

/// A displacement of (8,−6) has Euclidean length ten.
pub fn line_length(policy: PredicatePolicy) -> impl Fn() -> Real {
    let segment = line(-2, 3, 6, -3, policy);
    move || {
        let length = segment.euclidean_length().unwrap();
        assert_eq!(length, Real::from(10));
        length
    }
}

/// Check horizontal alignment at setup and the exact axis length per call.
pub fn line_axis_classification(policy: PredicatePolicy) -> impl Fn() -> Real {
    let segment = line(0, 4, 12, 4, policy);
    assert_eq!(segment.facts().axis_aligned, Some(Axis::X));
    move || {
        let length = segment.axis_length(policy).unwrap();
        assert_eq!(length, Real::from(12));
        length
    }
}

/// Require a certified match after reversing the traversal. The checked
/// benchmark returns the Boolean only after validating its certainty.
pub fn line_endpoint_equality(policy: PredicatePolicy) -> impl Fn() -> bool {
    let (a, b) = (line(-2, 3, 6, -3, policy), line(6, -3, -2, 3, policy));
    move || {
        let equal = certified(a.same_endpoints(&b, policy));
        assert!(equal);
        equal
    }
}

/// On the eastward segment the two parameters are 1/5 and 4/5.
pub fn line_parameter_order(policy: PredicatePolicy) -> impl Fn() -> SegmentParameterOrder {
    let segment = line(0, 0, 10, 0, policy);
    let (a, b) = (p(2, 0), p(8, 0));
    move || {
        let order = segment.compare_points_along(&a, &b, policy);
        assert_eq!(order, SegmentParameterOrder::Before);
        order
    }
}

/// The 3–4–5 point lies on the selected full turn.
pub fn circle_point_membership(
    policy: PredicatePolicy,
) -> impl Fn() -> ExplicitArcPointClassification {
    let (arc, q) = (circle(0, policy), p(3, 4));
    move || {
        let membership = arc.classify_point(&q, policy);
        assert_eq!(membership, ExplicitArcPointClassification::OnArc);
        membership
    }
}

/// Require both boundary crossings in increasing diameter parameter order.
pub fn circle_segment_intersection(
    policy: PredicatePolicy,
) -> impl Fn() -> LineExplicitArcIntersectionReport {
    let arc = circle(0, policy);
    let segment = line(-10, 0, 10, 0, policy);
    let expected = [p(-5, 0), p(5, 0)];
    move || {
        let hit = arc.intersect_segment(&segment, policy);
        assert_eq!(hit.class, LineExplicitArcIntersectionClass::Secant);
        assert_eq!(hit.points, expected);
        hit
    }
}

/// Verify the separating distance comparison and absence of a tangent witness.
pub fn circle_circle_relation(
    policy: PredicatePolicy,
) -> impl Fn() -> ExplicitCircleRelationReport {
    let (a, b) = (circle(0, policy), circle(12, policy));
    move || {
        let report = a.classify_circle_relation(&b, policy);
        assert_eq!(report.class, ExplicitCircleRelationClass::Separate);
        assert_eq!(report.center_distance_squared, Real::from(144));
        assert_eq!(report.radius_sum_squared, Real::from(100));
        assert_eq!(report.radius_difference_squared, Real::zero());
        assert!(report.tangent_point.is_none());
        report
    }
}

#[cfg(test)]
#[test]
/// Both terminal policies must yield the same certified geometry.
fn path_witnesses() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        line_length(policy)();
        line_axis_classification(policy)();
        line_endpoint_equality(policy)();
        line_parameter_order(policy)();
        circle_point_membership(policy)();
        circle_segment_intersection(policy)();
        circle_circle_relation(policy)();
    }
}
