//! Retained segments and semicircles for timing and allocation measurements.
//! Setup and queries run under strict topology. A construction error, refusal
//! or unexpected witness aborts the fixture.

use crate::planar_benchmark::check_length;
use hypercurve::{
    CircleCircleRelation, CircularArc2, IntersectionKind, LineCircleRelation, LineLineIntersection,
    LineSeg2, LineSide, Point2, Real, Segment2, SegmentIntersection, with_strict_topology,
};

/// Embed integer coordinates in the curve kernel.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(x.into(), y.into())
}

/// Retain the directed segment with displacement (13,2).
fn first() -> LineSeg2 {
    with_strict_topology(|| LineSeg2::try_new(p(0, 0), p(13, 2)).unwrap())
}

/// The second segment passes through the end of the first.
fn second() -> LineSeg2 {
    with_strict_topology(|| LineSeg2::try_new(p(3, 17), p(19, -7)).unwrap())
}

/// A radius-five semicircle around either (0,0) or (12,0).
fn arc(x: i64) -> CircularArc2 {
    with_strict_topology(|| {
        CircularArc2::try_from_center(p(x + 5, 0), p(x - 5, 0), p(x, 0), false).unwrap()
    })
}

/// Check the nonnegative square root of 13² + 2².
pub fn line_length() -> impl Fn() -> Real {
    let line = first();
    move || {
        let length = line.length_squared().sqrt().unwrap();
        check_length(&length, 0, 173);
        length
    }
}

/// The determinant 13·4 − 2·4 is positive. CORE encodes this side as −1.
pub fn line_side() -> impl Fn() -> LineSide {
    let (line, q) = (first(), p(4, 4));
    move || {
        let side = with_strict_topology(|| line.classify_point(&q).unwrap());
        assert_eq!(side, LineSide::Left);
        side
    }
}

/// The off-support query cannot belong to the finite segment.
pub fn line_contains_point() -> impl Fn() -> bool {
    let (line, q) = (first(), p(4, 4));
    move || {
        let contains = with_strict_topology(|| line.contains_point(&q).unwrap());
        assert!(!contains);
        contains
    }
}

/// Recover both parameters independently from B = C + (5/8)(D − C).
fn check_hit(hit: &LineLineIntersection) {
    let LineLineIntersection::Point {
        point,
        a_param,
        b_param,
        kind,
    } = hit
    else {
        panic!("expected one endpoint")
    };
    assert_eq!(*kind, IntersectionKind::Endpoint);
    assert_eq!(*point, p(13, 2));
    assert_eq!(*a_param, Real::one());
    assert_eq!(b_param * Real::from(8), Real::from(5));
}

/// Both direct comparisons construct a full witness. Their native counterparts
/// return a dimension or the intersection of the infinite supports.
pub fn intersection() -> impl Fn() -> LineLineIntersection {
    let (a, b) = (first(), second());
    move || {
        let hit = with_strict_topology(|| a.intersect_line(&b).unwrap());
        check_hit(&hit);
        hit
    }
}

/// Dispatch on already wrapped line segments and require the same contact.
pub fn segment_dispatch() -> impl Fn() -> SegmentIntersection {
    let (a, b) = (Segment2::Line(first()), Segment2::Line(second()));
    move || {
        let hit = with_strict_topology(|| a.intersect_segment(&b).unwrap());
        let SegmentIntersection::LineLine(line) = &hit else {
            panic!("expected line pair")
        };
        check_hit(line);
        hit
    }
}

/// The entire supporting circle lies below y = 7.
pub fn supporting_line_circle() -> impl Fn() -> LineCircleRelation {
    let circle = arc(0);
    let line = with_strict_topology(|| LineSeg2::try_new(p(-10, 7), p(10, 7)).unwrap());
    move || {
        let relation =
            with_strict_topology(|| line.supporting_line_circle_relation(&circle).unwrap());
        assert_eq!(relation, LineCircleRelation::Disjoint);
        relation
    }
}

/// Subtract the known radius from the distance to the center. This measures
/// the supporting circle without testing membership in the selected half.
pub fn circle_point_distance() -> impl Fn() -> Real {
    let (circle, q, radius) = (arc(0), p(13, 7), Real::from(5));
    move || {
        let distance = q.distance_squared(circle.center()).sqrt().unwrap() - radius.clone();
        check_length(&distance, 5, 218);
        distance
    }
}

/// Centers twelve units apart separate the two radius-five circles.
pub fn circle_circle_relation() -> impl Fn() -> CircleCircleRelation {
    let (a, b) = (arc(0), arc(12));
    move || {
        let relation = with_strict_topology(|| a.circle_relation(&b).unwrap());
        assert_eq!(relation, CircleCircleRelation::Disjoint);
        relation
    }
}

#[cfg(test)]
#[test]
/// Demand the endpoint witness through both dispatch paths.
fn endpoint_contact() {
    intersection()();
    segment_dispatch()();
}
