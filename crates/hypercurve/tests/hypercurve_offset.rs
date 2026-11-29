//! Exact displacement, orientation, and collapse of native line and circle parallels.

mod support;
use hypercurve::{
    CircularArc2, Classification, LineSeg2, Point2, PredicatePolicy, Real, Segment2,
    UncertaintyReason,
};

/// Lift an integer coordinate or distance without rounding.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct a rational fixture value with nonzero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (s(numerator) / s(denominator)).unwrap()
}

/// Build a Cartesian fixture point at an integer lattice position.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Require a line with both endpoints in the expected traversal order.
fn assert_line(segment: &Segment2, start: Point2, end: Point2) {
    let Segment2::Line(line) = segment else {
        panic!("expected a line segment");
    };
    assert_eq!(line.start(), &start);
    assert_eq!(line.end(), &end);
}

/// Check the 3–4–5 unit normal and concentric offsets of both semicircle orientations.
#[test]
fn native_line_and_arc_parallel_primitives_are_exact() {
    let policy = PredicatePolicy::STRICT;
    let horizontal = LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap();
    let diagonal = LineSeg2::try_new(p(0, 0), p(3, 4)).unwrap();
    assert_line(
        &Segment2::Line(horizontal.offset_left(s(2)).unwrap()),
        p(0, 2),
        p(4, 2),
    );
    assert_line(
        &Segment2::Line(diagonal.offset_left(s(5)).unwrap()),
        p(-4, 3),
        p(-1, 7),
    );

    let counter_clockwise = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
    let Classification::Decided(inward) =
        crate::support::under_classified_result(&policy, || counter_clockwise.offset_left(q(1, 2)))
            .unwrap()
    else {
        panic!("the inward arc remains nondegenerate");
    };
    assert_eq!(inward.start(), &Point2::new(q(1, 2), s(0)));
    assert_eq!(inward.end(), &Point2::new(q(3, 2), s(0)));
    assert_eq!(inward.radius_squared(), q(1, 4));
    assert_eq!(inward.center(), counter_clockwise.center());
    assert!(!inward.is_clockwise());

    let clockwise = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(-1)).unwrap();
    let Classification::Decided(outward) =
        crate::support::under_classified_result(&policy, || clockwise.offset_left(s(1))).unwrap()
    else {
        panic!("the clockwise left offset expands");
    };
    assert_eq!(outward.start(), &p(-1, 0));
    assert_eq!(outward.end(), &p(3, 0));
    assert_eq!(outward.radius_squared(), s(4));
    assert_eq!(outward.center(), clockwise.center());
    assert!(outward.is_clockwise());
}

/// Collapsing and crossing the radius both exceed the admitted primitive arc domain.
#[test]
fn primitive_arc_reports_radius_collapse_boundary() {
    let arc = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
    for distance in [s(1), s(2)] {
        assert_eq!(
            crate::support::under_classified_result(&PredicatePolicy::STRICT, || arc
                .offset_left(distance))
            .unwrap(),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
    }
}

/// Restrict a semicircle, offset by zero, and restrict again in its angular chart.
/// The original quarter-turn endpoint and the new 45-degree cut are known independently.
#[test]
fn zero_parallel_preserves_a_restricted_semicircles_next_cut() {
    let root = CircularArc2::try_from_center(p(1, 0), p(-1, 0), p(0, 0), false).unwrap();
    let (quarter, _) = root.split_at_sweep_fraction(&q(1, 2)).unwrap();
    let Segment2::Arc(identity) = Segment2::Arc(quarter).offset_left(s(0)).unwrap() else {
        panic!("expected the quarter circle");
    };
    let (first, second) = identity.split_at_sweep_fraction(&q(1, 2)).unwrap();
    let coordinate = q(1, 2).sqrt().unwrap();
    let midpoint = Point2::new(coordinate.clone(), coordinate);
    assert_eq!(first.start(), &p(1, 0));
    assert_eq!(first.end(), &midpoint);
    assert_eq!(second.start(), &midpoint);
    assert_eq!(second.end(), &p(0, 1));
    assert_eq!(second.center(), root.center());
    assert_eq!(second.radius_squared(), s(1));
    assert!(!second.is_clockwise());
}
