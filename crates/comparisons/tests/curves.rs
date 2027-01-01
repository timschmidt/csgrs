//! Check finite line segments and supporting circles against integer geometry
//! and the pinned native oracle. Point parameters and contact witnesses stay
//! exact. Only metric and coordinate observations use binary64.

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
pub(crate) use fixture_order::real_order;

use exactcore_hyper_comparison::lines::{
    Line2IntersectionProjection, line2_intersection_projection, line2_orientation,
    segment2_contains, segment2_reported_dimension,
};
use exactcore_hyper_comparison::metrics::{
    circle2_point_excess_projection, disk2_gap_projection, disk2_line_gap_sign,
    point2_distance_projection,
};
use hypercurve::{
    CircleCircleRelation, CircularArc2, IntersectionKind, LineCircleRelation, LineLineIntersection,
    LineSeg2, LineSide, ParamRange, Point2, Real, Segment2, SegmentIntersection,
};

/// Embed a signed integer as an exact curve scalar.
fn r(value: i64) -> Real {
    value.into()
}

/// Construct an exact Cartesian point from two authored integers.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Convert a fixture result to binary64 for observation, panicking on conversion failure.
fn as_f64(value: &Real) -> f64 {
    value
        .to_f64_lossy()
        .expect("integer test geometry is finite")
}

/// Require finite observations within 2e-12 times the largest magnitude or one.
fn assert_close(left: f64, right: f64, context: &str) {
    let scale = 1.0_f64.max(left.abs()).max(right.abs());
    assert!(
        left.is_finite() && right.is_finite() && (left - right).abs() <= 2.0e-12 * scale,
        "{context}: exactCore={left:.17e}, hypercurve={right:.17e}"
    );
}

/// Select a counterclockwise semicircle from the east to the west endpoint.
/// The small centers keep both integer endpoint calculations in range.
fn radius_five_arc(center_x: i64) -> CircularArc2 {
    CircularArc2::try_from_center(
        p(center_x + 5, 0),
        p(center_x - 5, 0),
        p(center_x, 0),
        false,
    )
    .unwrap()
}

#[test]
/// Verify the displacement, squared length and quarter point, then recover
/// that point three quarters of the way along the reversed segment.
fn line_segment_geometry_and_point_metric_match() {
    let segment = LineSeg2::try_new(p(-2, 3), p(6, -3)).unwrap();
    let (dx, dy) = segment.delta();
    assert_eq!(dx, r(8));
    assert_eq!(dy, r(-6));
    assert_eq!(segment.length_squared(), r(100));
    assert_close(
        point2_distance_projection([-2, 3, 6, -3]).unwrap(),
        as_f64(&segment.length_squared().sqrt().unwrap()),
        "segment length",
    );

    let quarter = segment.point_at((r(1) / r(4)).unwrap()).unwrap();
    assert_eq!(quarter, Point2::new(r(0), (r(3) / r(2)).unwrap()));
    let reversed = segment.reversed();
    assert_eq!(reversed.start(), segment.end());
    assert_eq!(reversed.end(), segment.start());
    assert_eq!(reversed.point_at((r(3) / r(4)).unwrap()).unwrap(), quarter);
}

#[test]
/// Check each side and distinguish closed membership from collinearity beyond the end.
fn line_side_and_finite_point_containment_match() {
    let segment = LineSeg2::try_new(p(0, 0), p(6, 0)).unwrap();
    let cases = [
        (2, 3, LineSide::Left, false),
        (2, -3, LineSide::Right, false),
        (2, 0, LineSide::On, true),
        (9, 0, LineSide::On, false),
    ];

    for (x, y, expected_side, expected_contains) in cases {
        let query = p(x, y);
        assert_eq!(query.x(), &r(x));
        assert_eq!(query.y(), &r(y));
        assert_eq!(segment.classify_point(&query).unwrap(), expected_side);
        assert_eq!(segment.contains_point(&query).unwrap(), expected_contains);

        let coordinates = [0, 0, 6, 0, x, y];
        let expected_core_side = match expected_side {
            // CORE's Line2d member convention is reversed relative to the
            // ordinary oriented-line determinant used by hypercurve.
            LineSide::Left => -1,
            LineSide::Right => 1,
            LineSide::On => 0,
        };
        assert_eq!(line2_orientation(coordinates).unwrap(), expected_core_side);
        assert_eq!(segment2_contains(coordinates).unwrap(), expected_contains);
    }
}

#[test]
/// Compare dimensions and re-evaluate both exact parameters at isolated contacts.
/// Unknown topology or an out-of-range parameter fails the test.
fn finite_line_intersection_topology_and_witnesses_match() {
    let cases = [
        ([0, 0, 6, 6, 0, 6, 6, 0], 0),
        ([0, 0, 6, 0, 6, 0, 8, 2], 0),
        ([0, 0, 6, 0, 2, 0, 8, 0], 1),
        ([0, 0, 2, 0, 3, 0, 7, 0], -1),
    ];

    for (coordinates, expected) in cases {
        let first = LineSeg2::try_new(
            p(coordinates[0], coordinates[1]),
            p(coordinates[2], coordinates[3]),
        )
        .unwrap();
        let second = LineSeg2::try_new(
            p(coordinates[4], coordinates[5]),
            p(coordinates[6], coordinates[7]),
        )
        .unwrap();
        let relation = first.intersect_line(&second).unwrap();
        let hyper_dimension = match &relation {
            LineLineIntersection::None => -1,
            LineLineIntersection::Point { .. } => 0,
            LineLineIntersection::Overlap { .. } => 1,
            LineLineIntersection::Uncertain { reason } => {
                panic!("unexpected uncertain result: {reason:?}")
            }
        };
        assert_eq!(hyper_dimension, expected);
        assert_eq!(
            segment2_reported_dimension(coordinates).unwrap(),
            hyper_dimension
        );
        if let LineLineIntersection::Overlap {
            segment,
            a_range,
            b_range,
        } = &relation
        {
            assert_eq!(segment.start(), &p(2, 0));
            assert_eq!(segment.end(), &p(6, 0));
            for (source, range) in [(&first, a_range), (&second, b_range)] {
                assert_eq!(
                    &source.point_at(range.start().clone()).unwrap(),
                    segment.start()
                );
                assert_eq!(
                    &source.point_at(range.end().clone()).unwrap(),
                    segment.end()
                );
            }
        }

        if let LineLineIntersection::Point {
            point,
            a_param,
            b_param,
            kind,
        } = relation
        {
            let expected_kind = if first.end() == second.start() {
                IntersectionKind::Endpoint
            } else {
                IntersectionKind::Crossing
            };
            assert_eq!(kind, expected_kind);
            assert!(
                real_order(&a_param, &Real::zero()).is_ge()
                    && real_order(&a_param, &Real::one()).is_le()
            );
            assert!(
                real_order(&b_param, &Real::zero()).is_ge()
                    && real_order(&b_param, &Real::one()).is_le()
            );
            assert_eq!(first.point_at(a_param).unwrap(), point);
            assert_eq!(second.point_at(b_param).unwrap(), point);
            let Line2IntersectionProjection::Point(core) =
                line2_intersection_projection(coordinates).unwrap()
            else {
                panic!("expected unique point")
            };
            assert_close(core[0], as_f64(point.x()), "intersection x");
            assert_close(core[1], as_f64(point.y()), "intersection y");
        }
    }
}

/// A common interval follows the first operand. In the second chart
/// the same two endpoints run backwards. Reuse the exact overlap in
/// a crossing so sorting either range cannot hide a lost correspondence.
#[test]
fn reversed_overlap_keeps_paired_parameters() {
    let a = LineSeg2::try_new(p(0, 0), p(6, 0)).unwrap();
    let b = LineSeg2::try_new(p(8, 0), p(2, 0)).unwrap();
    let cut = LineSeg2::try_new(p(3, -1), p(3, 1)).unwrap();
    assert_eq!(segment2_reported_dimension([0, 0, 6, 0, 8, 0, 2, 0]), Ok(1));
    for (first, second, start, end, numerator) in [(&a, &b, 2, 6, 1), (&b, &a, 6, 2, 3)] {
        let LineLineIntersection::Overlap {
            segment,
            a_range,
            b_range,
        } = first.intersect_line(second).unwrap()
        else {
            panic!("expected a common interval")
        };
        let third = (r(1) / r(3)).unwrap();
        assert_eq!(a_range, ParamRange::new(third.clone(), r(1)));
        assert_eq!(b_range, ParamRange::new(r(1), third));
        assert_eq!(segment.start(), &p(start, 0));
        assert_eq!(segment.end(), &p(end, 0));
        for (source, range) in [(first, a_range), (second, b_range)] {
            assert_eq!(source.point_at(range.start().clone()).unwrap(), p(start, 0));
            assert_eq!(source.point_at(range.end().clone()).unwrap(), p(end, 0));
        }
        assert_eq!(
            segment.intersect_line(&cut).unwrap(),
            LineLineIntersection::Point {
                point: p(3, 0),
                a_param: (r(numerator) / r(4)).unwrap(),
                b_param: (r(1) / r(2)).unwrap(),
                kind: IntersectionKind::Crossing,
            }
        );
    }
}

/// The supports meet at (x,0) for both CORE S5 cases. Only x = 1
/// belongs to the horizontal segment. Observe the native dimension
/// separately from the owned infinite-line intersection.
#[test]
fn line_crossing_outside_the_segment_is_disjoint() {
    let horizontal = LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap();
    for x in [1, 3] {
        let coords = [0, 0, 2, 0, x, -1, x, 1];
        assert_eq!(
            line2_intersection_projection(coords),
            Ok(Line2IntersectionProjection::Point([x as f64, 0.0]))
        );
        let vertical = LineSeg2::try_new(p(x, -1), p(x, 1)).unwrap();
        let expected = if x == 1 {
            let half = (r(1) / r(2)).unwrap();
            LineLineIntersection::Point {
                point: p(1, 0),
                a_param: half.clone(),
                b_param: half,
                kind: IntersectionKind::Crossing,
            }
        } else {
            LineLineIntersection::None
        };
        assert_eq!(
            segment2_reported_dimension(coords),
            Ok(if x == 1 { 0 } else { -1 })
        );
        assert_eq!(horizontal.intersect_line(&vertical).unwrap(), expected);
        assert_eq!(vertical.intersect_line(&horizontal).unwrap(), expected);
    }
}

#[test]
/// Require generic segment dispatch to retain the exact direct crossing witness.
fn segment_enum_line_dispatch_matches_direct_and_core_paths() {
    let first = LineSeg2::try_new(p(0, 0), p(4, 4)).unwrap();
    let second = LineSeg2::try_new(p(0, 4), p(4, 0)).unwrap();
    let direct = first.intersect_line(&second).unwrap();
    let dispatched = Segment2::Line(first)
        .intersect_segment(&Segment2::Line(second))
        .unwrap();
    assert_eq!(dispatched, SegmentIntersection::LineLine(direct.clone()));
    assert!(matches!(direct, LineLineIntersection::Point { .. }));
    assert_eq!(
        segment2_reported_dimension([0, 0, 4, 4, 0, 4, 4, 0]).unwrap(),
        0
    );
}

#[test]
/// Check exact line parameters and points for horizontal cuts. The native metric
/// groups the tangent and diameter together at zero.
fn supporting_line_circle_relation_matches_core_coarse_distance_contract() {
    let circle = radius_five_arc(0);
    let cases = [(-10, 7, 10, 7, 1), (-10, 5, 10, 5, 0), (-10, 0, 10, 0, 0)];
    for (x0, y0, x1, y1, expected_core_sign) in cases {
        let line = LineSeg2::try_new(p(x0, y0), p(x1, y1)).unwrap();
        let relation = line.supporting_line_circle_relation(&circle).unwrap();
        assert_eq!(
            relation.is_disjoint(),
            expected_core_sign > 0,
            "relation was {relation:?}"
        );
        assert_eq!(
            disk2_line_gap_sign(5, [0, 0, x0, y0, x1, y1]).unwrap(),
            expected_core_sign
        );
        let expected = match y0 {
            7 => LineCircleRelation::Disjoint,
            5 => LineCircleRelation::Tangent {
                point: p(0, 5),
                line_param: (r(1) / r(2)).unwrap(),
            },
            0 => LineCircleRelation::Secant {
                first_point: p(-5, 0),
                first_param: (r(1) / r(4)).unwrap(),
                second_point: p(5, 0),
                second_param: (r(3) / r(4)).unwrap(),
            },
            _ => unreachable!(),
        };
        assert_eq!(relation, expected);
    }
}

#[test]
/// Compare the signed radial excess at interior, on-circle and exterior sites.
fn circle_point_signed_distance_matches_supporting_circle_geometry() {
    let circle = radius_five_arc(0);
    for (x, y) in [(0, 0), (3, 4), (0, 13), (-12, 5)] {
        let query = p(x, y);
        let radial_distance = query
            .distance_squared(circle.center())
            .sqrt()
            .unwrap()
            .to_f64_lossy()
            .unwrap();
        assert_close(
            circle2_point_excess_projection(5, [0, 0, x, y]).unwrap(),
            radial_distance - 5.0,
            "signed circle-point distance",
        );
    }
}

#[test]
/// Check ordered exact witnesses and the clamped metric as the second center
/// moves from coincidence through two intersections and tangency to separation.
fn circle_pair_relation_and_clamped_separation_match() {
    let first = radius_five_arc(0);
    let cases = [
        (0, CircleCircleRelation::Coincident, 0.0),
        (
            8,
            CircleCircleRelation::Secant {
                first_point: p(4, 3),
                second_point: p(4, -3),
            },
            0.0,
        ),
        (10, CircleCircleRelation::Tangent { point: p(5, 0) }, 0.0),
        (12, CircleCircleRelation::Disjoint, 2.0),
    ];

    for (center_x, expected_kind, expected_separation) in cases {
        let second = radius_five_arc(center_x);
        let actual = first.circle_relation(&second).unwrap();
        assert_eq!(actual, expected_kind, "circle relation at x = {center_x}");
        assert_close(
            disk2_gap_projection(5, 5, [0, 0, center_x, 0]).unwrap(),
            expected_separation,
            "clamped circle separation",
        );
    }
}

#[test]
#[ignore = "known exactCorelib Circle2d circle distance clamps all overlaps to zero"]
/// Retain the requirement for a negative overlap metric on two intersecting circles.
fn core_circle_distance_cannot_distinguish_secant_from_tangent() {
    let secant = radius_five_arc(8)
        .circle_relation(&radius_five_arc(0))
        .unwrap();
    assert!(matches!(secant, CircleCircleRelation::Secant { .. }));
    assert!(disk2_gap_projection(5, 5, [0, 0, 8, 0]).unwrap() < 0.0);
}

#[test]
#[ignore = "exactCorelib accepts zero-length Segment2d values while hypercurve rejects them"]
/// Record the construction disagreement for coincident segment endpoints.
fn degenerate_line_segment_constructor_contracts_match() {
    assert!(LineSeg2::try_new(p(1, 2), p(1, 2)).is_ok());
}

/// A closed point-segment in CORE is outside the domain of LineSeg2.
#[test]
fn singleton_membership_and_curve_rejection_are_distinct() {
    assert_eq!(segment2_contains([1, 2, 1, 2, 1, 2]), Ok(true));
    assert_eq!(segment2_contains([1, 2, 1, 2, 1, 3]), Ok(false));
    assert!(matches!(
        LineSeg2::try_new(p(1, 2), p(1, 2)),
        Err(hypercurve::CurveError::ZeroLengthLine)
    ));
}
