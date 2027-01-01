//! Check traversal-relative offsets, stationary samples and radius collapse.

use super::*;

/// A vertical segment, a straight quadratic and both arc carriers share
/// a tangent at the east pole. Reversing travel swaps the two sides.
#[test]
fn offset_side_follows_traversal_across_path_families() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (direction, dy) in [(ArcDirection::Ccw, 1), (ArcDirection::Cw, -1)] {
            let cardinal = CircularArc::cardinal(
                p(2, -3),
                r(5),
                CardinalPoint::East,
                CardinalPoint::North,
                direction,
                policy,
            )
            .unwrap();
            let explicit =
                ExplicitCircularArc::new(p(2, -3), r(5), p(7, -3), p(2, 2), direction, policy)
                    .unwrap();
            let line = LinePathSegment::new(p(7, -3), p(7, -3 + dy), policy).unwrap();
            let bezier = QuadraticBezier::new(p(7, -3), p(7, -3 + dy), p(7, -3 + 2 * dy));
            for (side, dx) in [(OffsetSide::Left, -dy), (OffsetSide::Right, dy)] {
                let expected = p(7 + dx, -3);
                assert_eq!(
                    offset_axis_aligned_segment(&line, r(1), side, policy)
                        .unwrap()
                        .segment
                        .start(),
                    &expected
                );
                assert_eq!(
                    offset_quadratic_bezier_sample(
                        &bezier,
                        BezierParameter::new(0, 1).unwrap(),
                        r(1),
                        side,
                        policy
                    )
                    .unwrap()
                    .offset_point,
                    Ok(expected.clone())
                );
                assert_eq!(
                    offset_cardinal_arc(&cardinal, r(1), side, policy)
                        .unwrap()
                        .arc
                        .start(),
                    expected
                );
                assert_eq!(
                    offset_explicit_arc(&explicit, r(1), side, policy)
                        .unwrap()
                        .arc
                        .start(),
                    &expected
                );
            }
        }
    }
}

/// Subtracting a positive distance can leave a radius of undecided sign.
#[test]
fn arc_offset_requires_evidence_of_collapse() {
    let policy = PredicatePolicy::STRICT;
    let unknown_zero = (Real::pi() * Real::e()).ln().unwrap()
        - (Real::pi().ln().unwrap() + Real::e().ln().unwrap());
    let distance = r(5) + unknown_zero;
    let cardinal = CircularArc::cardinal(
        p(0, 0),
        r(5),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        policy,
    )
    .unwrap();
    let explicit =
        ExplicitCircularArc::new(p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw, policy)
            .unwrap();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        assert_eq!(
            offset_cardinal_arc(&cardinal, distance.clone(), OffsetSide::Left, policy).unwrap_err(),
            ArcOffsetError::PredicateUnresolved
        );
        assert_eq!(
            offset_explicit_arc(&explicit, distance.clone(), OffsetSide::Left, policy).unwrap_err(),
            ArcOffsetError::PredicateUnresolved
        );
    }
}

/// Failure to separate a symbolic tangent from zero leaves the sample undecided.
#[test]
fn bezier_offset_distinguishes_undecided_speed() {
    let unknown_zero = (Real::pi() * Real::e()).ln().unwrap()
        - (Real::pi().ln().unwrap() + Real::e().ln().unwrap());
    let source = QuadraticBezier::new(p(0, 0), Point2::new(unknown_zero, r(0)), p(1, 0));
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        assert_eq!(
            offset_quadratic_bezier_sample(
                &source,
                BezierParameter::new(0, 1).unwrap(),
                r(1),
                OffsetSide::Left,
                policy
            )
            .unwrap_err(),
            BezierOffsetError::PredicateUnresolved
        );
    }
}

/// A stationary sample needs no unit normal at zero distance. A positive
/// distance requires one, even when a previous call returned an identity.
#[test]
fn bezier_offset_stationary_identity() {
    let source = QuadraticBezier::new(p(1, 2), p(1, 2), p(1, 2));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for side in [OffsetSide::Left, OffsetSide::Right] {
            let sample = offset_quadratic_bezier_sample(
                &source,
                BezierParameter::new(1, 2).unwrap(),
                Real::zero(),
                side,
                policy,
            )
            .unwrap();
            assert_eq!(sample.offset_point, Ok(p(1, 2)));
            assert_eq!(sample.speed_squared, Real::zero());
            assert_eq!(sample.normal, p(0, 0));
            assert_eq!(sample.side, side);
            assert_eq!(sample.distance, r(0));
            assert_eq!(sample.offset_distance_squared, r(0));
            assert_eq!(sample.point, p(1, 2));
            assert_eq!(sample.tangent, p(0, 0));
            assert_eq!(sample.parameter, BezierParameter::new(1, 2).unwrap());
            assert_eq!(
                offset_quadratic_bezier_sample(&source, sample.parameter, r(1), side, policy)
                    .unwrap_err(),
                BezierOffsetError::DegenerateTangent
            );
        }
    }
}

/// Move a counterclockwise quarter circle three units in each direction. The east and north
/// poles follow the respective radii 13 and 7.
#[test]
fn cardinal_arc_offset_updates_radius_exactly() {
    let arc = CircularArc::cardinal(
        p(0, 0),
        r(10),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    let outward =
        offset_cardinal_arc(&arc, r(3), OffsetSide::Right, PredicatePolicy::STRICT).unwrap();
    let inward =
        offset_cardinal_arc(&arc, r(3), OffsetSide::Left, PredicatePolicy::STRICT).unwrap();

    assert_eq!(outward.arc.radius(), &r(13));
    assert_eq!(outward.arc.start(), p(13, 0));
    assert_eq!(inward.arc.radius(), &r(7));
    assert_eq!(inward.arc.end(), p(0, 7));
}

/// The saved unit quarter turn distinguishes outward doubling from inward
/// collapse. Reconsume the expanded arc at the same distance to recover the
/// exact endpoints, center and direction.
#[test]
fn saved_unit_arc_offset_distinguishes_direction_and_collapse() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let arc = CircularArc::cardinal(
            p(0, 0),
            r(1),
            CardinalPoint::East,
            CardinalPoint::North,
            ArcDirection::Ccw,
            policy,
        )
        .unwrap();
        assert_eq!(
            offset_cardinal_arc(&arc, r(1), OffsetSide::Left, policy).unwrap_err(),
            ArcOffsetError::RadiusWouldCollapse
        );
        let outer = offset_cardinal_arc(&arc, r(1), OffsetSide::Right, policy).unwrap();
        assert_eq!(outer.side, OffsetSide::Right);
        assert_eq!(outer.distance, r(1));
        assert_eq!(outer.arc.radius(), &r(2));
        assert_eq!(outer.arc.start(), p(2, 0));
        assert_eq!(outer.arc.end(), p(0, 2));
        let inner = offset_cardinal_arc(&outer.arc, r(1), OffsetSide::Left, policy).unwrap();
        assert_eq!(inner.arc.center(), arc.center());
        assert_eq!(inner.arc.radius(), arc.radius());
        assert_eq!(inner.arc.start(), arc.start());
        assert_eq!(inner.arc.end(), arc.end());
        assert_eq!(inner.arc.direction(), arc.direction());
        assert_eq!(inner.arc.facts().quarter_turns, arc.facts().quarter_turns);
    }
}

/// Doubling the radius doubles both radial vectors. Shrinking it to three preserves the
/// fractional endpoints exactly. Offset each result back to the original
/// radius and check the selected sweep through its midpoint.
#[test]
fn explicit_circular_arc_offset_scales_endpoints_exactly() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();

    let outward =
        offset_explicit_arc(&arc, r(5), OffsetSide::Right, PredicatePolicy::STRICT).unwrap();
    let inward =
        offset_explicit_arc(&arc, r(2), OffsetSide::Left, PredicatePolicy::STRICT).unwrap();

    assert_eq!(outward.arc.radius(), &r(10));
    assert_eq!(outward.arc.start(), &p(6, 8));
    assert_eq!(outward.arc.end(), &p(-6, 8));
    assert_eq!(outward.arc.facts().radius_squared, r(100));
    assert_eq!(inward.arc.radius(), &r(3));
    assert_eq!(
        inward.arc.start(),
        &Point2::new(
            Real::new(Rational::fraction(9, 5).unwrap()),
            Real::new(Rational::fraction(12, 5).unwrap())
        )
    );
    assert_eq!(inward.arc.end(), &pq(-9, 5, 12, 5));
    for (candidate, side, distance, undo) in [
        (outward, OffsetSide::Right, 5, OffsetSide::Left),
        (inward, OffsetSide::Left, 2, OffsetSide::Right),
    ] {
        assert_eq!(candidate.side, side);
        assert_eq!(candidate.distance, r(distance));
        assert!(candidate.arc.facts().has_certified_endpoints());
        let restored =
            offset_explicit_arc(&candidate.arc, r(distance), undo, PredicatePolicy::STRICT)
                .unwrap()
                .arc;
        assert_eq!(restored.center(), arc.center());
        assert_eq!(restored.radius(), arc.radius());
        assert_eq!(restored.start(), arc.start());
        assert_eq!(restored.end(), arc.end());
        assert_eq!(restored.direction(), arc.direction());
        assert_eq!(restored.midpoint().unwrap(), p(0, 5));
    }
}

/// The side supplies the offset direction. Reject negative distance and inward motion
/// reaching or passing the center.
#[test]
fn cardinal_arc_offset_rejects_negative_distance_and_radius_collapse() {
    let arc = CircularArc::cardinal(
        p(0, 0),
        r(5),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        offset_cardinal_arc(&arc, r(-1), OffsetSide::Right, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::NegativeDistance
    );
    assert_eq!(
        offset_cardinal_arc(&arc, r(5), OffsetSide::Left, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::RadiusWouldCollapse
    );
    assert_eq!(
        offset_cardinal_arc(&arc, r(6), OffsetSide::Left, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::RadiusWouldCollapse
    );
}

/// The explicit radial construction also rejects a signed input distance and any inward
/// request that consumes the radius.
#[test]
fn explicit_circular_arc_offset_rejects_negative_distance_and_radius_collapse() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();

    assert_eq!(
        offset_explicit_arc(&arc, r(-1), OffsetSide::Right, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::NegativeDistance
    );
    assert_eq!(
        offset_explicit_arc(&arc, r(5), OffsetSide::Left, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::RadiusWouldCollapse
    );
    assert_eq!(
        offset_explicit_arc(&arc, r(6), OffsetSide::Left, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::RadiusWouldCollapse
    );
}
