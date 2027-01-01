//! Check directed circular sweeps, supporting circles and clipped contacts.

use super::*;

/// Translation shifts the east and north endpoints together. Keep the radius-scaled
/// tangents, squared chord and exact quarter circumference.
#[test]
fn cardinal_arc_preserves_exact_radius_endpoints_and_length() {
    let arc = CircularArc::cardinal(
        p(2, 3),
        r(5),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(arc.start(), p(7, 3));
    assert_eq!(arc.end(), p(2, 8));
    assert_eq!(arc.facts().radius_squared, r(25));
    assert_eq!(arc.facts().quarter_turns, 1);
    assert_eq!(arc.chord_length_squared(), r(50));
    assert_eq!(
        arc.exact_length(),
        r(5) * Real::pi() * Real::new(Rational::fraction(1, 2).unwrap())
    );
    assert_eq!(arc.start_tangent(), p(0, 5));
    assert_eq!(arc.end_tangent(), p(-5, 0));
}

/// Clockwise travel from east to south rotates each radius to the right without normalizing
/// its magnitude.
#[test]
fn cardinal_arc_tangents_respect_clockwise_direction() {
    let arc = CircularArc::cardinal(
        p(2, 3),
        r(5),
        CardinalPoint::East,
        CardinalPoint::South,
        ArcDirection::Cw,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(arc.start_tangent(), p(0, -5));
    assert_eq!(arc.end_tangent(), p(-5, 0));
}

/// Distinguish a collapsed radius from a negative one at cardinal construction.
#[test]
fn cardinal_arc_rejects_invalid_radius() {
    assert_eq!(
        CircularArc::cardinal(
            p(0, 0),
            r(0),
            CardinalPoint::East,
            CardinalPoint::North,
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        CircularArcError::DegenerateRadius
    );
    assert_eq!(
        CircularArc::cardinal(
            p(0, 0),
            r(-1),
            CardinalPoint::East,
            CardinalPoint::North,
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        CircularArcError::NegativeRadius
    );
}

/// The reflected 3–4–5 radii have dot product 7 and determinant 24. Retain both endpoints,
/// the short sweep and the two oriented tangents.
#[test]
fn explicit_circular_arc_preserves_non_cardinal_endpoints_exactly() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();

    assert_eq!(arc.center(), &p(0, 0));
    assert_eq!(arc.radius(), &r(5));
    assert_eq!(arc.start(), &p(3, 4));
    assert_eq!(arc.end(), &p(-3, 4));
    assert_eq!(arc.direction(), ArcDirection::Ccw);
    assert_eq!(arc.facts().radius_squared, r(25));
    assert_eq!(arc.chord_length_squared(), r(36));
    assert_eq!(arc.facts().radial_dot, r(7));
    assert_eq!(arc.facts().radial_cross, r(24));
    assert_eq!(
        arc.facts().sweep_class,
        ExplicitArcSweepClass::LessThanHalfTurn
    );
    assert!(!arc.facts().known_full_circle);
    assert!(arc.facts().exact.all_exact_rational);
    assert_eq!(arc.start_tangent(), p(-4, 3));
    assert_eq!(arc.end_tangent(), p(-4, -3));
}

/// The clockwise sweep between reflected radii uses the right normal at both ends.
#[test]
fn explicit_circular_arc_tangents_respect_clockwise_direction() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Cw)
        .unwrap();

    assert_eq!(arc.start_tangent(), p(4, -3));
    assert_eq!(arc.end_tangent(), p(4, 3));
}

/// Antipodal and coincident radii select different turns despite zero determinant. Check
/// the standard lengths and bracket the clockwise major sweep. Its cosine
/// 7/25 lies strictly between 0 and 1/2, so the minor angle lies between
/// π/3 and π/2 and the clockwise length lies between 15π/2 and 25π/3.
#[test]
fn explicit_circular_arc_classifies_half_full_and_major_sweeps_exactly() {
    let half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, -4), ArcDirection::Ccw)
            .unwrap();
    let quarter =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
            .unwrap();
    let major =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Cw)
            .unwrap();
    let full = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(3, 4), ArcDirection::Cw)
        .unwrap();

    assert_eq!(half.facts().radial_cross, Real::zero());
    assert_eq!(half.facts().sweep_class, ExplicitArcSweepClass::HalfTurn);
    assert_eq!(half.certified_sweep_length(), Some(r(5) * Real::pi()));
    assert_eq!(
        quarter.certified_sweep_length(),
        Some(r(5) * Real::pi() * Real::new(Rational::fraction(1, 2).unwrap()))
    );
    assert_eq!(
        major.facts().sweep_class,
        ExplicitArcSweepClass::GreaterThanHalfTurn
    );
    let length = major.certified_sweep_length().unwrap();
    for (limit, order) in [
        (rq(15, 2), std::cmp::Ordering::Greater),
        (rq(25, 3), std::cmp::Ordering::Less),
    ] {
        assert_eq!(
            compare_reals(&length, &(limit * Real::pi()), PredicatePolicy::STRICT).value(),
            Some(order)
        );
    }
    assert_eq!(full.facts().sweep_class, ExplicitArcSweepClass::FullCircle);
    assert_eq!(full.certified_sweep_length(), Some(r(10) * Real::pi()));
}

/// Reflected 3–4–5 radii select opposite bisectors on the two directed
/// sweeps. Reversing both traversal and endpoints preserves the midpoint.
/// Exercise the result as the join of two strictly admitted subarcs.
#[test]
fn explicit_circular_arc_midpoint_preserves_directed_selection() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (end, direction, expected) in [
            (p(4, 2), ArcDirection::Ccw, p(7, 3)),
            (p(4, 2), ArcDirection::Cw, p(7, -7)),
            (p(4, -6), ArcDirection::Ccw, p(3, 1)),
            (p(4, -6), ArcDirection::Cw, p(11, -5)),
            (p(10, 2), ArcDirection::Cw, p(4, -6)),
            (p(10, 2), ArcDirection::Ccw, p(4, -6)),
        ] {
            let center = p(7, -2);
            let start = p(10, 2);
            let arc = ExplicitCircularArc::new(
                center.clone(),
                r(5),
                start.clone(),
                end.clone(),
                direction,
                policy,
            )
            .unwrap();
            let mid = arc.midpoint().unwrap();
            assert_eq!(mid, expected);
            let reverse = match direction {
                ArcDirection::Cw => ArcDirection::Ccw,
                ArcDirection::Ccw => ArcDirection::Cw,
            };
            let reversed = ExplicitCircularArc::new(
                center.clone(),
                r(5),
                end.clone(),
                start.clone(),
                reverse,
                policy,
            )
            .unwrap();
            assert_eq!(reversed.midpoint().unwrap(), mid);
            for (a, b) in [(start, mid.clone()), (mid, end)] {
                let part =
                    strict_new!(ExplicitCircularArc; center.clone(),r(5),a,b,direction).unwrap();
                assert!(part.facts().has_certified_endpoints());
                assert!(matches!(
                    part.facts().sweep_class,
                    ExplicitArcSweepClass::LessThanHalfTurn | ExplicitArcSweepClass::HalfTurn
                ));
            }
        }
    }
}

/// Separate support incidence from membership in the directed sweep, including both closed
/// endpoints and complementary arcs.
#[test]
fn explicit_circular_arc_classifies_point_membership_without_angles() {
    let minor =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
            .unwrap();
    assert_eq!(
        minor.classify_point(&p(0, 5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        minor.classify_point(&p(0, -5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnCircleOutsideSweep
    );
    assert_eq!(
        minor.classify_point(&p(5, 0), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnCircleOutsideSweep
    );
    assert_eq!(
        minor.classify_point(&p(2, 2), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OffCircle
    );
    assert_eq!(
        minor.classify_point(minor.start(), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        minor.classify_point(minor.end(), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );

    let half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(-5, 0), ArcDirection::Ccw)
            .unwrap();
    assert_eq!(
        half.classify_point(&p(0, 5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        half.classify_point(&p(0, -5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnCircleOutsideSweep
    );

    let major =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Cw)
            .unwrap();
    assert_eq!(
        major.classify_point(&p(0, 5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnCircleOutsideSweep
    );
    assert_eq!(
        major.classify_point(&p(0, -5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        major.classify_point(major.start(), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        major.classify_point(major.end(), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );

    let full = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(3, 4), ArcDirection::Cw)
        .unwrap();
    assert_eq!(
        full.classify_point(&p(0, 5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
}

/// Clip support roots to both operands. Check axial tangent, secant and miss witnesses, the
/// axis-only rejection of a diagonal and the general diagonal contacts.
#[test]
fn explicit_circular_arc_intersects_axis_aligned_segments_exactly() {
    let minor =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
            .unwrap();

    let chord = strict_segment!(p(-10, 4), p(10, 4));
    let chord_report = minor.intersect_axis_aligned_segment(&chord, PredicatePolicy::STRICT);
    assert_eq!(chord_report.class, LineExplicitArcIntersectionClass::Secant);
    assert_eq!(chord_report.points, vec![p(3, 4), p(-3, 4)]);

    let tangent = strict_segment!(p(-10, 5), p(10, 5));
    let tangent_report = minor.intersect_axis_aligned_segment(&tangent, PredicatePolicy::STRICT);
    assert_eq!(
        tangent_report.class,
        LineExplicitArcIntersectionClass::Tangent
    );
    assert_eq!(tangent_report.points, vec![p(0, 5)]);

    let off_sweep = strict_segment!(p(-10, -5), p(10, -5));
    let off_sweep_report =
        minor.intersect_axis_aligned_segment(&off_sweep, PredicatePolicy::STRICT);
    assert_eq!(
        off_sweep_report.class,
        LineExplicitArcIntersectionClass::Disjoint
    );
    assert!(off_sweep_report.points.is_empty());

    let outside_circle = strict_segment!(p(-10, 6), p(10, 6));
    let outside_report =
        minor.intersect_axis_aligned_segment(&outside_circle, PredicatePolicy::STRICT);
    assert_eq!(
        outside_report.class,
        LineExplicitArcIntersectionClass::Disjoint
    );
    assert!(outside_report.points.is_empty());

    let clipped = strict_segment!(p(2, 4), p(10, 4));
    let clipped_report = minor.intersect_axis_aligned_segment(&clipped, PredicatePolicy::STRICT);
    assert_eq!(
        clipped_report.class,
        LineExplicitArcIntersectionClass::OneTransversePoint
    );
    assert_eq!(clipped_report.points, vec![p(3, 4)]);

    let diagonal = strict_segment!(p(-10, -10), p(10, 10));
    let diagonal_report = minor.intersect_axis_aligned_segment(&diagonal, PredicatePolicy::STRICT);
    assert_eq!(
        diagonal_report.class,
        LineExplicitArcIntersectionClass::Unknown
    );
    let general_diagonal = strict_segment!(p(-6, -8), p(6, 8));
    let general_report = minor.intersect_segment(&general_diagonal, PredicatePolicy::STRICT);
    assert_eq!(
        general_report.class,
        LineExplicitArcIntersectionClass::OneTransversePoint
    );
    assert_eq!(general_report.points, vec![p(3, 4)]);

    let full_circle =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
            .unwrap();
    let full_report = full_circle.intersect_segment(&general_diagonal, PredicatePolicy::STRICT);
    assert_eq!(full_report.class, LineExplicitArcIntersectionClass::Secant);
    assert_eq!(full_report.points, vec![p(-3, -4), p(3, 4)]);

    let general_tangent = strict_segment!(p(-1, 7), p(7, 1));
    let tangent_report = minor.intersect_segment(&general_tangent, PredicatePolicy::STRICT);
    assert_eq!(
        tangent_report.class,
        LineExplicitArcIntersectionClass::Tangent
    );
    assert_eq!(tangent_report.points, vec![p(3, 4)]);
}

/// Check equality, directed coverage, partial overlap, isolated shared endpoints and
/// disjoint sweeps. A changed center leaves the common-support classifier.
#[test]
fn explicit_circular_arc_classifies_same_circle_overlap() {
    let top_half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(-5, 0), ArcDirection::Ccw)
            .unwrap();
    let same =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(-5, 0), ArcDirection::Ccw)
            .unwrap();
    let subset =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
            .unwrap();
    let left_half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, 5), p(0, -5), ArcDirection::Ccw)
            .unwrap();
    let lower_left =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(-5, 0), p(0, -5), ArcDirection::Ccw)
            .unwrap();
    let lower_right =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, -5), p(5, 0), ArcDirection::Ccw)
            .unwrap();
    let bottom_minor =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(-3, -4), p(3, -4), ArcDirection::Ccw)
            .unwrap();
    let full = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(3, 4), ArcDirection::Ccw)
        .unwrap();
    let other_circle =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(13, 4), p(7, 4), ArcDirection::Ccw)
            .unwrap();

    let equal = top_half.classify_same_circle_overlap(&same, PredicatePolicy::STRICT);
    assert_eq!(equal.class, ExplicitArcOverlapClass::Equal);
    assert_eq!(equal.shared_endpoints, vec![p(5, 0), p(-5, 0)]);

    let covers = top_half.classify_same_circle_overlap(&subset, PredicatePolicy::STRICT);
    assert_eq!(covers.class, ExplicitArcOverlapClass::FirstCoversSecond);
    assert!(covers.shared_endpoints.is_empty());

    let covered = subset.classify_same_circle_overlap(&top_half, PredicatePolicy::STRICT);
    assert_eq!(covered.class, ExplicitArcOverlapClass::SecondCoversFirst);

    let overlap = top_half.classify_same_circle_overlap(&left_half, PredicatePolicy::STRICT);
    assert_eq!(overlap.class, ExplicitArcOverlapClass::Overlap);
    assert!(overlap.shared_endpoints.is_empty());

    let touch = top_half.classify_same_circle_overlap(&lower_left, PredicatePolicy::STRICT);
    assert_eq!(touch.class, ExplicitArcOverlapClass::EndpointTouch);
    assert_eq!(touch.shared_endpoints, vec![p(-5, 0)]);

    let disjoint = top_half.classify_same_circle_overlap(&lower_right, PredicatePolicy::STRICT);
    assert_eq!(disjoint.class, ExplicitArcOverlapClass::EndpointTouch);
    assert_eq!(disjoint.shared_endpoints, vec![p(5, 0)]);

    let disjoint = top_half.classify_same_circle_overlap(&bottom_minor, PredicatePolicy::STRICT);
    assert_eq!(disjoint.class, ExplicitArcOverlapClass::Disjoint);
    assert!(disjoint.shared_endpoints.is_empty());

    let full_cover = full.classify_same_circle_overlap(&top_half, PredicatePolicy::STRICT);
    assert_eq!(full_cover.class, ExplicitArcOverlapClass::FirstCoversSecond);

    let different = top_half.classify_same_circle_overlap(&other_circle, PredicatePolicy::STRICT);
    assert_eq!(different.class, ExplicitArcOverlapClass::DifferentCircle);
}

/// Compare squared center distance with squared radius sum and difference. Both internal
/// and external tangency here give the same east-pole witness.
#[test]
fn explicit_circular_arc_classifies_retained_circle_relation() {
    let base = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
        .unwrap();
    let same =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, 5), p(-5, 0), ArcDirection::Ccw)
            .unwrap();
    let separate =
        strict_new!(ExplicitCircularArc; p(20, 0), r(5), p(25, 0), p(20, 5), ArcDirection::Ccw)
            .unwrap();
    let external =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(15, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let secant =
        strict_new!(ExplicitCircularArc; p(6, 0), r(5), p(11, 0), p(6, 5), ArcDirection::Ccw)
            .unwrap();
    let internal =
        strict_new!(ExplicitCircularArc; p(3, 0), r(2), p(5, 0), p(3, 2), ArcDirection::Ccw)
            .unwrap();
    let contained =
        strict_new!(ExplicitCircularArc; p(1, 0), r(2), p(3, 0), p(1, 2), ArcDirection::Ccw)
            .unwrap();

    let same_report = base.classify_circle_relation(&same, PredicatePolicy::STRICT);
    assert_eq!(same_report.class, ExplicitCircleRelationClass::SameCircle);
    assert_eq!(same_report.center_distance_squared, r(0));
    assert_eq!(same_report.radius_sum_squared, r(100));
    assert_eq!(same_report.radius_difference_squared, r(0));

    assert_eq!(
        base.classify_circle_relation(&separate, PredicatePolicy::STRICT)
            .class,
        ExplicitCircleRelationClass::Separate
    );
    let external_report = base.classify_circle_relation(&external, PredicatePolicy::STRICT);
    assert_eq!(
        external_report.class,
        ExplicitCircleRelationClass::ExternallyTangent
    );
    assert_eq!(external_report.tangent_point, Some(p(5, 0)));
    assert_eq!(
        base.classify_circle_relation(&secant, PredicatePolicy::STRICT)
            .class,
        ExplicitCircleRelationClass::Secant
    );
    let internal_report = base.classify_circle_relation(&internal, PredicatePolicy::STRICT);
    assert_eq!(
        internal_report.class,
        ExplicitCircleRelationClass::InternallyTangent
    );
    assert_eq!(internal_report.tangent_point, Some(p(5, 0)));
    assert_eq!(
        base.classify_circle_relation(&contained, PredicatePolicy::STRICT)
            .class,
        ExplicitCircleRelationClass::Contained
    );
}

/// Changing the second sweep can exclude the common tangent point. Keep the circle witness
/// even when arc contact is absent.
#[test]
fn explicit_circular_arc_classifies_tangent_intersections_by_sweep_membership() {
    let base = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
        .unwrap();
    let tangent_on_both =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(5, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let tangent_outside_sweep =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(15, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let secant =
        strict_new!(ExplicitCircularArc; p(6, 0), r(5), p(11, 0), p(6, 5), ArcDirection::Ccw)
            .unwrap();
    let same = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
        .unwrap();

    let on_both = base.classify_tangent_intersection(&tangent_on_both, PredicatePolicy::STRICT);
    assert_eq!(on_both.class, ExplicitArcTangentClass::TangentOnBoth);
    assert_eq!(
        on_both.circle_relation,
        ExplicitCircleRelationClass::ExternallyTangent
    );
    assert_eq!(on_both.tangent_point, Some(p(5, 0)));

    let outside =
        base.classify_tangent_intersection(&tangent_outside_sweep, PredicatePolicy::STRICT);
    assert_eq!(
        outside.class,
        ExplicitArcTangentClass::CircleTangentOutsideArcSweep
    );
    assert_eq!(outside.tangent_point, Some(p(5, 0)));

    let secant_report = base.classify_tangent_intersection(&secant, PredicatePolicy::STRICT);
    assert_eq!(
        secant_report.class,
        ExplicitArcTangentClass::NotCircleTangent
    );
    assert_eq!(
        secant_report.circle_relation,
        ExplicitCircleRelationClass::Secant
    );

    let same_report = base.classify_tangent_intersection(&same, PredicatePolicy::STRICT);
    assert_eq!(same_report.class, ExplicitArcTangentClass::NotCircleTangent);
    assert_eq!(
        same_report.circle_relation,
        ExplicitCircleRelationClass::SameCircle
    );
}

/// Clip the two 3–4–5 intersection points to a quadrant. Distinguish a retained tangent, an
/// excluded circle contact, separate circles and a shared support.
#[test]
fn explicit_circular_arc_intersects_different_circle_arcs_exactly() {
    let full_left =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
            .unwrap();
    let full_right =
        strict_new!(ExplicitCircularArc; p(6, 0), r(5), p(11, 0), p(11, 0), ArcDirection::Ccw)
            .unwrap();
    let two_points = full_left.intersect_arc(&full_right, PredicatePolicy::STRICT);
    assert_eq!(two_points.class, ExplicitArcIntersectionClass::TwoPoints);
    assert_eq!(
        two_points.circle_relation,
        ExplicitCircleRelationClass::Secant
    );
    assert_eq!(two_points.points, vec![p(3, 4), p(3, -4)]);

    let top_quarter =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
            .unwrap();
    let one_point = top_quarter.intersect_arc(&full_right, PredicatePolicy::STRICT);
    assert_eq!(one_point.class, ExplicitArcIntersectionClass::OnePoint);
    assert_eq!(one_point.points, vec![p(3, 4)]);

    let external_tangent =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(5, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let tangent = top_quarter.intersect_arc(&external_tangent, PredicatePolicy::STRICT);
    assert_eq!(tangent.class, ExplicitArcIntersectionClass::OnePoint);
    assert_eq!(
        tangent.circle_relation,
        ExplicitCircleRelationClass::ExternallyTangent
    );
    assert_eq!(tangent.points, vec![p(5, 0)]);

    let tangent_outside =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(15, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let outside = top_quarter.intersect_arc(&tangent_outside, PredicatePolicy::STRICT);
    assert_eq!(
        outside.class,
        ExplicitArcIntersectionClass::CircleIntersectionsOutsideArcSweeps
    );
    assert!(outside.points.is_empty());

    let separate =
        strict_new!(ExplicitCircularArc; p(20, 0), r(5), p(25, 0), p(25, 0), ArcDirection::Ccw)
            .unwrap();
    let disjoint = full_left.intersect_arc(&separate, PredicatePolicy::STRICT);
    assert_eq!(disjoint.class, ExplicitArcIntersectionClass::Disjoint);

    let same = full_left.intersect_arc(&top_quarter, PredicatePolicy::STRICT);
    assert_eq!(same.class, ExplicitArcIntersectionClass::SameCircle);
}

/// Check which evidence the scheduler retains for coincident supports, secant circles and a
/// tangent outside the selected sweep.
#[test]
fn explicit_circular_arc_schedules_arrangement_predicates() {
    let full_left =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
            .unwrap();
    let full_right =
        strict_new!(ExplicitCircularArc; p(6, 0), r(5), p(11, 0), p(11, 0), ArcDirection::Ccw)
            .unwrap();
    let two_points = full_left.arrange_with(&full_right, PredicatePolicy::STRICT);
    assert_eq!(
        two_points.class,
        ExplicitArcArrangementClass::DifferentCircleTwoPoints
    );
    assert!(two_points.overlap.is_none());
    let intersection = two_points.intersection.unwrap();
    assert_eq!(intersection.class, ExplicitArcIntersectionClass::TwoPoints);
    assert_eq!(
        intersection.circle_relation,
        ExplicitCircleRelationClass::Secant
    );
    assert_eq!(intersection.points, [p(3, 4), p(3, -4)]);

    let top_quarter =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
            .unwrap();
    let same_circle = full_left.arrange_with(&top_quarter, PredicatePolicy::STRICT);
    assert_eq!(
        same_circle.class,
        ExplicitArcArrangementClass::SameCircleFirstCoversSecond
    );
    assert!(same_circle.intersection.is_none());
    let overlap = same_circle.overlap.unwrap();
    assert_eq!(overlap.class, ExplicitArcOverlapClass::FirstCoversSecond);
    assert_eq!(overlap.shared_endpoints, [p(5, 0)]);

    let disjoint_same_circle =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, -5), p(-5, 0), ArcDirection::Cw)
            .unwrap();
    let disjoint = top_quarter.arrange_with(&disjoint_same_circle, PredicatePolicy::STRICT);
    assert_eq!(
        disjoint.class,
        ExplicitArcArrangementClass::SameCircleDisjoint
    );
    assert!(disjoint.intersection.is_none());
    let overlap = disjoint.overlap.unwrap();
    assert_eq!(overlap.class, ExplicitArcOverlapClass::Disjoint);
    assert!(overlap.shared_endpoints.is_empty());

    let tangent_outside =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(15, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let outside = top_quarter.arrange_with(&tangent_outside, PredicatePolicy::STRICT);
    assert_eq!(
        outside.class,
        ExplicitArcArrangementClass::DifferentCircleOutsideArcSweeps
    );
    assert!(outside.overlap.is_none());
    let excluded = outside.intersection.unwrap();
    assert_eq!(
        excluded.class,
        ExplicitArcIntersectionClass::CircleIntersectionsOutsideArcSweeps
    );
    assert_eq!(
        excluded.circle_relation,
        ExplicitCircleRelationClass::ExternallyTangent
    );
    assert!(excluded.points.is_empty());
}

/// Identify the offending endpoint of an invalid sweep. Two equal valid endpoints select a
/// full turn with a zero chord.
#[test]
fn explicit_circular_arc_rejects_off_circle_endpoints_and_marks_full_circle() {
    assert_eq!(
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(4, 4), ArcDirection::Cw)
            .unwrap_err(),
        CircularArcError::EndPointOffCircle
    );
    assert_eq!(
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(4, 4), p(3, 4), ArcDirection::Cw)
            .unwrap_err(),
        CircularArcError::StartPointOffCircle
    );

    let full = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(3, 4), ArcDirection::Cw)
        .unwrap();
    assert!(full.facts().known_full_circle);
    assert_eq!(full.chord_length_squared(), Real::zero());
}

/// A logarithmic identity hides endpoint equality from strict comparison. The approximate
/// policy admits a qualified full turn without certifying its incidence.
#[test]
fn explicit_circular_arc_uses_the_selected_policy_for_incidence() {
    let undecidable_zero = ((Real::pi() * Real::e()).ln().unwrap())
        - (Real::pi().ln().unwrap() + Real::e().ln().unwrap());
    let equivalent_end = Point2::new(r(3) + undecidable_zero, r(4));

    let full = ExplicitCircularArc::new(
        p(0, 0),
        r(5),
        p(3, 4),
        equivalent_end.clone(),
        ArcDirection::Cw,
        PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    assert!(full.facts().known_full_circle);
    let facts = full.facts();
    assert_eq!(
        full.midpoint(),
        Err(hyperpath::ArcMidpointError::Uncertified(Box::new([
            facts.start_incidence,
            facts.end_incidence,
            facts.chord_order
        ])))
    );
    assert!(!full.facts().has_certified_endpoints());
    assert!(full.certified_sweep_length().is_none());

    assert_eq!(
        strict_new!(ExplicitCircularArc;
            p(0, 0),
            r(5),
            p(3, 4),
            equivalent_end,
            ArcDirection::Cw,
        )
        .unwrap_err(),
        CircularArcError::PredicateUnresolved
    );
}
