//! Truth-table regressions for classification labels and predicate error text.
//!
//! Most fixtures construct labels and report metadata directly. The closed-ball
//! box check also exercises the geometric predicate and its receipt.
//! Candidate-retention booleans, such as Coplanar segment/ray retention and support
//! DOP overlap, must not be read as newly proved geometric intersections.

use hyperlimit::error::PredicateError;
use hyperlimit::{
    Aabb2Intersection, Aabb2PointLocation, Aabb3Intersection, Aabb3PointLocation, BallIntersection,
    Certainty, ClosedIntervalIntersection, ConvexPointLocation, CoplanarTriangleRelation, LineSide,
    PlaneSide, PointSegmentLocation, RayTriangleIntersection, RealIntervalLocation,
    RingEvenOddEdgeReport, RingPointLocation, SegmentIntersection, SegmentTriangleIntersection,
    Sign, SignKnowledge, SupportDopPlaneRelation, SupportDopRelation, TriangleTriangleIntersection,
};

/// Check all three sign-to-line/plane-side mappings and sign reversal.
#[test]
fn sign_side_conversions_cover_every_sign() {
    assert_eq!(LineSide::from(Sign::Negative), LineSide::Right);
    assert_eq!(LineSide::from(Sign::Zero), LineSide::On);
    assert_eq!(LineSide::from(Sign::Positive), LineSide::Left);

    assert_eq!(PlaneSide::from(Sign::Negative), PlaneSide::Below);
    assert_eq!(PlaneSide::from(Sign::Zero), PlaneSide::On);
    assert_eq!(PlaneSide::from(Sign::Positive), PlaneSide::Above);

    assert_eq!(Sign::Negative.reversed(), Sign::Positive);
    assert_eq!(Sign::Zero.reversed(), Sign::Zero);
    assert_eq!(Sign::Positive.reversed(), Sign::Negative);
}

/// Check exact/filtered sign extraction and absence for NonZero/Unknown knowledge.
///
/// Also verify that constructing a filtered zero retains Filtered certainty.
#[test]
fn sign_knowledge_exposes_only_concrete_known_signs() {
    assert_eq!(
        SignKnowledge::exact(Sign::Negative).sign(),
        Some(Sign::Negative)
    );
    assert_eq!(
        SignKnowledge::filtered(Sign::Positive).sign(),
        Some(Sign::Positive)
    );
    assert_eq!(SignKnowledge::NonZero.sign(), None);
    assert_eq!(SignKnowledge::Unknown.sign(), None);
    assert_eq!(
        SignKnowledge::filtered(Sign::Zero),
        SignKnowledge::Known {
            sign: Sign::Zero,
            certainty: Certainty::Filtered,
        }
    );
}

/// Check explicit boolean tables for the listed location and intersection enums.
///
/// The tables include conservative support-DOP candidates, interval/box/ball
/// labels, and Coplanar segment/ray retention. AABB3 overlap and narrow-phase
/// selection share the same table. No source geometry or predicate receipt is
/// constructed, so true does not independently establish intersection.
#[test]
fn inclusive_classification_helpers_cover_every_variant() {
    for (value, expected) in [
        (ConvexPointLocation::Degenerate, false),
        (ConvexPointLocation::Outside, false),
        (ConvexPointLocation::Boundary, true),
        (ConvexPointLocation::Inside, true),
    ] {
        assert_eq!(value.is_inside_or_boundary(), expected);
    }

    for (value, expected) in [
        (SupportDopRelation::Degenerate, false),
        (SupportDopRelation::Separated, false),
        (SupportDopRelation::BoundaryTouch, true),
        (SupportDopRelation::ConservativeOverlap, true),
    ] {
        assert_eq!(value.may_intersect(), expected);
    }

    for (value, expected) in [
        (SupportDopPlaneRelation::Degenerate, false),
        (SupportDopPlaneRelation::Below, false),
        (SupportDopPlaneRelation::Above, false),
        (SupportDopPlaneRelation::Intersecting, true),
    ] {
        assert_eq!(value.intersects_plane(), expected);
    }

    for (value, expected) in [
        (BallIntersection::Disjoint, false),
        (BallIntersection::ExternalContact, true),
        (BallIntersection::StrictOverlap, true),
    ] {
        assert_eq!(value.intersects(), expected);
    }

    for (value, expected) in [
        (PointSegmentLocation::OffLine, false),
        (PointSegmentLocation::CollinearOutside, false),
        (PointSegmentLocation::OnEndpoint, true),
        (PointSegmentLocation::OnSegment, true),
    ] {
        assert_eq!(value.is_on_segment(), expected);
    }

    for (value, expected) in [
        (SegmentTriangleIntersection::Disjoint, false),
        (SegmentTriangleIntersection::Proper, true),
        (SegmentTriangleIntersection::BoundaryTouch, true),
        (SegmentTriangleIntersection::Coplanar, true),
    ] {
        assert_eq!(value.may_intersect(), expected);
    }

    for (value, expected) in [
        (RayTriangleIntersection::Disjoint, false),
        (RayTriangleIntersection::Proper, true),
        (RayTriangleIntersection::BoundaryTouch, true),
        (RayTriangleIntersection::Coplanar, true),
    ] {
        assert_eq!(value.may_intersect(), expected);
    }

    for (value, expected) in [
        (RingPointLocation::Outside, false),
        (RingPointLocation::Boundary, true),
        (RingPointLocation::Inside, true),
    ] {
        assert_eq!(value.is_inside_or_boundary(), expected);
    }

    for (value, expected) in [
        (RealIntervalLocation::Below, false),
        (RealIntervalLocation::AtLowerEndpoint, true),
        (RealIntervalLocation::Interior, true),
        (RealIntervalLocation::AtUpperEndpoint, true),
        (RealIntervalLocation::Above, false),
    ] {
        assert_eq!(value.is_inside_or_boundary(), expected);
    }

    for (value, expected) in [
        (ClosedIntervalIntersection::Disjoint, false),
        (ClosedIntervalIntersection::Touching, true),
        (ClosedIntervalIntersection::Overlapping, true),
    ] {
        assert_eq!(value.intersects(), expected);
    }

    for (value, expected) in [
        (Aabb2PointLocation::Outside, false),
        (Aabb2PointLocation::Boundary, true),
        (Aabb2PointLocation::Inside, true),
    ] {
        assert_eq!(value.is_inside_or_boundary(), expected);
    }

    for (value, expected) in [
        (Aabb3PointLocation::Outside, false),
        (Aabb3PointLocation::Boundary, true),
        (Aabb3PointLocation::Inside, true),
    ] {
        assert_eq!(value.is_inside_or_boundary(), expected);
    }

    for (value, expected) in [
        (Aabb2Intersection::Disjoint, false),
        (Aabb2Intersection::Touching, true),
        (Aabb2Intersection::Overlapping, true),
    ] {
        assert_eq!(value.intersects(), expected);
    }

    for (value, expected) in [
        (Aabb3Intersection::Disjoint, false),
        (Aabb3Intersection::Touching, true),
        (Aabb3Intersection::Overlapping, true),
    ] {
        assert_eq!(value.intersects(), expected);
        assert_eq!(value.needs_narrow_phase(), expected);
    }
}

/// Check five segment-label helpers. The overlap-or-identity group
/// includes equal point-segments regardless of their zero length.
#[test]
fn segment_classification_helpers_cover_every_variant() {
    for value in [
        SegmentIntersection::Disjoint,
        SegmentIntersection::Proper,
        SegmentIntersection::EndpointTouch,
        SegmentIntersection::CollinearOverlap,
        SegmentIntersection::Identical,
    ] {
        assert_eq!(value.is_disjoint(), value == SegmentIntersection::Disjoint);
        assert_eq!(value.intersects(), value != SegmentIntersection::Disjoint);
        assert_eq!(
            value.is_proper_crossing(),
            value == SegmentIntersection::Proper
        );
        assert_eq!(
            value.is_endpoint_touch(),
            value == SegmentIntersection::EndpointTouch
        );
        assert_eq!(
            value.is_collinear_overlap_or_identical(),
            matches!(
                value,
                SegmentIntersection::CollinearOverlap | SegmentIntersection::Identical
            )
        );
    }
}

/// Check intersection and construction booleans for all seven triangle-pair labels.
///
/// This tests label dispatch without constructing geometry or retained reports.
#[test]
fn triangle_triangle_helpers_cover_every_variant() {
    for (value, intersects, needs_construction) in [
        (TriangleTriangleIntersection::Degenerate, false, false),
        (TriangleTriangleIntersection::Disjoint, false, false),
        (
            TriangleTriangleIntersection::NonCoplanarIntersection,
            true,
            true,
        ),
        (TriangleTriangleIntersection::BoundaryTouch, true, true),
        (TriangleTriangleIntersection::CoplanarDisjoint, false, false),
        (TriangleTriangleIntersection::CoplanarTouching, true, true),
        (
            TriangleTriangleIntersection::CoplanarOverlapping,
            true,
            true,
        ),
    ] {
        assert_eq!(value.intersects(), intersects);
        assert_eq!(value.needs_construction(), needs_construction);
    }
}

/// Check five coplanar graph-retention labels and three synthetic ring-edge records.
///
/// Unknown remains a graph candidate. Boundary, straddling, and nonstraddling ring
/// controls exercise helper booleans, not every metadata state or validation rule.
#[test]
fn coplanar_and_ring_evidence_helpers_cover_all_states() {
    for (relation, expected) in [
        (CoplanarTriangleRelation::Disjoint, false),
        (CoplanarTriangleRelation::Touching, true),
        (CoplanarTriangleRelation::Overlapping, true),
        (CoplanarTriangleRelation::CollinearLeft, true),
        (
            CoplanarTriangleRelation::Unknown(hyperlimit::PredicateRefinement {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided,
            }),
            true,
        ),
    ] {
        assert_eq!(relation.needs_graph_construction(), expected);
    }

    let boundary = RingEvenOddEdgeReport {
        edge_index: 0,
        segment_location: PointSegmentLocation::OnSegment,
        a_above: None,
        b_above: None,
        upward: None,
        orientation: None,
        crosses_right: false,
    };
    assert!(boundary.is_boundary());
    assert!(!boundary.is_y_straddling());

    let straddling = RingEvenOddEdgeReport {
        edge_index: 1,
        segment_location: PointSegmentLocation::OffLine,
        a_above: Some(false),
        b_above: Some(true),
        upward: Some(true),
        orientation: Some(Sign::Positive),
        crosses_right: true,
    };
    assert!(!straddling.is_boundary());
    assert!(straddling.is_y_straddling());

    let non_straddling = RingEvenOddEdgeReport {
        a_above: Some(true),
        b_above: Some(true),
        upward: None,
        orientation: None,
        crosses_right: false,
        ..straddling
    };
    assert!(!non_straddling.is_y_straddling());
}

/// Check both diagnostic prefixes and the rejected ball index.
///
/// With `std`, also require neither string-backed variant to expose a source error.
#[test]
fn predicate_errors_have_stable_human_readable_messages() {
    let capability = PredicateError::CapabilityUnavailable("exact sign");
    let real = PredicateError::Real("refinement aborted");
    assert_eq!(
        PredicateError::NegativeRadiusSquared.to_string(),
        "circle has a negative squared radius"
    );
    let invalid = PredicateError::NegativeRadius { operand: 1 };
    assert_eq!(invalid.to_string(), "ball operand 1 has a negative radius");

    assert_eq!(
        capability.to_string(),
        "predicate capability unavailable: exact sign"
    );
    assert_eq!(real.to_string(), "predicate Real error: refinement aborted");
    #[cfg(feature = "std")]
    {
        assert!(std::error::Error::source(&capability).is_none());
        assert!(std::error::Error::source(&real).is_none());
        assert!(std::error::Error::source(&invalid).is_none());
    }
}

/// A closed ball reaches a box exactly when the center's minimum
/// squared distance is at most the validated squared radius. Exercise
/// all three orderings against a box with two zero-width axes.
#[test]
fn closed_ball_box_incidence_includes_equality() {
    use core::cmp::Ordering;
    use hyperlimit::{
        Point3, PredicateOutcome, PredicatePolicy, compare_point_aabb3_distance_squared,
    };
    let origin = Point3::new(0.into(), 0.into(), 0.into());
    let corner = Point3::new(1.into(), 0.into(), 0.into());
    for (x, order, expected) in [
        (3, Ordering::Greater, false),
        (2, Ordering::Equal, true),
        (1, Ordering::Less, true),
    ] {
        let center = Point3::new(x.into(), 0.into(), 0.into());
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let result =
                compare_point_aabb3_distance_squared(&center, &corner, &origin, &1.into(), policy);
            let PredicateOutcome::Decided {
                value,
                certainty: Certainty::Exact,
                ..
            } = result
            else {
                panic!("integer box distance must certify: {result:?}");
            };
            assert_eq!(value, order);
            assert_eq!(value.is_le(), expected);
        }
    }
}

/// The image of a triangle under a plane's affine form is the closed
/// interval of its vertex extrema. Check all 27 ordered sign triples,
/// including a split through a vertex and both one-sided contacts.
#[test]
fn plane_triangle_relation_follows_the_extreme_vertex_sides() {
    use hyperlimit::PlaneTriangleRelation as Relation;
    let sides = [PlaneSide::Below, PlaneSide::On, PlaneSide::Above];
    for i in 0..3 {
        for j in 0..3 {
            for k in 0..3 {
                let expected = match (i.min(j).min(k), i.max(j).max(k)) {
                    (0, 0) => Relation::Below,
                    (1, 1) => Relation::Coplanar,
                    (2, 2) => Relation::Above,
                    (0, 2) => Relation::Split,
                    _ => Relation::BoundaryTouch,
                };
                let labels = [sides[i], sides[j], sides[k]];
                assert_eq!(Relation::from(labels), expected, "{labels:?}");
            }
        }
    }
}
