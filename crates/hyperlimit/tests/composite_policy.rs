//! Composite-policy qualification and retained symbolic-geometry regressions.
//!
//! Terminal controls are paired with the original now-recognized unit-circle
//! identity. Tests distinguish unresolved strict queries, qualified replay and
//! certified completion; individual assertions below determine whether value,
//! relation, receipt or source replay is actually checked. No dispatch counters
//! establish the absence of a coplanarity retest in this file.

use hyperlimit::{
    Certainty, Plane3, Point3, PredicateOutcome, PredicatePolicy, classify_halfspace_feasibility3,
    classify_ray_triangle3_intersection_report,
};
use hyperreal::Real;

#[path = "support/certified.rs"]
mod receipt;
use receipt::certified;

/// Construct exact integer x/y coordinates with an already-exact symbolic or rational z.
fn point(x: i64, y: i64, z: Real) -> Point3 {
    Point3::new(Real::from(x), Real::from(y), z)
}

/// Preserve sin(e)^2 + cos(e)^2 - 1 as a mathematical-zero regression for stronger recognition.
fn original_unit_circle_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    &sine * &sine + &cosine * &cosine - Real::one()
}

/// Share the unresolved symbolic control with the library's policy tests.
#[path = "../src/test_support/terminal.rs"]
mod terminal;
use terminal::terminally_unresolved_zero as terminal_zero;

#[test]
/// Require strict Unknown then an Approximate decided receipt for a ray with symbolic-zero origin height.
/// The test does not inspect the decided relation or point coordinates.
fn ray_report_marks_a_terminal_approximation_from_a_child_predicate() {
    let a = point(0, 0, Real::from(0));
    let b = point(1, 0, Real::from(0));
    let c = point(0, 1, Real::from(0));
    let origin = point(0, 0, terminal_zero());
    let direction = point(0, 0, Real::from(1));

    assert!(matches!(
        classify_ray_triangle3_intersection_report(
            &origin,
            &direction,
            &a,
            &b,
            &c,
            PredicatePolicy::STRICT,
        ),
        PredicateOutcome::Unknown { .. }
    ));
    assert!(matches!(
        classify_ray_triangle3_intersection_report(
            &origin,
            &direction,
            &a,
            &b,
            &c,
            PredicatePolicy::APPROXIMATE_512,
        ),
        PredicateOutcome::Decided {
            certainty: Certainty::Approximate,
            ..
        }
    ));
}

#[test]
/// Require strict Unknown then Approximate completion for a constant symbolic-zero halfspace constraint.
/// This witness checks qualification, not the returned feasibility status or point.
fn halfspace_report_marks_terminal_approximation_used_to_accept_a_witness() {
    let plane = Plane3::new(point(0, 0, Real::from(0)), terminal_zero());

    assert!(matches!(
        classify_halfspace_feasibility3(core::slice::from_ref(&plane), PredicatePolicy::STRICT),
        PredicateOutcome::Unknown { .. }
    ));
    assert!(matches!(
        classify_halfspace_feasibility3(&[plane], PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            certainty: Certainty::Approximate,
            ..
        }
    ));
}

#[test]
/// Require certified completion of a rational ray query even when approximation is permitted.
fn composite_reports_remain_certified_for_exact_rational_inputs() {
    let a = point(0, 0, Real::from(0));
    let b = point(1, 0, Real::from(0));
    let c = point(0, 1, Real::from(0));
    let origin = point(0, 0, Real::from(1));
    let direction = point(0, 0, Real::from(-1));
    let report = classify_ray_triangle3_intersection_report(
        &origin,
        &direction,
        &a,
        &b,
        &c,
        PredicatePolicy::APPROXIMATE_512,
    );

    assert!(matches!(
        report,
        PredicateOutcome::Decided {
            certainty: Certainty::Exact | Certainty::Filtered,
            ..
        }
    ));
}

#[test]
/// Require an Exact Proper hit on the retained pi/16 trigonometric triangle under STRICT.
/// The result contract is tested; this file does not instrument the dispatch sequence.
fn ray_hits_on_computable_triangles_are_certified_without_a_coplanarity_retest() {
    // The ray/plane construction supplies incidence with the support plane.
    // Preserve the trigonometric source fixture and exact proper-hit expectation;
    // this assertion does not require a particular coplanarity decision path.
    let angle = (Real::pi() / Real::from(16)).unwrap();
    let (sine, cosine) = (angle.clone().sin(), angle.cos());
    let a = Point3::new(Real::from(10), Real::zero(), Real::zero());
    let b = Point3::new(
        Real::zero(),
        &cosine * Real::from(10),
        &sine * Real::from(10),
    );
    let c = Point3::new(
        Real::zero(),
        &sine * Real::from(-10),
        &cosine * Real::from(10),
    );
    let origin = point(0, 0, Real::from(0));
    let direction = point(1, 1, Real::from(2));

    let report = classify_ray_triangle3_intersection_report(
        &origin,
        &direction,
        &a,
        &b,
        &c,
        PredicatePolicy::STRICT,
    );
    let PredicateOutcome::Decided {
        value, certainty, ..
    } = report
    else {
        panic!("a proper hit on a computable triangle must be certified");
    };
    assert_eq!(certainty, Certainty::Exact);
    assert_eq!(value.relation, hyperlimit::RayTriangleIntersection::Proper);
}

#[test]
/// Require a decided STRICT ray report with BoundaryTouch and OnVertex for the authored (10,0,0) vertex.
/// Check the vertex, projection parameter and source replay against the plane ratio.
fn ray_through_an_exact_vertex_of_a_computable_triangle_is_a_certified_boundary_touch() {
    // The ray reaches the authored vertex (10,0,0). Preserve that independent
    // contact expectation without assuming a scalar identity is unprovable or
    // asserting which retained-side or reconstruction path established it.
    let angle = (Real::pi() / Real::from(16)).unwrap();
    let (sine, cosine) = (angle.clone().sin(), angle.cos());
    let a = Point3::new(Real::from(10), Real::zero(), Real::zero());
    let b = Point3::new(
        &cosine * Real::from(10),
        &sine * Real::from(10),
        Real::zero(),
    );
    let c = Point3::new(
        &cosine * Real::from(10),
        Real::zero(),
        &sine * Real::from(10),
    );
    let origin = point(-20, 0, Real::from(0));
    let direction = point(1, 0, Real::from(0));

    let report = classify_ray_triangle3_intersection_report(
        &origin,
        &direction,
        &a,
        &b,
        &c,
        PredicatePolicy::STRICT,
    );
    let PredicateOutcome::Decided { value, .. } = report else {
        panic!("a ray through an exact vertex must be certified");
    };
    assert_eq!(
        value.relation,
        hyperlimit::RayTriangleIntersection::BoundaryTouch
    );
    assert_eq!(
        value.triangle_location.map(certified),
        Some(hyperlimit::Triangle3Location::OnVertex)
    );
    assert_eq!(value.point.as_ref(), Some(&a));
    assert_eq!(value.parameter, Some(Real::from(30)));
    certified(value.validate_against_sources(
        &origin,
        &direction,
        &a,
        &b,
        &c,
        PredicatePolicy::STRICT,
    ))
    .unwrap();
}

#[test]
/// Require certified unit-circle ray/halfspace results through strict/approximate/strict calls.
/// Check the zero ray parameter, vertex contact, strict source replay and feasible halfspace replay.
fn original_unit_circle_inputs_now_produce_certified_composite_reports() {
    let a = point(0, 0, Real::zero());
    let b = point(1, 0, Real::zero());
    let c = point(0, 1, Real::zero());
    let origin = point(0, 0, original_unit_circle_zero());
    let direction = point(0, 0, Real::one());
    let plane = Plane3::new(point(0, 0, Real::zero()), original_unit_circle_zero());
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let PredicateOutcome::Decided {
            value: ray,
            certainty: Certainty::Exact | Certainty::Filtered,
            ..
        } = classify_ray_triangle3_intersection_report(&origin, &direction, &a, &b, &c, policy)
        else {
            panic!("the original ray now has an exact unit-circle proof");
        };
        assert_eq!(
            ray.relation,
            hyperlimit::RayTriangleIntersection::BoundaryTouch
        );
        assert_eq!(
            ray.triangle_location.map(certified),
            Some(hyperlimit::Triangle3Location::OnVertex)
        );
        assert_eq!(ray.parameter, Some(Real::zero()));
        certified(ray.validate_against_sources(
            &origin,
            &direction,
            &a,
            &b,
            &c,
            PredicatePolicy::STRICT,
        ))
        .unwrap();
        let PredicateOutcome::Decided {
            value: halfspace,
            certainty: Certainty::Exact | Certainty::Filtered,
            ..
        } = classify_halfspace_feasibility3(core::slice::from_ref(&plane), policy)
        else {
            panic!("the original halfspace now has an exact unit-circle proof");
        };
        assert!(halfspace.is_feasible());
        assert!(matches!(
            halfspace
                .validate_against_planes(core::slice::from_ref(&plane), PredicatePolicy::STRICT),
            PredicateOutcome::Decided {
                value: true,
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            }
        ));
    }
}

/// Keep the receipt of the endpoint equality that reduces either spatial segment to a point.
#[test]
fn collapsed_segment_keeps_its_qualified_equality_in_either_operand_order() {
    use hyperlimit::{Escalation, Segment3Intersection, classify_segment3_intersection};

    let left = point(-1, 0, Real::zero());
    let right = point(1, 0, Real::zero());
    for (y, relation) in [
        (0, Segment3Intersection::EndpointTouch),
        (1, Segment3Intersection::CoplanarDisjoint),
    ] {
        let point_a = point(0, y, Real::zero());
        let point_b = point(0, y, terminal_zero());
        for (a, b, c, d) in [
            (&point_a, &point_b, &left, &right),
            (&left, &right, &point_a, &point_b),
        ] {
            let classify = |policy| classify_segment3_intersection(a, b, c, d, policy);
            assert!(matches!(
                classify(PredicatePolicy::STRICT),
                PredicateOutcome::Unknown { .. }
            ));
            let expected =
                PredicateOutcome::decided(relation, Certainty::Approximate, Escalation::Refined);
            assert_eq!(classify(PredicatePolicy::APPROXIMATE_512), expected);
            let cases = [(a.clone(), b.clone(), c.clone(), d.clone())];
            assert_eq!(
                hyperlimit::classify_segment3_intersection_batch(
                    &cases,
                    PredicatePolicy::APPROXIMATE_512
                ),
                [expected]
            );
            #[cfg(feature = "parallel")]
            assert_eq!(
                hyperlimit::classify_segment3_intersection_batch_parallel(
                    &cases,
                    PredicatePolicy::APPROXIMATE_512
                ),
                [expected]
            );
            assert!(matches!(
                classify(PredicatePolicy::STRICT),
                PredicateOutcome::Unknown { .. }
            ));
        }
        let recognized = point(0, y, original_unit_circle_zero());
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            assert!(matches!(
                classify_segment3_intersection(&point_a, &recognized, &left, &right, policy),
                PredicateOutcome::Decided {
                    value,
                    certainty: Certainty::Exact | Certainty::Filtered,
                    ..
                } if value == relation
            ));
        }
    }
}

/// A terminal zero in a Farkas weighted normal or stored offset comparison
/// qualifies replay. A certificate-free claim must likewise propagate uncertainty.
#[test]
fn halfspace_replay_preserves_terminal_decisions() {
    use hyperlimit::{HalfspaceFeasibilityReport, HalfspaceInfeasibilityCertificate};
    let certificate = HalfspaceInfeasibilityCertificate {
        active_planes: [Some(0), None, None, None],
        multipliers: [1.into(), 0.into(), 0.into(), 0.into()],
        offset_sum: 1.into(),
    };
    for (normal, offset_sum) in [
        (terminal_zero(), Real::one()),
        (Real::zero(), Real::one() + terminal_zero()),
    ] {
        let planes = [Plane3::new(point(0, 0, normal), Real::one())];
        let report =
            HalfspaceFeasibilityReport::infeasible(Some(HalfspaceInfeasibilityCertificate {
                offset_sum,
                ..certificate.clone()
            }));
        assert!(matches!(
            report.validate_against_planes(&planes, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            report.validate_against_planes(&planes, PredicatePolicy::APPROXIMATE_512),
            PredicateOutcome::Decided {
                value: true,
                certainty: Certainty::Approximate,
                ..
            }
        ));
    }
    let planes = [Plane3::new(point(0, 0, Real::zero()), terminal_zero())];
    let claim = HalfspaceFeasibilityReport::infeasible(None);
    assert!(matches!(
        claim.validate_against_planes(&planes, PredicatePolicy::STRICT),
        PredicateOutcome::Unknown { .. }
    ));
    assert!(matches!(
        claim.validate_against_planes(&planes, PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: false,
            certainty: Certainty::Approximate,
            ..
        }
    ));
}

/// Replaying a zero-width support slab whose minimum is an unresolved symbolic
/// zero must preserve the strict refusal and any terminal approximation.
#[test]
fn dop_box_and_plane_replay_keep_the_slab_decision() {
    use hyperlimit::{SupportDop3, SupportSlab3};
    let approx = PredicatePolicy::APPROXIMATE_512;
    let axis = point(1, 0, 0.into());
    let dop = SupportDop3::from_slabs(vec![SupportSlab3::new(
        axis.clone(),
        terminal_zero(),
        0.into(),
    )]);
    let origin = point(0, 0, 0.into());
    let plane = Plane3::new(axis, 0.into());
    let box_report = dop
        .classify_aabb3_report(&origin, &origin, approx)
        .value()
        .unwrap();
    let plane_report = dop.classify_plane3_report(&plane, approx).value().unwrap();
    let strict = PredicatePolicy::STRICT;
    for sources in [None, Some((&dop, &origin, &origin))] {
        assert_eq!(
            box_report.replay(sources, strict),
            PredicateOutcome::unknown(
                hyperlimit::RefinementNeed::RealRefinement,
                hyperlimit::Escalation::Undecided
            )
        );
        assert!(matches!(
            box_report.replay(sources, approx),
            PredicateOutcome::Decided {
                value: Ok(()),
                certainty: Certainty::Approximate,
                ..
            }
        ));
    }
    for sources in [None, Some((&dop, &plane))] {
        assert!(matches!(
            plane_report.replay(sources, strict),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            plane_report.replay(sources, approx),
            PredicateOutcome::Decided {
                value: Ok(()),
                certainty: Certainty::Approximate,
                ..
            }
        ));
    }

    // Local evidence on a rational carrier certifies. Only the alternate
    // source requires the terminal comparison, even when replay rejects it.
    let rational = SupportDop3::from_slabs(vec![SupportSlab3::new(
        plane.normal.clone(),
        0.into(),
        0.into(),
    )]);
    let box_report = rational
        .classify_aabb3_report(&origin, &origin, strict)
        .value()
        .unwrap();
    let plane_report = rational
        .classify_plane3_report(&plane, strict)
        .value()
        .unwrap();
    assert!(matches!(
        box_report.replay(Some((&dop, &origin, &origin)), strict),
        PredicateOutcome::Unknown { .. }
    ));
    assert!(matches!(
        plane_report.replay(Some((&dop, &plane)), strict),
        PredicateOutcome::Unknown { .. }
    ));
    assert!(matches!(
        box_report.replay(Some((&dop, &origin, &origin)), approx),
        PredicateOutcome::Decided {
            value: Err(hyperlimit::SupportDopAabb3ValidationError::SourceReplayMismatch),
            certainty: Certainty::Approximate,
            ..
        }
    ));
    assert!(matches!(
        plane_report.replay(Some((&dop, &plane)), approx),
        PredicateOutcome::Decided {
            value: Err(hyperlimit::SupportDopPlane3ValidationError::SourceReplayMismatch),
            certainty: Certainty::Approximate,
            ..
        }
    ));
}

/// A symbolic zero margin requires a terminal comparison. A failed refresh must
/// leave the previously published witnesses available for validation and retry.
#[test]
fn witnessed_refresh_preserves_the_carrier_on_failure() {
    use hyperlimit::{SupportDopAxis3, SupportDopExpansionReport, WitnessedSupportDop3};
    let initial = [
        point(0, 0, 0.into()),
        point(2, 2, 0.into()),
        point(1, 1, 0.into()),
    ];
    let axes = [
        SupportDopAxis3::new([1, 0, 0]),
        SupportDopAxis3::new([0, 1, 0]),
    ];
    let strict = PredicatePolicy::STRICT;
    let approx = PredicatePolicy::APPROXIMATE_512;
    let PredicateOutcome::Decided {
        value: Ok(mut carrier),
        certainty: Certainty::Approximate,
        ..
    } = WitnessedSupportDop3::build(
        &initial,
        &axes,
        Some(SupportDopExpansionReport::integer_grid_rounding(
            2,
            terminal_zero(),
        )),
        approx,
    )
    else {
        panic!("expected a qualified carrier")
    };
    let zero_margin = WitnessedSupportDop3::build(&initial, &axes, None, strict)
        .value()
        .unwrap()
        .unwrap();
    assert_eq!(zero_margin.slabs, carrier.slabs);
    assert_eq!(zero_margin.replay(&initial, strict).value(), Some(Ok(())));
    for outcome in [
        carrier.expansion.replay(strict),
        carrier.replay(&initial, strict),
    ] {
        assert_eq!(
            outcome,
            PredicateOutcome::unknown(
                hyperlimit::RefinementNeed::RealRefinement,
                hyperlimit::Escalation::Undecided
            )
        );
    }
    assert!(matches!(
        carrier.replay(&initial, approx),
        PredicateOutcome::Decided {
            value: Ok(()),
            certainty: Certainty::Approximate,
            ..
        }
    ));
    let original = carrier.clone();
    let mut changed = initial.clone();
    changed[2] = point(3, 4, 0.into());
    assert!(matches!(
        carrier.refresh(&changed, &[2], PredicatePolicy::STRICT),
        PredicateOutcome::Unknown { .. }
    ));
    assert_eq!(carrier, original);
    assert!(
        matches!(carrier.refresh(&changed, &[2], PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided { value: Ok(r), certainty: Certainty::Approximate, .. } if r.axes_extended == 2)
    );
    assert_eq!(carrier.slabs[0].max.distance, Real::from(3));
    assert_eq!(carrier.slabs[1].max.distance, Real::from(4));
}

/// Require the original strict sign refusal or the approximate terminal receipt
/// for both successful and contradictory expansion claims.
#[test]
fn expansion_replay_preserves_sign_qualification_on_rejection() {
    use hyperlimit::{SupportDopExpansionReport, SupportDopValidationError};
    let mut report = SupportDopExpansionReport::integer_grid_rounding(1, terminal_zero());
    for expected in [
        Ok(()),
        Err(SupportDopValidationError::ExpansionKindMismatch),
    ] {
        assert_eq!(
            report.replay(PredicatePolicy::STRICT),
            PredicateOutcome::unknown(
                hyperlimit::RefinementNeed::RealRefinement,
                hyperlimit::Escalation::Undecided
            )
        );
        assert!(matches!(report.replay(PredicatePolicy::APPROXIMATE_512),
            PredicateOutcome::Decided { value, certainty: Certainty::Approximate, .. } if value == expected));
        report.expanded_slabs = 0;
    }
}

/// Equal projections of a rational and symbolic zero exercise source extremality
/// independently of the expansion margin. A qualified refresh can be retried
/// after strict replay refuses that same comparison.
#[test]
fn witnessed_extrema_keep_selection_and_replay_receipts() {
    use hyperlimit::{SupportDopAxis3, WitnessedSupportDop3};
    let strict = PredicatePolicy::STRICT;
    let approx = PredicatePolicy::APPROXIMATE_512;
    let axes = [SupportDopAxis3::new([0, 0, 1])];
    let points = [point(0, 0, 0.into()), point(1, 0, terminal_zero())];
    assert!(matches!(
        WitnessedSupportDop3::build(&points, &axes, None, strict),
        PredicateOutcome::Unknown { .. }
    ));
    let PredicateOutcome::Decided {
        value: Ok(mut dop),
        certainty: Certainty::Approximate,
        ..
    } = WitnessedSupportDop3::build(&points, &axes, None, approx)
    else {
        panic!("expected qualified extrema")
    };
    assert_eq!((dop.slabs[0].min.vertex, dop.slabs[0].max.vertex), (0, 0));
    assert!(matches!(
        dop.replay(&points, strict),
        PredicateOutcome::Unknown { .. }
    ));
    assert!(matches!(
        dop.replay(&points, approx),
        PredicateOutcome::Decided {
            value: Ok(()),
            certainty: Certainty::Approximate,
            ..
        }
    ));
    let before = dop.clone();
    assert!(matches!(
        dop.refresh(&points, &[0], strict),
        PredicateOutcome::Unknown { .. }
    ));
    assert_eq!(dop, before);
    assert!(
        matches!(dop.refresh(&points, &[0], approx), PredicateOutcome::Decided { value: Ok(r), certainty: Certainty::Approximate, .. } if r.axes_rebuilt == 1)
    );
}

/// An uncertain comparison between provisional candidates can become irrelevant
/// to the finished interval. Keep the qualification of a terminal decision even
/// when the final extrema can be checked strictly.
#[test]
fn witnessed_candidate_decisions_survive_a_certified_final_replay() {
    use hyperlimit::{SupportDopAxis3, WitnessedSupportDop3};
    let strict = PredicatePolicy::STRICT;
    let approx = PredicatePolicy::APPROXIMATE_512;
    let axes = [SupportDopAxis3::new([0, 0, 1])];
    let points = [
        point(0, 0, 0.into()),
        point(1, 0, terminal_zero()),
        point(2, 0, (-5).into()),
        point(3, 0, 5.into()),
    ];
    let PredicateOutcome::Decided {
        value: Ok(dop),
        certainty: Certainty::Approximate,
        ..
    } = WitnessedSupportDop3::build(&points, &axes, None, approx)
    else {
        panic!("lost the candidate comparison")
    };
    assert_eq!((dop.slabs[0].min.vertex, dop.slabs[0].max.vertex), (2, 3));
    assert!(matches!(
        dop.replay(&points, strict),
        PredicateOutcome::Decided {
            value: Ok(()),
            certainty: Certainty::Exact | Certainty::Filtered,
            ..
        }
    ));
    // During a strict scan the interior comparison can decline. The proof
    // against the two later extrema is sufficient to complete construction.
    assert!(
        matches!(WitnessedSupportDop3::build(&points, &axes, None, strict),
        PredicateOutcome::Decided { value: Ok(strict_dop), certainty: Certainty::Exact | Certainty::Filtered, .. } if strict_dop == dop)
    );

    let initial = [
        point(0, 0, 0.into()),
        point(1, 0, 5.into()),
        point(2, 0, 1.into()),
        point(3, 0, 2.into()),
    ];
    let PredicateOutcome::Decided {
        value: Ok(mut refreshing),
        certainty: Certainty::Exact | Certainty::Filtered,
        ..
    } = WitnessedSupportDop3::build(&initial, &axes, None, strict)
    else {
        panic!("expected certified integer bounds")
    };
    let mut changed = initial;
    changed[2] = point(2, 0, terminal_zero());
    changed[3] = point(3, 0, (-5).into());
    assert!(matches!(refreshing.refresh(&changed, &[2, 3], approx),
        PredicateOutcome::Decided { value: Ok(r), certainty: Certainty::Approximate, .. } if r.axes_extended == 1));
    assert_eq!(
        (
            refreshing.slabs[0].min.vertex,
            refreshing.slabs[0].max.vertex
        ),
        (3, 1)
    );
    assert!(matches!(
        refreshing.replay(&changed, strict),
        PredicateOutcome::Decided {
            value: Ok(()),
            certainty: Certainty::Exact | Certainty::Filtered,
            ..
        }
    ));
}

/// The bottom-edge identity needs a terminal decision. Matching its
/// boundary prefix and rejecting an interior report must carry the same
/// qualification. A strict retry must recover the original refusal.
#[test]
fn parity_replay_qualifies_both_matches_and_mismatches() {
    use hyperlimit::{
        Escalation, Point2, RefinementNeed, RingEvenOddValidationError, RingPointLocation,
        RingView, classify_point_ring_even_odd_report,
    };
    let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
    let ring = [p(0, 0), p(4, 0), p(4, 4), p(0, 4)];
    let storage = [p(4, 4), p(0, 4), p(0, 0), p(4, 0)];
    let query = Point2::new(2.into(), terminal_zero());
    let strict = PredicatePolicy::STRICT;
    let approx = PredicatePolicy::APPROXIMATE_512;
    let PredicateOutcome::Decided {
        value: boundary,
        certainty: Certainty::Approximate,
        stage: Escalation::Refined,
    } = classify_point_ring_even_odd_report(&ring, &query, approx)
    else {
        panic!("the symbolic boundary must require a terminal decision");
    };
    assert_eq!(boundary.location, RingPointLocation::Boundary);
    assert_eq!(boundary.boundary_edge, Some(0));
    let inside = classify_point_ring_even_odd_report(&ring, &p(2, 2), strict)
        .value()
        .unwrap();
    let mismatch = Err(RingEvenOddValidationError::SourceReplayMismatch);
    let unresolved =
        PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided);
    for view in [
        RingView::direct(&ring),
        RingView::indexed(&storage, &[2, 3, 0, 1]).unwrap(),
    ] {
        for (report, result) in [(&boundary, Ok(())), (&inside, mismatch)] {
            assert_eq!(report.replay(view, &query, strict), unresolved);
            assert_eq!(
                report.replay(view, &query, approx),
                PredicateOutcome::decided(result, Certainty::Approximate, Escalation::Refined)
            );
            assert_eq!(report.replay(view, &query, strict), unresolved);
            // A different query can yield identical fields with a new exact
            // receipt. This does not change the original symbolic decision.
            assert_eq!(
                report.replay(view, &p(2, 0), strict),
                PredicateOutcome::decided(result, Certainty::Exact, Escalation::Exact)
            );
        }
        // The first edge already differs from the boundary prefix.
        // Reaching the left edge requires an unresolved orientation.
        let late = Point2::new(terminal_zero(), 2.into());
        assert_eq!(boundary.replay(view, &late, strict), unresolved);
        assert_eq!(
            boundary.replay(view, &late, approx),
            PredicateOutcome::decided(mismatch, Certainty::Approximate, Escalation::Refined)
        );
    }
}

/// Direct replay must preserve a refusal on the lower horizontal edge.
#[test]
fn direct_parity_replay_keeps_the_terminal_receipt() {
    use hyperlimit::{Point2, RingView, classify_point_ring_even_odd_report};
    let ring = [(0, 0), (4, 0), (4, 4), (0, 4)].map(|(x, y)| Point2::new(x.into(), y.into()));
    let query = Point2::new(2.into(), terminal_zero());
    let approx = PredicatePolicy::APPROXIMATE_512;
    let report = classify_point_ring_even_odd_report(&ring, &query, approx)
        .value()
        .unwrap();
    let view = RingView::direct(&ring);
    assert!(matches!(
        report.replay(view, &query, PredicatePolicy::STRICT),
        PredicateOutcome::Unknown { .. }
    ));
    assert!(matches!(
        report.replay(view, &query, approx),
        PredicateOutcome::Decided {
            value: Ok(()),
            certainty: Certainty::Approximate,
            ..
        }
    ));
}

/// Preserve an undecided sign through scalar division, both projected axes
/// and spatial evaluation. Terminal refusal carries its own qualification,
/// including when the second coordinate supplies a usable ratio.
#[test]
fn projected_division_distinguishes_terminal_zero_from_a_proof() {
    use hyperlimit::{
        CoplanarProjection::Xy, Escalation, RefinementNeed, point_at_projected_line_crossing3,
        projected_line_parameter3, projected_segment_parameter3, reciprocal_real,
        segment_parameter_from_axis,
    };
    use hyperreal::Problem;

    let z = terminal_zero();
    let a = point(0, 0, 0.into());
    let b = point(1, 0, 0.into());
    let x = Point3::new(z.clone(), 0.into(), 0.into());
    let y = Point3::new(0.into(), z.clone(), 0.into());
    let usable = Point3::new(z.clone(), 2.into(), 0.into());
    let strict = PredicatePolicy::STRICT;
    let approximate = PredicatePolicy::APPROXIMATE_512;
    for policy in [strict, approximate, strict] {
        let expected = if policy == strict {
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
        } else {
            PredicateOutcome::decided(
                Err(Problem::DivideByZero),
                Certainty::Approximate,
                Escalation::Refined,
            )
        };
        for outcome in [
            reciprocal_real(&z, policy),
            segment_parameter_from_axis(&a.x, &a.x, &z, policy),
            projected_segment_parameter3(&a, &a, &x, Xy, policy),
            projected_segment_parameter3(&a, &a, &y, Xy, policy),
            projected_line_parameter3(&a, &y, &a, &b, Xy, policy),
        ] {
            assert_eq!(outcome, expected);
        }
        let spatial = point_at_projected_line_crossing3(&a, &y, &a, &b, Xy, policy);
        if policy == strict {
            assert_eq!(
                spatial,
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
        } else {
            assert_eq!(
                spatial,
                PredicateOutcome::decided(
                    Err(Problem::DivideByZero),
                    Certainty::Approximate,
                    Escalation::Refined
                )
            );
        }
        let (certainty, stage) = if policy == strict {
            (Certainty::Exact, Escalation::Structural)
        } else {
            (Certainty::Approximate, Escalation::Refined)
        };
        assert_eq!(
            projected_segment_parameter3(&usable, &a, &usable, Xy, policy),
            PredicateOutcome::decided(Ok(Real::one()), certainty, stage)
        );
    }
}

/// The shoelace sum is exactly -2^-640 by angle addition. Its 512-bit
/// terminal comparison gives equality. Check the magnitude against a
/// strictly positive enclosure before refining the original signed value.
#[test]
fn absolute_projected_area_cannot_retain_a_negative_terminal_zero() {
    use hyperlimit::{
        CoplanarProjection::{Xy, Xz},
        Escalation, Point3, compare_reals, projected_polygon_area2_value,
    };
    use hyperreal::Rational;
    let step = Real::from(2).powi_i64(-640).unwrap();
    for plane in [Xy, Xz] {
        let height = terminal_zero() - &step;
        let last = if plane == Xy {
            Point3::new(1.into(), height, 0.into())
        } else {
            point(1, 0, height)
        };
        let ring = [point(0, 0, 0.into()), point(1, 0, 0.into()), last];
        let signed = projected_polygon_area2_value(&ring, plane);
        let magnitude = signed.abs();
        assert_eq!(
            compare_reals(&signed, &Real::zero(), PredicatePolicy::APPROXIMATE_512),
            PredicateOutcome::decided(
                core::cmp::Ordering::Equal,
                Certainty::Approximate,
                Escalation::Refined
            )
        );
        let [lo, hi] = magnitude.certified_rational_interval(-720).unwrap();
        let expected = step.exact_rational().unwrap();
        assert!(Rational::zero() < lo && lo <= expected && expected <= hi);
        assert!(signed.certified_rational_interval(-720).unwrap()[1] < Rational::zero());
    }
}

/// An unresolved angle can occur in either half determination, a dot
/// product, or the final cross. An earlier terminal decision must survive
/// later exact comparisons, and a strict retry must still request refinement.
#[test]
fn turns_preserve_the_first_unknown_and_every_consumed_terminal() {
    use core::cmp::Ordering::{Equal, Greater, Less};
    use hyperlimit::{Escalation, Point2, RefinementNeed, compare_ccw_turns2};
    let east = Point2::new(1.into(), 0.into());
    let north = Point2::new(0.into(), 1.into());
    let below = Point2::new(
        1.into(),
        terminal_zero() - Real::from(2).powi_i64(-640).unwrap(),
    );
    let diagonal = Point2::new(1.into(), 1.into());
    let near = Point2::new(1.into(), Real::one() + terminal_zero());
    let flat = Point2::new(terminal_zero(), 0.into());
    for (left, right, terminal) in [
        (&below, &north, Some(Less)),
        (&north, &below, Some(Greater)),
        (&diagonal, &near, Some(Equal)),
        (&flat, &north, None),
        (&north, &flat, None),
    ] {
        let strict = PredicatePolicy::STRICT;
        let unknown =
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided);
        assert_eq!(compare_ccw_turns2(&east, left, right, strict), unknown);
        assert_eq!(
            compare_ccw_turns2(&east, left, right, PredicatePolicy::APPROXIMATE_512),
            PredicateOutcome::decided(terminal, Certainty::Approximate, Escalation::Refined)
        );
        assert_eq!(compare_ccw_turns2(&east, left, right, strict), unknown);
    }
}

/// A nonzero later determinant suffices even if XY is undecided. With
/// no such witness, distinguish an approximate zero from a certified line.
#[test]
fn coplanar_projection_distinguishes_collinearity_from_refusal() {
    use hyperlimit::{
        CoplanarProjection, CoplanarTriangleRelation, Escalation, PredicateRefinement,
        RefinementNeed, choose_coplanar_projection, classify_coplanar_triangle_points,
    };
    let a = point(0, 0, 0.into());
    let b = point(1, 0, 0.into());
    let c = Point3::new(2.into(), terminal_zero(), 0.into());
    let elevated = Point3::new(2.into(), c.y.clone(), 1.into());
    let original = Point3::new(2.into(), original_unit_circle_zero(), 0.into());
    let strict = PredicatePolicy::STRICT;
    for policy in [strict, PredicatePolicy::APPROXIMATE_512, strict] {
        assert_eq!(
            choose_coplanar_projection([&a, &b, &elevated], policy),
            PredicateOutcome::decided(
                Some(CoplanarProjection::Xz),
                Certainty::Exact,
                Escalation::Exact
            )
        );
        assert!(matches!(
            choose_coplanar_projection([&a, &b, &original], policy),
            PredicateOutcome::Decided {
                value: None,
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            }
        ));
        let projection = choose_coplanar_projection([&a, &b, &c], policy);
        let report = classify_coplanar_triangle_points([&a, &b, &c], [&a, &b, &original], policy);
        assert_eq!(report.projection, None);
        assert_eq!(report.validate(), Ok(()));
        if policy == strict {
            assert_eq!(
                projection,
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
            assert_eq!(
                report.relation,
                CoplanarTriangleRelation::Unknown(PredicateRefinement {
                    needed: RefinementNeed::RealRefinement,
                    stage: Escalation::Undecided
                })
            );
        } else {
            assert_eq!(
                projection,
                PredicateOutcome::decided(None, Certainty::Approximate, Escalation::Refined)
            );
            assert_eq!(report.relation, CoplanarTriangleRelation::CollinearLeft);
            assert_eq!(
                (report.certainty, report.stage),
                (Certainty::Approximate, Escalation::Refined)
            );
        }
    }
}

/// The shifted vertex lies on the first edge by angle addition. Preserve
/// the actual request through the spatial wrapper and reject an upgrade
/// forged on the approximate report, even with identical contact labels.
#[test]
fn coplanar_edge_refusal_survives_spatial_classification_and_replay() {
    use hyperlimit::{
        CoplanarTriangleRelation, CoplanarTriangleValidationError, Escalation, PredicateRefinement,
        RefinementNeed, SegmentIntersection, TriangleTriangleIntersection,
        classify_coplanar_triangles, classify_triangle_triangle3_points,
    };
    let points = [
        point(0, 0, 0.into()),
        point(4, 0, 0.into()),
        point(0, 4, 0.into()),
        Point3::new(1.into(), terminal_zero(), 0.into()),
        point(5, 1, 0.into()),
        point(1, 5, 0.into()),
    ];
    let l = [0, 1, 2];
    let r = [3, 4, 5];
    let strict = PredicatePolicy::STRICT;
    for policy in [strict, PredicatePolicy::APPROXIMATE_512, strict] {
        let report = classify_coplanar_triangles(&points, l, r, policy).unwrap();
        assert_eq!(
            report.validate_against_sources(&points, l, r, policy),
            Ok(())
        );
        let spatial = classify_triangle_triangle3_points(
            l.map(|i| &points[i]),
            r.map(|i| &points[i]),
            policy,
        );
        if policy == strict {
            assert_eq!(
                report.relation,
                CoplanarTriangleRelation::Unknown(PredicateRefinement {
                    needed: RefinementNeed::RealRefinement,
                    stage: Escalation::Undecided
                })
            );
            assert_eq!(report.edge_intersections, [None; 9]);
            let rotated = classify_coplanar_triangles(&points, l, [4, 5, 3], policy).unwrap();
            assert_eq!(rotated.relation, report.relation);
            assert_eq!(
                rotated.edge_intersections[0],
                Some(SegmentIntersection::Disjoint)
            );
            assert_eq!(rotated.edge_intersections[1..], [None; 8]);
            assert_eq!(
                rotated.validate_against_sources(&points, l, [4, 5, 3], policy),
                Ok(())
            );
            assert_eq!(
                spatial,
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
        } else {
            assert_eq!(report.relation, CoplanarTriangleRelation::Overlapping);
            assert_eq!(
                report.edge_intersections[0],
                Some(SegmentIntersection::EndpointTouch)
            );
            assert_eq!(
                (report.certainty, report.stage),
                (Certainty::Approximate, Escalation::Refined)
            );
            let PredicateOutcome::Decided {
                value: mut pair,
                certainty: Certainty::Approximate,
                stage: Escalation::Refined,
            } = spatial
            else {
                panic!("expected qualified coplanar overlap")
            };
            assert_eq!(
                pair.relation,
                TriangleTriangleIntersection::CoplanarOverlapping
            );
            assert_eq!(pair.coplanar.as_ref(), Some(&report));
            let left = l.map(|i| &points[i]);
            let right = r.map(|i| &points[i]);
            assert_eq!(
                pair.validate_against_triangles(left, right, policy),
                PredicateOutcome::decided(Ok(()), Certainty::Approximate, Escalation::Refined)
            );
            assert_eq!(
                pair.validate_against_triangles(left, right, strict),
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
            pair.certainty = Certainty::Exact;
            assert_eq!(
                pair.validate_against_triangles(left, right, strict),
                PredicateOutcome::decided(
                    Err(hyperlimit::TriangleTriangleValidationError::InconsistentReceipt),
                    Certainty::Approximate,
                    Escalation::Refined
                )
            );
            let mismatch = Err(CoplanarTriangleValidationError::SourceReplayMismatch);
            assert_eq!(
                report.validate_against_sources(&points, l, r, strict),
                mismatch
            );
            let mut forged = report.clone();
            forged.certainty = Certainty::Exact;
            assert_eq!(
                forged.validate_against_sources(&points, l, r, policy),
                mismatch
            );
            forged = report;
            forged.stage = Escalation::Exact;
            assert_eq!(
                forged.validate_against_sources(&points, l, r, policy),
                mismatch
            );
        }
    }
}

/// A terminal zero selects the formula while the selected comparison alone
/// could certify. A strict retry must still request refinement. Dispatch
/// totals count only the scalar call, excluding fixture construction.
fn check_distance_guard<T: Copy + core::fmt::Debug + Eq>(
    policy: PredicatePolicy,
    expected: T,
    counts: [u64; 2],
    query: impl FnOnce() -> PredicateOutcome<T>,
) {
    use hyperlimit::{Escalation, RefinementNeed};
    #[cfg(feature = "dispatch-trace")]
    let actual = {
        use hyperreal::dispatch_trace as trace;
        trace::reset();
        let outcome = trace::with_recording(query);
        let index = usize::from(policy == PredicatePolicy::APPROXIMATE_512);
        assert_eq!(trace::take_trace().layer_count("hyperlimit"), counts[index]);
        outcome
    };
    #[cfg(not(feature = "dispatch-trace"))]
    let actual = {
        let _ = counts;
        query()
    };
    let receipt = if policy == PredicatePolicy::STRICT {
        PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
    } else {
        PredicateOutcome::decided(expected, Certainty::Approximate, Escalation::Refined)
    };
    assert_eq!(actual, receipt);
}

/// At a symbolic zero direction the segment reduces to its first point.
/// A query two units above that point projects to the lower or upper
/// endpoint according to traversal. Both endpoints are outside its unit
/// disk, so circle classification must consume the projection receipt.
#[test]
fn planar_distance_guards_survive_circle_and_batch_classification() {
    use core::cmp::Ordering::{Greater, Less};
    use hyperlimit::{
        CircleLineRelation, CircleSegmentRelation, Point2, classify_circle_line2,
        classify_circle_segment2, classify_circle_segment2_batch,
        compare_point_segment2_distance_squared,
    };
    let a = Point2::new(0.into(), 0.into());
    let b = Point2::new(terminal_zero(), 0.into());
    let u = Point2::new(1.into(), 0.into());
    let c = Point2::new(terminal_zero(), 2.into());
    let r = Real::one();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        check_distance_guard(policy, Less, [5, 11], || {
            compare_point_segment2_distance_squared(&a, &a, &b, &r, policy)
        });
        check_distance_guard(policy, CircleLineRelation::DegenerateLine, [5, 5], || {
            classify_circle_line2(&a, &r, &a, &b, policy).unwrap()
        });
        check_distance_guard(
            policy,
            CircleSegmentRelation::ContainedInside,
            [5, 11],
            || classify_circle_segment2(&a, &r, &a, &b, policy).unwrap(),
        );
        for (start, end, dist, circle) in [(&a, &u, [8, 14], [23, 29]), (&u, &a, [9, 15], [24, 30])]
        {
            check_distance_guard(policy, Greater, dist, || {
                compare_point_segment2_distance_squared(&c, start, end, &r, policy)
            });
            check_distance_guard(policy, CircleSegmentRelation::Disjoint, circle, || {
                classify_circle_segment2(&c, &r, start, end, policy).unwrap()
            });
        }
        let cases = [
            (a.clone(), r.clone(), a.clone(), b.clone()),
            (c.clone(), r.clone(), u.clone(), a.clone()),
        ];
        let expected = cases
            .each_ref()
            .map(|(center, r, start, end)| classify_circle_segment2(center, r, start, end, policy));
        assert_eq!(classify_circle_segment2_batch(&cases, policy), expected);
        #[cfg(feature = "parallel")]
        assert_eq!(
            hyperlimit::classify_circle_segment2_batch_parallel(&cases, policy),
            expected
        );
    }
}

/// Exercise direction, projection, plane-normal and both radius guards.
/// A collapsed triangle repeats the projection test through edge minima.
/// The plane expectation follows the zero-normal scalar convention.
#[test]
fn spatial_distance_guards_survive_edge_minima_and_radius_validation() {
    use core::cmp::Ordering::{Greater, Less};
    use hyperlimit::{
        BallIntersection, classify_ball3_intersection, compare_point_line3_distance_squared,
        compare_point_plane_distance_squared, compare_point_segment3_distance_squared,
        compare_point_triangle3_distance_squared,
    };
    let a = point(0, 0, 0.into());
    let b = Point3::new(terminal_zero(), 0.into(), 0.into());
    let u = point(1, 0, 0.into());
    let c = Point3::new(terminal_zero(), 2.into(), 0.into());
    let plane = Plane3::new(b.clone(), 0.into());
    let r = Real::one();
    let z = terminal_zero();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        check_distance_guard(policy, Less, [6, 15], || {
            compare_point_line3_distance_squared(&a, &a, &b, &r, policy)
        });
        check_distance_guard(policy, Less, [6, 15], || {
            compare_point_segment3_distance_squared(&a, &a, &b, &r, policy)
        });
        check_distance_guard(policy, Greater, [10, 19], || {
            compare_point_segment3_distance_squared(&c, &a, &u, &r, policy)
        });
        check_distance_guard(policy, Greater, [11, 20], || {
            compare_point_segment3_distance_squared(&c, &u, &a, &r, policy)
        });
        check_distance_guard(
            policy,
            hyperlimit::PlaneDistanceComparison::ZeroNormalResidual(Less),
            [4, 5],
            || compare_point_plane_distance_squared(&a, &plane, &r, policy),
        );
        check_distance_guard(policy, Greater, [50, 68], || {
            compare_point_triangle3_distance_squared(&c, &a, &u, &u, &r, policy)
        });
        check_distance_guard(policy, BallIntersection::StrictOverlap, [3, 15], || {
            classify_ball3_intersection(&a, &z, &a, &r, policy).unwrap()
        });
        check_distance_guard(policy, BallIntersection::StrictOverlap, [4, 15], || {
            classify_ball3_intersection(&a, &r, &a, &z, policy).unwrap()
        });
    }
}

/// The segment from zero to h = 2^-640 on the x axis enters the unit
/// disk centered at (1,0). Its squared distance is (1-h)^2 < 1. Adding
/// an unresolved angle-addition zero preserves the geometry but lets
/// the 512-bit terminal mistake h² for zero. Neither the resulting
/// equality nor the collapsed point may carry a certified receipt.
#[test]
fn nonzero_segment_below_terminal_resolution_cannot_certify_collapse() {
    use core::cmp::Ordering;
    use hyperlimit::{
        CircleSegmentRelation, Escalation, Point2, RefinementNeed, classify_circle_segment2,
        compare_point_segment2_distance_squared,
    };
    let a = Point2::new(0.into(), 0.into());
    let center = Point2::new(1.into(), 0.into());
    let h = Real::from(2).powi_i64(-640).unwrap();
    let exact = Point2::new(h.clone(), 0.into());
    let symbolic = Point2::new(terminal_zero() + h, 0.into());
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let distance =
            |b| compare_point_segment2_distance_squared(&center, &a, b, &Real::one(), policy);
        let relation = |b| classify_circle_segment2(&center, &Real::one(), &a, b, policy).unwrap();
        assert_eq!(
            distance(&exact),
            PredicateOutcome::decided(Ordering::Less, Certainty::Exact, Escalation::Exact)
        );
        assert_eq!(
            relation(&exact),
            PredicateOutcome::decided(
                CircleSegmentRelation::BoundaryToInside,
                Certainty::Exact,
                Escalation::Exact
            )
        );
        if policy == PredicatePolicy::STRICT {
            assert_eq!(
                distance(&symbolic),
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
            assert_eq!(
                relation(&symbolic),
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
        } else {
            assert_eq!(
                distance(&symbolic),
                PredicateOutcome::decided(
                    Ordering::Equal,
                    Certainty::Approximate,
                    Escalation::Refined
                )
            );
            assert_eq!(
                relation(&symbolic),
                PredicateOutcome::decided(
                    CircleSegmentRelation::BoundaryPoint,
                    Certainty::Approximate,
                    Escalation::Refined
                )
            );
        }
    }
}

/// A negative squared radius defines no real circle. Reject it before
/// collapse, endpoint or direction tests, even with an unresolved direction.
/// Cover both rational dispatch paths and a symbolic negative sign.
#[test]
fn circle_domain_precedes_contact() {
    use hyperlimit::{
        Point2, classify_circle_line2, classify_circle_segment2, error::PredicateError,
    };
    let center = Point2::new(0.into(), 0.into());
    let a = Point2::new(2.into(), 0.into());
    let b = Point2::new(3.into(), 0.into());
    let uncertain = Point2::new(terminal_zero() + Real::from(2), 0.into());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for radius_squared in [
            -Real::one(),
            (-Real::one() / Real::from(3)).unwrap(),
            -Real::pi(),
        ] {
            for end in [&a, &b, &uncertain] {
                assert_eq!(
                    classify_circle_line2(&center, &radius_squared, &a, end, policy),
                    Err(PredicateError::NegativeRadiusSquared)
                );
                assert_eq!(
                    classify_circle_segment2(&center, &radius_squared, &a, end, policy),
                    Err(PredicateError::NegativeRadiusSquared)
                );
            }
        }
    }
}

/// The angle-addition residual and its two tiny perturbations straddle
/// the domain boundary. A terminal zero cannot certify validity, even if
/// direction or endpoint distance alone would settle the relation.
#[test]
fn circle_sign_receipt_survives_collapse_and_separation() {
    use hyperlimit::{
        CircleLineRelation, CircleSegmentRelation, Point2, classify_circle_line2,
        classify_circle_segment2,
    };
    let center = Point2::new(0.into(), 0.into());
    let a = Point2::new(2.into(), 0.into());
    let b = Point2::new(3.into(), 0.into());
    let step = Real::from(2).powi_i64(-640).unwrap();
    for radius_squared in [
        terminal_zero(),
        terminal_zero() - &step,
        terminal_zero() + &step,
    ] {
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            check_distance_guard(policy, CircleLineRelation::DegenerateLine, [3, 6], || {
                classify_circle_line2(&center, &radius_squared, &a, &a, policy).unwrap()
            });
            for (end, calls) in [(&a, 12), (&b, 30)] {
                check_distance_guard(policy, CircleSegmentRelation::Disjoint, [3, calls], || {
                    classify_circle_segment2(&center, &radius_squared, &a, end, policy).unwrap()
                });
            }
        }
    }
}

/// A segment through the singleton circle touches at the origin. For the
/// collapsed middle case, the squared radius alone determines whether
/// the line definition or the outside point can be classified. Neither
/// invalid nor unresolved inputs may suppress the last batch entry.
#[test]
fn circle_batches_retain_domain_errors_and_receipts_in_order() {
    use hyperlimit::{
        CircleLineRelation, CircleSegmentRelation, Escalation, Point2, RefinementNeed,
        classify_circle_line2_batch, classify_circle_segment2_batch, error::PredicateError,
    };
    let p = |x: i32| Point2::new(x.into(), 0.into());
    let cases = [
        (p(0), -Real::one(), p(1), p(1)),
        (p(0), terminal_zero(), p(1), p(1)),
        (p(0), Real::zero(), p(-1), p(1)),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let lines = [
            Err(PredicateError::NegativeRadiusSquared),
            Ok(if policy == PredicatePolicy::STRICT {
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            } else {
                PredicateOutcome::decided(
                    CircleLineRelation::DegenerateLine,
                    Certainty::Approximate,
                    Escalation::Refined,
                )
            }),
            Ok(PredicateOutcome::decided(
                CircleLineRelation::Tangent,
                Certainty::Exact,
                Escalation::Exact,
            )),
        ];
        let segments = [
            Err(PredicateError::NegativeRadiusSquared),
            Ok(if policy == PredicatePolicy::STRICT {
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            } else {
                PredicateOutcome::decided(
                    CircleSegmentRelation::Disjoint,
                    Certainty::Approximate,
                    Escalation::Refined,
                )
            }),
            Ok(PredicateOutcome::decided(
                CircleSegmentRelation::InteriorTouch,
                Certainty::Exact,
                Escalation::Exact,
            )),
        ];
        assert_eq!(classify_circle_line2_batch(&cases, policy), lines);
        assert_eq!(classify_circle_segment2_batch(&cases, policy), segments);
        #[cfg(feature = "parallel")]
        {
            assert_eq!(
                hyperlimit::classify_circle_line2_batch_parallel(&cases, policy),
                lines
            );
            assert_eq!(
                hyperlimit::classify_circle_segment2_batch_parallel(&cases, policy),
                segments
            );
        }
    }
}

/// Mutate each plane decision independently. Missing evidence cannot certify
/// a crossing and an approaching ray cannot omit its unique plane candidate.
#[test]
fn ray_report_rejects_contradictory_plane_events() {
    use hyperlimit::{
        Escalation, PlaneSide, RayTriangleIntersection as Hit, RayTriangleValidationError as Error,
        RefinementNeed, Sign,
    };
    let p = |x, y, z: i64| point(x, y, Real::from(z));
    let (a, b, c) = (p(0, 0, 0), p(4, 0, 0), p(0, 4, 0));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = |z, dz| {
            certified(classify_ray_triangle3_intersection_report(
                &p(1, 1, z),
                &p(0, 0, dz),
                &a,
                &b,
                &c,
                policy,
            ))
        };
        let hit = report(-1, 1);
        assert_eq!(hit.relation, Hit::Proper);
        certified(hit.validate(policy)).unwrap();
        let mut forged = hit.clone();
        forged.origin_side =
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Refined);
        forged.direction_sign =
            PredicateOutcome::unknown(RefinementNeed::ExactArithmetic, Escalation::Undecided);
        assert_eq!(
            forged.validate(policy),
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Refined)
        );
        forged.origin_side = hit.origin_side;
        assert_eq!(
            forged.validate(policy),
            PredicateOutcome::unknown(RefinementNeed::ExactArithmetic, Escalation::Undecided)
        );
        forged.direction_sign = hit.direction_sign;
        forged.triangle_location = Some(PredicateOutcome::unknown(
            RefinementNeed::RealRefinement,
            Escalation::Undecided,
        ));
        assert_eq!(
            forged.validate(policy),
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
        );

        let mut away = report(1, 1);
        away.direction_sign =
            PredicateOutcome::decided(Sign::Negative, Certainty::Exact, Escalation::Structural);
        assert_eq!(
            certified(away.validate(policy)),
            Err(Error::MissingCandidate)
        );
        let mut parallel = report(0, 0);
        parallel.relation = Hit::Disjoint;
        assert_eq!(
            certified(parallel.validate(policy)),
            Err(Error::RelationMismatch)
        );
        let mut origin = report(0, 1);
        origin.direction_sign = parallel.direction_sign;
        assert_eq!(
            certified(origin.validate(policy)),
            Err(Error::UnexpectedCandidate)
        );

        let mut reversed = hit.clone();
        let ratio = reversed.parameter_ratio.as_mut().unwrap();
        ratio.numerator = -ratio.numerator.clone();
        ratio.denominator = -ratio.denominator.clone();
        assert_eq!(
            certified(reversed.validate(policy)),
            Err(Error::InvalidParameterRatio)
        );
        let mut zero = hit.clone();
        zero.parameter_ratio.as_mut().unwrap().numerator = Real::zero();
        zero.parameter = Some(Real::zero());
        assert_eq!(
            certified(zero.validate(policy)),
            Err(Error::InvalidParameter)
        );
        // An unchanged coarse relation does not establish which feature was hit.
        let o = p(0, 0, -1);
        let d = p(0, 0, 1);
        let mut vertex = certified(classify_ray_triangle3_intersection_report(
            &o, &d, &a, &b, &c, policy,
        ));
        let replay = |value: &hyperlimit::RayTriangleIntersectionReport| {
            value.validate_against_sources(&o, &d, &a, &b, &c, policy)
        };
        assert_eq!(vertex.relation, Hit::BoundaryTouch);
        vertex.triangle_location = Some(PredicateOutcome::decided(
            hyperlimit::Triangle3Location::OnVertex,
            Certainty::Approximate,
            Escalation::Refined,
        ));
        assert_eq!(
            replay(&vertex),
            PredicateOutcome::decided(Ok(()), Certainty::Approximate, Escalation::Refined)
        );
        vertex.triangle_location = Some(PredicateOutcome::decided(
            hyperlimit::Triangle3Location::OnEdge,
            Certainty::Exact,
            Escalation::Structural,
        ));
        certified(vertex.validate(policy)).unwrap();
        assert_eq!(certified(replay(&vertex)), Err(Error::SourceReplayMismatch));

        let mut opposite = hit;
        opposite.origin_side =
            PredicateOutcome::decided(PlaneSide::Above, Certainty::Exact, Escalation::Structural);
        assert_eq!(
            certified(opposite.validate(policy)),
            Err(Error::UnexpectedCandidate)
        );
    }
}

/// A symbolic zero can affect the origin, the direction or only the
/// candidate location. Retain each qualification when checking locally
/// and stop on the actual unresolved predicate during strict source replay.
#[test]
fn ray_report_replays_each_terminal_child_without_promotion() {
    use hyperlimit::{Escalation, RayTriangleIntersection as Hit};
    let p = |x, y, z: i64| point(x, y, Real::from(z));
    let (a, b, c) = (p(0, 0, 0), p(4, 0, 0), p(0, 4, 0));
    let strict = PredicatePolicy::STRICT;
    let approx = PredicatePolicy::APPROXIMATE_512;
    for (index, (o, d, expected)) in [
        (point(0, 0, terminal_zero()), p(0, 0, 1), Hit::BoundaryTouch),
        (p(1, 1, -1), point(0, 0, terminal_zero()), Hit::Disjoint),
        (
            Point3::new(terminal_zero(), Real::one(), Real::from(-1)),
            p(0, 0, 1),
            Hit::BoundaryTouch,
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let query = |policy| classify_ray_triangle3_intersection_report(&o, &d, &a, &b, &c, policy);
        let PredicateOutcome::Unknown { needed, stage } = query(strict) else {
            panic!("expected unresolved case {index}")
        };
        let PredicateOutcome::Decided {
            value: report,
            certainty: Certainty::Approximate,
            stage: Escalation::Refined,
        } = query(approx)
        else {
            panic!("expected terminal case {index}")
        };
        assert_eq!(report.relation, expected);
        let qualified =
            PredicateOutcome::decided(Ok(()), Certainty::Approximate, Escalation::Refined);
        assert_eq!(report.validate(strict), qualified);
        assert_eq!(
            report.validate_against_sources(&o, &d, &a, &b, &c, approx),
            qualified
        );
        assert_eq!(
            report.validate_against_sources(&o, &d, &a, &b, &c, strict),
            PredicateOutcome::unknown(needed, stage)
        );
        match index {
            0 => assert!(matches!(
                report.origin_side,
                PredicateOutcome::Decided {
                    certainty: Certainty::Approximate,
                    ..
                }
            )),
            1 => assert!(matches!(
                report.direction_sign,
                PredicateOutcome::Decided {
                    certainty: Certainty::Approximate,
                    ..
                }
            )),
            _ => assert!(matches!(
                report.triangle_location,
                Some(PredicateOutcome::Decided {
                    certainty: Certainty::Approximate,
                    ..
                })
            )),
        }
    }
}

/// An edge extension misses even when one line determinant vanishes.
/// A triangle whose three edges each meet the other at one point can
/// intersect it along the full segment between the two distinct contacts.
#[test]
fn ray_triangle_edge_bounds_and_point_dimension_controls() {
    use hyperlimit::{
        RayTriangleIntersection as Ray, SegmentTriangleIntersection as Segment, Triangle3Location,
        TriangleTriangleIntersection, classify_segment_triangle3_intersection,
        classify_triangle_triangle3_points,
    };
    let p = |x, y, z: i64| point(x, y, Real::from(z));
    let t = [p(0, 0, 0), p(6, 0, 0), p(0, 6, 0)];
    let [a, b, c] = t.each_ref();
    let u = [p(1, 1, 0), p(2, 1, 1), p(2, 1, -1)];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (x, ray, segment, location) in [
            (
                3,
                Ray::BoundaryTouch,
                Segment::BoundaryTouch,
                Triangle3Location::OnEdge,
            ),
            (
                7,
                Ray::Disjoint,
                Segment::Disjoint,
                Triangle3Location::Outside,
            ),
        ] {
            for dz in [-1, 1] {
                let origin = p(x, 0, -dz);
                let direction = p(0, 0, dz);
                let hit = certified(classify_ray_triangle3_intersection_report(
                    &origin, &direction, a, b, c, policy,
                ));
                assert_eq!(hit.relation, ray);
                assert_eq!(hit.triangle_location.map(certified), Some(location));
                assert_eq!(hit.point, Some(p(x, 0, 0)));
                assert_eq!(hit.parameter, Some(Real::one()));
                certified(hit.validate_against_sources(&origin, &direction, a, b, c, policy))
                    .unwrap();
                assert_eq!(
                    certified(classify_segment_triangle3_intersection(
                        &origin,
                        &p(x, 0, dz),
                        a,
                        b,
                        c,
                        policy
                    )),
                    segment
                );
            }
        }
        for (i, j, expected) in [
            (0, 1, Segment::BoundaryTouch),
            (0, 2, Segment::BoundaryTouch),
            (1, 2, Segment::Proper),
        ] {
            assert_eq!(
                certified(classify_segment_triangle3_intersection(
                    &u[i], &u[j], a, b, c, policy
                )),
                expected
            );
        }
        for (left, right) in [(&t, &u), (&u, &t)] {
            let report = certified(classify_triangle_triangle3_points(
                left.each_ref(),
                right.each_ref(),
                policy,
            ));
            assert_eq!(
                report.relation,
                TriangleTriangleIntersection::NonCoplanarIntersection
            );
            certified(report.validate_against_triangles(left.each_ref(), right.each_ref(), policy))
                .unwrap();
        }
    }
}

/// A first exact zero proof can become a structural cache hit during
/// source replay. The original stage must still qualify the match.
#[test]
fn unit_circle_endpoint_replay_keeps_the_initial_decision() {
    use hyperlimit::{
        classify_segment_triangle3_intersection_report, intersect_segment_with_oriented_plane,
    };
    let a = point(0, 0, Real::zero());
    let b = point(1, 0, Real::zero());
    let c = point(0, 1, Real::zero());
    let q = point(0, 0, Real::one());
    let policy = PredicatePolicy::STRICT;
    let p = point(0, 0, original_unit_circle_zero());
    let event = intersect_segment_with_oriented_plane(&a, &b, &c, &p, &q, policy);
    let plane_check = event.validate_against_sources(&a, &b, &c, &p, &q, policy);
    let p = point(0, 0, original_unit_circle_zero());
    let report = certified(classify_segment_triangle3_intersection_report(
        &p, &q, &a, &b, &c, policy,
    ))
    .unwrap();
    let triangle_check = report.validate_against_sources(&p, &q, &a, &b, &c, policy);
    let expected =
        PredicateOutcome::decided(Ok(()), Certainty::Exact, hyperlimit::Escalation::Exact);
    assert_eq!(plane_check, expected);
    assert_eq!(
        triangle_check,
        PredicateOutcome::decided(Ok(()), Certainty::Exact, hyperlimit::Escalation::Exact)
    );
}

/// A terminal projection can decide degeneracy before any plane is built.
/// Preserve both the qualified replay and a subsequent strict refusal.
#[test]
fn triangle_pair_replay_preserves_terminal_degeneracy() {
    use hyperlimit::{
        Escalation, TriangleTriangleIntersection, classify_triangle_triangle3_points,
    };
    let a = [
        point(0, 0, 0.into()),
        point(4, 0, 0.into()),
        point(0, 4, 0.into()),
    ];
    let b = [
        point(0, 0, 0.into()),
        point(1, 0, 0.into()),
        Point3::new(0.into(), terminal_zero(), 0.into()),
    ];
    let (l, r) = (a.each_ref(), b.each_ref());
    let strict = PredicatePolicy::STRICT;
    let approx = PredicatePolicy::APPROXIMATE_512;
    let PredicateOutcome::Unknown { needed, stage } =
        classify_triangle_triangle3_points(l, r, strict)
    else {
        panic!("the unresolved height requires refinement")
    };
    let PredicateOutcome::Decided {
        value: report,
        certainty: Certainty::Approximate,
        stage: Escalation::Refined,
    } = classify_triangle_triangle3_points(l, r, approx)
    else {
        panic!("expected a terminal collinearity decision")
    };
    assert_eq!(
        (report.certainty, report.stage),
        (Certainty::Approximate, Escalation::Refined)
    );
    assert_eq!(report.relation, TriangleTriangleIntersection::Degenerate);
    assert_eq!(
        (report.left_vertex_sides, report.right_vertex_sides),
        (None, None)
    );
    assert_eq!(
        report.validate_against_triangles(l, r, approx),
        PredicateOutcome::decided(Ok(()), Certainty::Approximate, Escalation::Refined)
    );
    assert_eq!(
        report.validate_against_triangles(l, r, strict),
        PredicateOutcome::unknown(needed, stage)
    );
    assert_eq!(
        report.validate_against_triangles(l, l, strict),
        PredicateOutcome::decided(
            Err(hyperlimit::TriangleTriangleValidationError::SourceReplayMismatch),
            Certainty::Approximate,
            Escalation::Refined
        )
    );
}

/// For h = 2^-640 and r = 2^700, (r-h)^2 < r^2-1 < r^2.
/// The tiny width can tie at the terminal, yet selecting the wrong
/// endpoint reverses this comparison at the far query.
#[test]
fn box_distance_retains_extrema_across_terminal_ties() {
    use core::cmp::Ordering;
    use hyperlimit::{Escalation, RefinementNeed, compare_point_aabb3_distance_squared};
    for sign in [-1, 1] {
        for reverse in [false, true] {
            let h = Real::from(sign) * Real::from(2).powi_i64(-640).unwrap();
            let r = Real::from(sign) * Real::from(2).powi_i64(700).unwrap();
            let threshold = &r * &r - Real::one();
            let origin = point(0, 0, 0.into());
            let high = point(0, 0, terminal_zero() + h.clone());
            let query = point(0, 0, r);
            let (a, b) = if reverse {
                (&high, &origin)
            } else {
                (&origin, &high)
            };
            let evaluate = |a, b, policy| {
                compare_point_aabb3_distance_squared(&query, a, b, &threshold, policy)
            };
            assert_eq!(
                evaluate(a, b, PredicatePolicy::STRICT),
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
            assert_eq!(
                evaluate(a, b, PredicatePolicy::APPROXIMATE_512),
                PredicateOutcome::decided(
                    Ordering::Less,
                    Certainty::Approximate,
                    Escalation::Refined
                )
            );
            // The absolute difference can refine the endpoints. A warm
            // strict decision must agree with the exact dyadic model.
            let model = point(0, 0, h);
            assert_eq!(
                evaluate(&origin, &model, PredicatePolicy::STRICT),
                PredicateOutcome::decided(Ordering::Less, Certainty::Exact, Escalation::Exact)
            );
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let warm = evaluate(b, a, policy);
                assert_eq!(
                    warm,
                    PredicateOutcome::decided(
                        Ordering::Less,
                        Certainty::Exact,
                        Escalation::Refined
                    )
                );
            }
        }
    }
}

/// Both 1² and (1/3)² can equal a squared residual or a distance.
/// Scaling the plane preserves only the distance. Keep the dispatch
/// counts for dyadic thresholds and the fused rational path.
#[test]
fn plane_distance_distinguishes_a_zero_normal_residual() {
    use core::cmp::Ordering::{Equal, Greater};
    use hyperlimit::{
        Escalation,
        PlaneDistanceComparison::{Distance, ZeroNormalResidual},
    };
    let a = point(0, 0, 0.into());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for denominator in [1, 3] {
            let offset = (Real::one() / Real::from(denominator)).unwrap();
            let limit = &offset * &offset;
            for scale in [1, -2] {
                let scaled = Real::from(scale) * &offset;
                for (nx, expected, calls) in [
                    (scale, Distance(Equal), 4),
                    (
                        0,
                        ZeroNormalResidual(if scale == 1 { Equal } else { Greater }),
                        3,
                    ),
                ] {
                    let plane = Plane3::new(point(nx, 0, 0.into()), scaled.clone());
                    #[cfg(feature = "dispatch-trace")]
                    let _recording = {
                        hyperreal::dispatch_trace::reset();
                        hyperreal::dispatch_trace::recording_scope()
                    };
                    let result = hyperlimit::compare_point_plane_distance_squared(
                        &a, &plane, &limit, policy,
                    );
                    assert_eq!(
                        result,
                        PredicateOutcome::decided(expected, Certainty::Exact, Escalation::Exact)
                    );
                    #[cfg(feature = "dispatch-trace")]
                    assert_eq!(
                        hyperreal::dispatch_trace::take_trace().layer_count("hyperlimit"),
                        if denominator == 1 { calls } else { 0 }
                    );
                    #[cfg(not(feature = "dispatch-trace"))]
                    let _ = calls;
                }
            }
        }
    }
}

/// A terminal zero normal need not be mathematically zero. With
/// n = 2^-640 on x and x = 2^700 the unscaled expression is 2^60
/// even when the normal test ties and the offset is zero.
#[test]
fn plane_distance_terminal_residual_keeps_the_full_expression() {
    use hyperlimit::{Escalation, PlaneDistanceComparison, RefinementNeed};
    let h = Real::from(2).powi_i64(-640).unwrap();
    let r = Real::from(2).powi_i64(700).unwrap();
    let plane = Plane3::new(
        Point3::new(terminal_zero() + h, 0.into(), 0.into()),
        0.into(),
    );
    let point = Point3::new(r, 0.into(), 0.into());
    let result = |policy| {
        hyperlimit::compare_point_plane_distance_squared(&point, &plane, &Real::one(), policy)
    };
    assert_eq!(
        result(PredicatePolicy::STRICT),
        PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
    );
    assert_eq!(
        result(PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::decided(
            PlaneDistanceComparison::ZeroNormalResidual(core::cmp::Ordering::Greater),
            Certainty::Approximate,
            Escalation::Refined
        )
    );
}

/// Require the domain decision, nearest integer and comparison count.
/// Equality at the lower bound still consumes the upper comparison.
#[test]
fn clamp_distinguishes_reversed_bounds_from_refinement() {
    use hyperlimit::{Escalation, RealClamp};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for a in -2..=2 {
            for b in -2..=2 {
                for x in -3..=3 {
                    let expected = if a > b {
                        RealClamp::ReversedBounds
                    } else {
                        RealClamp::Clamped(Real::from(i32::clamp(x, a, b)))
                    };
                    let query = || hyperlimit::real_clamp(x.into(), &a.into(), &b.into(), policy);
                    #[cfg(feature = "dispatch-trace")]
                    let result = {
                        use hyperreal::dispatch_trace as trace;
                        trace::reset();
                        let result = trace::with_recording(query);
                        let counts = trace::take_trace();
                        let n = if a > b {
                            1
                        } else if x < a {
                            2
                        } else {
                            3
                        };
                        assert_eq!(
                            counts.path_count("hyperlimit", "compare_reals", "exact-rational"),
                            n
                        );
                        assert_eq!(counts.layer_count("hyperlimit"), n);
                        result
                    };
                    #[cfg(not(feature = "dispatch-trace"))]
                    let result = query();
                    assert_eq!(
                        result,
                        PredicateOutcome::decided(expected, Certainty::Exact, Escalation::Exact)
                    );
                }
            }
        }
    }
}

/// Enclose the projected value at a precision separating multiples
/// of 2^-640. The sine addition identity supplies the exact input zero.
fn check_clamp_projection(value: &Real, units: i32) {
    let shift = |power| Real::from(2).powi_i64(power).unwrap();
    let model = Real::from(units) * shift(-640);
    let expected = model.exact_rational_ref().unwrap();
    let [lo, hi] = value.certified_rational_interval(-704).unwrap();
    assert!(&lo <= expected && expected <= &hi);
    assert!(hi - lo < *shift(-680).exact_rational_ref().unwrap());
}

/// A terminal tie may hide either sign. Test both sides of each
/// endpoint and verify a certified singleton projects to that endpoint.
#[test]
fn clamp_preserves_tiny_displacements_only_inside_the_interval() {
    use hyperlimit::{Escalation, RealClamp, RefinementNeed};
    let h = Real::from(2).powi_i64(-640).unwrap();
    for (a, b) in [(0, 1), (-1, 0), (0, 0)] {
        for sign in [-1, 0, 1] {
            let x = terminal_zero() + Real::from(sign) * &h;
            let query = |policy| hyperlimit::real_clamp(x.clone(), &a.into(), &b.into(), policy);
            assert_eq!(
                query(PredicatePolicy::STRICT),
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
            let PredicateOutcome::Decided {
                value: RealClamp::Clamped(got),
                certainty: Certainty::Approximate,
                stage: Escalation::Refined,
            } = query(PredicatePolicy::APPROXIMATE_512)
            else {
                panic!("terminal projection required")
            };
            if a == b {
                assert_eq!(got.exact_rational_ref(), Real::zero().exact_rational_ref());
            }
            check_clamp_projection(&got, i32::clamp(sign, a, b));
        }
    }
}

/// An endpoint tie cannot establish which supplied interval is valid.
/// Use the conditional projection only for the analytically ordered
/// cases, including ties with both endpoints at once.
#[test]
fn clamp_marks_unverified_bound_order_and_allows_strict_retry() {
    use hyperlimit::{Escalation, RealClamp, RefinementNeed};
    for sign in [-1, 1] {
        for units in [-1, 1, 3] {
            let h = Real::from(2).powi_i64(-640).unwrap();
            let b = terminal_zero() + Real::from(2 * sign) * &h;
            let x = terminal_zero() + Real::from(units) * &h;
            let query = |policy| hyperlimit::real_clamp(x.clone(), &Real::zero(), &b, policy);
            assert_eq!(
                query(PredicatePolicy::STRICT),
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
            let result = query(PredicatePolicy::APPROXIMATE_512);
            let PredicateOutcome::Decided {
                value: RealClamp::UnverifiedBounds(candidate),
                certainty: Certainty::Approximate,
                stage: Escalation::Refined,
            } = result
            else {
                panic!("expected conditional projection, got {result:?}")
            };
            if sign > 0 {
                check_clamp_projection(&candidate, i32::clamp(units, 0, 2));
            }
            b.certified_rational_interval(-704).unwrap();
            x.certified_rational_interval(-704).unwrap();
            let result = query(PredicatePolicy::STRICT);
            match certified(result) {
                RealClamp::ReversedBounds if sign < 0 => (),
                RealClamp::Clamped(value) if sign > 0 => {
                    check_clamp_projection(&value, i32::clamp(units, 0, 2))
                }
                other => panic!("wrong refined domain {other:?}"),
            }
        }
    }
}

/// Min and max select a borrowed candidate on a terminal tie. The
/// smaller and larger inputs can compare equal at this precision.
#[test]
fn extrema_keep_the_left_reference_and_terminal_receipt_on_ties() {
    use hyperlimit::{Escalation, RefinementNeed, real_max, real_min};
    let zero = Real::zero();
    let other = Real::zero();
    for select in [real_min, real_max] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let exact = certified(select(&zero, &other, policy));
            assert!(core::ptr::eq(exact, &zero));
        }
        for sign in [-1, 1] {
            let left = terminal_zero() + Real::from(sign) * Real::from(2).powi_i64(-640).unwrap();
            assert_eq!(
                select(&left, &zero, PredicatePolicy::STRICT),
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            );
            let PredicateOutcome::Decided {
                value,
                certainty: Certainty::Approximate,
                stage: Escalation::Refined,
            } = select(&left, &zero, PredicatePolicy::APPROXIMATE_512)
            else {
                panic!("expected a qualified tie")
            };
            assert!(core::ptr::eq(value, &left));
        }
    }
}

/// Persist the expression before refining it. Scalar replay preserves
/// the projected value. The caller keeps the decision receipt separately.
#[cfg(feature = "serde")]
#[test]
fn clamped_scalar_replay_preserves_exact_terminal_corrections() {
    use hyperlimit::{Escalation, RealClamp};
    for sign in [-1, 1] {
        let x = terminal_zero() + Real::from(sign) * Real::from(2).powi_i64(-640).unwrap();
        let PredicateOutcome::Decided {
            value: RealClamp::Clamped(value),
            certainty: Certainty::Approximate,
            stage: Escalation::Refined,
        } = hyperlimit::real_clamp(
            x,
            &Real::zero(),
            &Real::one(),
            PredicatePolicy::APPROXIMATE_512,
        )
        else {
            panic!("expected a qualified projection")
        };
        let bytes = value.to_bytes();
        let json = value.to_json();
        for projected in [
            Real::from_bytes(&bytes).unwrap(),
            Real::from_json(&json).unwrap(),
        ] {
            check_clamp_projection(&projected, sign.max(0));
            assert_eq!(projected.to_bytes(), bytes);
            assert_eq!(projected.to_json(), json);
        }
    }
}
