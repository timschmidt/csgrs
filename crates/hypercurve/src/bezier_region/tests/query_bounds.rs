//! Resource, policy and cache transitions in region membership and primitive recognition.

use super::*;

/// A budget denial on the straight edge precedes the ordinary line-fit decline
/// on the parabolic return edge. A new attempt may report the missing primitive.
#[test]
fn retained_line_loop_preserves_the_first_resource_failure() {
    use hypersolve::work_budget::{consume, with_budget};
    let straight = BezierSplitFragment2::RetainedBezier {
        source_curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0))),
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        reversed: false,
        start_image: None,
        end_image: None,
    };
    let curved = quadratic_fragment(p(2, 0), p(1, 2), p(0, 0));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let boundary =
            CurveRegionBoundaryLoop2::new(vec![straight.clone(), curved.clone()], &policy).unwrap();
        let region = CurveRegion2::new(vec![boundary]).unwrap();
        let denied = with_budget(crate::WorkBudget::ZERO, || {
            consume(crate::WorkKind::AlgebraicPromotion, 1).unwrap_err();
            assert!(matches!(
                retained_line_fragment_segment(&straight, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert!(matches!(
                region.line_image_roles_and_contours_raw(&policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert!(matches!(
                region.native_contours_fast_path(),
                Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted
            ));
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            crate::WorkKind::AlgebraicPromotion
        );
        assert!(matches!(
            region.line_image_roles_and_contours_raw(&policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        ));
        assert!(region.native_contours_fast_path().unwrap().is_none());
        assert_eq!(
            region
                .classify_point(&Point2::new(Real::one(), q(1, 2)).into())
                .unwrap(),
            RegionPointLocation::Inside
        );
    }
}

/// Failure to construct the native loop boxes must survive single and batched
/// membership queries. Retry on the same region and check its actual square.
#[test]
fn native_bounds_denial_survives_point_classification() {
    use hypersolve::work_budget::{consume, with_budget};
    let inside = CurvePoint2::from(p(1, 1));
    let outside = CurvePoint2::from(p(4, 1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = single_quadratic_loop_region(false);
        let denied = with_budget(crate::WorkBudget::ZERO, || {
            consume(crate::WorkKind::AlgebraicPromotion, 1).unwrap_err();
            assert_eq!(
                region
                    .classify_point_with_policy(&inside, &policy)
                    .unwrap()
                    .value,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert!(
                matches!(region.classify_points(&[inside.clone(), outside.clone()]), Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted)
            );
        });
        assert!(denied.result.is_err());
        assert!(region.data.native_boundary_bounds.is_empty());
        assert_eq!(
            region
                .classify_points(&[inside.clone(), outside.clone()])
                .unwrap(),
            [RegionPointLocation::Inside, RegionPointLocation::Outside]
        );
    }
}

/// Query a regularized square through its already populated line/arc accelerator.
#[test]
fn warm_native_queries_propagate_a_denied_scope() {
    use hypersolve::work_budget::{consume, with_budget};
    let square = single_quadratic_loop_region(false);
    let contour = crate::test_support::decided_ok(retained_line_loop_to_contour(
        &square.boundary_loops()[0],
        &CurveContext::STRICT,
    ));
    let region = CurveRegion2::try_from_native_material_contours(vec![contour]).unwrap();
    assert!(region.has_regularized_filled_left_topology(&CurveContext::STRICT));
    let outside = CurvePoint2::from(p(4, 1));
    let probe = || region.classify_points(std::slice::from_ref(&outside));
    assert_eq!(probe().unwrap(), [RegionPointLocation::Outside]);
    let denied = with_budget(crate::WorkBudget::ZERO, || {
        consume(crate::WorkKind::AlgebraicPromotion, 1).unwrap_err();
        assert!(
            matches!(probe(), Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted)
        );
        assert!(
            matches!(region.classify_point(&outside), Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted)
        );
    });
    assert!(denied.result.is_err());
    assert_eq!(
        region.classify_point(&outside).unwrap(),
        RegionPointLocation::Outside
    );
}

/// The cheap outer-box rejection must leave an exhausted first attempt retryable,
/// even when the point lies far enough outside for one floating-point comparison.
#[test]
fn exhausted_retained_ray_leaves_fragment_bounds_unpublished() {
    use hypersolve::work_budget::{consume, with_budget};
    let outside = p(4, 1);
    let ray = BezierRay2 {
        line: LineSeg2::try_new(outside.clone(), p(5, 1)).unwrap(),
        direction_x: Real::one(),
        direction_y: Real::zero(),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = single_quadratic_loop_region(false);
        let boundary = &region.boundary_loops()[0];
        let classify = || {
            classify_point_with_retained_ray(boundary, &outside, &ray, FillRule::NonZero, &policy)
                .unwrap()
        };
        let denied = with_budget(crate::WorkBudget::ZERO, || {
            consume(crate::WorkKind::AlgebraicPromotion, 1).unwrap_err();
            assert_eq!(
                classify(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert!(denied.result.is_err());
        assert!(boundary.query_bounds.get().is_none());
        assert_eq!(
            classify(),
            Classification::Decided(ContourPointLocation::Outside)
        );
        assert!(boundary.query_bounds.get().is_some());
    }
}

/// A cache already containing qualified evidence must report consumption on every
/// authorized read, including when a strict or bounded pass intervenes.
#[test]
fn retained_bounds_replay_their_qualification_only_in_permitted_passes() {
    let policy = CurveContext::APPROXIMATE_512;
    let source = single_quadratic_loop_region(false);
    let bounds =
        crate::test_support::decided(source.boundary_loops()[0].fragment_query_bounds(&policy))
            .unwrap()
            .clone();
    let region = single_quadratic_loop_region(false);
    let boundary = &region.boundary_loops()[0];
    // Install valid square bounds with an explicitly qualified receipt to exercise
    // replay independently of which predicates the current box builder can certify.
    boundary
        .query_bounds
        .set((
            policy,
            CurveOutcome::new(bounds, CurveCertainty::Approximate512Consumed),
        ))
        .unwrap();
    for _ in 0..2 {
        let qualified = crate::provisional(|| {
            crate::test_support::decided(boundary.fragment_query_bounds(&policy))
                .unwrap()
                .approximate
        });
        assert!(!qualified.is_certified());
        assert_eq!(qualified.into_unverified(), Some([0.0, 2.0, 0.0, 2.0]));
        assert!(
            policy
                .strict_predicate_pass(|| crate::test_support::decided(
                    boundary.fragment_query_bounds(&policy)
                ))
                .is_none()
        );
        assert!(
            crate::test_support::decided(boundary.fragment_query_bounds(&CurveContext::STRICT))
                .is_none()
        );
    }
}

/// Storage refusal carries no shared work-budget receipt. Only ordinary predicate
/// uncertainty permits the classifier to drop its accelerator and try another path.
#[test]
fn optional_query_evidence_keeps_storage_refusal_separate_from_a_decline() {
    assert_eq!(
        optional_query_evidence::<bool>(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable
        )),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        optional_query_evidence::<bool>(Classification::Uncertain(UncertaintyReason::RealSign)),
        Classification::Decided(None)
    );
    assert_eq!(
        optional_query_evidence(Classification::Decided(false)),
        Classification::Decided(Some(false))
    );
}
