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

/// Inject a fault during reservation of a row or transfer to its immutable
/// slice. Match the element type so other rows of the same length can succeed.
fn interrupt_row<T, R>(
    length: Option<usize>,
    cancel: Option<crate::CancellationToken>,
    query: impl FnOnce() -> R,
) -> R {
    match length {
        Some(n) => crate::storage::interrupt_workspace_for::<T, _>(n, 0, cancel, query),
        None => crate::storage::interrupt_owner::<[T], _>(0, cancel, query),
    }
}

/// A native square needs a loop table, four ordered spans and one box.
/// A storage failure cannot be hidden by the retained winding fallback.
/// An interrupted attempt may reuse a completed loop conversion but must
/// leave the box cache empty and both classifiers free to retry.
fn native_retry<T>(length: Option<usize>, loops_complete: bool) {
    use crate::test_support::assert_storage_blocker;
    use RegionPointLocation::{Boundary, Inside, Outside};
    let points = [p(1, 1), p(2, 1), p(4, 1)].map(CurvePoint2::from);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let square = single_quadratic_loop_region(false);
        let single = || square.classify_point(&points[0]);
        let batch = || square.classify_points(&points);
        let cold = || {
            assert_eq!(
                square.data.native_boundary_loops.get().is_some(),
                loops_complete
            );
            assert!(square.data.native_boundary_bounds.is_empty());
        };
        crate::evaluate_under(policy.predicate_policy(), || {
            assert_storage_blocker(
                interrupt_row::<T, _>(length, None, single),
                CurveOperation2::Classification,
            );
            cold();
            assert_storage_blocker(
                interrupt_row::<T, _>(length, None, batch),
                CurveOperation2::Classification,
            );
            cold();
        })
        .certified()
        .unwrap();
        let token = crate::CancellationToken::new();
        let attempt = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                assert!(matches!(
                    interrupt_row::<T, _>(length, Some(token.clone()), batch),
                    Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted
                        && b.operation() == CurveOperation2::Classification
                ));
            },
        );
        assert_eq!(
            attempt.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        cold();
        crate::evaluate_under(policy.predicate_policy(), || {
            assert_eq!(batch().unwrap(), [Inside, Boundary, Outside]);
            assert_eq!(single().unwrap(), Inside);
            let boxes = square.data.native_boundary_bounds.certified().unwrap();
            assert_eq!(boxes.len(), 1);
            assert_eq!(boxes[0].min(), &p(0, 0));
            assert_eq!(boxes[0].max(), &p(2, 2));
            let clone = square.clone();
            assert!(std::ptr::eq(
                boxes,
                clone.data.native_boundary_bounds.certified().unwrap()
            ));
        })
        .certified()
        .unwrap();
    }
}

/// Refuse the outer table before any loop can be converted.
#[test]
fn native_loop_row_retry() {
    native_retry::<BezierBoundaryLoop2>(Some(1), false);
}

/// Drop the outer table if one materialized loop cannot store its curves.
#[test]
fn native_span_row_retry() {
    native_retry::<BezierSubcurve2>(Some(4), false);
}

/// Refuse the completed loop slice before it enters the shared region.
#[test]
fn native_loop_slice_retry() {
    native_retry::<BezierBoundaryLoop2>(None, false);
}

/// Retain the completed conversion when the box workspace cannot be built.
#[test]
fn native_box_row_retry() {
    native_retry::<Aabb2>(Some(1), true);
}

/// A finished extrema pass still needs a place to publish its box.
#[test]
fn native_box_slice_retry() {
    native_retry::<Aabb2>(None, true);
}

/// The ray starts to the right of the entire square and heads east.
/// Even a provable miss requires a complete bounding pass on this path.
fn fragment_retry(length: Option<usize>) {
    let outside = p(4, 1);
    let ray = BezierRay2 {
        line: LineSeg2::try_new(outside.clone(), p(5, 1)).unwrap(),
        direction_x: Real::one(),
        direction_y: Real::zero(),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let square = single_quadratic_loop_region(false);
        let boundary = &square.boundary_loops()[0];
        let query = || {
            classify_point_with_retained_ray(boundary, &outside, &ray, FillRule::NonZero, &policy)
                .unwrap()
        };
        assert_eq!(
            interrupt_row::<FragmentQueryBounds, _>(length, None, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert!(boundary.query_bounds.get().is_none());
        let token = crate::CancellationToken::new();
        let attempt = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                assert_eq!(
                    interrupt_row::<FragmentQueryBounds, _>(length, Some(token.clone()), query),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            },
        );
        assert_eq!(
            attempt.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        assert!(boundary.query_bounds.get().is_none());
        assert_eq!(
            query(),
            Classification::Decided(ContourPointLocation::Outside)
        );
        let boxes = crate::test_support::decided(boundary.fragment_query_bounds(&policy)).unwrap();
        assert_eq!(boxes.approximate, Some([0., 2., 0., 2.]));
        assert_eq!(boxes.fragments.len(), 4);
        for (entry, expected) in boxes.fragments.iter().zip([
            [0., 2., 0., 0.],
            [2., 2., 0., 2.],
            [0., 2., 2., 2.],
            [0., 0., 0., 2.],
        ]) {
            assert_eq!(entry.approximate, Some(expected));
        }
    }
}

/// Deny the four fragment slots before computing the first box.
#[test]
fn fragment_box_row_retry() {
    fragment_retry(Some(4));
}

/// Deny ownership after computing all four boxes, before cache publication.
#[test]
fn fragment_box_slice_retry() {
    fragment_retry(None);
}

/// Both squares run counterclockwise. Interrupt the second four-span
/// copy, then the shared box table. Only the completed nesting proof
/// can report a hole inside the outer square despite the equal windings.
#[test]
fn nested_box_retry() {
    use crate::storage::{interrupt_owner, interrupt_workspace_for};
    use crate::test_support::assert_storage_blocker;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let outer = CurveRegionBoundaryLoop2::new(
            vec![
                quadratic_fragment(p(-2, -2), p(1, -2), p(4, -2)),
                quadratic_fragment(p(4, -2), p(4, 1), p(4, 4)),
                quadratic_fragment(p(4, 4), p(1, 4), p(-2, 4)),
                quadratic_fragment(p(-2, 4), p(-2, 1), p(-2, -2)),
            ],
            &policy,
        )
        .unwrap();
        let mut loops = vec![outer];
        loops.extend(single_quadratic_loop_region(false).into_boundary_loops());
        let frame = CurveRegion2::new(loops).unwrap();
        let query = || frame.loop_roles();
        crate::evaluate_under(policy.predicate_policy(), || {
            assert_storage_blocker(
                interrupt_workspace_for::<BezierSubcurve2, _>(4, 1, None, query),
                CurveOperation2::Classification,
            );
            assert!(frame.data.native_boundary_loops.get().is_none());
            assert_storage_blocker(
                interrupt_owner::<[Aabb2], _>(0, None, query),
                CurveOperation2::Classification,
            );
            assert!(frame.data.native_boundary_bounds.is_empty());
            assert_eq!(
                query().unwrap(),
                [CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole]
            );
            assert_eq!(
                frame
                    .classify_points(&[p(-1, 1).into(), p(1, 1).into()])
                    .unwrap(),
                [RegionPointLocation::Inside, RegionPointLocation::Outside]
            );
        })
        .certified()
        .unwrap();
    }
}

/// A rational trim followed by a materialized chord has no complete
/// native view. Only a live query may cache that structural fact.
#[test]
fn retained_loop_declines_native_bounds() {
    use crate::test_support::{after_denial, cubic_loop, decided};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = CurveRegion2::new(vec![cubic_loop(&policy)]).unwrap();
        let bounds = || region.native_boundary_bounds(&policy);
        let denied = || {
            after_denial(|| {
                assert_eq!(
                    bounds(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            })
        };
        denied();
        assert!(region.data.native_boundary_loops.get().is_none());
        assert!(decided(bounds()).is_none());
        assert!(matches!(
            region.data.native_boundary_loops.get(),
            Some(None)
        ));
        assert!(region.data.native_boundary_bounds.is_empty());
        denied();
        assert!(decided(bounds()).is_none());
    }
}
