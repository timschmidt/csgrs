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

/// A leftward ray from the middle of the square's west edge has no
/// forward contacts. Its only source crossing at t = 1/2 is also
/// selected by (1 − 8t³)² on [−1,1]. A refused comparison cannot
/// authorize omission just because there is only one candidate.
#[test]
fn sole_crossing_refusal() {
    use crate::bezier_offset::{matching_rows, refuse_matching_row};
    use crate::test_support::{decided, decided_ok, repeated_half_parameter};
    use hypersolve::work_budget::with_budget;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let square = single_quadratic_loop_region(false);
        let boundary = &square.boundary_loops()[0];
        let origin = p(0, 1);
        let ray = &decided(ray_candidates(&origin))[0];
        let query = |parameter: &CurveParameter2| {
            classify_point_with_retained_ray_skipping_origin(
                boundary,
                &origin,
                ray,
                Some(RetainedRayOriginContact {
                    fragment_index: Some(3),
                    parameter: Some(parameter),
                    crossing_direction: BezierLineCrossingDirection::NegativeToPositive,
                    tangent_contacts: None,
                }),
                &policy,
            )
        };
        let half = CurveParameter2::from(r!(1 / 2));
        let expected = RetainedRayWinding::Winding(0);
        assert_eq!(decided_ok(query(&half)), expected);
        // Skip any allocations with the same layout on this target
        // before the algebraic comparison's seven-entry Sturm row.
        let prefix = matching_rows::<&hyperreal::Rational>(7, || {
            assert_eq!(decided_ok(query(&half)), expected);
        });
        let selected =
            CurveParameter2::from(BezierParameter2::Algebraic(repeated_half_parameter()));
        let run = || query(&selected);
        let attempt = with_budget(crate::WorkBudget::ZERO, || {
            assert_eq!(
                run(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            );
        });
        assert_eq!(
            attempt.result.unwrap_err().kind(),
            crate::WorkKind::RootRefinement
        );
        assert_eq!(
            refuse_matching_row::<&hyperreal::Rational, _>(7, prefix, run),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert_eq!(decided_ok(run()), expected);
    }
}

/// Even an empty loop set needs a live work scope for a classification.
#[test]
fn empty_retained_query_denial() {
    use crate::test_support::{after_denial, decided_ok};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || classify_point_against_retained_loops(&[], &p(0, 0), &policy, None, None);
        after_denial(|| {
            assert_eq!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            )
        });
        assert_eq!(decided_ok(query()), RegionPointLocation::Outside);
        assert!(matches!(
            classify_point_against_retained_loops(
                &[],
                &p(0, 0),
                &policy,
                None,
                Some(&[FillRule::EvenOdd])
            ),
            Err(CurveError::Topology(_))
        ));
    }
}

/// A vacuous separation proof cannot be published after work denial.
#[test]
fn empty_disjoint_bounds_denial() {
    use crate::test_support::after_denial;
    let query = || retained_loops_have_pairwise_disjoint_bounds(&[], &CurveContext::STRICT);
    after_denial(|| {
        assert_eq!(
            query(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
    assert_eq!(query(), Classification::Decided(true));
}

/// Cancellation during allocation of the preferred directions withholds
/// the entire list. A fresh call retains the original first and last rays.
#[test]
fn preferred_ray_cancellation() {
    let token = crate::CancellationToken::new();
    let query = || ray_candidates(&p(1, 1));
    let attempt = crate::evaluate_with_cancellable_budget(
        CurveContext::STRICT.predicate_policy(),
        crate::WorkBudget::UNLIMITED,
        &token,
        || {
            assert!(matches!(
                interrupt_row::<BezierRay2, _>(Some(10), Some(token.clone()), query),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        },
    );
    assert_eq!(
        attempt.result.unwrap_err().kind(),
        crate::WorkKind::Cancellation
    );
    let rays = crate::test_support::decided(query());
    assert_eq!(rays.len(), 10);
    assert_eq!(rays[0].line.end(), &p(0, 1));
    assert_eq!(rays[9].line.end(), &p(2, 0));
}

/// The east edge of the square is y = 4t − 2 for 1/2 ≤ t ≤ 1.
/// A denied proof that the trim lies in the unit chart must stop
/// before a fresh contact search on the restricted chart.
#[test]
fn ray_trim_refusal() {
    use crate::bezier_offset::refuse_comparison_row;
    use crate::test_support::{decided, decided_ok, repeated_half_parameter};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let square = single_quadratic_loop_region(false);
        let mut fragments = square.boundary_loops()[0].fragments().to_vec();
        let source = RationalBezier2::try_new(vec![p(2, -2), p(2, 2)], vec![r!(1), r!(1)]).unwrap();
        let range = CurveParameterRange2::new_validated(
            BezierParameter2::Algebraic(repeated_half_parameter()).into(),
            r!(1).into(),
        );
        fragments[1] = BezierSplitFragment2::SelectedFiber(
            crate::bezier_split::BezierSelectedFiberFragment2::new(
                BezierSelectedFiberSource2::Rational(source),
                range,
                p(2, 0).into(),
                p(2, 2).into(),
            ),
        );
        let boundary = CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
            fragments, None, &policy,
        )
        .unwrap();
        let origin = p(1, 1);
        let ray = &decided(ray_candidates(&origin))[5];
        let query = || {
            classify_point_with_retained_ray_skipping_origin(&boundary, &origin, ray, None, &policy)
        };
        // The east edge still runs from (2,0) to (2,2). Install
        // the identical certified boxes without warming the trim root.
        let boxes = decided(square.boundary_loops()[0].fragment_query_bounds(&policy))
            .unwrap()
            .clone();
        boundary
            .query_bounds
            .set((policy, CurveOutcome::new(boxes, CurveCertainty::Certified)))
            .unwrap();
        assert_eq!(
            refuse_comparison_row(query),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert_eq!(decided_ok(query()), RetainedRayWinding::Winding(1));
    }
}
