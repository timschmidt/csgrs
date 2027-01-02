//! Storage and evidence at the boundary between a knot request and a shared source.

use super::*;
use crate::storage::{
    interrupt_growth, interrupt_owner, interrupt_workspace_for, refuse_workspace_for,
};
use crate::test_support::{certified, point as p, ratio, scalar as r};
use hypersolve::work_budget::{WorkBudget, WorkKind, with_cancellable_budget};

/// The quadratic has homogeneous midpoint (3, 4, 3/2) on the chart `[0, 2]`.
fn weighted() -> ExactCurveResult<NurbsCurve2> {
    NurbsCurve2::try_new(
        2,
        vec![p(0, 0), p(2, 4), p(4, 0)],
        vec![r(1), r(2), r(1)],
        [0, 0, 0, 2, 2, 2].map(r).to_vec(),
    )
}

/// Attribute each refused allocation to the outer operation.
fn refused(operation: CurveOperation2) -> ExactCurveError {
    ExactCurveError::blocked(
        operation,
        CurveFamily2::Nurbs,
        UncertaintyReason::StorageUnavailable,
    )
}

/// A failed owner must never become a retained success. Cancellation during
/// publication drops the completed net and permits a fresh attempt.
#[test]
fn shared_owner() {
    assert_eq!(
        interrupt_owner::<NurbsData2, _>(0, None, weighted).unwrap_err(),
        refused(CurveOperation2::Construction)
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let curve = weighted().unwrap();
        let insert = || curve.insert_knot_with_policy(r(1), &policy);
        assert_eq!(
            interrupt_owner::<NurbsData2, _>(0, None, insert).unwrap_err(),
            refused(CurveOperation2::KnotInsertion)
        );
        let token = crate::CancellationToken::new();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt_owner::<NurbsData2, _>(0, Some(token.clone()), insert).unwrap_err(),
                ExactCurveError::blocked(
                    CurveOperation2::KnotInsertion,
                    CurveFamily2::Nurbs,
                    UncertaintyReason::BudgetExhausted
                )
            );
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert!(
            curve
                .data
                .knot_refinements
                .get()
                .unwrap()
                .lock()
                .unwrap()
                .is_empty()
        );
        let result = certified(insert().unwrap());
        assert_eq!(result.homogeneous_controls().len(), 4);
        assert_eq!(result.point_at(&r(1)).unwrap().y(), &ratio(8, 3));
    }
}

/// Refuse the ordered key before evaluation and the cache row after
/// refinement. Neither error may suppress an exact retry through a clone.
#[test]
fn request_and_cache() {
    /// One keyed cache slot, including the marker for a saturated batch.
    type Entry = (
        Vec<Real>,
        crate::policy::PolicyResultCacheEntry<Option<NurbsCurve2>>,
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let curve = weighted().unwrap();
        let insert = || curve.insert_knot_with_policy(r(1), &policy);
        let failure = refused(CurveOperation2::KnotInsertion);
        assert_eq!(
            refuse_workspace_for::<Real, _>(1, insert).unwrap_err(),
            failure
        );
        assert!(curve.data.knot_refinements.get().is_none());
        assert_eq!(
            interrupt_growth::<Entry, _>(0, None, insert).unwrap_err(),
            failure
        );
        assert!(
            curve
                .data
                .knot_refinements
                .get()
                .unwrap()
                .lock()
                .unwrap()
                .is_empty()
        );
        let result = certified(insert().unwrap());
        let repeated = certified(
            curve
                .clone()
                .insert_knots_with_policy(vec![r(1)], &policy)
                .unwrap(),
        );
        assert!(std::ptr::eq(&*result.data, &*repeated.data));
        assert_eq!(result.knots(), [0, 0, 0, 1, 2, 2, 2].map(r));
    }
}

/// A split at a full knot needs two new clamped nets. Reject failure
/// even in the second child, then check both children in source coordinates.
#[test]
fn subdivision() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = weighted().unwrap();
        let curve = certified(
            source
                .insert_knots_with_policy(vec![r(1); 2], &policy)
                .unwrap(),
        );
        let split = || curve.split_at_with_policy(r(1), &policy);
        let failure = refused(CurveOperation2::Subdivision);
        assert_eq!(
            refuse_workspace_for::<Real, _>(2, split).unwrap_err(),
            failure
        );
        // Warm only the saturation decision to isolate the two child nets.
        let same = certified(
            curve
                .insert_knots_with_policy(vec![r(1); 2], &policy)
                .unwrap(),
        );
        assert!(std::ptr::eq(&*same.data, &*curve.data));
        for child in 0..2 {
            assert_eq!(
                interrupt_workspace_for::<Real, _>(6, child, None, split).unwrap_err(),
                failure
            );
            assert_eq!(
                interrupt_workspace_for::<HomogeneousControl2, _>(3, child, None, split)
                    .unwrap_err(),
                failure
            );
            assert_eq!(
                interrupt_owner::<NurbsData2, _>(child, None, split).unwrap_err(),
                failure
            );
        }
        let (left, right) = certified(split().unwrap());
        assert_eq!(left.knots(), [0, 0, 0, 1, 1, 1].map(r));
        assert_eq!(right.knots(), [1, 1, 1, 2, 2, 2].map(r));
        assert_eq!(left.end(), right.start());
        assert_eq!(left.end(), &Point2::new(r(2), ratio(8, 3)));
        assert_eq!(
            left.homogeneous_controls(),
            &curve.homogeneous_controls()[..3]
        );
        assert_eq!(
            right.homogeneous_controls(),
            &curve.homogeneous_controls()[2..]
        );
        assert_eq!(
            left.point_at(&ratio(1, 2)).unwrap(),
            Point2::new(ratio(14, 11), ratio(24, 11))
        );
    }
}

/// Reinsert the requested knot to verify inverse refinement. A refused
/// coarse row or replay buffer must never be reported as nonremovability.
#[test]
fn inverse_refinement() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = weighted().unwrap();
        let refined = certified(source.insert_knot_with_policy(r(1), &policy).unwrap());
        let remove = || refined.remove_knot_with_policy(r(1), &policy);
        let failure = refused(CurveOperation2::KnotRemoval);
        assert_eq!(
            refuse_workspace_for::<Real, _>(7, remove).unwrap_err(),
            failure
        );
        for skip in 0..2 {
            assert_eq!(
                interrupt_workspace_for::<HomogeneousControl2, _>(3, skip, None, remove)
                    .unwrap_err(),
                failure
            );
        }
        assert_eq!(
            interrupt_owner::<NurbsData2, _>(0, None, remove).unwrap_err(),
            failure
        );
        let restored = certified(remove().unwrap()).unwrap();
        assert_eq!(restored.knots(), source.knots());
        assert_eq!(
            restored.homogeneous_controls(),
            source.homogeneous_controls()
        );
        assert_eq!(restored.insert_knot(r(1)).unwrap(), refined);
    }
}

/// The reflected unit-weight chart has position (5 + 8t − 4t², 6 − 4t).
/// Keep the dispatch counts through a replay, a saturated edit, a split
/// and two derivative evaluations in the original parameter.
#[test]
fn edit_dispatch() {
    let map = Similarity2::try_from_real_affine(r(0), r(2), r(2), r(0), r(5), r(-2)).unwrap();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let outcome = crate::test_support::check_rational_dispatch((0, 133), || {
            crate::evaluate_under(policy, || {
                let source = NurbsCurve2::try_new(
                    2,
                    vec![p(0, 0), p(2, 4), p(4, 0)],
                    vec![r(1); 3],
                    [0, 0, 0, 2, 2, 2].map(r).to_vec(),
                )
                .unwrap();
                let image = source
                    .reversed()
                    .unwrap()
                    .transform_similarity(&map)
                    .unwrap();
                let refined = image.insert_knot(r(1)).unwrap();
                assert_eq!(refined.knots(), image.insert_knot(r(1)).unwrap().knots());
                let full = refined.insert_knot(r(1)).unwrap();
                assert_eq!(full.knots(), full.insert_knot(r(1)).unwrap().knots());
                let (left, right) = refined.split_at(r(1)).unwrap();
                let jet = refined.derivatives_at(&r(1), 3).unwrap();
                let tangent = image.derivative_at(&r(1)).unwrap();
                assert_eq!(left.end(), right.start());
                assert_eq!(left.end(), &p(9, 2));
                assert_eq!((tangent.dx(), tangent.dy()), (&r(0), &r(-4)));
                assert_eq!((jet[1].dx(), jet[1].dy()), (&r(-8), &r(0)));
                jet
            })
        });
        let jet = outcome.certified().unwrap();
        assert_eq!((jet[0].dx(), jet[0].dy()), (&r(0), &r(-4)));
        assert_eq!((jet[2].dx(), jet[2].dy()), (&r(0), &r(0)));
    }
}

/// A spline exposes the exact controls' own weights even after a knot edit.
/// Merely inspecting a generated net must not allocate a duplicate row.
#[test]
fn borrowed_weights() {
    let source = weighted().unwrap();
    let inserted = source.insert_knot(r(1)).unwrap();
    for curve in [&source, &inserted] {
        assert_eq!(curve.weights().len(), curve.homogeneous_controls().len());
        let mut controls = curve.homogeneous_controls().iter();
        for weight in curve.weights() {
            assert!(std::ptr::eq(weight, controls.next().unwrap().weight()));
        }
        assert!(controls.next().is_none());
    }
}

/// Returning the original spline is still a subdivision result. An
/// already denied scope cannot publish it, even on the identity path.
#[test]
fn complete_domain_observes_denial() {
    use hypersolve::work_budget::{consume, with_budget};
    let n = weighted().unwrap();
    let s = crate::PolynomialSplineCurve2::try_new(
        2,
        vec![p(0, 0), p(2, 4), p(4, 0)],
        [0, 0, 0, 2, 2, 2].map(r).to_vec(),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let trim = || n.subcurve_with_policy(r(0), r(2), &policy);
        let polynomial = || s.subcurve_with_policy(r(0), r(2), &policy);
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            for (error, family) in [
                (trim().unwrap_err(), CurveFamily2::Nurbs),
                (polynomial().unwrap_err(), CurveFamily2::PolynomialBSpline),
            ] {
                assert_eq!(
                    error,
                    ExactCurveError::blocked(
                        CurveOperation2::Subdivision,
                        family,
                        UncertaintyReason::BudgetExhausted
                    )
                );
            }
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        with_budget(WorkBudget::ZERO, || {
            assert!(triomphe::Arc::ptr_eq(
                &certified(trim().unwrap()).data,
                &n.data
            ));
            assert_eq!(certified(polynomial().unwrap()), s);
        })
        .result
        .unwrap();
    }
}

/// The first attempt can fail during span assembly or ownership transfer.
/// Neither failure may publish a partial span list or poison the target degree.
#[test]
fn elevated_span_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = weighted().unwrap();
        let elevate = || source.elevated_to_degree_with_policy(3, &policy);
        let failure = refused(CurveOperation2::DegreeElevation);
        assert_eq!(
            refuse_workspace_for::<NurbsElevatedBezierSpan2, _>(1, elevate).unwrap_err(),
            failure
        );
        assert_eq!(
            interrupt_owner::<[NurbsElevatedBezierSpan2], _>(0, None, elevate).unwrap_err(),
            failure
        );
        let token = crate::CancellationToken::new();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt_owner::<[NurbsElevatedBezierSpan2], _>(0, Some(token.clone()), elevate)
                    .unwrap_err(),
                ExactCurveError::blocked(
                    CurveOperation2::DegreeElevation,
                    CurveFamily2::Nurbs,
                    UncertaintyReason::BudgetExhausted
                )
            );
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        let result = certified(elevate().unwrap());
        assert_eq!(result.degree(), 3);
        assert_eq!(result.point_at(&r(1)).unwrap().y(), &ratio(8, 3));
        let replay = certified(
            source
                .clone()
                .elevated_to_degree_with_policy(3, &policy)
                .unwrap(),
        );
        assert!(triomphe::Arc::ptr_eq(&result.data, &replay.data));
    }
}

/// A full-multiplicity knot separates two independent line segments.
/// Refuse the initial rows and the extra control and knot needed for
/// the jump. A retry must recover both one-sided limits.
#[test]
fn elevated_joint_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = NurbsCurve2::try_new(
            1,
            vec![p(0, 0), p(2, 0), p(10, 0), p(12, 0)],
            vec![r(1); 4],
            [0, 0, 1, 1, 2, 2].map(r).to_vec(),
        )
        .unwrap();
        certified(source.degree_elevation(2, &policy).unwrap());
        let elevate = || source.elevated_to_degree_with_policy(2, &policy);
        let failure = refused(CurveOperation2::DegreeElevation);
        assert_eq!(
            refuse_workspace_for::<HomogeneousControl2, _>(5, elevate).unwrap_err(),
            failure
        );
        assert_eq!(
            refuse_workspace_for::<Real, _>(8, elevate).unwrap_err(),
            failure
        );
        assert_eq!(
            refuse_workspace_for::<(Real, usize), _>(1, elevate).unwrap_err(),
            failure
        );
        assert_eq!(
            interrupt_growth::<HomogeneousControl2, _>(0, None, elevate).unwrap_err(),
            failure
        );
        assert_eq!(
            interrupt_growth::<Real, _>(0, None, elevate).unwrap_err(),
            failure
        );
        let result = certified(elevate().unwrap());
        assert_eq!(result.knots(), [0, 0, 0, 1, 1, 1, 2, 2, 2].map(r));
        let (l, h) = result.split_at(r(1)).unwrap();
        assert_eq!(l.end(), &p(2, 0));
        assert_eq!(h.start(), &p(10, 0));
    }
}

/// Rebuilding a nonclamped chart must propagate net and knot refusals.
/// The midpoint and endpoints are evaluated in the original knot domain.
#[test]
fn clamped_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = NurbsCurve2::try_new(
            2,
            vec![p(0, 0), p(2, 4), p(4, 4), p(6, 0)],
            vec![r(1); 4],
            (0..=6).map(r).collect(),
        )
        .unwrap();
        let clamp = || source.clamped_subcurve_with_policy(r(2), r(4), &policy);
        let failure = refused(CurveOperation2::Subdivision);
        assert_eq!(
            refuse_workspace_for::<HomogeneousControl2, _>(5, clamp).unwrap_err(),
            failure
        );
        assert_eq!(
            refuse_workspace_for::<Real, _>(8, clamp).unwrap_err(),
            failure
        );
        let result = certified(clamp().unwrap());
        assert_eq!(result.knots(), [2, 2, 2, 3, 3, 4, 4, 4].map(r));
        for (t, point) in [(2, p(1, 2)), (3, p(3, 4)), (4, p(5, 2))] {
            assert_eq!(result.point_at(&r(t)).unwrap(), point);
        }
    }
}

/// Reject partial reversed and reflected nets and the first derivative row.
/// Apply the accepted maps in succession and differentiate in source units.
#[test]
fn transformed_storage() {
    let map =
        crate::Similarity2::try_from_real_affine(r(0), r(2), r(2), r(0), r(5), r(-2)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = weighted().unwrap();
        let reverse = || source.reversed_with_policy(&policy);
        let failure = refused(CurveOperation2::Reversal);
        assert_eq!(
            refuse_workspace_for::<HomogeneousControl2, _>(3, reverse).unwrap_err(),
            failure
        );
        assert_eq!(
            refuse_workspace_for::<Real, _>(6, reverse).unwrap_err(),
            failure
        );
        let reversed = certified(reverse().unwrap());
        let image = || reversed.transform_similarity_with_policy(&map, &policy);
        let failure = refused(CurveOperation2::Transformation);
        assert_eq!(
            refuse_workspace_for::<HomogeneousControl2, _>(3, image).unwrap_err(),
            failure
        );
        assert_eq!(
            refuse_workspace_for::<Real, _>(6, image).unwrap_err(),
            failure
        );
        let result = certified(image().unwrap());
        assert_eq!(result.start(), &p(5, 6));
        assert_eq!(result.end(), &p(5, -2));
        let jet = || result.derivatives_at_with_policy(&r(1), 1, &policy);
        let first = certified(jet().unwrap());
        assert_eq!(
            refuse_workspace_for::<CurveDerivative2, _>(1, jet).unwrap_err(),
            refused(CurveOperation2::Evaluation)
        );
        let retry = certified(jet().unwrap());
        assert_eq!(retry, first);
        assert_eq!((retry[0].dx(), retry[0].dy()), (&r(0), &ratio(-8, 3)));
    }
}

/// Clamping before elevation adds a repeated interior knot. Elevating
/// the source directly restores the original first-order continuity.
/// Both charts must retain the same middle point. Of the 35 rational
/// products, three belong to the homogeneous inverse blend and must
/// run as signed product sums, one per coordinate.
#[test]
fn assembly_dispatch() {
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let outcome = crate::test_support::check_rational_dispatch((0, 32), || {
            crate::evaluate_under(policy, || {
                let source = NurbsCurve2::try_new(
                    2,
                    vec![p(0, 0), p(2, 4), p(4, 4), p(6, 0)],
                    vec![r(1); 4],
                    (0..=6).map(r).collect(),
                )
                .unwrap();
                let clamped = source.clamped_subcurve(r(2), r(4)).unwrap();
                let piecewise = clamped.elevated_to_degree(3).unwrap();
                let smooth = source.elevated_to_degree(3).unwrap();
                for curve in [&clamped, &piecewise, &smooth] {
                    assert_eq!(curve.point_at(&r(3)).unwrap(), p(3, 4));
                    assert!(curve.weights().all(|w| w == &r(1)));
                }
                assert_eq!(piecewise.knots(), [2, 2, 2, 2, 3, 3, 3, 4, 4, 4, 4].map(r));
                assert_eq!(smooth.knots(), [2, 2, 2, 2, 3, 3, 4, 4, 4, 4].map(r));
                #[cfg(feature = "dispatch-trace")]
                {
                    let trace = hyperreal::dispatch_trace::snapshot_trace();
                    let residuals =
                        trace.path_count("real", "product_sum", "diff-of-products-exact-rational");
                    assert_eq!(residuals, 3);
                    assert_eq!(
                        trace.path_count("real", "mul", "exact-rational") + residuals,
                        35
                    );
                }
            })
        });
        outcome.certified().unwrap();
    }
}

/// Cancellation signalled while storing the one-element derivative
/// row must reach the evaluation result before any scaled jet escapes.
/// Clearing the scope permits a retry from the same extracted span.
#[test]
fn derivative_publication_observes_cancellation() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = weighted().unwrap();
        let jet = || source.derivative_at_with_policy(&r(1), &policy);
        let token = crate::CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let result =
                interrupt_workspace_for::<CurveDerivative2, _>(1, 0, Some(token.clone()), jet);
            assert_eq!(
                result.unwrap_err(),
                ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    CurveFamily2::Nurbs,
                    UncertaintyReason::BudgetExhausted,
                )
            );
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        let first = certified(jet().unwrap());
        assert_eq!((first.dx(), first.dy()), (&ratio(4, 3), &r(0)));
    }
}
