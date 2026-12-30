//! Admission and replay of analytic point evidence across independent queries.

use super::*;
use crate::test_support::{after_denial, decided, decided_ok};
use crate::{CurveCertainty, PredicatePolicy, evaluate_under};
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
use std::cmp::Ordering;

/// The quadratic is (2t,0). Its unit left parallel at t=1/2 is (1,1).
fn unit_point(policy: &CurveContext) -> BezierAnalyticParallelPoint2 {
    BezierAnalyticParallelPoint2::new(
        QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0))
            .parallel_left(Real::one())
            .unwrap(),
        BezierParameter2::Exact(r!(1 / 2)),
        policy,
    )
}

/// Finish the qualifying operation before testing subsequent consumers.
pub(super) fn qualified_point() -> BezierAnalyticParallelPoint2 {
    let policy = CurveContext::APPROXIMATE_512;
    let point = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        unit_point(&policy)
    })
    .into_unverified();
    assert_eq!(point.data.policy, policy);
    point
}

/// A fresh observation must include the retained dependency. An exact
/// subpass cannot use it even when its numeric answer is cheap.
fn check_receipt<T: std::fmt::Debug>(query: impl Fn() -> Classification<T>) -> T {
    let observed = evaluate_under(PredicatePolicy::APPROXIMATE_512, &query);
    assert_eq!(observed.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(matches!(
        CurveContext::APPROXIMATE_512.strict_predicate_pass(query),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    ));
    decided(observed.into_unverified())
}

/// A point clone still needs its construction receipt before returning true.
#[test]
fn identity_requires_the_parallel_policy() {
    let point = CurvePoint2::from(qualified_point());
    let outcome = point.coincides_with_with_policy(&point, &CurveContext::APPROXIMATE_512);
    assert_eq!(outcome.certainty, CurveCertainty::Approximate512Consumed);
    assert!(decided(outcome.value));
    assert_eq!(
        point.same_point(&point, &CurveContext::STRICT),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
}

/// Equal shared coordinates may skip arithmetic only after admission.
#[test]
fn coordinate_identity_requires_the_parallel_policy() {
    let point = CurvePoint2::from(qualified_point());
    for axis in [Axis2::X, Axis2::Y] {
        let outcome = point
            .compare_coordinate_with_policy(&point, axis, &CurveContext::APPROXIMATE_512)
            .unwrap();
        assert_eq!(outcome.certainty, CurveCertainty::Approximate512Consumed);
        assert_eq!(decided(outcome.value), Ordering::Equal);
        assert_eq!(
            point
                .compare_coordinate_with_policy(&point, axis, &CurveContext::STRICT)
                .unwrap()
                .value,
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
    }
}

/// Adding an exact vector cannot upgrade the source, including a zero
/// shift that could expose a native evaluation to strict interchange.
#[test]
fn translation_keeps_the_parallel_policy() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = qualified_point();
    for dx in [r!(0), r!(2)] {
        let shifted = point.translated(&dx, &Real::zero(), &policy).unwrap();
        assert_eq!(shifted.data.policy, policy);
        assert!(shifted.native_parallel_evaluation().is_none());
        assert!(CurvePoint2::from(shifted.clone()).definition().is_err());
        assert_eq!(
            check_receipt(|| shifted.represented_point(&policy).unwrap()),
            Some(Point2::new(Real::one() + dx, Real::one()))
        );
    }
}

/// A qualified fiber remains a dependency when wrapped by a fresh,
/// locally exact point construction in a different observation.
#[test]
fn selected_parameter_cannot_escape_through_native_evaluation() {
    let policy = CurveContext::APPROXIMATE_512;
    let selected = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        selected_fiber_quartile_parameters(&policy).0
    })
    .into_unverified();
    assert_eq!(selected.data.authority.data.policy, policy);
    let point = BezierAnalyticParallelPoint2::new_selected_fiber(
        unit_point(&policy).data.parallel.clone(),
        selected,
        &policy,
    );
    assert!(point.native_parallel_evaluation().is_none());
    let image = CurvePoint2::from(point);
    assert!(image.definition().is_err());
    assert!(check_receipt(|| image.same_point(&image, &policy)));
}

/// Point and endpoint enclosures preserve the same policy whether the
/// refinement cache is cold, stronger than requested, or bypassed.
#[test]
fn bounds_consume_the_parallel_policy() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = qualified_point();
    for steps in [8, 0] {
        let bounds = check_receipt(|| point.conservative_bounds_refined(steps, &policy));
        assert_eq!(bounds.min(), &pt!(1, 1));
        assert_eq!(bounds.max(), &pt!(1, 1));
        let display = check_receipt(|| point.conservative_bounds_at_refinement(steps, &policy));
        assert_eq!(display, bounds);
        let outcome = CurvePoint2::from(point.clone()).bounds_with_policy(&policy);
        assert_eq!(outcome.certainty, CurveCertainty::Approximate512Consumed);
        assert_eq!(decided(outcome.value), bounds);
    }
}

/// A cached positive-denominator witness is still evidence for the same input.
#[test]
fn projective_import_keeps_the_parallel_policy() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = qualified_point();
    for _ in 0..2 {
        let witness = check_receipt(|| point.recursive_projective_point(&policy).unwrap()).unwrap();
        assert_eq!(
            decided(witness.exact_point_with_retained_witnesses()),
            Some(pt!(1, 1))
        );
        assert_eq!(
            check_receipt(|| point.represented_point(&policy).unwrap()),
            Some(pt!(1, 1))
        );
    }
}

/// Even without a cached projective root, exact Cartesian coordinates
/// and standalone algebraic images inherit the creating policy.
#[test]
fn represented_views_keep_the_parallel_policy() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = qualified_point();
    assert_eq!(
        check_receipt(|| point.represented_point(&policy).unwrap()),
        Some(pt!(1, 1))
    );
    let image = check_receipt(|| point.predicate_point_evidence(&policy).unwrap()).unwrap();
    assert_eq!(image.coordinates(), Some(&pt!(1, 1)));
    let _ = check_receipt(|| point.represented_coordinates(&policy).unwrap());
}

/// The query point satisfies 2x−y=1 and lies on the circle of squared
/// radius two at the origin. Each residual uses the retained normal.
#[test]
fn residuals_keep_the_parallel_policy() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = qualified_point();
    assert_eq!(
        check_receipt(|| point
            .linear_residual_sign(&r!(2), &r!(-1), &r!(1), &policy)
            .unwrap()),
        RealSign::Zero
    );
    assert_eq!(
        check_receipt(|| point
            .circle_residual_sign_to_exact(&pt!(0, 0), &r!(2), &policy)
            .unwrap()),
        RealSign::Zero
    );
    assert_eq!(
        check_receipt(|| point.axis_coordinate_order_to_real(Axis2::Y, &r!(0), &policy)),
        Ordering::Greater
    );
}

/// A common tangent displacement depends on both endpoints, even when
/// the unit direction is a rational vector.
#[test]
fn tangent_uses_both_endpoint_policies() {
    let policy = CurveContext::APPROXIMATE_512;
    let start = qualified_point();
    let end = BezierAnalyticParallelPoint2::new_with_tangent_distance(
        start.data.parallel.clone(),
        BezierParameter2::Exact(r!(1 / 2)),
        r!(2),
        &policy,
    );
    for (a, b, sign) in [
        (&start, &end, RealSign::Positive),
        (&end, &start, RealSign::Negative),
    ] {
        assert_eq!(
            check_receipt(|| a.shared_tangent_displacement_sign(b, &policy).unwrap()),
            sign
        );
        assert!(check_receipt(|| a.recursive_tangent_line_to(b, &policy).unwrap()).is_some());
    }
}

/// Neither cold nor warm point import may publish in a denied scope.
#[test]
fn field_refusal_precedes_cache_publication_and_lookup() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = unit_point(&policy);
        for warm in [false, true] {
            after_denial(|| {
                assert!(matches!(
                    point.recursive_projective_point(&policy),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ))
            });
            assert_eq!(point.data.recursive_projective_point.get().is_some(), warm);
            assert!(decided_ok(point.recursive_projective_point(&policy)).is_some());
        }
    }
}

/// A refused enclosure cannot warm the cache or reuse a previous success.
#[test]
fn bound_refusal_precedes_cache_publication_and_lookup() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = unit_point(&policy);
        for warm in [false, true] {
            after_denial(|| {
                for bounds in [
                    point.conservative_bounds_refined(0, &policy),
                    point.conservative_bounds_at_refinement(0, &policy),
                ] {
                    assert!(matches!(
                        bounds,
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    ));
                }
            });
            assert_eq!(point.data.bounds_cache.lock().unwrap().is_some(), warm);
            assert_eq!(
                decided(point.conservative_bounds_refined(0, &policy)).min(),
                &pt!(1, 1)
            );
        }
    }
}

/// A denied operation cannot use storage identity or observe a
/// qualification for a geometric decision it never had permission to make.
#[test]
fn point_identity_refuses_denied_work_before_qualification() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = CurvePoint2::from(qualified_point());
    after_denial(|| {
        let outcome = point.coincides_with_with_policy(&point, &policy);
        assert_eq!(
            outcome.value,
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        assert_eq!(outcome.certainty, CurveCertainty::Certified);
    });
    assert!(decided(
        point.coincides_with_with_policy(&point, &policy).value
    ));
}

/// A denied coordinate enclosure must stop refinement immediately.
#[test]
fn coordinate_fallback_preserves_resource_refusal() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reason in [
            UncertaintyReason::StorageUnavailable,
            UncertaintyReason::BudgetExhausted,
        ] {
            let mut calls = 0;
            let result = retained_bounds_axis_order_to_real(
                |_| {
                    calls += 1;
                    if calls == 1 {
                        Classification::Uncertain(reason)
                    } else {
                        Classification::Decided(Aabb2::from_point(pt!(1, 1)))
                    }
                },
                Axis2::X,
                &Real::zero(),
                &policy,
            );
            assert_eq!(result, Classification::Uncertain(reason));
            assert_eq!(calls, 1);
        }
    }
}

/// A callback can reach the work limit just before returning an exact
/// box. That box must not be published as a completed comparison.
#[test]
fn coordinate_fallback_checks_work_after_each_bound() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let outcome = with_budget(WorkBudget::ZERO, || {
            let result = retained_bounds_axis_order_to_real(
                |_| {
                    consume(WorkKind::RootRefinement, 1).unwrap_err();
                    Classification::Decided(Aabb2::from_point(pt!(1, 1)))
                },
                Axis2::X,
                &Real::zero(),
                &policy,
            );
            assert_eq!(
                result,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let retried = retained_bounds_axis_order_to_real(
            |_| Classification::Decided(Aabb2::from_point(pt!(1, 1))),
            Axis2::X,
            &Real::zero(),
            &policy,
        );
        assert_eq!(retried, Classification::Decided(Ordering::Greater));
    }
}

/// Retain the certified singleton 1/2 as the quotient of two field
/// constants. Keep storage failures visible to the calling fixture.
pub(super) fn projective_midpoint(
    field: &RecursiveQuadraticField,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierRecursiveProjectiveParameter2>> {
    BezierRecursiveProjectiveParameter2::new_with_certified_bounds(
        RecursiveQuadraticProjectiveScalar {
            numerator: field.constant(r!(1)).unwrap(),
            denominator: field.constant(r!(2)).unwrap(),
        },
        Some((r!(1 / 2), r!(1 / 2))),
        policy,
    )
}

/// Use y=x and the exact scalar 1/2 in a projective field so the
/// chord consumer must validate the source image at a known parameter.
pub(super) fn diagonal_and_midpoint(
    policy: &CurveContext,
) -> (BezierAlgebraicChord2, CurveParameter2) {
    let field = selected_source_field(Vec::new());
    let chord = decided_ok(BezierAlgebraicChord2::try_new(
        CurvePoint2::from(pt!(0, 0)),
        CurvePoint2::from(pt!(2, 2)),
        policy,
    ));
    let parameter = decided_ok(projective_midpoint(&field, policy));
    let parameter = CurveParameter2::from_recursive_projective(parameter);

    (chord, parameter)
}

/// At t=1/2 the weights (1,-1,1) give W=(1-2t)^2=0 while
/// Y=-2t(1-t) is nonzero. An isolated scalar does not define a point
/// at that pole. Refinement cannot certify incidence on a diagonal.
#[test]
fn recursive_chord_side_requires_a_finite_source() {
    let curve = RationalBezier2::try_new(
        vec![pt!(0, 0), pt!(1, 1), pt!(2, 0)],
        vec![r!(1), r!(-1), r!(1)],
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (chord, parameter) = diagonal_and_midpoint(&policy);
        let point = BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
            curve.parallel_left(r!(0)).unwrap(),
            &parameter,
            r!(0),
            &policy,
        )
        .unwrap();
        let result = crate::policy::resolve_certified_value(&policy, |attempt| {
            point.retained_parameter_oriented_side_to_chord(&chord, attempt)
        });
        assert_eq!(result.value.unwrap(), None);
        assert_eq!(result.certainty, CurveCertainty::Certified);
    }
}

/// The source ((2t−1)²,0) stops and reverses at t=1/2. Without an
/// oriented limit, a nonzero offset has no point there. With no
/// displacement the point is the origin and lies on the diagonal.
#[test]
fn recursive_chord_side_requires_a_regular_offset_frame() {
    let curve = QuadraticBezier2::new(pt!(1, 0), pt!(-1, 0), pt!(1, 0));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (chord, parameter) = diagonal_and_midpoint(&policy);
        for (distance, expected) in [(r!(0), Some(crate::classify::LineSide::On)), (r!(1), None)] {
            let point =
                BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
                    curve.parallel_left(distance).unwrap(),
                    &parameter,
                    r!(0),
                    &policy,
                )
                .unwrap();
            let result = crate::policy::resolve_certified_value(&policy, |attempt| {
                point.retained_parameter_oriented_side_to_chord(&chord, attempt)
            });
            assert_eq!(result.value.unwrap(), expected);
            assert_eq!(result.certainty, CurveCertainty::Certified);
        }
    }
}

/// A cached field has a scalar witness, so refusal to materialize
/// (1,1) cannot permit a second construction from the source curve.
#[test]
fn warm_witness_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = unit_point(&policy);
        let witness = decided_ok(point.recursive_projective_point(&policy)).unwrap();
        assert!(point.data.recursive_projective_point.get().is_some());
        after_denial(|| {
            assert_eq!(
                witness.exact_point_with_retained_witnesses(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                witness.bounds_refined(0),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        let query = || point.represented_point(&policy).unwrap();
        assert_eq!(
            Point2::refuse_storage(0, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let (p, bounds) = crate::test_support::check_rational_dispatch((0, 4), || {
            (decided(query()), decided(witness.bounds_refined(0)))
        });
        assert_eq!(p, Some(pt!(1, 1)));
        assert_eq!(bounds, Aabb2::from_point(pt!(1, 1)));
    }
}

/// Both exact corners are required even for a singleton box.
/// Refusal must stop before the selected-field fallback can run.
#[test]
fn scalar_witness_bounds_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = unit_point(&policy);
        let witness = decided_ok(point.recursive_projective_point(&policy)).unwrap();
        let query = || witness.bounds_refined(0);
        for skip in 0..2 {
            assert_eq!(
                Point2::refuse_storage(skip, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(decided(query()), Aabb2::from_point(pt!(1, 1)));
        }
    }
}

/// Before projective caching, both the polynomial source and the
/// translated image need checked storage. A stationary zero offset
/// has no frame requirement. The regular offset uses the left normal.
#[test]
fn cold_translation_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let stationary = BezierAnalyticParallelPoint2::new(
            CubicBezier2::new(pt!(2, 0), pt!(2, 0), pt!(2, 0), pt!(2, 0))
                .parallel_left(Real::zero())
                .unwrap(),
            BezierParameter2::Exact(r!(1 / 2)),
            &policy,
        );
        for (source, expected) in [(unit_point(&policy), pt!(4, -1)), (stationary, pt!(5, -2))] {
            let point = source.translated(&r!(3), &r!(-2), &policy).unwrap();
            let query = || point.represented_point(&policy).unwrap();
            for skip in 0..2 {
                assert!(point.data.recursive_projective_point.get().is_none());
                assert_eq!(
                    Point2::refuse_storage(skip, query),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                assert_eq!(decided(query()), Some(expected.clone()));
            }
        }
    }
}
