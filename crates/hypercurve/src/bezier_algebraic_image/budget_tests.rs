//! Refinement and promotion budgets for lazy Bézier coordinates, root arithmetic and ordering.

use super::*;
use crate::{
    BezierParameterInterval, BezierParameterPolynomial, CurveCertainty, WorkBudget, WorkKind,
    evaluate_with_budget,
};

/// Evaluate the quadratic `(t + t², t)` at the root of `t³ + t = 1` in
/// `(2/3, 3/4]`. Deny the first promotion, compare a one-promotion retry
/// with an independently cached evaluation, then read with zero new work.
#[test]
fn coordinate_promotion_exhaustion_preserves_typed_failure_and_lazy_point_retries() {
    let fresh_parameter = || {
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(
                [-1, 1, 0, 1].into_iter().map(Real::from).collect(),
            )
            .unwrap(),
            BezierParameterInterval::try_new(r!(2 / 3), r!(3 / 4)).unwrap(),
        )
        .unwrap()
    };
    let curve = RationalBezier2::try_new(
        vec![
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(r!(1 / 2), r!(1 / 2)),
            Point2::new(Real::from(2), Real::one()),
        ],
        vec![Real::one(); 3],
    )
    .unwrap();

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        // The reference must not prepopulate the tested parameter's point cache.
        let parameter = fresh_parameter();
        let Classification::Decided(expected) = curve
            .point_at_algebraic_parameter(&fresh_parameter(), &policy)
            .unwrap()
        else {
            panic!("the cubic parameter's coordinate image must be constructible");
        };
        let source = RationalBezierAlgebraicPointImage2::from_parametric_source(
            curve.clone(),
            parameter.clone(),
            &policy,
        );
        // Request the scalar view through a circle while the point is
        // still cold. Denial must survive both layers before the budget
        // wrapper returns, and the retained image must remain reusable.
        use crate::bezier_offset::{
            BezierAlgebraicChordAxisDirection2, BezierAlgebraicCuspSemicircle2,
        };
        let anchor = crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(0, 0).into(),
            pt!(1, 0).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        );
        let circle = crate::test_support::decided_ok(
            BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
                source.clone().into(),
                anchor,
                Real::one(),
                false,
                &policy,
            ),
        )
        .unwrap();
        let cold = evaluate_with_budget(
            policy.predicate_policy(),
            WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            || {
                assert_eq!(
                    circle.exact_center(&policy).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            },
        );
        assert_eq!(
            cold.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        assert!(source.parametric_source().unwrap().resolved.get().is_none());

        let denied = evaluate_with_budget(
            policy.predicate_policy(),
            WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            || {
                assert_eq!(
                    curve
                        .point_at_algebraic_parameter(&parameter, &policy)
                        .unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted),
                );
                assert_eq!(
                    source.resolved(&policy),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
                for result in [
                    source.scalar_point_witness(&policy),
                    source.exact_native_point(&policy),
                ] {
                    assert_eq!(
                        result.unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                }
            },
        );
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        assert!(source.parametric_source().unwrap().resolved.get().is_none());

        let retry = evaluate_with_budget(
            policy.predicate_policy(),
            WorkBudget {
                refinements: 4096,
                promotions: 1,
            },
            || crate::test_support::decided(source.resolved(&policy)).cloned(),
        );
        assert_eq!(retry.usage.promotions, 1);
        let retry = retry.result.unwrap();
        assert_eq!(retry.certainty(), CurveCertainty::Certified);
        assert_eq!(retry.certified().unwrap().unwrap(), expected);

        let cached = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, || {
            crate::test_support::decided(source.resolved(&policy)).cloned()
        });
        assert_eq!(
            cached.result.unwrap().certified().unwrap().unwrap(),
            expected
        );
        assert_eq!(cached.usage.promotions, 0);
        assert_eq!(cached.usage.refinements, 0);
    }
}

/// Select the positive root of x²−q in (1, 2] for the fixture radicands 1 < q ≤ 4.
fn positive_quadratic_root(radicand: Real) -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation {
        polynomial_coefficients: vec![-radicand, Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: Real::one(),
            upper: Real::from(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap()
    }
}

/// The difference bracket of √2 and √3 in (1, 2] contains two conjugates.
/// One resultant promotion suffices to report that ambiguity under either policy.
#[test]
fn ambiguous_arithmetic_spends_one_promotion_in_either_policy() {
    let left = positive_quadratic_root(Real::from(2));
    let right = positive_quadratic_root(Real::from(3));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let budget = WorkBudget {
            promotions: 1,
            refinements: 32,
        };
        let outcome = evaluate_with_budget(policy.predicate_policy(), budget, || {
            arithmetic_algebraic_representations_with_policy(
                &left,
                Some(&right),
                AlgebraicRootArithmeticOp::Subtract,
                &policy,
            )
        });
        assert_eq!(outcome.usage.promotions, 1);
        let report = outcome
            .result
            .expect("one promotion covers the exact construction")
            .certified()
            .expect("no approximate decision was consumed");
        assert_eq!(report.status, AlgebraicRootArithmeticStatus::Undecided);
        assert!(report.exact_result.is_none() && report.result_representation.is_none());
    }
}

/// The positive roots of x²−2 and x²−(2+2⁻⁸⁰) share every default bisection.
/// The remaining difference bracket contains both signs, even after one promotion.
#[test]
fn close_root_comparison_spends_one_budget_in_either_policy() {
    let epsilon = (Real::one() / Real::from(1_u128 << 80)).unwrap();
    let left = positive_quadratic_root(Real::from(2));
    let right = positive_quadratic_root(Real::from(2) + epsilon);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let outcome = evaluate_with_budget(
            policy.predicate_policy(),
            WorkBudget {
                refinements: 32,
                promotions: 1,
            },
            || algebraic_coordinates_equal(&left, &right, &policy),
        );
        assert_eq!(
            outcome
                .result
                .expect("one solver pass fits")
                .certified()
                .unwrap(),
            Classification::Decided(None)
        );
        assert_eq!(outcome.usage.refinements, 32);
        assert_eq!(outcome.usage.promotions, 1);
    }
}

/// The selected root 1/2 exceeds zero. Refusing its common-root proof
/// must stop comparison before any alternate sign or approximate terminal.
#[test]
fn root_order_coordinate_refusal() {
    let half = crate::test_support::repeated_half_root();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            crate::policy::resolve_certified_value(&policy, |context| {
                compare_root_representation_to_real(&half, &Real::zero(), context)
            })
        };
        let stopped = crate::bezier_offset::refuse_comparison_row(query);
        assert_eq!(
            stopped.value,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(stopped.certainty, CurveCertainty::Certified);
        let denied = hypersolve::work_budget::with_budget(WorkBudget::ZERO, || {
            assert_eq!(
                query().value,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(
            crate::test_support::certified(query()),
            Classification::Decided(Ordering::Greater)
        );
    }
}
