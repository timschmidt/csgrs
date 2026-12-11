//! Refinement and promotion budgets for lazy Bézier coordinates, root arithmetic and ordering.

use super::*;
use crate::{
    BezierParameterInterval, BezierParameterPolynomial, CurveCertainty, WorkBudget, WorkKind,
    evaluate_with_budget,
};

/// Form an exact coordinate or isolation bound with a nonzero integer denominator.
fn fraction(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Deny the initial promotion, recover the reference image with one promotion, then read the
/// cached point with both work counters at zero.
#[test]
fn coordinate_promotion_exhaustion_preserves_typed_failure_and_lazy_point_retries() {
    let fresh_parameter = || {
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(
                [-1, 1, 0, 1].into_iter().map(Real::from).collect(),
            )
            .unwrap(),
            BezierParameterInterval::try_new(fraction(2, 3), fraction(3, 4)).unwrap(),
        )
        .unwrap()
    };
    let curve = RationalBezier2::try_new(
        vec![
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(fraction(1, 2), fraction(1, 2)),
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
                assert!(source.resolved(&policy).is_none());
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
            || source.resolved(&policy).cloned(),
        );
        assert_eq!(retry.usage.promotions, 1);
        let retry = retry.result.unwrap();
        assert_eq!(retry.certainty(), CurveCertainty::Certified);
        assert_eq!(retry.certified().unwrap().unwrap(), expected);

        let cached = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, || {
            source.resolved(&policy).cloned()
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
        ..AlgebraicRootRepresentation::from_exact_value(&Real::one())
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
            || compare_algebraic_representations_with_policy(&left, &right, &policy),
        );
        assert_eq!(
            outcome
                .result
                .expect("one solver pass fits")
                .certified()
                .unwrap(),
            None
        );
        assert_eq!(outcome.usage.refinements, 32);
        assert_eq!(outcome.usage.promotions, 1);
    }
}
