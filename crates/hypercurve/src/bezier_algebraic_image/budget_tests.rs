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
        )
        .unwrap();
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
        )
        .unwrap();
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

/// The initial difference bracket for √2 and √3 contains two conjugates.
/// Hypersolve refines the operands after promotion. Eighteen bisections
/// suffice to isolate the negative difference on this schedule.
#[test]
fn overlapping_arithmetic_spends_one_promotion_in_either_policy() {
    let left = positive_quadratic_root(Real::from(2));
    let right = positive_quadratic_root(Real::from(3));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let subtract = || {
            arithmetic_algebraic_representations_with_policy(
                &left,
                Some(&right),
                AlgebraicRootArithmeticOp::Subtract,
                &policy,
            )
        };
        for refinements in [0, 17] {
            let denied = evaluate_with_budget(
                policy.predicate_policy(),
                WorkBudget {
                    promotions: 1,
                    refinements,
                },
                || {
                    let report = subtract();
                    assert_eq!(
                        report.status,
                        AlgebraicRootArithmeticStatus::BudgetExhausted
                    );
                    assert!(
                        report.result_representation.is_none() && report.exact_result.is_none()
                    );
                },
            );
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(denied.usage.refinements, refinements);
            assert_eq!(denied.usage.promotions, 1);
        }
        for refinements in [18, 32] {
            let outcome = evaluate_with_budget(
                policy.predicate_policy(),
                WorkBudget {
                    promotions: 1,
                    refinements,
                },
                subtract,
            );
            assert_eq!(outcome.usage.promotions, 1);
            assert_eq!(outcome.usage.refinements, 18);
            let report = outcome.result.unwrap().certified().unwrap();
            assert_eq!(
                report.status,
                AlgebraicRootArithmeticStatus::ComputedRepresentation
            );
            assert_eq!(report.operation, AlgebraicRootArithmeticOp::Subtract);
            assert!(report.exact_result.is_none());
            let root = report.result_representation.unwrap();
            assert!(root.has_valid_local_evidence());
            // Squaring z² = 5 − 2√6 gives the quartic. Only √2 − √3
            // lies in (−1,0), since the other negative root is −√2 − √3.
            assert_eq!(
                root.polynomial_coefficients,
                [r!(1), r!(0), r!(-10), r!(0), r!(1)]
            );
            assert_eq!(root.interval.lower, r!(-163 / 512));
            assert_eq!(root.interval.upper, r!(-81 / 256));
            let expected = r!(2).sqrt().unwrap() - r!(3).sqrt().unwrap();
            assert_eq!(
                compare_reals(&root.interval.lower, &expected, &policy),
                Some(Ordering::Less)
            );
            assert_eq!(
                compare_reals(&expected, &root.interval.upper, &policy),
                Some(Ordering::Less)
            );
        }
    }
}

/// The positive roots of x²−2 and x²−(2+2⁻⁸⁰) agree through the initial
/// bisections. Once the difference is promoted, 32 refinements no longer
/// cover the proof. The larger retry must separate these distinct roots.
#[test]
fn close_root_comparison_spends_one_budget_in_either_policy() {
    let epsilon = (Real::one() / Real::from(1_u128 << 80)).unwrap();
    let left = positive_quadratic_root(Real::from(2));
    let right = positive_quadratic_root(Real::from(2) + epsilon);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let compare = || algebraic_coordinates_equal(&left, &right, &policy);
        for refinements in [32, 289] {
            let denied = evaluate_with_budget(
                policy.predicate_policy(),
                WorkBudget {
                    refinements,
                    promotions: 1,
                },
                || {
                    assert_eq!(
                        compare(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    )
                },
            );
            let failure = denied.result.unwrap_err();
            assert_eq!(failure.kind(), WorkKind::RootRefinement);
            assert_eq!(failure.limit(), refinements as u64);
            assert_eq!(failure.used(), refinements as u64);
            assert_eq!(failure.requested(), 1);
            assert_eq!(denied.usage.refinements, refinements);
            assert_eq!(denied.usage.promotions, 1);
        }
        let retry = evaluate_with_budget(
            policy.predicate_policy(),
            WorkBudget {
                refinements: 290,
                promotions: 1,
            },
            compare,
        );
        assert_eq!(
            retry.result.unwrap().certified().unwrap(),
            Classification::Decided(Some(false))
        );
        assert_eq!(retry.usage.refinements, 290);
        assert_eq!(retry.usage.promotions, 1);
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

/// Refuse the actual coefficient allocation for the positive root of
/// 2t² − 1. A retry must preserve the full isolator and its equation.
#[test]
fn parameter_row_refusal_preserves_the_isolator() {
    let owner = crate::test_support::strict_parameter(vec![r!(-1), r!(0), r!(2)], r!(0), r!(1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let transfer = || certified_parameter_representation(&owner, &policy);
        let error = crate::bezier_offset::refuse_matching_row::<Real, _>(3, 0, transfer);
        assert_eq!(error.unwrap_err(), CurveError::StorageUnavailable);
        let root = transfer().unwrap();
        assert_eq!(root.polynomial_coefficients, [r!(-1), r!(0), r!(2)]);
        assert_eq!(
            (root.interval.lower.clone(), root.interval.upper.clone()),
            (r!(0), r!(1))
        );
        assert_eq!(root.interval.distinct_root_count, 1);
        assert_eq!(root.exact_point_witness(), None);
        assert_eq!(parameter_representation(&owner, &policy).unwrap(), root);
    }
}

/// A denied linear proof used to publish a valid interval with a missing
/// witness. Neither a cold lookup nor a cache hit can override denial.
#[test]
fn parameter_row_denial_preserves_linear_witness_state() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let owner = crate::test_support::strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1));
        let transfer = || certified_parameter_representation(&owner, &policy);
        for expected in [None, Some(r!(1 / 2))] {
            assert_eq!(owner.scalar(), expected.as_ref());
            crate::test_support::after_denial(|| {
                assert_eq!(
                    transfer().unwrap_err(),
                    CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::BudgetExhausted,
                    }
                );
            });
            assert_eq!(owner.scalar(), expected.as_ref());
            let root = transfer().unwrap();
            assert_eq!(root.exact_point_witness(), Some(&r!(1 / 2)));
            assert_eq!(root.polynomial_coefficients, [r!(-1), r!(2)]);
        }
    }
}

/// A cancellation during row allocation must stop publication even though
/// the allocation succeeds. The source is still available for exact retry.
#[test]
fn parameter_row_cancellation_stops_publication() {
    let owner = crate::test_support::sqrt_half_parameter();
    let token = crate::CancellationToken::new();
    let transfer = || certified_parameter_representation(&owner, &CurveContext::STRICT);
    let report = crate::evaluate_with_cancellable_budget(
        CurveContext::STRICT.predicate_policy(),
        WorkBudget::UNLIMITED,
        &token,
        || {
            let stopped = crate::storage::interrupt_workspace(3, 0, Some(token.clone()), transfer);
            assert_eq!(
                stopped.unwrap_err(),
                CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted,
                }
            );
        },
    );
    assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(
        transfer().unwrap().polynomial_coefficients,
        owner.polynomial().coefficients()
    );
}

/// A projected tangent at the positive root of 2t² − 1 keeps both
/// components together. Refusal or cancellation at the final owner
/// must release both projections and leave the parameter reusable.
#[test]
fn tangent_storage_owner() {
    let parameter = crate::test_support::sqrt_half_parameter();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let build = || {
            rational_tangent_image_from_power_basis(
                &parameter,
                vec![r!(0), r!(1)],
                vec![r!(1)],
                vec![r!(1)],
                &policy,
            )
        };
        let interrupt = |token| {
            crate::storage::interrupt_owner::<RationalBezierAlgebraicTangentImageData, _>(
                0, token, build,
            )
        };
        assert_eq!(interrupt(None).unwrap_err(), CurveError::StorageUnavailable);
        let token = crate::CancellationToken::new();
        let report = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            WorkBudget::UNLIMITED,
            &token,
            || {
                assert_eq!(
                    interrupt(Some(token.clone())).unwrap_err(),
                    CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::BudgetExhausted
                    }
                );
            },
        );
        assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
        let image = crate::test_support::decided_ok(build());
        assert_eq!(image.status(), BezierAlgebraicImageStatus::Transformed);
        assert_eq!(
            image.parameter().polynomial_coefficients,
            [r!(-1), r!(0), r!(2)]
        );
        assert_eq!(
            image.coordinate_polynomials(),
            (&[r!(0), r!(1)][..], &[r!(1)][..], &[r!(1)][..])
        );
        assert_eq!(image.clone(), image);
        assert_eq!(crate::test_support::decided_ok(build()), image);
    }
}

/// At the scalar root 1/2 the derivative (t, 1) scaled by −2
/// must reach the checked point owner and retry as (−1, −2).
#[test]
fn tangent_storage_scalar_pair() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parameter = crate::test_support::strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1));
        let image = crate::test_support::decided_ok(rational_tangent_image_from_power_basis(
            &parameter,
            vec![r!(0), r!(1)],
            vec![r!(1)],
            vec![r!(1)],
            &policy,
        ));
        let scale = r!(-2);
        let project = || image.coordinate_image(&scale, &policy);
        assert_eq!(
            Point2::refuse_storage(0, project).unwrap_err(),
            CurveError::StorageUnavailable
        );
        let point = crate::test_support::decided_ok(project());
        crate::test_support::assert_same_point(
            &point,
            &Point2::from_values(-1, -2).into(),
            &policy,
        );
    }
}
