//! Exact factor progress and retryable work limits in analytic parallel component selection.

use super::*;
use crate::{WorkBudget, WorkKind, evaluate_with_budget};

/// Give the test 4,096 refinements and an independently limited number of promotions.
fn allowance(promotions: usize) -> WorkBudget {
    WorkBudget {
        refinements: 4096,
        promotions,
    }
}

/// Lift the ragged integer rows into ascending bivariate power coefficients.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|r| r.iter().copied().map(Real::from).collect())
            .collect(),
    )
}

/// A padded constant boundary cannot divide a linear zero set into two proper components.
#[test]
fn selector_skips_padded_unit_factor() {
    let unit = polynomial(&[&[1, 0]]);
    let x = polynomial(&[&[], &[1]]);
    let padded_x = bivariate_multiply(&x, &unit);
    for axis in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        assert_eq!(
            split_parameter_component_at_selector_boundary(
                &padded_x,
                std::slice::from_ref(&unit),
                axis,
                CurveIntersectionResultantConfig::default(),
            ),
            Classification::Decided(None)
        );
    }
}

/// Recover the common parabola factor in either axis order after a denied algebraic promotion.
#[test]
fn selector_splits_and_branch_factor_removal_preserve_resource_failure_and_exact_retry() {
    let shared = polynomial(&[&[0, 0, 1], &[-1]]);
    let first = polynomial(&[&[1, 1], &[1]]);
    let second = polynomial(&[&[3, 1], &[2]]);
    let component = bivariate_multiply(&shared, &first);
    let branch = bivariate_multiply(&shared, &second);
    let config = CurveIntersectionResultantConfig {
        max_resultant_degree: 0,
        ..Default::default()
    };
    for axis in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let split = || {
            split_parameter_component_at_selector_boundary(
                &component,
                std::slice::from_ref(&branch),
                axis,
                config,
            )
        };
        let remove = || {
            remove_implicit_parameter_component_zero_branch_factors(
                &component, &branch, axis, config,
            )
        };
        let expected_split = split();
        let expected_remove = remove();
        assert!(matches!(expected_split, Classification::Decided(Some(_))));
        assert!(matches!(expected_remove, Classification::Decided(Some(_))));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let denied = evaluate_with_budget(policy.predicate_policy(), allowance(0), || {
                assert_eq!(
                    split(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(
                denied.result.unwrap_err().kind(),
                WorkKind::AlgebraicPromotion
            );
            let denied = evaluate_with_budget(policy.predicate_policy(), allowance(0), || {
                assert_eq!(
                    remove(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(
                denied.result.unwrap_err().kind(),
                WorkKind::AlgebraicPromotion
            );
            let retry = evaluate_with_budget(policy.predicate_policy(), allowance(32), || {
                (split(), remove())
            });
            assert_eq!(
                retry.result.unwrap().certified().unwrap(),
                (expected_split.clone(), expected_remove.clone())
            );
            let direct = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, || {
                split_parameter_component_at_selector_boundary(
                    &component,
                    std::slice::from_ref(&shared),
                    axis,
                    config,
                )
            });
            assert!(matches!(
                direct.result.unwrap().certified().unwrap(),
                Classification::Decided(Some(_))
            ));
            assert_eq!(direct.usage, Default::default());
        }
    }
}

/// Exhaust successive promotion allowances during repeated-factor removal and require the full retry result.
#[test]
fn multiplicity_reduction_does_not_publish_a_partially_reduced_component() {
    let quadratic = polynomial(&[&[0, 0, 1], &[-1]]);
    let linear = polynomial(&[&[1, 1], &[1]]);
    let repeated = bivariate_multiply(
        &bivariate_multiply(&quadratic, &quadratic),
        &bivariate_multiply(&bivariate_multiply(&linear, &linear), &linear),
    );
    let config = CurveIntersectionResultantConfig::default();
    for axis in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let reduce = || reduce_implicit_parameter_component_multiplicity(&repeated, axis, config);
        let expected = reduce();
        assert!(matches!(expected, Classification::Decided(Some(_))));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for units in 0..2 {
                let denied =
                    evaluate_with_budget(policy.predicate_policy(), allowance(units), || {
                        assert_eq!(
                            reduce(),
                            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                        )
                    });
                assert_eq!(
                    denied.result.unwrap_err().used(),
                    u64::try_from(units).unwrap()
                );
            }
            let retry = evaluate_with_budget(policy.predicate_policy(), allowance(32), reduce);
            assert_eq!(retry.result.unwrap().certified().unwrap(), expected);
        }
    }
}

/// Exercise component discovery, saturation and fallback after their promotion allowance is spent.
#[test]
fn parallel_source_components_and_candidate_saturation_keep_exhaustion_typed() {
    let factor = polynomial(&[&[-2], &[1]]);
    let equations = [
        bivariate_multiply(&factor, &polynomial(&[&[0, 1], &[-1]])),
        bivariate_multiply(&factor, &polynomial(&[&[1, 1]])),
    ];
    let config = CurveIntersectionResultantConfig::default();
    let source = || parallel_source_parameter_components_from_equations(equations.clone(), config);
    let expected = source();
    assert!(matches!(expected, Classification::Decided(ref components) if !components.is_empty()));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let denied = evaluate_with_budget(policy.predicate_policy(), allowance(1), || {
            assert_eq!(
                source(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(denied.result.unwrap_err().used(), 1);
        let retry = evaluate_with_budget(policy.predicate_policy(), allowance(16), source);
        assert_eq!(retry.result.unwrap().certified().unwrap(), expected);
        let denied = evaluate_with_budget(policy.predicate_policy(), allowance(0), || {
            assert!(matches!(
                parallel_intersection_candidate_system(
                    equations.clone(),
                    CurveIntersectionCandidates2::DegenerateResultant,
                    &policy
                )
                .unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert!(denied.result.is_err());
        let denied = evaluate_with_budget(policy.predicate_policy(), allowance(0), || {
            assert!(matches!(
                parameter_component_system(&equations, &polynomial(&[&[1]]), &policy, config)
                    .unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert!(denied.result.is_err());
        assert!(matches!(
            certify_regular_implicit_parameter_component_fallback(
                &factor,
                &factor,
                CurveResultantParameter::First,
                &policy,
                config,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted),
            )
            .unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        ));
    }
}

/// Recover a certified positive product sign after normalization is denied its first promotion.
#[test]
fn trivariate_factor_sign_propagates_normalization_exhaustion_before_policy_fallback() {
    let first = [polynomial(&[&[1, 1], &[1]]), polynomial(&[&[1], &[1]])];
    let second = [polynomial(&[&[2, 3], &[2]]), polynomial(&[&[2, 1]])];
    let product = TrivariatePolynomial::multiply(
        &trivariate_from_axis_bivariate_coefficients(&first, 0, [1, 2]).unwrap(),
        &trivariate_from_axis_bivariate_coefficients(&second, 0, [1, 2]).unwrap(),
    )
    .unwrap();
    let parameter = BezierParameter2::Exact(r!(1 / 4));
    let sign =
        || trivariate_bounded_factor_sign(&product, &parameter, &parameter, &parameter).unwrap();
    let expected = sign();
    assert_eq!(expected, Classification::Decided(Some(RealSign::Positive)));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let denied = evaluate_with_budget(policy.predicate_policy(), allowance(0), || {
            assert_eq!(
                sign(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let retry = evaluate_with_budget(policy.predicate_policy(), allowance(32), sign);
        assert_eq!(retry.result.unwrap().certified().unwrap(), expected);
    }
}

/// At the selected root t=1/2 the entire vertical fiber vanishes. Learning
/// the exact midpoint during refinement must keep this fiber in the root search.
#[test]
fn strict_fiber_sign_never_excludes_an_identically_zero_fiber() {
    let incidence = polynomial(&[&[-1, -1], &[], &[4, 4]]);
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![(-1).into(), 0.into(), 4.into()])
                .unwrap(),
            BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
        )
        .unwrap();
        assert_eq!(
            bivariate_fiber_has_strict_sign_certificate(&incidence, &root, &range, &policy)
                .unwrap(),
            Classification::Decided(false)
        );
        assert!(matches!(
            selected_fiber_parameters(
                &incidence,
                &BezierParameter2::Algebraic(root),
                &range,
                &policy
            )
            .unwrap(),
            Classification::Decided(BezierAlgebraicFiberProjection2::IdenticallyZero)
        ));
    }
}

/// Preserve work denial before and during a fiber proof. Fresh scopes can certify
/// either strict sign, while a root at the closed range endpoint prevents exclusion.
#[test]
fn fiber_exclusion_preserves_denial_and_retries() {
    use hypersolve::work_budget::{consume, with_budget};
    let positive = polynomial(&[&[1, 1]]);
    let needs_refinement = polynomial(&[&[-1], &[2]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![(-1).into(), 0.into(), 2.into()])
                .unwrap(),
            BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
        )
        .unwrap();
        let range = CurveParameterRange2::unit();
        let excludes = |query: &BivariatePolynomial| {
            bivariate_fiber_has_strict_sign_certificate(query, &root, &range, &policy).unwrap()
        };
        for prior_denial in [true, false] {
            let query = if prior_denial {
                &positive
            } else {
                &needs_refinement
            };
            let denied = with_budget(
                WorkBudget {
                    refinements: 0,
                    promotions: usize::MAX,
                },
                || {
                    if prior_denial {
                        consume(WorkKind::RootRefinement, 1).unwrap_err();
                    }
                    assert_eq!(
                        excludes(query),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(excludes(query), Classification::Decided(true));
        }
        assert_eq!(
            excludes(&polynomial(&[&[-1, -1]])),
            Classification::Decided(true)
        );
        assert_eq!(
            excludes(&polynomial(&[&[0, 1]])),
            Classification::Decided(false)
        );
    }
}

/// A selector that vanishes along its component normally selects nothing. A
/// failed cell-storage allocation must reach the caller before that shortcut.
#[test]
fn implicit_component_fallback_preserves_storage_denial() {
    let component = polynomial(&[&[], &[1]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for axis in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let certify = |initial| {
                certify_regular_implicit_parameter_component_fallback(
                    &component,
                    &component,
                    axis,
                    &policy,
                    Default::default(),
                    initial,
                )
                .unwrap()
            };
            assert!(matches!(
                certify(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                )),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            let Classification::Decided(Some(evidence)) = certify(Classification::Decided(None))
            else {
                panic!("the strictly positive selector has no selected points on its zero set")
            };
            assert!(evidence.overlaps.is_empty());
            assert!(evidence.component_overlaps.is_empty());
            assert!(evidence.component_pairs.is_empty());
            assert_eq!(evidence.selected_component_pair_count, 0);
        }
    }
}
