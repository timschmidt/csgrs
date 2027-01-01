//! Exact factor progress and retryable work limits in analytic parallel component selection.

use super::rational_graph::RationalParameterComponentBoundary;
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
        &trivariate_from_axis_bivariate_coefficients(&first, 0, [1, 2])
            .unwrap()
            .unwrap(),
        &trivariate_from_axis_bivariate_coefficients(&second, 0, [1, 2])
            .unwrap()
            .unwrap(),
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
            assert!(evidence.selected_pairs.is_empty() && evidence.excluded_pairs.is_empty());
            assert_eq!(evidence.selected_pairs.len(), 0);
        }
    }
}

/// A spent scope cannot publish a declined chart or a certified graph. A fresh
/// scope certifies the line u=(1+t)/4 across the full retained interval.
#[test]
fn implicit_chart_preserves_denial_before_graph_or_cell_shortcuts() {
    use hypersolve::work_budget::{consume, with_budget};
    let vertical = polynomial(&[&[], &[1]]);
    let graph = polynomial(&[&[-1, 4], &[-1]]);
    let positive = polynomial(&[&[1]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let certify = |component| {
            certify_implicit_parameter_component_once(
                component,
                &positive,
                CurveResultantParameter::First,
                &policy,
                Default::default(),
            )
            .unwrap()
        };
        for component in [&vertical, &graph] {
            let denied = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                assert!(matches!(
                    certify(component),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        }
        assert!(matches!(certify(&vertical), Classification::Decided(None)));
        let Classification::Decided(Some(evidence)) = certify(&graph) else {
            panic!("regular graph was not certified");
        };
        let [overlap] = evidence.overlaps.as_slice() else {
            panic!("expected one closed overlap");
        };
        assert!(overlap.includes_start() && overlap.includes_end());
        for (actual, expected) in [
            (overlap.first_range().start(), Real::zero()),
            (overlap.first_range().end(), Real::one()),
            (overlap.second_range().start(), r!(1 / 4)),
            (overlap.second_range().end(), r!(1 / 2)),
        ] {
            assert_eq!(
                actual
                    .cmp_by_refinement_with_policy(&BezierParameter2::Exact(expected), &policy)
                    .unwrap(),
                Classification::Decided(std::cmp::Ordering::Equal)
            );
        }
    }
}

/// Remove the component where the selector is zero. A constant negative
/// selector also selects nothing, but has no polynomial factor to strip.
#[test]
fn zero_selector_factor_reduction_preserves_nonzero_branches() {
    let diagonal = polynomial(&[&[0, 1], &[-1]]);
    let other = polynomial(&[&[-1, 1], &[1]]);
    let component = bivariate_multiply(&diagonal, &other);
    for axis in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let remove = |selector: &BivariatePolynomial| {
            remove_implicit_parameter_component_zero_branch_factors(
                &component,
                selector,
                axis,
                Default::default(),
            )
        };
        for sign in [-1, 1] {
            let constant = polynomial(&[&[sign]]);
            assert_eq!(remove(&constant), Classification::Decided(None));
            let selector = bivariate_multiply(&constant, &diagonal);
            let Classification::Decided(Some(remaining)) = remove(&selector) else {
                panic!("missing exact common-factor quotient");
            };
            assert!(remaining.exact_quotient(&other).is_decided());
            assert!(other.exact_quotient(&remaining).is_decided());
        }
        let Classification::Decided(Some(unit)) = remove(&component) else {
            panic!("selector vanishes on the entire component");
        };
        assert_eq!(unit, polynomial(&[&[1]]));
    }
}

/// Distinct roots of 3u²−1 and 2u²−1 start with overlapping isolators.
/// Losing the first subdivision must terminate neighborhood isolation.
#[test]
fn event_neighborhoods_stop_at_a_denied_bisection_and_retry() {
    let support = bivariate_multiply(&polynomial(&[&[-1, 0, 3]]), &polynomial(&[&[-1, 0, 2]]));
    let retained = BezierParameter2::Exact(Real::zero());
    let fiber = ImplicitParameterComponentFiber {
        retained_parameter: retained.clone(),
        events: [3, 2]
            .into_iter()
            .map(|factor| {
                let root = BezierAlgebraicParameter2::try_isolate(
                    BezierParameterPolynomial::try_new_power_basis(vec![
                        (-1).into(),
                        0.into(),
                        factor.into(),
                    ])
                    .unwrap(),
                    BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
                )
                .unwrap();
                ImplicitParameterComponentEvent {
                    point: ParameterComponentPoint {
                        retained_parameter: retained.clone(),
                        lifted_parameter: BezierParameter2::Algebraic(root),
                    },
                    domain_boundary: true,
                    singular: false,
                    selection_boundary: false,
                }
            })
            .collect(),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let limited = WorkBudget {
            refinements: 0,
            promotions: usize::MAX,
        };
        let isolate = || implicit_parameter_event_neighborhoods(&support, &fiber, &policy).unwrap();
        let limited_step = hypersolve::work_budget::with_budget(limited, || {
            let Classification::Decided(Some(mut bracket)) = implicit_parameter_event_neighborhood(
                &fiber.events[0].point.lifted_parameter,
                &policy,
            )
            .unwrap() else {
                panic!("expected a valid isolator");
            };
            assert!(matches!(
                refine_implicit_parameter_event_neighborhood(&mut bracket, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(
            limited_step.result.unwrap_err().kind(),
            WorkKind::RootRefinement
        );
        let denied = hypersolve::work_budget::with_budget(limited, || {
            assert!(matches!(
                isolate(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let Classification::Decided(Some(brackets)) = isolate() else {
            panic!("fresh scope must isolate both roots");
        };
        let [left, right] = brackets.as_slice() else {
            panic!("expected two event roots");
        };
        assert_eq!(
            compare_reals(&left.upper, &right.lower, &policy),
            Some(std::cmp::Ordering::Less)
        );
        for (bracket, factor) in [(left, 3), (right, 2)] {
            for (bound, sign) in [
                (&bracket.lower, RealSign::Negative),
                (&bracket.upper, RealSign::Positive),
            ] {
                assert_eq!(
                    real_sign(&(Real::from(factor) * bound * bound - Real::one()), &policy),
                    Some(sign)
                );
            }
        }
    }
}

/// The event at one half needs one subdivision on each side. If its first
/// closed bracket contains no component root, later subdivisions cannot help.
#[test]
fn exact_event_bracket_counts_both_subdivisions_and_declines_a_rootless_window() {
    let retained = BezierParameter2::Exact(Real::zero());
    let fiber = ImplicitParameterComponentFiber {
        retained_parameter: retained.clone(),
        events: vec![ImplicitParameterComponentEvent {
            point: ParameterComponentPoint {
                retained_parameter: retained,
                lifted_parameter: BezierParameter2::Exact(r!(1 / 2)),
            },
            domain_boundary: true,
            singular: false,
            selection_boundary: false,
        }],
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = |component: &BivariatePolynomial, limit| {
            hypersolve::work_budget::with_budget(
                WorkBudget {
                    refinements: limit,
                    promotions: usize::MAX,
                },
                || implicit_parameter_event_neighborhoods(component, &fiber, &policy).unwrap(),
            )
        };
        let midpoint = polynomial(&[&[-1, 2]]);
        for units in 0..2 {
            let result = run(&midpoint, units);
            let Err(error) = result.result else {
                panic!("an exact bound was narrowed without its subdivision");
            };
            assert_eq!(error.kind(), WorkKind::RootRefinement);
            assert_eq!(error.used(), units as u64);
        }
        let step = hypersolve::work_budget::with_budget(
            WorkBudget {
                refinements: 2,
                promotions: 0,
            },
            || {
                let Classification::Decided(Some(mut bracket)) =
                    implicit_parameter_event_neighborhood(
                        &fiber.events[0].point.lifted_parameter,
                        &policy,
                    )
                    .unwrap()
                else {
                    panic!("expected the initial bracket");
                };
                assert_eq!(
                    refine_implicit_parameter_event_neighborhood(&mut bracket, &policy).unwrap(),
                    Classification::Decided(true)
                );
                (bracket.lower, bracket.upper)
            },
        );
        assert_eq!(step.result.unwrap(), (r!(1 / 4), r!(3 / 4)));
        // Counting the roots of the specialized polynomial has its own charges.
        let Classification::Decided(Some(brackets)) = run(&midpoint, 64).result.unwrap() else {
            panic!("expected the midpoint bracket");
        };
        assert_eq!(brackets[0].lower, r!(1 / 4));
        assert_eq!(brackets[0].upper, r!(3 / 4));
        assert!(matches!(
            run(&polynomial(&[&[1]]), 2).result.unwrap(),
            Classification::Decided(None)
        ));
    }
}

/// Optional rank recovery on u=t² cannot publish an overlap after denial.
/// The positive unit-square branch has rank zero in both interior fibers.
#[test]
fn overlap_rank_evidence_preserves_work_denial_and_both_ranks_on_retry() {
    use hypersolve::work_budget::{consume, with_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let graph = nonlinear_parameter_component_overlap_for_test(&policy);
        let replay = |witness: &BezierParallelIntersectionParameterPair2| {
            let draft = ParameterComponentOverlapDraft2 {
                overlap: graph.overlap.clone(),
                witness: witness.clone(),
            };
            parameter_component_evidence_from_drafts(
                vec![draft],
                &graph.support,
                vec![],
                vec![],
                &policy,
            )
            .unwrap()
        };
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(matches!(
                replay(&graph.witness),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let exact = BezierParallelIntersectionParameterPair2 {
            parallel_parameter: BezierParameter2::Exact(r!(1 / 2)),
            other_parameter: BezierParameter2::Exact(r!(1 / 4)),
        };
        for (witness, expected_ranks) in
            [(&graph.witness, graph.fiber_root_ranks), (&exact, [0, 0])]
        {
            let Classification::Decided(evidence) = replay(witness) else {
                panic!("fresh scope must publish the selected parabola");
            };
            let [overlap] = evidence.component_overlaps.as_slice() else {
                panic!("expected one branch");
            };
            assert_eq!(overlap.fiber_root_ranks, expected_ranks);
            assert_eq!(overlap.overlap, graph.overlap);
            assert_eq!(&overlap.witness, witness);
        }
    }
}

/// On the fiber at t=1/√2, the distinct unit roots are zero, t and one.
/// The repeated lifted root t has rank one even when supplied as a radical scalar.
#[test]
fn algebraic_fiber_ranks_a_represented_irrational_lifted_value() {
    let retained = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![(-1).into(), 0.into(), 2.into()])
                .unwrap(),
            BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
        )
        .unwrap(),
    );
    let diagonal = polynomial(&[&[0, 1], &[-1]]);
    let support = bivariate_multiply(
        &bivariate_multiply(&diagonal, &diagonal),
        &polynomial(&[&[0, -1, 1]]),
    );
    let value = r!(1 / 2).sqrt().unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (lifted, expected) in [(Real::zero(), 0), (value.clone(), 1), (Real::one(), 2)] {
            let pair = BezierParallelIntersectionParameterPair2 {
                parallel_parameter: retained.clone(),
                other_parameter: BezierParameter2::Exact(lifted),
            };
            assert_eq!(
                parameter_component_point_root_rank(&support, &pair, 3, &policy).unwrap(),
                Classification::Decided(Some(expected))
            );
        }
        // 181² = 32761 < 32768 = 256²/2. The extra root is below the
        // positive diagonal root and lies inside its first coarse bracket.
        let close = bivariate_multiply(&support, &polynomial(&[&[-181, 256]]));
        for lifted in [BezierParameter2::Exact(value.clone()), retained.clone()] {
            let pair = BezierParallelIntersectionParameterPair2 {
                parallel_parameter: retained.clone(),
                other_parameter: lifted,
            };
            let rank = || parameter_component_point_root_rank(&close, &pair, 4, &policy).unwrap();
            let denied = hypersolve::work_budget::with_budget(
                WorkBudget {
                    refinements: 0,
                    promotions: usize::MAX,
                },
                || {
                    assert_eq!(
                        rank(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(rank(), Classification::Decided(Some(2)));
        }
    }
}

/// On u=t a sample half a unit away crosses the event bracket, a quarter
/// touches its edge, and an eighth is inside. Both sample moves consume work.
#[test]
fn side_sample_retries_charge_subdivisions_on_either_side_of_an_event() {
    use hypersolve::work_budget::with_budget;
    let diagonal = polynomial(&[&[0, 1], &[-1]]);
    let exact = |x: Real| BezierParameter2::Exact(x);
    let fibers = [Real::zero(), Real::one()].map(|coordinate| ImplicitParameterComponentFiber {
        retained_parameter: exact(coordinate.clone()),
        events: vec![ImplicitParameterComponentEvent {
            point: ParameterComponentPoint {
                retained_parameter: exact(coordinate.clone()),
                lifted_parameter: exact(coordinate),
            },
            domain_boundary: true,
            singular: false,
            selection_boundary: false,
        }],
    });
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (i, lower, upper, edge, inside) in [
            (0, Real::zero(), r!(1 / 4), r!(1 / 4), r!(1 / 8)),
            (1, r!(3 / 4), Real::one(), r!(3 / 4), r!(7 / 8)),
        ] {
            let parameter = &fibers[i].retained_parameter;
            let window = [ImplicitParameterEventNeighborhood {
                parameter: parameter.clone(),
                lower,
                upper,
            }];
            let checks = with_budget(WorkBudget::UNLIMITED, || {
                for (j, sample) in [r!(1 / 2), edge, inside.clone()].into_iter().enumerate() {
                    let side = implicit_parameter_fiber_side(
                        &diagonal, parameter, &sample, &window, &policy,
                    )
                    .unwrap();
                    if j < 2 {
                        assert!(matches!(
                            side,
                            Classification::Decided(ImplicitParameterFiberSideAttempt::Retry)
                        ));
                    } else {
                        assert!(matches!(
                            side,
                            Classification::Decided(ImplicitParameterFiberSideAttempt::Certified(
                                _
                            ))
                        ));
                    }
                }
            });
            checks.result.unwrap();
            let limit = checks.usage.refinements + 2;
            let run = |units| {
                with_budget(
                    WorkBudget {
                        refinements: units,
                        promotions: usize::MAX,
                    },
                    || {
                        implicit_parameter_fiber_incidence(&diagonal, &fibers, i, &window, &policy)
                            .unwrap()
                    },
                )
            };
            let retry = run(limit);
            let Classification::Decided(Some(incidence)) = retry.result.unwrap() else {
                panic!("missing side incidence");
            };
            let side = if i == 0 {
                assert!(incidence.left.is_none());
                incidence.right.unwrap()
            } else {
                assert!(incidence.right.is_none());
                incidence.left.unwrap()
            };
            assert_eq!(side.sample, inside);
            assert_eq!(side.event_ranks, [vec![0]]);
            assert!(side.gap_ranks.iter().all(Vec::is_empty));
            assert_eq!(retry.usage.refinements, limit);
            let denied = run(limit - 1);
            let Err(error) = denied.result else {
                panic!("side subdivision escaped its work limit");
            };
            assert_eq!(error.kind(), WorkKind::RootRefinement);
        }
    }
}

/// A spent scope cannot publish an empty projection via a constant equation or
/// Bernstein exclusion. Fresh queries must distinguish emptiness, an isolated
/// crossing at (1/2, 1/2), and a degenerate projection on coincident diagonals.
#[test]
fn unit_square_queries_preserve_denial_before_exclusion_and_retry() {
    use hypersolve::work_budget::{consume, with_budget};

    let positive = polynomial(&[&[1]]);
    let diagonal = polynomial(&[&[0, 1], &[-1]]);
    let vertical = polynomial(&[&[-1], &[2]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let project = || {
            project_parallel_intersection_system(
                &diagonal,
                &positive,
                [CurveParameterDomain2::new(&CurveParameterRange2::unit(), None); 2],
                &policy,
            )
            .unwrap()
        };
        let exists = |equation| {
            bivariate_system_has_unit_square_solution(
                &diagonal,
                equation,
                &policy,
                Default::default(),
            )
            .unwrap()
        };
        let degenerate = |equation| {
            bivariate_unit_square_projection_is_degenerate(&diagonal, equation, &policy).unwrap()
        };
        let pairs = |equation| {
            bivariate_system_unit_square_solution_pairs(
                &diagonal,
                equation,
                &policy,
                Default::default(),
            )
            .unwrap()
        };
        let denied = with_budget(allowance(0), || {
            consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
            assert!(matches!(
                project(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert_eq!(
                exists(&positive),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                degenerate(&positive),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                pairs(&positive),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        // Zero allowance can still finish a strictly signed constant without
        // asking for any work. Only an actual refusal makes the scope exhausted.
        with_budget(
            WorkBudget {
                refinements: 0,
                promotions: 0,
            },
            || {
                assert!(matches!(
                    project(),
                    Classification::Decided(CurveIntersectionCandidates2::NoIntersection)
                ));
                assert_eq!(exists(&positive), Classification::Decided(false));
                assert_eq!(pairs(&positive), Classification::Decided(Vec::new()));
                assert_eq!(degenerate(&positive), Classification::Decided(false));
            },
        )
        .result
        .unwrap();
        // 16(t − 1/2)² + 16(u − 1/2)² + 1 has no real zero.
        // Identical equations still have a common factor over the polynomial ring.
        let no_real_roots = polynomial(&[&[9, -16, 16], &[-16], &[16]]);
        assert_eq!(
            bivariate_unit_square_projection_is_degenerate(&no_real_roots, &no_real_roots, &policy)
                .unwrap(),
            Classification::Decided(true)
        );
        assert_eq!(degenerate(&diagonal), Classification::Decided(true));
        assert_eq!(degenerate(&vertical), Classification::Decided(false));
        assert_eq!(exists(&vertical), Classification::Decided(true));
        let Classification::Decided(roots) = pairs(&vertical) else {
            panic!("missing isolated pair");
        };
        let [root] = roots.as_slice() else {
            panic!("expected one crossing");
        };
        for value in [&root.parallel_parameter, &root.other_parameter] {
            assert_eq!(
                value
                    .cmp_by_refinement_with_policy(&BezierParameter2::Exact(r!(1 / 2)), &policy)
                    .unwrap(),
                Classification::Decided(std::cmp::Ordering::Equal)
            );
        }
    }
}

/// The graph u = −(2t−1)²/(1+t) touches the closed square only at (1/2, 0).
/// An exhausted scope cannot decline a mismatched equation as an ordinary
/// chart miss. Refuse the isolated point and then the authored pair. A fresh
/// retry keeps the correct partition and the point in authored axis order.
#[test]
fn rational_component_certification_preserves_denial_and_the_isolated_event() {
    use hypersolve::work_budget::{consume, with_budget};
    let map = CurveIntersectionParameterLiftMap {
        cofactor_row: 0,
        numerator_coefficients: vec![(-1).into(), 4.into(), (-4).into()],
        denominator_coefficients: vec![1.into(), 1.into()],
    };
    let positive = polynomial(&[&[1]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for axis in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let support = rational_parameter_component_support(
                axis,
                &map.numerator_coefficients,
                &map.denominator_coefficients,
            )
            .unwrap()
            .unwrap();
            let mismatched = [support.clone(), positive.clone()];
            let certify = |equations, selector| {
                certify_rational_parameter_component_map(equations, selector, axis, &map, &policy)
                    .unwrap()
            };
            let denied = with_budget(allowance(0), || {
                consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
                assert!(matches!(
                    certify(&mismatched, &positive),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            });
            assert_eq!(
                denied.result.unwrap_err().kind(),
                WorkKind::AlgebraicPromotion
            );
            assert!(matches!(
                certify(&mismatched, &positive),
                Classification::Decided(None)
            ));
            let equations = [support.clone(), support];
            let zero = polynomial(&[&[0]]);
            for (selector, selected) in [(&positive, true), (&zero, false)] {
                let run = || certify(&equations, selector);
                for denied in [
                    crate::storage::interrupt_growth::<ParameterComponentPoint, _>(0, None, run),
                    crate::storage::interrupt_growth::<BezierParallelIntersectionParameterPair2, _>(
                        0, None, run,
                    ),
                ] {
                    assert!(matches!(
                        denied,
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                    ));
                }
                let Classification::Decided(Some(evidence)) = run() else {
                    panic!("the isolated graph touch must be classified");
                };
                assert!(evidence.overlaps.is_empty());
                assert_eq!(evidence.selected_pairs.len(), usize::from(selected));
                assert_eq!(evidence.excluded_pairs.len(), usize::from(!selected));
                let [pair] = (if selected {
                    &evidence.selected_pairs
                } else {
                    &evidence.excluded_pairs
                })
                .as_slice() else {
                    panic!("expected one event");
                };
                let (t, u) = if axis == CurveResultantParameter::First {
                    (&pair.parallel_parameter, &pair.other_parameter)
                } else {
                    (&pair.other_parameter, &pair.parallel_parameter)
                };
                assert_eq!(t.scalar(), Some(&r!(1 / 2)));
                assert_eq!(u.scalar(), Some(&Real::zero()));
            }
        }
    }
}

/// Select 1/√3 and 1/√2 separately on (0, 1) so ordering starts with overlapping bounds.
fn overlapping_quadratic_roots() -> [BezierParameter2; 2] {
    [3, 2].map(|factor| {
        let polynomial = BezierParameterPolynomial::try_new_power_basis(vec![
            (-1).into(),
            0.into(),
            factor.into(),
        ])
        .unwrap();
        let interval = BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap();
        BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(polynomial, interval).unwrap(),
        )
    })
}

/// The off-diagonal self-contact filter may defer an unresolved equality, but
/// exhaustion during its comparison must stop candidate replay. Both roots
/// are in (0, 1), and 1/√3 is strictly smaller than 1/√2.
#[test]
fn off_diagonal_selection_propagates_comparison_exhaustion_and_retries() {
    use BezierParallelPairParameterSelection2::{Increasing, OffDiagonal};
    use hypersolve::work_budget::with_budget;

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let [lower, upper] = overlapping_quadratic_roots();
        let denied = with_budget(
            WorkBudget {
                refinements: 0,
                promotions: usize::MAX,
            },
            || {
                assert_eq!(
                    OffDiagonal.admits(&lower, &upper, &policy).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            },
        );
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        for (first, second, increasing, off_diagonal) in [
            (&lower, &upper, true, true),
            (&upper, &lower, false, true),
            (&lower, &lower, false, false),
        ] {
            assert_eq!(
                Increasing.admits(first, second, &policy).unwrap(),
                Classification::Decided(increasing)
            );
            assert_eq!(
                OffDiagonal.admits(first, second, &policy).unwrap(),
                Classification::Decided(off_diagonal)
            );
        }
    }
}

/// The selected endpoint t²=1/2 has a regular source frame. Its initial
/// isolator contains the stationary parameter 1/2 of the source Bézier.
/// A denied subdivision must stop extension construction. Reversal sends
/// the open extension (1/2, t) to (1−t, 1/2).
#[test]
fn incident_bridge_keeps_subdivision_denial_and_transports_its_open_domain() {
    use hypersolve::work_budget::with_budget;
    let parallel = QuadraticBezier2::new(pt!(1, 0), pt!(0, 0), pt!(1, 0))
        .parallel_left(Real::one())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![(-1).into(), 0.into(), 2.into()])
                .unwrap(),
            BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
        )
        .unwrap();
        let endpoint = CurveParameter2::from(BezierParameter2::Algebraic(root));
        let no_refinement = WorkBudget {
            refinements: 0,
            promotions: usize::MAX,
        };
        let denied_envelope = with_budget(no_refinement, || {
            let result = endpoint.refined_for_finite_envelope(1, &policy).unwrap();
            assert!(
                matches!(
                    result,
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ),
                "{result:?}"
            );
        });
        assert_eq!(
            denied_envelope.result.unwrap_err().kind(),
            WorkKind::RootRefinement
        );
        let Classification::Decided(narrower) =
            endpoint.refined_for_finite_envelope(1, &policy).unwrap()
        else {
            panic!("one admitted bisection must retain the root");
        };
        let (lower, upper) = narrower.finite_envelope_bounds().unwrap();
        assert_eq!((lower, upper), (&r!(1 / 2), &Real::one()));
        let extend = || {
            parallel
                .incident_domain_from_parameter(
                    &endpoint,
                    BezierParameterRayDirection2::Decreasing,
                    &policy,
                )
                .unwrap()
        };
        let denied = with_budget(no_refinement, || {
            let result = extend();
            assert!(
                matches!(
                    result,
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ),
                "{result:?}"
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let Classification::Decided(domain) = extend() else {
            panic!("expected a regular bridge");
        };
        let opposite = domain.reversed().unwrap();
        assert_eq!(opposite.anchor(), &(Real::one() - domain.anchor()));
        let bridge = domain.bridge().unwrap();
        let reflected = opposite.bridge().unwrap();
        assert_eq!(reflected.start(), &(Real::one() - bridge.end()));
        assert_eq!(reflected.end(), &(Real::one() - bridge.start()));
        for (t, member) in [
            (r!(1 / 3), false),
            (r!(1 / 2), false),
            (r!(2 / 3), true),
            (r!(3 / 4), false),
        ] {
            for (cell, value) in [(&domain, t.clone()), (&opposite, Real::one() - &t)] {
                assert_eq!(
                    cell.contains_extension_parameter(&value.into(), &policy)
                        .unwrap(),
                    Classification::Decided(member)
                );
            }
        }
        for cell in [&domain, &opposite] {
            assert_eq!(
                cell.contains_extension_parameter(cell.endpoint(), &policy)
                    .unwrap(),
                Classification::Decided(false)
            );
            assert_eq!(
                cell.barrier()
                    .unwrap()
                    .cmp_by_refinement_with_policy(&BezierParameter2::Exact(r!(1 / 2)), &policy)
                    .unwrap(),
                Classification::Decided(std::cmp::Ordering::Equal)
            );
        }
    }
}

/// A denied projection must reach the self-contact caller, which otherwise
/// publishes a degenerate-resultant report. Reuse the source with a fresh budget.
#[test]
fn self_contact_residual_projection_keeps_the_exhausted_stage() {
    let point = |x: i32, y: i32| Point2::new(Real::from(x), Real::from(y));
    let parallel = CubicBezier2::new(point(0, 0), point(1, 4), point(3, -4), point(4, 0))
        .parallel_left((Real::one() / Real::from(2)).unwrap())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let denied = evaluate_with_budget(policy.predicate_policy(), allowance(0), || {
            let result = parallel.unit_self_intersections(&policy).unwrap();
            assert_eq!(
                result,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let result = crate::test_support::decided_ok(parallel.unit_self_intersections(&policy));
        assert!(result.is_complete());
        let [contact] = result.contacts() else {
            panic!("expected one off-diagonal contact")
        };
        assert_eq!(
            contact
                .first_parameter()
                .cmp_by_refinement(contact.second_parameter(), &policy)
                .unwrap(),
            Classification::Decided(std::cmp::Ordering::Less)
        );
        assert!(matches!(
            contact.tangent_cross_sign(),
            Some(RealSign::Negative | RealSign::Positive)
        ));
    }
}

/// The left parallel of (2t, 0) meets (1, 2u) at t = u = 1/2.
/// Either projection or component analysis can supply this contact. A denied
/// point construction must remain retryable even when both routes find it.
#[test]
fn mixed_contact_replay_preserves_point_resource_failure_and_retries() {
    use hypersolve::work_budget::{consume, with_budget};

    let parallel = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0))
        .parallel_left(Real::one())
        .unwrap();
    let other = RationalBezier2::try_new(vec![pt!(1, 0), pt!(1, 2)], vec![Real::one(); 2]).unwrap();
    let half = BezierParameter2::Exact(r!(1 / 2));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (projected, selected) in [(true, false), (false, true), (true, true)] {
            let replay = |reason: Option<UncertaintyReason>| {
                let candidates = if projected {
                    CurveIntersectionCandidates2::Candidates {
                        first_parameters: vec![half.clone()],
                        second_parameters: vec![half.clone()],
                    }
                } else {
                    CurveIntersectionCandidates2::NoIntersection
                };
                let mut system =
                    BezierParallelIntersectionCandidateSystem2::projected(candidates, None);
                if selected {
                    system.selected_pairs = vec![BezierParallelIntersectionParameterPair2 {
                        parallel_parameter: half.clone(),
                        other_parameter: half.clone(),
                    }];
                }
                let mut calls = 0;
                let result = parallel
                    .replay_parallel_rational_candidate_system(
                        &other,
                        system,
                        false,
                        None,
                        None,
                        |u| {
                            calls += 1;
                            assert_eq!(u, &half);
                            if reason == Some(UncertaintyReason::BudgetExhausted) {
                                consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
                            }
                            Ok(match reason {
                                Some(reason) => Classification::Uncertain(reason),
                                None => Classification::Decided(pt!(1, 1).into()),
                            })
                        },
                        &policy,
                    )
                    .unwrap();
                (result, calls)
            };
            let denied = with_budget(allowance(0), || {
                let (result, calls) = replay(Some(UncertaintyReason::BudgetExhausted));
                assert!(
                    matches!(
                        result,
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    ),
                    "{result:?}"
                );
                assert_eq!(calls, 1);
            });
            assert_eq!(
                denied.result.unwrap_err().kind(),
                WorkKind::AlgebraicPromotion
            );
            let (unavailable, calls) = replay(Some(UncertaintyReason::StorageUnavailable));
            assert!(matches!(
                unavailable,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            assert_eq!(calls, 1);
            let (Classification::Decided(unresolved), _) =
                replay(Some(UncertaintyReason::Unsupported))
            else {
                panic!("expected residual candidate evidence");
            };
            assert!(!unresolved.is_complete());
            assert!(unresolved.contacts().is_empty());
            let (Classification::Decided(retry), calls) = replay(None) else {
                panic!("expected an exact transverse contact");
            };
            assert!(retry.is_complete());
            assert_eq!(calls, 1);
            let [contact] = retry.contacts() else {
                panic!("expected one contact");
            };
            assert_eq!(contact.parallel_parameter(), &half);
            assert_eq!(contact.other_parameter(), &half);
            assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Positive));
            assert_eq!(contact.tangent_dot_sign(), Some(RealSign::Zero));
        }
    }
}

/// Comparing 1/√3 with 1/√2 can exhaust refinement before contact deduplication
/// inspects the other coordinate. A separate attempt can distinguish the pair
/// whether the second coordinates agree or differ.
#[test]
fn parallel_contact_merge_keeps_comparison_exhaustion_and_retries() {
    use hypersolve::work_budget::with_budget;

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for second_coordinate in [Real::zero(), Real::one()] {
            let [lower, upper] = overlapping_quadratic_roots();
            let set = |first: BezierParameter2, second: Real| {
                crate::test_support::decided(BezierParallelPairIntersectionSet2::complete(
                    [BezierParallelPairIntersectionContact2 {
                        first_parameter: first.into(),
                        second_parameter: BezierParameter2::Exact(second).into(),
                        certified_transverse: false,
                        tangent_cross_sign: None,
                        tangent_dot_sign: None,
                    }],
                    [],
                ))
            };
            let first = set(lower, Real::zero());
            let second = set(upper, second_coordinate);
            let merge = || {
                merge_parallel_pair_intersection_sets(first.clone(), second.clone(), &policy)
                    .unwrap()
            };
            let denied = with_budget(
                WorkBudget {
                    refinements: 0,
                    promotions: usize::MAX,
                },
                || {
                    let result = merge();
                    assert!(
                        matches!(
                            result,
                            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                        ),
                        "{result:?}"
                    );
                },
            );
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let Classification::Decided(retry) = merge() else {
                panic!("expected two distinct contacts");
            };
            assert!(retry.is_complete());
            assert_eq!(
                retry.contacts(),
                &[first.contacts()[0].clone(), second.contacts()[0].clone()]
            );
        }
    }
}

/// The increasing ray at zero maps x to x/(1−x). Pulling the
/// diagonal v−u back on either side changes the mixed term's sign.
/// Losing a power table must not become an inconclusive trim.
#[test]
fn incident_chart_storage() {
    let diagonal = crate::test_support::bivariate(&[&[0, 1], &[-1]]);
    let anchor = Real::zero();
    for (axis, mixed) in [
        (CurveResultantParameter::First, -1),
        (CurveResultantParameter::Second, 1),
    ] {
        let compact = || {
            bivariate_compose_incident_parameter(
                &diagonal,
                axis,
                &anchor,
                BezierParameterRayDirection2::Increasing,
            )
        };
        for skip in 0..3 {
            assert_eq!(
                refuse_matching_row::<Vec<Real>, _>(2, skip, compact),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(
            compact(),
            Classification::Decided(crate::test_support::bivariate(&[&[0, 1], &[-1, mixed]]))
        );
    }
}

/// Reversing a rational diameter pulls t−s back to 1−t−s.
/// The original chart borrows the input. Losing either table
/// cannot disprove the reversal or admit a partial overlap.
#[test]
fn reversed_diameter_storage() {
    use crate::test_support::bivariate;
    use CurveOverlapOrientation2::{Reversed, Same};
    let source = bivariate(&[&[0, 1], &[-1]]);
    let target = bivariate(&[&[1, -1], &[-1]]);
    assert!(
        matches!(bivariate_orient_second_parameter(&source,Same),Ok(Cow::Borrowed(p)) if std::ptr::eq(p,&source))
    );
    let reverse = || bivariate_orient_second_parameter(&source, Reversed);
    for skip in 0..2 {
        assert!(matches!(
            refuse_matching_row::<Vec<Real>, _>(2, skip, reverse),
            Err(CurveError::StorageUnavailable)
        ));
    }
    assert_eq!(reverse().unwrap().as_ref(), &target);
    let [first, second] =
        [target, source].map(BezierAlgebraicCuspSemicircleRationalDiameter2::Rational);
    let compare = || first.is_second_complement_of(&second);
    assert!(matches!(
        refuse_matching_row::<Real, _>(2, 0, compare),
        Err(CurveError::StorageUnavailable)
    ));
    assert!(compare().unwrap());
}

/// Split s²−t² at s−t. Refusal on either division or the retained
/// boundary copy must block both children. A retry keeps the orientation
/// and the complete selector, including a selector that vanishes everywhere.
#[test]
fn selector_division_storage() {
    use crate::bezier_offset::refuse_matching_row;
    use crate::storage::refuse_workspace_for;
    let component = polynomial(&[&[0, 0, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], &[], &[1]]);
    let factor = polynomial(&[&[0, -1], &[1]]);
    let other = polynomial(&[&[0, 1], &[1]]);
    for axis in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let split = || {
            split_parameter_component_at_selector_boundary(
                &component,
                std::slice::from_ref(&factor),
                axis,
                Default::default(),
            )
        };
        for denied in [
            refuse_matching_row::<Real, _>(13, 0, split),
            refuse_matching_row::<Real, _>(13, 1, split),
            refuse_workspace_for::<Real, _>(2, split),
        ] {
            assert_eq!(
                denied,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(
            split(),
            Classification::Decided(Some([factor.clone(), other.clone()]))
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let fallback = || {
                certify_regular_implicit_parameter_component_fallback(
                    &component,
                    &component,
                    axis,
                    &policy,
                    Default::default(),
                    Classification::Decided(None),
                )
                .unwrap()
            };
            assert!(matches!(
                refuse_matching_row::<Real, _>(13, 0, fallback),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            let Some(evidence) = crate::test_support::decided(fallback()) else {
                panic!("the positive selector vanishes")
            };
            assert!(evidence.overlaps.is_empty());
            assert!(evidence.selected_pairs.is_empty() && evidence.excluded_pairs.is_empty());
        }
    }
}

/// The original selector stays valid when a boundary copy fails.
/// Retrying extraction must recover all stored high zero coefficients.
#[test]
fn selector_boundary_storage() {
    let branch = polynomial(&[&[1, 0, 0, 0, 0], &[1]]);
    let selector = ParameterComponentSelector2::Positive(&branch, None);
    let run = || selector.boundary_polynomials();
    assert_eq!(
        crate::storage::refuse_workspace_for::<Real, _>(5, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        crate::storage::refuse_workspace_for::<BivariatePolynomial, _>(1, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(run(), Classification::Decided(vec![branch.clone()]));
}

/// Refuse the axis slices and the final pair for (1+x)³. Neither a
/// different split nor a later approximate sign may replace the failure.
#[test]
fn axis_division_storage_repeated_factor_sign() {
    use crate::bezier_offset::{matching_rows, refuse_matching_row};
    use hypersolve::PolynomialProofError;
    let source =
        TrivariatePolynomial::from_axis_polynomial(&[1, 3, 3, 1].map(Real::from), 0).unwrap();
    let split = || trivariate_repeated_cubic_axis_factorizations(&source, 0);
    let pairs = matching_rows::<(TrivariatePolynomial, TrivariatePolynomial)>(1, || {
        assert!(split().unwrap().is_some());
    });
    assert_eq!(
        refuse_matching_row::<(TrivariatePolynomial, TrivariatePolynomial), _>(1, pairs - 1, split),
        Err(PolynomialProofError::StorageUnavailable)
    );
    let parameter = BezierParameter2::Exact(r!(1 / 4));
    let sign = || {
        trivariate_content_and_bounded_factor_sign(&source, &parameter, &parameter, &parameter)
            .unwrap()
    };
    assert_eq!(
        refuse_matching_row::<BivariatePolynomial, _>(4, 0, sign),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(sign(), Classification::Decided(Some(RealSign::Positive)));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let specialize = || {
            trivariate_parameter_triple_sign_by_refinement(
                &source, &parameter, &parameter, &parameter, &policy,
            )
            .unwrap()
        };
        assert_eq!(
            refuse_matching_row::<BivariatePolynomial, _>(4, 0, specialize),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(specialize(), Classification::Decided(RealSign::Positive));
    }
}

/// The Bernstein controls [2, −1, 2] certify a positive fiber after
/// one split. Neither local interval storage nor a refused solver
/// stack permits the certificate to fall through to projection.
#[test]
fn fiber_exclusion_bernstein_storage_retry() {
    let query = polynomial(&[&[2, -6, 6]]);
    let root = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(vec![(-1).into(), 0.into(), 2.into()])
            .unwrap(),
        BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
    )
    .unwrap();
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let excludes =
            || bivariate_fiber_has_strict_sign_certificate(&query, &root, &range, &policy).unwrap();
        assert_eq!(
            crate::storage::refuse_workspace_for::<[HyperRational; 2], _>(3, excludes),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        // The final matching layout holds the solver's pending pairs of
        // integer control rows and their subdivision depths.
        let count = matching_rows::<([Vec<num::BigInt>; 2], u8)>(4, || {
            assert_eq!(excludes(), Classification::Decided(true));
        });
        assert!(count > 0);
        assert_eq!(
            refuse_matching_row::<([Vec<num::BigInt>; 2], u8), _>(4, count - 1, excludes),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(excludes(), Classification::Decided(true));
    }
}

/// At the selected root 1/2 a center refinement finishes in one step.
/// The positive fiber then needs one sign split. The tangent defeats
/// five enclosure passes, then needs a fresh center refinement and an
/// exact split. The final denial in either path must prevent fallback.
#[test]
fn fiber_exclusion_bernstein_work_retry() {
    use hypersolve::work_budget::with_budget;
    let root = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(vec![(-1).into(), 0.into(), 4.into()])
            .unwrap(),
        BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
    )
    .unwrap();
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (coefficients, steps, excluded) in [([2, -6, 6], 2, true), ([1, -4, 4], 8, false)] {
            let query = polynomial(&[&coefficients]);
            let test = || {
                bivariate_fiber_has_strict_sign_certificate(&query, &root, &range, &policy).unwrap()
            };
            let limit = |refinements| WorkBudget {
                refinements,
                promotions: usize::MAX,
            };
            let full = with_budget(WorkBudget::UNLIMITED, test);
            assert_eq!(full.result.unwrap(), Classification::Decided(excluded));
            assert_eq!(full.usage.refinements, steps);
            for refinements in 1..steps {
                let denied = with_budget(limit(refinements), || {
                    assert_eq!(
                        test(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
                assert_eq!(denied.usage.refinements, refinements);
            }
            if !excluded {
                // The last work unit admits the exact split. After its
                // two endpoint copies, refuse the first averaged row.
                let prefix = matching_rows::<Real>(1, || {
                    let denied = with_budget(limit(steps - 1), test);
                    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
                });
                let interrupted = with_budget(limit(steps), || {
                    refuse_matching_row::<Real, _>(1, prefix + 2, test)
                });
                assert_eq!(
                    interrupted.result.unwrap(),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                assert_eq!(interrupted.usage, full.usage);
            }
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                let result = dispatch_trace::with_recording(test);
                let trace = dispatch_trace::take_trace();
                assert_eq!(result, Classification::Decided(excluded));
                let (advances, scales, additions, products) = if excluded {
                    (1, 2, 9, 0)
                } else {
                    (6, 10, 15, 3)
                };
                assert_eq!(
                    trace.path_count("hypercurve", "bezier-parameter-refinement", "advance"),
                    advances
                );
                assert_eq!(
                    trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                    scales
                );
                assert_eq!(
                    trace.path_count("real", "add", "same-symbolic-basis"),
                    additions
                );
                assert_eq!(trace.path_count("real", "mul", "exact-rational"), products);
            }
            let retry = with_budget(limit(steps), test);
            assert_eq!(retry.result.unwrap(), Classification::Decided(excluded));
            assert_eq!(retry.usage, full.usage);
        }
    }
}

/// A strict sign for 1 + x + y² needs every row and the column that
/// carries the first powers. A refusal must survive the optional filter.
#[test]
fn square_bernstein_storage_and_retry() {
    let query = polynomial(&[&[1, 0, 1], &[1]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || bivariate_unit_square_strict_bernstein_sign(&query, &policy);
        assert_eq!(
            crate::storage::refuse_workspace_for::<Vec<Real>, _>(2, run),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(
            crate::storage::refuse_workspace_for::<Real, _>(2, run),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(run(), Ok(Some(RealSign::Positive)));
    }
}

/// The unit segment overlaps itself including both endpoints. Refusal of
/// the shared interval must reach discovery, before any replay can run.
/// A successful replay must reuse the same nonempty range allocation.
#[test]
fn candidate_overlap_owner() {
    let line = RationalBezier2::try_new(vec![pt!(0, 1), pt!(2, 1)], vec![Real::one(); 2]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            BezierParallelIntersectionCandidateSystem2::rational_overlap(&line, &line, &policy)
                .unwrap()
        };
        let denied = crate::storage::interrupt_owner::<[RationalBezierIntersectionOverlap2], _>(
            0, None, run,
        );
        assert!(matches!(
            denied,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let system = crate::test_support::decided(run()).unwrap();
        let ranges = system.overlaps.clone().unwrap();
        let parallel = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0))
            .parallel_left(Real::one())
            .unwrap();
        let result =
            crate::test_support::decided_ok(parallel.replay_parallel_rational_candidate_system(
                &line,
                system,
                false,
                None,
                None,
                |_| panic!("no isolated pairs"),
                &policy,
            ));
        assert!(result.is_complete() && result.contacts().is_empty());
        assert!(std::ptr::eq(result.overlaps(), &*ranges));
        let [span] = result.overlaps() else {
            panic!("one full span")
        };
        assert_eq!(span.orientation(), crate::CurveOverlapOrientation2::Same);
        assert!(span.includes_start() && span.includes_end());
        for axis in [span.first_range(), span.second_range()] {
            assert_eq!(axis.start(), &BezierParameter2::Exact(Real::zero()));
            assert_eq!(axis.end(), &BezierParameter2::Exact(Real::one()));
        }
    }
}

/// A failed support owner for u=t² must withhold both the oriented
/// interval and its map. Refuse the coefficient grid and each output list
/// separately, then check the original support, witness and ranks on retry.
#[test]
fn candidate_support_owner() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let graph = nonlinear_parameter_component_overlap_for_test(&policy);
        let run = || {
            parameter_component_evidence_from_drafts(
                vec![ParameterComponentOverlapDraft2 {
                    overlap: graph.overlap.clone(),
                    witness: graph.witness.clone(),
                }],
                &graph.support,
                vec![],
                vec![],
                &policy,
            )
            .unwrap()
        };
        let denied = crate::storage::interrupt_owner::<BivariatePolynomial, _>(0, None, run);
        assert!(matches!(
            denied,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        for denied in [
            crate::storage::refuse_workspace_for::<RationalBezierIntersectionOverlap2, _>(1, run),
            crate::storage::refuse_workspace_for::<BezierParameterComponentOverlap2, _>(1, run),
            crate::storage::refuse_workspace_for::<Vec<Real>, _>(
                graph.support.coefficients.len(),
                run,
            ),
        ] {
            assert!(matches!(
                denied,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        let evidence = crate::test_support::decided(run());
        assert_eq!(&*evidence.component_overlaps, std::slice::from_ref(&graph));
    }
}

/// Transposing u=t² must retain its support even with no affine chart.
/// Retry the failed allocation and verify both axis changes together.
#[test]
fn candidate_transposed_owner() {
    let graph = nonlinear_parameter_component_overlap_for_test(&CurveContext::STRICT);
    let run = || swapped_parameter_component_overlap(&graph);
    let denied = crate::storage::interrupt_owner::<BivariatePolynomial, _>(0, None, run);
    assert!(matches!(denied, Err(CurveError::StorageUnavailable)));
    let reversed = run().unwrap();
    assert_eq!(
        reversed.witness.parallel_parameter,
        graph.witness.other_parameter
    );
    assert_eq!(
        reversed.witness.other_parameter,
        graph.witness.parallel_parameter
    );
    assert_eq!(
        swapped_parameter_component_overlap(&reversed).unwrap(),
        graph
    );
}

/// Reject a missing affine chart owner for u=t². The next transport
/// keeps the witness in local coordinates while shifting both ranges.
/// Swapping the axes must also report refusal of the exchanged chart.
#[test]
fn candidate_chart_owner() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let graph = nonlinear_parameter_component_overlap_for_test(&policy);
        let run = || {
            graph
                .clone()
                .in_parameter_charts(
                    std::array::from_fn(|_| ParameterComponentAffineMap2 {
                        scale: Real::one(),
                        offset: Real::one(),
                    }),
                    &policy,
                )
                .unwrap()
        };
        let denied =
            crate::storage::interrupt_owner::<ParameterComponentAffineCharts2, _>(0, None, run);
        assert!(matches!(
            denied,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let mapped = crate::test_support::decided(run());
        assert_eq!(mapped.witness, graph.witness);
        let transpose = || swapped_parameter_component_overlap(&mapped);
        let denied = crate::storage::interrupt_owner::<ParameterComponentAffineCharts2, _>(
            0, None, transpose,
        );
        assert!(matches!(denied, Err(CurveError::StorageUnavailable)));
        let reversed = transpose().unwrap();
        assert_eq!(
            swapped_parameter_component_overlap(&reversed).unwrap(),
            mapped
        );
        let charts = mapped.parameter_charts.unwrap();
        for axis in [charts.overlap.first_range(), charts.overlap.second_range()] {
            assert_eq!(axis.start(), &BezierParameter2::Exact(Real::one()));
            assert_eq!(axis.end(), &BezierParameter2::Exact(Real::from(2)));
        }
    }
}

/// Identical visits can arise on different branches. Deduplicate inside
/// each partition while retaining the exclusion needed by residual replay.
#[test]
fn candidate_merge_partitions() {
    let pair = |x: i32| BezierParallelIntersectionParameterPair2 {
        parallel_parameter: BezierParameter2::Exact(Real::from(x)),
        other_parameter: BezierParameter2::Exact(Real::one()),
    };
    let combine = || {
        let first = ParameterComponentEvidence2 {
            selected_pairs: vec![pair(0)],
            excluded_pairs: vec![pair(1)],
            ..Default::default()
        };
        first.merge(ParameterComponentEvidence2 {
            selected_pairs: vec![pair(0), pair(1)],
            excluded_pairs: vec![pair(0), pair(1)],
            ..Default::default()
        })
    };
    for skip in [0, 1] {
        let denied = crate::storage::interrupt_growth::<BezierParallelIntersectionParameterPair2, _>(
            skip, None, combine,
        );
        assert!(matches!(
            denied,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
    }
    let result = crate::test_support::decided(combine());
    assert_eq!(result.selected_pairs, [pair(0), pair(1)]);
    assert_eq!(result.excluded_pairs, [pair(1), pair(0)]);
}

/// Failure to insert the isolated projection leaves the old residual
/// reachable. Retry preserves the order of both inserted and prior nodes.
#[test]
fn candidate_projection_chain() {
    let node = |tag| BezierParallelPairProjection2 {
        candidates: CurveIntersectionCandidates2::Candidates {
            first_parameters: vec![BezierParameter2::Exact(Real::from(tag))],
            second_parameters: vec![BezierParameter2::Exact(Real::zero())],
        },
        basis: BezierParallelPairProjectionBasis2::ProjectionEquations,
        overlap: None,
        component_overlap_evidence: Vec::new(),
        selected_pairs: Vec::new(),
        residual_equations: None,
        radical_component_projection: None,
    };
    let mut root = node(0);
    root.radical_component_projection = Some(Box::new(node(3)));
    let branch = || {
        let mut start = node(1);
        start.radical_component_projection = Some(Box::new(node(2)));
        start
    };
    let denied = crate::storage::refuse_box_for::<BezierParallelPairProjection2, _>(|| {
        prepend_parallel_pair_projection(&mut root, branch())
    });
    assert!(matches!(
        denied,
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    ));
    assert_eq!(
        root.radical_component_projection
            .as_ref()
            .unwrap()
            .candidates,
        node(3).candidates
    );
    crate::test_support::decided(prepend_parallel_pair_projection(&mut root, branch()));
    let mut cursor = Some(&root);
    for tag in 0..4 {
        let here = cursor.unwrap();
        assert_eq!(here.candidates, node(tag).candidates);
        cursor = here.radical_component_projection.as_deref();
    }
    assert!(cursor.is_none());
}

/// When merging two certified branches, a refused append must leave
/// the original maps intact and release the incoming batch.
#[test]
fn candidate_map_append() {
    let graph = nonlinear_parameter_component_overlap_for_test(&CurveContext::STRICT);
    let reverse = swapped_parameter_component_overlap(&graph).unwrap();
    let mut maps = vec![graph.clone()];
    let denied =
        crate::storage::interrupt_growth::<BezierParameterComponentOverlap2, _>(0, None, || {
            crate::storage::append(&mut maps, vec![reverse.clone()])
        });
    assert_eq!(
        denied,
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(maps, std::slice::from_ref(&graph));
    crate::test_support::decided(crate::storage::append(&mut maps, vec![reverse.clone()]));
    assert_eq!(maps, [graph, reverse]);
}

/// Refusing a slot on either side of the current cut preserves its exact position.
/// Retrying restores sorted order and another copy of the cut needs no new entry.
#[test]
fn selector_storage_orders_cuts_without_publishing_partial_growth() {
    let half = BezierParameter2::Exact(r!(1 / 2));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (value, index) in [(Real::zero(), 0), (Real::one(), 1)] {
            let edge = BezierParameter2::Exact(value);
            let mut cuts = vec![half.clone()];
            let insert = |cuts: &mut Vec<_>| {
                insert_ordered_parameter_component_boundary(cuts, edge.clone(), &policy)
            };
            assert!(matches!(
                crate::storage::interrupt_growth::<BezierParameter2, _>(0, None, || insert(
                    &mut cuts
                )),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert_eq!(cuts.as_slice(), std::slice::from_ref(&half));
            for _ in 0..2 {
                crate::test_support::decided_ok(insert(&mut cuts));
                assert_eq!(cuts.len(), 2);
                assert_eq!(cuts[index], edge);
                assert_eq!(cuts[1 - index], half);
            }
        }
    }
}

/// Selected and excluded points must both survive a retry in authored axis
/// order, including when the second coordinate is the projection parameter.
#[test]
fn selector_storage_retries_isolated_points_in_both_charts() {
    let point = ParameterComponentPoint {
        retained_parameter: BezierParameter2::Exact(r!(1 / 4)),
        lifted_parameter: BezierParameter2::Exact(r!(1 / 2)),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for axis in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            for sign in [-1, 1] {
                let branch = polynomial(&[&[sign]]);
                let mut kept = Vec::new();
                let mut rejected = Vec::new();
                let insert = |kept: &mut Vec<_>, rejected: &mut Vec<_>| {
                    partition_parameter_component_selector_point(
                        &ParameterComponentSelector2::Positive(&branch, None),
                        axis,
                        &point,
                        kept,
                        rejected,
                        &policy,
                    )
                };
                assert!(matches!(
                    crate::storage::interrupt_growth::<BezierParallelIntersectionParameterPair2, _>(
                        0,
                        None,
                        || insert(&mut kept, &mut rejected)
                    ),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
                assert!(kept.is_empty() && rejected.is_empty());
                for _ in 0..2 {
                    assert_eq!(
                        crate::test_support::decided_ok(insert(&mut kept, &mut rejected)),
                        sign > 0
                    );
                }
                let (pairs, empty) = if sign > 0 {
                    (kept, rejected)
                } else {
                    (rejected, kept)
                };
                assert!(empty.is_empty());
                assert_eq!(pairs.len(), 1);
                let (first, second) = match axis {
                    CurveResultantParameter::First => {
                        (&point.retained_parameter, &point.lifted_parameter)
                    }
                    CurveResultantParameter::Second => {
                        (&point.lifted_parameter, &point.retained_parameter)
                    }
                };
                assert_eq!(&pairs[0].parallel_parameter, first);
                assert_eq!(&pairs[0].other_parameter, second);
            }
        }
    }
}

/// A fiber and its event list can grow independently. Coincident insertions
/// must accumulate all three conditions on the same exact point after retry.
#[test]
fn selector_storage_retries_fiber_then_merges_event_conditions() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut fibers = Vec::new();
        let insert = |fibers: &mut Vec<_>, boundary: bool| {
            insert_implicit_parameter_component_event(
                fibers,
                ImplicitParameterComponentEvent {
                    point: ParameterComponentPoint {
                        retained_parameter: BezierParameter2::Exact(Real::zero()),
                        lifted_parameter: BezierParameter2::Exact(r!(1 / 2)),
                    },
                    domain_boundary: boundary,
                    singular: !boundary,
                    selection_boundary: !boundary,
                },
                &policy,
            )
        };
        assert!(matches!(
            crate::storage::interrupt_growth::<ImplicitParameterComponentFiber, _>(0, None, || {
                insert(&mut fibers, true)
            }),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert!(fibers.is_empty());
        assert!(matches!(
            crate::storage::interrupt_growth::<ImplicitParameterComponentEvent, _>(0, None, || {
                insert(&mut fibers, true)
            }),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert!(fibers.iter().all(|fiber| fiber.events.is_empty()));
        for boundary in [true, false] {
            crate::test_support::decided_ok(insert(&mut fibers, boundary));
        }
        assert_eq!(fibers.len(), 1);
        assert_eq!(fibers[0].events.len(), 1);
        let event = &fibers[0].events[0];
        assert!(event.domain_boundary && event.singular && event.selection_boundary);
    }
}

/// The identity graph contributes both square endpoints and two coincident
/// edge roots. Refusing the boundary slots, monotone run or overlap draft
/// cannot certify an empty graph. Both closed endpoints survive retry.
#[test]
fn selector_storage_retries_identity_partition_with_both_edges() {
    let map = CurveIntersectionParameterLiftMap {
        cofactor_row: 0,
        numerator_coefficients: vec![Real::zero(), Real::one()],
        denominator_coefficients: vec![Real::one()],
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            rational_parameter_component_domains(
                &map,
                &[Real::one()],
                &mut RationalParameterImageMap2::new(
                    &map.numerator_coefficients,
                    &map.denominator_coefficients,
                    &policy,
                ),
                &policy,
            )
        };
        assert!(matches!(
            crate::storage::refuse_workspace_for::<RationalParameterComponentBoundary, _>(4, run),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert!(matches!(
            crate::storage::interrupt_growth::<(usize, usize, std::cmp::Ordering), _>(0, None, run),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let partition = crate::test_support::decided_ok(run()).unwrap();
        assert!(partition.isolated_points.is_empty());
        assert_eq!(partition.domains.len(), 1);
        let (domain, order) = &partition.domains[0];
        assert_eq!(*order, std::cmp::Ordering::Less);
        assert_eq!(domain.retained_start, BezierParameter2::Exact(Real::zero()));
        assert_eq!(domain.retained_end, BezierParameter2::Exact(Real::one()));
        assert_eq!(domain.lifted_start, domain.retained_start);
        assert_eq!(domain.lifted_end, domain.retained_end);

        let equations = [polynomial(&[&[0, 1], &[-1]]), polynomial(&[&[0, 2], &[-2]])];
        let positive = polynomial(&[&[1]]);
        let certify = || {
            certify_rational_parameter_component_map(
                &equations,
                &positive,
                CurveResultantParameter::First,
                &map,
                &policy,
            )
        };
        assert!(matches!(
            crate::storage::refuse_workspace_for::<ParameterComponentOverlapDraft2, _>(1, certify),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let evidence = crate::test_support::decided_ok(certify()).unwrap();
        assert_eq!(evidence.component_overlaps.len(), 1);
        assert_eq!(evidence.overlaps.len(), 1);
        assert!(evidence.overlaps[0].includes_start() && evidence.overlaps[0].includes_end());
        assert!(evidence.selected_pairs.is_empty() && evidence.excluded_pairs.is_empty());
    }
}
