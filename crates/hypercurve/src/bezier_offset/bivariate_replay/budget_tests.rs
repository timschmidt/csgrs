//! Storage refusals and work limits for parallel bounds, bivariate sign replay and shared rational cofactor maps.

use super::*;
use crate::{WorkBudget, WorkKind, evaluate_with_budget};

/// Allow enough root subdivisions for the fixture and independently cap promotions.
fn allowance(promotions: usize) -> WorkBudget {
    WorkBudget {
        refinements: 4096,
        promotions,
    }
}

/// Select x³ = 1/2 with y = 1/2 in the system y − x³ = y − 1/2 = 0.
fn fixture() -> ([BivariatePolynomial; 2], BezierParameter2, BezierParameter2) {
    let half = r!(1 / 2);
    let first = BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::one()],
        vec![],
        vec![],
        vec![-Real::one()],
    ]);
    let second = BivariatePolynomial::new(vec![vec![-half.clone(), Real::one()]]);
    let retained = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![
                -half.clone(),
                Real::zero(),
                Real::zero(),
                Real::one(),
            ])
            .unwrap(),
            BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
        )
        .unwrap(),
    );
    ([first, second], retained, BezierParameter2::Exact(half))
}

/// Denial must leave a fresh cache free to retry. A completed report can be reused
/// under zero new work, while an already exhausted enclosing scope still wins.
#[test]
fn cofactor_lift_cache_does_not_retain_exhaustion_and_reuses_complete_evidence() {
    let ([first, second], _, _) = fixture();
    let config = CurveIntersectionResultantConfig {
        max_resultant_degree: 0,
        ..CurveIntersectionResultantConfig::default()
    };
    let expected = linear_parameter_lifts_bivariate_polynomial_system_complete(
        &first,
        &second,
        CurveResultantParameter::First,
        config,
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut cache = None;
        let denied = evaluate_with_budget(policy.predicate_policy(), allowance(0), || {
            assert_eq!(
                cached_linear_parameter_lifts(
                    &first,
                    &second,
                    CurveResultantParameter::First,
                    config,
                    &mut cache
                )
                .map(|_| ()),
                Err(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        assert!(cache.is_none());
        let retry = evaluate_with_budget(policy.predicate_policy(), allowance(1), || {
            cached_linear_parameter_lifts(
                &first,
                &second,
                CurveResultantParameter::First,
                config,
                &mut cache,
            )
            .unwrap()
            .clone()
        });
        assert_eq!(retry.result.unwrap().certified().unwrap(), expected);
        assert_eq!(retry.usage.promotions, 1);
        let cached = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, || {
            cached_linear_parameter_lifts(
                &first,
                &second,
                CurveResultantParameter::First,
                config,
                &mut cache,
            )
            .unwrap()
            .clone()
        });
        assert_eq!(cached.result.unwrap().certified().unwrap(), expected);
        assert_eq!(cached.usage, Default::default());
        let exhausted = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, || {
            assert!(hypersolve::work_budget::consume(WorkKind::RootRefinement, 1).is_err());
            assert_eq!(
                cached_linear_parameter_lifts(
                    &first,
                    &second,
                    CurveResultantParameter::First,
                    config,
                    &mut cache
                )
                .map(|_| ()),
                Err(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            exhausted.result.unwrap_err().kind(),
            WorkKind::RootRefinement
        );
        assert_eq!(cache.as_ref(), Some(&expected));
    }
}

/// Decline the four-node cofactor schedule on the cubic fixture.
/// A detached report keeps the storage reason. The cache must stay
/// empty, then admit the exact y = 1/2 lift on the same operands.
#[test]
fn cofactor_lift_storage_refusal_keeps_cache_retryable() {
    let ([first, second], retained, lifted) = fixture();
    let axis = CurveResultantParameter::First;
    let config = CurveIntersectionResultantConfig {
        max_resultant_degree: 0,
        ..Default::default()
    };
    let denied = crate::bezier_offset::refuse_matching_row::<Real, _>(4, 0, || {
        linear_parameter_lifts_bivariate_polynomial_system_complete(&first, &second, axis, config)
    });
    assert_eq!(
        denied.status,
        CurveIntersectionParameterLiftStatus::StorageUnavailable
    );
    assert!(denied.maps.is_empty());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(
            parameter_pair_matches_linear_lift(&denied, &retained, &lifted, &policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let mut cache = None;
        let result = crate::bezier_offset::refuse_matching_row::<Real, _>(4, 0, || {
            cached_linear_parameter_lifts(&first, &second, axis, config, &mut cache).map(|_| ())
        });
        assert_eq!(result, Err(UncertaintyReason::StorageUnavailable));
        assert!(cache.is_none());
        let retry =
            cached_linear_parameter_lifts(&first, &second, axis, config, &mut cache).unwrap();
        assert_eq!(
            retry.status,
            CurveIntersectionParameterLiftStatus::Constructed
        );
        assert!(matches!(
            parameter_pair_matches_linear_lift(retry, &retained, &lifted, &policy).unwrap(),
            Classification::Decided(BivariateParameterPairReplay::LinearLift(
                CurveResultantParameter::First,
                _
            ))
        ));
    }
}

/// Preserve the denial on a detached lift report and admit the correct axis on retry.
#[test]
fn cofactor_lift_adapter_keeps_resource_failure_distinct_and_retries_certified_pairing() {
    let ([first, second], retained, lifted) = fixture();
    let config = CurveIntersectionResultantConfig {
        max_resultant_degree: 0,
        ..CurveIntersectionResultantConfig::default()
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let project = || {
            linear_parameter_lifts_bivariate_polynomial_system_complete(
                &first,
                &second,
                CurveResultantParameter::First,
                config,
            )
        };
        let mut denied_report = None;
        let denied = evaluate_with_budget(policy.predicate_policy(), allowance(0), || {
            denied_report = Some(project());
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        // The report must preserve its resource reason after the scope ends.
        assert_eq!(
            parameter_pair_matches_linear_lift(
                &denied_report.unwrap(),
                &retained,
                &lifted,
                &policy
            )
            .unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        let retry = evaluate_with_budget(policy.predicate_policy(), allowance(1), || {
            parameter_pair_matches_linear_lift(&project(), &retained, &lifted, &policy).unwrap()
        });
        assert!(matches!(
            retry.result.unwrap().certified().unwrap(),
            Classification::Decided(BivariateParameterPairReplay::LinearLift(
                CurveResultantParameter::First,
                _
            ))
        ));
        assert_eq!(retry.usage.promotions, 1);
        let mut cache = [None, None];
        let exhausted = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, || {
            assert!(hypersolve::work_budget::consume(WorkKind::RootRefinement, 1).is_err());
            assert_eq!(
                replay_bivariate_parameter_pair(
                    &first, &second, &retained, &lifted, &policy, config, &mut cache
                )
                .unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            exhausted.result.unwrap_err().kind(),
            WorkKind::RootRefinement
        );
        assert!(cache.iter().all(Option::is_none));
    }
}

/// The first query vanishes at x = √(1/2), regardless of the independent positive
/// root y = √(1/8). A denied box refinement must survive single-axis sign replay.
#[test]
fn independent_and_correlated_signs_propagate_a_denied_box_refinement() {
    let parameter = |k: i32| {
        let constant = (-Real::one() / Real::from(k)).unwrap();
        BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(
                BezierParameterPolynomial::try_new_power_basis(vec![
                    constant,
                    Real::zero(),
                    Real::one(),
                ])
                .unwrap(),
                BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
            )
            .unwrap(),
        )
    };
    let query =
        bivariate_outer_product(&[r!(-1 / 2), Real::zero(), Real::one()], &[Real::one()]).unwrap();
    let incidence =
        BivariatePolynomial::new(vec![vec![Real::zero(), Real::from(-2)], vec![Real::one()]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for correlated in [false, true] {
            let x = parameter(2);
            let y = parameter(8);
            let sign = || {
                if correlated {
                    algebraic_selected_correlated_predicate_sign(
                        &incidence, &query, &x, &y, &policy,
                    )
                    .unwrap()
                } else {
                    signed_bivariate_at_parameter_pair(&query, &x, &y, &policy).unwrap()
                }
            };
            let denied = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, || {
                assert_eq!(
                    sign(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let retry =
                evaluate_with_budget(policy.predicate_policy(), WorkBudget::UNLIMITED, sign);
            assert_eq!(
                retry.result.unwrap().certified().unwrap(),
                Classification::Decided(RealSign::Zero)
            );
        }
    }
}

/// The negative pivot of x(2x²−1)(2−y) reverses the product of the
/// column and row signs. Zero on either axis cannot erase a refusal.
#[test]
fn rank_one_sign_requires_both_factor_workspaces() {
    use crate::test_support::{after_denial, bivariate};
    let query = bivariate(&[&[], &[-2, 1], &[], &[4, -2, 0]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (x, y, expected) in [
            (0, 1, RealSign::Zero),
            (1, 2, RealSign::Zero),
            (1, 1, RealSign::Positive),
            (1, 3, RealSign::Negative),
        ] {
            let sign = || {
                signed_rank_one_bivariate_at_parameter_pair(
                    &query,
                    &BezierParameter2::Exact(Real::from(x)),
                    &BezierParameter2::Exact(Real::from(y)),
                    &policy,
                )
                .unwrap()
            };
            after_denial(|| {
                assert_eq!(
                    sign(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            });
            for slots in [4, 3] {
                assert_eq!(
                    crate::storage::with_refused_workspace(slots, 0, sign),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
            }
            let token = crate::CancellationToken::new();
            let cancelled = hypersolve::work_budget::with_cancellable_budget(
                WorkBudget::UNLIMITED,
                &token,
                || {
                    assert_eq!(
                        crate::storage::interrupt_workspace(3, 0, Some(token.clone()), sign),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(sign(), Classification::Decided(Some(expected)));
        }
    }
}

/// At x = y = √(1/2), (2x²−1)(1+y) and 2y²−1 both vanish.
/// Refuse factor and axis rows directly, then interrupt box evaluation
/// in the full replay. No lift may hide a refusal. Retry with the same cache.
#[test]
fn projected_pair_retries_rank_one_and_single_axis_storage() {
    use crate::test_support::{bivariate, sqrt_half_parameter};
    let equations = [
        bivariate(&[&[-1, -1], &[], &[2, 2, 0]]),
        bivariate(&[&[-1, 0, 2]]),
    ];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let x = BezierParameter2::Algebraic(sqrt_half_parameter());
        let y = BezierParameter2::Algebraic(sqrt_half_parameter());
        let rank_one =
            || signed_rank_one_bivariate_at_parameter_pair(&equations[0], &x, &y, &policy).unwrap();
        let axis = || {
            bivariate_single_axis_coefficients(
                &equations[1],
                CurveResultantParameter::Second,
                &policy,
            )
            .unwrap()
        };
        assert_eq!(
            crate::storage::refuse_workspace_for::<Real, _>(3, rank_one),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            crate::storage::refuse_workspace_for::<num::BigInt, _>(3, rank_one),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(rank_one(), Classification::Decided(Some(RealSign::Zero)));
        assert_eq!(
            crate::storage::refuse_workspace_for::<Real, _>(3, axis),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            axis(),
            Classification::Decided(Some(vec![r!(-1), r!(0), r!(2)]))
        );
        let replay = |cache: &mut BivariateParameterPairReplayCache| {
            replay_projected_bivariate_parameter_pair(
                &equations,
                &x,
                &y,
                &policy,
                CurveIntersectionResultantConfig::default(),
                cache,
            )
            .unwrap()
        };
        let mut cache = BivariateParameterPairReplayCache::default();
        for skip in 0..3 {
            assert_eq!(
                crate::storage::with_refused_workspace(3, skip, || replay(&mut cache)),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(cache.parameter_lifts.iter().all(Option::is_none));
            assert_eq!(replay(&mut cache), Classification::Decided(true));
        }
    }
}

/// The independent positive roots x² = y³ = 1/2 annihilate x²+y³−1.
/// Reduction needs four ragged columns and a one-row transpose.
/// Refusing the original, transposed or reduced buffers must stop replay.
#[test]
fn bivariate_sign_retries_independent_remainders() {
    use crate::test_support::{bivariate, sqrt_half_parameter, strict_parameter};
    let query = bivariate(&[&[-1, 0, 0, 1], &[], &[1]]);
    let x = sqrt_half_parameter();
    let y = strict_parameter(vec![r!(-1), r!(0), r!(0), r!(2)], r!(0), r!(1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let reduce = || {
            bivariate_reduce_parameter_polynomials(&query, x.polynomial(), y.polynomial(), &policy)
                .unwrap()
        };
        for (slots, count) in [(4, 3), (3, 4), (1, 5)] {
            for skip in 0..count {
                assert_eq!(
                    crate::storage::with_refused_workspace(slots, skip, reduce),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
            }
        }
        assert_eq!(reduce(), Classification::Decided(bivariate(&[&[0]])));
        let sign = signed_bivariate_at_parameter_pair(
            &query,
            &BezierParameter2::Algebraic(x.clone()),
            &BezierParameter2::Algebraic(y.clone()),
            &policy,
        )
        .unwrap();
        assert_eq!(sign, Classification::Decided(RealSign::Zero));
    }
}

/// Both axes have degree below three. Even a pass-through must retain the
/// empty first row and the explicit trailing zero without publishing a prefix.
#[test]
fn lower_degree_remainder_retries_ragged_grid_storage() {
    use crate::test_support::{bivariate, strict_parameter};
    let grid = bivariate(&[&[], &[1, 2, 0]]);
    let root = strict_parameter(vec![r!(-1), r!(0), r!(0), r!(2)], r!(0), r!(1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for axis in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let reduce = || bivariate_reduce_axis(&grid, root.polynomial(), axis, &policy).unwrap();
            for slots in [2, 3] {
                assert_eq!(
                    crate::storage::with_refused_workspace(slots, 0, reduce),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
            }
            assert_eq!(reduce(), Classification::Decided(grid.clone()));
        }
    }
}

/// Unit offsets of translated parabolas have disjoint x ranges
/// `[−1,3]` and `[9,13]`. In either order, refuse the explicit weight
/// copy, the differential workspace and the three-point affine hull of
/// the homogeneous source. Only a completed retry can prove separation.
#[test]
fn parallel_pair_bounds_require_both_hulls() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for swap in [false, true] {
            let first = crate::test_support::homogeneous_parabola()
                .parallel_left(r!(1))
                .unwrap();
            let second = crate::QuadraticBezier2::new(pt!(10, 0), pt!(11, 0), pt!(12, 1))
                .parallel_left(r!(1))
                .unwrap();
            let (a, b) = if swap {
                (&second, &first)
            } else {
                (&first, &second)
            };
            first.source_power_basis().unwrap();
            second.source_power_basis().unwrap();
            let query =
                || parallel_pair_equation_system_with_tangent_fields(a, b, None, None, true, &ctx);
            assert!(matches!(
                crate::storage::refuse_workspace_for::<Real, _>(3, query),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(matches!(
                crate::storage::interrupt_workspace_for::<Real, _>(3, 1, None, query),
                Err(CurveError::StorageUnavailable)
            ));
            assert!(matches!(
                crate::storage::refuse_workspace_for::<crate::Point2, _>(3, query).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            assert!(matches!(query().unwrap(), Classification::Decided(None)));
        }
    }
}

/// The second parameter stays at zero and the lift is s=2/(-1).
/// For s³+t the cleared value is positive but the recovered sign is
/// negative. A failed exchange or power row cannot certify either sign.
#[test]
fn exchanged_lift_storage() {
    use crate::bezier_offset::refuse_matching_row;
    let equation = crate::test_support::bivariate(&[&[0, 1], &[], &[], &[1]]);
    let map = CurveIntersectionParameterLiftMap {
        cofactor_row: 0,
        numerator_coefficients: vec![2.into()],
        denominator_coefficients: vec![(-1).into()],
    };
    let retained = BezierParameter2::Exact(Real::zero());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let sign = || {
            signed_bivariate_on_parameter_lift(
                &equation,
                &retained,
                CurveResultantParameter::Second,
                &map,
                &policy,
            )
            .unwrap()
        };
        for length in [2, 4] {
            assert_eq!(
                refuse_matching_row::<Vec<Real>, _>(length, 0, sign),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(sign(), Classification::Decided(RealSign::Negative));
    }
}

/// Equal selectors restrict 1 + 3t⁶ − s¹⁰ to a single parameter.
/// A failed diagonal cannot fall through to independent replay.
/// At the selected cube root of 1/2 the value is positive.
#[test]
fn correlated_diagonal_storage() {
    use crate::bezier_offset::refuse_matching_row;
    let (_, x, _) = fixture();
    let incidence = crate::test_support::bivariate(&[&[0, 1], &[-1]]);
    let query = crate::test_support::bivariate(&[
        &[1, 0, 0, 0, 0, 0, 3],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[-1],
    ]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let sign = || {
            algebraic_selected_correlated_predicate_sign(&incidence, &query, &x, &x, &policy)
                .unwrap()
        };
        assert_eq!(
            refuse_matching_row::<Real, _>(11, 0, sign),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(sign(), Classification::Decided(RealSign::Positive));
    }
}

/// On a reflected pair, (s+t−1)(1+s⁷) vanishes. A refused final
/// restriction must survive both the box search and algebraic replay.
#[test]
fn reflected_diagonal_storage() {
    use crate::bezier_offset::refuse_matching_row;
    let (_, x, _) = fixture();
    let y = x.unit_complement().unwrap();
    let query =
        crate::test_support::bivariate(&[&[-1, 1], &[1], &[], &[], &[], &[], &[], &[-1, 1], &[1]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let sign = || signed_bivariate_at_parameter_pair(&query, &x, &y, &policy).unwrap();
        assert_eq!(
            refuse_matching_row::<Real, _>(10, 0, sign),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(sign(), Classification::Decided(RealSign::Zero));
    }
}

/// Trailing zero quadratic coefficients must leave the two linear cofactors
/// usable at x³ = 1/2. At x = 0 the maps for xy = 1 and xy = 2 have poles.
/// Only the original equations can directly reject that finite candidate.
#[test]
fn padded_lifts_preserve_selectors_and_poles() {
    use crate::test_support::bivariate;
    let ([mut first, mut second], retained, lifted) = fixture();
    first.coefficients[0].push(Real::zero());
    second.coefficients[0].push(Real::zero());
    let zero = BezierParameter2::Exact(Real::zero());
    let f = bivariate(&[&[-1], &[0, 1]]);
    let g = bivariate(&[&[-2], &[0, 1]]);
    let axis = CurveResultantParameter::First;
    let config = CurveIntersectionResultantConfig {
        max_resultant_degree: 0,
        ..Default::default()
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let result = evaluate_with_budget(policy.predicate_policy(), WorkBudget::UNLIMITED, || {
            let mut cache = None;
            let report =
                cached_linear_parameter_lifts(&first, &second, axis, config, &mut cache).unwrap();
            assert_eq!(report.maps.len(), 2);
            assert_eq!(
                parameter_pair_matches_linear_lift(report, &retained, &lifted, &policy).unwrap(),
                Classification::Decided(BivariateParameterPairReplay::LinearLift(axis, 0))
            );
            assert_eq!(
                parameter_pair_matches_linear_lift(report, &retained, &zero, &policy).unwrap(),
                Classification::Decided(BivariateParameterPairReplay::Rejected)
            );
            let mut poles = None;
            let report = cached_linear_parameter_lifts(&f, &g, axis, config, &mut poles).unwrap();
            assert_eq!(report.maps.len(), 2);
            assert_eq!(
                parameter_pair_matches_linear_lift(report, &zero, &zero, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::Boundary)
            );
            assert_eq!(
                replay_bivariate_parameter_pair(
                    &f,
                    &g,
                    &zero,
                    &zero,
                    &policy,
                    config,
                    &mut [poles, None]
                )
                .unwrap(),
                Classification::Decided(BivariateParameterPairReplay::Rejected)
            );
        });
        result.result.unwrap().certified().unwrap();
    }
}

/// Squared speed t²(1−t)² vanishes only at the two closed ends.
/// Refuse the padded input before normalization and the reduced
/// coefficient row before isolating the one-sided frames. On retry,
/// distinguish both endpoint roots from the interior zero of (2t−1)².
#[test]
fn endpoint_speed_storage() {
    let endpoints = [0, 0, 1, -2, 1, 0, 0].map(Real::from);
    let interior = [1, -4, 4].map(Real::from);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let range = CurveParameterRange2::unit();
        let check = || polynomial_roots_touch_only_range_endpoints(&endpoints, &range, &policy);
        assert_eq!(
            crate::storage::refuse_workspace_for::<Real, _>(endpoints.len(), check).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            crate::storage::refuse_workspace_for::<Real, _>(5, check).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(check().unwrap(), Classification::Decided(true));
        assert_eq!(
            polynomial_roots_touch_only_range_endpoints(&interior, &range, &policy).unwrap(),
            Classification::Decided(false)
        );
    }
}

/// Intersect the left unit parallel of (2s,0) with a constant (1,1).
/// Pad the target to distinguish the linear and squared coefficient
/// rows from scalar allocations. Refuse every row of the displacements,
/// tangent products, squares, weight and residual before an exact retry.
#[test]
fn parallel_rational_equation_storage() {
    let source = BezierParallelPowerBasisRef {
        x_numerator: &[r!(0), r!(2)],
        y_numerator: &[r!(0), r!(0)],
        weight: None,
    };
    let field = BezierParallelDifferential2 {
        tangent_x: vec![r!(2)],
        tangent_y: vec![r!(0)],
        tangent_derivative_x: vec![],
        tangent_derivative_y: vec![],
    };
    let row = |width: usize, constant: i32| {
        let mut values = vec![Real::zero(); width];
        values[0] = Real::from(constant);
        values
    };
    let other = RationalParametricCurve2::new(row(17, 1), row(17, 1), row(17, 1));
    let distance = Real::one();
    let build = || parallel_rational_intersection_equations(&source, &field, &distance, &other);
    // Each displacement takes 1 + 2 + 2 rows. The dot product takes 6 more.
    // Four three-row grids and two weight rows have the squared width.
    for (width, count) in [(17, 16), (33, 14)] {
        for skip in 0..count {
            assert!(matches!(
                refuse_matching_row::<Real, _>(width, skip, build),
                Err(CurveError::StorageUnavailable)
            ));
        }
    }
    let (dot, residual) = build().unwrap();
    assert_eq!(dot.coefficients, [row(17, 2), row(17, -4)]);
    assert_eq!(residual.coefficients, [row(33, 1), row(33, -4), row(33, 4)]);
}

/// At zero the first parabola has an eastward tangent and the second
/// points north. Both left unit parallels pass through (0,1). Require
/// the two squared projections, the norm equation and the signed sheet.
#[test]
fn parallel_pair_equation_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let first = crate::QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 1))
            .parallel_left(r!(1))
            .unwrap();
        let second = crate::QuadraticBezier2::new(pt!(1, 1), pt!(1, 2), pt!(2, 3))
            .parallel_left(r!(1))
            .unwrap();
        first.differential().unwrap();
        second.differential().unwrap();
        let build = || {
            parallel_pair_equation_system_with_tangent_fields(
                &first, &second, None, None, false, &policy,
            )
        };
        // Each speed needs two squares and a sum. The copies for
        // cross² W² and W² have three rows and one row respectively.
        for skip in 0..6 {
            assert!(matches!(
                crate::storage::interrupt_workspace_for::<Real, _>(3, skip, None, build),
                Err(CurveError::StorageUnavailable)
            ));
        }
        for rows in [3, 1] {
            assert!(matches!(
                crate::storage::refuse_workspace_for::<Vec<Real>, _>(rows, build),
                Err(CurveError::StorageUnavailable)
            ));
        }
        let system = crate::test_support::decided_ok(crate::test_support::check_rational_dispatch(
            (0, 2246),
            build,
        ))
        .unwrap();
        for equation in [
            &system.first_equation,
            &system.second_equation,
            &system.norm_equation,
        ] {
            assert_eq!(equation.coefficients[0][0], Real::zero());
        }
        let zero = BezierParameter2::Exact(Real::zero());
        assert!(crate::test_support::decided_ok(
            parallel_pair_component_selected_at(&system, &zero, &zero, &policy,)
        ));
    }
}
