//! Selected branch sign, projection, qualification and replay fixtures.

use super::*;

/// Construct the exact rational bounds and coefficients used by these fixtures.
fn fraction(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Isolate the single algebraic root in the unit interval under the strict policy.
fn retained(coefficients: Vec<Real>) -> BezierAlgebraicParameter2 {
    let Classification::Decided(polynomial) =
        BezierParameterPolynomial::try_new_power_basis_with_policy(
            coefficients,
            &CurveContext::STRICT,
        )
        .unwrap()
    else {
        panic!("exact polynomial")
    };
    let Classification::Decided(roots) = polynomial
        .isolate_unit_interval_roots_with_policy(&CurveContext::STRICT)
        .unwrap()
    else {
        panic!("exact root isolation")
    };
    let [BezierParameter2::Algebraic(root)] = roots.as_slice() else {
        panic!("one irrational positive root")
    };
    root.clone()
}

/// Bind one of the two isolated fiber branches and drop external source owners before replay.
fn selected(
    coefficients: Vec<Real>,
    incidence: BivariatePolynomial,
    upper_branch: bool,
) -> BezierAlgebraicSelectedFiberParameter2 {
    let alpha = retained(coefficients);
    let authority = BezierAlgebraicSelectedFiberAuthority2::new(
        incidence,
        alpha.clone(),
        &CurveContext::STRICT,
    )
    .unwrap();
    let parameter = authority
        .parameter(IsolatedRootInterval {
            lower: if upper_branch {
                fraction(1, 2)
            } else {
                fraction(1, 4)
            },
            upper: if upper_branch {
                fraction(3, 4)
            } else {
                fraction(1, 2)
            },
            exact_root: None,
            distinct_root_count: 1,
        })
        .unwrap();
    drop(authority);
    drop(alpha);
    parameter
}

/// Supply the defining polynomial for the positive square root of one half.
fn base() -> Vec<Real> {
    vec![-fraction(1, 2), Real::zero(), Real::one()]
}

/// Scale the base incidence or its square, retaining both local branches.
fn incidence(gauge: i32, repeated: bool) -> BivariatePolynomial {
    // I=16(t-1/2)^2-alpha. Both selected branches are inside (1/4,3/4).
    let rows = if repeated {
        vec![vec![16, -128, 384, -512, 256], vec![-8, 32, -32], vec![1]]
    } else {
        vec![vec![4, -16, 16], vec![-1]]
    };
    BivariatePolynomial::new(
        rows.into_iter()
            .map(|r| r.into_iter().map(|n| Real::from(n * gauge)).collect())
            .collect(),
    )
}

/// Shift a fourth-degree identity whose residue is constant on both branches.
fn predicate(shift: i32) -> BivariatePolynomial {
    // On I=0 and alpha^2=1/2, (4t-2)^4-1/2+shift is exactly shift.
    BivariatePolynomial::new(vec![vec![
        fraction(31, 2) + Real::from(shift),
        Real::from(-128),
        Real::from(384),
        Real::from(-512),
        Real::from(256),
    ]])
}

/// Require the expected decided sign and a certified operation receipt.
fn assert_sign(
    parameter: &BezierAlgebraicSelectedFiberParameter2,
    predicate: &BivariatePolynomial,
    sign: RealSign,
    policy: &CurveContext,
) {
    let outcome = crate::evaluate_under(policy.predicate_policy(), || {
        parameter.predicate_sign(predicate, policy)
    });
    assert_eq!(outcome.certainty(), crate::CurveCertainty::Certified);
    assert_eq!(
        outcome.certified().unwrap().unwrap(),
        Classification::Decided(sign)
    );
}

/// Replay both branches and signed equation scales across strict and permissive queries.
#[test]
fn shifted_fiber_identities_preserve_both_branches_gauges_and_source_drop() {
    for gauge in [1, -7] {
        for upper in [false, true] {
            let point = selected(base(), incidence(gauge, false), upper);
            for policy in [
                CurveContext::STRICT,
                CurveContext::APPROXIMATE_512,
                CurveContext::STRICT,
            ] {
                for (shift, sign) in [
                    (-1, RealSign::Negative),
                    (0, RealSign::Zero),
                    (1, RealSign::Positive),
                ] {
                    assert_sign(&point, &predicate(shift), sign, &policy);
                }
                let branch = BivariatePolynomial::new(vec![vec![-fraction(1, 2), Real::one()]]);
                assert_sign(
                    &point,
                    &branch,
                    if upper {
                        RealSign::Positive
                    } else {
                        RealSign::Negative
                    },
                    &policy,
                );
            }
        }
    }
}

/// Changing the base square from one half to one third makes the former identity negative.
#[test]
fn changed_source_does_not_reuse_an_incidence_zero() {
    let point = selected(
        vec![-fraction(1, 3), Real::zero(), Real::one()],
        incidence(1, false),
        true,
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_sign(&point, &predicate(0), RealSign::Negative, &policy);
    }
}

/// Require the branch identity to vanish even for the doubled incidence.
#[test]
fn repeated_incidence_keeps_selected_zero_without_a_zero_quotient_residue() {
    for gauge in [1, -7] {
        for upper in [false, true] {
            let point = selected(base(), incidence(gauge, true), upper);
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                assert_sign(&point, &predicate(0), RealSign::Zero, &policy);
            }
        }
    }
}

/// Check an extraneous base factor and a quintic term that vanishes only on the selected base.
#[test]
fn reducible_base_and_specialized_degree_drop_keep_exact_selection() {
    // (alpha^2-1/2)(alpha-2), with only +sqrt(1/2) selected in the unit interval.
    let point = selected(
        vec![Real::one(), -fraction(1, 2), Real::from(-2), Real::one()],
        incidence(1, false),
        false,
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_sign(&point, &predicate(0), RealSign::Zero, &policy);
    }
    let alpha = retained(base());
    // The apparent quintic is t-alpha after specialization; leading degree drops.
    let equation = BivariatePolynomial::new(vec![
        vec![
            Real::zero(),
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            -fraction(1, 2),
        ],
        vec![-Real::one()],
        vec![
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
        ],
    ]);
    let point = BezierAlgebraicSelectedFiberAuthority2::new(equation, alpha, &CurveContext::STRICT)
        .unwrap()
        .parameter(IsolatedRootInterval {
            lower: fraction(1, 2),
            upper: Real::one(),
            exact_root: None,
            distinct_root_count: 1,
        })
        .unwrap();
    let query = BivariatePolynomial::new(vec![vec![-fraction(1, 2), Real::zero(), Real::one()]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_sign(&point, &query, RealSign::Zero, &policy);
    }
}

/// Retry a bounded sign decision on the same source and require a certified zero.
#[test]
fn bounded_pass_retry_keeps_the_exact_zero_and_qualification() {
    let point = selected(base(), incidence(1, false), true);
    let query = predicate(0);
    for policy in [
        CurveContext::STRICT,
        CurveContext::APPROXIMATE_512,
        CurveContext::STRICT,
    ] {
        let bounded = crate::evaluate_under(policy.predicate_policy(), || {
            policy.bounded_exact_predicate_pass(|| point.predicate_sign(&query, &policy))
        });
        assert_eq!(bounded.certainty(), crate::CurveCertainty::Certified);
        assert!(matches!(
            bounded.certified().unwrap().unwrap(),
            Classification::Uncertain(UncertaintyReason::Predicate)
                | Classification::Decided(RealSign::Zero)
        ));
        assert_sign(&point, &query, RealSign::Zero, &policy);
    }
}

/// Alternate policies on a terminally unresolved coefficient and inspect each certainty receipt.
#[test]
fn qualified_terminal_cannot_become_a_strict_fiber_zero() {
    let point = selected(base(), incidence(1, false), true);
    let query = BivariatePolynomial::new(vec![vec![
        crate::test_support::terminally_unresolved_zero(),
    ]]);
    for policy in [
        CurveContext::STRICT,
        CurveContext::APPROXIMATE_512,
        CurveContext::STRICT,
    ] {
        let outcome = crate::evaluate_under(policy.predicate_policy(), || {
            point.predicate_sign(&query, &policy)
        });
        if policy == CurveContext::STRICT {
            assert_eq!(outcome.certainty(), crate::CurveCertainty::Certified);
            assert!(matches!(
                outcome.certified().unwrap().unwrap(),
                Classification::Uncertain(_)
            ));
        } else {
            assert_eq!(
                outcome.certainty(),
                crate::CurveCertainty::Approximate512Consumed
            );
            assert_eq!(
                outcome.into_unverified().unwrap(),
                Classification::Decided(RealSign::Zero)
            );
        }
    }
}

/// Resolve both signs of a perturbation of magnitude two to the negative 120th power.
#[test]
fn nearby_nonzero_fiber_residues_remain_distinct() {
    let point = selected(base(), incidence(1, false), true);
    let mut epsilon = Real::one();
    for _ in 0..120 {
        epsilon = (epsilon / Real::from(2)).unwrap();
    }
    for (delta, expected) in [
        (epsilon.clone(), RealSign::Positive),
        (-epsilon, RealSign::Negative),
    ] {
        let mut query = predicate(0);
        query.coefficients[0][0] += delta;
        for policy in [
            CurveContext::STRICT,
            CurveContext::APPROXIMATE_512,
            CurveContext::STRICT,
        ] {
            assert_sign(&point, &query, expected, &policy);
        }
    }
}

/// Replay the expanded base equation through the nonrational cubic and the upper fiber branch.
#[test]
fn nonrational_coefficient_field_preserves_exact_zero() {
    let gamma = fraction(1, 2).sqrt().unwrap();
    // alpha^3+alpha=gamma has exactly one root in (0,1): its derivative
    // is positive, and its values at 0 and 1 have opposite signs.
    let point = selected(
        vec![-&gamma, Real::one(), Real::zero(), Real::one()],
        incidence(1, false),
        true,
    );
    // I=0 gives (4t-2)^2=alpha, so this expanded polynomial is zero.
    let query = BivariatePolynomial::new(vec![vec![
        Real::from(68) - gamma,
        Real::from(-784),
        Real::from(3856),
        Real::from(-10240),
        Real::from(15360),
        Real::from(-12288),
        Real::from(4096),
    ]]);
    for policy in [
        CurveContext::STRICT,
        CurveContext::APPROXIMATE_512,
        CurveContext::STRICT,
    ] {
        assert_sign(&point, &query, RealSign::Zero, &policy);
    }
}

/// A zero norm cannot isolate parameters. Both missing and explicit
/// coefficients must trigger the same component handling as a vertical fiber.
#[test]
fn empty_incidence_has_a_degenerate_quotient_projection() {
    let alpha = retained(base());
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = parameter_representation(&alpha, &policy).unwrap();
        for rows in [vec![], vec![vec![], vec![]], vec![vec![Real::zero()]]] {
            let equation = BivariatePolynomial::new(rows);
            let projection = algebraic_selected_quotient_ring_fiber_projection_with_max_degree(
                &equation, &root, 2, &range, &policy,
            )
            .unwrap();
            assert!(
                matches!(
                    projection,
                    Classification::Decided(ResultantParameterProjection::Degenerate)
                ),
                "{projection:?}"
            );
        }
    }
}

/// An incidence with no entries and an explicit zero both leave the whole fiber.
/// Exercise direct specialization, both orders of elimination and a ray
/// with and without enough quotient degree for the quadratic base.
#[test]
fn empty_incidence_keeps_the_whole_selected_fiber() {
    let alpha = retained(base());
    let range = CurveParameterRange2::unit();
    let algebraic = BezierParameter2::Algebraic(alpha.clone());
    let exact = BezierParameter2::Exact(fraction(1, 2));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for rows in [vec![], vec![vec![], vec![]], vec![vec![Real::zero()]]] {
            let equation = BivariatePolynomial::new(rows);
            let check = |projection| {
                assert!(
                    matches!(
                        projection,
                        Classification::Decided(BezierAlgebraicFiberProjection2::IdenticallyZero)
                    ),
                    "{projection:?}"
                )
            };
            for parameter in [&exact, &algebraic] {
                check(selected_fiber_parameters(&equation, parameter, &range, &policy).unwrap());
                check(
                    selected_parameter_fiber_parameters(
                        &equation, parameter, 8, 2, &range, &policy,
                    )
                    .unwrap(),
                );
            }
            let anchor = Real::one();
            let ray = BezierParameterRay2 {
                anchor: &anchor,
                direction: BezierParameterRayDirection2::Increasing,
                barrier: None,
            };
            for extension in [None, Some(ray)] {
                let domain = CurveParameterDomain2::new(&range, extension);
                for limit in [0, 2] {
                    let project = || {
                        crate::evaluate_under(policy.predicate_policy(), || {
                            algebraic_selected_fiber_parameters_with_incident_ray(
                                &equation, &alpha, domain, 8, limit, &policy,
                            )
                        })
                    };
                    #[cfg(feature = "dispatch-trace")]
                    let outcome = {
                        use hyperreal::dispatch_trace;
                        dispatch_trace::reset();
                        let outcome = dispatch_trace::with_recording(project);
                        assert_eq!(
                            dispatch_trace::take_trace().path_count(
                                "hypercurve",
                                "algebraic-selected-incident-fiber-projection",
                                "general-resultant-fallback",
                            ),
                            u64::from(limit == 0)
                        );
                        outcome
                    };
                    #[cfg(not(feature = "dispatch-trace"))]
                    let outcome = project();
                    check(outcome.certified().unwrap().unwrap());
                }
            }
        }
    }
}

/// The explicit zero sent to general elimination needs one row.
/// Refuse or cancel that row after the three-row defining grid and retry.
#[test]
fn empty_incidence_resultant_refusal_preserves_the_source() {
    let alpha = retained(base());
    let equation = BivariatePolynomial::new(Vec::new());
    let run = || selected_incidence_resultant(&equation, &alpha, 8);
    assert!(matches!(
        crate::storage::refuse_workspace_for::<Vec<Real>, _>(1, run),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    ));
    let token = crate::CancellationToken::new();
    let cancelled = crate::evaluate_with_cancellable_budget(
        CurveContext::STRICT.predicate_policy(),
        crate::WorkBudget::UNLIMITED,
        &token,
        || {
            let interrupted = crate::storage::interrupt_workspace_for::<Vec<Real>, _>(
                1,
                0,
                Some(token.clone()),
                run,
            );
            let report = crate::test_support::decided(interrupted);
            assert_eq!(
                report.status,
                CurveIntersectionResultantStatus::BudgetExhausted
            );
            assert!(report.resultant_coefficients.is_empty());
        },
    );
    assert_eq!(
        cancelled.result.unwrap_err().kind(),
        crate::WorkKind::Cancellation
    );
    let report = crate::test_support::decided(run());
    assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
    assert_eq!(report.resultant_coefficients, [Real::zero()]);
    assert!(equation.coefficients.is_empty());
}

/// At α²=1/2 the incidence t−α² has one parameter. Force the quotient path
/// below its matrix dimension, then consume the independent resultant fallback.
#[test]
fn a_quotient_degree_limit_preserves_the_general_incidence_projection() {
    let alpha = retained(base());
    let range = CurveParameterRange2::unit();
    let equation = BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::one()],
        vec![Real::zero()],
        vec![-Real::one()],
    ]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = parameter_representation(&alpha, &policy).unwrap();
        assert!(matches!(
            algebraic_selected_quotient_ring_fiber_projection_with_max_degree(
                &equation, &root, 1, &range, &policy
            )
            .unwrap(),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        ));
        let projection = algebraic_selected_fiber_parameters_with_incident_ray(
            &equation,
            &alpha,
            CurveParameterDomain2::new(&range, None),
            8,
            1,
            &policy,
        )
        .unwrap();
        let Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(parameters)) =
            projection
        else {
            panic!("expected finite projected parameters")
        };
        assert_eq!(parameters.len(), 1);
        assert_eq!(
            parameters[0]
                .cmp_by_refinement_with_policy(&BezierParameter2::Exact(fraction(1, 2)), &policy)
                .unwrap(),
            Classification::Decided(std::cmp::Ordering::Equal)
        );
    }
}

/// Once the base specializes to 1/2, the selected positive root of u² = 1/2
/// still needs native bisections. Denying the last one must stop publication.
#[test]
fn represented_base_refinement_keeps_the_native_work_denial() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};

    let half = fraction(1, 2);
    let base = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(vec![-half.clone(), Real::one()]).unwrap(),
        BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
    )
    .unwrap();
    let authority = BezierAlgebraicSelectedFiberAuthority2::new(
        BivariatePolynomial::new(vec![
            vec![Real::zero(), Real::zero(), Real::one()],
            vec![Real::from(-1)],
        ]),
        base,
        &CurveContext::STRICT,
    )
    .unwrap();
    assert_eq!(
        crate::test_support::decided_ok(authority.retained_parameter_refined(64)),
        BezierParameter2::Exact(half.clone())
    );
    let selected = authority
        .parameter(IsolatedRootInterval {
            lower: Real::zero(),
            upper: Real::one(),
            exact_root: None,
            distinct_root_count: 1,
        })
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let reference = with_budget(WorkBudget::UNLIMITED, || {
            selected.refined(8, &policy).unwrap()
        });
        let Classification::Decided(reference_root) = reference.result.unwrap() else {
            panic!("positive square root");
        };
        let budget = WorkBudget {
            refinements: reference.usage.refinements.checked_sub(1).unwrap(),
            ..WorkBudget::UNLIMITED
        };
        let limited = with_budget(budget, || {
            assert_eq!(
                selected.refined(8, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(limited.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let Classification::Decided(retry) = selected.refined(8, &policy).unwrap() else {
            panic!("unrestricted retry");
        };
        assert_eq!(retry.root(), reference_root.root());
        let (lo, hi) = retry.isolating_bounds();
        assert_eq!(lo, &fraction(181, 256));
        assert_eq!(hi, &fraction(182, 256));
    }
}

/// The bounded quotient norm must stop on work denial even when its general
/// fallback could immediately establish that the candidate set is empty.
#[test]
fn reduced_fiber_projection_preserves_denial_on_a_rootless_fiber() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};

    let alpha = BezierParameter2::Algebraic(retained(base()));
    let equation = BivariatePolynomial::new(vec![vec![Real::one(), Real::zero(), Real::one()]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let project = || {
            selected_parameter_fiber_parameters(
                &equation,
                &alpha,
                8,
                2,
                &CurveParameterRange2::unit(),
                &policy,
            )
            .unwrap()
        };
        let denied = with_budget(WorkBudget::ZERO, || {
            #[cfg(feature = "dispatch-trace")]
            let blocked = {
                hyperreal::dispatch_trace::reset();
                let value = hyperreal::dispatch_trace::with_recording(project);
                let trace = hyperreal::dispatch_trace::take_trace();
                assert_eq!(
                    trace.path_count(
                        "hypercurve",
                        "algebraic-selected-fiber-projection",
                        "general-resultant-fallback"
                    ),
                    0
                );
                value
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let blocked = project();
            assert!(
                matches!(
                    blocked,
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ),
                "{blocked:?}"
            );
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        assert!(
            matches!(project(), Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(roots)) if roots.is_empty())
        );
    }
}

/// At α² = 1/2 the fiber has isolated roots α and 2. At α² = 1/8
/// the same equation vanishes on the whole ray. The full base norm is zero in both cases.
#[test]
fn a_foreign_vertical_component_keeps_the_selected_finite_and_exterior_roots() {
    let x2 = |k: i32| vec![-fraction(1, k), Real::zero(), Real::one()];
    let polynomial =
        BezierParameterPolynomial::try_new_power_basis(polynomial_multiply(&x2(2), &x2(8)))
            .unwrap();
    let content = bivariate_outer_product(&x2(8), &[Real::one()]).unwrap();
    let repeated = bivariate_multiply(&content, &content);
    let diagonal =
        BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![Real::from(-1)]]);
    let two = bivariate_outer_product(&[Real::one()], &[Real::from(-2), Real::one()]).unwrap();
    let incidence = bivariate_multiply(&repeated, &bivariate_multiply(&diagonal, &two));
    let range = CurveParameterRange2::unit();
    let anchor = Real::one();
    for wide in [false, true] {
        let interval = if wide {
            (Real::zero(), fraction(1, 2))
        } else {
            (fraction(1, 2), Real::one())
        };
        let alpha = BezierAlgebraicParameter2::try_isolate(
            polynomial.clone(),
            BezierParameterInterval::try_new(interval.0, interval.1).unwrap(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (quotient_limit, resultant_limit) in [(4, 0), (0, 32)] {
                let finite = algebraic_selected_fiber_parameters_with_resultant_limit(
                    &incidence,
                    &alpha,
                    resultant_limit,
                    quotient_limit,
                    &range,
                    &policy,
                )
                .unwrap();
                if wide {
                    assert!(
                        matches!(
                            finite,
                            Classification::Decided(
                                BezierAlgebraicFiberProjection2::IdenticallyZero
                            )
                        ),
                        "{finite:?}"
                    );
                } else {
                    let Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(
                        finite_roots,
                    )) = finite
                    else {
                        panic!("selected finite roots: {finite:?}")
                    };
                    assert_eq!(finite_roots.len(), 1);
                    assert_eq!(
                        finite_roots[0]
                            .cmp_by_refinement_with_policy(
                                &BezierParameter2::Algebraic(alpha.clone()),
                                &policy
                            )
                            .unwrap(),
                        Classification::Decided(std::cmp::Ordering::Equal)
                    );
                }
                let domain = CurveParameterDomain2::new(
                    &range,
                    Some(BezierParameterRay2 {
                        anchor: &anchor,
                        direction: BezierParameterRayDirection2::Increasing,
                        barrier: None,
                    }),
                );
                let outcome = crate::policy::resolve_certified_operation(&policy, |p| {
                    algebraic_selected_fiber_parameters_with_incident_ray(
                        &incidence,
                        &alpha,
                        domain,
                        resultant_limit,
                        quotient_limit,
                        p,
                    )
                })
                .unwrap();
                assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
                if wide {
                    assert!(matches!(
                        outcome.value,
                        Classification::Decided(BezierAlgebraicFiberProjection2::IdenticallyZero)
                    ));
                } else {
                    let Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(roots)) =
                        outcome.value
                    else {
                        panic!(
                            "foreign vertical component hid isolated roots: {:?}",
                            outcome.value
                        )
                    };
                    assert_eq!(roots.len(), 2);
                    for (root, expected) in roots.iter().zip([
                        BezierParameter2::Algebraic(alpha.clone()),
                        BezierParameter2::Exact(Real::from(2)),
                    ]) {
                        assert_eq!(
                            root.cmp_by_refinement_with_policy(&expected, &policy)
                                .unwrap(),
                            Classification::Decided(std::cmp::Ordering::Equal)
                        );
                    }
                }
            }
        }
    }
}

/// On opposite sides of 1/2, p = t − 1/2 changes sign. At speeds 2 and 3,
/// p − p/2 and p − 2p have opposite signs, while p(1 + 2 + 3 − 6) vanishes.
#[test]
fn positive_and_inverse_speeds_retain_the_selected_branch() {
    let p = BivariatePolynomial::new(vec![vec![-fraction(1, 2), Real::one()]]);
    let negative = bivariate_scale(p.clone(), &Real::from(-1));
    let expression = BezierAlgebraicCuspTwoTermExpression2 {
        rational: p.clone(),
        radical: negative.clone(),
    };
    let two_normal = BezierParallelTwoNormalExpression2 {
        rational: p.clone(),
        center: p.clone(),
        candidate: p,
        product: negative,
    };
    let four = BivariatePolynomial::new(vec![vec![Real::from(4)]]);
    let nine = BivariatePolynomial::new(vec![vec![Real::from(9)]]);
    for (upper, inverse, positive) in [
        (false, RealSign::Negative, RealSign::Positive),
        (true, RealSign::Positive, RealSign::Negative),
    ] {
        let point = selected(base(), incidence(1, false), upper);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let outcome = crate::evaluate_under(policy.predicate_policy(), || {
                [
                    point.radical_sum_sign(&expression, &four, &policy).unwrap(),
                    point
                        .square_root_sum_sign(&expression, &four, &policy)
                        .unwrap(),
                    point
                        .two_normal_sum_sign(&two_normal, &four, &nine, &policy)
                        .unwrap(),
                ]
            });
            assert_eq!(outcome.certainty(), crate::CurveCertainty::Certified);
            assert_eq!(
                outcome.certified().unwrap(),
                [inverse, positive, RealSign::Zero].map(Classification::Decided)
            );
        }
    }
}

/// Select α² = 1/2 with α positive. The affine root of q·u = ±α lies
/// strictly inside its incident ray even when its compact isolator touches 0 or 1.
#[test]
fn compact_endpoint_evidence_preserves_the_incident_root_at_all_refinement_limits() {
    use hypersolve::work_budget::{WorkBudget, with_budget};

    for (q, direction, sign) in [
        (
            Real::from(1024),
            BezierParameterRayDirection2::Increasing,
            -1,
        ),
        (
            fraction(1, 1024),
            BezierParameterRayDirection2::Decreasing,
            1,
        ),
    ] {
        let incidence =
            BivariatePolynomial::new(vec![vec![Real::zero(), q], vec![Real::from(sign)]]);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let project = |base: &BezierAlgebraicParameter2| {
                selected_fiber_parameters_on_incident_ray(
                    &incidence,
                    base,
                    &Real::zero(),
                    direction,
                    None,
                    &policy,
                )
                .unwrap()
            };
            let alpha = retained(base());
            let reference = with_budget(WorkBudget::UNLIMITED, || project(&alpha));
            let Classification::Decided(Some(roots)) = reference.result.unwrap() else {
                panic!("expected the selected affine root");
            };
            assert_eq!(roots.len(), 1);
            for refinements in 0..reference.usage.refinements {
                let alpha = retained(base());
                let budget = WorkBudget {
                    refinements,
                    ..WorkBudget::UNLIMITED
                };
                let outcome = with_budget(budget, || {
                    let result = project(&alpha);
                    if hypersolve::work_budget::exhaustion().is_some() {
                        assert!(
                            matches!(
                                result,
                                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                            ),
                            "refinement limit {refinements}: {result:?}"
                        );
                    } else {
                        assert!(
                            matches!(result, Classification::Decided(Some(roots)) if roots.len() == 1)
                        );
                    }
                });
                if let Err(denial) = outcome.result {
                    assert_eq!(
                        denial.kind(),
                        hypersolve::work_budget::WorkKind::RootRefinement
                    );
                }
            }
        }
    }
}

/// Specializing x² = 1/2 lowers the target degree. Compactification then
/// contributes a root at the pole, while u = 0 is the excluded ray anchor.
#[test]
fn a_specialized_degree_drop_excludes_the_chart_pole_and_the_ray_anchor() {
    let alpha = retained(base());
    let leading = BivariatePolynomial::new(vec![
        vec![Real::one(), -fraction(1, 2)],
        vec![],
        vec![Real::zero(), Real::one()],
    ]);
    // u(u−2)[1 + (x²−1/2)u] has only u=2 on the open increasing ray.
    let incidence = bivariate_multiply(
        &leading,
        &BivariatePolynomial::new(vec![vec![Real::zero(), Real::from(-2), Real::one()]]),
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let Classification::Decided(Some(roots)) = selected_fiber_parameters_on_incident_ray(
            &incidence,
            &alpha,
            &Real::zero(),
            BezierParameterRayDirection2::Increasing,
            None,
            &policy,
        )
        .unwrap() else {
            panic!("expected one finite positive root");
        };
        let [root] = roots.as_slice() else {
            panic!("expected only u=2");
        };
        assert_eq!(
            root.order_to_real(&Real::from(2), &policy).unwrap(),
            Classification::Decided(std::cmp::Ordering::Equal)
        );
    }
}

/// Opposite roots of (4t−2)² = α sum to one. A denied strict sign or
/// membership proof must terminate before the terminal policy repeats it.
#[cfg(feature = "dispatch-trace")]
#[test]
fn paired_selected_roots_stop_after_a_denied_strict_pass() {
    use hyperreal::dispatch_trace;
    use hypersolve::work_budget::{WorkBudget, with_budget};

    let relation =
        BivariatePolynomial::new(vec![vec![Real::from(-1), Real::one()], vec![Real::one()]]);
    for membership in [false, true] {
        let run = |policy: &CurveContext| {
            let first = selected(base(), incidence(1, false), false);
            let second = selected(base(), incidence(1, false), true);
            let evaluate = || {
                if membership {
                    algebraic_selected_fiber_pair_projected_root(&first, &second, &relation, policy)
                        .unwrap()
                } else {
                    algebraic_selected_fiber_pair_predicate_sign(&first, &second, &relation, policy)
                        .unwrap()
                        .map(|s| s == RealSign::Zero)
                }
            };
            dispatch_trace::reset();
            let limited = with_budget(WorkBudget::ZERO, || {
                assert_eq!(
                    dispatch_trace::with_recording(evaluate),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert!(limited.result.is_err());
            let attempts = dispatch_trace::take_trace()
                .operation_count("hyperlimit", "resolve_real_sign_direct");
            assert!(attempts > 0);
            assert_eq!(evaluate(), Classification::Decided(true));
            attempts
        };
        assert_eq!(
            run(&CurveContext::STRICT),
            run(&CurveContext::APPROXIMATE_512)
        );
    }
}

/// Peeling the squared incidence must stop on refusal of either the
/// initial copy or the residual, or on cancellation during the copy.
/// Retry on both branches and check that
/// the simple root still obeys the original fourth-degree identity.
#[test]
fn axis_division_storage_selected_square() {
    use crate::bezier_offset::refuse_matching_row;
    for upper in [false, true] {
        let point = selected(base(), incidence(1, true), upper);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let simplify = || selected_fiber_simple_parameter(&point, &policy).unwrap();
            for skip in 0..2 {
                assert!(matches!(
                    refuse_matching_row::<Real, _>(5, skip, simplify),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                ));
            }
            let token = crate::CancellationToken::new();
            let stopped = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    // Cancel while copying the squared incidence, before
                    // the first square proof can publish a smaller equation.
                    let result = crate::storage::interrupt_workspace_for::<Real, _>(
                        5,
                        0,
                        Some(token.clone()),
                        simplify,
                    );
                    assert!(matches!(
                        result,
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    ));
                },
            );
            assert_eq!(
                stopped.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            let Classification::Decided(simple) = simplify() else {
                panic!("the squared incidence must simplify");
            };
            assert_sign(&simple, &predicate(0), RealSign::Zero, &policy);
            let derivative = bivariate_parameter_derivative(
                &simple.data.authority.data.incidence,
                CurveResultantParameter::Second,
            );
            // The positive leading coefficient in alpha selects -I.
            assert_sign(
                &simple,
                &derivative,
                if upper {
                    RealSign::Negative
                } else {
                    RealSign::Positive
                },
                &policy,
            );
        }
    }
}

/// For alpha²=1/2, alpha positive, the diagonal has just one
/// solution `t=alpha` on `[0,1]` and on the positive open ray.
/// The constant-base equation 2t−1=0 checks direct univariate isolation.
/// Interrupt both isolation and clipping. The next attempt must again
/// produce a positive zero of the original equation.
#[test]
fn ray_storage_selected_contacts() {
    use crate::test_support::{bivariate, decided_ok};
    /// Each reserved slot must carry the selected base and its isolator.
    type Contact = BezierAlgebraicSelectedFiberParameter2;
    let alpha = retained(base());
    let diagonal = bivariate(&[&[0, 1], &[-1]]);
    let linear = bivariate(&[&[-1, 2]]);
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let finite =
            |equation| selected_fiber_parameters_in_range(equation, &alpha, &range, &policy);
        let clipped = || finite(&diagonal);
        let direct = || finite(&linear);
        let exterior = || {
            selected_fiber_parameters_on_incident_ray(
                &diagonal,
                &alpha,
                &Real::zero(),
                BezierParameterRayDirection2::Increasing,
                None,
                &policy,
            )
        };
        for (project, skip, eq) in [
            (&clipped as &dyn Fn() -> _, 0, &diagonal),
            (&clipped, 1, &diagonal),
            (&direct, 0, &linear),
            (&exterior, 0, &diagonal),
        ] {
            let outcome =
                crate::storage::interrupt_workspace_for::<Contact, _>(1, skip, None, project);
            assert!(
                matches!(
                    outcome,
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ),
                "{outcome:?}"
            );
            let token = crate::CancellationToken::new();
            let cancelled = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let result = crate::storage::interrupt_workspace_for::<Contact, _>(
                        1,
                        skip,
                        Some(token.clone()),
                        project,
                    );
                    assert!(
                        matches!(
                            result,
                            Ok(Classification::Uncertain(
                                UncertaintyReason::BudgetExhausted
                            ))
                        ),
                        "expected cancellation at list {skip}, got {result:?}"
                    );
                },
            );
            assert_eq!(
                cancelled.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            let roots = decided_ok(project()).unwrap();
            let [root] = roots.as_slice() else {
                panic!("one selected root")
            };
            assert_eq!(decided_ok(root.predicate_sign(eq, &policy)), RealSign::Zero);
            assert_eq!(
                decided_ok(root.predicate_sign(&bivariate(&[&[0, 1]]), &policy)),
                RealSign::Positive
            );
        }
    }
}

/// The projected roots ±alpha include only the positive root on
/// the unit interval. Refusing the batch of isolators must stop replay.
#[test]
fn ray_storage_projection_cells() {
    use crate::test_support::{bivariate, decided_ok};
    let alpha = retained(base());
    let diagonal = bivariate(&[&[0, 1], &[-1]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            algebraic_selected_fiber_parameters_with_resultant_limit(
                &diagonal,
                &alpha,
                32,
                0,
                &CurveParameterRange2::unit(),
                &policy,
            )
        };
        let denied = crate::storage::refuse_workspace_for::<(&Real, &Real), _>(1, run);
        assert!(
            matches!(
                denied,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ),
            "{denied:?}"
        );
        let BezierAlgebraicFiberProjection2::Parameters(roots) = decided_ok(run()) else {
            panic!("finite roots")
        };
        let [root] = roots.as_slice() else {
            panic!("one positive root")
        };
        assert!(decided_ok(root.same_value(
            &BezierParameter2::Algebraic(alpha.clone()),
            &policy
        )));
    }
}

/// For t=alpha²=1/2 the norm (2t−1)² has one distinct root.
/// Refusing or cancelling the selected list must withhold this exact root.
#[test]
fn ray_storage_norm_list() {
    use crate::test_support::{bivariate, decided_ok};
    let alpha = retained(base());
    let equation = bivariate(&[&[0, 1], &[0], &[-1]]);
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = parameter_representation(&alpha, &policy).unwrap();
        let norm = decided_ok(BezierParameterPolynomial::try_new_power_basis_with_policy(
            vec![Real::one(), Real::from(-4), Real::from(4)],
            &policy,
        ));
        let project = || {
            algebraic_selected_parameters_from_norm(&equation, &root, norm.clone(), &range, &policy)
        };
        assert!(matches!(
            crate::storage::refuse_workspace_for::<BezierParameter2, _>(1, project),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let token = crate::CancellationToken::new();
        let cancelled = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                let result = crate::storage::interrupt_workspace_for::<BezierParameter2, _>(
                    1,
                    0,
                    Some(token.clone()),
                    project,
                );
                assert!(
                    matches!(
                        result,
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    ),
                    "{result:?}"
                );
            },
        );
        assert_eq!(
            cancelled.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        let ResultantParameterProjection::SelectedParameters(roots) = decided_ok(project()) else {
            panic!("finite selected fiber")
        };
        assert_eq!(roots.len(), 1);
        assert!(decided_ok(
            roots[0].same_value(&BezierParameter2::Exact(fraction(1, 2)), &policy)
        ));
    }
}
