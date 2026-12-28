//! Validate supplied variable radii before certifying a point or returning box evidence.

use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, compare_reals};
use hyperreal::Real;
use hypersolve::{
    Constraint, Expr, IntervalBoxCertificationPackage as Package,
    IntervalBoxCertificationStatus as Status, IntervalBoxError, Problem, SymbolId, VariableBall,
    certify_affine_interval_candidate, certify_interval_box_candidate,
    certify_multivariate_quadratic_interval_candidate, certify_quadratic_interval_candidate,
    context_from_problem,
};

include!("support/unresolved_comparison.rs");

/// Subtract 2⁻²⁰⁴⁸ from the exact zero given by the sine addition identity at e and one.
fn hidden_negative() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
        - Real::from(2).powi_i64(-2048).unwrap()
}

/// A rounded zero cannot admit a negative radius. Every box package must allow a valid retry.
#[test]
fn terminal_zero_cannot_validate_a_negative_box_radius() {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    problem.add_constraint(Constraint::equality("zero", Expr::int(0)));
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    let symbol = SymbolId(0);
    let bounds = [VariableBall {
        symbol,
        radius: hidden_negative(),
    }];
    assert!(matches!(
        compare_reals(
            &bounds[0].radius,
            &Real::zero(),
            PredicatePolicy::APPROXIMATE_512
        ),
        PredicateOutcome::Decided {
            value: std::cmp::Ordering::Equal,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            certify_affine_interval_candidate(&analysis, &context, &bounds, policy),
            Err(IntervalBoxError::UnknownVariableRadiusSign {
                symbol,
                reason: OPEN
            })
        );
        for result in [
            certify_quadratic_interval_candidate(&analysis, &context, &bounds, policy),
            certify_multivariate_quadratic_interval_candidate(&analysis, &context, &bounds, policy),
        ] {
            assert_eq!(
                result,
                Err(IntervalBoxError::UnknownVariableRadiusSign {
                    symbol,
                    reason: OPEN
                })
            );
        }
        for package in [
            Package::Affine,
            Package::UnivariateQuadratic,
            Package::MultivariateQuadratic,
        ] {
            let report = certify_interval_box_candidate(
                &analysis,
                &context,
                bounds.to_vec(),
                package,
                policy,
            );
            let error = IntervalBoxError::UnknownVariableRadiusSign {
                symbol,
                reason: OPEN,
            };
            assert_eq!(report.status(), Status::Failed(error));
            assert!(report.certification().is_none());
            assert!(error.to_string().contains("unknown variable radius sign"));
            assert_eq!(
                std::error::Error::source(&error).unwrap().downcast_ref(),
                Some(&OPEN)
            );
            // The same solver analysis and context remain usable after rejection.
            for radius in [0, 1] {
                let retry = certify_interval_box_candidate(
                    &analysis,
                    &context,
                    vec![VariableBall {
                        symbol,
                        radius: Real::from(radius),
                    }],
                    package,
                    policy,
                );
                assert_eq!(retry.status(), Status::Certified);
            }
        }
    }
}

/// All three Krawczyk packages must preserve uncertainty about the radius sign.
#[test]
fn krawczyk_packages_validate_the_box_before_using_a_radius() {
    use hypersolve::{
        AffineKrawczykStatus, MultivariateQuadraticKrawczykStatus, certify_affine_krawczyk_box,
        certify_multivariate_quadratic_krawczyk_box, certify_univariate_quadratic_krawczyk_box,
    };
    let symbol = SymbolId(0);
    let x = Expr::anonymous_symbol(symbol);
    let mut affine = Problem::default();
    affine.add_variable("x", Real::zero());
    affine.add_constraint(Constraint::equality("x", x.clone()));
    let mut quadratic = affine.clone();
    quadratic.constraints[0].residual = x.clone() * x.clone() + x;
    let a = affine.analyze();
    let q = quadratic.analyze();
    let context = context_from_problem(&affine);
    let bounds = [VariableBall {
        symbol,
        radius: hidden_negative(),
    }];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let linear = certify_affine_krawczyk_box(&a, &context, &bounds, policy);
        let univariate = certify_univariate_quadratic_krawczyk_box(&q, &context, &bounds, policy);
        let multivariate =
            certify_multivariate_quadratic_krawczyk_box(&q, &context, &bounds, policy);
        assert_eq!(
            (
                linear.status(),
                univariate.unwrap_err(),
                multivariate.status()
            ),
            (
                AffineKrawczykStatus::BoxError(IntervalBoxError::UnknownVariableRadiusSign {
                    symbol,
                    reason: OPEN
                }),
                IntervalBoxError::UnknownVariableRadiusSign {
                    symbol,
                    reason: OPEN
                },
                MultivariateQuadraticKrawczykStatus::BoxError(
                    IntervalBoxError::UnknownVariableRadiusSign {
                        symbol,
                        reason: OPEN
                    }
                )
            )
        );
    }
}

include!("support/hidden_positive.rs");

/// A strictly positive masked radius can have an unresolved sign, even though
/// the same explicit dyadic is admissible. Neither case proves invalid input.
#[test]
fn box_attempt_unresolved_radius_is_distinct_from_proved_negative() {
    let mut p = Problem::default();
    let symbol = SymbolId::from(p.add_variable("x", Real::zero()));
    p.add_constraint(Constraint::equality("zero", Expr::int(0)));
    let a = p.analyze();
    let ctx = context_from_problem(&p);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for package in [
            Package::Affine,
            Package::UnivariateQuadratic,
            Package::MultivariateQuadratic,
        ] {
            let run = |radius| {
                certify_interval_box_candidate(
                    &a,
                    &ctx,
                    vec![VariableBall { symbol, radius }],
                    package,
                    policy,
                )
            };
            let hidden = run(hidden_positive());
            let negative = run(-Real::one());
            assert_ne!(hidden.status(), negative.status());
            assert_eq!(
                hidden.status(),
                Status::Failed(IntervalBoxError::UnknownVariableRadiusSign {
                    symbol,
                    reason: OPEN
                })
            );
            assert_eq!(
                negative.status(),
                Status::Failed(IntervalBoxError::NegativeVariableRadius { symbol })
            );
            assert!(hidden.certification().is_none() && negative.certification().is_none());
            assert_eq!(
                run(Real::from(2).powi_i64(-2048).unwrap()).status(),
                Status::Certified
            );
        }
    }
}

/// Inspect the attempted report inside the scope before the budget wrapper discards it.
#[test]
fn box_attempt_withholds_proof_when_cancelled() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, consume, exhaustion, with_budget,
        with_cancellable_budget,
    };
    let token = CancellationToken::new();
    token.cancel();
    for populated in [true, false] {
        let mut p = Problem::default();
        let symbol = SymbolId::from(p.add_variable("x", Real::zero()));
        if populated {
            p.add_constraint(Constraint::equality(
                "point",
                Expr::anonymous_symbol(symbol),
            ));
        }
        let a = p.analyze();
        let ctx = context_from_problem(&p);
        let bounds = [VariableBall {
            symbol,
            radius: Real::zero(),
        }];
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let packages = [
                Package::Affine,
                Package::UnivariateQuadratic,
                Package::MultivariateQuadratic,
            ];
            let denied = || {
                let receipt = exhaustion().unwrap();
                let error = IntervalBoxError::WorkDenied(receipt);
                assert_eq!(
                    std::error::Error::source(&error).unwrap().downcast_ref(),
                    Some(&receipt)
                );
                for result in [
                    certify_affine_interval_candidate(&a, &ctx, &bounds, policy),
                    certify_quadratic_interval_candidate(&a, &ctx, &bounds, policy),
                    certify_multivariate_quadratic_interval_candidate(&a, &ctx, &bounds, policy),
                ] {
                    assert_eq!(result.unwrap_err(), error);
                }
                for package in packages {
                    let report =
                        certify_interval_box_candidate(&a, &ctx, bounds.to_vec(), package, policy);
                    assert_ne!(report.status(), Status::Certified);
                    assert_eq!(report.status(), Status::Failed(error));
                    assert_eq!(report.package(), package);
                    assert_eq!(report.variable_balls(), bounds);
                    assert!(report.certification().is_none());
                }
            };
            let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, denied);
            assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
            let exhausted = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                denied();
            });
            assert_eq!(
                exhausted.result.unwrap_err().kind(),
                WorkKind::RootRefinement
            );
            with_budget(WorkBudget::ZERO, || {
                for package in packages {
                    let report =
                        certify_interval_box_candidate(&a, &ctx, bounds.to_vec(), package, policy);
                    assert_eq!(
                        report.status(),
                        if populated {
                            Status::Certified
                        } else {
                            Status::Unknown
                        }
                    );
                    assert_eq!(
                        report.certification().unwrap().rows.len(),
                        usize::from(populated)
                    );
                }
            })
            .result
            .unwrap();
        }
    }
}

/// A quadratic gradient requires a bound center. A valid point retry on the same
/// analysis must be usable after either Taylor package reports the missing symbol.
#[test]
fn box_attempt_retains_missing_center_and_radius_order() {
    let mut p = Problem::default();
    let symbol = SymbolId::from(p.add_variable("x", Real::zero()));
    p.add_constraint(Constraint::equality(
        "square",
        Expr::anonymous_symbol(symbol).powi(2),
    ));
    let a = p.analyze();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for package in [Package::UnivariateQuadratic, Package::MultivariateQuadratic] {
            let balls = [Real::one(), Real::zero()].map(|radius| VariableBall { symbol, radius });
            let report = certify_interval_box_candidate(
                &a,
                &hypersolve::EvaluationContext::default(),
                balls.to_vec(),
                package,
                policy,
            );
            assert_eq!(
                report.status(),
                Status::Failed(IntervalBoxError::UnboundCandidateSymbol { symbol })
            );
            assert_eq!(report.variable_balls(), balls);
            assert!(report.certification().is_none());
            let retry = certify_interval_box_candidate(
                &a,
                &context_from_problem(&p),
                balls.to_vec(),
                package,
                policy,
            );
            assert_eq!(retry.status(), Status::Certified);
            assert!(retry.certification().unwrap().all_satisfied());
        }
    }
}

/// All packages enclose x over the unit box once. Only the affine
/// package sends the fixed zero-radius row through the ball filter.
#[cfg(feature = "dispatch-trace")]
#[test]
fn box_attempt_preserves_certified_comparison_counts() {
    use hyperreal::dispatch_trace;
    let mut p = Problem::default();
    let symbol = SymbolId::from(p.add_variable("x", Real::zero()));
    p.add_constraint(Constraint::equality(
        "point",
        Expr::anonymous_symbol(symbol),
    ));
    let a = p.analyze();
    let ctx = context_from_problem(&p);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for package in [
            Package::Affine,
            Package::UnivariateQuadratic,
            Package::MultivariateQuadratic,
        ] {
            for (radius, expected) in [
                (Real::zero(), Status::Certified),
                (Real::one(), Status::Unknown),
            ] {
                let uses_ball = package == Package::Affine || expected == Status::Unknown;
                let balls = vec![VariableBall { symbol, radius }];
                dispatch_trace::reset();
                let report = dispatch_trace::with_recording(|| {
                    certify_interval_box_candidate(&a, &ctx, balls, package, policy)
                });
                assert_eq!(report.status(), expected);
                let trace = dispatch_trace::take_trace();
                let counts = trace
                    .dispatch
                    .iter()
                    .filter(|entry| {
                        entry.layer == "hyperlimit" && entry.operation == "compare_reals"
                    })
                    .map(|entry| (entry.path, entry.count))
                    .collect::<Vec<_>>();
                if uses_ball {
                    assert_eq!(counts, [("exact-rational", 3)]);
                } else {
                    assert!(counts.is_empty());
                }
            }
        }
    }
}

/// A missing radius differs from a point box. Every supplied radius must
/// be valid even if the symbol is unused or a later entry replaces it.
#[test]
fn square_proofs_preserve_box_inputs_and_validation_order() {
    use hypersolve::{
        AffineKrawczykStatus as A, EvaluationContext, MultivariateQuadraticKrawczykStatus as Q,
        certify_affine_krawczyk_box, certify_multivariate_quadratic_krawczyk_box,
    };
    let mut affine = Problem::default();
    let symbol = SymbolId::from(affine.add_variable("x", Real::zero()));
    let x = Expr::anonymous_symbol(symbol);
    affine.add_constraint(Constraint::equality("x", x.clone()));
    let mut quadratic = affine.clone();
    quadratic.constraints[0].residual = x.powi(2) + Expr::anonymous_symbol(symbol);
    let a = affine.analyze();
    let q = quadratic.analyze();
    let context = context_from_problem(&affine);
    let absent = EvaluationContext::default();
    let unused = SymbolId(7);
    let point = VariableBall {
        symbol,
        radius: Real::zero(),
    };
    let wide = VariableBall {
        symbol,
        radius: Real::one(),
    };
    let negative = VariableBall {
        symbol,
        radius: -Real::one(),
    };
    let masked = VariableBall {
        symbol: unused,
        radius: hidden_positive(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let check = |ctx: &EvaluationContext, bounds: &[VariableBall], error: IntervalBoxError| {
            let linear = certify_affine_krawczyk_box(&a, ctx, bounds, policy);
            let coupled = certify_multivariate_quadratic_krawczyk_box(&q, ctx, bounds, policy);
            assert_eq!(linear.status(), A::BoxError(error));
            assert_eq!(coupled.status(), Q::BoxError(error));
            assert!(linear.steps().is_empty());
            assert!(coupled.variables().is_empty() && coupled.residuals().is_empty());
        };
        check(
            &context,
            &[],
            IntervalBoxError::MissingVariableRadius { symbol },
        );
        check(
            &absent,
            std::slice::from_ref(&point),
            IntervalBoxError::UnboundCandidateSymbol { symbol },
        );
        check(
            &context,
            &[negative.clone(), point.clone(), masked.clone()],
            IntervalBoxError::NegativeVariableRadius { symbol },
        );
        check(
            &context,
            &[masked.clone(), negative.clone()],
            IntervalBoxError::UnknownVariableRadiusSign {
                symbol: unused,
                reason: OPEN,
            },
        );
        // For x²+x the derivative variation is 2r. Only the final radius
        // determines whether this coordinate passes strict contraction.
        for (bounds, expected) in [
            (
                [point.clone(), wide.clone()],
                Q::ContractionBoundAtLeastOne { symbol },
            ),
            ([wide.clone(), point.clone()], Q::CertifiedUniqueRoot),
        ] {
            let linear = certify_affine_krawczyk_box(&a, &context, &bounds, policy);
            assert_eq!(linear.status(), A::CertifiedUniqueRoot);
            assert_eq!(linear.steps()[0].radius, bounds[1].radius);
            let coupled =
                certify_multivariate_quadratic_krawczyk_box(&q, &context, &bounds, policy);
            assert_eq!(coupled.status(), expected);
        }
    }
}
