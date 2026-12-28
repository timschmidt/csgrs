//! For k((x-t)²-n), the roots are t ± sqrt(n). At either root, a ball of
//! radius m*sqrt(n) has contraction factor m and image radius m²*sqrt(n).
#[path = "support/represented_roots.rs"]
mod oracle;

use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, compare_reals};
use hyperreal::Real;
use hypersolve::{
    Constraint, EvaluationContext, Expr, Problem, QuadraticKrawczykStatus as Status, SymbolId,
    VariableBall, certify_univariate_quadratic_krawczyk_box, context_from_problem,
};
use std::cmp::Ordering;

include!("support/hidden_positive.rs");

include!("support/unresolved_comparison.rs");

/// Check translated radical roots under sign changes, scaling, and both sides of the strict contraction boundary.
#[test]
fn algebraic_center_and_radius_preserve_the_signed_derivative_and_original_equation() {
    for (n, translation, scale) in [(2, 0, 1_i64), (3, -5, -2), (5, 4, 3)] {
        let root = oracle::sqrt(n);
        for sign in [-1_i64, 1] {
            let center = Real::from(translation) + Real::from(sign) * &root;
            let mut problem = Problem::default();
            let symbol = SymbolId::from(problem.add_variable("x", center.clone()));
            let shifted = Expr::anonymous_symbol(symbol) - Expr::int(translation);
            let original = Expr::int(scale) * (shifted.clone() * shifted - Expr::int(n));
            problem.add_constraint(Constraint::equality(
                "translated quadratic",
                original.clone(),
            ));
            let analysis = problem.analyze();
            let context = context_from_problem(&problem);
            // The image is contained up to and including m = 1. Contraction is strict.
            for quarters in [0_i64, 1, 3, 4, 5, 8] {
                let radius = &root * oracle::q(quarters, 4);
                let bounds = [VariableBall {
                    symbol,
                    radius: radius.clone(),
                }];
                let expected = match quarters.cmp(&4) {
                    Ordering::Less => Status::CertifiedUniqueRoot,
                    Ordering::Equal => Status::ContractionBoundAtLeastOne,
                    Ordering::Greater => Status::ImageBoundExceedsRadius,
                };
                for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                    let report = certify_univariate_quadratic_krawczyk_box(
                        &analysis, &context, &bounds, policy,
                    )
                    .unwrap();
                    assert_eq!(report.rows().len(), 1);
                    assert_eq!(report.certified_rows(), usize::from(quarters < 4));
                    let row = &report.rows()[0];
                    assert_eq!(row.status, expected, "{n} {scale} {sign} {quarters}");
                    assert_eq!((row.constraint_index, row.symbol), (0, Some(symbol)));
                    let step = row.step.as_ref().unwrap();
                    let mut replay = EvaluationContext::default();
                    replay.bind(symbol, row.candidate.as_ref().unwrap() + step);
                    let replayed = original.eval_real(replay.bindings()).unwrap();
                    // The independent values use the factored source and the known
                    // root. A translated radical can need a proof of equality even
                    // when the computed residual has no structural zero flag.
                    for (field, actual, expected) in [
                        ("center", row.candidate.as_ref().unwrap(), center.clone()),
                        ("radius", row.radius.as_ref().unwrap(), radius.clone()),
                        ("residual", row.residual.as_ref().unwrap(), Real::zero()),
                        ("step", step, Real::zero()),
                        (
                            "derivative",
                            row.derivative.as_ref().unwrap(),
                            Real::from(2 * scale * sign) * &root,
                        ),
                        (
                            "remainder",
                            row.remainder_radius.as_ref().unwrap(),
                            &root * oracle::q(quarters * quarters, 16),
                        ),
                        (
                            "numerator",
                            row.contraction_numerator.as_ref().unwrap(),
                            Real::from(2 * scale.abs()) * &radius,
                        ),
                        (
                            "denominator",
                            row.contraction_denominator.as_ref().unwrap(),
                            Real::from(2 * scale.abs()) * &root,
                        ),
                        ("replayed residual", &replayed, Real::zero()),
                    ] {
                        assert!(
                            matches!(
                                compare_reals(actual, &expected, PredicatePolicy::STRICT),
                                PredicateOutcome::Decided {
                                    value: Ordering::Equal,
                                    certainty: Certainty::Exact | Certainty::Filtered,
                                    ..
                                }
                            ),
                            "{field}, n={n}, k={scale}, sign={sign}, quarters={quarters}"
                        );
                    }
                }
            }
        }
    }
}

/// Build one equation x² + x + c per supplied constant at the common center zero.
fn quadratic_rows(constants: &[Real]) -> Problem {
    let mut problem = Problem::default();
    let x = Expr::anonymous_symbol(problem.add_variable("x", Real::zero()).into());
    for c in constants {
        problem.add_constraint(Constraint::equality(
            "quadratic",
            x.clone() * x.clone() + (x.clone() + Expr::real(c.clone())),
        ));
    }
    problem
}

/// A hidden positive residual at the only point in a box must block certification for the mixed batch.
#[test]
fn a_rootless_point_row_cannot_certify_the_batch() {
    let c = hidden_positive();
    assert!(matches!(
        compare_reals(&c, &Real::zero(), PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    // The middle row has residual c > 0 at the only candidate point.
    let problem = quadratic_rows(&[Real::zero(), c, Real::zero()]);
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    let bounds = [VariableBall {
        symbol: SymbolId(0),
        radius: Real::zero(),
    }];
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let report =
            certify_univariate_quadratic_krawczyk_box(&analysis, &context, &bounds, policy)
                .unwrap();
        assert_eq!(report.rows().len(), 3);
        assert_eq!(
            report.rows()[1].status,
            Status::UndecidedBounds {
                containment: Some(OPEN),
                contraction: None
            }
        );
        assert_eq!((report.rows().len(), report.certified_rows()), (3, 2));
        assert!(!report.all_examined_rows_certified());
        for (index, row) in report.rows().iter().enumerate() {
            assert_eq!(row.constraint_index, index);
            if index != 1 {
                assert_eq!(row.status, Status::CertifiedUniqueRoot);
            }
        }
    }
}

/// Check equality at the half-unit contraction boundary and unresolved comparison just below it.
#[test]
fn strict_contraction_distinguishes_the_boundary_from_an_unresolved_radius() {
    let p = quadratic_rows(&[Real::zero()]);
    let analysis = p.analyze();
    let context = context_from_problem(&p);
    // For x²+x at zero the derivative variation is 2r and the denominator is 1.
    let half = Real::from(2).powi_i64(-1).unwrap();
    for (radius, expected) in [
        (Real::zero(), Status::CertifiedUniqueRoot),
        (half.clone(), Status::ContractionBoundAtLeastOne),
        (
            half - hidden_positive(),
            Status::UndecidedBounds {
                containment: Some(OPEN),
                contraction: Some(OPEN),
            },
        ),
    ] {
        let bounds = [VariableBall {
            symbol: SymbolId(0),
            radius,
        }];
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report =
                certify_univariate_quadratic_krawczyk_box(&analysis, &context, &bounds, policy)
                    .unwrap();
            assert_eq!(report.rows()[0].status, expected);
            assert_eq!(
                report.certified_rows(),
                usize::from(expected == Status::CertifiedUniqueRoot)
            );
        }
    }
}

#[cfg(feature = "dispatch-trace")]
/// Keep the four rational comparisons used by the certified point-box path.
#[test]
fn rational_point_keeps_the_certified_comparison_sequence() {
    use hyperreal::dispatch_trace;
    let p = quadratic_rows(&[Real::zero()]);
    let analysis = p.analyze();
    let context = context_from_problem(&p);
    let bounds = [VariableBall {
        symbol: SymbolId(0),
        radius: Real::zero(),
    }];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        dispatch_trace::reset();
        let report = dispatch_trace::with_recording(|| {
            certify_univariate_quadratic_krawczyk_box(&analysis, &context, &bounds, policy).unwrap()
        });
        assert!(report.all_examined_rows_certified());
        let trace = dispatch_trace::take_trace();
        let counts: Vec<_> = trace
            .dispatch
            .iter()
            .filter(|e| e.layer == "hyperlimit" && e.operation == "compare_reals")
            .map(|e| (e.path, e.count))
            .collect();
        assert_eq!(counts, [("exact-rational", 4)]);
    }
}

/// Radius validation precedes the row loop, even when there are no source constraints.
#[test]
fn invalid_box_cannot_create_a_constraint_in_an_empty_problem() {
    let p = Problem::default();
    let bounds = [VariableBall {
        symbol: SymbolId(19),
        radius: (-1).into(),
    }];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = certify_univariate_quadratic_krawczyk_box(
            &p.analyze(),
            &EvaluationContext::default(),
            &bounds,
            policy,
        )
        .unwrap_err();
        assert_eq!(
            report,
            hypersolve::IntervalBoxError::NegativeVariableRadius {
                symbol: SymbolId(19)
            }
        );
        let empty = certify_univariate_quadratic_krawczyk_box(
            &p.analyze(),
            &EvaluationContext::default(),
            &[],
            policy,
        )
        .unwrap();
        assert_eq!(empty.rows().len(), 0);
        assert!(empty.rows().is_empty());
        assert!(!empty.all_examined_rows_certified());
    }
}

/// Keep the supplied radius even when the center is absent, and distinguish a missing
/// radius from a supplied point box when retrying the same problem.
#[test]
fn incomplete_box_rows_only_report_available_evidence() {
    let p = quadratic_rows(&[Real::zero()]);
    let analysis = p.analyze();
    let symbol = SymbolId(0);
    let bounds = [VariableBall {
        symbol,
        radius: 2.into(),
    }];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = certify_univariate_quadratic_krawczyk_box(
            &analysis,
            &EvaluationContext::default(),
            &bounds,
            policy,
        )
        .unwrap();
        let row = &report.rows()[0];
        assert_eq!(row.status, Status::UnboundCandidateSymbol { symbol });
        assert_eq!(row.candidate, None);
        assert_eq!(row.radius, Some(2.into()));
        let mut ctx = EvaluationContext::default();
        ctx.bind(symbol, 3.into());
        let report =
            certify_univariate_quadratic_krawczyk_box(&analysis, &ctx, &[], policy).unwrap();
        let row = &report.rows()[0];
        assert_eq!(row.status, Status::MissingVariableRadius { symbol });
        assert_eq!(row.candidate, Some(3.into()));
        assert_eq!(row.radius, None);
        assert_eq!(row.residual, None);
        assert_eq!(row.derivative, None);
    }
}

/// Non-equalities and unsupported equations keep their source indices, with no invented
/// univariate symbol or measurements. Inactive rows contribute no report entry.
#[test]
fn inapplicable_rows_retain_only_their_source_provenance() {
    let mut p = quadratic_rows(&[0.into(), 1.into()]);
    p.constraints[0].active = false;
    p.constraints[1].kind = hypersolve::ConstraintKind::GreaterThan;
    p.add_constraint(Constraint::equality(
        "cubic",
        Expr::anonymous_symbol(SymbolId(0)).powi(3),
    ));
    let report = certify_univariate_quadratic_krawczyk_box(
        &p.analyze(),
        &context_from_problem(&p),
        &[VariableBall {
            symbol: SymbolId(0),
            radius: Real::zero(),
        }],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!((report.certified_rows(), report.rows().len()), (0, 2));
    assert_eq!(report.rows().len(), 2);
    for (row, (index, status)) in report.rows().iter().zip([
        (
            1,
            Status::NonEqualityRow {
                constraint_index: 1,
            },
        ),
        (
            2,
            Status::NonQuadraticRow {
                constraint_index: 2,
            },
        ),
    ]) {
        assert_eq!((row.constraint_index, &row.status), (index, &status));
        assert_eq!(row.symbol, None);
        assert_eq!(row.candidate, None);
        assert_eq!(row.radius, None);
        assert_eq!(row.residual, None);
        assert_eq!(row.derivative, None);
        assert!(row.step.is_none() && row.remainder_radius.is_none());
        assert!(row.contraction_numerator.is_none() && row.contraction_denominator.is_none());
    }
}

/// At zero, x² + bx has derivative b. Only a proved zero rules out inversion.
#[test]
fn scalar_proof_derivative_distinguishes_zero_from_an_unresolved_nonzero() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let classify = |b: Real| {
            let mut p = Problem::default();
            let symbol = SymbolId::from(p.add_variable("x", Real::zero()));
            let x = Expr::anonymous_symbol(symbol);
            p.add_constraint(Constraint::equality(
                "roots",
                x.clone() * x.clone() + Expr::real(b) * x,
            ));
            let bounds = [VariableBall {
                symbol,
                radius: Real::zero(),
            }];
            let result = certify_univariate_quadratic_krawczyk_box(
                &p.analyze(),
                &context_from_problem(&p),
                &bounds,
                policy,
            )
            .unwrap();
            result.rows()[0].clone()
        };
        let zero = classify(Real::zero());
        let hidden = classify(hidden_positive());
        assert_ne!(zero.status, hidden.status);
        assert_eq!(zero.status, Status::ZeroDerivative);
        assert_eq!(hidden.status, Status::UndecidedDerivative(OPEN));
        for row in [zero, hidden] {
            assert_eq!(row.residual, Some(Real::zero()));
            assert!(row.derivative.is_some());
            assert!(row.step.is_none() && row.remainder_radius.is_none());
            assert!(row.contraction_numerator.is_none() && row.contraction_denominator.is_none());
        }
        let tiny = classify(Real::from(2).powi_i64(-2048).unwrap());
        assert_eq!(tiny.status, Status::CertifiedUniqueRoot);
        assert_eq!(tiny.step, Some(Real::zero()));
    }
}

/// Observe both operations inside denied scopes and retry on the same analyzed rows.
#[test]
fn scalar_proof_denial_precedes_publication() {
    use hypersolve::{
        IntervalBoxError, certify_univariate_quadratic_alpha,
        work_budget::{
            CancellationToken, WorkBudget, WorkKind, consume, exhaustion, with_budget,
            with_cancellable_budget,
        },
    };
    for p in [quadratic_rows(&[]), quadratic_rows(&[Real::zero()])] {
        let a = p.analyze();
        let ctx = context_from_problem(&p);
        let bounds = [VariableBall {
            symbol: SymbolId(0),
            radius: Real::zero(),
        }];
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let denied = || {
                let receipt = exhaustion().unwrap();
                let k = certify_univariate_quadratic_krawczyk_box(&a, &ctx, &bounds, policy)
                    .unwrap_err();
                assert_eq!(k, IntervalBoxError::WorkDenied(receipt));
                assert_eq!(
                    std::error::Error::source(&k).unwrap().downcast_ref(),
                    Some(&receipt)
                );
                assert_eq!(
                    certify_univariate_quadratic_alpha(&a, &ctx, policy).unwrap_err(),
                    receipt
                );
            };
            let token = CancellationToken::new();
            token.cancel();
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
                let k =
                    certify_univariate_quadratic_krawczyk_box(&a, &ctx, &bounds, policy).unwrap();
                let r = certify_univariate_quadratic_alpha(&a, &ctx, policy).unwrap();
                assert_eq!(k.all_examined_rows_certified(), !p.constraints.is_empty());
                assert_eq!(r.all_examined_rows_certified(), !p.constraints.is_empty());
                assert_eq!(
                    (k.certified_rows(), r.certified_rows()),
                    (p.constraints.len(), p.constraints.len())
                );
            })
            .result
            .unwrap();
        }
    }
}

/// At zero, x²+x and x²+x−1/16 both pass the alpha test and the quarter-unit
/// box test. Subtracting the equations gives 1/16 = 0, so there is no common root.
#[test]
fn scalar_proof_summaries_count_independent_roots() {
    let p = quadratic_rows(&[Real::zero(), oracle::q(-1, 16)]);
    let a = p.analyze();
    let ctx = context_from_problem(&p);
    let bounds = [VariableBall {
        symbol: SymbolId(0),
        radius: oracle::q(1, 4),
    }];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let k = certify_univariate_quadratic_krawczyk_box(&a, &ctx, &bounds, policy).unwrap();
        let r = hypersolve::certify_univariate_quadratic_alpha(&a, &ctx, policy).unwrap();
        assert!(k.all_examined_rows_certified() && r.all_examined_rows_certified());
        assert_eq!((k.certified_rows(), r.certified_rows()), (2, 2));
        for (i, expected) in [Real::zero(), oracle::q(-1, 16)].into_iter().enumerate() {
            assert_eq!(k.rows()[i].residual.as_ref(), Some(&expected));
            assert_eq!(r.rows()[i].residual.as_ref(), Some(&expected));
        }
    }
}

/// The alpha batch skips inequalities and unsupported rows. Krawczyk keeps
/// their diagnostics. Deactivating a supported row removes it from both.
#[test]
fn scalar_proof_selection_preserves_original_indices() {
    let mut p = quadratic_rows(&[0.into(), 0.into(), 0.into(), 1.into()]);
    p.constraints[0].active = false;
    p.constraints[1].kind = hypersolve::ConstraintKind::GreaterThan;
    p.add_constraint(Constraint::equality(
        "cubic",
        Expr::anonymous_symbol(SymbolId(0)).powi(3),
    ));
    let bounds = [VariableBall {
        symbol: SymbolId(0),
        radius: Real::zero(),
    }];
    let a = p.analyze();
    let ctx = context_from_problem(&p);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = hypersolve::certify_univariate_quadratic_alpha(&a, &ctx, policy).unwrap();
        let k = certify_univariate_quadratic_krawczyk_box(&a, &ctx, &bounds, policy).unwrap();
        assert_eq!(
            alpha
                .rows()
                .iter()
                .map(|row| row.constraint_index)
                .collect::<Vec<_>>(),
            [2, 3]
        );
        assert_eq!(
            k.rows()
                .iter()
                .map(|row| row.constraint_index)
                .collect::<Vec<_>>(),
            [1, 2, 3, 4]
        );
        assert_eq!((alpha.certified_rows(), k.certified_rows()), (1, 1));
        assert!(!alpha.all_examined_rows_certified());
        assert!(!k.all_examined_rows_certified());
    }
}

/// For x² + x − 1/4 on [−1/4, 1/4], the fixed-point map sends x to
/// 1/4 − x². Its exact image [3/16, 1/4] fits. The derivative-interval
/// bound adds 1/8 to the step magnitude, so this sufficient test fails.
#[test]
fn scalar_proof_image_bound_can_exceed_a_contained_image() {
    let r = Real::from(2).powi_i64(-2).unwrap();
    let p = quadratic_rows(&[-r.clone()]);
    let a = p.analyze();
    let ctx = context_from_problem(&p);
    let b = [VariableBall {
        symbol: SymbolId(0),
        radius: r.clone(),
    }];
    let actual_lower = &r - &r * &r;
    assert_eq!(
        actual_lower,
        Real::from(3) * Real::from(2).powi_i64(-4).unwrap()
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = certify_univariate_quadratic_krawczyk_box(&a, &ctx, &b, policy).unwrap();
        let row = &report.rows()[0];
        assert_eq!(row.status, Status::ImageBoundExceedsRadius);
        assert_eq!(row.step.as_ref(), Some(&r));
        assert_eq!(
            row.remainder_radius,
            Some(Real::from(2).powi_i64(-3).unwrap())
        );
        assert!(!report.all_examined_rows_certified());
    }
}
