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
                    Ordering::Equal => Status::NonContractiveDerivative,
                    Ordering::Greater => Status::ImageOutsideBox,
                };
                for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                    let report = certify_univariate_quadratic_krawczyk_box(
                        &analysis, &context, &bounds, policy,
                    )
                    .unwrap();
                    assert_eq!(report.rows.len(), 1);
                    assert_eq!(report.examined_rows, 1);
                    assert_eq!(report.certified_rows, usize::from(quarters < 4));
                    let row = &report.rows[0];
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
        assert_eq!(report.rows.len(), 3);
        assert_eq!(report.rows[1].status, Status::Undecided);
        assert_eq!((report.examined_rows, report.certified_rows), (3, 2));
        assert!(!report.all_examined_rows_certified());
        for (index, row) in report.rows.iter().enumerate() {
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
        (half.clone(), Status::NonContractiveDerivative),
        (half - hidden_positive(), Status::Undecided),
    ] {
        let bounds = [VariableBall {
            symbol: SymbolId(0),
            radius,
        }];
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report =
                certify_univariate_quadratic_krawczyk_box(&analysis, &context, &bounds, policy)
                    .unwrap();
            assert_eq!(report.rows[0].status, expected);
            assert_eq!(
                report.certified_rows,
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
            hypersolve::QuadraticIntervalError::NegativeVariableRadius {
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
        assert_eq!(empty.examined_rows, 0);
        assert!(empty.rows.is_empty());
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
        let row = &report.rows[0];
        assert_eq!(row.status, Status::UnboundCandidateSymbol { symbol });
        assert_eq!(row.candidate, None);
        assert_eq!(row.radius, Some(2.into()));
        let mut ctx = EvaluationContext::default();
        ctx.bind(symbol, 3.into());
        let report =
            certify_univariate_quadratic_krawczyk_box(&analysis, &ctx, &[], policy).unwrap();
        let row = &report.rows[0];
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
    assert_eq!((report.certified_rows, report.examined_rows), (0, 2));
    assert_eq!(report.rows.len(), 2);
    for (row, (index, status)) in report.rows.iter().zip([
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
