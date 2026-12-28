//! A Krawczyk coordinate uses both a closed containment test and a strict
//! contraction test. Terminal rounding at either boundary can change its meaning.
use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, compare_reals};
use hyperreal::Real;
use hypersolve::{
    Constraint, Expr, MultivariateQuadraticKrawczykReport,
    MultivariateQuadraticKrawczykStatus as Status, Problem, SymbolId, VariableBall,
    certify_multivariate_quadratic_krawczyk_box, context_from_problem,
};
use std::cmp::Ordering;

include!("support/hidden_positive.rs");

include!("support/unresolved_comparison.rs");

/// Replay x² + x + c on a ball centered at zero through the coupled quadratic solver.
fn certify(c: Real, radius: Real, policy: PredicatePolicy) -> MultivariateQuadraticKrawczykReport {
    let mut problem = Problem::default();
    let symbol = SymbolId(0);
    problem.add_variable("x", Real::zero());
    let x = Expr::anonymous_symbol(symbol);
    problem.add_constraint(Constraint::equality(
        "x²+x+c",
        x.clone() * x.clone() + (x + Expr::real(c)),
    ));
    certify_multivariate_quadratic_krawczyk_box(
        &problem.analyze(),
        &context_from_problem(&problem),
        &[VariableBall { symbol, radius }],
        policy,
    )
}

/// Reject an approximate zero as evidence that a singleton contains a fixed point.
#[test]
fn point_box_requires_a_proof_of_containment() {
    let c = hidden_positive();
    assert!(matches!(
        compare_reals(&c, &Real::zero(), PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    // At the only point in the box, x = 0, the residual equals c > 0.
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = certify(c.clone(), Real::zero(), policy);
        assert_eq!(
            report.status(),
            Status::UndecidedContainment {
                reason: OPEN,
                symbol: SymbolId(0)
            }
        );
        assert!(!report.certified_unique_root());
    }
}

/// Check open contraction at one and preserve an undecided comparison just below it.
#[test]
fn strict_contraction_uses_the_exact_side_of_one() {
    let half = Real::from(2).powi_i64(-1).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        // With f(x)=x²+x, image radius = r² and derivative variation = 2r.
        for (radius, expected) in [
            (Real::zero(), Status::CertifiedUniqueRoot),
            (
                Real::from(2).powi_i64(-2).unwrap(),
                Status::CertifiedUniqueRoot,
            ),
            (
                half.clone(),
                Status::ContractionBoundAtLeastOne {
                    symbol: SymbolId(0),
                },
            ),
            (
                half.clone() - hidden_positive(),
                Status::UndecidedContraction {
                    reason: OPEN,
                    symbol: SymbolId(0),
                },
            ),
        ] {
            assert_eq!(certify(Real::zero(), radius, policy).status(), expected);
        }
    }
}

/// Require the coupled inverse to preserve an unresolved coefficient when y has zero radius.
#[test]
fn coupled_quadratic_rows_keep_the_inverse_relation() {
    let mut problem = Problem::default();
    let sx = SymbolId(0);
    let sy = SymbolId(1);
    problem.add_variable("x", Real::zero());
    problem.add_variable("y", Real::zero());
    let x = Expr::anonymous_symbol(sx);
    let y = Expr::anonymous_symbol(sy);
    let a = Expr::real(Real::from(2).powi_i64(-4).unwrap());
    problem.add_constraint(Constraint::equality(
        "x+x²/16-1",
        x.clone() + a * x.clone() * x.clone() - Expr::int(1),
    ));
    problem.add_constraint(Constraint::equality(
        "c*x+y+y²",
        Expr::real(hidden_positive()) * x + y.clone() + y.clone() * y,
    ));
    // y = 0 forces x = 0 in the second equation, which violates the first.
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    let bounds = [
        VariableBall {
            symbol: sx,
            radius: Real::from(2),
        },
        VariableBall {
            symbol: sy,
            radius: Real::zero(),
        },
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            certify_multivariate_quadratic_krawczyk_box(&analysis, &context, &bounds, policy)
                .status(),
            Status::UndecidedContainment {
                reason: OPEN,
                symbol: sy
            }
        );
    }
}

#[cfg(feature = "dispatch-trace")]
/// Pin the four certified rational comparisons for the contained singleton.
#[test]
fn exact_point_box_keeps_its_four_certified_comparisons() {
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        dispatch_trace::reset();
        let report = dispatch_trace::with_recording(|| certify(Real::zero(), Real::zero(), policy));
        assert_eq!(report.status(), Status::CertifiedUniqueRoot);
        let snapshot = dispatch_trace::take_trace();
        let counts: Vec<_> = snapshot
            .dispatch
            .iter()
            .filter(|e| e.layer == "hyperlimit" && e.operation == "compare_reals")
            .map(|e| (e.path, e.count))
            .collect();
        assert_eq!(counts, [("exact-rational", 4)]);
    }
}

/// For x² + x − 3/16 the fixed-point map is 3/16 − x². Its Taylor
/// displacement bound reaches the closed face at 1/4 and its derivative
/// has magnitude at most 1/2 throughout the box.
#[test]
fn taylor_image_reaches_a_closed_face_with_strict_contraction() {
    let quarter = Real::from(2).powi_i64(-2).unwrap();
    let sixteenth = &quarter * &quarter;
    let step = Real::from(3) * &sixteenth;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = certify(-step.clone(), quarter.clone(), policy);
        assert_eq!(report.status(), Status::CertifiedUniqueRoot);
        let [row] = report.residuals() else {
            panic!("expected one residual")
        };
        let [variable] = report.variables() else {
            panic!("expected one coordinate")
        };
        assert_eq!(row.residual, -step.clone());
        assert_eq!(row.remainder_radius, sixteenth);
        assert_eq!(variable.step, step);
        assert_eq!(variable.image_radius, quarter);
        assert_eq!(variable.contraction_bound, &quarter + &quarter);
    }
}

/// The same coordinate can lack either inclusion at a singleton or strict
/// contraction on a larger box. A caller needs to know which proof to retry.
#[test]
fn square_boundaries_keep_containment_and_contraction_distinct() {
    let half = Real::from(2).powi_i64(-1).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let point = certify(hidden_positive(), Real::zero(), policy);
        let wide = certify(Real::zero(), &half - hidden_positive(), policy);
        assert_ne!(point.status(), wide.status());
        for report in [point, wide] {
            assert_eq!(report.residuals().len(), 1);
            assert!(report.variables().is_empty());
            assert!(!report.certified_unique_root());
        }
    }
}

/// Subtracting the first equation from the second gives the fixed-point
/// map (−x², −y²) on the quarter box. Its infinity-norm Lipschitz constant
/// is 1/2. Taking absolute values before combining the rows bounds the
/// second image by 3/16 and its derivative by 3/2, losing cancellation.
#[test]
fn square_boundaries_can_miss_a_contracting_map() {
    let mut p = Problem::default();
    let sx = SymbolId::from(p.add_variable("x", Real::zero()));
    let sy = SymbolId::from(p.add_variable("y", Real::zero()));
    let row = |symbol| {
        let v = Expr::anonymous_symbol(symbol);
        v.clone() + v.powi(2)
    };
    p.add_constraint(Constraint::equality("x+x²", row(sx)));
    p.add_constraint(Constraint::equality("x+x²+y+y²", row(sx) + row(sy)));
    let r = Real::from(2).powi_i64(-2).unwrap();
    let b = [sx, sy].map(|symbol| VariableBall {
        symbol,
        radius: r.clone(),
    });
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let q = certify_multivariate_quadratic_krawczyk_box(
            &p.analyze(),
            &context_from_problem(&p),
            &b,
            policy,
        );
        assert_eq!(
            q.status(),
            Status::ContractionBoundAtLeastOne { symbol: sy }
        );
        assert!(!q.certified_unique_root());
        let [first, second] = q.residuals() else {
            panic!("expected both Taylor bounds")
        };
        assert_eq!(first.remainder_radius, &r * &r);
        assert_eq!(second.remainder_radius, Real::from(2) * &r * &r);
        let [accepted] = q.variables() else {
            panic!("only x passes both checks")
        };
        assert_eq!(accepted.symbol, sx);
        assert_eq!(accepted.contraction_bound, Real::from(2) * &r);
    }
}

/// On the quarter box, y+y²=0 forces y=0, so x+y=1/8 has the
/// unique solution (1/8, 0). The fixed-point map is (1/8+y², −y²).
/// The affine row contributes no remainder in either source order.
#[test]
fn square_mixed_rows_preserve_exact_coordinates_and_source_indices() {
    let quarter = Real::from(2).powi_i64(-2).unwrap();
    let eighth = Real::from(2).powi_i64(-3).unwrap();
    let square = &quarter * &quarter;
    for swap in [false, true] {
        let mut p = Problem::default();
        let x = SymbolId::from(p.add_variable("x", Real::zero()));
        let y = SymbolId::from(p.add_variable("y", Real::zero()));
        let var = Expr::anonymous_symbol;
        p.add_constraint(Constraint::equality(
            "sum",
            var(x) + var(y) - Expr::real(eighth.clone()),
        ));
        let mut inactive = Constraint::equality("ignored", var(x).powi(3));
        inactive.active = false;
        p.add_constraint(inactive);
        p.add_constraint(Constraint::equality("roots", var(y) + var(y).powi(2)));
        if swap {
            p.constraints.swap(0, 2);
        }
        let analysis = p.analyze();
        let ctx = context_from_problem(&p);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let run = |rx| {
                certify_multivariate_quadratic_krawczyk_box(
                    &analysis,
                    &ctx,
                    &[
                        VariableBall {
                            symbol: x,
                            radius: rx,
                        },
                        VariableBall {
                            symbol: y,
                            radius: quarter.clone(),
                        },
                    ],
                    policy,
                )
            };
            #[cfg(feature = "dispatch-trace")]
            let q = {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                let report = dispatch_trace::with_recording(|| run(quarter.clone()));
                let trace = dispatch_trace::take_trace();
                let counts: Vec<_> = trace
                    .dispatch
                    .iter()
                    .filter(|entry| {
                        entry.layer == "hyperlimit" && entry.operation == "compare_reals"
                    })
                    .map(|entry| (entry.path, entry.count))
                    .collect();
                assert_eq!(counts, [("exact-rational", if swap { 11 } else { 10 })]);
                report
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let q = run(quarter.clone());
            assert_eq!(q.status(), Status::CertifiedUniqueRoot);
            assert_eq!((q.variable_count(), q.assembled_row_count()), (2, 2));
            let [first, second] = q.residuals() else {
                panic!("expected the two active rows")
            };
            assert_eq!((first.constraint_index, second.constraint_index), (0, 2));
            let (sum, roots) = if swap {
                (second, first)
            } else {
                (first, second)
            };
            assert_eq!(sum.residual, -eighth.clone());
            assert_eq!(sum.remainder_radius, Real::zero());
            assert_eq!(roots.residual, Real::zero());
            assert_eq!(roots.remainder_radius, square);
            let [vx, vy] = q.variables() else {
                panic!("expected both coordinates")
            };
            assert_eq!((vx.symbol, vy.symbol), (x, y));
            assert_eq!(vx.step, eighth);
            assert_eq!(vy.step, Real::zero());
            assert_eq!(vx.image_radius, &eighth + &square);
            assert_eq!(vy.image_radius, square);
            for v in [vx, vy] {
                assert_eq!(v.contraction_bound, &quarter + &quarter);
            }
            let narrow = run(eighth.clone());
            assert_eq!(
                narrow.status(),
                Status::ImageBoundExceedsRadius { symbol: x }
            );
            assert_eq!(narrow.residuals(), q.residuals());
            assert!(narrow.variables().is_empty());
        }
    }
}

/// A constant equality is admitted but its gradient is zero. A cubic
/// prevents assembly, even when all candidate coordinates are bound.
#[test]
fn square_mixed_rows_preserve_failure_stage_and_assembly_progress() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut p = Problem::default();
        let x = SymbolId::from(p.add_variable("x", Real::zero()));
        let y = SymbolId::from(p.add_variable("y", Real::zero()));
        let var = Expr::anonymous_symbol;
        p.add_constraint(Constraint::equality("x", var(x)));
        p.add_constraint(Constraint::equality("unsupported", var(y).powi(3)));
        let ctx = context_from_problem(&p);
        let b = [x, y].map(|symbol| VariableBall {
            symbol,
            radius: Real::one(),
        });
        let run = |p: &Problem| {
            certify_multivariate_quadratic_krawczyk_box(&p.analyze(), &ctx, &b, policy)
        };
        let unsupported = run(&p);
        assert_eq!(
            unsupported.status(),
            Status::NonQuadraticRow {
                constraint_index: 1
            }
        );
        assert_eq!(unsupported.assembled_row_count(), 1);
        p.constraints[1] = Constraint::equality("zero", Expr::int(0));
        let singular = run(&p);
        assert_eq!(
            singular.status(),
            Status::SystemError(hypersolve::KrawczykSystemError::Singular { pivot: 1 })
        );
        assert_eq!(singular.assembled_row_count(), 2);
        for q in [unsupported, singular] {
            assert_eq!(q.variable_count(), 2);
            assert!(q.variables().is_empty() && q.residuals().is_empty());
            assert!(!q.certified_unique_root());
        }
    }
}
