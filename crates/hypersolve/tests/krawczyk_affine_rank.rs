//! A singular affine system may be inconsistent or have infinitely many roots.
//! The first missing pivot is known directly from its two integer columns.

use hyperreal::Real;
use hypersolve::{
    AffineKrawczykStatus, Constraint, Expr, PredicatePolicy, Problem, SymbolId, VariableBall,
    certify_affine_krawczyk_box, context_from_problem,
};

/// Exhaust all two-by-two matrices with entries between −2 and 2 and zero determinant.
#[test]
fn deficient_integer_matrices_report_the_first_missing_pivot() {
    let rows = (-2..=2).flat_map(|u| (-2..=2).map(move |v| [u, v]));
    let mut singular = 0;
    for [a, b] in rows.clone() {
        for [c, d] in rows.clone() {
            if a * d == b * c {
                check_singular_matrix([[a, b], [c, d]]);
                singular += 1;
            }
        }
    }
    // Count the zero matrix, 24 nonzero first rows paired with a zero
    // second row, 24 with a zero first row, and 80 proportional pairs.
    assert_eq!(singular, 129);
}

/// Check the first unavailable pivot for compatible and incompatible right-hand sides.
fn check_singular_matrix(matrix: [[i64; 2]; 2]) {
    let [[a, b], [c, d]] = matrix;
    let (pivot, column) = if [a, c] == [0, 0] {
        (0, [b, d])
    } else {
        (1, [a, c])
    };
    // A*(1,1) lies in the image. A nonzero perpendicular to its spanning
    // column is outside the image. The zero matrix only maps to the origin.
    let incompatible = if column == [0, 0] {
        [1, 0]
    } else {
        [-column[1], column[0]]
    };
    for rhs in [[a + b, c + d], incompatible] {
        let mut problem = Problem::default();
        let [x, y] =
            ["x", "y"].map(|name| SymbolId::from(problem.add_variable(name, Real::zero())));
        for ([u, v], value) in matrix.into_iter().zip(rhs) {
            let residual = Expr::int(u) * Expr::anonymous_symbol(x)
                + Expr::int(v) * Expr::anonymous_symbol(y)
                - Expr::int(value);
            problem.add_constraint(Constraint::equality("row", residual));
        }
        let analysis = problem.analyze();
        let context = context_from_problem(&problem);
        let balls = [x, y].map(|symbol| VariableBall {
            symbol,
            radius: Real::one(),
        });
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report = certify_affine_krawczyk_box(&analysis, &context, &balls, policy);
            assert_eq!(
                report.status(),
                AffineKrawczykStatus::SystemError(hypersolve::KrawczykSystemError::Singular {
                    pivot
                }),
                "matrix={matrix:?}, rhs={rhs:?}, policy={policy:?}"
            );
            assert!(report.steps().is_empty());
            assert_eq!(
                (report.variable_count(), report.assembled_row_count()),
                (2, 2)
            );
        }
    }
}

include!("support/hidden_positive.rs");

/// The single pivot is mathematically positive in both systems. Only the explicit
/// dyadic coefficient has a certified sign here. An unavailable pivot cannot
/// certify either singularity or the known root on the right face of the box.
#[test]
fn an_unavailable_pivot_can_belong_to_an_invertible_system() {
    let dyadic = Real::from(2).powi_i64(-2048).unwrap();
    for (coefficient, expected) in [
        (dyadic, AffineKrawczykStatus::CertifiedUniqueRoot),
        (
            hidden_positive(),
            AffineKrawczykStatus::SystemError(hypersolve::KrawczykSystemError::UndecidedPivot {
                pivot: 0,
                row: 0,
                reason: hyperlimit::PredicateRefinement {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided,
                },
            }),
        ),
    ] {
        let mut problem = Problem::default();
        let x = SymbolId::from(problem.add_variable("x", Real::zero()));
        let residual = Expr::real(coefficient) * (Expr::anonymous_symbol(x) - Expr::int(1));
        problem.add_constraint(Constraint::equality("scaled linear row", residual));
        let analysis = problem.analyze();
        let center = context_from_problem(&problem);
        let balls = [VariableBall {
            symbol: x,
            radius: Real::one(),
        }];
        for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
            let report = certify_affine_krawczyk_box(&analysis, &center, &balls, policy);
            assert_eq!(report.status(), expected);
            assert_eq!(
                (report.variable_count(), report.assembled_row_count()),
                (1, 1)
            );
            if expected == AffineKrawczykStatus::CertifiedUniqueRoot {
                let [step] = report.steps() else {
                    panic!("expected one contained coordinate")
                };
                assert_eq!(step.symbol, x);
                assert_eq!(step.certified_root, Real::one());
            } else {
                assert!(report.steps().is_empty());
            }
        }
    }
}

/// Compare the linear equation ax = 0 with ax + 2⁻²⁰⁵²x² = 0 at the origin.
/// Both center matrices are `[a]`. For a = 2⁻²⁰⁴⁸ the second quadratic root is −16.
fn center_reports(
    coefficient: Option<Real>,
    policy: PredicatePolicy,
) -> (
    hypersolve::AffineKrawczykReport,
    hypersolve::MultivariateQuadraticKrawczykReport,
) {
    let mut affine = Problem::default();
    let mut balls = Vec::new();
    let mut quadratic = Problem::default();
    if let Some(a) = coefficient {
        let x = SymbolId::from(affine.add_variable("x", Real::zero()));
        assert_eq!(SymbolId::from(quadratic.add_variable("x", Real::zero())), x);
        balls.push(VariableBall {
            symbol: x,
            radius: Real::one(),
        });
        let x = Expr::anonymous_symbol(x);
        let linear = Expr::real(a) * x.clone();
        affine.add_constraint(Constraint::equality("linear", linear.clone()));
        quadratic.add_constraint(Constraint::equality(
            "quadratic",
            linear + Expr::real(Real::from(2).powi_i64(-2052).unwrap()) * x.clone() * x,
        ));
    }
    (
        certify_affine_krawczyk_box(
            &affine.analyze(),
            &context_from_problem(&affine),
            &balls,
            policy,
        ),
        hypersolve::certify_multivariate_quadratic_krawczyk_box(
            &quadratic.analyze(),
            &context_from_problem(&quadratic),
            &balls,
            policy,
        ),
    )
}

/// An undecided sign must remain distinguishable from a proved zero in either kernel.
#[test]
fn center_pivot_diagnostics_distinguish_hidden_nonzero_from_zero() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let zero = center_reports(Some(Real::zero()), policy);
        let hidden = center_reports(Some(hidden_positive()), policy);
        assert_ne!(zero.0.status(), hidden.0.status());
        assert_ne!(zero.1.status(), hidden.1.status());
        use hypersolve::MultivariateQuadraticKrawczykStatus as Multi;
        for ((a, q), error) in [
            (zero, hypersolve::KrawczykSystemError::Singular { pivot: 0 }),
            (
                hidden,
                hypersolve::KrawczykSystemError::UndecidedPivot {
                    pivot: 0,
                    row: 0,
                    reason: hyperlimit::PredicateRefinement {
                        needed: hyperlimit::RefinementNeed::RealRefinement,
                        stage: hyperlimit::Escalation::Undecided,
                    },
                },
            ),
        ] {
            assert_eq!(a.status(), AffineKrawczykStatus::SystemError(error));
            assert_eq!(q.status(), Multi::SystemError(error));
            assert!(a.steps().is_empty() && q.variables().is_empty() && q.residuals().is_empty());
        }
        let tiny = center_reports(Some(Real::from(2).powi_i64(-2048).unwrap()), policy);
        assert_eq!(tiny.0.status(), AffineKrawczykStatus::CertifiedUniqueRoot);
        assert!(tiny.1.certified_unique_root());
    }
}

/// Inspect the inner reports before the outer budget discards the callback result.
#[test]
fn center_proofs_stop_on_denial_and_allow_retry() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, consume, with_budget, with_cancellable_budget,
    };
    let denied = || {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for coefficient in [None, Some(Real::one())] {
                let (a, q) = center_reports(coefficient, policy);
                assert_ne!(a.status(), AffineKrawczykStatus::CertifiedUniqueRoot);
                assert!(!q.certified_unique_root());
                let error = hypersolve::KrawczykSystemError::WorkDenied(
                    hypersolve::work_budget::exhaustion().unwrap(),
                );
                assert_eq!(a.status(), AffineKrawczykStatus::SystemError(error));
                assert_eq!(
                    q.status(),
                    hypersolve::MultivariateQuadraticKrawczykStatus::SystemError(error)
                );
                assert_eq!((a.assembled_row_count(), q.assembled_row_count()), (0, 0));
                assert!(
                    a.steps().is_empty() && q.residuals().is_empty() && q.variables().is_empty()
                );
            }
        }
    };
    let token = CancellationToken::new();
    token.cancel();
    assert_eq!(
        with_cancellable_budget(WorkBudget::UNLIMITED, &token, denied)
            .result
            .unwrap_err()
            .kind(),
        WorkKind::Cancellation
    );
    assert_eq!(
        with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            denied()
        })
        .result
        .unwrap_err()
        .kind(),
        WorkKind::RootRefinement
    );
    with_budget(WorkBudget::ZERO, || {
        for coefficient in [None, Some(Real::one())] {
            let (a, q) = center_reports(coefficient, PredicatePolicy::STRICT);
            assert_eq!(a.status(), AffineKrawczykStatus::CertifiedUniqueRoot);
            assert!(q.certified_unique_root());
        }
    })
    .result
    .unwrap();
}

/// A zero-dimensional box contains the empty tuple. A free variable with
/// no equation instead gives a nonsquare system. Input checks still apply.
#[test]
fn square_report_empty_tuple_requires_zero_columns_and_valid_inputs() {
    use hypersolve::{
        IntervalBoxError, MultivariateQuadraticKrawczykStatus as Multi,
        certify_multivariate_quadratic_krawczyk_box,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let (a, q) = center_reports(None, policy);
        assert_eq!((a.variable_count(), a.assembled_row_count()), (0, 0));
        assert_eq!((q.variable_count(), q.assembled_row_count()), (0, 0));
        assert!(a.steps().is_empty() && q.variables().is_empty() && q.residuals().is_empty());
        assert!(a.certified_unique_root() && q.certified_unique_root());
        let mut p = Problem::default();
        let ctx = context_from_problem(&p);
        let bad = [VariableBall {
            symbol: SymbolId(0),
            radius: -Real::one(),
        }];
        let error = IntervalBoxError::NegativeVariableRadius {
            symbol: bad[0].symbol,
        };
        let a = certify_affine_krawczyk_box(&p.analyze(), &ctx, &bad, policy);
        let q = certify_multivariate_quadratic_krawczyk_box(&p.analyze(), &ctx, &bad, policy);
        assert_eq!(a.status(), AffineKrawczykStatus::BoxError(error));
        assert_eq!(q.status(), Multi::BoxError(error));
        p.add_variable("free", Real::zero());
        let ctx = context_from_problem(&p);
        let a = certify_affine_krawczyk_box(&p.analyze(), &ctx, &[], policy);
        let q = certify_multivariate_quadratic_krawczyk_box(&p.analyze(), &ctx, &[], policy);
        assert_eq!(
            a.status(),
            AffineKrawczykStatus::ShapeMismatch {
                variables: 1,
                equality_rows: 0
            }
        );
        assert_eq!(
            q.status(),
            Multi::ShapeMismatch {
                variables: 1,
                equality_rows: 0
            }
        );
        assert!(!a.certified_unique_root() && !q.certified_unique_root());
    }
}

/// The explicit box contains x = 1. The update rules would keep x = 0.
/// Both solvers use the active equality and preserve its original index
/// wherever a residual payload is returned.
#[test]
fn square_report_separates_box_roots_from_update_limits() {
    let mut p = Problem::default();
    let symbol = SymbolId::from(p.add_variable("fixed", Real::zero()));
    p.variables[0].fixed = true;
    p.variables[0].upper = Some(Real::zero());
    let mut inactive = Constraint::equality("ignored", Expr::int(1));
    inactive.active = false;
    p.add_constraint(inactive);
    p.add_constraint(Constraint::equality(
        "one",
        Expr::anonymous_symbol(symbol) - Expr::int(1),
    ));
    let ctx = context_from_problem(&p);
    let analysis = p.analyze();
    let b = [VariableBall {
        symbol,
        radius: Real::one(),
    }];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let a = certify_affine_krawczyk_box(&analysis, &ctx, &b, policy);
        let q =
            hypersolve::certify_multivariate_quadratic_krawczyk_box(&analysis, &ctx, &b, policy);
        assert!(a.certified_unique_root() && q.certified_unique_root());
        assert_eq!((a.variable_count(), a.assembled_row_count()), (1, 1));
        assert_eq!((q.variable_count(), q.assembled_row_count()), (1, 1));
        assert_eq!(a.steps()[0].certified_root, Real::one());
        assert_eq!(q.residuals()[0].constraint_index, 1);
        assert_eq!(q.variables()[0].step, Real::one());
        assert_eq!(p.variables[0].value, Real::zero());
    }
}
