//! Check the independence of square proof coordinates and the meaning of repeated radii.
use hyperreal::Real;
use hypersolve::{
    AffineKrawczykStatus, IntervalBoxError, KrawczykSystemError,
    MultivariateQuadraticKrawczykStatus,
};
use hypersolve::{
    Constraint, Expr, PredicatePolicy, Problem, SymbolId, VariableBall,
    certify_affine_interval_candidate as linear, certify_affine_krawczyk_box as affine,
    certify_multivariate_quadratic_interval_candidate as enclosure,
    certify_multivariate_quadratic_krawczyk_box as joint,
    certify_univariate_quadratic_krawczyk_box as scalar, context_from_problem,
};

/// Put the affine row first and its variable second, forcing a pivot swap.
/// The closed box contains y=1 and only the positive solution of x²=4.
fn system(x: SymbolId, y: SymbolId, quadratic: bool) -> (Problem, [VariableBall; 3]) {
    let mut p = Problem::default();
    p.add_variable("x", Real::from(2));
    p.add_variable("y", Real::from(2));
    p.variables[0].symbol = x;
    p.variables[1].symbol = y;
    p.add_constraint(Constraint::equality(
        "y=1",
        Expr::anonymous_symbol(y) - Expr::int(1),
    ));
    let expr = Expr::anonymous_symbol(x);
    let equation = if quadratic {
        expr.powi(2) - Expr::int(4)
    } else {
        expr - Expr::int(2)
    };
    p.add_constraint(Constraint::equality("second", equation));
    let ball = |symbol, r: i32| VariableBall {
        symbol,
        radius: r.into(),
    };
    (p, [ball(y, 0), ball(x, 1), ball(y, 1)])
}

/// At x=2 the closed unit ball includes a solution to each equation.
/// They have no common solution. The affine and quadratic derivatives
/// must never be assigned to different copies of the same symbol.
#[test]
fn incompatible_equations_cannot_share_a_certified_root() {
    let x = SymbolId(0);
    let collision = KrawczykSystemError::DuplicateSymbol {
        symbol: x,
        first_column: 0,
        repeated_column: 1,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let (p, b) = system(x, x, true);
        let a = p.analyze();
        let c = context_from_problem(&p);
        for radii in [&b[1..2], &b[..]] {
            let proof = joint(&a, &c, radii, policy);
            assert!(!proof.certified_unique_root());
            assert_eq!(
                proof.status(),
                MultivariateQuadraticKrawczykStatus::SystemError(collision)
            );
            assert_eq!(proof.assembled_row_count(), 2);
            assert!(proof.variables().is_empty() && proof.residuals().is_empty());
            let rows = scalar(&a, &c, radii, policy).unwrap();
            assert_eq!(rows.certified_rows(), 1);
            assert_eq!(rows.rows()[1].symbol, Some(x));
            assert_eq!(rows.rows()[1].candidate, Some(Real::from(2)));
        }
        let (p, b) = system(x, x, false);
        let proof = affine(&p.analyze(), &context_from_problem(&p), &b, policy);
        assert_eq!(proof.status(), AffineKrawczykStatus::SystemError(collision));
        assert!(!proof.certified_unique_root());
        assert_eq!(proof.assembled_row_count(), 2);
        assert!(proof.steps().is_empty());
    }
}

/// Distinct sparse symbols with equal centers remain independent.
/// Check the exact displacements and the coordinate order after a pivot swap.
#[test]
fn remapped_coordinates_and_overwritten_radii() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let (x, y) = (SymbolId(u32::MAX), SymbolId(7));
        let (p, mut b) = system(x, y, true);
        let a = p.analyze();
        let c = context_from_problem(&p);
        let proof = joint(&a, &c, &b, policy);
        assert!(proof.certified_unique_root());
        let [first, second] = proof.variables() else {
            panic!("two coordinates required")
        };
        assert_eq!((first.symbol, second.symbol), (x, y));
        assert_eq!(first.step, Real::from(0));
        assert_eq!(second.step, Real::from(-1));
        assert_eq!(second.radius, Real::from(1));
        assert_eq!(
            first.contraction_bound.clone() * Real::from(2),
            Real::from(1)
        );
        assert_eq!(second.contraction_bound, Real::from(0));
        assert!(
            enclosure(&a, &c, &b, policy)
                .unwrap()
                .has_only_uncertainty()
        );
        b[0].radius = Real::from(-1);
        let error = IntervalBoxError::NegativeVariableRadius { symbol: y };
        assert_eq!(
            joint(&a, &c, &b, policy).status(),
            MultivariateQuadraticKrawczykStatus::BoxError(error)
        );
        assert_eq!(linear(&a, &c, &b, policy), Err(error));
        let (p, b) = system(x, y, false);
        let proof = affine(&p.analyze(), &context_from_problem(&p), &b, policy);
        assert!(proof.certified_unique_root());
        assert_eq!(proof.steps()[0].certified_root, Real::from(2));
        assert_eq!(proof.steps()[1].certified_root, Real::from(1));
    }
}

/// Measure warm calls separately from initialization and report checks.
#[cfg(feature = "dispatch-trace")]
fn measured<T>(work: impl Fn() -> T, dispatch: u64, predicates: u64) -> T {
    use hyperreal::dispatch_trace;
    for _ in 0..4 {
        drop(work());
    }
    dispatch_trace::reset();
    let result = dispatch_trace::with_recording(work);
    let summary = dispatch_trace::take_trace().correlation_summary();
    assert_eq!(summary.dispatch_events, dispatch);
    assert_eq!(summary.predicate_events, predicates);
    assert_eq!(summary.approximation_events, 0);
    result
}

/// Keep the same certified arithmetic for positional and remapped columns,
/// scalar proofs and both forms of residual-ball replay.
#[cfg(feature = "dispatch-trace")]
#[test]
fn box_dispatch() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let (p, b) = system(SymbolId(0), SymbolId(1), false);
        let (q, c) = system(SymbolId(0), SymbolId(1), true);
        let (r, d) = system(SymbolId(u32::MAX), SymbolId(7), true);
        let (pa, qa, ra) = (p.analyze(), q.analyze(), r.analyze());
        let (pc, qc, rc) = (
            context_from_problem(&p),
            context_from_problem(&q),
            context_from_problem(&r),
        );
        let a = || affine(&pa, &pc, &b, policy);
        let m = || joint(&qa, &qc, &c, policy);
        let s = || joint(&ra, &rc, &d, policy);
        let u = || scalar(&qa, &qc, &c, policy).unwrap();
        let l = || linear(&pa, &pc, &b, policy).unwrap();
        let e = || enclosure(&qa, &qc, &c, policy).unwrap();
        assert!(measured(a, 50, 10).certified_unique_root());
        assert!(measured(m, 150, 12).certified_unique_root());
        assert!(measured(s, 150, 12).certified_unique_root());
        assert_eq!(measured(u, 50, 6).certified_rows(), 1);
        assert!(measured(l, 67, 14).has_only_uncertainty());
        assert!(measured(e, 82, 14).has_only_uncertainty());
    }
}
