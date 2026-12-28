//! Distinguish point evidence, root multiplicity and the sufficient Newton basin condition.

use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    Constraint, Expr, Problem, SymbolId, UnivariateQuadraticAlphaStatus as Status,
    certify_univariate_quadratic_alpha, context_from_problem,
};

/// Evaluate a monic quadratic at zero, where its linear and constant terms give the two point witnesses.
fn classify(linear: Real, constant: Real, policy: PredicatePolicy) -> Status {
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    let x = Expr::symbol(SymbolId(0), "x");
    problem.add_constraint(Constraint::equality(
        "quadratic",
        x.clone().powi(2) + Expr::real(linear) * x + Expr::real(constant),
    ));
    let report = certify_univariate_quadratic_alpha(
        &problem.analyze(),
        &context_from_problem(&problem),
        policy,
    )
    .unwrap();
    assert_eq!(report.rows().len(), 1);
    assert_eq!(
        report.certified_rows(),
        usize::from(report.rows()[0].status.is_certified())
    );
    report.rows()[0].status.clone()
}

/// Compare exact, undecided and threshold cases under both supported predicate policies.
#[test]
fn exact_statuses_require_proved_zero_and_nonzero_values() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let t = Real::e();
        // sin(2t) = 2 sin(t) cos(t), independently of either predicate policy.
        let zero = (Real::from(2) * &t).sin() - Real::from(2) * t.clone().sin() * t.cos();
        let tiny = Real::from(2).powi((-600).into()).unwrap();
        assert_eq!(
            classify(zero.clone(), Real::zero(), policy),
            Status::Undecided
        );
        assert_eq!(
            classify(Real::zero(), zero.clone(), policy),
            Status::Undecided
        );
        assert_eq!(
            classify(Real::one(), zero + tiny, policy),
            Status::CertifiedSmaleAlphaBound
        );
        // At x=0 for x² + 4x + 2, both sides of the test equal 16.
        assert_eq!(
            classify(Real::from(4), Real::from(2), policy),
            Status::CertifiedSmaleAlphaBound
        );
        assert_eq!(
            classify(Real::one(), Real::zero(), policy),
            Status::ExactSimpleRoot
        );
        assert_eq!(
            classify(Real::zero(), Real::zero(), policy),
            Status::ExactMultipleRoot
        );
        assert_eq!(
            classify(Real::zero(), Real::one(), policy),
            Status::ZeroDerivative
        );
        assert_eq!(
            classify(Real::one(), Real::one(), policy),
            Status::BoundFailed
        );
    }
}

/// Distinguish an absent candidate from a measured stationary root and a regular nonroot.
#[test]
fn unbound_quadratic_has_no_point_evidence_and_can_be_retried() {
    let mut problem = Problem::default();
    let x = problem.add_variable("x", Real::from(7));
    problem.add_constraint(Constraint::equality(
        "square",
        Expr::anonymous_symbol(x.into()).powi(2),
    ));
    let analysis = problem.analyze();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut context = hypersolve::EvaluationContext::default();
        let unbound = certify_univariate_quadratic_alpha(&analysis, &context, policy).unwrap();
        assert_eq!(unbound.rows().len(), 1);
        assert_eq!(unbound.certified_rows(), 0);
        let row = &unbound.rows()[0];
        assert_eq!(row.constraint_index, 0);
        assert_eq!(row.name, "square");
        assert_eq!(row.symbol, x.into());
        assert_eq!(
            row.status,
            Status::UnboundCandidateSymbol { symbol: x.into() }
        );
        assert_eq!(row.residual, None);
        assert_eq!(row.derivative, None);
        assert_eq!(row.alpha_numerator, None);
        assert_eq!(row.alpha_denominator, None);

        for (value, residual, derivative, status) in [
            (0, 0, 0, Status::ExactMultipleRoot),
            (-3, 9, -6, Status::BoundFailed),
        ] {
            context.bind(x.into(), Real::from(value));
            let retry = certify_univariate_quadratic_alpha(&analysis, &context, policy).unwrap();
            let row = &retry.rows()[0];
            assert_eq!(row.status, status);
            assert_eq!(row.residual, Some(residual.into()));
            assert_eq!(row.derivative, Some(derivative.into()));
        }
    }
}

/// Cancellation can leave the zero polynomial in a structurally quadratic source row.
#[test]
fn multiplicity_requires_a_nonzero_quadratic_coefficient() {
    let mut problem = Problem::default();
    let symbol = problem.add_variable("x", Real::from(3)).into();
    let x = Expr::anonymous_symbol(symbol);
    let square = x.clone().powi(2);
    problem.add_constraint(Constraint::equality(
        "cancelled",
        (square.clone() + x.clone()) - square - x,
    ));
    let analysis = problem.analyze();
    assert_eq!(
        analysis.univariate_quadratic_residuals()[0]
            .as_ref()
            .unwrap()
            .quadratic(),
        &Real::zero()
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report =
            certify_univariate_quadratic_alpha(&analysis, &context_from_problem(&problem), policy)
                .unwrap();
        assert_eq!(report.rows()[0].status, Status::IdenticallyZeroPolynomial);
        assert_eq!(report.certified_rows(), 0);
    }
}

/// At zero the point evidence vanishes for every a*x², even when the sign of a
/// is undecided. Only a proved nonzero coefficient can certify multiplicity two.
#[test]
fn unresolved_leading_coefficient_leaves_multiplicity_undecided() {
    let t = Real::e();
    let a = (Real::from(2) * &t).sin() - Real::from(2) * t.clone().sin() * t.cos();
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", Real::zero()).into());
    p.add_constraint(Constraint::equality("a*x²", Expr::real(a) * x.powi(2)));
    let ctx = context_from_problem(&p);
    let analysis = p.analyze();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = certify_univariate_quadratic_alpha(&analysis, &ctx, policy).unwrap();
        let row = &report.rows()[0];
        assert_eq!(row.status, Status::Undecided);
        assert_eq!(row.residual, Some(Real::zero()));
        assert_eq!(row.derivative, Some(Real::zero()));
        assert_eq!(report.certified_rows(), 0);
    }
}
