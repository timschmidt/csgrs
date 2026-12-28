//! Distinguish point evidence, root multiplicity and the sufficient Newton basin condition.

use std::cmp::Ordering;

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
            Status::UndecidedDerivative(OPEN)
        );
        assert_eq!(
            classify(Real::zero(), zero.clone(), policy),
            Status::UndecidedResidual(OPEN)
        );
        assert_eq!(
            classify(Real::one(), zero + tiny, policy),
            Status::Threshold {
                scaled_order: Ok(Ordering::Less),
                residual_request: Some(OPEN),
                derivative_request: None
            }
        );
        // At x=0 for x² + 4x + 2, both sides of the test equal 16.
        assert_eq!(
            classify(Real::from(4), Real::from(2), policy),
            Status::Threshold {
                scaled_order: Ok(Ordering::Equal),
                residual_request: None,
                derivative_request: None
            }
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
            Status::Threshold {
                scaled_order: Ok(Ordering::Greater),
                residual_request: None,
                derivative_request: None
            }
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
            (
                -3,
                9,
                -6,
                Status::Threshold {
                    scaled_order: Ok(Ordering::Greater),
                    residual_request: None,
                    derivative_request: None,
                },
            ),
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
        assert_eq!(row.status, Status::UndecidedMultiplicity(OPEN));
        assert_eq!(row.residual, Some(Real::zero()));
        assert_eq!(row.derivative, Some(Real::zero()));
        assert_eq!(report.certified_rows(), 0);
    }
}

include!("support/hidden_positive.rs");
include!("support/unresolved_comparison.rs");

/// The strict and boundary certificates have different margins, even when both qualify.
#[test]
fn alpha_diagnostics_distinguish_threshold_equality() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let below = classify(4.into(), 1.into(), policy);
        let equal = classify(4.into(), 2.into(), policy);
        assert!(below.is_certified() && equal.is_certified());
        assert_ne!(below, equal);
    }
}

/// A retry needs the unresolved predicate, even if every request has the same stage.
#[test]
fn alpha_diagnostics_locate_the_open_comparison() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let derivative = classify(hidden_positive(), Real::zero(), policy);
        let residual = classify(Real::zero(), hidden_positive(), policy);
        let bound = classify(4.into(), Real::from(2) + hidden_positive(), policy);
        assert_eq!(derivative, Status::UndecidedDerivative(OPEN));
        assert_eq!(residual, Status::UndecidedResidual(OPEN));
        assert_eq!(
            bound,
            Status::Threshold {
                scaled_order: Err(OPEN),
                residual_request: None,
                derivative_request: None,
            }
        );
        assert_eq!(
            classify(hidden_positive(), hidden_positive(), policy),
            Status::Threshold {
                scaled_order: Err(OPEN),
                residual_request: Some(OPEN),
                derivative_request: Some(OPEN),
            }
        );
        assert_ne!(derivative, residual);
        assert_ne!(derivative, bound);
        assert_ne!(residual, bound);
    }
}

/// A strict cross-product failure alone gives no license to divide by an open derivative.
#[test]
fn alpha_diagnostics_require_a_regular_center_for_ratio_failure() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let open = classify(hidden_positive(), Real::one(), policy);
        let regular = classify(Real::one(), Real::one(), policy);
        assert!(!open.is_certified() && !regular.is_certified());
        assert_eq!(
            open,
            Status::Threshold {
                scaled_order: Ok(Ordering::Greater),
                residual_request: None,
                derivative_request: Some(OPEN),
            }
        );
        assert_ne!(open, regular);
    }
}

/// Only strict improvement rules out a zero denominator without a point proof.
/// Exercise the acceptance rule separately from the scalar backend's ability
/// to recognize a particular symbolic identity.
#[test]
fn alpha_equality_needs_independent_derivative_evidence() {
    for scaled_order in [
        Ok(Ordering::Less),
        Ok(Ordering::Equal),
        Ok(Ordering::Greater),
        Err(OPEN),
    ] {
        for derivative_request in [Some(OPEN), None] {
            let status = Status::Threshold {
                scaled_order,
                residual_request: Some(OPEN),
                derivative_request,
            };
            assert_eq!(
                status.is_certified(),
                scaled_order == Ok(Ordering::Less)
                    || (scaled_order == Ok(Ordering::Equal) && derivative_request.is_none())
            );
        }
    }
}

#[cfg(feature = "dispatch-trace")]
/// Preserve the two point comparisons plus the coefficient or bound comparison when needed.
#[test]
fn alpha_rational_dispatch_counts_follow_the_point_evidence() {
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (b, c, count) in [
            (1, 0, 2),
            (0, 1, 2),
            (0, 0, 3),
            (4, 1, 3),
            (4, 2, 3),
            (1, 1, 3),
        ] {
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| classify(b.into(), c.into(), policy));
            let trace = dispatch_trace::take_trace();
            let counts: Vec<_> = trace
                .dispatch
                .iter()
                .filter(|e| e.layer == "hyperlimit" && e.operation == "compare_reals")
                .map(|e| (e.path, e.count))
                .collect();
            assert_eq!(counts, [("exact-rational", count)]);
        }
    }
}
