//! Reject interval workspace failures before publishing proof payloads.
use super::*;
use hypersolve::{
    AffineKrawczykStatus, AffineKrawczykVariableStep, CandidateResidualBall, CertifiedCandidateRow,
    Constraint, Expr, IntervalBoxError, KrawczykSystemError, MultivariateQuadraticKrawczykResidual,
    MultivariateQuadraticKrawczykStatus, MultivariateQuadraticKrawczykVariable, Problem,
    QuadraticKrawczykRow, SymbolId, VariableBall, certify_affine_interval_candidate as linear,
    certify_affine_krawczyk_box as affine,
    certify_multivariate_quadratic_interval_candidate as enclosure,
    certify_multivariate_quadratic_krawczyk_box as joint,
    certify_univariate_quadratic_krawczyk_box as scalar, context_from_problem,
};

/// No source constraint is responsible for shared workspace refusal.
const BOX_STORAGE: IntervalBoxError = IntervalBoxError::StorageUnavailable {
    constraint_index: None,
};

/// Center the unit ball on the positive root. Give the label its own
/// allocation size to separate it from scalar and report storage.
fn equation(square: bool) -> (Problem, [VariableBall; 1]) {
    let mut p = Problem::default();
    let x = p.add_variable("x", 2.into()).into();
    let expr = Expr::anonymous_symbol(x);
    let residual = if square {
        expr.powi(2) - Expr::int(4)
    } else {
        expr - Expr::int(1)
    };
    p.add_constraint(Constraint::equality("x".repeat(37), residual));
    (
        p,
        [VariableBall {
            symbol: x,
            radius: 1.into(),
        }],
    )
}

/// Refuse the first hash allocation even with no active constraints.
/// A valid radius remains mandatory for an unused coordinate.
#[test]
fn radius_storage() {
    let mut p = Problem::default();
    let x = p.add_variable("x", 2.into()).into();
    let b = [VariableBall {
        symbol: x,
        radius: 1.into(),
    }];
    let a = p.analyze();
    let c = context_from_problem(&p);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || linear(&a, &c, &b, policy);
        REFUSAL.set(Some((0, 0)));
        let denied = run();
        assert!(REFUSAL.take().is_none());
        assert_eq!(denied, Err(BOX_STORAGE));
        assert!(run().unwrap().rows.is_empty());
    }
}

/// Refuse both the first matrix table and the solved coordinate report.
/// A cancelled allocation must discard the result even after elimination.
#[test]
fn matrix_storage() {
    let (p, b) = equation(false);
    let a = p.analyze();
    let c = context_from_problem(&p);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || affine(&a, &c, &b, policy);
        for proof in [
            refuse_row::<Vec<Real>, _>(1, || affine(&a, &c, &[], policy)),
            refuse_final_row::<AffineKrawczykVariableStep, _>(1, run),
        ] {
            assert_eq!(
                proof.status(),
                AffineKrawczykStatus::SystemError(KrawczykSystemError::StorageUnavailable)
            );
            assert!(proof.steps().is_empty());
        }
        let retry = cancel_each(run, |proof| {
            assert!(matches!(
                proof.status(),
                AffineKrawczykStatus::SystemError(KrawczykSystemError::WorkDenied(_))
            ));
            assert!(proof.steps().is_empty());
        });
        assert!(retry.certified_unique_root());
        assert_eq!(retry.steps()[0].certified_root, Real::one());
    }
}

/// A failed row table cannot become a vacuously certified scalar report.
#[test]
fn univariate_storage() {
    let (p, b) = equation(true);
    let a = p.analyze();
    let c = context_from_problem(&p);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let denied = refuse_row::<QuadraticKrawczykRow, _>(1, || scalar(&a, &c, &[], policy));
        assert_eq!(denied, Err(BOX_STORAGE));
        let retry = cancel_each(
            || scalar(&a, &c, &b, policy),
            |result| {
                assert!(matches!(result, Err(IntervalBoxError::WorkDenied(_))));
            },
        );
        assert_eq!(retry.unwrap().certified_rows(), 1);
    }
}

/// Exercise the residual table, augmented Jacobian, inverse output and
/// coordinate payload. Each refusal must leave both proof slices empty.
#[test]
fn inverse_storage() {
    let (p, b) = equation(true);
    let a = p.analyze();
    let c = context_from_problem(&p);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || joint(&a, &c, &b, policy);
        for proof in [
            refuse_row::<MultivariateQuadraticKrawczykResidual, _>(1, run),
            refuse_row::<Real, _>(2, run),
            refuse_final_row::<Real, _>(1, run),
            refuse_final_row::<MultivariateQuadraticKrawczykVariable, _>(1, run),
        ] {
            assert_eq!(
                proof.status(),
                MultivariateQuadraticKrawczykStatus::SystemError(
                    KrawczykSystemError::StorageUnavailable
                )
            );
            assert!(proof.variables().is_empty() && proof.residuals().is_empty());
        }
        let retry = cancel_each(run, |proof| {
            assert!(matches!(
                proof.status(),
                MultivariateQuadraticKrawczykStatus::SystemError(KrawczykSystemError::WorkDenied(
                    _
                ))
            ));
            assert!(proof.variables().is_empty() && proof.residuals().is_empty());
        });
        assert!(retry.certified_unique_root());
        assert_eq!(retry.variables()[0].step, Real::zero());
    }
}

/// A failed gradient, selector, replay table or label invalidates the
/// entire attempt. Retry still reports uncertainty about the full ball.
#[test]
fn replay_storage() {
    let (p, b) = equation(true);
    let a = p.analyze();
    let c = context_from_problem(&p);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || enclosure(&a, &c, &b, policy);
        for result in [
            refuse_row::<(SymbolId, Option<Real>), _>(1, run),
            refuse_row::<CandidateResidualBall, _>(4, run),
            refuse_row::<CertifiedCandidateRow, _>(1, run),
            refuse_row::<u8, _>(37, run),
        ] {
            assert_eq!(result, Err(BOX_STORAGE));
        }
        let retry = cancel_each(run, |result| {
            assert!(matches!(result, Err(IntervalBoxError::WorkDenied(_))));
        });
        assert!(retry.unwrap().has_only_uncertainty());
    }
}
