//! Exercise primitive reduction on both axes under allocation and work limits.
use super::*;
use hypersolve::{
    BivariatePolynomial as P, CurveResultantParameter as Axis,
    primitive_bivariate_fiber_component_exact as reduce,
    work_budget::{WorkBudget, WorkKind, consume, with_budget},
};

/// Remove z−1 from z¹²−1 + y(z−1) in each storage orientation.
/// At z=1 the original whole fiber disappears, leaving y+12.
/// Refuse regrouping and a late quotient row before the retry.
#[test]
fn reduction_storage_primitive_fiber() {
    let f = ints(&[-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
    let g = ints(&[-1, 1]);
    let mut columns = vec![ints(&[0]); 13];
    columns[0] = ints(&[-1, -1]);
    columns[1] = ints(&[0, 1]);
    columns[12] = ints(&[1]);
    let mut sum = vec![ints(&[1]); 12];
    sum[0] = ints(&[1, 1]);
    for (axis, source, expected) in [
        (Axis::First, P::new(columns), P::new(sum)),
        (
            Axis::Second,
            P::new(vec![f, g]),
            P::new(vec![vec![Real::one(); 12], ints(&[1])]),
        ),
    ] {
        let project = || reduce(&source, axis);
        assert_eq!(
            refuse_row::<Real, _>(13, project),
            Err(PolynomialProofError::StorageUnavailable)
        );
        assert_eq!(
            refuse_final_row::<Real, _>(12, project),
            Err(PolynomialProofError::StorageUnavailable)
        );
        assert_eq!(project().unwrap(), Some(expected));
        assert_eq!(reduce(&P::new(vec![]), axis), Ok(None));
    }
}

/// Cancel every observed allocation through scaling and reconstruction.
/// A fresh scope must still certify the same monic residual.
#[test]
fn primitive_work_cancelled() {
    for (axis, input) in [
        (
            Axis::First,
            P::new(vec![ints(&[2, 2]), ints(&[0, -2]), ints(&[-2])]),
        ),
        (
            Axis::Second,
            P::new(vec![ints(&[2, 0, -2]), ints(&[2, -2])]),
        ),
    ] {
        let result = cancel_each(
            || reduce(&input, axis),
            |answer| {
                let Err(PolynomialProofError::BudgetExceeded(receipt)) = answer else {
                    panic!("{answer:?}")
                };
                assert_eq!(receipt.kind(), WorkKind::Cancellation);
            },
        );
        assert_eq!(result, Ok(Some(P::new(vec![ints(&[1, 1]), ints(&[1])]))));
    }
}

/// The first denial survives even a declined candidate. Polls alone
/// consume no promotion, so the same zero limit admits a fresh reduction.
#[test]
fn primitive_work_denied() {
    let input = P::new(vec![ints(&[-1, -1]), ints(&[0, 1]), ints(&[1])]);
    let empty = P::new(vec![]);
    let attempt = with_budget(WorkBudget::ZERO, || {
        let denied = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        for source in [&input, &empty] {
            assert_eq!(
                reduce(source, Axis::First),
                Err(PolynomialProofError::BudgetExceeded(denied))
            );
        }
    });
    assert_eq!(
        attempt.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    let retry = with_budget(WorkBudget::ZERO, || reduce(&input, Axis::First));
    assert_eq!(
        retry.result.unwrap(),
        Ok(Some(P::new(vec![ints(&[1, 1]), ints(&[1])])))
    );
}

/// Intersect y=0 with (z−1)(1+z+y) and its primitive residual.
/// The full equation has the extra root z=1 on either choice of axis.
#[test]
fn primitive_resultant_keeps_only_residual_contacts() {
    use hypersolve::{CurveIntersectionResultantStatus, resultant_bivariate_polynomial_system};
    for (axis, source, line) in [
        (
            Axis::First,
            P::new(vec![ints(&[-1, -1]), ints(&[0, 1]), ints(&[1])]),
            P::new(vec![ints(&[0, 1])]),
        ),
        (
            Axis::Second,
            P::new(vec![ints(&[-1, 0, 1]), ints(&[-1, 1])]),
            P::new(vec![vec![], ints(&[1])]),
        ),
    ] {
        let residual = reduce(&source, axis).unwrap().unwrap();
        assert_eq!(reduce(&residual, axis).unwrap().as_ref(), Some(&residual));
        for (equation, expected) in [(&source, ints(&[-1, 0, 1])), (&residual, ints(&[1, 1]))] {
            let report =
                resultant_bivariate_polynomial_system(&line, equation, axis, Default::default());
            assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
            assert_eq!(report.retained_parameter, axis);
            assert_eq!(report.resultant_coefficients, expected);
        }
    }
}

/// Only a proved nonzero constant reduces to one. An unresolved
/// leading term must never justify division by a possible zero.
#[test]
fn primitive_constant_requires_a_proof() {
    for axis in [Axis::First, Axis::Second] {
        for value in [Real::zero(), support::unknown_zero()] {
            assert_eq!(reduce(&P::new(vec![vec![value]]), axis), Ok(None));
        }
        assert_eq!(
            reduce(&P::new(vec![ints(&[-3])]), axis),
            Ok(Some(P::new(vec![ints(&[1])])))
        );
    }
}
