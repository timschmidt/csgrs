//! Check interruption before publication of either stage of a quotient proof.
use super::*;
use hypersolve::quotient_ring::{
    determinant_local_bernstein_signs_from_enclosures, quotient_ring_rational_map_matrices,
};
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

/// A refused matrix, reduction row, subset table or sign list must
/// terminate this attempt. Retry on the same pencil for t²−2 over `[1, 2]`.
#[test]
fn quotient_norm_storage() {
    let source = ints(&[-2, 0, 1]);
    let numerator = ints(&[0, 1]);
    let denominator = ints(&[1]);
    let build = || quotient_ring_rational_map_matrices(&source, &numerator, &denominator);
    for skip in 0..2 {
        assert!(matches!(
            refuse_matching_row::<Real, _>(4, skip, build),
            Err(PolynomialProofError::StorageUnavailable)
        ));
    }
    assert!(matches!(
        refuse_row::<Real, _>(3, build),
        Err(PolynomialProofError::StorageUnavailable)
    ));
    let matrices = build().unwrap().unwrap();
    let lower = hyperreal::Rational::new(1);
    let upper = hyperreal::Rational::new(2);
    let signs =
        || determinant_local_bernstein_signs_from_enclosures(&matrices, &lower, &upper, -16);
    assert_eq!(
        refuse_row::<Option<Vec<Real>>, _>(4, signs),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<RealSign, _>(3, signs),
        Err(PolynomialProofError::StorageUnavailable)
    );
    assert_eq!(
        signs().unwrap(),
        Some((
            vec![RealSign::Negative, RealSign::Zero, RealSign::Positive],
            RealSign::Positive
        ))
    );
}

/// Snapshot the two row-major matrices so cancellation and retry can
/// compare the full contents without requiring a public equality API.
#[test]
fn interrupted_matrices_and_signs() {
    let source = ints(&[-2, 0, 1]);
    let (n, d) = (ints(&[0, 1]), ints(&[1]));
    let build = || quotient_ring_rational_map_matrices(&source, &n, &d);
    let matrices = build().unwrap().unwrap();
    let (lower, upper) = (hyperreal::Rational::new(1), hyperreal::Rational::new(2));
    let signs =
        || determinant_local_bernstein_signs_from_enclosures(&matrices, &lower, &upper, -16);
    let check = |error| {
        let PolynomialProofError::BudgetExceeded(receipt) = error else {
            panic!("cancellation must preserve its receipt")
        };
        assert_eq!(receipt.kind(), WorkKind::Cancellation);
        assert_eq!(Some(receipt), hypersolve::work_budget::exhaustion());
    };
    let retry = cancel_each(
        || build().map(|m| m.map(|m| (m.degree, m.numerator, m.denominator))),
        |result| check(result.unwrap_err()),
    );
    assert_eq!(
        retry.unwrap(),
        Some((2, ints(&[0, 2, 1, 0]), ints(&[1, 0, 0, 1])))
    );
    let controls = cancel_each(signs, |result| check(result.unwrap_err()));
    assert_eq!(
        controls,
        Ok(Some((
            vec![RealSign::Negative, RealSign::Zero, RealSign::Positive],
            RealSign::Positive
        )))
    );
}

/// A previous denial takes precedence even over unsupported shapes
/// and degenerate intervals. Polling alone spends no promotion units.
#[test]
fn quotient_preserves_first_denial() {
    let source = ints(&[-2, 0, 1]);
    let (n, d) = (ints(&[0, 1]), ints(&[1]));
    let build = |p: &[Real]| quotient_ring_rational_map_matrices(p, &n, &d);
    let matrices = build(&source).unwrap().unwrap();
    let lower = hyperreal::Rational::new(1);
    let signs = |upper| {
        determinant_local_bernstein_signs_from_enclosures(
            &matrices,
            &lower,
            &hyperreal::Rational::new(upper),
            -16,
        )
    };
    let attempt = with_budget(WorkBudget::ZERO, || {
        let first = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        let error = PolynomialProofError::BudgetExceeded(first);
        for row in [source.as_slice(), &[]] {
            assert_eq!(build(row).err(), Some(error));
        }
        for end in [1, 2] {
            assert_eq!(signs(end), Err(error));
        }
    });
    assert_eq!(
        attempt.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    with_budget(WorkBudget::ZERO, || {
        assert!(build(&source).unwrap().is_some());
        assert!(build(&[]).unwrap().is_none());
        assert!(signs(2).unwrap().is_some());
        assert_eq!(signs(1), Ok(None));
    })
    .result
    .unwrap();
}
