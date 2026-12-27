//! A failed homogeneous expansion cannot establish a degree or select a root.

use super::*;
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
use hypersolve::{
    AlgebraicRootMobiusTransformStatus as Status,
    compose_univariate_polynomial_linear_fractional as compose, transform_algebraic_root_mobius,
};

/// At N = D = x + 1 the homogeneous result is −D². This formal
/// substitution neither cancels the factor nor admits the pole x = −1.
#[test]
fn singular_substitution_retries_each_rational_row() {
    let p = ints(&[-2, 0, 1]);
    let one = Real::one();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let substitute = |p: &[Real]| compose(p, &one, &one, &one, &one, policy);
        let query = || substitute(&p);
        for failure in [
            refuse_row::<hyperreal::Rational, _>(3, query),
            refuse_matching_row::<hyperreal::Rational, _>(3, 1, query),
            refuse_row::<Real, _>(3, query),
        ] {
            assert_eq!(failure, Err(PolynomialProofError::StorageUnavailable));
        }
        assert_eq!(query(), Ok(Some(ints(&[-1, -2, -1]))));
        assert_eq!(substitute(&[]), Ok(None));
        assert_eq!(substitute(&ints(&[0, 0])), Ok(Some(ints(&[0]))));
    }
}

/// A radical forces symbolic Horner. A failed reservation of either
/// row must stop before the alternative power expansion can run.
#[test]
fn symbolic_rows_are_required() {
    let mut p = ints(&[0, 0, 0, 0, 0, 0, 0]);
    p[1] = Real::from(2).root_n(2).unwrap();
    let one = Real::one();
    let zero = Real::zero();
    let query = || compose(&p, &one, &zero, &zero, &one, PredicatePolicy::STRICT);
    for skip in 0..2 {
        assert_eq!(
            refuse_matching_row::<Real, _>(7, skip, query),
            Err(PolynomialProofError::StorageUnavailable)
        );
    }
    assert_eq!(query(), Ok(Some(p[..2].to_vec())));
}

/// The selected positive sixth root of two maps to the positive
/// root of 2y⁶ − 1. Refusing a row publishes no partial selection.
#[test]
fn reciprocal_report_retries() {
    let root = support::root(&[-2, 0, 0, 0, 0, 0, 1], Real::one(), Real::from(2));
    let query = || {
        transform_algebraic_root_mobius(
            &root,
            Real::zero(),
            Real::one(),
            Real::one(),
            Real::zero(),
            PredicatePolicy::STRICT,
        )
    };
    for failure in [
        refuse_row::<hyperreal::Rational, _>(7, query),
        refuse_matching_row::<hyperreal::Rational, _>(7, 1, query),
        refuse_row::<Real, _>(7, query),
    ] {
        assert_eq!(failure.status, Status::StorageUnavailable);
        assert!(failure.representation.is_none());
    }
    let result = query();
    assert_eq!(result.status, Status::Transformed);
    support::assert_selects_root_of(
        &result.representation.unwrap(),
        &Real::from(2).powi_i64(-1).unwrap().root_n(6).unwrap(),
        &[-1, 0, 0, 0, 0, 0, 2],
    );
}

/// An earlier denial outranks even the empty-input shortcut. Its
/// original work kind and request size survive unchanged.
#[test]
fn composition_preserves_denial() {
    let p = ints(&[-2, 0, 1]);
    let one = Real::one();
    let zero = Real::zero();
    let identity = |p: &[Real]| compose(p, &one, &zero, &zero, &one, PredicatePolicy::STRICT);
    let denied = with_budget(WorkBudget::ZERO, || {
        let receipt = consume(WorkKind::RootRefinement, 3).unwrap_err();
        for input in [&p[..], &[]] {
            assert_eq!(
                identity(input),
                Err(PolynomialProofError::BudgetExceeded(receipt))
            );
        }
    });
    assert!(denied.result.is_err());
    assert_eq!(identity(&p), Ok(Some(p.clone())));
}
