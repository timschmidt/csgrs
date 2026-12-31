//! Refusals in homogeneous expansion, pole exclusion and root selection must permit retry.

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

/// Deny the private pole selector in each consumer and the last
/// quartic proof row during separation. Retry on the original inputs.
#[test]
fn pole_and_binary_separation_storage() {
    use hypersolve::{
        AlgebraicRootArithmeticOp::{Divide, Subtract},
        AlgebraicRootBinaryTransformStatus as Binary, AlgebraicRootRepresentation,
        transform_algebraic_roots_binary,
    };
    let left = support::root(&[-2, 0, 1], Real::one(), Real::from(8));
    let right = support::root(&[-3, 0, 1], Real::one(), Real::from(8));
    let divisor = support::root(&[-3, 0, 1], Real::from(-1), Real::from(3));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let reciprocal = || {
            transform_algebraic_root_mobius(
                &divisor,
                Real::zero(),
                Real::one(),
                Real::one(),
                Real::zero(),
                policy,
            )
        };
        let quotient = || transform_algebraic_roots_binary(&left, &divisor, Divide, policy);
        let difference = || transform_algebraic_roots_binary(&left, &right, Subtract, policy);
        let failure = refuse_row::<AlgebraicRootRepresentation, _>(1, reciprocal);
        assert_eq!(failure.status, Status::StorageUnavailable);
        assert!(failure.representation.is_none());
        for failure in [
            refuse_row::<AlgebraicRootRepresentation, _>(1, quotient),
            refuse_row::<Real, _>(3, quotient),
            refuse_final_row::<Real, _>(5, difference),
        ] {
            assert_eq!(failure.status, Binary::StorageUnavailable);
            assert!(failure.representation.is_none());
        }
        assert_eq!(reciprocal().status, Status::Transformed);
        assert_eq!(quotient().status, Binary::Transformed);
        assert_eq!(difference().status, Binary::Transformed);
        #[cfg(feature = "dispatch-trace")]
        {
            for (trace, comparisons) in [
                (check_quotient_dispatch(reciprocal, 2, 22, 3), 25),
                (check_quotient_dispatch(quotient, 13, 39, 17), 42),
                (check_quotient_dispatch(difference, 14, 50, 11), 55),
            ] {
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    comparisons
                );
            }
        }
    }
}

/// The first 64 steps leave a competing conjugate or an excluded
/// boundary in each box. Interrupt selection and replay the exact same
/// operands. The last quartic count must still propagate storage refusal.
#[test]
fn adaptive_selection_storage() {
    use hypersolve::{
        AlgebraicRootAffineTransformStatus as Affine, AlgebraicRootArithmeticOp::Subtract,
        AlgebraicRootBinaryTransformStatus as Binary, AlgebraicRootRepresentation,
        transform_algebraic_root_affine, transform_algebraic_roots_binary,
    };
    let upper = Real::from(2).powi_i64(90).unwrap();
    let left = support::root(&[-2, 0, 1], Real::one(), upper.clone());
    let right = support::root(&[-3, 0, 1], Real::one(), upper.clone());
    let boundary = support::root(&[0, -2, 0, 1], Real::zero(), upper);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let difference = || transform_algebraic_roots_binary(&left, &right, Subtract, policy);
        let reflect =
            || transform_algebraic_root_affine(&boundary, Real::from(-1), Real::zero(), policy);
        let reciprocal = || {
            transform_algebraic_root_mobius(
                &boundary,
                Real::zero(),
                Real::one(),
                Real::one(),
                Real::zero(),
                policy,
            )
        };
        let failed = refuse_final_row::<Real, _>(5, difference);
        assert_eq!(failed.status, Binary::StorageUnavailable);
        assert!(failed.representation.is_none());
        cancel_row::<AlgebraicRootRepresentation>(1, || {
            let report = reflect();
            assert_eq!(report.status, Affine::BudgetExhausted);
            assert!(report.representation.is_none());
        });
        cancel_row::<AlgebraicRootRepresentation>(1, || {
            let report = reciprocal();
            assert_eq!(report.status, Status::BudgetExhausted);
            assert!(report.representation.is_none());
        });
        assert_eq!(difference().status, Binary::Transformed);
        assert_eq!(reflect().status, Affine::Transformed);
        assert_eq!(reciprocal().status, Status::Transformed);
        #[cfg(feature = "dispatch-trace")]
        {
            for (trace, comparisons) in [
                (check_quotient_dispatch(difference, 22, 418, 11), 439),
                (check_quotient_dispatch(reflect, 9, 229, 0), 247),
                (check_quotient_dispatch(reciprocal, 11, 222, 3), 241),
            ] {
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    comparisons
                );
            }
        }
    }
}
