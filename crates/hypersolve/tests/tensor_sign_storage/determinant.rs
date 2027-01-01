//! Interrupt matrix preparation, principal minors and unit pivots. Retry
//! each projection against independent coefficient identities.

use super::*;

/// Cancel when a polynomial matrix of this size is reserved. Count
/// single-scalar rows only after that request. A normal run must use
/// such rows, while the stopped run must avoid filling the table.
fn cancel_matrix<T>(entries: usize, run: impl Fn() -> T, check: impl FnOnce(T)) {
    let matrix = Layout::array::<Vec<Real>>(entries).unwrap();
    let scalar = Layout::array::<Real>(1).unwrap();
    let counted = || {
        AFTER.set(Some(matrix));
        ROW.set(Some((scalar, usize::MAX)));
        let result = run();
        let (_, remaining) = ROW.take().unwrap();
        assert!(AFTER.take().is_none());
        (result, usize::MAX - remaining)
    };
    assert!(counted().1 > 0);
    cancel_row::<Vec<Real>>(entries, || {
        let (result, rows) = counted();
        check(result);
        assert_eq!(
            rows, 0,
            "scalar rows after cancelling a {entries}-entry matrix"
        );
    });
}

/// Reject the retained fiber grid for u⁵=x at x³=2. Neither the
/// input transpose, the local multiplication matrix nor its four-row
/// principal minor may be silently skipped. Reproject the retry's
/// retained equation z⁵=x to check z¹⁵=2 independently of the local norm.
#[test]
fn fiber_storage_quotient() {
    use hypersolve::{
        AlgebraicFiberPolynomialImageProjectionConfig as Config,
        AlgebraicFiberPolynomialImageProjectionStatus as Status, AlgebraicFiberProjectionStatus,
        BivariatePolynomial,
        CurveResultantParameter::{First, Second},
        project_algebraic_fiber_polynomial_image,
        project_algebraic_fiber_polynomial_image_relation,
        project_bivariate_fiber_at_algebraic_parameter,
    };
    let root = support::cbrt2();
    let fiber = BivariatePolynomial::new(vec![ints(&[0, 0, 0, 0, 0, 1]), ints(&[-1])]);
    let image = BivariatePolynomial::new(vec![ints(&[0, 1]), ints(&[-1])]);
    let config = Config {
        max_fiber_degree: 5,
        max_retained_degree: 3,
        max_image_degree_bound: 5,
    };
    let mut expected = vec![Real::zero(); 16];
    expected[0] = Real::from(-2);
    expected[15] = Real::one();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let local = || {
            project_algebraic_fiber_polynomial_image_relation(
                &fiber, First, &image, Second, &root, config, policy,
            )
        };
        for failed in [
            refuse_row::<Vec<Real>, _>(6, local),
            refuse_matching_row::<Vec<Real>, _>(6, 1, local),
            refuse_row::<Vec<Real>, _>(25, local),
            refuse_row::<Vec<Real>, _>(16, local),
        ] {
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert!(failed.coefficients.is_empty());
            assert!(failed.retained_relation.is_none());
            assert!(failed.identically_zero_fiber_factor.is_none());
        }
        // The five-column norm and its first two principal minors.
        for entries in [25, 16, 9] {
            cancel_matrix(entries, local, |stopped| {
                assert_eq!(stopped.status, Status::BudgetExhausted);
                assert_eq!((stopped.fiber_degree, stopped.image_degree_bound), (5, 5));
                assert!(stopped.coefficients.is_empty());
                assert!(stopped.retained_relation.is_none());
                assert!(stopped.identically_zero_fiber_factor.is_none());
            });
        }
        let retry = local();
        assert_eq!(retry.status, Status::Constructed);
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
        assert!(retry.coefficients.is_empty());
        let relation = retry.retained_relation.unwrap();
        assert_eq!(relation, fiber);
        let project = || project_bivariate_fiber_at_algebraic_parameter(&relation, First, &root, 3);
        let refused = refuse_row::<Vec<Real>, _>(6, project);
        assert_eq!(
            refused.status,
            AlgebraicFiberProjectionStatus::StorageUnavailable
        );
        assert!(refused.coefficients.is_empty());
        let norm = project();
        assert_eq!(norm.status, AlgebraicFiberProjectionStatus::Constructed);
        assert_eq!(norm.coefficients, expected);
        let global = || {
            project_algebraic_fiber_polynomial_image(
                &fiber, First, &image, Second, &root, config, policy,
            )
        };
        let result = global();
        assert_eq!(result.status, Status::Constructed);
        assert_eq!(result.coefficients, expected);
        assert_eq!(result.retained_relation.as_ref(), Some(&fiber));
        #[cfg(feature = "dispatch-trace")]
        {
            check_quotient_dispatch(local, 2, 358, 8);
            check_quotient_dispatch(global, 4, 358, 9);
            check_quotient_dispatch(project, 2, 8, 0);
        }
    }
}

/// Refuse the final table and the last fourteen-term output row of
/// z¹³−u² at u=x. The missing x term must retain its exact zero
/// slot between the constant and quadratic rows of the retry.
#[test]
fn fiber_storage_export() {
    use hypersolve::{
        AlgebraicFiberPolynomialImageProjectionConfig as Config,
        AlgebraicFiberPolynomialImageProjectionStatus as Status, BivariatePolynomial,
        CurveResultantParameter::{First, Second},
        project_algebraic_fiber_polynomial_image_relation,
    };
    let root = support::cbrt2();
    let fiber = BivariatePolynomial::new(vec![ints(&[0, 1]), ints(&[-1])]);
    let mut leading = vec![Real::zero(); 14];
    leading[13] = Real::one();
    let image = BivariatePolynomial::new(vec![leading, ints(&[0]), ints(&[-1])]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            project_algebraic_fiber_polynomial_image_relation(
                &fiber,
                First,
                &image,
                Second,
                &root,
                Config {
                    max_fiber_degree: 1,
                    max_retained_degree: 3,
                    max_image_degree_bound: 13,
                },
                policy,
            )
        };
        for failed in [
            refuse_final_row::<Real, _>(14, run),
            refuse_final_row::<Vec<Real>, _>(3, run),
        ] {
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert_eq!((failed.fiber_degree, failed.image_degree_bound), (1, 13));
            assert!(failed.retained_relation.is_none());
            assert!(failed.coefficients.is_empty());
            let retry = run();
            assert_eq!(retry.status, Status::Constructed);
            assert_eq!(retry.retained_relation.as_ref(), Some(&image));
            assert!(retry.coefficients.is_empty());
        }
        #[cfg(feature = "dispatch-trace")]
        check_quotient_dispatch(run, 2, 139, 3);
    }
}

/// Refuse the Sylvester matrix and the first
/// unit pivot minor for z²−1 and z³−2. A denied pivot must stop before
/// Berkowitz fallback. The resultant on retry is (1−2)(−1−2) = 3.
#[test]
fn fiber_storage_subresultant() {
    use hypersolve::{
        AlgebraicFiberSubresultantError as Error, BivariatePolynomial,
        subresultant_in_algebraic_fiber,
    };
    let root = support::cbrt2();
    let fiber = BivariatePolynomial::new(vec![ints(&[0, 0, 0, 0, 0, 1]), ints(&[-1])]);
    let constant = |n| BivariatePolynomial::new(vec![ints(&[n])]);
    let first = [-1, 0, 1].map(constant);
    let second = [-2, 0, 0, 1].map(constant);
    let run = || subresultant_in_algebraic_fiber(&first, &second, 0, &fiber, &root);
    for failed in [
        refuse_row::<Vec<Real>, _>(25, run),
        refuse_row::<Vec<Real>, _>(16, run),
    ] {
        assert_eq!(failed, Err(Error::StorageUnavailable));
        assert_eq!(run().unwrap(), [constant(3)]);
    }
    for entries in [25, 16, 9] {
        cancel_matrix(entries, run, |stopped| {
            assert_eq!(stopped, Err(Error::BudgetExhausted));
        });
    }
    // A second 5×5 table would duplicate the whole order-zero matrix.
    let layout = Layout::array::<Vec<Real>>(25).unwrap();
    ROW.set(Some((layout, 1)));
    let result = run();
    assert_eq!(ROW.take(), Some((layout, 0)));
    assert_eq!(result.unwrap(), [constant(3)]);
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(run, 0, 77, 3);

    // Order one for z³−2 and z⁴−3 uses a 5×6 rectangle and a 5×5
    // minor. Eliminating the first three monic columns leaves
    // [[2, −3, 0], [0, 2, −3]], giving −6 and 4 in ascending order.
    let third = [-3, 0, 0, 0, 1].map(constant);
    let linear = || subresultant_in_algebraic_fiber(&second, &third, 1, &fiber, &root);
    for entries in [30, 25, 16] {
        cancel_matrix(entries, linear, |stopped| {
            assert_eq!(stopped, Err(Error::BudgetExhausted));
        });
    }
    for failed in [
        refuse_row::<Vec<Real>, _>(30, linear),
        refuse_row::<Vec<Real>, _>(25, linear),
    ] {
        assert_eq!(failed, Err(Error::StorageUnavailable));
        assert_eq!(linear().unwrap(), [constant(-6), constant(4)]);
    }
}
