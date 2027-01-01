//! Coefficient scale, rejected allocations and budget receipts for dense tensor elimination.

use hyperreal::Real;
use hypersolve::{
    DenseTensorPolynomial as Tensor, TensorConstraintResultantStatus as Status,
    TrivariatePolynomial, resultant_tensor_polynomial_univariate_constraint as eliminate,
    work_budget::{WorkKind, with_coefficient_bit_limit},
};

/// Eliminating x = 2 from (x² + t)/2 gives 2 + t/2, including its rational content.
#[test]
fn direct_norm_keeps_the_coefficient_scale() {
    let half = (Real::one() / Real::from(2)).unwrap();
    let polynomial = Tensor::try_new(
        vec![3, 2],
        vec![
            Real::zero(),
            half.clone(),
            Real::zero(),
            Real::zero(),
            half.clone(),
            Real::zero(),
        ],
    )
    .unwrap();
    let report = eliminate(&polynomial, &[Real::from(-6), Real::from(3)], 0, -128);
    assert_eq!(report.status, Status::Constructed);
    assert_eq!(
        report.resultant.unwrap().coefficients(),
        &[Real::from(2), half]
    );
}

/// An impossible output rank must be declined before building a shape vector.
#[test]
fn axis_embedding_declines_unrepresentable_rank() {
    assert!(Tensor::from_axis_polynomial(usize::MAX, 0, &[Real::one()]).is_none());
}

/// A valid three-axis map still requires representable storage for the target rank.
#[test]
fn trivariate_embedding_declines_unrepresentable_rank() {
    let source = TrivariatePolynomial {
        coefficients: vec![vec![vec![Real::one()]]],
    };
    assert!(Tensor::from_trivariate(&source, usize::MAX, [0, 1, 2]).is_none());
}

/// Inspect the immediate report inside the scope as well as the outer denial.
/// After retrying with enough bits, the exact norm of c+x at x²=1 is c²−1.
#[test]
fn quadratic_norm_preserves_the_coefficient_limit_failure() {
    let c = Real::from(1_i64 << 40);
    let polynomial = Tensor::from_axis_polynomial(1, 0, &[c.clone(), Real::one()]).unwrap();
    let constraint = [Real::from(-1), Real::zero(), Real::one()];
    let run = || eliminate(&polynomial, &constraint, 0, -128);
    let denied = with_coefficient_bit_limit(64, || {
        let report = run();
        assert_eq!(report.status, Status::BudgetExhausted);
        assert!(report.resultant.is_none());
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::CoefficientGrowth
    );
    let retry = with_coefficient_bit_limit(128, run).result.unwrap();
    assert_eq!(
        retry.resultant.unwrap().coefficients(),
        &[&c * &c - Real::one()]
    );
}

/// Denying the direct quotient matrix cannot make a sample-grid result available.
#[test]
fn exhausted_direct_norm_stops_before_grid_fallback() {
    let c = Real::from(1_i64 << 40);
    let polynomial = Tensor::try_new(
        vec![3, 2],
        vec![
            c.clone(),
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::zero(),
        ],
    )
    .unwrap();
    let constraint = [Real::from(-1), Real::zero(), Real::one()];
    let run = || eliminate(&polynomial, &constraint, 0, -128);
    let denied = with_coefficient_bit_limit(24, || {
        let report = run();
        assert_eq!(report.status, Status::BudgetExhausted);
        assert!(report.resultant.is_none());
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::CoefficientGrowth
    );
    let retry = with_coefficient_bit_limit(128, run).result.unwrap();
    let constant = c + Real::one();
    assert_eq!(
        retry.resultant.unwrap().coefficients(),
        &[&constant * &constant, constant * Real::from(2), Real::one()]
    );
}

/// At the repeated root of -3(x−2)² the norm of (x²+t)/3 is (4+t)²/9.
/// Lift a constant axis to exercise the independent interpolation path, then
/// consume the output by setting t=−1 in another exact elimination.
#[test]
fn repeated_root_norm_agrees_across_ranks_and_composes() {
    let third = (Real::one() / Real::from(3)).unwrap();
    let polynomial = Tensor::try_new(
        vec![3, 2],
        vec![
            Real::zero(),
            third.clone(),
            Real::zero(),
            Real::zero(),
            third,
            Real::zero(),
        ],
    )
    .unwrap();
    let source = [Real::from(-12), Real::from(12), Real::from(-3)];
    let expected = [16, 8, 1].map(|n| (Real::from(n) / Real::from(9)).unwrap());
    for (axis, input) in [
        (0, polynomial.clone()),
        (1, polynomial.insert_independent_axis(0).unwrap()),
    ] {
        let result = eliminate(&input, &source, axis, -128).resultant.unwrap();
        assert_eq!(result.coefficients(), expected);
        let at_minus_one = eliminate(&result, &[Real::one(), Real::one()], axis, -128)
            .resultant
            .unwrap();
        assert_eq!(at_minus_one.coefficients(), &[Real::one()]);
    }
}

/// Normalize (2x−1)³ to (x−1/2)³, then evaluate −(x+t)/3 at its
/// triple root. The norm is −(1+2t)³/216, including the fiber scale.
#[test]
fn rational_source_and_negative_fiber_scale_remain_independent() {
    let third = (Real::one() / Real::from(3)).unwrap();
    let polynomial = Tensor::try_new(
        vec![2, 2],
        vec![Real::zero(), -third.clone(), -third, Real::zero()],
    )
    .unwrap();
    let result = eliminate(&polynomial, &[-1, 6, -12, 8].map(Real::from), 0, -128)
        .resultant
        .unwrap();
    let expected = [-1, -6, -12, -8].map(|n| (Real::from(n) / Real::from(216)).unwrap());
    assert_eq!(result.coefficients(), expected);
}

/// At x=2 the u term in t+(x−2)u vanishes. A certified drop of
/// the entire last axis retains its extent one, including when
/// the remaining polynomial is identically zero. The result is
/// an operand for the next elimination on the original first axis.
#[test]
fn sampled_norm_compacts_a_cancelled_axis_and_composes() {
    for slope in [0, 1] {
        let relation = Tensor::try_new(
            vec![2, 2, 2],
            [0, -2, 0, 1, slope, 0, 0, 0].map(Real::from).to_vec(),
        )
        .unwrap();
        let report = eliminate(&relation, &[-2, 1].map(Real::from), 1, -64);
        assert_eq!(report.status, Status::Constructed);
        assert_eq!(report.degree_bounds, [slope as usize, 1]);
        let norm = report.resultant.unwrap();
        assert_eq!(norm.dimensions(), &[slope as usize + 1, 1]);
        assert_eq!(
            norm.coefficients(),
            &[Real::zero(), Real::one()][..=slope as usize]
        );
        let at_three = eliminate(&norm, &[-3, 1].map(Real::from), 0, -64)
            .resultant
            .unwrap();
        assert_eq!(at_three.dimensions(), &[1]);
        assert_eq!(at_three.coefficients(), &[Real::from(3 * slope)]);
    }
}

/// The norm of 1+x over x²−7x+7 is 1+7+7 = 15. Each input fits
/// four bits including the denominator. The result needs exactly five.
/// Padding the eliminated axis bypasses the quadratic formula. Retaining
/// one or two axes then exercises the quotient matrix or the sample grid.
#[test]
fn tensor_norm_observes_the_final_coefficient_on_every_route() {
    let constraint = [7, -7, 1].map(Real::from);
    for shape in [vec![2], vec![3, 1], vec![3, 1, 1]] {
        let mut coefficients = vec![Real::one(); shape[0]];
        coefficients[2..].fill(Real::zero());
        let input = Tensor::try_new(shape.clone(), coefficients).unwrap();
        let run = || eliminate(&input, &constraint, 0, -128);
        let denied = with_coefficient_bit_limit(4, || {
            let report = run();
            assert_eq!(report.status, Status::BudgetExhausted, "{shape:?}");
            assert!(report.resultant.is_none());
            assert!(report.resultant_error.is_none());
        });
        let error = denied.result.unwrap_err();
        assert_eq!(error.kind(), WorkKind::CoefficientGrowth);
        assert_eq!((error.limit(), error.requested()), (4, 5));
        let retry = with_coefficient_bit_limit(5, run).result.unwrap();
        assert_eq!(retry.status, Status::Constructed);
        let norm = retry.resultant.unwrap();
        assert_eq!(norm.dimensions(), &shape[1..]);
        assert_eq!(norm.coefficients(), &[Real::from(15)]);
    }
}

/// At x=3 the grid sees 3 and −3 for t=0 and t=1. Both fit three
/// bits, but the recovered slope of 3−(3+x)t needs four. The extra
/// independent axis forces interpolation instead of the direct norm.
#[test]
fn interpolation_checks_coefficients_beyond_the_sample_sizes() {
    let polynomial =
        Tensor::try_new(vec![2, 2, 1], [3, -3, 0, -1].map(Real::from).to_vec()).unwrap();
    let constraint = [-3, 1].map(Real::from);
    let run = || eliminate(&polynomial, &constraint, 0, -128);
    let denied = with_coefficient_bit_limit(3, || {
        let report = run();
        assert_eq!(report.status, Status::BudgetExhausted);
        assert_eq!(report.degree_bounds, [1, 0]);
        assert!(report.resultant.is_none());
    });
    let error = denied.result.unwrap_err();
    assert_eq!(error.kind(), WorkKind::CoefficientGrowth);
    assert_eq!((error.limit(), error.requested()), (3, 4));
    let norm = with_coefficient_bit_limit(4, run)
        .result
        .unwrap()
        .resultant
        .unwrap();
    assert_eq!(norm.dimensions(), &[2, 1]);
    assert_eq!(norm.coefficients(), &[Real::from(3), Real::from(-6)]);
    let at_one = eliminate(&norm, &[-1, 1].map(Real::from), 0, -128)
        .resultant
        .unwrap();
    assert_eq!(at_one.coefficients(), &[Real::from(-3)]);
}

/// For 1+av and 2+av the nominal resultant in v is a. At a=0
/// both leading terms disappear, so the zero of the determinant
/// supplies no common root. The terminal order still stores 2+av.
#[test]
fn simultaneous_degree_drop_requires_replay() {
    use hypersolve::{
        BivariatePolynomial as P, TrivariatePolynomialAxis,
        TrivariatePolynomialSystemSubresultantStatus as SystemStatus,
        subresultant_trivariate_polynomial_system,
    };
    let linear = |constant: i32, slope: i32| {
        TrivariatePolynomial::new(vec![
            vec![vec![Real::from(constant)]],
            vec![vec![Real::zero(), Real::from(slope)]],
        ])
    };
    let coefficients = |slope, order| {
        let report = subresultant_trivariate_polynomial_system(
            &linear(1, slope),
            &linear(2, slope),
            TrivariatePolynomialAxis::Third,
            order,
            Default::default(),
        );
        assert_eq!(report.status, SystemStatus::Constructed);
        report.coefficients
    };
    let constant = |n: i32| P::new(vec![vec![Real::from(n)]]);
    let a = P::new(vec![vec![], vec![Real::one()]]);
    assert_eq!(coefficients(1, 0), std::slice::from_ref(&a));
    assert_eq!(coefficients(1, 1), [constant(2), a]);
    // Specializing the equations first leaves the empty determinant.
    assert_eq!(coefficients(0, 0), [constant(1)]);
}
