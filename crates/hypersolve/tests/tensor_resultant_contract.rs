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

/// A monic source with fractional coefficients also contributes to the common integer scale.
/// The three conjugates, counted with multiplicity, all equal 1/2.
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
