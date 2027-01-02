//! Exercise checked trivariate grids, elimination and substitution.
//! Ragged input, explicit padding and a failed reservation carry different meanings.

use super::*;

/// Lift the exact horizontal coordinate −2+4t¹² and verify all 25 stored
/// coefficients of its square. A rejected coordinate, padded row or
/// convolution must be distinguishable from an empty argument list.
#[test]
fn trivariate_lift_and_product_refusal() {
    use hypersolve::{
        TrivariatePolynomial as P,
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let mut x = vec![Real::zero(); 13];
    x[0] = Real::from(-2);
    x[12] = Real::from(4);
    let lift = || P::from_axis_polynomial(&x, 2);
    let denied = Err(UncertaintyReason::StorageUnavailable);
    assert_eq!(refuse_row::<Real, _>(13, lift), denied);
    let p = lift().unwrap();
    assert_eq!(p.coefficients[0][0], x);
    let row = hypersolve::BivariatePolynomial::new(vec![x.clone()]);
    let embed = || hypersolve::trivariate_arithmetic::trivariate_from_bivariate_axes(&row, [0, 2]);
    assert_eq!(refuse_row::<Real, _>(13, embed), denied);
    assert_eq!(embed().unwrap(), p);
    let unit = hypersolve::BivariatePolynomial::new(vec![vec![Real::one()]]);
    let cancel = || P::ab_ac_determinant(&unit, &row, &unit, &row);
    assert_eq!(refuse_row::<Real, _>(13, cancel), denied);
    assert_eq!(
        cancel().unwrap().coefficients,
        vec![vec![vec![Real::zero(); 13]]]
    );
    let ragged = vec![vec![], vec![x.clone()]];
    assert_eq!(
        refuse_row::<Real, _>(13, || P::from_coefficients(ragged)),
        denied
    );
    let padded = P::from_coefficients(vec![vec![], vec![x.clone()]]).unwrap();
    assert_eq!(padded.coefficients[0][0], vec![Real::zero(); 13]);
    assert_eq!(padded.coefficients[1][0], x);
    let square = || P::sum_products(&[(&p, &p, false)]);
    assert_eq!(refuse_row::<Real, _>(25, square), denied);
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        for result in [
            lift(),
            square(),
            p.scale(&Real::one()),
            p.add(&p),
            P::linear_combination(&[(&p, &Real::one())]),
        ] {
            assert_eq!(result, Err(UncertaintyReason::BudgetExhausted));
        }
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(lift().unwrap(), p);
    let mut expected = vec![Real::zero(); 25];
    expected[0] = Real::from(4);
    expected[12] = Real::from(-16);
    expected[24] = Real::from(16);
    assert_eq!(square().unwrap().coefficients, vec![vec![expected]]);
}

/// Copy the original three-axis layout without rectangularizing ragged
/// planes or losing the trailing zero on the last row.
#[test]
fn checked_trivariate_copy_keeps_ragged_rows() {
    use hypersolve::{TrivariatePolynomial, radical_expression::ExactPolynomialRing};
    let polynomial = TrivariatePolynomial {
        coefficients: vec![vec![], vec![ints(&[1]), vec![], ints(&[2, 0])]],
    };
    let copy = || polynomial.checked_copy();
    assert!(refuse_row::<Vec<Vec<Real>>, _>(2, copy).is_none());
    assert!(refuse_row::<Vec<Real>, _>(3, copy).is_none());
    assert!(refuse_row::<Real, _>(1, copy).is_none());
    assert!(refuse_row::<Real, _>(2, copy).is_none());
    assert_eq!(copy().unwrap().coefficients, polynomial.coefficients);
}

/// The roots of 2x²−1 turn (1+2t)+(3+4t)x into the homogeneous
/// resultant 2(1+2t)²−(3+4t)². Refuse the scalar initializer,
/// the grid copy and a product before replaying the exact coefficients.
#[test]
fn linear_resultant_refusal() {
    use hypersolve::{BivariatePolynomial, exact_factor::bivariate_linear_root_resultant};
    let constant = BivariatePolynomial::new(vec![ints(&[1, 2])]);
    let slope = BivariatePolynomial::new(vec![ints(&[3, 4])]);
    let relation = ints(&[-1, 0, 2]);
    let run = || bivariate_linear_root_resultant(&constant, &slope, &relation);
    let refused = Err(PolynomialProofError::StorageUnavailable);
    assert_eq!(refuse_row::<Real, _>(1, run), refused);
    assert_eq!(refuse_row::<Vec<Real>, _>(1, run), refused);
    assert_eq!(refuse_row::<Real, _>(2, run), refused);
    assert_eq!(refuse_row::<Real, _>(3, run), refused);
    #[cfg(feature = "dispatch-trace")]
    assert_eq!(
        check_quotient_dispatch(run, 0, 12, 2).path_count("real", "mul", "exact-rational"),
        17
    );
    assert_eq!(
        run().unwrap().unwrap().coefficients,
        vec![ints(&[-7, -16, -8])]
    );
}

/// With P=1+t+⋯+t¹⁰ the two roots of 2x²−1 give the padded
/// resultant 4(P+1)²−2 for P+x+2x². Refuse the first copied
/// row and then the last product. Check every power after retry.
#[test]
fn quadratic_resultant_refusal() {
    use hypersolve::{BivariatePolynomial, exact_factor::bivariate_quadratic_constraint_resultant};
    let polynomial = BivariatePolynomial::new(vec![vec![Real::one(); 11], ints(&[1]), ints(&[2])]);
    let relation = ints(&[-1, 0, 2]);
    let run = || bivariate_quadratic_constraint_resultant(&polynomial, &relation);
    let refused = Err(PolynomialProofError::StorageUnavailable);
    assert_eq!(refuse_row::<Real, _>(11, run), refused);
    assert_eq!(refuse_final_row::<Real, _>(21, run), refused);
    #[cfg(feature = "dispatch-trace")]
    assert_eq!(
        check_quotient_dispatch(run, 0, 52, 0).path_count("real", "mul", "exact-rational"),
        158
    );
    assert_eq!(
        run().unwrap().unwrap(),
        ints(&[
            14, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 40, 36, 32, 28, 24, 20, 16, 12, 8, 4
        ])
    );
}

/// Both direct resultant formulas must keep a work denial distinct
/// from an unsupported degree, even if the shape would otherwise fit.
#[test]
fn selected_resultant_work_refusal() {
    use hypersolve::{
        BivariatePolynomial,
        exact_factor::{bivariate_linear_root_resultant, bivariate_quadratic_constraint_resultant},
        work_budget::{WorkBudget, WorkKind, consume, with_budget},
    };
    let p = BivariatePolynomial::new(vec![ints(&[1, 2])]);
    let relation = ints(&[-1, 0, 2]);
    let stopped = with_budget(WorkBudget::ZERO, || {
        let receipt = consume(WorkKind::RootRefinement, 1).unwrap_err();
        assert_eq!(
            bivariate_linear_root_resultant(&p, &p, &relation),
            Err(PolynomialProofError::BudgetExceeded(receipt))
        );
        assert_eq!(
            bivariate_quadratic_constraint_resultant(&p, &relation),
            Err(PolynomialProofError::BudgetExceeded(receipt))
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
}

/// At every root of x⁴ = 1, 1 + x⁶ reduces to 1 + x².
/// Deny the relation before the first division, then deny padding
/// in a ragged input. Neither may publish a partial remainder.
#[test]
fn trivariate_relation_refusal() {
    use hypersolve::{
        TrivariatePolynomial, trivariate_arithmetic::trivariate_reduce_axis_mod_defining,
    };
    let p = TrivariatePolynomial::from_axis_polynomial(&ints(&[1, 0, 0, 0, 0, 0, 1]), 0).unwrap();
    let relation = ints(&[-1, 0, 0, 0, 1]);
    let reduce = |p| trivariate_reduce_axis_mod_defining(p, 0, &relation);
    let input = p.clone();
    assert_eq!(
        refuse_row::<Real, _>(4, || reduce(input)),
        Err(UncertaintyReason::StorageUnavailable)
    );
    let mut ragged = p.clone();
    ragged.coefficients[0].push(vec![Real::one(); 11]);
    assert_eq!(
        refuse_row::<Real, _>(11, || reduce(ragged)),
        Err(UncertaintyReason::StorageUnavailable)
    );
    let unknown = [Real::one(), support::unknown_zero()];
    assert_eq!(
        trivariate_reduce_axis_mod_defining(p.clone(), 0, &unknown),
        Err(UncertaintyReason::RealSign)
    );
    let remainder = reduce(p).unwrap();
    assert_eq!(
        remainder.coefficients,
        vec![
            vec![ints(&[1])],
            vec![ints(&[0])],
            vec![ints(&[1])],
            vec![ints(&[0])]
        ]
    );
}

/// Refuse Pascal storage and both output grids in z¹². Check every
/// coefficient of (x+y)¹² and (xy)¹² on retry, including high zeros.
#[test]
fn trivariate_substitution_refusal() {
    use hypersolve::{
        TrivariatePolynomial,
        trivariate_arithmetic::{
            trivariate_substitute_product_axis, trivariate_substitute_sum_axis,
        },
    };
    let mut row = vec![Real::zero(); 13];
    row[12] = Real::one();
    let p = TrivariatePolynomial::from_axis_polynomial(&row, 2).unwrap();
    let sum = || trivariate_substitute_sum_axis(&p, 0, 1, 2);
    let product = || trivariate_substitute_product_axis(&p, 0, 1, 2);
    let refused = Err(PolynomialProofError::StorageUnavailable);
    assert_eq!(refuse_row::<Vec<Real>, _>(13, sum), refused);
    assert_eq!(refuse_row::<Real, _>(13, sum), refused);
    assert_eq!(refuse_final_row::<Real, _>(13, sum), refused);
    assert_eq!(refuse_row::<Vec<Real>, _>(13, product), refused);
    assert_eq!(refuse_final_row::<Real, _>(13, product), refused);
    let mut expected = vec![vec![Real::zero(); 13]; 13];
    expected[12][12] = Real::one();
    assert_eq!(product().unwrap().unwrap().coefficients, expected);
    expected[12][12] = Real::zero();
    for (i, c) in [1, 12, 66, 220, 495, 792, 924, 792, 495, 220, 66, 12, 1]
        .into_iter()
        .enumerate()
    {
        expected[i][12 - i] = Real::from(c);
    }
    assert_eq!(sum().unwrap().unwrap().coefficients, expected);
}

/// Each reduction must observe a stopped work scope before
/// substitution. The next scope may still reduce the same source.
#[test]
fn trivariate_reduction_cancellation() {
    use hypersolve::{
        TrivariatePolynomial,
        trivariate_arithmetic::{
            trivariate_reduce_axis_mod_defining, trivariate_substitute_product_axis,
            trivariate_substitute_sum_axis,
        },
        work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget},
    };
    let p = TrivariatePolynomial::from_axis_polynomial(&ints(&[1, 2]), 0).unwrap();
    let relation = ints(&[-3, 1]);
    let reduce = || trivariate_reduce_axis_mod_defining(p.clone(), 0, &relation);
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        assert_eq!(reduce(), Err(UncertaintyReason::BudgetExhausted));
        for sub in [
            trivariate_substitute_sum_axis,
            trivariate_substitute_product_axis,
        ] {
            assert!(
                matches!(sub(&p,0,1,2),Err(PolynomialProofError::BudgetExceeded(receipt)) if receipt.kind()==WorkKind::Cancellation)
            );
        }
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(reduce().unwrap().coefficients, vec![vec![ints(&[7])]]);
}

/// Pad the missing rows with zeros. Both the coefficient grid and
/// the final three extents can be refused before publishing the tensor.
#[test]
fn trivariate_tensor_reservation_retry() {
    let polynomial = hypersolve::TrivariatePolynomial {
        coefficients: vec![vec![], vec![ints(&[1]), vec![], ints(&[2, 0])]],
    };
    let dense = || polynomial.to_dense_polynomial();
    assert_eq!(
        refuse_row::<Real, _>(12, dense),
        Err(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<usize, _>(3, dense),
        Err(UncertaintyReason::StorageUnavailable)
    );
    let missing = hypersolve::TrivariatePolynomial {
        coefficients: vec![vec![vec![]]],
    };
    assert_eq!(
        missing.to_dense_polynomial(),
        Err(UncertaintyReason::Unsupported)
    );
    // Cancelling on the shape row must also suppress the completed grid.
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        WATCH.set(Some(Layout::array::<usize>(3).unwrap()));
        CANCEL_ON_WATCH.set(Some(token.clone()));
        let result = dense();
        assert!(WATCH.take().is_none());
        assert!(CANCEL_ON_WATCH.take().is_none());
        assert_eq!(result, Err(UncertaintyReason::BudgetExhausted));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    let grid = dense().unwrap();
    assert_eq!(grid.dimensions(), &[2, 3, 2]);
    assert_eq!(
        grid.coefficients(),
        ints(&[0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 2, 0])
    );
}
