//! Check singularity and affine rank decisions based on Bareiss determinants.

use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, Sign, classify_real_sign};
use hyperreal::Real;
use hypersolve::{
    BareissError, solve_dense_linear_system_bareiss, solve_dense_linear_system_bareiss_multi_rhs,
};

include!("support/hidden_positive.rs");

/// Exercise independent single-column and batched elimination, including a batch without RHS columns.
fn check_error(matrix: &[Vec<Real>], policy: PredicatePolicy, expected: BareissError) {
    let rhs = vec![Real::zero(); matrix.len()];
    assert_eq!(
        solve_dense_linear_system_bareiss(matrix, &rhs, -64, policy).unwrap_err(),
        expected
    );
    for columns in [vec![], vec![rhs.clone(), rhs.clone()]] {
        assert_eq!(
            solve_dense_linear_system_bareiss_multi_rhs(matrix, &columns, -64, policy).unwrap_err(),
            expected
        );
    }
}

/// A diagonal matrix loses its first available pivot exactly at the missing diagonal entry.
#[test]
fn singularity_identifies_the_exhausted_column() {
    for pivot in 0..3 {
        let mut matrix = vec![vec![Real::zero(); 3]; 3];
        for (i, row) in matrix.iter_mut().enumerate() {
            if i != pivot {
                row[i] = Real::one();
            }
        }
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            check_error(&matrix, policy, BareissError::Singular { pivot });
        }
    }
}

/// The determinant is exactly 2^-2048 in each system. A rounded zero cannot prove singularity
/// at the final determinant check or during the preceding search for a pivot.
#[test]
fn approximate_zero_cannot_prove_singularity() {
    let tiny = hidden_positive();
    assert!(matches!(
        classify_real_sign(&tiny, PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: Sign::Zero,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    for matrix in [
        vec![vec![tiny.clone()]],
        vec![vec![tiny, Real::zero()], vec![Real::zero(), Real::one()]],
    ] {
        for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
            check_error(
                &matrix,
                policy,
                BareissError::UndecidedPivot {
                    pivot: matrix.len() - 1,
                },
            );
        }
    }
}

/// A single affine equation involving y with coefficient one has rank one
/// regardless of the unknown sign of the preceding x coefficient. A second
/// independent row can raise the rank and requires an actual determinant proof.
#[test]
fn rank_requires_one_nonzero_minor_at_the_highest_possible_order() {
    use hypersolve::{
        Constraint, ExactAffineRankStatus, Expr, Problem, SymbolId, analyze_exact_affine_rank,
    };
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    problem.add_variable("y", Real::zero());
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    problem.add_constraint(Constraint::equality(
        "row",
        Expr::real(hidden_positive()) * x + y.clone(),
    ));
    let rank = analyze_exact_affine_rank(&problem.analyze(), -64);
    assert_eq!(rank.status, ExactAffineRankStatus::Certified);
    assert_eq!(
        (
            rank.coefficient_rank,
            rank.augmented_rank,
            rank.degrees_of_freedom
        ),
        (Some(1), Some(1), Some(1))
    );
    problem.add_constraint(Constraint::equality("independent", y));
    let rank = analyze_exact_affine_rank(&problem.analyze(), -64);
    assert_eq!(rank.status, ExactAffineRankStatus::Undecided);
    assert_eq!(rank.error, Some(BareissError::UndecidedPivot { pivot: 1 }));
    assert_eq!((rank.coefficient_rank, rank.augmented_rank), (None, None));
}
