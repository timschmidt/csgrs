//! Check the elimination evidence consumed alongside sparse solutions.

use hyperreal::Real;
use hypersolve::{
    SparseBareissError, SparsePatternEntryStatus, SparseResidualTerm,
    analyze_sparse_bareiss_elimination_pattern,
    solve_sparse_linear_system_bareiss_pattern_preserving,
};

include!("support/hidden_positive.rs");

/// Retain each nonzero integer source entry, in row-major order.
fn terms(matrix: &[[i32; 3]; 3]) -> Vec<SparseResidualTerm> {
    let mut terms = Vec::new();
    for (row, values) in matrix.iter().enumerate() {
        for (column, &value) in values.iter().enumerate() {
            if value != 0 {
                terms.push(SparseResidualTerm {
                    row,
                    column,
                    coefficient: value.into(),
                });
            }
        }
    }
    terms
}

/// With first pivot 2, the untouched trailing block still needs its factor 2.
/// At the second step its final entry is (2*4 - 2*2)/2 = 2.
#[test]
fn skipped_column_preserves_fraction_free_minors_and_rhs() {
    let input = terms(&[[2, 0, 0], [0, 1, 1], [0, 1, 2]]);
    let rhs = [6.into(), 3.into(), 5.into()];
    let result =
        solve_sparse_linear_system_bareiss_pattern_preserving(3, 3, &input, &rhs, -64).unwrap();
    assert_eq!(result.solution, [3, 1, 2].map(Real::from));
    assert!(result.sparse_residual_replay.accepted);
    assert_eq!(
        result
            .pivots
            .iter()
            .map(|p| p.value.clone())
            .collect::<Vec<_>>(),
        [2, 2, 2].map(Real::from)
    );
    assert_eq!(
        result.upper_rows.concat(),
        terms(&[[2, 0, 0], [0, 2, 2], [0, 0, 2]])
    );
}

/// After a swap the selected row position can refer to a different original
/// source. A fill pivot has no source entry unless that coordinate was supplied.
#[test]
fn symbolic_pivot_status_follows_the_source_row() {
    use SparsePatternEntryStatus::{CertifiedNonzero, UnknownSign};
    let mut input = terms(&[[0, 1, 0], [1, 0, 0], [0, 0, 1]]);
    input[0].coefficient = hidden_positive();
    let pattern = analyze_sparse_bareiss_elimination_pattern(3, 3, &input, -64).unwrap();
    assert_eq!(pattern.steps[0].row_swap, Some((0, 1)));
    assert_eq!(pattern.steps[0].pivot_status, Some(CertifiedNonzero));
    assert_eq!(pattern.steps[1].pivot_status, Some(UnknownSign));
    assert_eq!(pattern.steps[2].pivot_status, Some(CertifiedNonzero));
}

/// A pivot introduced by fill inherits only the original source entry’s status.
#[test]
fn a_fill_pivot_distinguishes_an_absent_entry_from_an_explicit_zero() {
    let mut input = terms(&[[1, 1, 0], [1, 0, 0], [0, 0, 1]]);
    for status in [None, Some(SparsePatternEntryStatus::CertifiedZero)] {
        let pattern = analyze_sparse_bareiss_elimination_pattern(3, 3, &input, -64).unwrap();
        assert!(pattern.steps[0].fill_in.contains(&(1, 1)));
        assert_eq!(pattern.steps[1].pivot_status, status);
        input.push(SparseResidualTerm {
            row: 1,
            column: 1,
            coefficient: Real::zero(),
        });
    }
}

/// Subtracting the two nearly equal trailing products at step one cannot
/// establish whether the updated entry can be dropped from the sparse row.
#[test]
fn unresolved_update_reports_its_elimination_step() {
    let mut input = terms(&[[1, 0, 0], [0, 1, 1], [0, 1, 1]]);
    input.last_mut().unwrap().coefficient = Real::one() + hidden_positive();
    let error = solve_sparse_linear_system_bareiss_pattern_preserving(
        3,
        3,
        &input,
        &[Real::zero(), Real::zero(), Real::zero()],
        -64,
    )
    .unwrap_err();
    assert_eq!(error, SparseBareissError::UndecidedPivot { pivot: 1 });
}

/// A disconnected symbolic equation retains its certified solution even when its
/// published pivot includes the irrational scale from a different block.
#[test]
fn independent_symbolic_row_preserves_its_solution() {
    let mut input = terms(&[[1, 0, 0], [0, 1, 0], [0, 0, 1]]);
    input[0].coefficient = Real::pi();
    let rhs = [Real::pi(), Real::e(), Real::one()];
    let report =
        solve_sparse_linear_system_bareiss_pattern_preserving(3, 3, &input, &rhs, -64).unwrap();
    assert!(report.sparse_residual_replay.accepted);
    assert_eq!(report.solution, [Real::one(), Real::e(), Real::one()]);
    assert_eq!(report.pivots[1].value, Real::pi());
}
