//! Refuse the dimension-sized tables of a symbolic sparse factorization.

use super::refuse_row;
use hyperreal::Real;
use hypersolve::{
    SparseBareissError, SparsePatternError, SparseResidualTerm, SymbolicSparseEliminationStep,
    analyze_sparse_bareiss_elimination_pattern, solve_sparse_linear_system_bareiss_minimum_degree,
    solve_sparse_linear_system_bareiss_pattern_preserving,
};

/// A valid empty pattern still needs a source permutation and one step
/// per column. After either reservation fails, retry must record every
/// missing pivot without inventing fill.
#[test]
fn empty_pattern_tables() {
    let run = || analyze_sparse_bareiss_elimination_pattern(7, 7, &[], -64);
    assert_eq!(
        refuse_row::<usize, _>(7, run),
        Err(SparsePatternError::StorageUnavailable)
    );
    assert_eq!(
        refuse_row::<SymbolicSparseEliminationStep, _>(7, run),
        Err(SparsePatternError::StorageUnavailable)
    );
    let report = run().unwrap();
    assert!(report.structurally_singular);
    assert_eq!(report.steps.len(), 7);
    for (i, step) in report.steps.iter().enumerate() {
        assert_eq!(step.pivot, i);
        assert_eq!(step.selected_row, None);
        assert!(step.fill_in.is_empty());
    }
    assert!(report.final_pattern.is_empty());
}

/// Both sparse schedules must preserve a refused source permutation
/// through their pattern error. Replaying the identity gives the exact
/// right-hand side with a certified zero residual in each source row.
#[test]
fn sparse_solver_pattern_refusal() {
    let terms = std::array::from_fn::<_, 7, _>(|i| SparseResidualTerm {
        row: i,
        column: i,
        coefficient: Real::one(),
    });
    let rhs = [2, 0, -1, 3, 5, 7, 11].map(Real::from);
    let authored =
        || solve_sparse_linear_system_bareiss_pattern_preserving(7, 7, &terms, &rhs, -64);
    let reordered = || solve_sparse_linear_system_bareiss_minimum_degree(7, 7, &terms, &rhs, -64);
    let expected = SparseBareissError::Pattern(SparsePatternError::StorageUnavailable);
    assert_eq!(refuse_row::<usize, _>(7, authored).unwrap_err(), expected);
    assert_eq!(refuse_row::<usize, _>(7, reordered).unwrap_err(), expected);
    let a = authored().unwrap();
    let b = reordered().unwrap();
    assert_eq!(a.solution, rhs);
    assert_eq!(b.solution, rhs);
    assert!(a.sparse_residual_replay.accepted);
    assert!(b.source_residual_replay.accepted);
}
