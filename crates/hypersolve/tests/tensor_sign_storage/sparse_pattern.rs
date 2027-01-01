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

/// Refuse classified entries and the final ordered coordinates independently.
/// The source identity must remain intact after cancellation at either table.
#[test]
fn pattern_evidence_is_atomic() {
    use super::{cancel_row, refuse_final_row};
    use hypersolve::{SparsePatternEntry, work_budget::exhaustion};
    let terms = std::array::from_fn::<_, 7, _>(|i| SparseResidualTerm {
        row: i,
        column: i,
        coefficient: Real::one(),
    });
    let run = || analyze_sparse_bareiss_elimination_pattern(7, 7, &terms, -64);
    let refused = Err(SparsePatternError::StorageUnavailable);
    assert_eq!(refuse_row::<SparsePatternEntry, _>(7, run), refused);
    assert_eq!(refuse_final_row::<(usize, usize), _>(7, run), refused);
    cancel_row::<SparsePatternEntry>(7, || {
        let error = run().unwrap_err();
        assert_eq!(error, SparsePatternError::WorkDenied(exhaustion().unwrap()));
    });
    let report = run().unwrap();
    assert!(report.fully_certified_pattern());
    assert_eq!(
        report.final_pattern,
        (0..7).map(|i| (i, i)).collect::<Vec<_>>()
    );
    assert!(
        report
            .steps
            .iter()
            .all(|step| step.active_nonzeros_after_step == 7)
    );
}

/// Losing any numeric table must discard the candidate, including the
/// separately scaled upper rows retained as evidence. Use extra zero
/// stamps so the permuted input has its own distinguishable allocation.
#[test]
fn numeric_tables_and_permutation() {
    use super::{cancel_row, refuse_final_row};
    use hypersolve::{BareissPivot, work_budget::exhaustion};
    let mut terms: Vec<_> = (0..7)
        .map(|i| SparseResidualTerm {
            row: i,
            column: i,
            coefficient: Real::one(),
        })
        .collect();
    terms.resize(
        17,
        SparseResidualTerm {
            row: 0,
            column: 0,
            coefficient: Real::zero(),
        },
    );
    let rhs = [2, 0, -1, 3, 5, 7, 11].map(Real::from);
    let solve = || solve_sparse_linear_system_bareiss_pattern_preserving(7, 7, &terms, &rhs, -64);
    let reorder = || solve_sparse_linear_system_bareiss_minimum_degree(7, 7, &terms, &rhs, -64);
    let refused = SparseBareissError::StorageUnavailable;
    assert_eq!(
        refuse_final_row::<Vec<SparseResidualTerm>, _>(7, solve).unwrap_err(),
        refused
    );
    assert_eq!(
        refuse_row::<BareissPivot, _>(7, solve).unwrap_err(),
        refused
    );
    assert_eq!(
        refuse_row::<SparseResidualTerm, _>(17, reorder).unwrap_err(),
        refused
    );
    cancel_row::<BareissPivot>(7, || {
        let error = solve().unwrap_err();
        assert_eq!(error, SparseBareissError::WorkDenied(exhaustion().unwrap()));
    });
    let a = solve().unwrap();
    let b = reorder().unwrap();
    assert_eq!(a.solution, rhs);
    assert_eq!(b.solution, rhs);
    assert_eq!(a.pivots.len(), 7);
    assert_eq!(a.upper_rows.concat(), terms[..7]);
    assert!(a.sparse_residual_replay.accepted);
    assert!(b.source_residual_replay.accepted);
}

/// Neither an empty input nor missing pivots can mask a prior denial.
/// Retry without the exhausted scope must recover both valid outcomes.
#[test]
fn denied_schedule_preserves_receipt() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let empty = || solve_sparse_linear_system_bareiss_pattern_preserving(0, 0, &[], &[], -64);
    let unstamped =
        || solve_sparse_linear_system_bareiss_minimum_degree(1, 1, &[], &[Real::one()], -64);
    let outcome = with_budget(WorkBudget::ZERO, || {
        assert!(empty().unwrap().sparse_residual_replay.accepted);
        let denial = consume(WorkKind::AlgebraicPromotion, 3).unwrap_err();
        let expected = SparseBareissError::Pattern(SparsePatternError::WorkDenied(denial));
        assert_eq!(empty().unwrap_err(), expected);
        assert_eq!(unstamped().unwrap_err(), expected);
    });
    let receipt = outcome.result.unwrap_err();
    assert_eq!(receipt.kind(), WorkKind::AlgebraicPromotion);
    assert_eq!(receipt.requested(), 3);
    assert!(empty().unwrap().sparse_residual_replay.accepted);
    assert_eq!(
        unstamped().unwrap_err(),
        SparseBareissError::UncertifiedPattern
    );
}
