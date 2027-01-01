//! Sparse replay must retain every stamped coefficient and every decided row.
//! A resource stop discards the assembly or batch and permits a fresh retry.

use super::{REFUSAL, cancel_row, refuse_final_row, refuse_row};
use hyperreal::{Real, RealSign};
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, exhaustion, with_budget};
use hypersolve::{
    SparseBareissError, SparseLinearSystem, SparseResidualBatchReplay,
    SparseResidualReplayError as Error, SparseResidualReplayRow, SparseResidualTerm,
    solve_sparse_linear_system_bareiss, solve_sparse_linear_system_bareiss_minimum_degree,
    solve_sparse_linear_system_bareiss_pattern_preserving,
};

/// Interleave repeated columns in a nearly empty rectangle. Even a
/// canceled stamp has a slot. The final column needs no dense storage.
#[test]
fn assembly() {
    let last = usize::MAX - 1;
    let terms = [(last, 5), (1, 4), (last, -5), (0, 3), (1, -1)].map(|(column, value)| {
        SparseResidualTerm {
            row: 4,
            column,
            coefficient: Real::from(value),
        }
    });
    let rhs = vec![Real::one(); 7];
    let build = || SparseLinearSystem::from_terms(7, usize::MAX, &terms, &rhs);
    assert_eq!(
        refuse_row::<Vec<(usize, Real)>, _>(7, build),
        Err(Error::StorageUnavailable)
    );
    // After the outer table the first stamp needs storage in its row.
    REFUSAL.set(Some((0, 1)));
    let result = build();
    assert_eq!(REFUSAL.take(), None);
    assert_eq!(result, Err(Error::StorageUnavailable));
    assert_eq!(
        refuse_final_row::<Real, _>(7, build),
        Err(Error::StorageUnavailable)
    );
    let system = build().unwrap();
    assert_eq!(system.column_count(), usize::MAX);
    assert_eq!(system.rhs(), rhs);
    assert_eq!(
        system.row_terms()[4],
        [(0, Real::from(3)), (1, Real::from(3)), (last, Real::zero())]
    );
    assert_eq!(system.row_terms().iter().map(Vec::len).sum::<usize>(), 3);
}

/// Force growth beyond the direct scan and refuse the column index.
/// Both sides of the scan boundary must merge repeated coordinates.
#[test]
fn wide_rows() {
    use super::{OBSERVED_NODE, refuse_layout};
    use std::{alloc::Layout, collections::HashMap};
    let terms: Vec<_> = (0..2)
        .flat_map(|row| {
            (0..2).flat_map(move |pass| {
                (0..32).rev().map(move |column| SparseResidualTerm {
                    row,
                    column,
                    coefficient: Real::from(if pass == 0 {
                        column as i32
                    } else {
                        row as i32 + 1
                    }),
                })
            })
        })
        .collect();
    let rhs = [Real::from(528), Real::from(560)];
    let build = || SparseLinearSystem::from_terms(2, 32, &terms, &rhs);
    let mut index = HashMap::<(usize, usize), usize>::new();
    OBSERVED_NODE.set(Some(Layout::new::<()>()));
    index.try_reserve(1).unwrap();
    let layout = OBSERVED_NODE.take().unwrap();
    assert_eq!(
        refuse_layout(layout, 0, build),
        Err(Error::StorageUnavailable)
    );
    let system = build().unwrap();
    for (row, terms) in system.row_terms().iter().enumerate() {
        assert_eq!(terms.len(), 32);
        for (i, (column, value)) in terms.iter().enumerate() {
            assert_eq!(*column, i);
            assert_eq!(*value, Real::from((i + row + 1) as i32));
        }
    }
    assert!(
        system
            .replay_candidate(&vec![Real::one(); 32], -64)
            .unwrap()
            .accepted
    );
}

/// Refuse the second candidate's evidence after a valid candidate. A
/// fresh replay must identify every rejected row in equation order.
#[test]
fn batch() {
    let terms = [0, 2, 5].map(|row| SparseResidualTerm {
        row,
        column: 0,
        coefficient: Real::one(),
    });
    let system = SparseLinearSystem::from_terms(7, 1, &terms, &vec![Real::zero(); 7]).unwrap();
    let candidates = [vec![Real::zero()], vec![Real::from(-2)]];
    let batch = || system.replay_batch(&candidates, -64);
    let refused = Err(Error::StorageUnavailable);
    assert_eq!(
        refuse_row::<SparseResidualBatchReplay, _>(2, batch),
        refused
    );
    assert_eq!(refuse_final_row::<Real, _>(7, batch), refused);
    assert_eq!(
        refuse_final_row::<SparseResidualReplayRow, _>(7, batch),
        refused
    );
    // Measure the final index allocation without assuming a growth factor.
    REFUSAL.set(Some((0, usize::MAX)));
    let baseline = batch();
    let count = usize::MAX - REFUSAL.take().unwrap().1;
    baseline.unwrap();
    REFUSAL.set(Some((0, count - 1)));
    let result = batch();
    assert_eq!(REFUSAL.take(), None);
    assert_eq!(result, refused);
    let retry = batch().unwrap();
    assert_eq!(
        (retry.accepted_candidates, retry.rejected_candidates),
        (1, 1)
    );
    assert!(retry.candidates[0].replay.accepted);
    let rejected = &retry.candidates[1];
    assert_eq!(rejected.first_nonzero_row, Some(0));
    assert_eq!(rejected.nonzero_rows, [0, 2, 5]);
    for (i, row) in rejected.replay.rows.iter().enumerate() {
        let stamped = matches!(i, 0 | 2 | 5);
        assert_eq!(row.row_index, i);
        assert_eq!(row.residual, Real::from(if stamped { -2 } else { 0 }));
        assert_eq!(
            row.sign,
            if stamped {
                RealSign::Negative
            } else {
                RealSign::Zero
            }
        );
    }
}

/// A canceled allocation can succeed. Neither assembly nor the
/// inner candidate call may then hand its report to the caller.
#[test]
fn stop() {
    let rhs = vec![Real::from(-1); 7];
    let build = || SparseLinearSystem::from_terms(7, 0, &[], &rhs);
    cancel_row::<Real>(7, || {
        let error = build().unwrap_err();
        assert_eq!(error, Error::WorkDenied(exhaustion().unwrap()));
    });
    let s = build().unwrap();
    let replay = || s.replay_candidate(&[], -64);
    assert_eq!(
        refuse_row::<SparseResidualReplayRow, _>(7, replay),
        Err(Error::StorageUnavailable)
    );
    cancel_row::<SparseResidualReplayRow>(7, || {
        let error = replay().unwrap_err();
        assert_eq!(error, Error::WorkDenied(exhaustion().unwrap()));
    });
    cancel_row::<SparseResidualBatchReplay>(1, || {
        let error = s.replay_batch(&[vec![]], -64).unwrap_err();
        assert_eq!(error, Error::WorkDenied(exhaustion().unwrap()));
    });
    let retry = replay().unwrap();
    assert!(!retry.accepted);
    assert_eq!(retry.residuals, vec![Real::one(); 7]);
}

/// Zero units permit an empty exact replay. A previously recorded
/// denial must survive even a zero-row system or empty batch.
#[test]
fn empty_replay_preserves_first_denial() {
    let build = || SparseLinearSystem::from_terms(0, 0, &[], &[]);
    let s = build().unwrap();
    let outcome = with_budget(WorkBudget::ZERO, || {
        assert!(s.replay_candidate(&[], -64).unwrap().accepted);
        assert_eq!(s.replay_batch(&[], -64).unwrap().candidate_count, 0);
        let first = consume(WorkKind::RootRefinement, 3).unwrap_err();
        assert_eq!(build(), Err(Error::WorkDenied(first)));
        assert_eq!(s.replay_candidate(&[], -64), Err(Error::WorkDenied(first)));
        assert_eq!(s.replay_batch(&[], -64), Err(Error::WorkDenied(first)));
    });
    let first = outcome.result.unwrap_err();
    assert_eq!(first.kind(), WorkKind::RootRefinement);
    assert_eq!(first.requested(), 3);
    assert!(s.replay_candidate(&[], -64).unwrap().accepted);
}

/// Each sparse solve must propagate a refused final source replay,
/// including after a successful solve in permuted coordinates.
#[test]
fn sparse_solves_require_source_receipts() {
    let terms = std::array::from_fn::<_, 7, _>(|i| SparseResidualTerm {
        row: i,
        column: i,
        coefficient: Real::one(),
    });
    let rhs = [2, 0, -1, 3, 5, 7, 11].map(Real::from);
    let dense = || solve_sparse_linear_system_bareiss(7, 7, &terms, &rhs, -64);
    let sparse = || solve_sparse_linear_system_bareiss_pattern_preserving(7, 7, &terms, &rhs, -64);
    let permuted = || solve_sparse_linear_system_bareiss_minimum_degree(7, 7, &terms, &rhs, -64);
    let refused = SparseBareissError::SparseReplay(Error::StorageUnavailable);
    assert_eq!(
        refuse_final_row::<SparseResidualReplayRow, _>(7, dense).unwrap_err(),
        refused
    );
    assert_eq!(
        refuse_final_row::<SparseResidualReplayRow, _>(7, sparse).unwrap_err(),
        refused
    );
    assert_eq!(
        refuse_final_row::<SparseResidualReplayRow, _>(7, permuted).unwrap_err(),
        refused
    );
    let a = dense().unwrap();
    let b = sparse().unwrap();
    let c = permuted().unwrap();
    assert_eq!(a.dense_solve.solution, rhs);
    assert_eq!(b.solution, rhs);
    assert_eq!(c.solution, rhs);
    assert!(a.sparse_residual_replay.accepted);
    assert!(b.sparse_residual_replay.accepted);
    assert!(c.source_residual_replay.accepted);
}
