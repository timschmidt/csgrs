//! Storage stops in convex projection, dense elimination and residual evidence.

use super::{refuse_final_row, refuse_matching_row, refuse_row};
use hyperreal::Real;
use hypersolve::residual_replay::DenseResidualReplayRow;
use hypersolve::{
    BareissError, PredicatePolicy, SimplexProjectionError, SimplexProjectionStatus,
    project_origin_onto_simplex, solve_dense_linear_system_bareiss,
    solve_dense_linear_system_bareiss_multi_rhs,
};

/// A singleton has no Gram system. Its own coordinates, source weight
/// and active index must still be stored before publishing the witness.
#[test]
fn singleton_coordinates() {
    let vertices = [vec![Real::one(); 7]];
    let run = || project_origin_onto_simplex(&vertices);
    let unavailable = Err(SimplexProjectionError::StorageUnavailable);
    assert_eq!(refuse_row::<Real, _>(7, run), unavailable);
    assert_eq!(refuse_row::<Real, _>(1, run), unavailable);
    assert_eq!(refuse_row::<usize, _>(1, run), unavailable);
    assert_eq!(refuse_matching_row::<usize, _>(1, 1, run), unavailable);
    let retry = run().unwrap();
    assert_eq!(retry.status, SimplexProjectionStatus::Certified);
    assert_eq!(retry.closest_point, vertices[0]);
    assert_eq!(retry.squared_distance, Real::from(7));
    assert_eq!(retry.barycentric_weights, [Real::one()]);
    assert_eq!(retry.active_vertices, [0]);
}

/// Neither endpoint is closest. Refusing the joint system after both
/// endpoint candidates must discard their provisional minimum.
#[test]
fn segment_gram_matrix() {
    let vertices = [
        [2, -1].map(Real::from).to_vec(),
        [2, 1].map(Real::from).to_vec(),
    ];
    let run = || project_origin_onto_simplex(&vertices);
    let unavailable = Err(SimplexProjectionError::StorageUnavailable);
    assert_eq!(refuse_row::<Vec<Real>, _>(3, run), unavailable);
    for i in 0..4 {
        assert_eq!(refuse_matching_row::<Real, _>(3, i, run), unavailable);
    }
    // The last such requests materialize dense replay, the winning
    // weights and their source indices.
    assert_eq!(
        refuse_final_row::<DenseResidualReplayRow, _>(3, run),
        unavailable
    );
    assert_eq!(refuse_final_row::<Real, _>(2, run), unavailable);
    assert_eq!(refuse_final_row::<usize, _>(2, run), unavailable);
    let retry = run().unwrap();
    assert_eq!(retry.status, SimplexProjectionStatus::Certified);
    assert_eq!(retry.inspected_faces, 3);
    assert_eq!(retry.squared_distance, Real::from(4));
    assert_eq!(retry.active_vertices, [0, 1]);
}

/// Refuse the working matrix of an identity solve under both policies.
/// The second RHS must remain independently replayable on retry.
#[test]
fn dense_workspace() {
    let matrix = [[1, 0], [0, 1]].map(|r| r.map(Real::from).to_vec());
    let rhs = [[1, 2], [-3, 4]].map(|r| r.map(Real::from).to_vec());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let single = || solve_dense_linear_system_bareiss(&matrix, &rhs[0], -64, policy);
        let batch = || solve_dense_linear_system_bareiss_multi_rhs(&matrix, &rhs, -64, policy);
        assert_eq!(
            refuse_row::<Vec<Real>, _>(2, single).unwrap_err(),
            BareissError::StorageUnavailable
        );
        assert_eq!(
            refuse_row::<Vec<Real>, _>(2, batch).unwrap_err(),
            BareissError::StorageUnavailable
        );
        // Source rows, RHS, solution, Cramer numerators and residuals.
        for i in 0..6 {
            assert_eq!(
                refuse_matching_row::<Real, _>(2, i, single).unwrap_err(),
                BareissError::StorageUnavailable
            );
        }
        assert_eq!(
            refuse_row::<hypersolve::BareissPivot, _>(1, single).unwrap_err(),
            BareissError::StorageUnavailable
        );
        assert_eq!(
            refuse_final_row::<DenseResidualReplayRow, _>(2, single).unwrap_err(),
            BareissError::StorageUnavailable
        );
        // The second column's receipt is required even after the first
        // column has replayed successfully.
        assert_eq!(
            refuse_final_row::<DenseResidualReplayRow, _>(2, batch).unwrap_err(),
            BareissError::StorageUnavailable
        );
        assert_eq!(
            refuse_row::<hypersolve::DenseResidualReplayReport, _>(2, batch).unwrap_err(),
            BareissError::StorageUnavailable
        );
        let retry = single().unwrap();
        assert_eq!(retry.solution, rhs[0]);
        assert!(retry.residual_replay.accepted);
        let retry = batch().unwrap();
        assert_eq!(retry.solutions, rhs);
        assert_eq!(retry.residual_replays.len(), 2);
        assert!(retry.residual_replays.iter().all(|r| r.accepted));
    }
}

/// Neither a missing residual vector nor absent sign evidence can
/// turn a nonzero balance into a successful zero-row replay.
#[test]
fn dense_replay_rejection_survives_retry() {
    use hypersolve::{DenseResidualReplayError, replay_dense_linear_residuals};
    let matrix = vec![vec![Real::one()]; 5];
    let rhs = vec![Real::zero(); 5];
    let x = [Real::one()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || replay_dense_linear_residuals(&matrix, &rhs, &x, -64, policy);
        let unavailable = Err(DenseResidualReplayError::StorageUnavailable);
        assert_eq!(refuse_row::<Real, _>(5, run), unavailable);
        assert_eq!(refuse_row::<DenseResidualReplayRow, _>(5, run), unavailable);
        let retry = run().unwrap();
        assert!(!retry.accepted);
        assert_eq!(retry.residuals, vec![Real::one(); 5]);
        assert_eq!(retry.rows.len(), 5);
        for (i, row) in retry.rows.iter().enumerate() {
            assert_eq!(row.row_index, i);
            assert_eq!(row.sign, hyperreal::RealSign::Positive);
            assert_eq!(row.certainty, hypersolve::PredicateCertainty::Exact);
        }
    }
}

/// Dense materialization of a sparse system must preserve the same
/// storage error before elimination and before sparse residual replay.
#[test]
fn sparse_staging_and_retry() {
    use hypersolve::{SparseBareissError, SparseResidualTerm, solve_sparse_linear_system_bareiss};
    let terms = [SparseResidualTerm {
        row: 0,
        column: 0,
        coefficient: Real::one(),
    }];
    let rhs = [Real::from(5)];
    let run = || solve_sparse_linear_system_bareiss(1, 1, &terms, &rhs, -64);
    for i in 0..2 {
        assert_eq!(
            refuse_matching_row::<Vec<Real>, _>(1, i, run).unwrap_err(),
            SparseBareissError::DenseSolve(BareissError::StorageUnavailable)
        );
    }
    let retry = run().unwrap();
    assert_eq!(retry.dense_solve.solution, rhs);
    assert!(retry.sparse_residual_replay.accepted);
}
