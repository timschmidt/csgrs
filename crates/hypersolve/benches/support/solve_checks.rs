//! Acceptance checks shared by the solver benchmarks and performance atlas.
//! Read the reported signs and qualifications without refining any scalar.
//! These checks assume square systems. They do not independently prove a
//! determinant, an elimination trace or the identity of the input equations.

use hyperlimit::Certainty;
use hyperreal::{Real, RealSign};
use hypersolve::{
    BareissSolveReport, DenseResidualReplayReport, SparseBareissSolveReport,
    SparseMinimumDegreeBareissSolveReport, SparsePatternPreservingBareissSolveReport,
    SparseResidualReplayReport,
};

/// Require a certified zero sign for every original equation, in source order.
/// A permitted approximate terminal cannot count toward an exact timing series.
pub(super) fn dense_replay(
    replay: &DenseResidualReplayReport,
    n: usize,
) -> Result<(), &'static str> {
    if !replay.accepted {
        return Err("rejected dense replay");
    }
    if replay.certainty == Certainty::Approximate
        || replay
            .rows
            .iter()
            .any(|row| row.certainty == Certainty::Approximate)
    {
        return Err("approximate dense replay");
    }
    if replay.residuals.len() != n
        || replay.rows.len() != n
        || replay
            .rows
            .iter()
            .enumerate()
            .any(|(i, row)| row.row_index != i || row.sign != RealSign::Zero)
    {
        return Err("incomplete or inconsistent dense replay");
    }
    Ok(())
}

/// Require the candidate, its Cramer numerators and both solve and replay
/// qualifications. A certified final replay alone cannot upgrade a pivot.
pub(super) fn dense(report: &BareissSolveReport, n: usize) -> Result<(), &'static str> {
    dense_replay(&report.residual_replay, n)?;
    if report.certainty == Certainty::Approximate {
        return Err("approximate dense solve");
    }
    if report.solution.len() != n || report.numerators.len() != n {
        return Err("incomplete dense solution");
    }
    Ok(())
}

/// Sparse replay uses strict decisions. Every row must certify zero.
pub(super) fn sparse_replay(
    replay: &SparseResidualReplayReport,
    n: usize,
) -> Result<(), &'static str> {
    if !replay.accepted {
        return Err("nonzero sparse residual in replay");
    }
    if replay.residuals.len() != n
        || replay.rows.len() != n
        || replay
            .rows
            .iter()
            .enumerate()
            .any(|(i, row)| row.row_index != i || row.sign != RealSign::Zero)
    {
        return Err("incomplete or inconsistent sparse replay");
    }
    Ok(())
}

/// The dense materialization and the sparse source must both accept
/// the same candidate. Compare the planted rational coordinates directly.
pub(super) fn general(
    report: &SparseBareissSolveReport,
    expected: &[Real],
) -> Result<(), &'static str> {
    dense(&report.dense_solve, expected.len())?;
    sparse_replay(&report.sparse_residual_replay, expected.len())?;
    if report.dense_solve.solution != expected {
        return Err("unexpected source solution");
    }
    Ok(())
}

/// Require a complete structural schedule, a pivot and upper row per
/// column and a certified replay in the order used for elimination.
pub(super) fn factor(
    report: &SparsePatternPreservingBareissSolveReport,
    n: usize,
) -> Result<(), &'static str> {
    sparse_replay(&report.sparse_residual_replay, n)?;
    if !report.symbolic_pattern.fully_certified_pattern()
        || report.symbolic_pattern.steps.len() != n
        || report.pivots.len() != n
        || report.upper_rows.len() != n
        || report.solution.len() != n
    {
        return Err("incomplete sparse factorization");
    }
    Ok(())
}

/// Compare a rational fixture in authored column order after checking its factorization.
pub(super) fn authored(
    report: &SparsePatternPreservingBareissSolveReport,
    expected: &[Real],
) -> Result<(), &'static str> {
    factor(report, expected.len())?;
    if report.solution != expected {
        return Err("unexpected source solution");
    }
    Ok(())
}

/// Check replay in both orders and compare the restored rational solution
/// with the planted one. Permuted coordinates need not equal source coordinates.
pub(super) fn reordered(
    report: &SparseMinimumDegreeBareissSolveReport,
    expected: &[Real],
) -> Result<(), &'static str> {
    factor(&report.permuted_solve, expected.len())?;
    sparse_replay(&report.source_residual_replay, expected.len())?;
    if report.solution != expected {
        return Err("unexpected source solution");
    }
    Ok(())
}
