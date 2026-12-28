//! Replay active constraints at the problem's current variable values.
//!
//! Equality and soft rows retain their raw residual. Inequalities retain the
//! nonnegative distance to the admitted half-line in residual units. Both
//! greater-than relations have zero distance at equality. To check a strict
//! inequality at that boundary, use [`hypersolve::certify_candidate`] with
//! the original problem and bindings.
//!
//! A row's sign is a structural observation at replay time. The
//! binary64 estimates are projections for a numerical solver. The weighted
//! estimate includes the constraint weight; the exact row remains unweighted.

use hyperreal::RealSign;
use hypersolve::{Problem, ResidualEvaluation, context_from_problem, evaluate_residuals};

use crate::{DiagnosticStatus, PhysicsError, PhysicsResult};

/// Exact residual replay report for a `hypersolve` problem.
#[derive(Clone, Debug, PartialEq)]
pub struct HypersolveResidualReplayReport {
    /// Number of variables in the replayed problem.
    pub variable_count: usize,
    /// Active Hypersolve rows in source order. Each preserves its exact
    /// value and separate unweighted and weighted projection results.
    pub residuals: Vec<ResidualEvaluation>,
    /// At replay time, `Exact` when every active row has a structural sign
    /// (including an empty row set), or `BoundedUnknown` otherwise.
    pub status: DiagnosticStatus,
}

impl HypersolveResidualReplayReport {
    /// Bind variables to their current values and evaluate active rows in source order.
    /// The first expression failure returns [`PhysicsError::ResidualEvaluation`].
    /// A cancelled or unavailable estimate stays in the row alongside its exact
    /// value. Neither projection determines the structural sign status.
    pub fn replay(problem: &Problem) -> PhysicsResult<Self> {
        let context = context_from_problem(problem);
        let residuals =
            evaluate_residuals(problem, &context).map_err(PhysicsError::ResidualEvaluation)?;
        let status = if residuals.iter().all(|row| row.sign.is_some()) {
            DiagnosticStatus::Exact
        } else {
            DiagnosticStatus::BoundedUnknown
        };
        Ok(Self {
            variable_count: problem.variables.len(),
            residuals,
            status,
        })
    }

    /// Check whether every current normalized row value has a structural zero
    /// proof. Empty reports pass. A nonzero or unresolved value returns false.
    /// For strict inequalities, equality at the boundary also has zero residual.
    pub fn all_residuals_zero(&self) -> bool {
        self.residuals
            .iter()
            .all(|row| row.value.structural_facts().sign == Some(RealSign::Zero))
    }
}
