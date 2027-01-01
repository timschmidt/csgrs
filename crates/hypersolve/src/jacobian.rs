//! Dense Jacobian proposals for the active weighted residuals of a problem.

use hyperreal::{Real, RealSign};

use crate::analysis::ProblemAnalysis;
use crate::eval::{
    EvalError, EvaluationContext, check_projection, dense_estimate, evaluate_residuals,
    weighted_dense_residuals,
};
use crate::model::{ConstraintKind, Problem};

/// Exact displacement applied to each free coordinate for a forward difference.
#[derive(Clone, Debug)]
pub struct FiniteDifferenceConfig {
    /// Signed displacement with a finite nonzero binary64 projection.
    pub step: Real,
}

impl Default for FiniteDifferenceConfig {
    /// Use the exact dyadic value represented by the binary64 literal `1.0e-6`.
    fn default() -> Self {
        Self {
            step: Real::try_from(1.0e-6).expect("finite dyadic finite-difference step"),
        }
    }
}

/// Propose a forward-difference Jacobian at the supplied context bindings.
///
/// Fixed columns remain zero. An unused, unbound variable retains its model
/// value for perturbation; a used unbound symbol fails during baseline replay.
/// Each active constraint contributes one weighted row in declaration order.
/// An unusable step, missing row estimate or nonfinite quotient fails the proposal.
/// A stopped step or required residual projection returns [`EvalError::Cancelled`].
/// Entries are binary64 estimates.
pub fn finite_difference_jacobian(
    problem: &Problem,
    context: &EvaluationContext,
    config: FiniteDifferenceConfig,
) -> Result<Vec<Vec<f64>>, EvalError> {
    let message = "finite-difference step needs a finite nonzero f64 estimate";
    let step_estimate = dense_estimate(&config.step, &[]).map_err(|error| error.at(message))?;
    if step_estimate == 0.0 {
        return Err(EvalError::DenseSolverEstimateUnavailable(message));
    }
    let baseline = weighted_dense_residuals(&evaluate_residuals(problem, context)?)?;
    let mut jacobian = vec![vec![0.0; problem.variables.len()]; baseline.len()];

    for (column, variable) in problem.variables.iter().enumerate() {
        if variable.fixed {
            continue;
        }
        let mut perturbed = context.clone();
        let center = context
            .bindings()
            .get(&variable.symbol)
            .unwrap_or(&variable.value);
        let shifted = center + &config.step;
        perturbed.bind(variable.symbol, shifted);
        let next = weighted_dense_residuals(&evaluate_residuals(problem, &perturbed)?)?;
        for (row, (next, base)) in next.iter().zip(&baseline).enumerate() {
            let delta = next - base;
            let slope = if delta.is_finite() {
                delta / step_estimate
            } else {
                // Opposite-sign endpoints can overflow before division by a large step.
                next / step_estimate - base / step_estimate
            };
            if !slope.is_finite() {
                return Err(EvalError::DenseSolverEstimateUnavailable(
                    "finite-difference quotient exceeds the finite f64 range",
                ));
            }
            jacobian[row][column] = slope;
        }
    }

    Ok(jacobian)
}

/// Differentiate active weighted residuals in declaration order at the supplied bindings.
///
/// For a residual `g`, the lower-bound inequality proposal uses `max(-g, 0)`
/// and the upper-bound proposal uses `max(g, 0)`, each multiplied by the
/// constraint weight. A structurally satisfied hinge, including zero at a strict
/// boundary, contributes a zero row. If the sign is unknown, the proposal uses
/// the violated branch. Exact candidate replay checks the original constraint.
///
/// The matrix includes derivatives with respect to fixed variables. Solvers
/// exclude those directions when proposing a step. Weight derivatives
/// before projecting to binary64. Entries can underflow to signed zero.
/// Expression and projection failures propagate.
///
/// Check source constants and bindings after replaying each active
/// residual. A stop on either, or on the weight before the row is
/// accepted, gives [`EvalError::Cancelled`].
/// This includes a satisfied inequality and a structurally zero row.
/// Keep stop flags set until return. Disabled constraints are skipped.
pub fn symbolic_jacobian(
    problem: &Problem,
    context: &EvaluationContext,
) -> Result<Vec<Vec<f64>>, EvalError> {
    symbolic_jacobian_with_sparsity(problem, context, None, false)
}

/// Evaluate the weighted proposal from [`symbolic_jacobian`] using the prepared
/// problem’s dependency rows. A structurally independent variable contributes a
/// zero entry without differentiating or evaluating that column. The result has
/// one dense binary64 row per active constraint in the original order.
pub fn symbolic_jacobian_with_analysis(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
) -> Result<Vec<Vec<f64>>, EvalError> {
    symbolic_jacobian_with_sparsity(
        analysis.problem(),
        context,
        Some(analysis.jacobian_sparsity()),
        false,
    )
}

/// Build the solver's weighted rows in model order. Fixed coordinates still
/// enter residuals, but their derivatives need no binary64 estimate. Leave
/// their slots zero until the solver can remove them from drag rows too.
/// Cancellation stops the attempt. Other derivative failures retry the
/// entire matrix by forward differences.
pub(crate) fn proposal_jacobian(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
) -> Result<Vec<Vec<f64>>, EvalError> {
    symbolic_jacobian_with_sparsity(
        analysis.problem(),
        context,
        Some(analysis.jacobian_sparsity()),
        true,
    )
    .or_else(|error| {
        if error.is_cancelled() {
            return Err(error);
        }
        finite_difference_jacobian(
            analysis.problem(),
            context,
            FiniteDifferenceConfig::default(),
        )
    })
}

/// Skip independent columns, inactive hinge branches and, for solver steps,
/// fixed directions. Model-inactive constraints occupy no rows.
fn symbolic_jacobian_with_sparsity(
    problem: &Problem,
    context: &EvaluationContext,
    structural_sparsity: Option<&[Vec<bool>]>,
    skip_fixed: bool,
) -> Result<Vec<Vec<f64>>, EvalError> {
    let mut rows = Vec::new();
    for (constraint_index, constraint) in problem.constraints.iter().enumerate() {
        if !constraint.active {
            continue;
        }
        let residual = constraint.residual.eval_real(context.bindings())?;
        let cancelled = context.projection_check(&constraint.residual);
        if cancelled() {
            return Err(EvalError::Cancelled);
        }
        let active = match constraint.kind {
            ConstraintKind::Equality | ConstraintKind::Soft => true,
            ConstraintKind::LessOrEqual => !matches!(
                residual.structural_facts().sign,
                Some(RealSign::Negative | RealSign::Zero)
            ),
            ConstraintKind::GreaterOrEqual | ConstraintKind::GreaterThan => !matches!(
                residual.structural_facts().sign,
                Some(RealSign::Positive | RealSign::Zero)
            ),
        };
        let mut row = Vec::with_capacity(problem.variables.len());
        if !active {
            row.resize(problem.variables.len(), 0.0);
        } else {
            let sparsity_row = structural_sparsity.and_then(|rows| rows.get(constraint_index));
            for (column, variable) in problem.variables.iter().enumerate() {
                if (skip_fixed && variable.fixed)
                    || sparsity_row
                        .and_then(|row| row.get(column))
                        .is_some_and(|depends| !depends)
                {
                    row.push(0.0);
                    continue;
                }
                let derivative = constraint.residual.derivative(variable.symbol);
                let value = derivative.eval_real(context.bindings())?;
                // Project the product once. Either factor alone can lie
                // outside binary64 even when the product fits.
                let weighted = &value * &constraint.weight;
                let estimate = dense_estimate(&weighted, &[&value, &constraint.weight])
                    .map_err(|error| error.at("symbolic Jacobian entry is not f64-estimable"))?;
                // Negation at the proposal boundary is exact. Preserve the canonical
                // zero of a zero derivative, and reverse signed underflow otherwise.
                let reverse = matches!(
                    constraint.kind,
                    ConstraintKind::GreaterOrEqual | ConstraintKind::GreaterThan
                ) && (estimate != 0.0 || !weighted.definitely_zero());
                row.push(if reverse { -estimate } else { estimate });
            }
        }
        // A whole row can bypass dense_estimate when every column is zero.
        if cancelled() || check_projection(&constraint.weight).is_err() {
            return Err(EvalError::Cancelled);
        }
        rows.push(row);
    }
    Ok(rows)
}

#[cfg(test)]
#[path = "jacobian_tests.rs"]
mod tests;
