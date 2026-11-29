//! Dense Jacobian proposals for the active weighted residuals of a problem.

use hyperreal::{Real, RealSign};

use crate::analysis::ProblemAnalysis;
use crate::eval::{EvalError, EvaluationContext, evaluate_residuals, weighted_dense_residuals};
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
/// Entries are binary64 estimates.
pub fn finite_difference_jacobian(
    problem: &Problem,
    context: &EvaluationContext,
    config: FiniteDifferenceConfig,
) -> Result<Vec<Vec<f64>>, EvalError> {
    let step_estimate = config
        .step
        .to_f64_lossy()
        .filter(|step| *step != 0.0)
        .ok_or(EvalError::DenseSolverEstimateUnavailable(
            "finite-difference step needs a finite nonzero f64 estimate",
        ))?;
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

/// Differentiate active weighted rows in declaration order at the supplied bindings.
/// Inequality hinges use a zero row on a structurally satisfied branch or at zero.
/// An unknown sign uses the violated-branch derivative as a proposal. Expression
/// replay and projection errors propagate to the caller.
pub fn symbolic_jacobian(
    problem: &Problem,
    context: &EvaluationContext,
) -> Result<Vec<Vec<f64>>, EvalError> {
    symbolic_jacobian_with_sparsity(problem, context, None)
}

/// Evaluate a symbolic Jacobian using cached dependency sparsity.
///
/// The returned matrix is still the dense `f64` adapter shape required by the
/// current normal-equation backend. The difference is semantic ownership:
/// structural zero columns are selected from [`ProblemAnalysis`] facts instead
/// of rediscovered by differentiating every variable in every row. That follows
/// the exact-geometric-computation split between preserved object structure
/// and approximate arithmetic adapters; see the exact-geometric-computation model.
pub fn symbolic_jacobian_with_analysis(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
) -> Result<Vec<Vec<f64>>, EvalError> {
    symbolic_jacobian_with_sparsity(
        analysis.problem(),
        context,
        Some(analysis.jacobian_sparsity()),
    )
}

/// Assemble dense rows, skipping differentiation only for proven independent columns
/// or inactive hinge branches. Model-inactive constraints occupy no rows.
fn symbolic_jacobian_with_sparsity(
    problem: &Problem,
    context: &EvaluationContext,
    structural_sparsity: Option<&[Vec<bool>]>,
) -> Result<Vec<Vec<f64>>, EvalError> {
    let mut rows = Vec::new();
    for (constraint_index, constraint) in problem.constraints.iter().enumerate() {
        if !constraint.active {
            continue;
        }
        let residual = constraint.residual.eval_real(context.bindings())?;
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
            rows.push(row);
            continue;
        }
        let sparsity_row = structural_sparsity.and_then(|rows| rows.get(constraint_index));
        for (column, variable) in problem.variables.iter().enumerate() {
            if sparsity_row
                .and_then(|row| row.get(column))
                .is_some_and(|depends| !depends)
            {
                row.push(0.0);
                continue;
            }
            let derivative = constraint.residual.derivative(variable.symbol);
            let value = derivative.eval_real(context.bindings())?;
            // Structural-dispatch note: derivative expressions can carry a
            // sparsity pattern and exact-rational denominator scale. Preserve
            // those facts in a future hyperreal/hyperlattice linear backend so
            // this dense-solver conversion is needed only for external f64
            // solvers.
            let weighted = value * constraint.weight.clone();
            let estimate =
                weighted
                    .to_f64_lossy()
                    .ok_or(EvalError::DenseSolverEstimateUnavailable(
                        "symbolic Jacobian entry is not f64-estimable",
                    ))?;
            // Negation at the proposal boundary is exact. Preserve the canonical
            // zero of a zero derivative, and reverse signed underflow otherwise.
            let reverse = matches!(
                constraint.kind,
                ConstraintKind::GreaterOrEqual | ConstraintKind::GreaterThan
            ) && (estimate != 0.0 || !weighted.definitely_zero());
            row.push(if reverse { -estimate } else { estimate });
        }
        rows.push(row);
    }
    Ok(rows)
}

#[cfg(test)]
#[path = "jacobian_tests.rs"]
mod tests;
