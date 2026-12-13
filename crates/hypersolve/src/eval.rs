//! Replay active constraints at exact symbol bindings and expose optional dense estimates.

use std::collections::HashMap;

use hyperreal::{Real, RealSign};

use crate::model::{ConstraintKind, Problem};
use crate::symbolic::{ExprEvalError, SymbolId};

/// Exact symbol values for one evaluation point. Cloning copies its bindings and revision.
#[derive(Clone, Debug, Default)]
pub struct EvaluationContext {
    /// Current values keyed by expression symbol.
    bindings: HashMap<SymbolId, Real>,
    /// Number of bindings written to this context, including replacements.
    generation: u64,
}

impl EvaluationContext {
    /// Set a symbol and advance the context revision even when replacing an equal value.
    pub fn bind(&mut self, symbol: SymbolId, value: Real) {
        self.bindings.insert(symbol, value);
        self.generation += 1;
    }

    /// Return the local binding revision. Independently edited clones may share a revision.
    pub fn generation(&self) -> u64 {
        self.generation
    }

    /// Borrow the exact values used during expression replay.
    pub fn bindings(&self) -> &HashMap<SymbolId, Real> {
        &self.bindings
    }
}

/// One active constraint after applying its one-sided residual convention.
#[derive(Clone, Debug)]
pub struct ResidualEvaluation {
    /// Name copied from the originating constraint.
    pub name: String,
    /// Unweighted exact residual, including the positive-part operation for inequalities.
    pub value: Real,
    /// Optional binary64 projection of the unweighted residual.
    pub dense_solver_estimate: Option<f64>,
    /// Optional binary64 projection after multiplying the exact residual by its weight.
    pub weighted_dense_solver_estimate: Option<f64>,
    /// Sign available from structural facts about the unweighted residual.
    pub sign: Option<RealSign>,
}

/// Failure replaying a symbolic expression or building a dense proposal.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum EvalError {
    /// A requested source row lies outside the analyzed problem.
    MissingConstraint {
        /// Requested zero-based index, including inactive rows in the numbering.
        constraint_index: usize,
        /// Number of source rows available for replay.
        constraint_count: usize,
    },
    /// The expression could not be evaluated with the supplied bindings.
    Expr(
        /// Original failure reported by expression replay.
        ExprEvalError,
    ),
    /// The named numerical operation could not produce a usable binary64 estimate.
    DenseSolverEstimateUnavailable(
        /// Diagnostic identifying the missing projection or failed arithmetic.
        &'static str,
    ),
}

impl std::fmt::Display for EvalError {
    /// Display the failed operation and its diagnostic payload.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        std::fmt::Debug::fmt(self, f)
    }
}

impl std::error::Error for EvalError {
    /// Expose the underlying expression failure when present.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Expr(source) => Some(source),
            Self::MissingConstraint { .. } | Self::DenseSolverEstimateUnavailable(_) => None,
        }
    }
}

impl From<ExprEvalError> for EvalError {
    /// Preserve the expression error when propagating it through residual evaluation.
    fn from(value: ExprEvalError) -> Self {
        Self::Expr(value)
    }
}

/// Bind each model variable to its current exact value in declaration order.
pub fn context_from_problem(problem: &Problem) -> EvaluationContext {
    let mut context = EvaluationContext::default();
    for variable in &problem.variables {
        context.bind(variable.symbol, variable.value.clone());
    }
    context
}

/// Replay active constraints in declaration order. Missing bindings and expression
/// errors abort evaluation. A failed numerical projection leaves the exact row available.
/// Both greater-than conventions use the same hinge, which vanishes at equality.
pub fn evaluate_residuals(
    problem: &Problem,
    context: &EvaluationContext,
) -> Result<Vec<ResidualEvaluation>, EvalError> {
    let mut residuals = Vec::new();
    for constraint in &problem.constraints {
        if !constraint.active {
            continue;
        }
        let value = constraint.residual.eval_real(context.bindings())?;
        let signed = match constraint.kind {
            ConstraintKind::Equality | ConstraintKind::Soft => value,
            ConstraintKind::LessOrEqual => positive_part(value),
            ConstraintKind::GreaterOrEqual | ConstraintKind::GreaterThan => positive_part(-value),
        };
        let facts = signed.structural_facts();
        // f64 values are dense-solver estimates for the external linear
        // backend only.
        // The residual value and active/inactive decision remain hyperreal.
        let weighted = signed.clone() * constraint.weight.clone();
        residuals.push(ResidualEvaluation {
            name: constraint.name.clone(),
            dense_solver_estimate: signed.to_f64_lossy(),
            weighted_dense_solver_estimate: weighted.to_f64_lossy(),
            sign: facts.sign,
            value: signed,
        });
    }
    Ok(residuals)
}

/// Collect one weighted estimate per active row, preserving residual order.
/// A missing projection prevents use of the entire dense vector.
pub(crate) fn weighted_dense_residuals(rows: &[ResidualEvaluation]) -> Result<Vec<f64>, EvalError> {
    rows.iter()
        .map(|row| {
            row.weighted_dense_solver_estimate
                .ok_or(EvalError::DenseSolverEstimateUnavailable(
                    "weighted residual is not f64-estimable",
                ))
        })
        .collect()
}

/// Return the exact maximum of the input and zero, retaining an absolute-value
/// expression when structural sign information cannot select a branch.
pub(crate) fn positive_part(value: Real) -> Real {
    match value.structural_facts().sign {
        Some(RealSign::Negative | RealSign::Zero) => Real::zero(),
        Some(RealSign::Positive) => value,
        None => {
            // Preserve the exact hinge without deciding an unresolved sign:
            // max(value, 0) = (value + |value|) / 2.
            let magnitude = value.abs();
            ((value + magnitude) / Real::from(2))
                .expect("the exact positive-part denominator is nonzero")
        }
    }
}
