//! Replay active constraints at exact symbol bindings and report each dense projection separately.

use std::collections::HashMap;

use hyperreal::{Real, RealSign};

use crate::model::{Constraint, ConstraintKind, Problem};
use crate::symbolic::{Expr, ExprEvalError, SymbolId};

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

    /// Check the original leaves after successful exact replay. Coefficient
    /// extraction, evaluation, hinge selection and differentiation can each
    /// remove a signal from the scalar about to be projected. Look up only
    /// referenced symbols, using the current context even on analyzed paths.
    /// For a single leaf, borrow it once across both checks. Neither the
    /// context nor the expression can change during this borrow.
    pub(crate) fn projection_check<'a>(&'a self, source: &'a Expr) -> impl Fn() -> bool + 'a {
        let leaf = match source {
            Expr::Symbol(reference) => self.bindings.get(&reference.id),
            Expr::Constant(value) => Some(value),
            _ => None,
        };
        move || {
            if let Some(value) = leaf {
                return check_projection(value).is_err();
            }
            let mut binding_stopped = false;
            let mut constant_stopped = false;
            source.visit_leaves(
                &mut |id| {
                    binding_stopped |= self
                        .bindings
                        .get(&id)
                        .is_some_and(|value| check_projection(value).is_err());
                },
                &mut |value| constant_stopped |= check_projection(value).is_err(),
            );
            binding_stopped || constant_stopped
        }
    }
}

/// Why a lossy binary64 projection cannot be used in a proposal.
/// The exact scalar remains available for replay.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DenseEstimateError {
    /// No finite projection was available, for example on overflow.
    Unavailable,
    /// An attached scalar stop flag was observed before or after conversion.
    Cancelled,
}

impl std::fmt::Display for DenseEstimateError {
    /// Describe the failed numerical projection without making an exact domain claim.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Unavailable => "no finite binary64 estimate",
            Self::Cancelled => "scalar projection cancelled",
        })
    }
}

impl std::error::Error for DenseEstimateError {}

impl DenseEstimateError {
    /// Preserve cancellation when adding the operation's projection diagnostic.
    pub(crate) fn at(self, operation: &'static str) -> EvalError {
        match self {
            Self::Cancelled => EvalError::Cancelled,
            Self::Unavailable => EvalError::DenseSolverEstimateUnavailable(operation),
        }
    }
}

/// Check the flag on the given scalar, including exact and cached operands.
pub(crate) fn check_projection(value: &Real) -> Result<(), DenseEstimateError> {
    if value
        .abort_signal()
        .is_some_and(|flag| flag.load(std::sync::atomic::Ordering::Relaxed))
    {
        Err(DenseEstimateError::Cancelled)
    } else {
        Ok(())
    }
}

/// Interrupted refinement can return a finite placeholder. Check both sides
/// of the conversion before accepting a number or reporting overflow.
/// Include the immediate operands of a weighted row or displacement because
/// exact arithmetic can simplify away their individual signals.
#[inline]
pub(crate) fn dense_estimate(value: &Real, operands: &[&Real]) -> Result<f64, DenseEstimateError> {
    let check = || {
        check_projection(value)?;
        for operand in operands {
            check_projection(operand)?;
        }
        Ok(())
    };
    check()?;
    let estimate = value.to_f64_lossy();
    check()?;
    estimate
        .filter(|x| x.is_finite())
        .ok_or(DenseEstimateError::Unavailable)
}

/// One active constraint after applying its one-sided residual convention.
#[derive(Clone, Debug, PartialEq)]
pub struct ResidualEvaluation {
    /// Name copied from the originating constraint.
    pub name: String,
    /// Unweighted exact residual, including the positive-part operation for inequalities.
    pub value: Real,
    /// Lossy binary64 projection of the unweighted residual.
    pub dense_solver_estimate: Result<f64, DenseEstimateError>,
    /// Lossy binary64 projection after multiplying the exact residual by its weight.
    pub weighted_dense_solver_estimate: Result<f64, DenseEstimateError>,
    /// Sign available from structural facts about the unweighted residual.
    pub sign: Option<RealSign>,
}

impl ResidualEvaluation {
    /// Apply the hinge before the weight. Compute both projections independently
    /// so an unweighted overflow can still have a usable scaled estimate.
    pub(crate) fn from_value(
        constraint: &Constraint,
        value: Real,
        context: &EvaluationContext,
    ) -> Self {
        let signed = match constraint.kind {
            ConstraintKind::Equality | ConstraintKind::Soft => value,
            ConstraintKind::LessOrEqual => positive_part(value),
            ConstraintKind::GreaterOrEqual | ConstraintKind::GreaterThan => positive_part(-value),
        };
        let facts = signed.structural_facts();
        let cancelled = context.projection_check(&constraint.residual);
        let stopped = Err(DenseEstimateError::Cancelled);
        let (unweighted, weighted) = if cancelled() {
            (stopped, stopped)
        } else {
            let product = signed.clone() * constraint.weight.clone();
            let unweighted = dense_estimate(&signed, &[]);
            let weighted = dense_estimate(&product, &[&signed, &constraint.weight]);
            if cancelled() {
                (stopped, stopped)
            } else {
                (unweighted, weighted)
            }
        };
        Self {
            name: constraint.name.clone(),
            dense_solver_estimate: unweighted,
            weighted_dense_solver_estimate: weighted,
            sign: facts.sign,
            value: signed,
        }
    }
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
    /// A required dense projection observed a scalar stop request.
    Cancelled,
    /// The named numerical operation could not produce a usable binary64 estimate.
    DenseSolverEstimateUnavailable(
        /// Diagnostic identifying the missing projection or failed arithmetic.
        &'static str,
    ),
}

impl EvalError {
    /// An interrupted expression or projection must stop the proposal, including
    /// when a numerical fallback could otherwise supply a different estimate.
    pub(crate) fn is_cancelled(&self) -> bool {
        matches!(
            self,
            Self::Cancelled | Self::Expr(ExprEvalError::Hyperreal(hyperreal::Problem::Cancelled))
        )
    }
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
            Self::Cancelled
            | Self::MissingConstraint { .. }
            | Self::DenseSolverEstimateUnavailable(_) => None,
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
/// Keep an attached scalar stop flag set until replay returns. A stopped
/// projection records [`DenseEstimateError::Cancelled`] in its row. Clear
/// the flag and replay for fresh estimates. A later request does not change
/// a completed row. After exact replay, each row checks its source constants
/// and bound symbols before and after the pair of projections. A stop on
/// either kind of leaf cancels both estimates even if the term cancels
/// algebraically. A stopped weight alone affects only the weighted result.
/// Unused bindings and inactive rows do not participate. This does not
/// interrupt every arithmetic step or inspect opaque scalar internals.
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
        residuals.push(ResidualEvaluation::from_value(constraint, value, context));
    }
    Ok(residuals)
}

/// Collect one weighted estimate per active row, preserving residual order.
/// A missing projection prevents use of the entire dense vector.
pub(crate) fn weighted_dense_residuals(rows: &[ResidualEvaluation]) -> Result<Vec<f64>, EvalError> {
    rows.iter()
        .map(|row| {
            row.weighted_dense_solver_estimate
                .map_err(|error| error.at("weighted residual is not f64-estimable"))
        })
        .collect()
}

/// Return the exact maximum of the input and zero, retaining an absolute-value
/// expression when structural sign information cannot select a branch.
fn positive_part(value: Real) -> Real {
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
