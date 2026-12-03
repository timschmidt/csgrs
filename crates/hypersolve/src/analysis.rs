//! Structural facts and exact coefficient forms retained for repeated residual and Jacobian queries.
//!
//! Each source row keeps its index and dependency columns. Work over active rows also
//! contributes to the aggregate counts. Building the dense Boolean sparsity map uses one
//! entry per constraint and variable pair.

use crate::affine::AffineResidual;
use crate::eval::{EvalError, EvaluationContext, ResidualEvaluation, positive_part};
use crate::model::{ConstraintKind, Problem};
use crate::polynomial::{QuadraticResidual, UnivariateQuadraticResidual};
use crate::symbolic::{Expr, ExprDegree, ExprEvalError, ExprFacts, SymbolId};
use hyperreal::RealSign;

/// Cached structural facts for one active or inactive constraint.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ConstraintFacts {
    /// Constraint name copied from the source problem for diagnostics.
    pub name: String,
    /// Constraint kind.
    pub kind: ConstraintKind,
    /// Whether the source constraint is enabled.
    pub active: bool,
    /// Conservative expression facts for the residual.
    pub residual: ExprFacts,
    /// Sign available from Hyperreal’s structural facts for a literal scalar leaf.
    /// Other expression shapes, including computed constants, have no sign here.
    pub residual_constant_sign: Option<RealSign>,
    /// Variable columns whose symbolic IDs occur in the residual expression.
    pub dependent_columns: Vec<usize>,
}

impl ConstraintFacts {
    /// Returns whether the residual is structurally affine in solve variables.
    pub fn is_affine_row(&self) -> bool {
        self.residual.degree == ExprDegree::Polynomial(1)
    }

    /// Returns whether the residual is structurally constant.
    pub fn is_constant_row(&self) -> bool {
        self.residual.degree == ExprDegree::Constant
    }

    /// Returns whether this row is a structurally constant residual known to be zero.
    pub fn is_known_zero_constant_row(&self) -> bool {
        self.is_constant_row() && self.residual_constant_sign == Some(RealSign::Zero)
    }

    /// Returns whether this row is a structurally constant residual known to be nonzero.
    pub fn is_known_nonzero_constant_row(&self) -> bool {
        self.is_constant_row()
            && matches!(
                self.residual_constant_sign,
                Some(RealSign::Positive | RealSign::Negative)
            )
    }

    /// Return the structural polynomial classification. Coefficient extraction has its own admission checks.
    pub fn is_polynomial_row(&self) -> bool {
        self.residual.degree.is_polynomial()
    }

    /// Returns whether a variable column is structurally present in this row.
    pub fn depends_on_column(&self, column: usize) -> bool {
        self.dependent_columns.binary_search(&column).is_ok()
    }
}

/// Problem-wide facts for solver strategy selection.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ProblemFacts {
    /// Number of variables in the source problem.
    pub variable_count: usize,
    /// Number of constraints in the source problem.
    pub constraint_count: usize,
    /// Number of active constraints.
    pub active_constraint_count: usize,
    /// Number of active residual rows that are structurally affine.
    pub affine_active_rows: usize,
    /// Number of active residual rows with affine coefficient forms.
    pub affine_form_active_rows: usize,
    /// Number of active residual rows that are structurally polynomial.
    pub polynomial_active_rows: usize,
    /// Number of active polynomial rows with univariate quadratic forms.
    pub univariate_quadratic_form_active_rows: usize,
    /// Number of active polynomial rows with degree-at-most-two forms.
    pub quadratic_form_active_rows: usize,
    /// Number of active residual rows that are structurally non-polynomial.
    pub non_polynomial_active_rows: usize,
    /// Number of active constant residual rows whose exact value is known zero.
    pub known_zero_constant_active_rows: usize,
    /// Number of active constant residual rows whose exact value is known nonzero.
    pub known_nonzero_constant_active_rows: usize,
    /// Number of active constant residual rows whose exact sign is not known
    /// structurally.
    pub unknown_sign_constant_active_rows: usize,
    /// Number of structurally nonzero Jacobian entries implied by dependency
    /// sets, before runtime inequality activation.
    pub structural_jacobian_nonzeros: usize,
}

impl ProblemFacts {
    /// Return true when there is at least one active row and every active row has structural degree one.
    pub fn all_active_rows_affine(&self) -> bool {
        self.active_constraint_count > 0 && self.affine_active_rows == self.active_constraint_count
    }

    /// Return true when there is at least one active row and every active row has an extracted affine form.
    pub fn all_active_rows_have_affine_forms(&self) -> bool {
        self.active_constraint_count > 0
            && self.affine_form_active_rows == self.active_constraint_count
    }

    /// Return true when there is at least one active row and each is constant or structurally polynomial.
    pub fn all_active_rows_polynomial(&self) -> bool {
        self.active_constraint_count > 0
            && self.polynomial_active_rows == self.active_constraint_count
    }

    /// Returns whether any active row is a constant row known to be nonzero.
    ///
    /// Such a row is an exact structural contradiction for equality constraints
    /// and a useful early diagnostic for future exact solvers. Inequality
    /// activation policy still belongs to evaluation and solver layers.
    pub fn has_known_nonzero_constant_residual(&self) -> bool {
        self.known_nonzero_constant_active_rows > 0
    }
}

/// Borrowed analysis view of a [`Problem`].
#[derive(Clone, Debug)]
pub struct ProblemAnalysis<'a> {
    /// Borrowed model that fixes the source expressions and variable-column order.
    problem: &'a Problem,
    /// Structural facts for every row in source order.
    constraints: Vec<ConstraintFacts>,
    /// A dense coefficient form for each successfully extracted constant or degree-one row.
    affine_residuals: Vec<Option<AffineResidual>>,
    /// Single-symbol coefficient forms obtained from structural degree-two rows.
    univariate_quadratic_residuals: Vec<Option<UnivariateQuadraticResidual>>,
    /// Collected constant, linear and quadratic terms obtained from structural degree-two rows.
    quadratic_residuals: Vec<Option<QuadraticResidual>>,
    /// Model dimensions and counts for the active constraints.
    facts: ProblemFacts,
    /// One Boolean per source row and variable column, including inactive rows.
    jacobian_sparsity: Vec<Vec<bool>>,
}

impl<'a> ProblemAnalysis<'a> {
    /// Visit each source row, collect syntactic dependencies and try the coefficient extractors selected by its degree.
    pub(crate) fn new(problem: &'a Problem) -> Self {
        let mut constraints = Vec::with_capacity(problem.constraints.len());
        let mut active_constraint_count = 0_usize;
        let mut affine_active_rows = 0_usize;
        let mut affine_form_active_rows = 0_usize;
        let mut polynomial_active_rows = 0_usize;
        let mut univariate_quadratic_form_active_rows = 0_usize;
        let mut quadratic_form_active_rows = 0_usize;
        let mut non_polynomial_active_rows = 0_usize;
        let mut known_zero_constant_active_rows = 0_usize;
        let mut known_nonzero_constant_active_rows = 0_usize;
        let mut unknown_sign_constant_active_rows = 0_usize;
        let mut structural_jacobian_nonzeros = 0_usize;
        let mut jacobian_sparsity = Vec::with_capacity(problem.constraints.len());
        let mut affine_residuals = Vec::with_capacity(problem.constraints.len());
        let mut univariate_quadratic_residuals = Vec::with_capacity(problem.constraints.len());
        let mut quadratic_residuals = Vec::with_capacity(problem.constraints.len());

        for constraint in &problem.constraints {
            let residual = constraint.residual.structural_facts();
            let residual_constant_sign = residual_constant_sign(&constraint.residual, &residual);
            let dependent_columns = dependent_columns(problem, &residual);
            let row_sparsity = row_sparsity(problem.variables.len(), &dependent_columns);
            let affine_residual = (residual.degree == ExprDegree::Polynomial(1)
                || residual.degree == ExprDegree::Constant)
                .then(|| AffineResidual::from_expr(&constraint.residual, problem))
                .flatten();
            let univariate_quadratic_residual = (residual.degree == ExprDegree::Polynomial(2))
                .then(|| UnivariateQuadraticResidual::from_expr(&constraint.residual, problem))
                .flatten();
            let quadratic_residual = (residual.degree == ExprDegree::Polynomial(2))
                .then(|| QuadraticResidual::from_expr(&constraint.residual, problem))
                .flatten();

            if constraint.active {
                active_constraint_count += 1;
                structural_jacobian_nonzeros += dependent_columns.len();
                match residual.degree {
                    ExprDegree::Constant => {
                        polynomial_active_rows += 1;
                        if affine_residual.is_some() {
                            affine_form_active_rows += 1;
                        }
                        match residual_constant_sign {
                            Some(RealSign::Zero) => known_zero_constant_active_rows += 1,
                            Some(RealSign::Positive | RealSign::Negative) => {
                                known_nonzero_constant_active_rows += 1;
                            }
                            None => unknown_sign_constant_active_rows += 1,
                        }
                    }
                    ExprDegree::Polynomial(1) => {
                        affine_active_rows += 1;
                        polynomial_active_rows += 1;
                        if affine_residual.is_some() {
                            affine_form_active_rows += 1;
                        }
                    }
                    ExprDegree::Polynomial(_) => {
                        polynomial_active_rows += 1;
                        if univariate_quadratic_residual.is_some() {
                            univariate_quadratic_form_active_rows += 1;
                        }
                        if quadratic_residual.is_some() {
                            quadratic_form_active_rows += 1;
                        }
                    }
                    ExprDegree::NonPolynomial => {
                        non_polynomial_active_rows += 1;
                    }
                }
            }

            constraints.push(ConstraintFacts {
                name: constraint.name.clone(),
                kind: constraint.kind,
                active: constraint.active,
                residual,
                residual_constant_sign,
                dependent_columns,
            });
            jacobian_sparsity.push(row_sparsity);
            affine_residuals.push(affine_residual);
            univariate_quadratic_residuals.push(univariate_quadratic_residual);
            quadratic_residuals.push(quadratic_residual);
        }

        let facts = ProblemFacts {
            variable_count: problem.variables.len(),
            constraint_count: problem.constraints.len(),
            active_constraint_count,
            affine_active_rows,
            affine_form_active_rows,
            polynomial_active_rows,
            univariate_quadratic_form_active_rows,
            quadratic_form_active_rows,
            non_polynomial_active_rows,
            known_zero_constant_active_rows,
            known_nonzero_constant_active_rows,
            unknown_sign_constant_active_rows,
            structural_jacobian_nonzeros,
        };

        Self {
            problem,
            constraints,
            affine_residuals,
            univariate_quadratic_residuals,
            quadratic_residuals,
            facts,
            jacobian_sparsity,
        }
    }

    /// Returns the borrowed source problem.
    pub const fn problem(&self) -> &'a Problem {
        self.problem
    }

    /// Returns cached problem-wide facts.
    pub const fn facts(&self) -> &ProblemFacts {
        &self.facts
    }

    /// Returns cached per-constraint facts.
    pub fn constraints(&self) -> &[ConstraintFacts] {
        &self.constraints
    }

    /// Returns the structural Jacobian sparsity matrix.
    ///
    /// Rows correspond to source constraints, including inactive constraints,
    /// so diagnostics can preserve source indexing. Inactive rows remain useful
    /// for UI/reporting but should be ignored by numerical adapters.
    pub fn jacobian_sparsity(&self) -> &[Vec<bool>] {
        &self.jacobian_sparsity
    }

    /// Returns affine residual forms in source-constraint order.
    ///
    /// `None` marks non-affine rows or affine shapes that could not be safely
    /// extracted. A missing affine form is only a performance miss: the
    /// original expression tree remains authoritative for evaluation.
    pub fn affine_residuals(&self) -> &[Option<AffineResidual>] {
        &self.affine_residuals
    }

    /// Returns univariate quadratic residual forms by source row.
    pub fn univariate_quadratic_residuals(&self) -> &[Option<UnivariateQuadraticResidual>] {
        &self.univariate_quadratic_residuals
    }

    /// Returns degree-at-most-two residual forms by source row.
    pub fn quadratic_residuals(&self) -> &[Option<QuadraticResidual>] {
        &self.quadratic_residuals
    }

    /// Evaluate the raw residual at a valid source row index. This also accepts inactive rows.
    ///
    /// Use an extracted coefficient form when it can replay the supplied bindings.
    /// A partial context must bind every symbol used by the source, including canceled
    /// terms. Replay the original tree if a missing binding affects coefficient evaluation
    /// so that the source operand supplies the diagnostic.
    ///
    /// # Errors
    ///
    /// Returns [`EvalError::MissingConstraint`] for an index outside the source table.
    /// Expression replay errors retain the source operand diagnostic.
    pub fn evaluate_constraint_residual(
        &self,
        constraint_index: usize,
        context: &EvaluationContext,
    ) -> Result<hyperreal::Real, EvalError> {
        let constraint =
            self.problem
                .constraints
                .get(constraint_index)
                .ok_or(EvalError::MissingConstraint {
                    constraint_index,
                    constraint_count: self.problem.constraints.len(),
                })?;
        let bindings = context.bindings();
        if let Some(affine) = &self.affine_residuals[constraint_index] {
            match affine.eval_real(&self.problem.variables, bindings) {
                // Dense affine evaluation reads even the unused model columns.
                Err(ExprEvalError::UnboundSymbol(_)) => {}
                result => return Ok(result?),
            }
        } else if let Some(quadratic) = &self.quadratic_residuals[constraint_index]
            && self.constraints[constraint_index]
                .residual
                .dependencies
                .iter()
                .all(|symbol| bindings.contains_key(symbol))
        {
            return Ok(quadratic.eval_real(&self.problem.variables, bindings)?);
        }
        Ok(constraint.residual.eval_real(bindings)?)
    }

    /// Replay the active source rows in order, aborting on the first evaluation error.
    /// Apply each row’s one-sided or equality convention before computing its weighted
    /// proposal estimate. A failed binary64 projection leaves the exact value available.
    pub fn evaluate_residuals(
        &self,
        context: &EvaluationContext,
    ) -> Result<Vec<ResidualEvaluation>, EvalError> {
        let mut residuals = Vec::new();
        for (constraint_index, constraint) in self.problem.constraints.iter().enumerate() {
            if !constraint.active {
                continue;
            }
            let value = self.evaluate_constraint_residual(constraint_index, context)?;
            let signed = match constraint.kind {
                ConstraintKind::Equality | ConstraintKind::Soft => value,
                ConstraintKind::LessOrEqual => positive_part(value),
                ConstraintKind::GreaterOrEqual | ConstraintKind::GreaterThan => {
                    positive_part(-value)
                }
            };
            let facts = signed.structural_facts();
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
}

/// Read a scalar leaf’s structural sign when degree and dependency checks admit a constant.
fn residual_constant_sign(expression: &Expr, facts: &ExprFacts) -> Option<RealSign> {
    if facts.degree != ExprDegree::Constant || !facts.dependencies.is_empty() {
        return None;
    }
    match expression {
        Expr::Constant(value) => value.structural_facts().sign,
        _ => None,
    }
}

/// Collect matching model columns in increasing index order, including distinct columns with the same symbol ID.
fn dependent_columns(problem: &Problem, facts: &ExprFacts) -> Vec<usize> {
    let mut columns = Vec::new();
    for (column, variable) in problem.variables.iter().enumerate() {
        if facts.dependencies.contains(&variable.symbol) {
            columns.push(column);
        }
    }
    columns
}

/// Mark the supplied valid column indices in a dense Boolean row of the model width.
fn row_sparsity(variable_count: usize, dependent_columns: &[usize]) -> Vec<bool> {
    let mut row = vec![false; variable_count];
    for &column in dependent_columns {
        row[column] = true;
    }
    row
}

/// Returns whether an expression dependency set contains a symbol.
///
/// This small helper keeps future sparse backends from depending directly on
/// the concrete set implementation used by [`ExprFacts`].
pub fn facts_depend_on_symbol(facts: &ExprFacts, symbol: SymbolId) -> bool {
    facts.dependencies.contains(&symbol)
}
