//! Nonlinear solver-block analysis.
//!
//! `ProblemAnalysis` records row facts close to the model. `SolverBlock`
//! is the next scheduling layer: it partitions active rows into the categories
//! a nonlinear backend needs before it decides whether to run substitution,
//! affine elimination, polynomial handling, or an external numeric proposal
//! engine. This follows the exact guidance that exact geometry needs packages above
//! BigNumber for expressions and geometric objects, and mirrors SolveSpace's
//! explicit substitution/soluble-equation/Jacobian passes while keeping
//! primitive numeric iteration outside the proof boundary.

use crate::analysis::{ConstraintFacts, ProblemAnalysis};
use crate::symbolic::ExprDegree;

/// Solver scheduling class for one source constraint row.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SolverBlockRowKind {
    /// Source row is disabled and not part of the active solve.
    Inactive,
    /// The constant is exactly zero and the source relation accepts zero.
    ConstantCertifiedZero,
    /// A nonzero constant lies on the admitted side of an inequality.
    ConstantSatisfiedInequality,
    /// The constant violates its source relation, including zero on a strict positive row.
    ConstantCertifiedContradiction,
    /// Active constant row whose sign cannot be certified structurally.
    ConstantUnknown,
    /// Active affine row with an extracted coefficient form.
    AffineForm,
    /// Active affine row that was recognized but not extracted.
    AffineWithoutForm,
    /// Active polynomial row of degree at least two.
    Polynomial,
    /// Active non-polynomial row.
    NonPolynomial,
}

impl SolverBlockRowKind {
    /// Returns whether this row can be handled without nonlinear iteration.
    pub const fn is_direct(self) -> bool {
        matches!(
            self,
            Self::Inactive
                | Self::ConstantSatisfiedInequality
                | Self::ConstantCertifiedZero
                | Self::ConstantCertifiedContradiction
                | Self::ConstantUnknown
                | Self::AffineForm
                | Self::AffineWithoutForm
        )
    }

    /// Returns whether this row needs a nonlinear proposal backend.
    pub const fn needs_nonlinear_proposal(self) -> bool {
        matches!(self, Self::Polynomial | Self::NonPolynomial)
    }
}

/// Scheduling metadata for one analyzed row.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SolverBlockRow {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Row name copied for diagnostics.
    pub name: String,
    /// Solver scheduling kind.
    pub kind: SolverBlockRowKind,
    /// Number of structurally dependent variable columns.
    pub dependent_column_count: usize,
}

/// Problem-wide solver-block summary.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SolverBlockFacts {
    /// Total source constraints.
    pub row_count: usize,
    /// Active source constraints.
    pub active_row_count: usize,
    /// Disabled source constraints.
    pub inactive_row_count: usize,
    /// Active constant rows, including those with unresolved signs.
    pub constant_row_count: usize,
    /// Active constant rows that are exact contradictions.
    pub constant_contradiction_count: usize,
    /// Active rows with affine coefficient forms.
    pub affine_form_row_count: usize,
    /// Active polynomial rows of degree at least two.
    pub polynomial_nonlinear_row_count: usize,
    /// Active polynomial rows with univariate quadratic coefficient forms.
    pub univariate_quadratic_form_row_count: usize,
    /// Active polynomial rows with degree-at-most-two coefficient forms.
    pub quadratic_form_row_count: usize,
    /// Active non-polynomial rows.
    pub non_polynomial_row_count: usize,
    /// Number of rows that require a nonlinear proposal engine.
    pub nonlinear_proposal_row_count: usize,
    /// Total structural Jacobian nonzeros across active rows.
    pub structural_jacobian_nonzeros: usize,
}

impl SolverBlockFacts {
    /// Returns whether the active problem is purely affine after analysis.
    pub fn all_active_rows_affine_or_constant(&self) -> bool {
        self.active_row_count > 0
            && self.nonlinear_proposal_row_count == 0
            && self.non_polynomial_row_count == 0
    }

    /// Returns whether exact structural facts already prove infeasibility.
    pub fn has_exact_constant_contradiction(&self) -> bool {
        self.constant_contradiction_count > 0
    }
}

/// Solver scheduling layer built from a problem analysis.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SolverBlock {
    /// Scheduling decisions in source order, including disabled rows.
    rows: Vec<SolverBlockRow>,
    /// Aggregate row classes and active Jacobian dependency count.
    facts: SolverBlockFacts,
}

impl SolverBlock {
    /// Build solver-block scheduling metadata from a problem analysis.
    pub fn new(analysis: &ProblemAnalysis<'_>) -> Self {
        let mut rows = Vec::with_capacity(analysis.constraints().len());
        let mut inactive_row_count = 0;
        let mut constant_row_count = 0;
        let mut constant_contradiction_count = 0;
        let mut affine_form_row_count = 0;
        let mut polynomial_nonlinear_row_count = 0;
        let mut univariate_quadratic_form_row_count = 0;
        let mut quadratic_form_row_count = 0;
        let mut non_polynomial_row_count = 0;
        let mut nonlinear_proposal_row_count = 0;
        let mut structural_jacobian_nonzeros = 0;

        for (constraint_index, facts) in analysis.constraints().iter().enumerate() {
            let kind = classify_row(
                facts,
                analysis.affine_residuals()[constraint_index].is_some(),
            );
            if !facts.active {
                inactive_row_count += 1;
            } else {
                structural_jacobian_nonzeros += facts.dependent_columns.len();
                match kind {
                    SolverBlockRowKind::ConstantCertifiedZero
                    | SolverBlockRowKind::ConstantSatisfiedInequality
                    | SolverBlockRowKind::ConstantCertifiedContradiction
                    | SolverBlockRowKind::ConstantUnknown => constant_row_count += 1,
                    SolverBlockRowKind::AffineForm => affine_form_row_count += 1,
                    SolverBlockRowKind::Polynomial => {
                        polynomial_nonlinear_row_count += 1;
                        if analysis.univariate_quadratic_residuals()[constraint_index].is_some() {
                            univariate_quadratic_form_row_count += 1;
                        }
                        if analysis.quadratic_residuals()[constraint_index].is_some() {
                            quadratic_form_row_count += 1;
                        }
                    }
                    SolverBlockRowKind::NonPolynomial => non_polynomial_row_count += 1,
                    SolverBlockRowKind::Inactive | SolverBlockRowKind::AffineWithoutForm => {}
                }
                if kind == SolverBlockRowKind::ConstantCertifiedContradiction {
                    constant_contradiction_count += 1;
                }
                if kind.needs_nonlinear_proposal() {
                    nonlinear_proposal_row_count += 1;
                }
            }
            rows.push(SolverBlockRow {
                constraint_index,
                name: facts.name.clone(),
                kind,
                dependent_column_count: facts.dependent_columns.len(),
            });
        }

        let facts = SolverBlockFacts {
            row_count: rows.len(),
            active_row_count: analysis.facts().active_constraint_count,
            inactive_row_count,
            constant_row_count,
            constant_contradiction_count,
            affine_form_row_count,
            polynomial_nonlinear_row_count,
            univariate_quadratic_form_row_count,
            quadratic_form_row_count,
            non_polynomial_row_count,
            nonlinear_proposal_row_count,
            structural_jacobian_nonzeros,
        };

        Self { rows, facts }
    }

    /// Return per-row scheduling metadata.
    pub fn rows(&self) -> &[SolverBlockRow] {
        &self.rows
    }

    /// Return problem-wide scheduling facts.
    pub const fn facts(&self) -> &SolverBlockFacts {
        &self.facts
    }
}

/// Classify the source relation before scheduling affine or nonlinear work. Unknown constant signs require later replay.
fn classify_row(facts: &ConstraintFacts, has_affine_form: bool) -> SolverBlockRowKind {
    if !facts.active {
        return SolverBlockRowKind::Inactive;
    }
    if facts.is_constant_row() {
        return match facts.residual_constant_sign {
            None => SolverBlockRowKind::ConstantUnknown,
            Some(sign) if !facts.kind.accepts_sign(sign) => {
                SolverBlockRowKind::ConstantCertifiedContradiction
            }
            Some(hyperreal::RealSign::Zero) => SolverBlockRowKind::ConstantCertifiedZero,
            Some(_) => SolverBlockRowKind::ConstantSatisfiedInequality,
        };
    }
    if facts.is_affine_row() {
        return if has_affine_form {
            SolverBlockRowKind::AffineForm
        } else {
            SolverBlockRowKind::AffineWithoutForm
        };
    }
    match facts.residual.degree {
        ExprDegree::Polynomial(_) => SolverBlockRowKind::Polynomial,
        ExprDegree::NonPolynomial => SolverBlockRowKind::NonPolynomial,
        ExprDegree::Constant => SolverBlockRowKind::ConstantUnknown,
    }
}
