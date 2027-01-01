//! Construct roots of individual retained univariate quadratic equality rows.
//!
//! Each candidate replaces only the source symbol in a clone of the base bindings.
//! Exact replay checks every active constraint, including inequalities. Roots from
//! different source rows have separate records even when their values agree.

use hyperreal::Real;

use crate::analysis::ProblemAnalysis;
use crate::certification::{
    CandidateCertificationConfig, CandidateCertificationReport, certify_candidate_with_config,
};
use crate::direct::{DirectSolveError, direct_quadratic_roots};
use crate::eval::EvaluationContext;
use crate::model::ConstraintKind;
use crate::symbolic::SymbolId;

/// Branch-level status for one direct univariate quadratic row or root.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ExactBranchStatus {
    /// The equality lacks a retained univariate quadratic form, or its leading coefficient is structurally zero.
    UnsupportedRow,
    /// The leading coefficient lacks a structural sign. The branch retains
    /// the source row and the symbol whose square has this coefficient.
    UnknownCoefficientSign,
    /// A quotient failed before construction completed.
    DivisionFailed(
        /// Original scalar error.
        hyperreal::Problem,
    ),
    /// Scalar square root failed without proving the radicand negative.
    SquareRootFailed(
        /// Original scalar error, including exhausted refinement.
        hyperreal::Problem,
    ),
    /// The source row was a retained quadratic with certified negative
    /// discriminant.
    NoRealRoots,
    /// The root candidate satisfied every active row under exact replay.
    ReplayCertified,
    /// Exact replay ran, but at least one active row was not certified
    /// satisfied.
    ReplayRejected,
}

/// One explicit solution branch, rejection, or unsupported row.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactSolutionBranch {
    /// Source constraint index that produced this branch report.
    pub constraint_index: usize,
    /// Solver symbol solved by the source row, when the row exposed one.
    pub symbol: Option<SymbolId>,
    /// Zero-based position in the direct constructor’s output for this source row.
    pub root_index: Option<usize>,
    /// Exact root value, if a root candidate exists.
    pub root: Option<Real>,
    /// Full exact replay report for the candidate, if a root exists.
    pub certification: Option<CandidateCertificationReport>,
    /// Branch-level status.
    pub status: ExactBranchStatus,
}

/// Summary for direct univariate quadratic branch enumeration.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactBranchEnumerationReport {
    /// Per-row and per-root branch reports in source-row order.
    pub branches: Vec<ExactSolutionBranch>,
    /// Number of root candidates that replayed as exact solutions.
    pub certified_branches: usize,
    /// Number of candidates with at least one violated, unresolved, or unevaluable active row.
    pub rejected_branches: usize,
    /// Active equalities without a retained quadratic or with zero leading coefficient.
    pub unsupported_rows: usize,
    /// Retained rows where a coefficient decision, division or radical failed.
    pub construction_failures: usize,
    /// Number of retained quadratic rows with no real roots.
    pub no_real_root_rows: usize,
}

impl ExactBranchEnumerationReport {
    /// Look for a current root with a successful replay that includes its source
    /// equality. Counts describe the original enumeration. This scan does not
    /// re-evaluate an edited expression, root or binding.
    pub fn has_certified_branch(&self) -> bool {
        self.branches.iter().any(|branch| {
            branch.status == ExactBranchStatus::ReplayCertified
                && branch.symbol.is_some()
                && matches!(branch.root_index, Some(0 | 1))
                && branch.root.is_some()
                && branch.certification.as_ref().is_some_and(|proof| {
                    proof.all_satisfied()
                        && proof.rows.iter().any(|row| {
                            row.constraint_index == branch.constraint_index
                                && row.kind == ConstraintKind::Equality
                        })
                })
        })
    }
}

/// Enumerate direct univariate quadratic branches with the default replay
/// policy.
///
/// Try each active equality independently. A construction failure is local
/// to its row. Each available root replaces one binding and is checked against
/// every active constraint. Roots from different rows are never combined.
pub fn enumerate_direct_univariate_quadratic_branches(
    analysis: &ProblemAnalysis<'_>,
    base_context: &EvaluationContext,
) -> ExactBranchEnumerationReport {
    enumerate_direct_univariate_quadratic_branches_with_config(
        analysis,
        base_context,
        CandidateCertificationConfig::default(),
    )
}

/// Enumerate direct univariate quadratic branches with an explicit replay
/// policy.
///
/// The configuration bounds sign refinement during replay. Construction
/// uses the scalar operations' own domain checks. An empty real root set
/// requires a proved negative discriminant. Unsupported rows, construction
/// failures and rejected candidates each retain a separate outcome.
pub fn enumerate_direct_univariate_quadratic_branches_with_config(
    analysis: &ProblemAnalysis<'_>,
    base_context: &EvaluationContext,
    config: CandidateCertificationConfig,
) -> ExactBranchEnumerationReport {
    let mut report = ExactBranchEnumerationReport {
        branches: Vec::new(),
        certified_branches: 0,
        rejected_branches: 0,
        unsupported_rows: 0,
        construction_failures: 0,
        no_real_root_rows: 0,
    };

    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active || constraint.kind != ConstraintKind::Equality {
            continue;
        }
        let solution = match direct_quadratic_roots(analysis, constraint_index) {
            Ok(Some(solution)) if !solution.roots.is_empty() => solution,
            other => {
                let status = match other {
                    Ok(None) => {
                        report.unsupported_rows += 1;
                        ExactBranchStatus::UnsupportedRow
                    }
                    Ok(Some(_)) => {
                        report.no_real_root_rows += 1;
                        ExactBranchStatus::NoRealRoots
                    }
                    Err(error) => {
                        report.construction_failures += 1;
                        match error {
                            DirectSolveError::UnknownCoefficientSign { .. } => {
                                ExactBranchStatus::UnknownCoefficientSign
                            }
                            DirectSolveError::DivisionFailed { source, .. } => {
                                ExactBranchStatus::DivisionFailed(source)
                            }
                            DirectSolveError::SquareRootFailed { source, .. } => {
                                ExactBranchStatus::SquareRootFailed(source)
                            }
                        }
                    }
                };
                report.branches.push(ExactSolutionBranch {
                    constraint_index,
                    symbol: analysis.univariate_quadratic_residuals()[constraint_index]
                        .as_ref()
                        .map(|form| form.symbol()),
                    root_index: None,
                    root: None,
                    certification: None,
                    status,
                });
                continue;
            }
        };

        let symbol = solution.symbol;
        for (root_index, root) in solution.roots.into_iter().enumerate() {
            let mut candidate = base_context.clone();
            candidate.bind(symbol, root.clone());
            let certification = certify_candidate_with_config(analysis, &candidate, config);
            let status = if certification.all_satisfied() {
                report.certified_branches += 1;
                ExactBranchStatus::ReplayCertified
            } else {
                report.rejected_branches += 1;
                ExactBranchStatus::ReplayRejected
            };
            report.branches.push(ExactSolutionBranch {
                constraint_index,
                symbol: Some(symbol),
                root_index: Some(root_index),
                root: Some(root),
                certification: Some(certification),
                status,
            });
        }
    }

    report
}
