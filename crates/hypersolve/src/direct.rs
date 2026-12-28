//! Direct exact reductions for simple solver rows.
//!
//! SolveSpace performs substitution and "soluble alone" passes before Newton
//! iteration. This module adds the exact-stack version for affine residual
//! equality rows with one active variable and square affine equality systems.
//! The result is a candidate assignment produced by exact `hyperreal::Real`
//! arithmetic; callers still replay and certify the full problem before
//! trusting it. This keeps the optimization in the exact expression/object layer
//! instead of making a lossy nonlinear backend responsible for obvious exact
//! algebra.

use hyperreal::{Real, RealSign};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

use crate::analysis::ProblemAnalysis;
use crate::certification::{
    CandidateCertificationConfig, CandidateCertificationReport, certify_candidate_with_config,
};
use crate::eval::EvaluationContext;
use crate::model::ConstraintKind;
use crate::real_interval::{strict_compare_reals, strict_real_sign};
use crate::symbolic::SymbolId;

/// Exact direct solution for one affine equality row.
#[derive(Clone, Debug, PartialEq)]
pub struct DirectAffineSolution {
    /// Source constraint index that produced the solution.
    pub constraint_index: usize,
    /// Solver symbol solved by this row.
    pub symbol: SymbolId,
    /// Exact candidate value.
    pub value: Real,
}

/// Outcome of exact Gauss–Jordan elimination on active affine equalities.
/// Only [`Self::Solved`] supplies assignments. Even then the caller must
/// replay the source constraints and check bounds and any fixed coordinates.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DirectAffineSystemStatus {
    /// The square affine system was solved exactly.
    Solved,
    /// The active equality row count did not match the variable count.
    ShapeMismatch {
        /// Number of solver variables.
        variables: usize,
        /// Number of active equality rows considered.
        equality_rows: usize,
    },
    /// An active row was not an equality row.
    NonEqualityRow {
        /// Source constraint index.
        constraint_index: usize,
    },
    /// An active equality row did not have an affine coefficient form.
    NonAffineRow {
        /// Source constraint index.
        constraint_index: usize,
    },
    /// Every remaining entry in the pivot column is provably zero. The
    /// coefficient matrix is singular whether or not the equations agree.
    Singular {
        /// First column where elimination proved rank deficiency.
        pivot: usize,
    },
    /// No nonzero pivot was certified and at least one entry remains
    /// undecided. This leaves the rank open.
    UndecidedPivot {
        /// Column whose remaining entries could not settle pivot selection.
        pivot: usize,
    },
    /// The exact pivot division failed.
    UnsupportedDivision {
        /// Pivot column whose division failed.
        pivot: usize,
    },
}

/// Exact value assigned to one variable by direct affine system solving.
#[derive(Clone, Debug, PartialEq)]
pub struct DirectAffineSystemAssignment {
    /// Solver symbol.
    pub symbol: SymbolId,
    /// Exact solved value.
    pub value: Real,
}

/// Report for direct exact solving of a square affine equality system.
#[derive(Clone, Debug, PartialEq)]
pub struct DirectAffineSystemReport {
    /// Final solve status.
    pub status: DirectAffineSystemStatus,
    /// Number of variables in the source problem.
    pub variable_count: usize,
    /// Number of active equality rows considered.
    pub equality_rows: usize,
    /// Source constraint indices used as affine rows.
    pub constraint_indices: Vec<usize>,
    /// Exact assignments when the system solved.
    pub assignments: Vec<DirectAffineSystemAssignment>,
}

impl DirectAffineSystemReport {
    /// Returns true when this report carries a complete exact assignment.
    pub fn solved(&self) -> bool {
        self.status == DirectAffineSystemStatus::Solved
    }
}

/// Exact root candidates for one univariate quadratic equality row.
#[derive(Clone, Debug, PartialEq)]
pub struct DirectQuadraticSolution {
    /// Source constraint index that produced these roots.
    pub constraint_index: usize,
    /// Solver symbol solved by this row.
    pub symbol: SymbolId,
    /// Exact root candidates. Empty means the discriminant is certified negative.
    pub roots: Vec<Real>,
}

/// Replay status for one direct univariate quadratic root candidate.
///
/// Direct quadratic solving is still proposal machinery. The exact
/// computation model requires the candidate object to be replayed through the
/// full residual set before it becomes a decision; see the exact-geometric-computation model.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DirectQuadraticCandidateStatus {
    /// The source quadratic row has no real roots.
    NoRealRoots,
    /// The root candidate satisfied every active row under exact replay.
    ReplayCertified,
    /// Exact replay ran, but at least one active row was not certified
    /// satisfied.
    ReplayRejected,
}

/// Certification report for one exact direct quadratic root candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct DirectQuadraticCandidateReport {
    /// Source constraint index that produced the root candidate.
    pub constraint_index: usize,
    /// Solver symbol solved by the source row.
    pub symbol: SymbolId,
    /// Root ordinal within the source row, if a root exists.
    pub root_index: Option<usize>,
    /// Exact root value, if a root exists.
    pub root: Option<Real>,
    /// Full exact replay report for the candidate, if a root exists.
    pub certification: Option<CandidateCertificationReport>,
    /// Replay status for this candidate.
    pub status: DirectQuadraticCandidateStatus,
}

/// Exact equality substitution `left = right + offset`.
///
/// This is the first union-find-friendly payload for SolveSpace-style
/// substitution passes. It deliberately records the source row and exact offset
/// instead of mutating the problem immediately; callers can choose whether to
/// use it for simplification, diagnostics, or candidate initialization before
/// replaying the full problem.
#[derive(Clone, Debug, PartialEq)]
pub struct EqualitySubstitution {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Symbol being substituted.
    pub left: SymbolId,
    /// Reference symbol.
    pub right: SymbolId,
    /// Exact offset such that `left = right + offset`.
    pub offset: Real,
}

/// Cycle found in equality-substitution candidates.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct EqualitySubstitutionCycle {
    /// Symbols participating in the cycle in discovery order.
    pub symbols: Vec<SymbolId>,
}

/// Exact consistency diagnostics for equality substitution candidates.
#[derive(Clone, Debug, PartialEq)]
pub struct EqualitySubstitutionValidation {
    /// Problems found while validating the directed substitution graph.
    pub problems: Vec<EqualitySubstitutionProblem>,
}

impl EqualitySubstitutionValidation {
    /// Return whether the substitution graph can be used as an acyclic rewrite.
    pub fn is_acyclic_rewrite_graph(&self) -> bool {
        self.problems.is_empty()
    }

    /// Some common left-hand sides have alternatives whose agreement requires a graph traversal.
    fn has_alternative_rewrites(&self) -> bool {
        self.problems.iter().any(|problem| {
            matches!(
                problem,
                EqualitySubstitutionProblem::DuplicateLeft {
                    same_rewrite: false,
                    ..
                }
            )
        })
    }

    /// Return whether consistency of a self edge, cycle or alternative path remains undecided.
    pub fn has_undecided_offsets(&self) -> bool {
        self.problems.iter().any(|problem| {
            matches!(
                problem,
                EqualitySubstitutionProblem::UndecidedOffset { .. }
                    | EqualitySubstitutionProblem::UndecidedCycle { .. }
            )
        })
    }

    /// Return whether any reported problem proves algebraic inconsistency.
    pub fn has_inconsistency(&self) -> bool {
        self.problems
            .iter()
            .any(EqualitySubstitutionProblem::is_inconsistent)
    }
}

/// One member of an exact equality-substitution class.
#[derive(Clone, Debug, PartialEq)]
pub struct EqualitySubstitutionClassMember {
    /// Symbol in this connected equality component.
    pub symbol: SymbolId,
    /// Exact offset from the representative: `symbol = representative + offset`.
    pub offset_from_representative: Real,
}

/// One connected component of a jointly validated equality graph.
/// Inspect the offsets through [`EqualitySubstitutionClasses::components`].
/// A component on its own cannot establish disjointness from another graph.
#[derive(Clone, Debug, PartialEq)]
pub struct EqualitySubstitutionClass {
    /// Stable class representative, chosen as the smallest symbol id.
    pub representative: SymbolId,
    /// Members sorted by symbol id.
    pub members: Vec<EqualitySubstitutionClassMember>,
}

/// Disjoint equality components built by [`equality_substitution_classes`].
///
/// Each symbol occurs once and has a single offset from its representative.
/// To combine graphs, concatenate their source equations and validate again.
/// Shared symbols may join components or expose incompatible offsets.
/// Validation concerns the supplied equations only. The caller must use the
/// same symbol identities when applying the result to a context or problem.
#[derive(Clone, Debug, PartialEq)]
pub struct EqualitySubstitutionClasses {
    /// Components in increasing order of their least symbol.
    components: Vec<EqualitySubstitutionClass>,
}

impl EqualitySubstitutionClasses {
    /// Inspect representatives and offsets without changing the partition.
    /// An empty equation list produces an empty slice.
    pub fn components(&self) -> &[EqualitySubstitutionClass] {
        &self.components
    }

    /// Let solver preprocessing release each member list after seeding its class.
    pub(crate) fn into_components(self) -> Vec<EqualitySubstitutionClass> {
        self.components
    }
}

/// Status for applying one equality-substitution class to a candidate context.
///
/// Applying a class is a construction step, not a proof step: it propagates
/// exact representative offsets into an [`EvaluationContext`] so the ordinary
/// residual replay can check the candidate. Each rejected class retains its
/// first conflicting or undecided binding in member order.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum EqualitySubstitutionClassApplicationStatus {
    /// At least one bound member anchored the class and every bound member was
    /// exactly consistent with that anchor.
    Applied {
        /// Bound symbol used to reconstruct the representative value.
        anchor_symbol: SymbolId,
    },
    /// Strict comparison could not decide whether a bound member agrees with the anchor.
    UndecidedBoundMember {
        /// Member whose binding could not be verified.
        symbol: SymbolId,
        /// Value implied by the anchor and member offset.
        expected: Real,
        /// Existing value left untouched in the candidate.
        actual: Real,
    },
    /// No member in the class was bound in the candidate context.
    MissingBoundMember,
    /// Two already-bound members disagree exactly after carrying their
    /// representative offsets.
    InconsistentBoundMember {
        /// Bound member that contradicted the first anchor.
        symbol: SymbolId,
        /// Exact value implied by the class anchor.
        expected: Real,
        /// Exact value already present in the context.
        actual: Real,
    },
}

/// Per-class result from applying equality-substitution classes.
#[derive(Clone, Debug, PartialEq)]
pub struct EqualitySubstitutionClassApplicationRow {
    /// Stable class representative.
    pub representative: SymbolId,
    /// Application status for this class.
    pub status: EqualitySubstitutionClassApplicationStatus,
    /// Symbols written into the context when the class was applied.
    pub applied_symbols: Vec<SymbolId>,
}

/// Report for applying exact equality-substitution classes to a candidate.
///
/// The report is intentionally explicit about skipped and inconsistent
/// classes because substitution classes are proposal machinery. A caller that
/// accepts a rewritten candidate without the later exact residual report would
/// violate this crate's exact-computation discipline.
#[derive(Clone, Debug, PartialEq)]
pub struct EqualitySubstitutionClassApplicationReport {
    /// Per-class application rows.
    pub rows: Vec<EqualitySubstitutionClassApplicationRow>,
    /// Number of symbol bindings written into the context.
    pub applied_bindings: usize,
    /// Number of classes skipped because no member was bound.
    pub skipped_classes: usize,
    /// Number of classes rejected because existing bindings conflict exactly.
    pub inconsistent_classes: usize,
    /// Classes left untouched because strict comparison could not decide agreement.
    pub undecided_classes: usize,
}

impl EqualitySubstitutionClassApplicationReport {
    /// Returns true when every comparison of bound members succeeded. Unanchored classes are skipped.
    pub fn all_consistent(&self) -> bool {
        self.inconsistent_classes == 0 && self.undecided_classes == 0
    }
}

/// A source residual rewritten as a constant plus a sum of symbol terms.
/// Look up the relation by [`Self::constraint_index`] in the source problem.
/// The coefficients retain any term whose zero status is structurally unknown.
#[derive(Clone, Debug, PartialEq)]
pub struct EliminatedAffineRow {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Exact constant after carrying substitution offsets.
    pub constant: Real,
    /// Exact coefficients keyed by reduced symbol.
    pub coefficients: Vec<(SymbolId, Real)>,
}

/// Active affine rows after substitution, in source order. Variable,
/// satisfied, contradictory and unknown rows partition the total. The zero
/// count overlaps the satisfied and contradictory counts. These conclusions
/// are conditional on the supplied equations and do not certify a candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct EqualitySubstitutionEliminationReport {
    /// Number of active affine rows considered.
    pub affine_rows_considered: usize,
    /// Rewritten rows that still contain at least one reduced variable.
    pub reduced_variable_rows: usize,
    /// Rows reduced to a structurally known zero, including the excluded boundary of a strict inequality.
    pub reduced_zero_rows: usize,
    /// Constant rows whose structural sign satisfies the source relation.
    pub reduced_satisfied_constant_rows: usize,
    /// Constant rows whose structural sign violates the source relation.
    pub reduced_contradiction_rows: usize,
    /// Rows reduced to a constant whose exact sign is not structurally known.
    pub reduced_unknown_constant_rows: usize,
    /// Rewritten active affine rows.
    pub rows: Vec<EliminatedAffineRow>,
}

/// One exact issue found in a substitution candidate set.
#[derive(Clone, Debug, PartialEq)]
pub enum EqualitySubstitutionProblem {
    /// A row rewrites a symbol to itself.
    ///
    /// This is a harmless tautology only when `offset == 0`; otherwise it
    /// proves `0 == offset` and the candidate set is inconsistent.
    SelfSubstitution {
        /// Source constraint index.
        constraint_index: usize,
        /// Rewritten symbol.
        symbol: SymbolId,
        /// Exact offset in `symbol = symbol + offset`.
        offset: Real,
        /// Whether the self-substitution is exactly consistent.
        consistent: bool,
    },
    /// Two rows try to rewrite the same left-hand symbol.
    DuplicateLeft {
        /// Rewritten symbol.
        left: SymbolId,
        /// First source constraint index.
        first_constraint_index: usize,
        /// Second source constraint index.
        second_constraint_index: usize,
        /// True when the same right-hand symbol and equal offsets were proved.
        /// Different rewrites may still constrain a consistent equality class.
        same_rewrite: bool,
    },
    /// Two paths imply certified unequal offsets for the same symbol.
    ConflictingOffset {
        /// Source row whose edge closes the incompatible path.
        constraint_index: usize,
        /// Offset in the authored equation `left = right + offset`.
        required: Real,
        /// Difference of the left and right offsets along the spanning tree.
        implied: Real,
    },
    /// A strict comparison could not establish consistency of a redundant equation.
    UndecidedOffset {
        /// Source row whose offset must agree with the rest of the component.
        constraint_index: usize,
        /// Authored offset.
        required: Real,
        /// Offset implied by the other equations, or zero for a self edge.
        implied: Real,
    },
    /// The first outgoing rewrites form a cycle whose net offset has undecided sign.
    UndecidedCycle {
        /// Cycle vertices in traversal order.
        symbols: Vec<SymbolId>,
        /// Sum of the cycle offsets, which must vanish for consistency.
        net_offset: Real,
    },
    /// A directed cycle appears in the substitution graph.
    ///
    /// For a cycle `x0 = x1 + a0`, `x1 = x2 + a1`, ..., `xn = x0 + an`,
    /// consistency requires `sum(ai) == 0`. Even a consistent cycle is not an
    /// acyclic rewrite graph, so callers should choose a representative with a
    /// union-find pass before applying substitutions.
    DirectedCycle {
        /// Symbols participating in the cycle in discovery order.
        symbols: Vec<SymbolId>,
        /// Exact sum of offsets around the cycle.
        net_offset: Real,
        /// Whether the cycle is exactly consistent.
        consistent: bool,
    },
}

impl EqualitySubstitutionProblem {
    /// Return whether this problem is an exact algebraic contradiction.
    pub fn is_inconsistent(&self) -> bool {
        match self {
            Self::SelfSubstitution { consistent, .. } | Self::DirectedCycle { consistent, .. } => {
                !consistent
            }
            Self::ConflictingOffset { .. } => true,
            Self::DuplicateLeft { .. }
            | Self::UndecidedOffset { .. }
            | Self::UndecidedCycle { .. } => false,
        }
    }
}

/// Failure modes for direct affine reduction.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DirectSolveError {
    /// The row scan could not establish a coefficient sign. Single-variable
    /// affine solving uses strict sign fallback. Quadratic and unit-difference
    /// recognition require structural evidence.
    UnknownCoefficientSign {
        /// Source constraint index.
        constraint_index: usize,
        /// Variable column.
        variable_column: usize,
    },
    /// The exact division needed to isolate a variable failed.
    UnsupportedDivision {
        /// Source constraint index.
        constraint_index: usize,
    },
    /// The exact square root needed for a quadratic root was unsupported.
    UnsupportedSquareRoot {
        /// Source constraint index.
        constraint_index: usize,
    },
}

/// Construction failures for a proposed univariate quadratic root.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum DirectQuadraticRootError {
    /// The leading coefficient is structurally zero, so the quadratic formula does not apply.
    ZeroQuadratic,
    /// Structural facts do not establish a nonzero leading coefficient.
    UnknownQuadraticSign,
    /// Scalar division could not form a required quotient.
    UnsupportedDivision,
    /// Scalar square root could not construct the required real radical.
    UnsupportedSquareRoot,
}

/// Construct real candidates for `a*x² + b*x + c = 0` in plus/minus formula order.
/// A structurally negative radicand gives an empty list and a known zero gives one
/// candidate. Other radicands go through scalar square root. Candidates need replay.
pub(crate) fn direct_quadratic_roots(
    quadratic: &Real,
    linear: &Real,
    constant: &Real,
) -> Result<Vec<Real>, DirectQuadraticRootError> {
    let quadratic_sign = match quadratic.structural_facts().sign {
        Some(RealSign::Zero) => return Err(DirectQuadraticRootError::ZeroQuadratic),
        Some(sign @ (RealSign::Negative | RealSign::Positive)) => sign,
        None => return Err(DirectQuadraticRootError::UnknownQuadraticSign),
    };

    if linear.structural_facts().sign == Some(RealSign::Zero) {
        let radicand = (-constant.clone() / quadratic.clone())
            .map_err(|_| DirectQuadraticRootError::UnsupportedDivision)?;
        return match radicand.structural_facts().sign {
            Some(RealSign::Negative) => Ok(Vec::new()),
            Some(RealSign::Zero) => Ok(vec![Real::zero()]),
            Some(RealSign::Positive) | None => {
                let root = radicand
                    .sqrt()
                    .map_err(|_| DirectQuadraticRootError::UnsupportedSquareRoot)?;
                let negative_root = -root.clone();
                if quadratic_sign == RealSign::Positive {
                    Ok(vec![root, negative_root])
                } else {
                    Ok(vec![negative_root, root])
                }
            }
        };
    }

    let discriminant =
        linear.clone() * linear.clone() - Real::from(4) * quadratic.clone() * constant.clone();
    match discriminant.structural_facts().sign {
        Some(RealSign::Negative) => Ok(Vec::new()),
        Some(RealSign::Zero) => {
            let denominator = quadratic.clone() + quadratic.clone();
            Ok(vec![(-linear.clone() / denominator).map_err(|_| {
                DirectQuadraticRootError::UnsupportedDivision
            })?])
        }
        Some(RealSign::Positive) | None => {
            let sqrt = discriminant
                .sqrt()
                .map_err(|_| DirectQuadraticRootError::UnsupportedSquareRoot)?;
            let denominator = quadratic.clone() + quadratic.clone();
            let negative_linear = -linear.clone();
            let first = ((negative_linear.clone() + sqrt.clone()) / denominator.clone())
                .map_err(|_| DirectQuadraticRootError::UnsupportedDivision)?;
            let second = ((negative_linear - sqrt) / denominator)
                .map_err(|_| DirectQuadraticRootError::UnsupportedDivision)?;
            Ok(vec![first, second])
        }
    }
}

/// Solve a square active affine equality system exactly.
///
/// Every active constraint must be an equality with a retained affine form.
/// The number of active rows must match the number of variables, including
/// fixed ones. The empty system succeeds with no assignments. For each
/// column, prefer the first structurally signed nonzero entry. If none is
/// available, try strict sign decisions before reporting singularity or
/// an undecided pivot. The solver does not enforce variable bounds or fixed
/// values. Replay the returned candidate with [`crate::certify_candidate`].
pub fn solve_direct_affine_system(analysis: &ProblemAnalysis<'_>) -> DirectAffineSystemReport {
    let variable_count = analysis.problem().variables.len();
    let mut matrix = Vec::new();
    let mut rhs = Vec::new();
    let mut constraint_indices = Vec::new();

    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active {
            continue;
        }
        if constraint.kind != ConstraintKind::Equality {
            return direct_affine_system_report(
                DirectAffineSystemStatus::NonEqualityRow { constraint_index },
                variable_count,
                matrix.len(),
                constraint_indices,
                Vec::new(),
            );
        }
        let Some(affine) = &analysis.affine_residuals()[constraint_index] else {
            return direct_affine_system_report(
                DirectAffineSystemStatus::NonAffineRow { constraint_index },
                variable_count,
                matrix.len(),
                constraint_indices,
                Vec::new(),
            );
        };
        matrix.push(affine.coefficients().to_vec());
        rhs.push(-affine.constant().clone());
        constraint_indices.push(constraint_index);
    }

    if matrix.len() != variable_count {
        return direct_affine_system_report(
            DirectAffineSystemStatus::ShapeMismatch {
                variables: variable_count,
                equality_rows: matrix.len(),
            },
            variable_count,
            matrix.len(),
            constraint_indices,
            Vec::new(),
        );
    }

    let solution = match solve_exact_affine_matrix(matrix, rhs) {
        Ok(solution) => solution,
        Err(status) => {
            return direct_affine_system_report(
                status,
                variable_count,
                variable_count,
                constraint_indices,
                Vec::new(),
            );
        }
    };
    let assignments = analysis
        .problem()
        .variables
        .iter()
        .zip(solution)
        .map(|(variable, value)| DirectAffineSystemAssignment {
            symbol: variable.symbol,
            value,
        })
        .collect();
    direct_affine_system_report(
        DirectAffineSystemStatus::Solved,
        variable_count,
        variable_count,
        constraint_indices,
        assignments,
    )
}

/// Solve every active one-variable affine equality row exactly.
///
/// Skip inactive, non-equality and non-affine rows. A row with zero coefficients
/// throughout or a second known nonzero coefficient contributes no candidate.
/// When a structural sign is missing, try a strict scalar sign decision.
/// An undecided coefficient encountered during the scan or a failed division
/// returns the source error for the batch, without partial assignments.
pub fn solve_direct_affine_equalities(
    analysis: &ProblemAnalysis<'_>,
) -> Result<Vec<DirectAffineSolution>, DirectSolveError> {
    let mut solutions = Vec::new();
    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active || constraint.kind != ConstraintKind::Equality {
            continue;
        }
        let Some(affine) = &analysis.affine_residuals()[constraint_index] else {
            continue;
        };
        let mut nonzero = None;
        for (column, coefficient) in affine.coefficients().iter().enumerate() {
            match coefficient
                .structural_facts()
                .sign
                .or_else(|| strict_real_sign(coefficient))
            {
                Some(RealSign::Zero) => {}
                Some(RealSign::Negative | RealSign::Positive) => {
                    if nonzero.replace((column, coefficient)).is_some() {
                        nonzero = None;
                        break;
                    }
                }
                None => {
                    return Err(DirectSolveError::UnknownCoefficientSign {
                        constraint_index,
                        variable_column: column,
                    });
                }
            }
        }
        let Some((column, coefficient)) = nonzero else {
            continue;
        };
        let value = (-affine.constant().clone() / coefficient.clone())
            .map_err(|_| DirectSolveError::UnsupportedDivision { constraint_index })?;
        solutions.push(DirectAffineSolution {
            constraint_index,
            symbol: analysis.problem().variables[column].symbol,
            value,
        });
    }
    Ok(solutions)
}

/// Preserve the first structurally proved pivot in elimination order.
/// Only if that search fails, revisit the suffix starting at the first
/// unknown. A later certified nonzero still resolves the column. Singularity
/// requires every remaining entry to have a zero proof.
fn direct_affine_pivot(
    matrix: &[Vec<Real>],
    pivot: usize,
) -> Result<usize, DirectAffineSystemStatus> {
    let mut first_unknown = None;
    for (row, values) in matrix.iter().enumerate().skip(pivot) {
        match values[pivot].structural_facts().sign {
            Some(RealSign::Negative | RealSign::Positive) => return Ok(row),
            Some(RealSign::Zero) => {}
            None => {
                first_unknown.get_or_insert(row);
            }
        }
    }
    if let Some(start) = first_unknown {
        let mut unresolved = false;
        for (row, values) in matrix.iter().enumerate().skip(start) {
            match strict_real_sign(&values[pivot]) {
                Some(RealSign::Negative | RealSign::Positive) => return Ok(row),
                Some(RealSign::Zero) => {}
                None => unresolved = true,
            }
        }
        if unresolved {
            return Err(DirectAffineSystemStatus::UndecidedPivot { pivot });
        }
    }
    Err(DirectAffineSystemStatus::Singular { pivot })
}

/// Reduce a caller-validated square system by Gauss–Jordan elimination.
/// Failure names the pivot column and discards the partial right-hand side.
fn solve_exact_affine_matrix(
    mut matrix: Vec<Vec<Real>>,
    mut rhs: Vec<Real>,
) -> Result<Vec<Real>, DirectAffineSystemStatus> {
    let n = rhs.len();
    for pivot in 0..n {
        let pivot_row = direct_affine_pivot(&matrix, pivot)?;
        if pivot_row != pivot {
            matrix.swap(pivot_row, pivot);
            rhs.swap(pivot_row, pivot);
        }

        let pivot_value = matrix[pivot][pivot].clone();
        for value in matrix[pivot].iter_mut().skip(pivot) {
            *value = (value.clone() / pivot_value.clone())
                .map_err(|_| DirectAffineSystemStatus::UnsupportedDivision { pivot })?;
        }
        rhs[pivot] = (rhs[pivot].clone() / pivot_value)
            .map_err(|_| DirectAffineSystemStatus::UnsupportedDivision { pivot })?;
        let pivot_tail = matrix[pivot][pivot..].to_vec();
        let pivot_rhs = rhs[pivot].clone();

        for row in 0..n {
            if row == pivot {
                continue;
            }
            let factor = matrix[row][pivot].clone();
            if factor.structural_facts().sign == Some(RealSign::Zero) {
                continue;
            }
            for (value, pivot_value) in matrix[row].iter_mut().skip(pivot).zip(&pivot_tail) {
                *value = value.clone() - factor.clone() * pivot_value.clone();
            }
            rhs[row] = rhs[row].clone() - factor * pivot_rhs.clone();
        }
    }
    Ok(rhs)
}

/// Preserve source-row indices and shape at the point where direct affine solving stopped.
fn direct_affine_system_report(
    status: DirectAffineSystemStatus,
    variable_count: usize,
    equality_rows: usize,
    constraint_indices: Vec<usize>,
    assignments: Vec<DirectAffineSystemAssignment>,
) -> DirectAffineSystemReport {
    DirectAffineSystemReport {
        status,
        variable_count,
        equality_rows,
        constraint_indices,
        assignments,
    }
}

/// Solve univariate quadratic equality rows exactly when possible.
///
/// Visit active equality rows with a univariate quadratic form. A structurally
/// zero leading coefficient skips the row. A known negative discriminant gives
/// an empty candidate list. With zero linear coefficient the shortcut uses
/// `-c/a` directly. An unresolved leading sign or unsupported scalar operation
/// returns a source-indexed error. Replay each candidate against the full problem.
pub fn solve_direct_univariate_quadratic_equalities(
    analysis: &ProblemAnalysis<'_>,
) -> Result<Vec<DirectQuadraticSolution>, DirectSolveError> {
    let mut solutions = Vec::with_capacity(analysis.facts().univariate_quadratic_form_active_rows);
    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active || constraint.kind != ConstraintKind::Equality {
            continue;
        }
        let Some(quadratic) = &analysis.univariate_quadratic_residuals()[constraint_index] else {
            continue;
        };
        let roots = match direct_quadratic_roots(
            quadratic.quadratic(),
            quadratic.linear(),
            quadratic.constant(),
        ) {
            Ok(roots) => roots,
            Err(DirectQuadraticRootError::ZeroQuadratic) => continue,
            Err(DirectQuadraticRootError::UnknownQuadraticSign) => {
                return Err(DirectSolveError::UnknownCoefficientSign {
                    constraint_index,
                    variable_column: analysis
                        .problem()
                        .variables
                        .iter()
                        .position(|variable| variable.symbol == quadratic.symbol())
                        .unwrap_or(0),
                });
            }
            Err(DirectQuadraticRootError::UnsupportedDivision) => {
                return Err(DirectSolveError::UnsupportedDivision { constraint_index });
            }
            Err(DirectQuadraticRootError::UnsupportedSquareRoot) => {
                return Err(DirectSolveError::UnsupportedSquareRoot { constraint_index });
            }
        };
        solutions.push(DirectQuadraticSolution {
            constraint_index,
            symbol: quadratic.symbol(),
            roots,
        });
    }
    Ok(solutions)
}

/// Solve direct univariate quadratic rows and certify each root candidate.
///
/// This is a convenience bridge between the exact soluble-alone pass and the
/// ordinary candidate certification boundary. Each root from
/// [`solve_direct_univariate_quadratic_equalities`] is bound into a cloned
/// [`EvaluationContext`] and replayed against the full analysis problem. The
/// helper follows SolveSpace's direct-solve-before-Newton pattern while making
/// the exact construction/proof split explicit: exact roots are still only
/// proposals until residual replay certifies them.
pub fn certify_direct_univariate_quadratic_roots(
    analysis: &ProblemAnalysis<'_>,
    base_context: &EvaluationContext,
) -> Result<Vec<DirectQuadraticCandidateReport>, DirectSolveError> {
    certify_direct_univariate_quadratic_roots_with_config(
        analysis,
        base_context,
        CandidateCertificationConfig::default(),
    )
}

/// Solve direct univariate quadratic rows and certify each root with a policy.
///
/// The bounded sign-refinement policy is passed through to
/// [`crate::certify_candidate_with_config`]. No primitive-float acceptance
/// threshold is introduced here; unresolved replay remains an explicit
/// rejected/uncertain certification report.
pub fn certify_direct_univariate_quadratic_roots_with_config(
    analysis: &ProblemAnalysis<'_>,
    base_context: &EvaluationContext,
    config: CandidateCertificationConfig,
) -> Result<Vec<DirectQuadraticCandidateReport>, DirectSolveError> {
    let solutions = solve_direct_univariate_quadratic_equalities(analysis)?;
    let mut reports = Vec::new();
    for solution in solutions {
        if solution.roots.is_empty() {
            reports.push(DirectQuadraticCandidateReport {
                constraint_index: solution.constraint_index,
                symbol: solution.symbol,
                root_index: None,
                root: None,
                certification: None,
                status: DirectQuadraticCandidateStatus::NoRealRoots,
            });
            continue;
        }

        for (root_index, root) in solution.roots.into_iter().enumerate() {
            let mut candidate = base_context.clone();
            candidate.bind(solution.symbol, root.clone());
            let certification = certify_candidate_with_config(analysis, &candidate, config);
            let status = if certification.all_satisfied() {
                DirectQuadraticCandidateStatus::ReplayCertified
            } else {
                DirectQuadraticCandidateStatus::ReplayRejected
            };
            reports.push(DirectQuadraticCandidateReport {
                constraint_index: solution.constraint_index,
                symbol: solution.symbol,
                root_index: Some(root_index),
                root: Some(root),
                certification: Some(certification),
                status,
            });
        }
    }
    Ok(reports)
}

/// Find exact two-variable equality substitutions from affine residual forms.
///
/// Rows of the form `x - y + c = 0` become `x = y - c`. The implementation is
/// intentionally narrow: it accepts only structurally signed unit coefficients
/// and exact equality rows, so this pass cannot silently turn approximate
/// algebra into solver topology.
pub fn find_equality_substitutions(
    analysis: &ProblemAnalysis<'_>,
) -> Result<Vec<EqualitySubstitution>, DirectSolveError> {
    let mut substitutions = Vec::new();
    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active || constraint.kind != ConstraintKind::Equality {
            continue;
        }
        let Some(affine) = &analysis.affine_residuals()[constraint_index] else {
            continue;
        };
        let mut positive = None;
        let mut negative = None;
        let mut unsupported = false;
        for (column, coefficient) in affine.coefficients().iter().enumerate() {
            match coefficient.structural_facts().sign {
                Some(RealSign::Zero) => {}
                Some(RealSign::Positive) if *coefficient == Real::one() => {
                    unsupported |= positive.replace(column).is_some();
                }
                Some(RealSign::Negative) if *coefficient == -Real::one() => {
                    unsupported |= negative.replace(column).is_some();
                }
                Some(RealSign::Positive | RealSign::Negative) => {
                    unsupported = true;
                }
                None => {
                    return Err(DirectSolveError::UnknownCoefficientSign {
                        constraint_index,
                        variable_column: column,
                    });
                }
            }
        }
        if unsupported {
            continue;
        }
        let (Some(left_column), Some(right_column)) = (positive, negative) else {
            continue;
        };
        substitutions.push(EqualitySubstitution {
            constraint_index,
            left: analysis.problem().variables[left_column].symbol,
            right: analysis.problem().variables[right_column].symbol,
            offset: -affine.constant().clone(),
        });
    }
    Ok(substitutions)
}

/// Perform one ordered pass of candidate assignments without checking consistency.
///
/// Visit edges once in input order. An available right-hand binding immediately
/// overwrites the left-hand binding, including one written by an earlier edge.
/// Missing right-hand bindings are skipped. The count measures writes. Use
/// [`validate_equality_substitutions`] to inspect conflicts and replay the
/// candidate against the full problem before accepting it.
pub fn apply_ordered_substitutions(
    context: &mut EvaluationContext,
    substitutions: &[EqualitySubstitution],
) -> usize {
    let mut applied = 0;
    for substitution in substitutions {
        let Some(right_value) = context.bindings().get(&substitution.right).cloned() else {
            continue;
        };
        context.bind(substitution.left, right_value + substitution.offset.clone());
        applied += 1;
    }
    applied
}

/// Validate exact equality substitutions before using them as rewrites.
///
/// SolveSpace-style substitution relies on orienting simple equations before
/// nonlinear iteration. The exact-computation discipline makes the proof
/// obligation explicit: symbolic reduction may propose cheaper topology, but
/// contradictions and cycles must be represented exactly instead of hidden in
/// floating-point iteration. This function checks self-rewrites, duplicate
/// left-hand sides, and directed cycles with exact offset accumulation. Alternative
/// outgoing rewrites also require agreement of offsets around undirected cycles.
pub fn validate_equality_substitutions(
    substitutions: &[EqualitySubstitution],
) -> EqualitySubstitutionValidation {
    let mut validation = validate_directed_rewrites(substitutions);
    if validation.has_alternative_rewrites() {
        visit_substitution_components(substitutions, &mut validation, |_, _| {});
    }
    validation
}

/// Diagnose rewrites separately from compatibility of the equations. Follow the first
/// outgoing edge per symbol to report directed cycles in deterministic discovery order.
fn validate_directed_rewrites(
    substitutions: &[EqualitySubstitution],
) -> EqualitySubstitutionValidation {
    let mut problems = Vec::new();
    let mut edges: BTreeMap<SymbolId, (SymbolId, Real, usize)> = BTreeMap::new();

    for substitution in substitutions {
        if substitution.left == substitution.right {
            problems.push(match strict_real_sign(&substitution.offset) {
                Some(sign) => EqualitySubstitutionProblem::SelfSubstitution {
                    constraint_index: substitution.constraint_index,
                    symbol: substitution.left,
                    offset: substitution.offset.clone(),
                    consistent: sign == RealSign::Zero,
                },
                None => EqualitySubstitutionProblem::UndecidedOffset {
                    constraint_index: substitution.constraint_index,
                    required: substitution.offset.clone(),
                    implied: Real::zero(),
                },
            });
        }

        if let Some((right, offset, constraint_index)) = edges.get(&substitution.left) {
            problems.push(EqualitySubstitutionProblem::DuplicateLeft {
                left: substitution.left,
                first_constraint_index: *constraint_index,
                second_constraint_index: substitution.constraint_index,
                same_rewrite: *right == substitution.right
                    && strict_compare_reals(offset, &substitution.offset)
                        == Some(std::cmp::Ordering::Equal),
            });
        } else {
            edges.insert(
                substitution.left,
                (
                    substitution.right,
                    substitution.offset.clone(),
                    substitution.constraint_index,
                ),
            );
        }
    }

    let mut globally_seen = BTreeSet::new();
    for &start in edges.keys() {
        if globally_seen.contains(&start) {
            continue;
        }
        let mut path = Vec::new();
        let mut offsets = Vec::new();
        let mut local_index = BTreeMap::new();
        let mut current = start;
        while let Some((next, offset, _)) = edges.get(&current) {
            if let Some(&cycle_start) = local_index.get(&current) {
                let symbols = path[cycle_start..].to_vec();
                let net_offset = offsets[cycle_start..]
                    .iter()
                    .cloned()
                    .fold(Real::zero(), |sum, offset| sum + offset);
                problems.push(match strict_real_sign(&net_offset) {
                    Some(sign) => EqualitySubstitutionProblem::DirectedCycle {
                        symbols,
                        consistent: sign == RealSign::Zero,
                        net_offset,
                    },
                    None => EqualitySubstitutionProblem::UndecidedCycle {
                        symbols,
                        net_offset,
                    },
                });
                break;
            }
            if globally_seen.contains(&current) {
                break;
            }
            local_index.insert(current, path.len());
            path.push(current);
            offsets.push(offset.clone());
            current = *next;
        }
        globally_seen.extend(path);
    }

    EqualitySubstitutionValidation { problems }
}

/// Validate all equations together and group symbols by connectivity.
///
/// Each edge means `left = right + offset`. A component uses its smallest
/// symbol as representative and stores `symbol = representative + offset`.
/// Consistent cycles and multiple rewrites of one symbol are allowed.
/// A contradiction or undecided offset returns the validation report
/// without publishing any components. Keep the source edges for diagnostics
/// or for combining this graph with further equations.
pub fn equality_substitution_classes(
    substitutions: &[EqualitySubstitution],
) -> Result<EqualitySubstitutionClasses, EqualitySubstitutionValidation> {
    let mut validation = validate_directed_rewrites(substitutions);
    if !validation.has_alternative_rewrites()
        && (validation.has_inconsistency() || validation.has_undecided_offsets())
    {
        return Err(validation);
    }
    let mut classes = Vec::new();
    visit_substitution_components(substitutions, &mut validation, |representative, offsets| {
        let members = offsets
            .into_iter()
            .map(
                |(symbol, offset_from_representative)| EqualitySubstitutionClassMember {
                    symbol,
                    offset_from_representative,
                },
            )
            .collect();
        classes.push(EqualitySubstitutionClass {
            representative,
            members,
        });
    });
    if validation.has_inconsistency() || validation.has_undecided_offsets() {
        return Err(validation);
    }
    Ok(EqualitySubstitutionClasses {
        components: classes,
    })
}

/// Propagate offsets from the smallest symbol in each component. A graph with one rewrite
/// per left-hand symbol already had every cycle checked by the directed pass. Alternative
/// outgoing rewrites can also close undirected cycles, so compare their non-tree equations.
fn visit_substitution_components(
    substitutions: &[EqualitySubstitution],
    validation: &mut EqualitySubstitutionValidation,
    mut visit: impl FnMut(SymbolId, BTreeMap<SymbolId, Real>),
) {
    let check_chords = validation.has_alternative_rewrites();
    let mut examined = if check_chords {
        vec![false; substitutions.len()]
    } else {
        Vec::new()
    };
    let mut adjacency: BTreeMap<SymbolId, Vec<(SymbolId, Real, usize)>> = BTreeMap::new();
    for (edge, substitution) in substitutions.iter().enumerate() {
        adjacency.entry(substitution.left).or_default().push((
            substitution.right,
            -substitution.offset.clone(),
            edge,
        ));
        adjacency.entry(substitution.right).or_default().push((
            substitution.left,
            substitution.offset.clone(),
            edge,
        ));
    }

    let mut visited = BTreeSet::new();
    for &start in adjacency.keys() {
        if visited.contains(&start) {
            continue;
        }

        let mut offsets_from_start = BTreeMap::new();
        let mut queue = VecDeque::new();
        offsets_from_start.insert(start, Real::zero());
        queue.push_back(start);
        visited.insert(start);

        while let Some(symbol) = queue.pop_front() {
            let Some(neighbors) = adjacency.get(&symbol) else {
                continue;
            };
            let symbol_offset = offsets_from_start
                .get(&symbol)
                .expect("queued symbols must have offsets")
                .clone();
            for (neighbor, delta, edge) in neighbors {
                if check_chords && std::mem::replace(&mut examined[*edge], true) {
                    continue;
                }
                if visited.insert(*neighbor) {
                    offsets_from_start.insert(*neighbor, symbol_offset.clone() + delta.clone());
                    queue.push_back(*neighbor);
                } else if check_chords {
                    let source = &substitutions[*edge];
                    let implied =
                        &offsets_from_start[&source.left] - &offsets_from_start[&source.right];
                    let issue = match strict_compare_reals(&implied, &source.offset) {
                        Some(std::cmp::Ordering::Equal) => continue,
                        Some(_) => EqualitySubstitutionProblem::ConflictingOffset {
                            constraint_index: source.constraint_index,
                            required: source.offset.clone(),
                            implied,
                        },
                        None => EqualitySubstitutionProblem::UndecidedOffset {
                            constraint_index: source.constraint_index,
                            required: source.offset.clone(),
                            implied,
                        },
                    };
                    validation.problems.push(issue);
                }
            }
        }

        visit(start, offsets_from_start);
    }
}

/// Apply exact equality-substitution classes to a candidate context.
///
/// For each class, any already-bound member can anchor the representative
/// value because members store `symbol = representative + offset`. The helper
/// compares all existing bindings with that anchor under strict scalar decisions.
/// A conflict or undecided comparison leaves the whole class untouched. On success,
/// existing bindings keep their expressions and missing members receive derived values.
/// Callers still replay residuals with [`crate::certify_candidate`].
///
/// A list assembled from separate components can leave an anchor disconnected.
/// Only a jointly validated collection can be applied.
///
/// ```compile_fail,E0308
/// use hypersolve::{apply_equality_substitution_classes, EqualitySubstitutionClass, EvaluationContext};
/// let mut ctx = EvaluationContext::default();
/// let unchecked: Vec<EqualitySubstitutionClass> = Vec::new();
/// apply_equality_substitution_classes(&mut ctx, &unchecked);
/// ```
pub fn apply_equality_substitution_classes(
    context: &mut EvaluationContext,
    classes: &EqualitySubstitutionClasses,
) -> EqualitySubstitutionClassApplicationReport {
    let mut rows = Vec::new();
    let mut applied_bindings = 0;
    let mut skipped_classes = 0;
    let mut inconsistent_classes = 0;
    let mut undecided_classes = 0;

    for class in classes.components() {
        let mut anchor: Option<(SymbolId, Real)> = None;
        let mut failed_comparison = None;

        for member in &class.members {
            let Some(actual) = context.bindings().get(&member.symbol).cloned() else {
                continue;
            };
            if let Some((_, anchored_representative_value)) = &anchor {
                let expected = anchored_representative_value.clone()
                    + member.offset_from_representative.clone();
                failed_comparison = Some(match strict_compare_reals(&expected, &actual) {
                    Some(std::cmp::Ordering::Equal) => continue,
                    Some(_) => {
                        inconsistent_classes += 1;
                        EqualitySubstitutionClassApplicationStatus::InconsistentBoundMember {
                            symbol: member.symbol,
                            expected,
                            actual,
                        }
                    }
                    None => {
                        undecided_classes += 1;
                        EqualitySubstitutionClassApplicationStatus::UndecidedBoundMember {
                            symbol: member.symbol,
                            expected,
                            actual,
                        }
                    }
                });
                break;
            } else {
                anchor = Some((member.symbol, actual - &member.offset_from_representative));
            }
        }

        if let Some(status) = failed_comparison {
            rows.push(EqualitySubstitutionClassApplicationRow {
                representative: class.representative,
                status,
                applied_symbols: Vec::new(),
            });
            continue;
        }

        let Some((anchor_symbol, representative_value)) = anchor else {
            skipped_classes += 1;
            rows.push(EqualitySubstitutionClassApplicationRow {
                representative: class.representative,
                status: EqualitySubstitutionClassApplicationStatus::MissingBoundMember,
                applied_symbols: Vec::new(),
            });
            continue;
        };

        let mut applied_symbols = Vec::new();
        for member in &class.members {
            let value = context
                .bindings()
                .get(&member.symbol)
                .cloned()
                .unwrap_or_else(|| &representative_value + &member.offset_from_representative);
            context.bind(member.symbol, value);
            applied_symbols.push(member.symbol);
        }
        applied_bindings += applied_symbols.len();
        rows.push(EqualitySubstitutionClassApplicationRow {
            representative: class.representative,
            status: EqualitySubstitutionClassApplicationStatus::Applied { anchor_symbol },
            applied_symbols,
        });
    }

    EqualitySubstitutionClassApplicationReport {
        rows,
        applied_bindings,
        skipped_classes,
        inconsistent_classes,
        undecided_classes,
    }
}

/// Rewrite affine residual forms through equality-substitution classes.
///
/// For every active affine residual `c + sum(a_i*x_i)`, each symbol
/// that belongs to a substitution class is replaced by
/// `representative + offset`. The resulting exact row is compacted by symbol
/// and structurally certified zero coefficients are dropped. A remaining
/// constant is classified using its structural sign and the source relation.
/// Unknown signs remain unresolved. Check candidates against the original
/// problem with [`crate::certify_candidate`].
///
/// Separately assembled components can give one symbol two offsets.
/// Elimination requires the validated collection even for an empty problem.
///
/// ```compile_fail,E0308
/// use hypersolve::{eliminate_affine_rows_with_substitution_classes, EqualitySubstitutionClass, Problem};
/// let problem = Problem::default();
/// let unchecked: Vec<EqualitySubstitutionClass> = Vec::new();
/// eliminate_affine_rows_with_substitution_classes(&problem.analyze(), &unchecked);
/// ```
pub fn eliminate_affine_rows_with_substitution_classes(
    analysis: &ProblemAnalysis<'_>,
    classes: &EqualitySubstitutionClasses,
) -> EqualitySubstitutionEliminationReport {
    let mut substitutions = BTreeMap::new();
    for class in classes.components() {
        for member in &class.members {
            substitutions.insert(
                member.symbol,
                (
                    class.representative,
                    member.offset_from_representative.clone(),
                ),
            );
        }
    }

    let mut report = EqualitySubstitutionEliminationReport {
        affine_rows_considered: 0,
        reduced_variable_rows: 0,
        reduced_zero_rows: 0,
        reduced_satisfied_constant_rows: 0,
        reduced_contradiction_rows: 0,
        reduced_unknown_constant_rows: 0,
        rows: Vec::new(),
    };
    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active {
            continue;
        }
        let Some(affine) = &analysis.affine_residuals()[constraint_index] else {
            continue;
        };
        report.affine_rows_considered += 1;
        let mut constant = affine.constant().clone();
        let mut coefficients = BTreeMap::<SymbolId, Real>::new();
        for (column, coefficient) in affine.coefficients().iter().enumerate() {
            if coefficient.structural_facts().sign == Some(RealSign::Zero) {
                continue;
            }
            let symbol = analysis.problem().variables[column].symbol;
            let (target, offset) = substitutions
                .get(&symbol)
                .cloned()
                .unwrap_or((symbol, Real::zero()));
            constant += coefficient.clone() * offset;
            let entry = coefficients.entry(target).or_insert_with(Real::zero);
            *entry = entry.clone() + coefficient.clone();
        }
        let coefficients = coefficients
            .into_iter()
            .filter(|(_, coefficient)| coefficient.structural_facts().sign != Some(RealSign::Zero))
            .collect::<Vec<_>>();
        let row = EliminatedAffineRow {
            constraint_index,
            constant,
            coefficients,
        };
        classify_eliminated_affine_row(&row, constraint.kind, &mut report);
        report.rows.push(row);
    }

    report
}

/// Count the source relation's truth at a reduced constant using its raw structural sign.
/// The zero counter also includes zero residuals that violate strict positivity.
fn classify_eliminated_affine_row(
    row: &EliminatedAffineRow,
    kind: ConstraintKind,
    report: &mut EqualitySubstitutionEliminationReport,
) {
    if !row.coefficients.is_empty() {
        report.reduced_variable_rows += 1;
        return;
    }
    let Some(sign) = row.constant.structural_facts().sign else {
        report.reduced_unknown_constant_rows += 1;
        return;
    };
    report.reduced_zero_rows += usize::from(sign == RealSign::Zero);
    if kind.accepts_sign(sign) {
        report.reduced_satisfied_constant_rows += 1;
    } else {
        report.reduced_contradiction_rows += 1;
    }
}

/// Find cycles in exact equality-substitution candidates.
///
/// Substitution cycles are not inherently inconsistent, but blindly applying
/// them as a directed rewrite system can loop. SolveSpace-style substitution
/// passes therefore need this diagnostic before choosing a representative or
/// union-find strategy. This function is structural only; it does not decide
/// feasibility. If a symbol has multiple outgoing rewrites, only its last
/// supplied edge participates in this traversal.
pub fn find_equality_substitution_cycles(
    substitutions: &[EqualitySubstitution],
) -> Vec<EqualitySubstitutionCycle> {
    let edges = substitutions
        .iter()
        .map(|substitution| (substitution.left, substitution.right))
        .collect::<BTreeMap<_, _>>();
    let mut cycles = Vec::new();
    let mut globally_seen = BTreeSet::new();

    for &start in edges.keys() {
        if globally_seen.contains(&start) {
            continue;
        }
        let mut path = Vec::new();
        let mut local_index = BTreeMap::new();
        let mut current = start;
        while let Some(&next) = edges.get(&current) {
            if let Some(&cycle_start) = local_index.get(&current) {
                cycles.push(EqualitySubstitutionCycle {
                    symbols: path[cycle_start..].to_vec(),
                });
                break;
            }
            if globally_seen.contains(&current) {
                break;
            }
            local_index.insert(current, path.len());
            path.push(current);
            current = next;
        }
        globally_seen.extend(path);
    }
    cycles
}
