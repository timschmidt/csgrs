//! Exact active-set audits for solver candidates.
//!
//! Replay the candidate's signed residual at every source row. Equalities and
//! soft rows require an active flag and zero residual for certification. A
//! closed inequality binds at zero. An open inequality excludes zero and can
//! only certify an inactive, strictly feasible row. Unknown signs and replay
//! failures retain their own outcomes.

use std::collections::HashMap;

use hyperreal::{CertifiedRealSign, Real, RealSign, RealSignCertificate};

use crate::analysis::ProblemAnalysis;
use crate::certification::{CandidateCertificationConfig, normalize_residual};
use crate::direct::{
    DirectAffineSystemReport, DirectAffineSystemStatus, DirectQuadraticSolution, DirectSolveError,
    solve_direct_affine_system, solve_direct_univariate_quadratic_equalities,
};
use crate::eval::{EvalError, EvaluationContext};
use crate::model::ConstraintKind;
use crate::symbolic::SymbolId;

/// Certified relationship between one constraint and the supplied active mask.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ActiveSetRowStatus {
    /// Equality or soft row is active and certified zero.
    RequiredActiveSatisfied {
        /// Scalar sign proof for the normalized residual.
        certificate: RealSignCertificate,
    },
    /// Equality or soft row was inactive even though it participates in the
    /// active solve model.
    RequiredActiveMissing {
        /// Certified sign if residual sign was decided.
        sign: Option<RealSign>,
    },
    /// Inequality row is active and certified binding.
    ActiveBinding {
        /// Scalar sign proof for the normalized residual.
        certificate: RealSignCertificate,
    },
    /// Inequality row is inactive and certified strictly satisfied.
    InactiveStrictlySatisfied {
        /// Scalar sign proof for the normalized residual.
        certificate: RealSignCertificate,
    },
    /// Inequality row is active even though it is certified strictly satisfied.
    SuperfluousActiveInequality {
        /// Certified strict sign of the normalized residual.
        sign: RealSign,
        /// Scalar sign proof for the normalized residual.
        certificate: RealSignCertificate,
    },
    /// Inequality row is inactive even though it is certified binding.
    MissedBindingInequality {
        /// Scalar sign proof for the normalized residual.
        certificate: RealSignCertificate,
    },
    /// Constraint residual is certified violated under its row kind.
    CertifiedViolation {
        /// Certified sign of the normalized residual.
        sign: RealSign,
        /// Scalar sign proof for the normalized residual.
        certificate: RealSignCertificate,
    },
    /// Exact residual replay completed, but sign certification did not decide.
    BoundedUnknown {
        /// Precision floor used for the bounded proof attempt.
        min_precision: i32,
    },
    /// Residual evaluation failed before active-set classification.
    ReplayFailure {
        /// Original error, including missing bindings, scalar failures
        /// and unavailable traversal storage. No sign was established.
        error: EvalError,
    },
}

impl ActiveSetRowStatus {
    /// Returns true when this row's active flag is certified consistent.
    pub const fn is_consistent(&self) -> bool {
        matches!(
            self,
            Self::RequiredActiveSatisfied { .. }
                | Self::ActiveBinding { .. }
                | Self::InactiveStrictlySatisfied { .. }
        )
    }

    /// Returns true when the row is a certified mask mismatch.
    pub const fn is_mask_mismatch(&self) -> bool {
        matches!(
            self,
            Self::RequiredActiveMissing { .. }
                | Self::SuperfluousActiveInequality { .. }
                | Self::MissedBindingInequality { .. }
        )
    }

    /// Returns true when the row is a certified residual violation.
    pub const fn is_violation(&self) -> bool {
        matches!(self, Self::CertifiedViolation { .. })
    }

    /// Returns true when exact replay could not decide the row.
    pub const fn is_unknown(&self) -> bool {
        matches!(self, Self::BoundedUnknown { .. })
    }
}

/// Active-set audit row for one source constraint.
#[derive(Clone, Debug, PartialEq)]
pub struct ActiveSetAuditRow {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Constraint name copied for diagnostics.
    pub name: Box<str>,
    /// Constraint kind used to normalize the residual.
    pub kind: ConstraintKind,
    /// Active flag supplied by the caller/problem.
    pub active: bool,
    /// Exact signed residual after inequality normalization.
    pub signed_residual: Option<Real>,
    /// Certified row status.
    pub status: ActiveSetRowStatus,
}

/// Exact audit report for a candidate active set.
#[derive(Clone, Debug, PartialEq)]
pub struct ActiveSetAuditReport {
    /// One row per source constraint, including inactive constraints.
    pub rows: Vec<ActiveSetAuditRow>,
    /// Rows whose active flag and residual status are certified consistent.
    pub consistent_rows: usize,
    /// Rows whose active flag is certified inconsistent.
    pub mask_mismatch_rows: usize,
    /// Rows whose residual is certified violated.
    pub violation_rows: usize,
    /// Rows whose sign could not be certified.
    pub unknown_rows: usize,
    /// Rows that failed during exact residual replay.
    pub replay_failure_rows: usize,
}

/// Exact active-set update action for one row.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ActiveSetUpdateAction {
    /// The current active flag is certified appropriate.
    Keep,
    /// The next proposal should mark this row active.
    Activate,
    /// The next proposal should mark this inequality row inactive.
    Deactivate,
    /// The candidate is infeasible for this row, so active-set mutation is not
    /// a proof-producing fix.
    RejectCandidate,
    /// Exact replay could not decide the row.
    Unknown,
    /// Residual evaluation failed before update classification.
    ReplayFailure,
}

/// Proposed active-state update for one constraint row.
#[derive(Clone, Debug, PartialEq)]
pub struct ActiveSetUpdateRow {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Constraint name copied for diagnostics.
    pub name: Box<str>,
    /// Constraint kind used by the audit.
    pub kind: ConstraintKind,
    /// Active flag supplied by the current model.
    pub current_active: bool,
    /// Proposed active flag when the policy can safely choose one.
    pub proposed_active: Option<bool>,
    /// Exact update action.
    pub action: ActiveSetUpdateAction,
    /// Source audit status that justified the action.
    pub audit_status: ActiveSetRowStatus,
}

/// Exact active-set update proposal.
#[derive(Clone, Debug, PartialEq)]
pub struct ActiveSetUpdateReport {
    /// Full audit that the proposal consumed.
    pub audit: ActiveSetAuditReport,
    /// One proposed update per source constraint.
    pub rows: Vec<ActiveSetUpdateRow>,
    /// Complete proposed mask when every row received a definite, non-rejecting decision.
    pub proposed_active_mask: Option<Vec<bool>>,
    /// Number of rows proposed for activation.
    pub activate_rows: usize,
    /// Number of rows proposed for deactivation.
    pub deactivate_rows: usize,
    /// Number of rows whose current flag is retained.
    pub keep_rows: usize,
    /// Number of rows proving candidate infeasibility.
    pub rejected_rows: usize,
    /// Number of rows with undecided sign evidence.
    pub unknown_rows: usize,
    /// Number of rows with replay failures.
    pub replay_failure_rows: usize,
}

/// Final status for an exact active-set update loop.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ActiveSetLoopStatus {
    /// The mask is a fixed point of the update policy, including the empty mask.
    Stable,
    /// A row certified the candidate infeasible.
    RejectedCandidate,
    /// Exact replay left at least one row undecided.
    Unknown,
    /// Residual evaluation failed for at least one row.
    ReplayFailure,
    /// The loop used the configured iteration budget before stabilizing.
    IterationLimit,
    /// The supplied initial mask did not match the constraint count.
    InvalidInitialMask,
}

/// Configuration for exact active-set update loops.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ActiveSetLoopConfig {
    /// Candidate-certification controls used by each exact replay.
    pub certification: CandidateCertificationConfig,
    /// Maximum number of exact audit/update iterations.
    pub max_iterations: usize,
}

impl Default for ActiveSetLoopConfig {
    /// Allow eight mask updates using the default sign-certification controls.
    fn default() -> Self {
        Self {
            certification: CandidateCertificationConfig::default(),
            max_iterations: 8,
        }
    }
}

/// One exact active-set loop iteration.
#[derive(Clone, Debug, PartialEq)]
pub struct ActiveSetLoopIteration {
    /// Iteration index.
    pub iteration: usize,
    /// Mask audited at the beginning of this iteration.
    pub input_mask: Vec<bool>,
    /// Exact update proposal emitted for the input mask.
    pub update: ActiveSetUpdateReport,
}

/// Exact active-set loop report.
#[derive(Clone, Debug, PartialEq)]
pub struct ActiveSetLoopReport {
    /// Final loop status.
    pub status: ActiveSetLoopStatus,
    /// Iteration reports, each backed by exact residual replay.
    pub iterations: Vec<ActiveSetLoopIteration>,
    /// Final stable or last proposed active mask, when available.
    pub final_mask: Option<Vec<bool>>,
}

/// Status for exact affine candidate regeneration from an active mask.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ActiveSetAffineRegenerationStatus {
    /// The active affine equality system solved and the regenerated candidate
    /// is certified consistent with the supplied mask.
    Certified,
    /// The supplied active mask did not match the source constraint count.
    InvalidActiveMask,
    /// Exact direct affine solving could not produce a complete candidate.
    DirectSolveFailed,
    /// Replay found a violated row or a mask inconsistent with the candidate.
    RejectedCandidate,
    /// Exact replay left at least one row undecided.
    Unknown,
    /// Exact replay hit an evaluation failure.
    ReplayFailure,
}

/// Exact affine candidate regeneration report.
///
/// Solve the supplied active affine equality subsystem and audit the resulting
/// bindings against all original constraints, including inactive inequalities.
/// The report retains the direct solver's failure or its candidate and row audit.
#[derive(Clone, Debug)]
pub struct ActiveSetAffineRegenerationReport {
    /// Final regeneration status.
    pub status: ActiveSetAffineRegenerationStatus,
    /// Active mask supplied by the caller.
    pub active_mask: Vec<bool>,
    /// Exact direct affine solve report for the masked problem, when the mask
    /// shape was valid.
    pub direct_solve: Option<DirectAffineSystemReport>,
    /// Regenerated exact candidate bindings, when direct solving succeeded.
    pub candidate: Option<EvaluationContext>,
    /// Exact active-mask audit for the regenerated candidate, when available.
    pub audit: Option<ActiveSetAuditReport>,
}

/// Configuration for exact nonlinear active-set candidate regeneration.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ActiveSetQuadraticRegenerationConfig {
    /// Candidate-certification controls used by exact active-mask audits.
    pub certification: CandidateCertificationConfig,
    /// Hard bound on Cartesian products of independent quadratic roots.
    pub max_candidates: usize,
}

impl Default for ActiveSetQuadraticRegenerationConfig {
    /// Allow up to 32 complete root assignments with default sign certification.
    fn default() -> Self {
        Self {
            certification: CandidateCertificationConfig::default(),
            max_candidates: 32,
        }
    }
}

/// Final status for exact nonlinear active-set candidate regeneration.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ActiveSetQuadraticRegenerationStatus {
    /// At least one generated candidate is certified consistent with the
    /// supplied active mask.
    Certified,
    /// The supplied active mask did not match the source constraint count.
    InvalidActiveMask,
    /// Direct quadratic solving failed before candidates could be generated.
    DirectSolveFailed,
    /// Direct extraction found no applicable active quadratic equality.
    NoCandidates,
    /// An active quadratic equality has no real root.
    NoRealRoots {
        /// First source row for which direct extraction proved the root set empty.
        constraint_index: usize,
    },
    /// The root product fits the count limit but candidate report storage could not be reserved.
    CandidateStorageUnavailable,
    /// Root combinations exceeded the configured exact enumeration budget.
    CandidateLimitExceeded,
    /// Every generated candidate had a certified residual violation or mask
    /// mismatch.
    RejectedCandidate,
    /// At least one generated candidate reached exact replay but left a row
    /// undecided, and none certified.
    Unknown,
    /// At least one generated candidate hit an evaluation failure, and
    /// none certified.
    ReplayFailure,
}

/// Status for one regenerated nonlinear active-set candidate.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ActiveSetQuadraticCandidateStatus {
    /// Exact replay certified this candidate and active mask.
    Certified,
    /// Exact replay found a residual violation or active-mask mismatch.
    Rejected,
    /// Exact replay did not decide at least one row.
    Unknown,
    /// Residual evaluation failed for at least one row.
    ReplayFailure,
}

/// One root binding used by a regenerated nonlinear active-set candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct ActiveSetQuadraticRootAssignment {
    /// Source active quadratic row.
    pub constraint_index: usize,
    /// Symbol assigned by the univariate quadratic root.
    pub symbol: SymbolId,
    /// Root ordinal from the exact quadratic formula report.
    pub root_index: usize,
    /// Exact root value.
    pub value: Real,
}

/// One regenerated nonlinear active-set candidate and its exact audit.
#[derive(Clone, Debug)]
pub struct ActiveSetQuadraticCandidateReport {
    /// Exact root assignments applied to the base context.
    pub assignments: Vec<ActiveSetQuadraticRootAssignment>,
    /// Candidate context after applying assignments.
    pub candidate: EvaluationContext,
    /// Exact active-mask audit for this candidate.
    pub audit: ActiveSetAuditReport,
    /// Candidate replay status.
    pub status: ActiveSetQuadraticCandidateStatus,
}

/// Exact nonlinear active-set regeneration report for quadratic rows.
#[derive(Clone, Debug)]
pub struct ActiveSetQuadraticRegenerationReport {
    /// Final regeneration status.
    pub status: ActiveSetQuadraticRegenerationStatus,
    /// Active mask supplied by the caller.
    pub active_mask: Vec<bool>,
    /// Direct quadratic roots extracted from the masked active problem.
    pub direct_solutions: Vec<DirectQuadraticSolution>,
    /// Direct solve error, when root extraction failed.
    pub direct_error: Option<DirectSolveError>,
    /// Generated and audited candidates.
    pub candidates: Vec<ActiveSetQuadraticCandidateReport>,
}

impl ActiveSetUpdateReport {
    /// Require one proposed flag per current audit row, justified by
    /// the matching update action and source status. Two empty tables
    /// and an empty mask are complete. This checks the retained evidence
    /// without evaluating the problem again.
    pub fn has_complete_mask(&self) -> bool {
        let Some(mask) = &self.proposed_active_mask else {
            return false;
        };
        mask.len() == self.rows.len()
            && mask.len() == self.audit.rows.len()
            && self
                .rows
                .iter()
                .zip(&self.audit.rows)
                .zip(mask)
                .enumerate()
                .all(|(index, ((update, audit), &bit))| {
                    let (action, flag) = update_decision(audit);
                    audit.constraint_index == index
                        && update.constraint_index == index
                        && update.current_active == audit.active
                        && update.kind == audit.kind
                        && update.audit_status == audit.status
                        && update.action == action
                        && update.proposed_active == flag
                        && flag == Some(bit)
                })
    }
}

impl ActiveSetAuditReport {
    /// Require a nonempty audit with consistent totals and a certified
    /// status in every current row. Repeat replay after editing bindings.
    pub fn all_consistent(&self) -> bool {
        !self.rows.is_empty()
            && self.consistent_rows == self.rows.len()
            && self.mask_mismatch_rows == 0
            && self.violation_rows == 0
            && self.unknown_rows == 0
            && self.replay_failure_rows == 0
            && self.rows.iter().all(|row| row.status.is_consistent())
    }

    /// Look for a retained mask mismatch or residual violation, even
    /// after row replacement. A failed evaluation proves neither.
    pub fn has_certified_problem(&self) -> bool {
        self.rows
            .iter()
            .any(|row| row.status.is_mask_mismatch() || row.status.is_violation())
    }
}

/// Propose an exact active-set mask update from candidate replay.
///
/// At the fixed candidate, activate missing required rows and binding closed
/// inequalities. Deactivate strictly feasible inequalities. A violation, an
/// undecided sign, or a replay failure prevents publication of a complete mask.
pub fn propose_active_set_update(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    config: CandidateCertificationConfig,
) -> ActiveSetUpdateReport {
    let audit = audit_active_set(analysis, context, config);
    active_set_update_report_from_audit(audit)
}

/// Run an exact active-set update loop without mutating the source problem.
///
/// Each iteration audits a candidate active mask by exact residual replay, then
/// applies the same update policy used by [`propose_active_set_update`].
/// Certified missed bindings activate, certified superfluous inequalities
/// deactivate, and certified violations stop the loop as infeasible evidence.
/// The candidate bindings stay fixed across iterations. A stable empty mask
/// is a fixed point with no row certificates. At the iteration limit the
/// report includes the most recently proposed mask.
pub fn run_active_set_update_loop(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    initial_mask: &[bool],
    config: ActiveSetLoopConfig,
) -> ActiveSetLoopReport {
    if initial_mask.len() != analysis.problem().constraints.len() {
        return ActiveSetLoopReport {
            status: ActiveSetLoopStatus::InvalidInitialMask,
            iterations: Vec::new(),
            final_mask: None,
        };
    }

    let mut mask = initial_mask.to_vec();
    let mut iterations = Vec::new();
    for iteration in 0..config.max_iterations {
        let update = propose_active_mask_update(analysis, context, &mask, config.certification);
        let next_mask = update.proposed_active_mask.clone();
        let status = if update.rejected_rows > 0 {
            Some(ActiveSetLoopStatus::RejectedCandidate)
        } else if update.replay_failure_rows > 0 {
            Some(ActiveSetLoopStatus::ReplayFailure)
        } else if update.unknown_rows > 0 {
            Some(ActiveSetLoopStatus::Unknown)
        } else if update.audit.all_consistent() {
            Some(ActiveSetLoopStatus::Stable)
        } else {
            None
        };
        iterations.push(ActiveSetLoopIteration {
            iteration,
            input_mask: mask.clone(),
            update,
        });
        if let Some(status) = status {
            let final_mask = if status == ActiveSetLoopStatus::Stable {
                next_mask.or(Some(mask))
            } else {
                None
            };
            return ActiveSetLoopReport {
                status,
                iterations,
                final_mask,
            };
        }
        let Some(next_mask) = next_mask else {
            return ActiveSetLoopReport {
                status: ActiveSetLoopStatus::Unknown,
                iterations,
                final_mask: None,
            };
        };
        if next_mask == mask {
            return ActiveSetLoopReport {
                status: ActiveSetLoopStatus::Stable,
                iterations,
                final_mask: Some(mask),
            };
        }
        mask = next_mask;
    }

    ActiveSetLoopReport {
        status: ActiveSetLoopStatus::IterationLimit,
        iterations,
        final_mask: Some(mask),
    }
}

/// Regenerate an exact candidate for a supplied active mask using affine rows.
///
/// The active mask selects the equality rows used by
/// [`crate::solve_direct_affine_system`]. Non-equality active rows,
/// under/overdetermined affine systems, singular pivots, and non-affine rows
/// remain explicit direct-solve failures. When solving succeeds, the candidate
/// is audited against every source constraint under the supplied mask before it
/// can be reported as certified. Proposal mechanics remain separate from exact
/// predicate replay.
pub fn regenerate_active_set_affine_candidate(
    analysis: &ProblemAnalysis<'_>,
    active_mask: &[bool],
    config: CandidateCertificationConfig,
) -> ActiveSetAffineRegenerationReport {
    if active_mask.len() != analysis.problem().constraints.len() {
        return ActiveSetAffineRegenerationReport {
            status: ActiveSetAffineRegenerationStatus::InvalidActiveMask,
            active_mask: active_mask.to_vec(),
            direct_solve: None,
            candidate: None,
            audit: None,
        };
    }

    let mut masked_problem = analysis.problem().clone();
    for (constraint, active) in masked_problem.constraints.iter_mut().zip(active_mask) {
        constraint.active = *active;
    }
    let masked_analysis = masked_problem.analyze();
    let direct_solve = solve_direct_affine_system(&masked_analysis);
    if direct_solve.status != DirectAffineSystemStatus::Solved {
        return ActiveSetAffineRegenerationReport {
            status: ActiveSetAffineRegenerationStatus::DirectSolveFailed,
            active_mask: active_mask.to_vec(),
            direct_solve: Some(direct_solve),
            candidate: None,
            audit: None,
        };
    }

    let mut candidate = EvaluationContext::default();
    for assignment in &direct_solve.assignments {
        candidate.bind(assignment.symbol, assignment.value.clone());
    }
    let audit = audit_valid_active_mask(analysis, &candidate, active_mask, config);
    let status = if audit.violation_rows > 0 {
        ActiveSetAffineRegenerationStatus::RejectedCandidate
    } else if audit.replay_failure_rows > 0 {
        ActiveSetAffineRegenerationStatus::ReplayFailure
    } else if audit.unknown_rows > 0 {
        ActiveSetAffineRegenerationStatus::Unknown
    } else if audit.all_consistent() {
        ActiveSetAffineRegenerationStatus::Certified
    } else {
        ActiveSetAffineRegenerationStatus::RejectedCandidate
    };

    ActiveSetAffineRegenerationReport {
        status,
        active_mask: active_mask.to_vec(),
        direct_solve: Some(direct_solve),
        candidate: Some(candidate),
        audit: Some(audit),
    }
}

/// Regenerate exact nonlinear candidates from active univariate quadratics.
///
/// Extract the active univariate equalities with
/// [`crate::solve_direct_univariate_quadratic_equalities`]. A proved empty root
/// set rules out any joint solution. Otherwise use one generator per symbol,
/// choosing the row with the fewest roots and breaking ties by source order.
/// The report retains every extracted row and its roots.
///
/// Enumerate symbols in first-occurrence order, varying the last symbol fastest.
/// Each assignment replaces that symbol's base binding in a fresh candidate.
/// Replay every source row against the supplied mask before certifying a candidate.
/// `max_candidates` bounds the number of complete assignments before replay.
pub fn regenerate_active_set_quadratic_candidates(
    analysis: &ProblemAnalysis<'_>,
    base_context: &EvaluationContext,
    active_mask: &[bool],
    config: ActiveSetQuadraticRegenerationConfig,
) -> ActiveSetQuadraticRegenerationReport {
    if active_mask.len() != analysis.problem().constraints.len() {
        return ActiveSetQuadraticRegenerationReport {
            status: ActiveSetQuadraticRegenerationStatus::InvalidActiveMask,
            active_mask: active_mask.to_vec(),
            direct_solutions: Vec::new(),
            direct_error: None,
            candidates: Vec::new(),
        };
    }

    let mut masked_problem = analysis.problem().clone();
    for (constraint, active) in masked_problem.constraints.iter_mut().zip(active_mask) {
        constraint.active = *active;
    }
    let masked_analysis = masked_problem.analyze();
    let direct_solutions = match solve_direct_univariate_quadratic_equalities(&masked_analysis) {
        Ok(solutions) => solutions,
        Err(error) => {
            return ActiveSetQuadraticRegenerationReport {
                status: ActiveSetQuadraticRegenerationStatus::DirectSolveFailed,
                active_mask: active_mask.to_vec(),
                direct_solutions: Vec::new(),
                direct_error: Some(error),
                candidates: Vec::new(),
            };
        }
    };
    let mut report = ActiveSetQuadraticRegenerationReport {
        status: ActiveSetQuadraticRegenerationStatus::NoCandidates,
        active_mask: active_mask.to_vec(),
        direct_solutions,
        direct_error: None,
        candidates: Vec::new(),
    };
    if report.direct_solutions.is_empty() {
        return report;
    }

    let mut generators: Vec<&DirectQuadraticSolution> = Vec::new();
    let mut positions: HashMap<SymbolId, usize> = HashMap::new();
    for solution in &report.direct_solutions {
        if solution.roots.is_empty() {
            report.status = ActiveSetQuadraticRegenerationStatus::NoRealRoots {
                constraint_index: solution.constraint_index,
            };
            return report;
        }
        if let Some(&position) = positions.get(&solution.symbol) {
            if solution.roots.len() < generators[position].roots.len() {
                generators[position] = solution;
            }
        } else {
            positions.insert(solution.symbol, generators.len());
            generators.push(solution);
        }
    }
    let product = generators.iter().try_fold(1usize, |count, solution| {
        count.checked_mul(solution.roots.len())
    });
    let Some(count) = product.filter(|&count| count <= config.max_candidates) else {
        report.status = ActiveSetQuadraticRegenerationStatus::CandidateLimitExceeded;
        return report;
    };
    let candidates = &mut report.candidates;
    if candidates.try_reserve_exact(count).is_err() {
        report.status = ActiveSetQuadraticRegenerationStatus::CandidateStorageUnavailable;
        return report;
    }
    for ordinal in 0..count {
        let mut candidate = base_context.clone();
        let mut assignments = Vec::with_capacity(generators.len());
        let mut stride = count;
        for generator in &generators {
            stride /= generator.roots.len();
            let root_index = (ordinal / stride) % generator.roots.len();
            let value = &generator.roots[root_index];
            candidate.bind(generator.symbol, value.clone());
            assignments.push(ActiveSetQuadraticRootAssignment {
                constraint_index: generator.constraint_index,
                symbol: generator.symbol,
                root_index,
                value: value.clone(),
            });
        }
        let audit =
            audit_valid_active_mask(analysis, &candidate, active_mask, config.certification);
        let status = if audit.all_consistent() {
            ActiveSetQuadraticCandidateStatus::Certified
        } else if audit.replay_failure_rows > 0 {
            ActiveSetQuadraticCandidateStatus::ReplayFailure
        } else if audit.unknown_rows > 0 {
            ActiveSetQuadraticCandidateStatus::Unknown
        } else {
            ActiveSetQuadraticCandidateStatus::Rejected
        };
        candidates.push(ActiveSetQuadraticCandidateReport {
            assignments,
            candidate,
            audit,
            status,
        });
    }
    report.status = if candidates
        .iter()
        .any(|candidate| candidate.status == ActiveSetQuadraticCandidateStatus::Certified)
    {
        ActiveSetQuadraticRegenerationStatus::Certified
    } else if candidates
        .iter()
        .any(|candidate| candidate.status == ActiveSetQuadraticCandidateStatus::Unknown)
    {
        ActiveSetQuadraticRegenerationStatus::Unknown
    } else if candidates
        .iter()
        .any(|candidate| candidate.status == ActiveSetQuadraticCandidateStatus::ReplayFailure)
    {
        ActiveSetQuadraticRegenerationStatus::ReplayFailure
    } else {
        ActiveSetQuadraticRegenerationStatus::RejectedCandidate
    };

    report
}

/// Audit every source constraint against its supplied active flag.
///
/// Read flags from the analyzed problem. Each row retains its source index,
/// normalized residual when available, and the evidence for its classification.
pub fn audit_active_set(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    config: CandidateCertificationConfig,
) -> ActiveSetAuditReport {
    let active_mask = analysis
        .problem()
        .constraints
        .iter()
        .map(|constraint| constraint.active)
        .collect::<Vec<_>>();
    audit_valid_active_mask(analysis, context, &active_mask, config)
}

/// An explicit mask must supply one flag for each source constraint, including inactive rows.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ActiveMaskLengthError {
    /// Number of flags passed by the caller.
    pub supplied: usize,
    /// Number of constraints in the analyzed problem.
    pub expected: usize,
}

impl std::fmt::Display for ActiveMaskLengthError {
    /// Report both input dimensions so a caller can locate an outdated mask.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "received {} active flags for {} constraints",
            self.supplied, self.expected
        )
    }
}

impl std::error::Error for ActiveMaskLengthError {}

/// Replay every constraint using caller-supplied flags in source order.
///
/// # Errors
///
/// Returns [`ActiveMaskLengthError`] before replay when the number of flags
/// differs from the number of source rows. Two empty inputs give an empty audit.
pub fn audit_active_mask(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    active_mask: &[bool],
    config: CandidateCertificationConfig,
) -> Result<ActiveSetAuditReport, ActiveMaskLengthError> {
    let expected = analysis.problem().constraints.len();
    if active_mask.len() != expected {
        return Err(ActiveMaskLengthError {
            supplied: active_mask.len(),
            expected,
        });
    }
    Ok(audit_valid_active_mask(
        analysis,
        context,
        active_mask,
        config,
    ))
}

/// Replay a mask already sized to the source table and count each outcome once.
fn audit_valid_active_mask(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    active_mask: &[bool],
    config: CandidateCertificationConfig,
) -> ActiveSetAuditReport {
    let mut rows = Vec::with_capacity(analysis.problem().constraints.len());
    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        let active = active_mask[constraint_index];
        let row = match analysis.evaluate_constraint_residual(constraint_index, context) {
            Ok(value) => {
                let signed_residual = normalize_residual(value, constraint.kind);
                let status =
                    classify_active_set_row(constraint.kind, active, &signed_residual, config);
                ActiveSetAuditRow {
                    constraint_index,
                    name: constraint.name.as_str().into(),
                    kind: constraint.kind,
                    active,
                    signed_residual: Some(signed_residual),
                    status,
                }
            }
            Err(error) => ActiveSetAuditRow {
                constraint_index,
                name: constraint.name.as_str().into(),
                kind: constraint.kind,
                active,
                signed_residual: None,
                status: ActiveSetRowStatus::ReplayFailure { error },
            },
        };
        rows.push(row);
    }

    let consistent_rows = rows.iter().filter(|row| row.status.is_consistent()).count();
    let mask_mismatch_rows = rows
        .iter()
        .filter(|row| row.status.is_mask_mismatch())
        .count();
    let violation_rows = rows.iter().filter(|row| row.status.is_violation()).count();
    let unknown_rows = rows.iter().filter(|row| row.status.is_unknown()).count();
    let replay_failure_rows = rows
        .iter()
        .filter(|row| matches!(row.status, ActiveSetRowStatus::ReplayFailure { .. }))
        .count();

    ActiveSetAuditReport {
        rows,
        consistent_rows,
        mask_mismatch_rows,
        violation_rows,
        unknown_rows,
        replay_failure_rows,
    }
}

/// Compute the next mask for a loop iteration whose input length is already validated.
fn propose_active_mask_update(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    active_mask: &[bool],
    config: CandidateCertificationConfig,
) -> ActiveSetUpdateReport {
    let audit = audit_valid_active_mask(analysis, context, active_mask, config);
    active_set_update_report_from_audit(audit)
}

/// Count the per-row actions and collect a complete proposal only if each row supplies a flag.
fn active_set_update_report_from_audit(audit: ActiveSetAuditReport) -> ActiveSetUpdateReport {
    let rows = audit
        .rows
        .iter()
        .map(active_set_update_row)
        .collect::<Vec<_>>();
    let activate_rows = rows
        .iter()
        .filter(|row| row.action == ActiveSetUpdateAction::Activate)
        .count();
    let deactivate_rows = rows
        .iter()
        .filter(|row| row.action == ActiveSetUpdateAction::Deactivate)
        .count();
    let keep_rows = rows
        .iter()
        .filter(|row| row.action == ActiveSetUpdateAction::Keep)
        .count();
    let rejected_rows = rows
        .iter()
        .filter(|row| row.action == ActiveSetUpdateAction::RejectCandidate)
        .count();
    let unknown_rows = rows
        .iter()
        .filter(|row| row.action == ActiveSetUpdateAction::Unknown)
        .count();
    let replay_failure_rows = rows
        .iter()
        .filter(|row| row.action == ActiveSetUpdateAction::ReplayFailure)
        .count();
    let proposed_active_mask = rows
        .iter()
        .map(|row| row.proposed_active)
        .collect::<Option<Vec<_>>>();

    ActiveSetUpdateReport {
        audit,
        rows,
        proposed_active_mask,
        activate_rows,
        deactivate_rows,
        keep_rows,
        rejected_rows,
        unknown_rows,
        replay_failure_rows,
    }
}

/// Select the only permitted action and next flag for a retained row.
fn update_decision(row: &ActiveSetAuditRow) -> (ActiveSetUpdateAction, Option<bool>) {
    match &row.status {
        ActiveSetRowStatus::RequiredActiveSatisfied { .. }
        | ActiveSetRowStatus::ActiveBinding { .. }
        | ActiveSetRowStatus::InactiveStrictlySatisfied { .. } => {
            (ActiveSetUpdateAction::Keep, Some(row.active))
        }
        ActiveSetRowStatus::RequiredActiveMissing { .. }
        | ActiveSetRowStatus::MissedBindingInequality { .. } => {
            (ActiveSetUpdateAction::Activate, Some(true))
        }
        ActiveSetRowStatus::SuperfluousActiveInequality { .. } => {
            (ActiveSetUpdateAction::Deactivate, Some(false))
        }
        ActiveSetRowStatus::CertifiedViolation { .. } => {
            (ActiveSetUpdateAction::RejectCandidate, None)
        }
        ActiveSetRowStatus::BoundedUnknown { .. } => (ActiveSetUpdateAction::Unknown, None),
        ActiveSetRowStatus::ReplayFailure { .. } => (ActiveSetUpdateAction::ReplayFailure, None),
    }
}

/// Translate one replay outcome into an action while retaining its source row and sign evidence.
fn active_set_update_row(row: &ActiveSetAuditRow) -> ActiveSetUpdateRow {
    let (action, proposed_active) = update_decision(row);

    ActiveSetUpdateRow {
        constraint_index: row.constraint_index,
        name: row.name.clone(),
        kind: row.kind,
        current_active: row.active,
        proposed_active,
        action,
        audit_status: row.status.clone(),
    }
}

/// Decide the normalized sign within the precision floor, then check the row kind and mask flag.
fn classify_active_set_row(
    kind: ConstraintKind,
    active: bool,
    signed_residual: &Real,
    config: CandidateCertificationConfig,
) -> ActiveSetRowStatus {
    let CertifiedRealSign::Known { sign, certificate } =
        signed_residual.certified_sign_until(config.min_precision)
    else {
        return ActiveSetRowStatus::BoundedUnknown {
            min_precision: config.min_precision,
        };
    };

    match kind {
        ConstraintKind::Equality | ConstraintKind::Soft => match (active, sign) {
            (true, RealSign::Zero) => ActiveSetRowStatus::RequiredActiveSatisfied { certificate },
            (true, RealSign::Negative | RealSign::Positive) => {
                ActiveSetRowStatus::CertifiedViolation { sign, certificate }
            }
            (false, _) => ActiveSetRowStatus::RequiredActiveMissing { sign: Some(sign) },
        },
        ConstraintKind::GreaterThan if sign == RealSign::Zero => {
            ActiveSetRowStatus::CertifiedViolation { sign, certificate }
        }
        ConstraintKind::LessOrEqual
        | ConstraintKind::GreaterOrEqual
        | ConstraintKind::GreaterThan => match (active, sign) {
            (_, RealSign::Positive) => ActiveSetRowStatus::CertifiedViolation { sign, certificate },
            (true, RealSign::Zero) => ActiveSetRowStatus::ActiveBinding { certificate },
            (false, RealSign::Zero) => ActiveSetRowStatus::MissedBindingInequality { certificate },
            (true, RealSign::Negative) => {
                ActiveSetRowStatus::SuperfluousActiveInequality { sign, certificate }
            }
            (false, RealSign::Negative) => {
                ActiveSetRowStatus::InactiveStrictlySatisfied { certificate }
            }
        },
    }
}

/// Exact fixtures for audit actions, iteration, direct generation and full-source replay.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Constraint, Problem};
    use crate::symbolic::{Expr, SymbolId};
    use proptest::prelude::*;

    /// Embed a signed fixture integer exactly in the scalar domain.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Replay an active zero upper bound and an inactive strictly feasible upper bound.
    #[test]
    fn active_set_audit_accepts_binding_and_inactive_strict_inequalities() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        let mut binding = Constraint::equality("binding inequality", x.clone());
        binding.kind = ConstraintKind::LessOrEqual;
        binding.active = true;
        problem.add_constraint(binding);
        let mut inactive = Constraint::equality("inactive strict inequality", x - Expr::int(1));
        inactive.kind = ConstraintKind::LessOrEqual;
        inactive.active = false;
        problem.add_constraint(inactive);

        let report = audit_active_set(
            &problem.analyze(),
            &crate::eval::context_from_problem(&problem),
            CandidateCertificationConfig::default(),
        );

        assert!(report.all_consistent());
        assert_eq!(report.rows.len(), 2);
        assert!(matches!(
            report.rows[0].status,
            ActiveSetRowStatus::ActiveBinding { .. }
        ));
        assert!(matches!(
            report.rows[1].status,
            ActiveSetRowStatus::InactiveStrictlySatisfied { .. }
        ));
    }

    /// Distinguish the three mask errors from a violated inequality at the same candidate.
    #[test]
    fn active_set_audit_reports_mask_mismatches_and_violations() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        let mut inactive_equality = Constraint::equality("inactive equality", x.clone());
        inactive_equality.active = false;
        problem.add_constraint(inactive_equality);
        let mut missed_binding = Constraint::equality("missed binding", x.clone());
        missed_binding.kind = ConstraintKind::GreaterOrEqual;
        missed_binding.active = false;
        problem.add_constraint(missed_binding);
        let mut superfluous = Constraint::equality("superfluous active", x.clone() - Expr::int(1));
        superfluous.kind = ConstraintKind::LessOrEqual;
        superfluous.active = true;
        problem.add_constraint(superfluous);
        let mut violation = Constraint::equality("violated inequality", x - Expr::int(1));
        violation.kind = ConstraintKind::GreaterOrEqual;
        violation.active = true;
        problem.add_constraint(violation);

        let report = audit_active_set(
            &problem.analyze(),
            &crate::eval::context_from_problem(&problem),
            CandidateCertificationConfig::default(),
        );

        assert!(report.has_certified_problem());
        assert_eq!(report.mask_mismatch_rows, 3);
        assert_eq!(report.violation_rows, 1);
        assert!(matches!(
            report.rows[0].status,
            ActiveSetRowStatus::RequiredActiveMissing { .. }
        ));
        assert!(matches!(
            report.rows[1].status,
            ActiveSetRowStatus::MissedBindingInequality { .. }
        ));
        assert!(matches!(
            report.rows[2].status,
            ActiveSetRowStatus::SuperfluousActiveInequality { .. }
        ));
        assert!(matches!(
            report.rows[3].status,
            ActiveSetRowStatus::CertifiedViolation { .. }
        ));
    }

    /// Check both mask repairs and a retained equality against the original source flags.
    #[test]
    fn active_set_update_proposes_exact_mask_repairs_without_mutation() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        let mut missed_binding = Constraint::equality("missed binding", x.clone());
        missed_binding.kind = ConstraintKind::LessOrEqual;
        missed_binding.active = false;
        problem.add_constraint(missed_binding);
        let mut superfluous = Constraint::equality("superfluous active", x.clone() - Expr::int(1));
        superfluous.kind = ConstraintKind::LessOrEqual;
        superfluous.active = true;
        problem.add_constraint(superfluous);
        let mut keep = Constraint::equality("kept equality", x);
        keep.active = true;
        problem.add_constraint(keep);

        let report = propose_active_set_update(
            &problem.analyze(),
            &crate::eval::context_from_problem(&problem),
            CandidateCertificationConfig::default(),
        );

        assert_eq!(report.activate_rows, 1);
        assert_eq!(report.deactivate_rows, 1);
        assert_eq!(report.keep_rows, 1);
        assert_eq!(report.proposed_active_mask, Some(vec![true, false, true]));
        assert!(!problem.constraints[0].active);
        assert!(problem.constraints[1].active);
    }

    /// A violated lower bound prevents any complete mask proposal.
    #[test]
    fn active_set_update_rejects_violated_candidate_instead_of_repairing() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        let mut violated = Constraint::equality("violated lower bound", x - Expr::int(1));
        violated.kind = ConstraintKind::GreaterOrEqual;
        violated.active = true;
        problem.add_constraint(violated);

        let report = propose_active_set_update(
            &problem.analyze(),
            &crate::eval::context_from_problem(&problem),
            CandidateCertificationConfig::default(),
        );

        assert_eq!(report.rejected_rows, 1);
        assert_eq!(report.proposed_active_mask, None);
        assert_eq!(
            report.rows[0].action,
            ActiveSetUpdateAction::RejectCandidate
        );
    }

    /// Repair two flags on the first iteration and certify the repaired mask on the second.
    #[test]
    fn active_set_loop_stabilizes_mask_without_mutating_problem() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        let mut binding = Constraint::equality("binding", x.clone());
        binding.kind = ConstraintKind::LessOrEqual;
        binding.active = false;
        problem.add_constraint(binding);
        let mut strict = Constraint::equality("strict", x - Expr::int(1));
        strict.kind = ConstraintKind::LessOrEqual;
        strict.active = true;
        problem.add_constraint(strict);

        let report = run_active_set_update_loop(
            &problem.analyze(),
            &crate::eval::context_from_problem(&problem),
            &[false, true],
            ActiveSetLoopConfig::default(),
        );

        assert_eq!(report.status, ActiveSetLoopStatus::Stable);
        assert_eq!(report.final_mask, Some(vec![true, false]));
        assert_eq!(report.iterations.len(), 2);
        assert!(!problem.constraints[0].active);
        assert!(problem.constraints[1].active);
    }

    /// Check that invalid dimensions and infeasibility both leave the final mask absent.
    #[test]
    fn active_set_loop_rejects_bad_masks_and_violated_candidates() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        let mut violated = Constraint::equality("violated lower bound", x - Expr::int(1));
        violated.kind = ConstraintKind::GreaterOrEqual;
        violated.active = true;
        problem.add_constraint(violated);
        let analysis = problem.analyze();
        let context = crate::eval::context_from_problem(&problem);

        let invalid =
            run_active_set_update_loop(&analysis, &context, &[], ActiveSetLoopConfig::default());
        assert_eq!(invalid.status, ActiveSetLoopStatus::InvalidInitialMask);
        assert_eq!(invalid.final_mask, None);

        let rejected = run_active_set_update_loop(
            &analysis,
            &context,
            &[true],
            ActiveSetLoopConfig::default(),
        );
        assert_eq!(rejected.status, ActiveSetLoopStatus::RejectedCandidate);
        assert_eq!(rejected.final_mask, None);
    }

    /// Recover (3, 2) from a sum and difference, then replay the inactive upper bound.
    #[test]
    fn affine_regeneration_solves_masked_active_equalities_and_audits_candidate() {
        let x = Expr::symbol(SymbolId(0), "x");
        let y = Expr::symbol(SymbolId(1), "y");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_variable("y", real(0));
        problem.add_constraint(Constraint::equality(
            "sum",
            x.clone() + y.clone() - Expr::int(5),
        ));
        problem.add_constraint(Constraint::equality(
            "difference",
            x.clone() - y.clone() - Expr::int(1),
        ));
        let mut upper = Constraint::equality("x at most four", x - Expr::int(4));
        upper.kind = ConstraintKind::LessOrEqual;
        upper.active = false;
        problem.add_constraint(upper);
        let analysis = problem.analyze();

        let report = regenerate_active_set_affine_candidate(
            &analysis,
            &[true, true, false],
            CandidateCertificationConfig::default(),
        );

        assert_eq!(report.status, ActiveSetAffineRegenerationStatus::Certified);
        assert!(report.direct_solve.as_ref().unwrap().solved());
        let candidate = report.candidate.as_ref().unwrap();
        assert_eq!(candidate.bindings().get(&SymbolId(0)), Some(&real(3)));
        assert_eq!(candidate.bindings().get(&SymbolId(1)), Some(&real(2)));
        assert!(report.audit.as_ref().unwrap().all_consistent());
    }

    /// Distinguish invalid mask length from a direct solve blocked by an active inequality.
    #[test]
    fn affine_regeneration_reports_bad_masks_and_non_affine_active_sets() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_constraint(Constraint::equality("linear", x.clone() - Expr::int(1)));
        let mut inequality = Constraint::equality("bound", x - Expr::int(2));
        inequality.kind = ConstraintKind::LessOrEqual;
        problem.add_constraint(inequality);
        let analysis = problem.analyze();

        let invalid = regenerate_active_set_affine_candidate(
            &analysis,
            &[true],
            CandidateCertificationConfig::default(),
        );
        assert_eq!(
            invalid.status,
            ActiveSetAffineRegenerationStatus::InvalidActiveMask
        );

        let failed = regenerate_active_set_affine_candidate(
            &analysis,
            &[true, true],
            CandidateCertificationConfig::default(),
        );
        assert_eq!(
            failed.status,
            ActiveSetAffineRegenerationStatus::DirectSolveFailed
        );
        assert!(matches!(
            failed.direct_solve.unwrap().status,
            DirectAffineSystemStatus::NonEqualityRow {
                constraint_index: 1
            }
        ));
    }

    /// Check that a nonnegative inequality accepts +2 and rejects −2 for the same quadratic.
    #[test]
    fn quadratic_regeneration_enumerates_roots_and_audits_active_mask() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_constraint(Constraint::equality(
            "quadratic roots",
            x.clone() * x.clone() - Expr::int(4),
        ));
        let mut nonnegative = Constraint::equality("x nonnegative", x);
        nonnegative.kind = ConstraintKind::GreaterOrEqual;
        nonnegative.active = false;
        problem.add_constraint(nonnegative);
        let analysis = problem.analyze();

        let report = regenerate_active_set_quadratic_candidates(
            &analysis,
            &EvaluationContext::default(),
            &[true, false],
            ActiveSetQuadraticRegenerationConfig::default(),
        );

        assert_eq!(
            report.status,
            ActiveSetQuadraticRegenerationStatus::Certified
        );
        assert_eq!(report.candidates.len(), 2);
        assert_eq!(
            report
                .candidates
                .iter()
                .filter(|candidate| candidate.status == ActiveSetQuadraticCandidateStatus::Certified)
                .count(),
            1
        );
        assert!(report.candidates.iter().any(|candidate| {
            candidate.status == ActiveSetQuadraticCandidateStatus::Certified
                && candidate.candidate.bindings().get(&SymbolId(0)) == Some(&real(2))
        }));
        assert!(report.candidates.iter().any(|candidate| {
            candidate.status == ActiveSetQuadraticCandidateStatus::Rejected
                && candidate.candidate.bindings().get(&SymbolId(0)) == Some(&real(-2))
        }));
    }

    /// Exercise the mask, empty-real-root and product-limit exits before candidate replay.
    #[test]
    fn quadratic_regeneration_reports_invalid_masks_no_roots_and_limits() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_constraint(Constraint::equality(
            "no real roots",
            x.clone() * x.clone() + Expr::int(1),
        ));
        let analysis = problem.analyze();

        let invalid = regenerate_active_set_quadratic_candidates(
            &analysis,
            &EvaluationContext::default(),
            &[],
            ActiveSetQuadraticRegenerationConfig::default(),
        );
        assert_eq!(
            invalid.status,
            ActiveSetQuadraticRegenerationStatus::InvalidActiveMask
        );

        let no_roots = regenerate_active_set_quadratic_candidates(
            &analysis,
            &EvaluationContext::default(),
            &[true],
            ActiveSetQuadraticRegenerationConfig::default(),
        );
        assert_eq!(
            no_roots.status,
            ActiveSetQuadraticRegenerationStatus::NoRealRoots {
                constraint_index: 0
            }
        );

        let mut two_quadratics = Problem::default();
        let x = Expr::symbol(SymbolId(0), "x");
        let y = Expr::symbol(SymbolId(1), "y");
        two_quadratics.add_variable("x", real(0));
        two_quadratics.add_variable("y", real(0));
        two_quadratics.add_constraint(Constraint::equality(
            "x roots",
            x.clone() * x - Expr::int(1),
        ));
        two_quadratics.add_constraint(Constraint::equality(
            "y roots",
            y.clone() * y - Expr::int(4),
        ));
        let analysis = two_quadratics.analyze();
        let limited = regenerate_active_set_quadratic_candidates(
            &analysis,
            &EvaluationContext::default(),
            &[true, true],
            ActiveSetQuadraticRegenerationConfig {
                max_candidates: 3,
                ..ActiveSetQuadraticRegenerationConfig::default()
            },
        );
        assert_eq!(
            limited.status,
            ActiveSetQuadraticRegenerationStatus::CandidateLimitExceeded
        );
    }

    proptest::proptest! {
        /// Compare each mask decision with the independent ordering of the generated integer.
        #[test]
        fn generated_less_equal_active_masks_follow_exact_sign(
            residual in -64_i16..=64,
            active in proptest::bool::ANY,
        ) {
            let residual = i64::from(residual);
            let mut problem = Problem::default();
            problem.add_variable("x", real(0));
            let mut constraint = Constraint::equality("generated inequality", Expr::int(residual));
            constraint.kind = ConstraintKind::LessOrEqual;
            constraint.active = active;
            problem.add_constraint(constraint);

            let report = audit_active_set(
                &problem.analyze(),
                &crate::eval::context_from_problem(&problem),
                CandidateCertificationConfig::default(),
            );

            let status = &report.rows[0].status;
            match (active, residual.cmp(&0)) {
                (_, std::cmp::Ordering::Greater) => {
                    assert!(matches!(status, ActiveSetRowStatus::CertifiedViolation { .. }));
                }
                (true, std::cmp::Ordering::Equal) => {
                    assert!(matches!(status, ActiveSetRowStatus::ActiveBinding { .. }));
                }
                (false, std::cmp::Ordering::Equal) => {
                    assert!(matches!(status, ActiveSetRowStatus::MissedBindingInequality { .. }));
                }
                (true, std::cmp::Ordering::Less) => {
                    assert!(matches!(status, ActiveSetRowStatus::SuperfluousActiveInequality { .. }));
                }
                (false, std::cmp::Ordering::Less) => {
                    assert!(matches!(status, ActiveSetRowStatus::InactiveStrictlySatisfied { .. }));
                }
            }
        }

        /// Replay two independent generated integer assignments through the affine solve and mask audit.
        #[test]
        fn generated_affine_regeneration_solves_two_variable_systems(
            x_value in -32_i16..=32,
            y_value in -32_i16..=32,
        ) {
            let x_value = i64::from(x_value);
            let y_value = i64::from(y_value);
            let x = Expr::symbol(SymbolId(0), "x");
            let y = Expr::symbol(SymbolId(1), "y");
            let mut problem = Problem::default();
            problem.add_variable("x", real(0));
            problem.add_variable("y", real(0));
            problem.add_constraint(Constraint::equality(
                "x row",
                x - Expr::int(x_value),
            ));
            problem.add_constraint(Constraint::equality(
                "y row",
                y - Expr::int(y_value),
            ));
            let analysis = problem.analyze();

            let report = regenerate_active_set_affine_candidate(
                &analysis,
                &[true, true],
                CandidateCertificationConfig::default(),
            );

            prop_assert_eq!(report.status, ActiveSetAffineRegenerationStatus::Certified);
            let candidate = report.candidate.as_ref().unwrap();
            prop_assert_eq!(candidate.bindings().get(&SymbolId(0)), Some(&real(x_value)));
            prop_assert_eq!(candidate.bindings().get(&SymbolId(1)), Some(&real(y_value)));
            prop_assert!(report.audit.as_ref().unwrap().all_consistent());
        }

        /// Replay opposite nonzero integer roots and verify which one satisfies the inactive bound.
        #[test]
        fn generated_quadratic_regeneration_selects_nonnegative_root(
            root in 1_i16..=32,
        ) {
            let root = i64::from(root);
            let x = Expr::symbol(SymbolId(0), "x");
            let mut problem = Problem::default();
            problem.add_variable("x", real(0));
            problem.add_constraint(Constraint::equality(
                "generated quadratic roots",
                x.clone() * x.clone() - Expr::int(root * root),
            ));
            let mut nonnegative = Constraint::equality("generated nonnegative", x);
            nonnegative.kind = ConstraintKind::GreaterOrEqual;
            nonnegative.active = false;
            problem.add_constraint(nonnegative);
            let analysis = problem.analyze();

            let report = regenerate_active_set_quadratic_candidates(
                &analysis,
                &EvaluationContext::default(),
                &[true, false],
                ActiveSetQuadraticRegenerationConfig::default(),
            );

            prop_assert_eq!(report.status, ActiveSetQuadraticRegenerationStatus::Certified);
            let has_certified_root = report.candidates.iter().any(|candidate| {
                candidate.status == ActiveSetQuadraticCandidateStatus::Certified
                    && candidate.candidate.bindings().get(&SymbolId(0)) == Some(&real(root))
            });
            let has_rejected_root = report.candidates.iter().any(|candidate| {
                candidate.status == ActiveSetQuadraticCandidateStatus::Rejected
                    && candidate.candidate.bindings().get(&SymbolId(0)) == Some(&real(-root))
            });
            prop_assert!(has_certified_root);
            prop_assert!(has_rejected_root);
        }
    }
}
