//! Exact candidate replay and certification for solver results.
//!
//! Replay active residuals at the supplied bindings in source order. Equality
//! and soft rows require zero. Inequalities use a normalized sign convention
//! in which negative points into the allowed half-line. Optional ball replay
//! can qualify an entire residual range. Only exact or filtered decisions
//! contribute to the counts of proved satisfaction and violation.

use hyperlimit::{Certainty, PredicatePolicy, Sign, classify_ball_sign};
use hyperreal::{CertifiedRealSign, Real, RealSign, RealSignCertificate};

use crate::analysis::{AnalysisStorage, ProblemAnalysis};
use crate::diagnostics::ProposalEngineKind;
use crate::eval::{EvalError, EvaluationContext};
use crate::model::ConstraintKind;
use std::collections::TryReserveError;
use std::convert::Infallible;

/// Certification policy for replaying one candidate solution.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CandidateCertificationConfig {
    /// Lowest binary precision allowed for bounded exact-real sign refinement.
    ///
    /// This is not a tolerance. It is the explicit refinement floor passed to
    /// `Real::certified_sign_until` when structural facts alone do not decide a
    /// residual sign.
    pub min_precision: i32,
}

impl Default for CandidateCertificationConfig {
    /// Use the common predicate refinement floor, currently −512.
    fn default() -> Self {
        Self {
            min_precision: PredicatePolicy::MAX_REFINEMENT_PRECISION,
        }
    }
}

/// Per-row certification status for a candidate solution.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CertifiedCandidateStatus {
    /// An equality or soft row was proved exactly zero.
    CertifiedZero {
        /// Scalar proof source.
        certificate: RealSignCertificate,
    },
    /// An inequality row was proved satisfied.
    CertifiedSatisfiedInequality {
        /// Scalar proof source for the signed residual.
        certificate: RealSignCertificate,
    },
    /// A row was proved violated.
    CertifiedViolation {
        /// Proven sign of the signed residual after row-kind normalization.
        sign: RealSign,
        /// Scalar proof source.
        certificate: RealSignCertificate,
    },
    /// Exact replay completed, but bounded sign certification did not decide.
    BoundedUnknown {
        /// Precision floor used for the bounded proof attempt.
        min_precision: i32,
    },
    /// Hyperlimit returned a uniform sign for the residual ball under the selected policy.
    /// An approximate receipt counts as unresolved in the certification summary.
    BallSign {
        /// Sign returned for the ball, qualified by the accompanying certainty.
        sign: RealSign,
        /// Certainty supplied by the Hyperlimit predicate cascade.
        certainty: Certainty,
        /// Whether that sign satisfies this row's constraint kind.
        satisfied: bool,
    },
    /// The endpoint signs differed under the replay policy. Even a
    /// certified difference supplies no single sign for the whole ball.
    MixedBallSigns {
        /// Qualification of the endpoint comparisons, independent of the point proof.
        certainty: Certainty,
    },
    /// A required radius or endpoint comparison did not decide.
    BallUnknown(
        /// Original refinement need and filter stage from Hyperlimit.
        hyperlimit::PredicateRefinement,
    ),
    /// The residual radius was proved negative.
    InvalidBallRadius,
    /// Residual evaluation failed before a scalar sign proof could be asked.
    ReplayFailure {
        /// Original error, including missing bindings, scalar failures
        /// and unavailable traversal storage. No sign was established.
        error: EvalError,
    },
    /// The caller supplied a numerical method without replaying this row.
    /// This counts as unknown even when the method used an exact seed.
    LossyAdapterOnly {
        /// Selected method. [`ProposalEngineKind::precision`] describes
        /// its numerical boundary. No step or convergence is implied.
        engine: ProposalEngineKind,
    },
}

impl CertifiedCandidateStatus {
    /// Whether this status records exact or filtered satisfaction. The enclosing
    /// report also checks the retained center, relation and any explicit sign.
    /// Approximate ball receipts remain available but do not certify a row.
    pub const fn is_certified_satisfied(&self) -> bool {
        matches!(
            self,
            Self::CertifiedZero { .. }
                | Self::CertifiedSatisfiedInequality { .. }
                | Self::BallSign {
                    certainty: Certainty::Exact | Certainty::Filtered,
                    satisfied: true,
                    ..
                }
        )
    }

    /// Whether this status records exact or filtered violation. The enclosing
    /// report also checks the retained center, relation and any explicit sign.
    pub const fn is_certified_violation(&self) -> bool {
        matches!(
            self,
            Self::CertifiedViolation { .. }
                | Self::BallSign {
                    certainty: Certainty::Exact | Certainty::Filtered,
                    satisfied: false,
                    ..
                }
        )
    }

    /// Returns whether this row remains explicitly uncertain.
    pub const fn is_unknown(&self) -> bool {
        matches!(
            self,
            Self::BoundedUnknown { .. }
                | Self::MixedBallSigns { .. }
                | Self::BallUnknown(_)
                | Self::LossyAdapterOnly { .. }
                | Self::BallSign {
                    certainty: Certainty::Approximate,
                    ..
                }
        )
    }

    /// A failure to evaluate the residual or validate its ball radius
    /// precludes a decision. Inspect the variant for the cause.
    pub const fn is_replay_failure(&self) -> bool {
        matches!(self, Self::ReplayFailure { .. } | Self::InvalidBallRadius)
    }

    /// Returns whether this row has only numerical adapter evidence.
    pub const fn is_lossy_adapter_only(&self) -> bool {
        matches!(self, Self::LossyAdapterOnly { .. })
    }
}

/// Certification result for one active residual row.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedCandidateRow {
    /// Source constraint index in the original problem.
    pub constraint_index: usize,
    /// Constraint name copied for diagnostics.
    pub name: Box<str>,
    /// Constraint kind used to interpret the residual.
    pub kind: ConstraintKind,
    /// Exact residual after negating lower bounds. Point and ball proofs retain
    /// this center. Evaluation failures and proposal-only rows have no center.
    pub signed_residual: Option<Real>,
    /// Certification status.
    pub status: CertifiedCandidateStatus,
}

impl CertifiedCandidateRow {
    /// Read a point or ball verdict only when the retained evidence agrees with the
    /// relation. Missing centers and contradictory receipts establish neither outcome.
    /// This checks the shape of the evidence without repeating a scalar sign decision.
    pub(crate) fn certified_satisfaction(&self) -> Option<bool> {
        use CertifiedCandidateStatus as Status;
        use ConstraintKind::{Equality, GreaterOrEqual, GreaterThan, LessOrEqual, Soft};

        self.signed_residual.as_ref()?;
        match (self.kind, &self.status) {
            (Equality | Soft, Status::CertifiedZero { .. }) => Some(true),
            (
                LessOrEqual | GreaterOrEqual | GreaterThan,
                Status::CertifiedSatisfiedInequality { .. },
            ) => Some(true),
            (kind, Status::CertifiedViolation { sign, .. }) => {
                (!accepts_normalized_sign(kind, *sign)).then_some(false)
            }
            (
                kind,
                Status::BallSign {
                    sign,
                    certainty: Certainty::Exact | Certainty::Filtered,
                    satisfied,
                },
            ) => (*satisfied == accepts_normalized_sign(kind, *sign)).then_some(*satisfied),
            _ => None,
        }
    }
}

/// Replay of active rows in source order, with counts derived from their statuses.
///
/// Counters summarize the original replay. Queries inspect the current row
/// statuses in linear time at worst. A proof requires a retained residual, a
/// compatible relation and agreement with any sign in the status. Queries
/// cannot detect a changed expression, revalidate a supplied proof or recover
/// a missing constraint. Replay the candidate again after editing the problem
/// or its bindings.
#[derive(Clone, Debug, PartialEq)]
pub struct CandidateCertificationReport {
    /// Per-active-row certification results.
    pub rows: Vec<CertifiedCandidateRow>,
    /// Count of rows proved satisfied.
    pub certified_satisfied_rows: usize,
    /// Count of rows proved violated.
    pub certified_violation_rows: usize,
    /// Count of unresolved rows, including mixed or approximate ball signs and proposals.
    pub bounded_unknown_rows: usize,
    /// Count of rows carrying only lossy proposal-adapter evidence.
    pub lossy_adapter_only_rows: usize,
    /// Count of expression evaluation failures and invalid ball radii.
    pub replay_failure_rows: usize,
}

/// Exact residual ball enclosure for one active row.
#[derive(Clone, Debug, PartialEq)]
pub struct CandidateResidualBall {
    /// Active-row ordinal in the certification report, not source constraint id.
    pub active_row: usize,
    /// Exact nonnegative radius around the replayed residual center.
    pub radius: Real,
}

/// A requested residual ball has no corresponding active row in this replay.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ResidualBallIndexError {
    /// Position of the first invalid selector in the supplied ball slice.
    pub ball_index: usize,
    /// Requested zero-based ordinal among active rows.
    pub active_row: usize,
    /// Number of active rows available in the analyzed problem.
    pub active_row_count: usize,
}

impl std::fmt::Display for ResidualBallIndexError {
    /// Identify the selector and the active-row table it indexed.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "residual ball {} selects active row {} in a replay with {} active rows",
            self.ball_index, self.active_row, self.active_row_count
        )
    }
}

impl std::error::Error for ResidualBallIndexError {}

impl CandidateCertificationReport {
    /// Require a nonempty replay with a proof in every current row and
    /// consistent satisfaction, violation, uncertainty and failure counts.
    pub fn all_satisfied(&self) -> bool {
        !self.rows.is_empty()
            && self.satisfaction_counts_match()
            && self
                .rows
                .iter()
                .all(|row| row.certified_satisfaction() == Some(true))
    }

    /// Compare totals with the current row count, including an empty replay.
    /// Each consumer must also check the proofs while visiting its rows.
    pub(crate) fn satisfaction_counts_match(&self) -> bool {
        self.certified_satisfied_rows == self.rows.len()
            && self.certified_violation_rows == 0
            && self.bounded_unknown_rows == 0
            && self.lossy_adapter_only_rows == 0
            && self.replay_failure_rows == 0
    }

    /// A violation needs a current row with exact or filtered evidence.
    pub fn has_certified_violation(&self) -> bool {
        self.rows
            .iter()
            .any(|row| row.certified_satisfaction() == Some(false))
    }

    /// Require at least one unresolved row. Every other current row must
    /// be satisfied or unresolved. Evaluation failures and invalid radii
    /// exclude this outcome, as does a proved violation.
    pub fn has_only_uncertainty(&self) -> bool {
        let mut unresolved = false;
        for row in &self.rows {
            if row.status.is_unknown() {
                unresolved = true;
            } else if row.certified_satisfaction() != Some(true) {
                return false;
            }
        }
        unresolved
    }
}

/// Replay and certify a candidate using the default bounded sign policy.
pub fn certify_candidate(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
) -> CandidateCertificationReport {
    certify_candidate_with_config(analysis, context, CandidateCertificationConfig::default())
}

/// Replay and certify a candidate with an explicit bounded sign policy.
///
/// Each failed evaluation preserves its [`EvalError`] and source row.
/// Continue with later active constraints. A failure alone establishes
/// neither a violation nor an undecided sign. The report vector, names
/// and scalar internals can still allocate without a recoverable error.
pub fn certify_candidate_with_config(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    config: CandidateCertificationConfig,
) -> CandidateCertificationReport {
    let Ok(rows) = replay_rows::<Infallible>(analysis, context, config);
    report_from_rows(rows)
}

/// Evaluate unweighted residuals in active source order, retaining source indices and
/// expression failures. Successful evaluations keep the normalized scalar and its decision.
/// Interval proofs also check the storage for the row table and each owned name.
fn replay_rows<E: AnalysisStorage>(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    config: CandidateCertificationConfig,
) -> Result<Vec<CertifiedCandidateRow>, E> {
    let mut rows = E::table(analysis.facts().active_constraint_count)?;

    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active {
            continue;
        }
        let replayed = analysis.evaluate_constraint_residual(constraint_index, context);
        let row = match replayed {
            Ok(value) => {
                let signed = normalize_residual(value, constraint.kind);
                let status = classify_signed_residual(&signed, constraint.kind, config);
                CertifiedCandidateRow {
                    constraint_index,
                    name: E::label(&constraint.name)?.into_boxed_str(),
                    kind: constraint.kind,
                    signed_residual: Some(signed),
                    status,
                }
            }
            Err(error) => CertifiedCandidateRow {
                constraint_index,
                name: E::label(&constraint.name)?.into_boxed_str(),
                kind: constraint.kind,
                signed_residual: None,
                status: CertifiedCandidateStatus::ReplayFailure { error },
            },
        };
        rows.push(row);
    }

    Ok(rows)
}

/// Build an explicit non-certificate for a numerical proposal-only candidate.
///
/// Record the selected method on each active constraint in source order.
/// Every such row remains unknown. No iteration, projection or residual
/// evaluation is performed. Use [`certify_candidate`] to replay bindings.
pub fn report_lossy_adapter_only_candidate(
    analysis: &ProblemAnalysis<'_>,
    engine: ProposalEngineKind,
) -> CandidateCertificationReport {
    let rows = analysis
        .problem()
        .constraints
        .iter()
        .enumerate()
        .filter(|(_, constraint)| constraint.active)
        .map(|(constraint_index, constraint)| CertifiedCandidateRow {
            constraint_index,
            name: constraint.name.as_str().into(),
            kind: constraint.kind,
            signed_residual: None,
            status: CertifiedCandidateStatus::LossyAdapterOnly { engine },
        })
        .collect::<Vec<_>>();
    let lossy_adapter_only_rows = rows.len();
    CandidateCertificationReport {
        rows,
        certified_satisfied_rows: 0,
        certified_violation_rows: 0,
        bounded_unknown_rows: lossy_adapter_only_rows,
        lossy_adapter_only_rows,
        replay_failure_rows: 0,
    }
}

/// Replay a candidate and certify selected rows with exact residual balls.
///
/// Select by ordinal among active rows. An absent ordinal returns the selector's
/// input position and the active-row count. Other rows retain point replay.
/// Selected rows with a center take ball decisions in input order, so a later
/// selector for the same row replaces the earlier decision. A row without a
/// center retains its evaluation failure. Approximate ball decisions keep their
/// receipt and count as unresolved. Mixed endpoint signs and an undecided
/// comparison also count as unresolved, with distinct row statuses.
/// A proved negative radius counts as a replay failure.
///
/// ```
/// use hypersolve::{CandidateResidualBall, Constraint, EvaluationContext, Expr, PredicatePolicy,
///     Problem, ResidualBallIndexError, certify_candidate_with_residual_balls};
///
/// let mut problem = Problem::default();
/// let mut inactive = Constraint::equality("inactive", Expr::int(3));
/// inactive.active = false;
/// problem.add_constraint(inactive);
/// problem.add_constraint(Constraint::equality("balance", Expr::zero()));
/// let analysis = problem.analyze();
/// let report = certify_candidate_with_residual_balls(
///     &analysis, &EvaluationContext::default(),
///     &[CandidateResidualBall { active_row: 0, radius: 0.into() }], PredicatePolicy::STRICT,
/// )?;
/// assert_eq!(report.rows[0].constraint_index, 1);
/// assert!(report.all_satisfied());
/// # Ok::<(), ResidualBallIndexError>(())
/// ```
pub fn certify_candidate_with_residual_balls(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    balls: &[CandidateResidualBall],
    policy: PredicatePolicy,
) -> Result<CandidateCertificationReport, ResidualBallIndexError> {
    let Ok(rows) =
        replay_rows::<Infallible>(analysis, context, CandidateCertificationConfig::default());
    apply_residual_balls(rows, balls, policy)
}

/// Replay interval selectors constructed from this analysis in active row order.
/// Table or label refusal discards the entire report. Expression failures
/// remain attached to their original constraints.
pub(crate) fn replay_interval_balls(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    balls: &[CandidateResidualBall],
    policy: PredicatePolicy,
) -> Result<CandidateCertificationReport, TryReserveError> {
    let rows =
        replay_rows::<TryReserveError>(analysis, context, CandidateCertificationConfig::default())?;
    Ok(apply_residual_balls(rows, balls, policy)
        .expect("interval selectors use the same active constraint traversal"))
}

/// Replace point decisions in selector order and count only the final statuses.
fn apply_residual_balls(
    mut rows: Vec<CertifiedCandidateRow>,
    balls: &[CandidateResidualBall],
    policy: PredicatePolicy,
) -> Result<CandidateCertificationReport, ResidualBallIndexError> {
    let active_row_count = rows.len();
    for (ball_index, ball) in balls.iter().enumerate() {
        let row = rows
            .get_mut(ball.active_row)
            .ok_or(ResidualBallIndexError {
                ball_index,
                active_row: ball.active_row,
                active_row_count,
            })?;
        apply_residual_ball(row, &ball.radius, policy);
    }
    Ok(report_from_rows(rows))
}

/// Replace a point decision with the ball sign at its normalized center. Strict-positive
/// constraints disable the approximate terminal. All radii must pass the
/// certified domain check. Rows without a center keep their status.
pub(crate) fn apply_residual_ball(
    row: &mut CertifiedCandidateRow,
    radius: &Real,
    policy: PredicatePolicy,
) {
    let Some(center) = row.signed_residual.as_ref() else {
        return;
    };
    // A rounded zero cannot prove a violation of an open half-line.
    let ball_policy = if row.kind == ConstraintKind::GreaterThan {
        policy.certified_only()
    } else {
        policy
    };
    row.status = match classify_ball_sign(center, radius, ball_policy) {
        // Negative radius is the only domain error of this operation.
        Err(_) => CertifiedCandidateStatus::InvalidBallRadius,
        Ok(hyperlimit::PredicateOutcome::Unknown { needed, stage }) => {
            CertifiedCandidateStatus::BallUnknown(hyperlimit::PredicateRefinement { needed, stage })
        }
        Ok(hyperlimit::PredicateOutcome::Decided {
            value: None,
            certainty,
            ..
        }) => CertifiedCandidateStatus::MixedBallSigns { certainty },
        Ok(hyperlimit::PredicateOutcome::Decided {
            value: Some(sign),
            certainty,
            ..
        }) => {
            let sign = match sign {
                Sign::Zero => RealSign::Zero,
                Sign::Positive => RealSign::Positive,
                Sign::Negative => RealSign::Negative,
            };
            CertifiedCandidateStatus::BallSign {
                sign,
                certainty,
                satisfied: accepts_normalized_sign(row.kind, sign),
            }
        }
    };
}

/// Undo the sign reversal in [`normalize_residual`] before applying the raw relation.
/// Both strict and inclusive lower bounds use a negated residual.
fn accepts_normalized_sign(kind: ConstraintKind, sign: RealSign) -> bool {
    let raw = match (kind, sign) {
        (ConstraintKind::GreaterOrEqual | ConstraintKind::GreaterThan, RealSign::Negative) => {
            RealSign::Positive
        }
        (ConstraintKind::GreaterOrEqual | ConstraintKind::GreaterThan, RealSign::Positive) => {
            RealSign::Negative
        }
        _ => sign,
    };
    kind.accepts_sign(raw)
}

/// Negate a lower-bound residual so every inequality's feasible interior has negative sign.
pub(crate) fn normalize_residual(value: Real, kind: ConstraintKind) -> Real {
    match kind {
        ConstraintKind::Equality | ConstraintKind::LessOrEqual | ConstraintKind::Soft => value,
        ConstraintKind::GreaterOrEqual | ConstraintKind::GreaterThan => -value,
    }
}

/// Interpret a normalized scalar sign using the source row's open or closed boundary.
fn classify_signed_residual(
    signed: &Real,
    kind: ConstraintKind,
    config: CandidateCertificationConfig,
) -> CertifiedCandidateStatus {
    match signed.certified_sign_until(config.min_precision) {
        CertifiedRealSign::Known { sign, certificate } => match (kind, sign) {
            (ConstraintKind::Equality | ConstraintKind::Soft, RealSign::Zero) => {
                CertifiedCandidateStatus::CertifiedZero { certificate }
            }
            (
                ConstraintKind::LessOrEqual | ConstraintKind::GreaterOrEqual,
                RealSign::Negative | RealSign::Zero,
            )
            | (ConstraintKind::GreaterThan, RealSign::Negative) => {
                CertifiedCandidateStatus::CertifiedSatisfiedInequality { certificate }
            }
            (
                ConstraintKind::Equality | ConstraintKind::Soft,
                RealSign::Positive | RealSign::Negative,
            )
            | (ConstraintKind::GreaterThan, RealSign::Zero | RealSign::Positive)
            | (ConstraintKind::LessOrEqual | ConstraintKind::GreaterOrEqual, RealSign::Positive) => {
                CertifiedCandidateStatus::CertifiedViolation { sign, certificate }
            }
        },
        CertifiedRealSign::Unknown { min_precision } => {
            CertifiedCandidateStatus::BoundedUnknown { min_precision }
        }
    }
}

/// Summarize row decisions, counting proposal-only evidence in both adapter and unknown totals.
fn report_from_rows(rows: Vec<CertifiedCandidateRow>) -> CandidateCertificationReport {
    let mut report = CandidateCertificationReport {
        rows,
        certified_satisfied_rows: 0,
        certified_violation_rows: 0,
        bounded_unknown_rows: 0,
        lossy_adapter_only_rows: 0,
        replay_failure_rows: 0,
    };
    for row in &report.rows {
        report.certified_satisfied_rows += usize::from(row.status.is_certified_satisfied());
        report.certified_violation_rows += usize::from(row.status.is_certified_violation());
        report.bounded_unknown_rows += usize::from(row.status.is_unknown());
        report.lossy_adapter_only_rows += usize::from(row.status.is_lossy_adapter_only());
        report.replay_failure_rows += usize::from(row.status.is_replay_failure());
    }
    report
}

/// Refresh every counter after interval replay replaces point decisions.
/// Move the row buffer into the new summary without cloning its receipts.
pub(crate) fn recompute_report_counts(report: &mut CandidateCertificationReport) {
    *report = report_from_rows(std::mem::take(&mut report.rows));
}
