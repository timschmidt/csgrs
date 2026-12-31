//! Candidate-domain certification for residual expressions.
//!
//! Inspect active expressions for restricted operands before checking residual
//! signs. Each check identifies the source constraint and operand path. Exact
//! comparisons can certify validity or a violation. A policy-authorized
//! approximation records its decision and stage separately from proofs.
//! A domain report concerns the emitted operand conditions. Replay of the
//! complete residual still requires its symbol bindings and arithmetic.

use std::cmp::Ordering;
use std::collections::TryReserveError;

use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, compare_reals};
use hyperreal::Real;

use crate::eval::EvaluationContext;
use crate::model::{Constraint, Problem};
use crate::symbolic::{Expr, ExprEvalError, ExpressionStack, copy_diagnostic_label};

/// Mathematical-domain condition checked for one expression node.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DomainCheckKind {
    /// Denominator of `left / right` must be nonzero.
    DivisionDenominatorNonZero,
    /// Base of `base.powi(exponent)` must be nonzero when `exponent < 0`.
    NegativePowerBaseNonZero,
    /// Base of `base.powi(0)` must be nonzero because Hyperreal leaves `0^0`
    /// undefined.
    ZeroPowerBaseNonZero,
    /// Operand of `sqrt(value)` must be nonnegative.
    SqrtOperandNonNegative,
    /// Operand of `log10(value)` must be strictly positive.
    Log10OperandPositive,
    /// Operand of `ln(value)` must be strictly positive.
    LnOperandPositive,
    /// Operand of `asin(value)` must lie in the closed interval `[-1, 1]`.
    AsinOperandInClosedUnitInterval,
    /// Operand of `acos(value)` must lie in the closed interval `[-1, 1]`.
    AcosOperandInClosedUnitInterval,
    /// Operand of `acosh(value)` must be greater than or equal to `1`.
    AcoshOperandAtLeastOne,
    /// Operand of `atanh(value)` must lie in the open interval `(-1, 1)`.
    AtanhOperandInOpenUnitInterval,
}

/// The evidence from one operand occurrence. Only a successful evaluation
/// supplies a value to compare. The comparison can still be undecided.
#[derive(Clone, Debug, PartialEq)]
pub enum DomainCheckStatus {
    /// Keep the exact operand together with the decision about its domain.
    Evaluated {
        /// Value at the supplied bindings, before applying the enclosing operation.
        operand: Real,
        /// Acceptance, certainty and stage, or the original refinement request.
        outcome: PredicateOutcome<bool>,
    },
    /// No comparison ran for this occurrence. Later checks still run.
    EvaluationFailure(
        /// Original missing symbol (including its label), scalar or storage error.
        ExprEvalError,
    ),
}

impl DomainCheckStatus {
    /// Test only certified decisions, excluding both qualified outcomes
    /// and failures to obtain a decision.
    const fn proves(&self, expected: bool) -> bool {
        matches!(self, Self::Evaluated {
            outcome: PredicateOutcome::Decided {
                value, certainty: Certainty::Exact | Certainty::Filtered, ..
            }, ..
        } if *value == expected)
    }

    /// Return whether the operand is proved to satisfy the condition.
    pub const fn is_certified_valid(&self) -> bool {
        self.proves(true)
    }

    /// Return whether the operand is proved to violate the condition.
    pub const fn is_certified_invalid(&self) -> bool {
        self.proves(false)
    }

    /// Return whether the comparison requested refinement or another capability.
    pub const fn is_unknown(&self) -> bool {
        matches!(
            self,
            Self::Evaluated {
                outcome: PredicateOutcome::Unknown { .. },
                ..
            }
        )
    }

    /// Return whether the decision consumed a policy-authorized approximation.
    pub const fn is_approximate(&self) -> bool {
        matches!(
            self,
            Self::Evaluated {
                outcome: PredicateOutcome::Decided {
                    certainty: Certainty::Approximate,
                    ..
                },
                ..
            }
        )
    }
}

/// One domain check emitted while walking a residual expression.
#[derive(Clone, Debug, PartialEq)]
pub struct DomainCheck {
    /// Source constraint index in the problem.
    pub constraint_index: usize,
    /// Constraint name copied for diagnostics.
    pub constraint_name: String,
    /// Operand path from `$` using `.left`, `.right`, `.base` and `.arg`.
    pub expression_path: String,
    /// Checked domain condition.
    pub kind: DomainCheckKind,
    /// The operand and comparison receipt, or the reason evaluation failed.
    pub status: DomainCheckStatus,
}

/// Report for candidate-domain checks over active residual rows.
///
/// Counters summarize the original preflight. Queries inspect the current
/// statuses in linear time at worst. They cannot validate changed operands
/// or reconstruct omitted obligations. Rerun preflight after editing the source.
#[derive(Clone, Debug, PartialEq)]
pub struct CandidateDomainReport {
    /// Per-node domain checks.
    pub checks: Vec<DomainCheck>,
    /// Number of active constraints examined.
    pub active_constraint_count: usize,
    /// Number of checks proved valid.
    pub certified_valid_checks: usize,
    /// Number of checks proved invalid.
    pub certified_invalid_checks: usize,
    /// Number of checks that remained unresolved.
    pub unknown_checks: usize,
    /// Number of checks blocked by unbound symbols or evaluation failures.
    pub evaluation_failure_checks: usize,
}

impl CandidateDomainReport {
    /// Require a validity proof in each row and agreement with the preflight
    /// counts. A candidate needs at least one check.
    pub fn all_checks_certified_valid(&self) -> bool {
        !self.checks.is_empty()
            && self.certified_valid_checks == self.checks.len()
            && self.certified_invalid_checks == 0
            && self.unknown_checks == 0
            && self.evaluation_failure_checks == 0
            && self
                .checks
                .iter()
                .all(|check| check.status.is_certified_valid())
    }

    /// A violation requires a current row with a certified invalid status.
    pub fn has_certified_invalid_domain(&self) -> bool {
        self.checks
            .iter()
            .any(|check| check.status.is_certified_invalid())
    }

    /// Count qualified approximate answers, separately from proofs and unknowns.
    ///
    /// In an unedited report this count and the four stored counters account
    /// for every check. Approximate answers never satisfy the certification queries.
    pub fn approximate_checks(&self) -> usize {
        self.checks
            .iter()
            .filter(|check| check.status.is_approximate())
            .count()
    }
}

/// Domain preflight could not retain its traversal or report. Retry the
/// original problem and bindings with enough storage. No partial report escapes.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DomainReportStorageError {
    /// Index in the source constraint table, including inactive rows.
    pub constraint_index: usize,
    /// Reservation failure for the traversal, path, label or check table.
    source: TryReserveError,
}

impl std::fmt::Display for DomainReportStorageError {
    /// Identify the constraint whose preflight stopped.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "cannot store domain checks for constraint {}",
            self.constraint_index
        )
    }
}

impl std::error::Error for DomainReportStorageError {
    /// Keep the original allocation or capacity error accessible.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(&self.source)
    }
}

/// Check every restricted operand in active source order, visiting children
/// left to right before their parent. Unrestricted rows contribute to the
/// active count but emit no checks. A missing binding in an unrestricted
/// expression can still prevent [candidate replay](crate::certify_candidate).
///
/// Each operand is evaluated independently. A failed operand contributes
/// [its error](DomainCheckStatus::EvaluationFailure) and preflight continues.
/// If traversal or report storage fails, return [DomainReportStorageError]
/// without publishing the accumulated checks.
///
/// Borrowed expression depth uses an explicit stack. Nested guards may
/// require quadratic path storage and repeated evaluation. Scalar internals
/// and destruction of the owned tree have separate resource requirements.
pub fn certify_candidate_domains(
    problem: &Problem,
    context: &EvaluationContext,
    policy: PredicatePolicy,
) -> Result<CandidateDomainReport, DomainReportStorageError> {
    let mut checks = Vec::new();
    let mut active_constraint_count = 0;
    for (constraint_index, constraint) in problem.constraints.iter().enumerate() {
        if !constraint.active {
            continue;
        }
        active_constraint_count += 1;
        collect_domain_checks(constraint, constraint_index, context, policy, &mut checks).map_err(
            |source| DomainReportStorageError {
                constraint_index,
                source,
            },
        )?;
    }
    let mut report = CandidateDomainReport {
        checks,
        active_constraint_count,
        certified_valid_checks: 0,
        certified_invalid_checks: 0,
        unknown_checks: 0,
        evaluation_failure_checks: 0,
    };
    for check in &report.checks {
        report.certified_valid_checks += usize::from(check.status.is_certified_valid());
        report.certified_invalid_checks += usize::from(check.status.is_certified_invalid());
        report.unknown_checks += usize::from(check.status.is_unknown());
        report.evaluation_failure_checks += usize::from(matches!(
            check.status,
            DomainCheckStatus::EvaluationFailure(_)
        ));
    }
    Ok(report)
}

/// A suspended parent's current operand, also used to spell diagnostic paths.
#[derive(Clone, Copy)]
enum Edge {
    /// First operand of a binary operation.
    Left,
    /// Second operand, including a denominator.
    Right,
    /// Operand of an integer power.
    Base,
    /// Operand of any other unary operation.
    Argument,
}

impl Edge {
    /// Append this occurrence to its parent's path using the report grammar.
    fn suffix(self) -> &'static str {
        match self {
            Self::Left => ".left",
            Self::Right => ".right",
            Self::Base => ".base",
            Self::Argument => ".arg",
        }
    }
}

/// Spell the path to a checked child once, after it has been visited.
/// An unrepresentable length makes the exact reservation fail.
fn operand_path(
    pending: &ExpressionStack<(&Expr, Edge)>,
    last: Edge,
) -> Result<String, TryReserveError> {
    let length = pending
        .iter()
        .fold(1 + last.suffix().len(), |n, (_, edge)| {
            n.saturating_add(edge.suffix().len())
        });
    let mut path = String::new();
    path.try_reserve_exact(length)?;
    path.push('$');
    for (_, edge) in pending.iter() {
        path.push_str(edge.suffix());
    }
    path.push_str(last.suffix());
    Ok(path)
}

/// Only the last operand can be restricted in the current expression grammar.
/// Match every operation so a new one requires a domain decision here.
fn restriction(parent: &Expr) -> Option<DomainCheckKind> {
    use DomainCheckKind::*;
    match parent {
        Expr::Div(..) => Some(DivisionDenominatorNonZero),
        Expr::PowI(_, 0) => Some(ZeroPowerBaseNonZero),
        Expr::PowI(_, exponent) if *exponent < 0 => Some(NegativePowerBaseNonZero),
        Expr::Sqrt(_) => Some(SqrtOperandNonNegative),
        Expr::Log10(_) => Some(Log10OperandPositive),
        Expr::Ln(_) => Some(LnOperandPositive),
        Expr::Asin(_) => Some(AsinOperandInClosedUnitInterval),
        Expr::Acos(_) => Some(AcosOperandInClosedUnitInterval),
        Expr::Acosh(_) => Some(AcoshOperandAtLeastOne),
        Expr::Atanh(_) => Some(AtanhOperandInOpenUnitInterval),
        Expr::Constant(_)
        | Expr::Symbol(_)
        | Expr::Neg(_)
        | Expr::Sin(_)
        | Expr::Cos(_)
        | Expr::PowI(..)
        | Expr::Add(..)
        | Expr::Sub(..)
        | Expr::Mul(..) => None,
    }
}

/// Keep one frame per ancestor. On ascent, the completed node is still
/// available by reference for checking its parent's restriction.
fn collect_domain_checks(
    constraint: &Constraint,
    constraint_index: usize,
    context: &EvaluationContext,
    policy: PredicatePolicy,
    checks: &mut Vec<DomainCheck>,
) -> Result<(), TryReserveError> {
    let mut pending = ExpressionStack::new();
    let mut node = &constraint.residual;
    loop {
        while let (Some(first), second) = node.inputs() {
            let edge = if second.is_some() {
                Edge::Left
            } else if matches!(node, Expr::PowI(..)) {
                Edge::Base
            } else {
                Edge::Argument
            };
            pending.push((node, edge))?;
            node = first;
        }
        loop {
            let Some((parent, edge)) = pending.pop() else {
                return Ok(());
            };
            if let Edge::Left = edge {
                pending.push((parent, Edge::Right))?;
                node = parent
                    .inputs()
                    .1
                    .expect("binary parent has a right operand");
                break;
            }
            if let Some(kind) = restriction(parent) {
                checks.try_reserve(1)?;
                let expression_path = operand_path(&pending, edge)?;
                let constraint_name = copy_diagnostic_label(&constraint.name)?;
                let status = match node.eval_real(context.bindings()) {
                    Ok(operand) => DomainCheckStatus::Evaluated {
                        outcome: classify_domain_value(&operand, kind, policy),
                        operand,
                    },
                    Err(error) => DomainCheckStatus::EvaluationFailure(error),
                };
                checks.push(DomainCheck {
                    constraint_index,
                    constraint_name,
                    expression_path,
                    kind,
                    status,
                });
            }
            node = parent;
        }
    }
}

/// Compare against the exact boundary and keep the complete predicate receipt.
fn classify_domain_value(
    value: &Real,
    kind: DomainCheckKind,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    match kind {
        DomainCheckKind::DivisionDenominatorNonZero
        | DomainCheckKind::NegativePowerBaseNonZero
        | DomainCheckKind::ZeroPowerBaseNonZero => {
            domain_comparison(compare_reals(value, &Real::zero(), policy), |order| {
                order != Ordering::Equal
            })
        }
        DomainCheckKind::SqrtOperandNonNegative => {
            domain_comparison(compare_reals(value, &Real::zero(), policy), |order| {
                order != Ordering::Less
            })
        }
        DomainCheckKind::Log10OperandPositive | DomainCheckKind::LnOperandPositive => {
            domain_comparison(compare_reals(value, &Real::zero(), policy), |order| {
                order == Ordering::Greater
            })
        }
        DomainCheckKind::AsinOperandInClosedUnitInterval
        | DomainCheckKind::AcosOperandInClosedUnitInterval => {
            classify_closed_unit_interval(value, policy)
        }
        DomainCheckKind::AcoshOperandAtLeastOne => {
            domain_comparison(compare_reals(value, &Real::one(), policy), |order| {
                order != Ordering::Less
            })
        }
        DomainCheckKind::AtanhOperandInOpenUnitInterval => {
            classify_open_unit_interval(value, policy)
        }
    }
}

/// Map an ordering to acceptance, preserving the decision certainty and stage or the unresolved comparison.
fn domain_comparison(
    outcome: PredicateOutcome<Ordering>,
    accepts: impl FnOnce(Ordering) -> bool,
) -> PredicateOutcome<bool> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(accepts(value), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Compare with both −1 and +1 in order and combine the inclusive endpoint decisions.
fn classify_closed_unit_interval(value: &Real, policy: PredicatePolicy) -> PredicateOutcome<bool> {
    let lower = domain_comparison(compare_reals(value, &(-Real::one()), policy), |order| {
        order != Ordering::Less
    });
    let upper = domain_comparison(compare_reals(value, &Real::one(), policy), |order| {
        order != Ordering::Greater
    });
    lower.and(upper)
}

/// Compare with both −1 and +1 in order and combine the strict endpoint decisions.
fn classify_open_unit_interval(value: &Real, policy: PredicatePolicy) -> PredicateOutcome<bool> {
    let lower = domain_comparison(compare_reals(value, &(-Real::one()), policy), |order| {
        order == Ordering::Greater
    });
    let upper = domain_comparison(compare_reals(value, &Real::one(), policy), |order| {
        order == Ordering::Less
    });
    lower.and(upper)
}

#[cfg(test)]
#[path = "domain_certification/tests.rs"]
mod tests;
