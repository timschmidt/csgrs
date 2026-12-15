//! Crate-local access to the centralized Hyperlimit decision policy.

use core::cmp::Ordering;

use hyperlimit::{PredicateOutcome, Sign, classify_real_sign, compare_reals};
use hyperreal::{Real, RealSign};

/// Preserve the active solver receipt across a circuit-owned sign decision or solve.
pub(crate) fn check_solver_work() -> crate::CircuitResult<()> {
    hypersolve::work_budget::consume(hypersolve::work_budget::WorkKind::Cancellation, 0)
        .map_err(crate::CircuitError::WorkDenied)
}

/// The refinement and stage attached to an undecided strict scalar comparison.
#[cfg(feature = "layout")]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct UndecidedOrder {
    /// Capability or refinement requested by Hyperlimit.
    pub(crate) needed: hyperlimit::RefinementNeed,
    /// Last stage reached by the comparison.
    pub(crate) stage: hyperlimit::Escalation,
}

/// Compare without discarding a refusal needed by an owning layout diagnostic.
#[cfg(feature = "layout")]
pub(crate) fn required_order(left: &Real, right: &Real) -> Result<Ordering, UndecidedOrder> {
    match compare_reals(left, right, crate::PREDICATE_POLICY) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => Err(UndecidedOrder { needed, stage }),
    }
}

/// Project strict scalar predicates to their decided sign or order for circuit domain checks.
pub(crate) trait RealPredicateExt {
    /// Compare two values through Hyperlimit's centralized decision cascade.
    fn predicate_cmp(&self, other: &Self) -> Option<Ordering>;

    /// Classify one sign through Hyperlimit's centralized decision cascade.
    fn predicate_sign(&self) -> Option<RealSign>;

    /// Decide `self < other`, preserving an undecided comparison as `None`.
    fn predicate_lt(&self, other: &Self) -> Option<bool> {
        self.predicate_cmp(other)
            .map(|value| value == Ordering::Less)
    }

    /// Decide `self <= other`, preserving an undecided comparison as `None`.
    #[cfg(feature = "layout")]
    fn predicate_le(&self, other: &Self) -> Option<bool> {
        self.predicate_cmp(other)
            .map(|value| value != Ordering::Greater)
    }

    /// Decide `self > other`, preserving an undecided comparison as `None`.
    #[cfg(feature = "layout")]
    fn predicate_gt(&self, other: &Self) -> Option<bool> {
        self.predicate_cmp(other)
            .map(|value| value == Ordering::Greater)
    }

    /// Decide `self >= other`, preserving an undecided comparison as `None`.
    #[cfg(feature = "layout")]
    fn predicate_ge(&self, other: &Self) -> Option<bool> {
        self.predicate_cmp(other)
            .map(|value| value != Ordering::Less)
    }

    /// Decide numeric equality, preserving an undecided comparison as `None`.
    fn predicate_eq(&self, other: &Self) -> Option<bool> {
        self.predicate_cmp(other)
            .map(|value| value == Ordering::Equal)
    }

    /// Decide numeric inequality, preserving an undecided comparison as `None`.
    fn predicate_ne(&self, other: &Self) -> Option<bool> {
        self.predicate_cmp(other)
            .map(|value| value != Ordering::Equal)
    }
}

impl RealPredicateExt for Real {
    /// Keep the ordering only when the strict comparison decided it.
    #[inline]
    fn predicate_cmp(&self, other: &Self) -> Option<Ordering> {
        compare_reals(self, other, crate::PREDICATE_POLICY).value()
    }

    /// Translate the three decided predicate signs and preserve uncertainty as absence.
    #[inline]
    fn predicate_sign(&self) -> Option<RealSign> {
        match classify_real_sign(self, crate::PREDICATE_POLICY) {
            PredicateOutcome::Decided {
                value: Sign::Negative,
                ..
            } => Some(RealSign::Negative),
            PredicateOutcome::Decided {
                value: Sign::Zero, ..
            } => Some(RealSign::Zero),
            PredicateOutcome::Decided {
                value: Sign::Positive,
                ..
            } => Some(RealSign::Positive),
            PredicateOutcome::Unknown { .. } => None,
        }
    }
}
