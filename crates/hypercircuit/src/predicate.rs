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
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct UndecidedOrder {
    /// Capability or refinement requested by Hyperlimit.
    pub(crate) needed: hyperlimit::RefinementNeed,
    /// Last stage reached by the comparison.
    pub(crate) stage: hyperlimit::Escalation,
}

/// Apply the circuit's strict sign policy and preserve the refusal stage
/// when positivity cannot be decided.
pub(crate) fn positive(value: &Real) -> Result<bool, UndecidedOrder> {
    required_sign(value).map(|sign| sign == Sign::Positive)
}

/// Retain the strict decision stage for both open and inclusive sign checks.
pub(crate) fn required_sign(value: &Real) -> Result<Sign, UndecidedOrder> {
    match classify_real_sign(value, crate::PREDICATE_POLICY) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => Err(UndecidedOrder { needed, stage }),
    }
}

/// Compare without discarding a refusal needed by an owning drawing or layout diagnostic.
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
    #[cfg(feature = "layout")]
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

/// Order a slice stably under a fallible strict comparison. Stop at the
/// first refusal and leave the slice untouched. An already ordered slice
/// needs only an adjacent scan. Otherwise merge indices with two linear
/// buffers and O(n log n) comparisons before moving any payloads.
pub(crate) fn try_sort_by<T>(
    values: &mut [T],
    mut compare: impl FnMut(&T, &T) -> Option<Ordering>,
) -> Option<()> {
    let n = values.len();
    let mut prefix = 1;
    while prefix < n && !compare(&values[prefix], &values[prefix - 1])?.is_lt() {
        prefix += 1;
    }
    if prefix >= n {
        return Some(());
    }
    let mut order: Vec<_> = (0..n).collect();
    let mut scratch = Vec::with_capacity(n);
    let mut width = 1;
    while width < n {
        scratch.clear();
        for run in order.chunks(2 * width) {
            let (mut left, mut right) = run.split_at(width.min(run.len()));
            while let (Some(&a), Some(&b)) = (left.first(), right.first()) {
                if compare(&values[b], &values[a])?.is_lt() {
                    scratch.push(b);
                    right = &right[1..];
                } else {
                    scratch.push(a);
                    left = &left[1..];
                }
            }
            scratch.extend_from_slice(left);
            scratch.extend_from_slice(right);
        }
        std::mem::swap(&mut order, &mut scratch);
        width *= 2;
    }

    // Each destination names its source. Follow each cycle once, marking
    // completed destinations as fixed points, without cloning their values.
    for start in 0..n {
        let mut dest = start;
        while order[dest] != start {
            let source = order[dest];
            values.swap(dest, source);
            order[dest] = dest;
            dest = source;
        }
        order[dest] = dest;
    }
    Some(())
}

/// Check stability and atomic refusal independently of any numeric kernel.
#[cfg(test)]
mod tests {
    use super::*;

    /// Exercise repeated keys, non-power-of-two tails and every possible
    /// stopping point in a comparison sequence, including the final merge.
    #[test]
    fn stable_order_commits_only_after_the_last_decision() {
        for len in 0..=40 {
            let original: Vec<_> = (0..len).map(|i| ((17 * i + 3) % 7, i)).collect();
            let mut expected = original.clone();
            expected.sort_by_key(|item| item.0);
            let mut sorted = original.clone();
            let mut count = 0;
            try_sort_by(&mut sorted, |a, b| {
                count += 1;
                Some(a.0.cmp(&b.0))
            })
            .unwrap();
            assert_eq!(sorted, expected);
            for stop in 1..=count {
                let mut values = original.clone();
                let mut calls = 0;
                assert_eq!(
                    try_sort_by(&mut values, |a, b| {
                        calls += 1;
                        (calls != stop).then(|| a.0.cmp(&b.0))
                    }),
                    None
                );
                assert_eq!(calls, stop);
                assert_eq!(values, original);
            }
        }
    }
}
