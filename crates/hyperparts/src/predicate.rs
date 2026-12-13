//! Crate-internal access to Hyperlimit's centralized scalar decision policy.

use std::cmp::Ordering;

use hyperlimit::{PredicateOutcome, PredicatePolicy};
use hyperreal::Real;

use crate::{PartsError, PartsResult};

/// Part graph comparisons use only certified Hyperlimit stages.
const POLICY: PredicatePolicy = PredicatePolicy::STRICT;

/// Compare exact reals under the part graph policy, retaining the deciding stage or refinement request.
#[inline]
pub(crate) fn compare(left: &Real, right: &Real) -> PredicateOutcome<Ordering> {
    hyperlimit::compare_reals(left, right, POLICY)
}

/// Admit closed endpoints only on a proof of ascending order. Preserve the
/// caller's domain error on reversal and Hyperlimit's diagnostic on refusal.
pub(crate) fn require_interval_order(
    min: &Real,
    max: &Real,
    reversed: PartsError,
) -> PartsResult<()> {
    match compare(min, max) {
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            ..
        } => Err(reversed),
        PredicateOutcome::Decided { .. } => Ok(()),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(PartsError::UndecidedIntervalOrder { needed, stage })
        }
    }
}

/// Return the decided truth of the non-strict inequality, or None if ordering is unresolved.
#[inline]
pub(crate) fn leq(left: &Real, right: &Real) -> Option<bool> {
    Some(!compare(left, right).value()?.is_gt())
}

/// Compare the current bounds of two closed voltage intervals under strict policy.
/// Reject a proved reversal in either interval. A separating inequality excludes
/// every common voltage even if an interval's order is undecided. A positive
/// verdict requires both interval orders and both cross inequalities.
#[inline]
pub(crate) fn closed_intervals_overlap(
    left_min: &Real,
    left_max: &Real,
    right_min: &Real,
    right_max: &Real,
) -> PartsResult<Option<bool>> {
    let mut both_ordered = true;
    for (min, max) in [(left_min, left_max), (right_min, right_max)] {
        match leq(min, max) {
            Some(false) => return Err(PartsError::InvalidVoltageEnvelope),
            None => both_ordered = false,
            Some(true) => {}
        }
    }

    let left_before_right_end = leq(left_min, right_max);
    if left_before_right_end == Some(false) {
        return Ok(Some(false));
    }
    let right_before_left_end = leq(right_min, left_max);
    if right_before_left_end == Some(false) {
        return Ok(Some(false));
    }
    Ok(match (left_before_right_end, right_before_left_end) {
        (Some(true), Some(true)) if both_ordered => Some(true),
        _ => None,
    })
}

/// Strict ordering and closed-interval decision controls.
#[cfg(test)]
mod tests {
    use hyperreal::{Rational, RealSign};

    use super::*;

    /// Resolve the positive remainder of pi above a 100-place decimal truncation.
    #[test]
    fn centralized_policy_resolves_beyond_a_local_64_bit_cutoff() {
        let truncated_pi: Rational = concat!(
            "3.14159265358979323846264338327950288419716939937510",
            "58209749445923078164062862089986280348253421170679"
        )
        .parse()
        .unwrap();
        let residual = Real::pi() - Real::new(truncated_pi);

        assert_eq!(residual.refine_sign_until(-64), None);
        assert_eq!(
            compare(&residual, &Real::zero()).value(),
            Some(Ordering::Greater)
        );
        assert_eq!(residual.refine_sign_until(-512), Some(RealSign::Positive));
    }

    /// Separated integer intervals take the first disjointness exit.
    #[test]
    fn first_bound_separates_integer_intervals() {
        assert_eq!(
            closed_intervals_overlap(
                &Real::from(10),
                &Real::from(11),
                &Real::from(0),
                &Real::from(1),
            ),
            Ok(Some(false))
        );
    }

    /// A proved gap decides disjointness when strict ordering leaves a bound unresolved.
    /// A wide opposite interval alone cannot establish that the first one is nonempty.
    #[test]
    fn certified_disjointness_dominates_an_unknown_opposite_bound() {
        let zero = Real::zero();
        let symbolic_zero = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        let tiny = Real::from(2).powi_i64(-2048).unwrap();
        // A wide interval proves both cross inequalities without proving that
        // the symbolic lower endpoint lies at or below its own upper endpoint.
        assert_eq!(leq(&symbolic_zero, &zero), None);
        assert_eq!(leq(&symbolic_zero, &Real::one()), Some(true));
        assert_eq!(leq(&Real::from(-1), &zero), Some(true));
        assert_eq!(
            closed_intervals_overlap(&symbolic_zero, &zero, &Real::from(-1), &Real::one()),
            Ok(None)
        );
        assert_eq!(leq(&symbolic_zero, &tiny), None);
        assert_eq!(leq(&tiny, &zero), Some(false));
        assert_eq!(
            closed_intervals_overlap(&symbolic_zero, &zero, &tiny, &tiny),
            Ok(Some(false))
        );
        assert_eq!(
            closed_intervals_overlap(&symbolic_zero, &zero, &zero, &zero),
            Ok(None)
        );
    }
}
