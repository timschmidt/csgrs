//! Crate-internal access to Hyperlimit's centralized scalar decision policy.

use std::cmp::Ordering;

use hyperlimit::PredicatePolicy;
use hyperreal::Real;

/// Part graph comparisons use only certified Hyperlimit stages.
const POLICY: PredicatePolicy = PredicatePolicy::STRICT;

/// Compare exact reals under the part graph policy, projecting unresolved outcomes to None.
#[inline]
pub(crate) fn compare(left: &Real, right: &Real) -> Option<Ordering> {
    hyperlimit::compare_reals(left, right, POLICY).value()
}

/// Return the decided truth of the non-strict inequality, or None if ordering is unresolved.
#[inline]
fn leq(left: &Real, right: &Real) -> Option<bool> {
    Some(!compare(left, right)?.is_gt())
}

/// Test two closed intervals with ordered endpoints. Either proved separating
/// inequality suffices for disjointness. Overlap, including endpoint contact,
/// requires both non-strict inequalities. Any remaining case is unresolved.
#[inline]
pub(crate) fn closed_intervals_overlap(
    left_min: &Real,
    left_max: &Real,
    right_min: &Real,
    right_max: &Real,
) -> Option<bool> {
    let left_before_right_end = leq(left_min, right_max);
    if left_before_right_end == Some(false) {
        return Some(false);
    }
    let right_before_left_end = leq(right_min, left_max);
    if right_before_left_end == Some(false) {
        return Some(false);
    }
    match (left_before_right_end, right_before_left_end) {
        (Some(true), Some(true)) => Some(true),
        _ => None,
    }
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
        assert_eq!(compare(&residual, &Real::zero()), Some(Ordering::Greater));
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
            Some(false)
        );
    }

    /// A known separation decides the pair even if the first comparison runs out
    /// of strict proof stages. Endpoint contact alone still needs both inequalities.
    #[test]
    fn certified_disjointness_dominates_an_unknown_opposite_bound() {
        let zero = Real::zero();
        let symbolic_zero = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        let tiny = Real::from(2).powi_i64(-2048).unwrap();
        assert_eq!(leq(&symbolic_zero, &tiny), None);
        assert_eq!(leq(&tiny, &zero), Some(false));
        assert_eq!(
            closed_intervals_overlap(&symbolic_zero, &zero, &tiny, &tiny),
            Some(false)
        );
        assert_eq!(
            closed_intervals_overlap(&symbolic_zero, &zero, &zero, &zero),
            None
        );
    }
}
