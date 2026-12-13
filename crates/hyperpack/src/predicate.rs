//! Crate-internal access to Hyperlimit's centralized scalar decision policy.

use std::cmp::Ordering;

use hyperlimit::{PredicateOutcome, PredicatePolicy, Sign};
use hyperreal::{Real, RealSign};

/// Packing admission and replay accept only strict predicate decisions.
const POLICY: PredicatePolicy = PredicatePolicy::STRICT;

/// Three-valued conjunction with decisive-false short-circuiting.
macro_rules! decide_all {
    ($($decision:expr),+ $(,)?) => {{
        let mut saw_unknown = false;
        'decision: {
            $(
                match $decision {
                    Some(true) => {}
                    Some(false) => break 'decision Some(false),
                    None => saw_unknown = true,
                }
            )+
            break 'decision if saw_unknown { None } else { Some(true) };
        }
    }};
}

/// Three-valued disjunction with decisive-true short-circuiting.
macro_rules! decide_any {
    ($($decision:expr),+ $(,)?) => {{
        let mut saw_unknown = false;
        'decision: {
            $(
                match $decision {
                    Some(true) => break 'decision Some(true),
                    Some(false) => {}
                    None => saw_unknown = true,
                }
            )+
            break 'decision if saw_unknown { None } else { Some(false) };
        }
    }};
}

/// Conjunction used by containment and separation checks in the packing models.
pub(crate) use decide_all;
/// Disjunction used to find a separating axis from certified comparisons.
pub(crate) use decide_any;

/// Classifies one exact scalar through Hyperlimit's active certainty cascade.
#[inline]
pub(crate) fn sign(value: &Real) -> Option<RealSign> {
    match hyperlimit::classify_real_sign(value, POLICY) {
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

/// Keep Hyperlimit's diagnostic when admission cannot establish the sign of an input.
fn input_sign(value: &Real) -> crate::PackResult<Sign> {
    match hyperlimit::classify_real_sign(value, POLICY) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(crate::PackError::UndecidedSign { needed, stage })
        }
    }
}

/// Require a strictly positive extent before using its endpoints, area or volume.
pub(crate) fn require_positive(value: &Real) -> crate::PackResult<()> {
    match input_sign(value)? {
        Sign::Positive => Ok(()),
        Sign::Zero | Sign::Negative => Err(crate::PackError::NonPositiveDimension),
    }
}

/// Admit zero or positive input and return the caller's domain error for a proved negative.
pub(crate) fn require_nonnegative(
    value: &Real,
    negative: crate::PackError,
) -> crate::PackResult<()> {
    match input_sign(value)? {
        Sign::Zero | Sign::Positive => Ok(()),
        Sign::Negative => Err(negative),
    }
}

/// Compares two exact scalars through the same centralized cascade.
#[inline]
pub(crate) fn compare(left: &Real, right: &Real) -> Option<Ordering> {
    hyperlimit::compare_reals(left, right, POLICY).value()
}

/// Stably order rational keys from largest to smallest. With any symbolic key,
/// insert past certified smaller neighbors only. A refusal stops that insertion.
/// The symbolic path can take quadratic comparisons. Both counters accumulate.
pub(crate) fn sort_descending_by<T>(
    items: &mut [T],
    key: impl Fn(&T) -> &Real,
    comparisons: &mut usize,
    undecided: &mut usize,
) {
    if items
        .iter()
        .all(|item| key(item).exact_rational_ref().is_some())
    {
        items.sort_by(|left, right| {
            *comparisons += 1;
            compare(key(left), key(right))
                .expect("strict rational ordering is total")
                .reverse()
        });
    } else {
        for i in 1..items.len() {
            let mut dest = i;
            while dest > 0 {
                *comparisons += 1;
                match compare(key(&items[i]), key(&items[dest - 1])) {
                    Some(Ordering::Greater) => dest -= 1,
                    None => {
                        *undecided += 1;
                        break;
                    }
                    _ => break,
                }
            }
            items[dest..=i].rotate_right(1);
        }
    }
}

/// Return the exact larger argument, retaining the absolute-difference formula
/// when strict comparison cannot select an operand.
pub(crate) fn max_real(left: &Real, right: &Real) -> Real {
    match compare(left, right) {
        Some(Ordering::Less | Ordering::Equal) => right.clone(),
        Some(Ordering::Greater) => left.clone(),
        None => half((left + right) + (left - right).abs()),
    }
}

/// Scale a symbolic extremum or positive part by the exact rational one half.
pub(crate) fn half(value: Real) -> Real {
    value * Real::new(hyperreal::Rational::fraction(1, 2).expect("nonzero denominator"))
}

/// Returns whether equality is certified by the centralized cascade.
#[inline]
pub(crate) fn equal(left: &Real, right: &Real) -> bool {
    compare(left, right).is_some_and(Ordering::is_eq)
}

/// Strict scalar and three-valued combination regression fixtures.
#[cfg(test)]
mod tests {
    use hyperreal::Rational;

    use super::*;

    /// Separate pi from its 100-decimal truncation after a 64-bit sign request was inconclusive.
    #[test]
    fn centralized_policy_resolves_beyond_the_removed_64_bit_cutoff() {
        let truncated_pi: Rational = concat!(
            "3.14159265358979323846264338327950288419716939937510",
            "58209749445923078164062862089986280348253421170679"
        )
        .parse()
        .unwrap();
        let residual = Real::pi() - Real::new(truncated_pi);

        assert_eq!(residual.refine_sign_until(-64), None);
        assert_eq!(sign(&residual), Some(RealSign::Positive));
    }

    /// An unknown operand can precede a decisive false conjunction or true disjunction.
    #[test]
    fn three_valued_combinators_preserve_decisive_truth_values() {
        assert_eq!(decide_all!(None, Some(true), Some(false)), Some(false));
        assert_eq!(decide_all!(Some(true), None), None);
        assert_eq!(decide_any!(None, Some(false), Some(true)), Some(true));
        assert_eq!(decide_any!(Some(false), None), None);
    }
}
