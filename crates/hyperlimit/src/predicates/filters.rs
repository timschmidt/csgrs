//! Uniform sign tests for closed scalar intervals and balls.
//!
//! Callers supply the enclosure and establish containment of their target.
//! A certified uniform sign transfers to that target. Approximate endpoint
//! comparisons can miss a sign change. Keep the local certainty alongside
//! any earlier source qualification. The Filter stage identifies this
//! enclosure test. It does not count work or bound scalar storage.

use crate::error::{PredicateError, Result};
use crate::predicate::{Certainty, Escalation, PredicateOutcome, PredicatePolicy, Sign};
use crate::predicates::decision::{DecisionTrace, decided, max_certainty};
use crate::predicates::exact::sign_from_ordering;
use crate::predicates::order::compare_reals_with_policy;
use core::cmp::Ordering;
use hyperreal::Real;

/// Classify the sign on `[center - radius, center + radius]`.
///
/// Proving the radius nonnegative always requires a certified comparison.
/// A proved negative radius returns [`PredicateError::NegativeRadius`] for
/// operand zero. An unresolved comparison returns Unknown even when the
/// policy permits approximate endpoint decisions.
///
/// A decided `Some` gives one sign for both endpoints under the policy.
/// A decided `None` means the endpoint signs differed. Both retain the
/// weaker certainty, including any terminal approximation. As with
/// [`crate::classify_interval_sign`], an approximate zero cannot certify
/// equality or a uniform sign on the ball.
pub fn classify_ball_sign_with_policy(
    center: &Real,
    radius: &Real,
    policy: PredicatePolicy,
) -> Result<PredicateOutcome<Option<Sign>>> {
    crate::trace_dispatch!("hyperlimit", "classify_ball_sign", "start");
    let mut trace = DecisionTrace::default();
    match decided(
        compare_reals_with_policy(radius, &Real::zero(), policy.certified_only()),
        &mut trace,
    ) {
        Ok(Ordering::Less) => {
            crate::trace_dispatch!("hyperlimit", "classify_ball_sign", "invalid-radius");
            return Err(PredicateError::NegativeRadius { operand: 0 });
        }
        Err(unknown) => {
            crate::trace_dispatch!("hyperlimit", "classify_ball_sign", "radius-unknown");
            return Ok(PredicateOutcome::unknown(
                unknown.needed,
                Escalation::Filter,
            ));
        }
        Ok(_) => {}
    }

    let lower = center - radius;
    let upper = center + radius;
    let outcome = classify_interval_sign_with_policy(&lower, &upper, policy);
    if matches!(outcome, PredicateOutcome::Decided { value: Some(_), .. }) {
        crate::trace_dispatch!("hyperlimit", "classify_ball_sign", "decided");
    } else {
        crate::trace_dispatch!("hyperlimit", "classify_ball_sign", "uncertain");
    }
    // Radius validation can contribute at most Filtered. Every decided
    // interval already carries at least that qualification.
    Ok(outcome)
}

/// Compare both endpoints with zero in argument order. Either endpoint
/// order describes the same closed interval. Stop at the first unresolved
/// comparison, retaining its refinement need at the Filter stage.
///
/// Equal endpoint signs yield `Some(sign)`. Different signs yield `None`,
/// including when only one endpoint is zero. A singleton zero yields
/// `Some(Sign::Zero)`. Certified endpoint decisions give Filtered certainty.
/// A terminal approximation on either comparison qualifies the entire
/// decision and can conflate distinct values with zero.
pub fn classify_interval_sign_with_policy(
    first: &Real,
    second: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Option<Sign>> {
    crate::trace_dispatch!("hyperlimit", "classify_interval_sign", "start");
    let zero = Real::zero();
    let mut trace = DecisionTrace::default();
    let mut compare = |value| decided(compare_reals_with_policy(value, &zero, policy), &mut trace);
    let signs = compare(first).and_then(|a| compare(second).map(|b| (a, b)));
    let (a, b) = match signs {
        Ok(pair) => pair,
        Err(unknown) => return PredicateOutcome::unknown(unknown.needed, Escalation::Filter),
    };
    let sign = (a == b).then(|| sign_from_ordering(a));
    crate::trace_dispatch!(
        "hyperlimit",
        "classify_interval_sign",
        match sign {
            Some(Sign::Positive) => "positive",
            Some(Sign::Negative) => "negative",
            Some(Sign::Zero) => "zero",
            None => "crosses-zero",
        }
    );
    PredicateOutcome::decided(
        sign,
        max_certainty(Certainty::Filtered, trace.certainty),
        Escalation::Filter,
    )
}

/// Integer enclosure certificates and symbolic terminal-qualification controls.
#[cfg(test)]
mod tests {
    use super::*;

    /// Permits terminal decisions while leaving exact integer cases certified.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Preserves a proved unit-circle identity before returning the separate
    /// angle-addition zero used to exercise terminal-policy behavior.
    fn terminally_unresolved_zero() -> Real {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let original = &sine * &sine + &cosine * &cosine - Real::one();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            original.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        crate::test_support::terminally_unresolved_zero()
    }

    /// Both endpoint orders must distinguish strict signs, a zero singleton,
    /// contact and a crossing from an inconclusive scalar comparison.
    #[test]
    fn interval_sign_distinguishes_nonuniform_endpoints() {
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for (a, b, sign) in [
                (1, 3, Some(Sign::Positive)),
                (-7, -2, Some(Sign::Negative)),
                (0, 0, Some(Sign::Zero)),
                (-1, 1, None),
                (-1, 0, None),
                (0, 1, None),
            ] {
                for (x, y) in [(a, b), (b, a)] {
                    assert_eq!(
                        crate::classify_interval_sign(&Real::from(x), &Real::from(y), policy),
                        PredicateOutcome::decided(sign, Certainty::Filtered, Escalation::Filter)
                    );
                }
            }
        }
    }

    /// A valid mixed ball has a decided outcome. A negative radius
    /// must be rejected before any comparison involving the center.
    #[test]
    fn ball_sign_decides_strict_zero_and_crossing_balls() {
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for (center, radius, sign) in [
                (5, 2, Some(Sign::Positive)),
                (-5, 2, Some(Sign::Negative)),
                (0, 0, Some(Sign::Zero)),
                (1, 2, None),
                (1, 1, None),
            ] {
                assert_eq!(
                    crate::classify_ball_sign(&Real::from(center), &Real::from(radius), policy),
                    Ok(PredicateOutcome::decided(
                        sign,
                        Certainty::Filtered,
                        Escalation::Filter
                    ))
                );
            }
            for center in [Real::zero(), terminally_unresolved_zero()] {
                assert_eq!(
                    crate::classify_ball_sign(&center, &Real::from(-1), policy),
                    Err(PredicateError::NegativeRadius { operand: 0 })
                );
            }
        }
    }

    /// A terminal decision qualifies a uniform zero and a mixed pair in
    /// either argument order. A strict retry cannot consume that decision.
    #[test]
    fn interval_and_ball_filters_preserve_terminal_approximation_certainty() {
        let z = terminally_unresolved_zero();
        let unknown =
            PredicateOutcome::unknown(crate::RefinementNeed::RealRefinement, Escalation::Filter);
        for policy in [PredicatePolicy::STRICT, APPROX, PredicatePolicy::STRICT] {
            let expected = |value| {
                if policy == APPROX {
                    PredicateOutcome::decided(value, Certainty::Approximate, Escalation::Filter)
                } else {
                    unknown
                }
            };
            assert_eq!(
                crate::classify_interval_sign(&z, &z, policy),
                expected(Some(Sign::Zero))
            );
            for (first, second) in [(&z, &Real::one()), (&Real::one(), &z)] {
                assert_eq!(
                    crate::classify_interval_sign(first, second, policy),
                    expected(None)
                );
            }
            assert_eq!(
                crate::classify_ball_sign(&z, &Real::zero(), policy),
                Ok(expected(Some(Sign::Zero)))
            );
            assert_eq!(
                crate::classify_ball_sign(&Real::zero(), &z, policy),
                Ok(unknown)
            );
        }
    }

    /// A sign requires a valid enclosure. A hidden negative radius cannot
    /// justify any sign even if both purported endpoints are positive.
    #[test]
    fn ball_sign_requires_a_valid_radius() {
        for sign in [-1, 1] {
            let (delta, radius) = crate::test_support::terminal_displacement(sign);
            let classify = |policy| crate::classify_ball_sign(&Real::one(), &radius, policy);
            for policy in [PredicatePolicy::STRICT, APPROX, PredicatePolicy::STRICT] {
                assert_eq!(
                    classify(policy),
                    Ok(PredicateOutcome::unknown(
                        crate::RefinementNeed::RealRefinement,
                        Escalation::Filter
                    ))
                );
            }
            let order = sign.cmp(&0);
            assert_eq!(
                radius.certified_cmp_until(&Real::zero(), -2304).ordering(),
                Some(order)
            );
            for policy in [PredicatePolicy::STRICT, APPROX] {
                let expected = if sign < 0 {
                    Err(PredicateError::NegativeRadius { operand: 0 })
                } else {
                    Ok(PredicateOutcome::decided(
                        Some(Sign::Positive),
                        Certainty::Filtered,
                        Escalation::Filter,
                    ))
                };
                assert_eq!(classify(policy), expected);
                assert_eq!(
                    crate::classify_ball_sign(&Real::one(), &delta, policy),
                    expected
                );
            }
        }
    }

    /// Invalid radii must stop after one comparison. Every admitted
    /// rational ball reaches exactly two endpoint comparisons.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn ball_filter_keeps_the_radius_guard_first() {
        use hyperreal::dispatch_trace as trace;
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for (radius, count) in [(-1, 1), (0, 3), (2, 3)] {
                trace::reset();
                let result = trace::with_recording(|| {
                    crate::classify_ball_sign(&Real::one(), &Real::from(radius), policy)
                });
                assert_eq!(result.is_err(), radius < 0);
                let events = trace::take_trace();
                assert_eq!(events.operation_count("hyperlimit", "compare_reals"), count);
                assert_eq!(
                    events.operation_count("hyperlimit", "classify_ball_sign"),
                    2
                );
                assert_eq!(
                    events.operation_count("hyperlimit", "classify_interval_sign"),
                    if radius < 0 { 0 } else { 2 }
                );
            }
        }
    }
}
