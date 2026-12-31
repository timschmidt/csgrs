//! Shared sign-resolution helpers for predicate pipelines.
//!
//! Scalar facts and predicate callbacks retain separate authority. Early returns
//! preserve proof-search order and avoid evaluating later hooks. The fixed
//! precision request is not a cumulative work or memory bound; unresolved
//! outcomes carry a capability hint, not an exhaustion certificate.

use crate::predicate::PredicatePolicy;
use crate::predicate::{
    Certainty, Escalation, PredicateOutcome, RefinementNeed, Sign, SignKnowledge,
};
use crate::real::{RealPredicateExt, map_real_sign};
use hyperreal::{CertifiedRealSign, Real, RealSignCertificate, ZeroKnowledge};

/// Resolve a Real sign through the common predicate pipeline.
///
/// `exact` is the predicate-level exact evaluation hook. It should do actual
/// exact determinant/sign work for the whole predicate, while Real facts only
/// certify signs that are already exposed by the computed Real value. If both
/// stages and bounded refinement are inconclusive, an exact rational normal
/// form, the quadratic and radical towers and finally one larger relation
/// attempt are tried before policy-authorized approximation.
///
/// `filter` is called only after structural inspection fails; any `Some`
/// outcome, even Unknown, is returned unchanged. It must describe this value
/// and obey `policy`: the resolver does not revalidate it. `exact` is called
/// only if the filter declines and must prove its returned sign. Both hooks
/// are invoked at most once. `unknown_need` is used only after every enabled
/// stage declines; it does not diagnose why those stages failed.
pub(crate) fn resolve_real_sign(
    value: &Real,
    policy: PredicatePolicy,
    filter: impl FnOnce() -> Option<PredicateOutcome<Sign>>,
    exact: impl FnOnce() -> Option<Sign>,
    unknown_need: RefinementNeed,
) -> PredicateOutcome<Sign> {
    // The ordering is the performance policy for every predicate: use facts
    // already attached to the Real, then determinant-specific cheap filters,
    // then exact/refinement stages. Reordering this can easily move
    // exact symbolic Real values from nanosecond fact checks to expression builds.
    if let Some(outcome) = decide_real_sign(value, Escalation::Structural) {
        crate::trace_dispatch!("hyperlimit", "resolve_real_sign", "structural-real-facts");
        return outcome;
    }

    // Structural-dispatch note: richer Real metadata should be preserved up
    // to this boundary. Exact-rational kind, dyadic denominator class, sparse
    // zero masks, symbolic-class tags, and coordinate-grid facts can select
    // faster exact determinant expansions before the predicate allocates a full
    // symbolic expression. Those future dispatches must remain exact; do not
    // reintroduce primitive-float dominance predicates here.
    if let Some(outcome) = filter() {
        crate::trace_dispatch!("hyperlimit", "resolve_real_sign", "predicate-filter");
        return outcome;
    }

    if let Some(outcome) = exact_evaluation(exact) {
        crate::trace_dispatch!("hyperlimit", "resolve_real_sign", "exact-predicate");
        return outcome;
    }

    if let Some(outcome) = refine_real_sign(value) {
        crate::trace_dispatch!("hyperlimit", "resolve_real_sign", "real-refinement");
        return outcome;
    }

    if let Some(sign) = exact_rational_normal_form_sign(value) {
        crate::trace_dispatch!("hyperlimit", "resolve_real_sign", "exact-normal-form");
        return PredicateOutcome::decided(sign, Certainty::Exact, Escalation::Exact);
    }

    if let Some(sign) = value.quadratic_tower_sign() {
        crate::trace_dispatch!("hyperlimit", "resolve_real_sign", "quadratic-tower");
        return PredicateOutcome::decided(map_real_sign(sign), Certainty::Exact, Escalation::Exact);
    }

    if let Some(sign) = value.radical_tower_sign() {
        crate::trace_dispatch!("hyperlimit", "resolve_real_sign", "radical-tower");
        return PredicateOutcome::decided(map_real_sign(sign), Certainty::Exact, Escalation::Exact);
    }

    if let Some(sign) = extended_rational_normal_form_sign(value) {
        crate::trace_dispatch!("hyperlimit", "resolve_real_sign", "extended-normal-form");
        return PredicateOutcome::decided(sign, Certainty::Exact, Escalation::Exact);
    }

    if let Some(outcome) = approximate_real_sign(value, policy) {
        crate::trace_dispatch!(
            "hyperlimit",
            "resolve_real_sign",
            "policy-final-approximation"
        );
        return outcome;
    }

    crate::trace_dispatch!("hyperlimit", "resolve_real_sign", "unknown");
    PredicateOutcome::unknown(unknown_need, Escalation::Undecided)
}

/// Resolve a Real sign when no predicate-specific filter or exact callback
/// exists between structural inspection and bounded refinement.
///
/// Calling `certified_sign_until` once avoids the duplicate structural-facts
/// pass in the general resolver. If bounded refinement is inconclusive, the
/// same exact stages as in [`resolve_real_sign`] are still attempted before
/// any policy-authorized terminal approximation so approximate zero cannot
/// mask an exact nonzero result.
pub(crate) fn resolve_real_sign_direct(
    value: &Real,
    policy: PredicatePolicy,
    unknown_need: RefinementNeed,
) -> PredicateOutcome<Sign> {
    match value.certified_sign_until(PredicatePolicy::MAX_REFINEMENT_PRECISION) {
        CertifiedRealSign::Known { sign, certificate } => {
            let stage = match certificate {
                RealSignCertificate::StructuralFacts | RealSignCertificate::ExactZeroScale => {
                    crate::trace_dispatch!(
                        "hyperlimit",
                        "resolve_real_sign_direct",
                        "structural-real-facts"
                    );
                    Escalation::Structural
                }
                RealSignCertificate::BoundedRefinement { .. } => {
                    crate::trace_dispatch!(
                        "hyperlimit",
                        "resolve_real_sign_direct",
                        "real-refinement"
                    );
                    Escalation::Refined
                }
            };
            PredicateOutcome::decided(map_real_sign(sign), Certainty::Exact, stage)
        }
        CertifiedRealSign::Unknown { .. } => {
            if let Some(sign) = exact_rational_normal_form_sign(value) {
                crate::trace_dispatch!(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "exact-normal-form"
                );
                return PredicateOutcome::decided(sign, Certainty::Exact, Escalation::Exact);
            }
            if let Some(sign) = value.quadratic_tower_sign() {
                crate::trace_dispatch!("hyperlimit", "resolve_real_sign_direct", "quadratic-tower");
                return PredicateOutcome::decided(
                    map_real_sign(sign),
                    Certainty::Exact,
                    Escalation::Exact,
                );
            }
            if let Some(sign) = value.radical_tower_sign() {
                crate::trace_dispatch!("hyperlimit", "resolve_real_sign_direct", "radical-tower");
                return PredicateOutcome::decided(
                    map_real_sign(sign),
                    Certainty::Exact,
                    Escalation::Exact,
                );
            }
            if let Some(sign) = extended_rational_normal_form_sign(value) {
                crate::trace_dispatch!(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "extended-normal-form"
                );
                return PredicateOutcome::decided(sign, Certainty::Exact, Escalation::Exact);
            }
            approximate_real_sign(value, policy).unwrap_or_else(|| {
                crate::trace_dispatch!("hyperlimit", "resolve_real_sign_direct", "unknown");
                PredicateOutcome::unknown(unknown_need, Escalation::Undecided)
            })
        }
    }
}

/// Ask the scalar's bounded normal-form recognizer for a rational value and order it against zero.
/// A declined recognition is not proof that the value is irrational.
fn exact_rational_normal_form_sign(value: &Real) -> Option<Sign> {
    rational_sign(value.exact_rational_normal_form()?)
}

/// The final exact stage, after the towers: one larger relation attempt.
/// Its declines cost more, so it never runs before a cheaper exact proof.
fn extended_rational_normal_form_sign(value: &Real) -> Option<Sign> {
    rational_sign(value.extended_rational_normal_form()?)
}

/// Return Some of the exact sign; the optional shape composes with recognizer failures.
/// The ordering assertion relies on finite rational ordering being total.
fn rational_sign(rational: hyperreal::Rational) -> Option<Sign> {
    let zero = hyperreal::Rational::zero();
    Some(
        match rational
            .partial_cmp(&zero)
            .expect("exact rational ordering is total")
        {
            core::cmp::Ordering::Less => Sign::Negative,
            core::cmp::Ordering::Equal => Sign::Zero,
            core::cmp::Ordering::Greater => Sign::Positive,
        },
    )
}

/// Expose already-known scalar sign facts with the caller's dispatch-stage label.
/// Nonzero knowledge without a direction is insufficient and returns None.
pub(crate) fn decide_real_sign(value: &Real, stage: Escalation) -> Option<PredicateOutcome<Sign>> {
    decide_sign_knowledge(value.known_sign(), stage)
}

/// Preserve a known sign and its certainty; trace and decline both unresolved forms.
fn decide_sign_knowledge(
    knowledge: SignKnowledge,
    stage: Escalation,
) -> Option<PredicateOutcome<Sign>> {
    match knowledge {
        SignKnowledge::Known { sign, certainty } => {
            crate::trace_dispatch!("hyperlimit", "decide_real_sign", "known-sign");
            Some(PredicateOutcome::decided(sign, certainty, stage))
        }
        SignKnowledge::NonZero => {
            crate::trace_dispatch!("hyperlimit", "decide_real_sign", "nonzero-no-sign");
            None
        }
        SignKnowledge::Unknown => {
            crate::trace_dispatch!("hyperlimit", "decide_real_sign", "unknown");
            None
        }
    }
}

/// Map only a decided payload while transporting certainty, stage and unknown hints unchanged.
/// The caller must ensure the mapping is justified by the original decision.
pub(crate) fn map_outcome<T, U>(
    outcome: PredicateOutcome<T>,
    map: impl FnOnce(T) -> U,
) -> PredicateOutcome<U> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(map(value), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Evaluate a composite predicate without allowing child certainty to vanish.
///
/// Composite classifiers often have several sufficient decision paths. Running
/// the strict policy first means a result reached without terminal
/// approximation keeps its original evidence. Only when strict evaluation is
/// undecided do we replay with the caller-authorized approximation and mark the
/// whole result approximate. This is reserved for composite implementations
/// whose internal reports do not carry per-child certainty.
///
/// The callback may run twice on the same captured state. It must implement the
/// same predicate under the supplied policy and tolerate warmed scalar caches.
/// A successful replay is marked Approximate/Refined regardless of its returned
/// labels; this conservatively avoids claiming stronger child evidence. An
/// unresolved replay is returned unchanged. This helper neither rolls back
/// callback side effects nor supplies a shared work budget.
pub(crate) fn resolve_composite_policy<T>(
    policy: PredicatePolicy,
    mut evaluate: impl FnMut(PredicatePolicy) -> PredicateOutcome<T>,
) -> PredicateOutcome<T> {
    if policy != PredicatePolicy::APPROXIMATE_512 {
        return evaluate(policy);
    }

    match evaluate(PredicatePolicy::STRICT) {
        decided @ PredicateOutcome::Decided { .. } => decided,
        PredicateOutcome::Unknown { .. } => match evaluate(policy) {
            PredicateOutcome::Decided { value, .. } => {
                PredicateOutcome::decided(value, Certainty::Approximate, Escalation::Refined)
            }
            unknown @ PredicateOutcome::Unknown { .. } => unknown,
        },
    }
}

/// Invoke a trusted exact predicate hook once and attach Exact certainty and stage.
fn exact_evaluation(exact: impl FnOnce() -> Option<Sign>) -> Option<PredicateOutcome<Sign>> {
    exact().map(|sign| {
        crate::trace_dispatch!("hyperlimit", "exact_evaluation", "decided");
        PredicateOutcome::decided(sign, Certainty::Exact, Escalation::Exact)
    })
}

/// Request scalar certification through precision -512 and mark a known result Refined.
/// This stage label records the helper used, even if scalar facts suffice internally.
fn refine_real_sign(value: &Real) -> Option<PredicateOutcome<Sign>> {
    match value.refine_sign_knowledge_until(PredicatePolicy::MAX_REFINEMENT_PRECISION) {
        SignKnowledge::Known { sign, certainty } => {
            crate::trace_dispatch!("hyperlimit", "refine_real_sign", "decided");
            Some(PredicateOutcome::decided(
                sign,
                certainty,
                Escalation::Refined,
            ))
        }
        SignKnowledge::NonZero | SignKnowledge::Unknown => {
            crate::trace_dispatch!("hyperlimit", "refine_real_sign", "unresolved");
            None
        }
    }
}

/// Apply the authorized terminal's enclosure rule and always qualify its result Approximate.
///
/// An interval strictly below or above zero yields that sign; every interval
/// containing zero yields Zero without proving equality. A missing permission
/// or unavailable scalar enclosure returns None. Even a separating enclosure
/// receives the terminal receipt here, rather than being promoted to Exact.
fn approximate_real_sign(value: &Real, policy: PredicatePolicy) -> Option<PredicateOutcome<Sign>> {
    let precision = policy.final_approximation_precision()?;
    let [lower, upper] = value.certified_rational_interval(precision)?;
    let zero = hyperreal::Rational::zero();
    let sign = if upper < zero {
        Sign::Negative
    } else if lower > zero {
        Sign::Positive
    } else {
        Sign::Zero
    };
    crate::trace_dispatch!("hyperlimit", "approximate_real_sign", "decided");
    Some(PredicateOutcome::decided(
        sign,
        Certainty::Approximate,
        Escalation::Refined,
    ))
}

/// Apply the structural sum filter to the small borrowed arrays used by
/// determinant and plane predicates. Retain the supplied term order.
#[inline(always)]
pub(crate) fn signed_term_filter(terms: &[(&Real, Sign)]) -> Option<PredicateOutcome<Sign>> {
    signed_term_filter_iter(terms.iter().copied())
}

/// Decide an all-zero or uniform-sign sum using constant auxiliary storage.
///
/// Inspect each structural sign before applying its multiplier, even for
/// a zero multiplier. Stop at the first missing fact. Mixed signs still
/// require visiting later terms in order so those facts and dispatch events
/// are observed before declining. Never compare magnitudes here.
#[inline]
pub(crate) fn signed_term_filter_iter<'a>(
    terms: impl Iterator<Item = (&'a Real, Sign)>,
) -> Option<PredicateOutcome<Sign>> {
    let mut first = Sign::Zero;
    let mut mixed = false;
    for (term, multiplier) in terms {
        let Some(sign) = signed_nonzero_term(term, multiplier)? else {
            continue;
        };
        if first == Sign::Zero {
            first = sign;
        } else {
            mixed |= sign != first;
        }
    }

    if mixed {
        crate::trace_dispatch!("hyperlimit", "signed_term_filter", "mixed-signs");
        return None;
    }
    if first == Sign::Zero {
        crate::trace_dispatch!("hyperlimit", "signed_term_filter", "all-zero");
    } else {
        crate::trace_dispatch!("hyperlimit", "signed_term_filter", "same-sign");
    }
    Some(PredicateOutcome::decided(
        first,
        Certainty::Filtered,
        Escalation::Filter,
    ))
}

/// Return None for unknown sign, Some(None) for an omitted zero, or the signed nonzero term.
/// Structural zero is checked before sign multiplication, preserving predicate order.
#[inline(always)]
fn signed_nonzero_term(term: &Real, multiplier: Sign) -> Option<Option<Sign>> {
    let facts = term.structural_facts();
    if matches!(facts.zero, ZeroKnowledge::Zero) {
        crate::trace_dispatch!("hyperlimit", "signed_term_filter", "zero-term");
        return Some(None);
    }

    let sign = facts.sign.map(crate::real::map_real_sign)?;
    let sign = multiply_sign(sign, multiplier);
    if sign == Sign::Zero {
        crate::trace_dispatch!("hyperlimit", "signed_term_filter", "zero-after-multiplier");
        return Some(None);
    }
    Some(Some(sign))
}

/// Multiply mathematical signs, with zero absorbing and two negatives positive.
#[inline(always)]
fn multiply_sign(left: Sign, right: Sign) -> Sign {
    match (left, right) {
        (Sign::Zero, _) | (_, Sign::Zero) => Sign::Zero,
        (Sign::Positive, Sign::Positive) | (Sign::Negative, Sign::Negative) => Sign::Positive,
        (Sign::Positive, Sign::Negative) | (Sign::Negative, Sign::Positive) => Sign::Negative,
    }
}

#[cfg(test)]
/// Regression witnesses for dispatch order, terminal permission and retained symbolic identities.
mod tests {
    use super::*;
    use hyperreal::Rational;

    /// Retain the now-recognized Pythagorean identity beside an unresolved angle-addition control.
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

    #[test]
    /// Check short and longer sums, zero multipliers and structural-zero omission.
    fn signed_term_filter_decides_same_sign_terms_without_magnitude() {
        let large = Real::from(10);
        let small = Real::from(1);

        assert_eq!(
            signed_term_filter(&[(&large, Sign::Positive), (&small, Sign::Positive)]),
            Some(PredicateOutcome::decided(
                Sign::Positive,
                Certainty::Filtered,
                Escalation::Filter
            ))
        );

        assert_eq!(
            signed_term_filter(&[
                (&large, Sign::Positive),
                (&small, Sign::Positive),
                (&large, Sign::Positive),
                (&small, Sign::Positive),
                (&large, Sign::Positive),
            ]),
            Some(PredicateOutcome::decided(
                Sign::Positive,
                Certainty::Filtered,
                Escalation::Filter,
            ))
        );
        assert_eq!(
            signed_term_filter(&[(&large, Sign::Zero)]),
            Some(PredicateOutcome::decided(
                Sign::Zero,
                Certainty::Filtered,
                Escalation::Filter,
            ))
        );
        assert_eq!(
            signed_term_filter(&[(&Real::zero(), Sign::Positive)]),
            Some(PredicateOutcome::decided(
                Sign::Zero,
                Certainty::Filtered,
                Escalation::Filter,
            ))
        );
    }

    #[test]
    /// Require mixed signs to decline even when a numerical magnitude comparison would be easy.
    fn signed_term_filter_leaves_mixed_signs_to_exact_pipeline() {
        let large = Real::from(10);
        let small = Real::from(1);

        assert_eq!(
            signed_term_filter(&[(&large, Sign::Positive), (&small, Sign::Negative)]),
            None
        );
    }

    #[test]
    /// Check trusted callback precedence and declines for unsigned nonzero or unknown facts.
    /// The deliberately supplied callback signs test dispatch, not a proof about pi.
    fn resolve_real_sign_uses_exact_evaluation_callback() {
        // Use a deliberately tight rational approximation to pi so cheap
        // structural Real facts cannot decide the sign before the predicate-level
        // exact callback is reached.
        let value = Real::pi() - Real::new(Rational::fraction(103_993, 33_102).unwrap());

        assert_eq!(
            resolve_real_sign(
                &value,
                PredicatePolicy::STRICT,
                || None,
                || Some(Sign::Positive),
                RefinementNeed::ExactArithmetic,
            ),
            PredicateOutcome::decided(Sign::Positive, Certainty::Exact, Escalation::Exact)
        );

        let filtered =
            PredicateOutcome::decided(Sign::Negative, Certainty::Filtered, Escalation::Filter);
        assert_eq!(
            resolve_real_sign(
                &value,
                PredicatePolicy::STRICT,
                || Some(filtered),
                Option::<Sign>::default,
                RefinementNeed::ExactArithmetic,
            ),
            filtered
        );

        assert_eq!(
            decide_sign_knowledge(SignKnowledge::NonZero, Escalation::Structural),
            None
        );
        assert_eq!(
            decide_sign_knowledge(SignKnowledge::Unknown, Escalation::Structural),
            None
        );
    }

    #[test]
    /// Check strict non-decision, qualified terminal signs and two calls on unresolved composite replay.
    fn terminal_approximation_is_policy_controlled_and_reports_its_certainty() {
        // This exact identity deliberately remains outside bounded structural
        // normalization so only the terminal policy may consume it.
        let value = terminally_unresolved_zero();

        assert!(matches!(
            resolve_real_sign_direct(
                &value,
                PredicatePolicy::STRICT,
                RefinementNeed::RealRefinement,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert_eq!(
            resolve_real_sign_direct(
                &value,
                PredicatePolicy::APPROXIMATE_512,
                RefinementNeed::RealRefinement,
            ),
            PredicateOutcome::decided(Sign::Zero, Certainty::Approximate, Escalation::Refined,)
        );

        assert_eq!(
            approximate_real_sign(&Real::from(-1), PredicatePolicy::APPROXIMATE_512),
            Some(PredicateOutcome::decided(
                Sign::Negative,
                Certainty::Approximate,
                Escalation::Refined,
            ))
        );
        assert_eq!(
            approximate_real_sign(&Real::from(1), PredicatePolicy::APPROXIMATE_512),
            Some(PredicateOutcome::decided(
                Sign::Positive,
                Certainty::Approximate,
                Escalation::Refined,
            ))
        );

        let mut calls = 0;
        let unknown = resolve_composite_policy(PredicatePolicy::APPROXIMATE_512, |_| {
            calls += 1;
            PredicateOutcome::<Sign>::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
        });
        assert_eq!(calls, 2);
        assert!(matches!(unknown, PredicateOutcome::Unknown { .. }));
    }

    /// Exact half-angle equality and either sign one binary step of size
    /// 2⁻⁶⁰⁰ away must survive the -512 refinement boundary. Reconstruct
    /// each residual separately so the first resolver cannot prime the other.
    #[test]
    fn half_angle_precedes_terminal_approximation() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for (n, expected) in [(-1, Sign::Negative), (0, Sign::Zero), (1, Sign::Positive)] {
                for (direct, nested) in [(false, false), (true, false), (false, true), (true, true)]
                {
                    let atan = Real::from(Rational::fraction(3, 4).unwrap())
                        .atan()
                        .unwrap();
                    let angle =
                        ((atan - (Real::pi() / Real::from(2)).unwrap()) / Real::from(2)).unwrap();
                    let root = Real::from(5).sqrt().unwrap();
                    // 5 sin(a) = −√5, 5 cos(a) = 2√5. Halve again to
                    // retain a nested root with 10 sin²(a/2) = 5 − 2√5.
                    let zero = if nested {
                        let s = (angle / Real::from(2)).unwrap().sin();
                        Real::from(10) * (&s * &s) - Real::from(5) + Real::from(2) * root
                    } else {
                        Real::from(5) * angle.sin() + root
                    };
                    let residual = zero + Real::from(n) * Real::from(2).powi_i64(-600).unwrap();
                    let need = RefinementNeed::RealRefinement;
                    let resolve = || {
                        if direct {
                            resolve_real_sign_direct(&residual, policy, need)
                        } else {
                            resolve_real_sign(&residual, policy, || None, || None, need)
                        }
                    };
                    #[cfg(feature = "dispatch-trace")]
                    let outcome = {
                        use hyperreal::dispatch_trace as trace;
                        trace::reset();
                        let outcome = trace::with_recording(resolve);
                        let paths = trace::take_trace();
                        let name = if direct {
                            "resolve_real_sign_direct"
                        } else {
                            "resolve_real_sign"
                        };
                        assert_eq!(
                            paths.path_count("hyperlimit", name, "radical-tower"),
                            u64::from(nested)
                        );
                        assert_eq!(
                            paths.path_count("hyperlimit", name, "structural-real-facts"),
                            u64::from(!nested)
                        );
                        assert_eq!(
                            paths.path_count("hyperlimit", "approximate_real_sign", "decided"),
                            0
                        );
                        outcome
                    };
                    #[cfg(not(feature = "dispatch-trace"))]
                    let outcome = resolve();
                    let stage = if nested {
                        Escalation::Exact
                    } else {
                        Escalation::Structural
                    };
                    assert_eq!(
                        outcome,
                        PredicateOutcome::decided(expected, Certainty::Exact, stage)
                    );
                }
            }
        }
    }

    #[test]
    /// Preserve cancellation to a positive 2^-600 value and its current structural exact decision.
    /// This fixture no longer requires the later normal-form stage to be reached.
    fn general_resolver_normalizes_exact_rationals_before_approximation() {
        let root_two = Real::from(2).sqrt().unwrap();
        let root_two_over_pi = (root_two.clone() / Real::pi()).unwrap();
        let half = (Real::from(1) / Real::from(2)).unwrap();
        let shared_offset = root_two.clone() * Real::from(3) + half;
        let contact = (((root_two.clone() * Real::from(4) - shared_offset.clone()) * Real::pi())
            * root_two_over_pi.clone()
            / Real::from(4))
        .unwrap();
        let domain = (((root_two * Real::from(2) - shared_offset) * Real::pi()) * root_two_over_pi
            / Real::from(4))
        .unwrap()
            + Real::from(1);
        let tiny = Real::from(2).powi_i64(-600).unwrap();
        let positive = contact - domain + tiny;

        assert_eq!(
            resolve_real_sign(
                &positive,
                PredicatePolicy::APPROXIMATE_512,
                || None,
                || None,
                RefinementNeed::RealRefinement,
            ),
            PredicateOutcome::decided(Sign::Positive, Certainty::Exact, Escalation::Structural)
        );

        assert_eq!(
            exact_rational_normal_form_sign(&Real::from(-1)),
            Some(Sign::Negative)
        );
    }

    /// Mixed signs cannot skip later structural work. An unknown term
    /// stops the scan even when its multiplier would erase it.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn mixed_terms_visit_zeros_until_the_first_unknown() {
        use hyperreal::dispatch_trace as trace;
        let one = Real::one();
        let zero = Real::zero();
        let unknown = terminally_unresolved_zero();
        let terms = [
            (&one, Sign::Positive),
            (&one, Sign::Negative),
            (&zero, Sign::Positive),
            (&one, Sign::Zero),
            (&unknown, Sign::Zero),
            (&zero, Sign::Negative),
        ];
        for (len, mixed) in [(4, 1), (6, 0)] {
            trace::reset();
            assert_eq!(
                trace::with_recording(|| signed_term_filter(&terms[..len])),
                None
            );
            let rows = trace::take_trace();
            let count = |path| rows.path_count("hyperlimit", "signed_term_filter", path);
            assert_eq!(count("zero-term"), 1);
            assert_eq!(count("zero-after-multiplier"), 1);
            assert_eq!(count("mixed-signs"), mixed);
            assert_eq!(rows.layer_count("hyperlimit"), 2 + mixed);
        }
    }
}
