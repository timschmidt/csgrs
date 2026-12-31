//! Strict decisions for unit-circle identities, reflected angles and policy boundaries.
//!
//! The ordinary rational normal form declines the degree-ten zero. The strict
//! predicate must nevertheless prove it exactly. The assertions leave the
//! successful dispatch stage unconstrained. A separate angle-addition identity
//! exercises an unresolved strict result and an approximate-policy receipt.

use std::cmp::Ordering;

use hyperlimit::{
    Certainty, Escalation, PredicateOutcome, PredicatePolicy, RefinementNeed, Sign,
    classify_real_sign, compare_reals,
};
use hyperreal::{Rational, Real};

/// Shared sine addition identity outside the current proof frontier.
#[path = "../src/test_support/terminal.rs"]
mod terminal;

/// Return sine and cosine of exactly 1/10000 degree, or `pi/1800000` radians.
fn tiny_turn() -> (Real, Real) {
    let angle = Real::new(Rational::fraction(1, 10_000).unwrap()).to_radians();
    (angle.clone().sin(), angle.cos())
}

/// Construct `(sin^2 + cos^2)^5`, exactly one, with formal degree ten in sine/cosine.
///
/// The shared squared subexpression retains the product construction under test.
fn unit_circle_fifth_power() -> Real {
    let (sine, cosine) = tiny_turn();
    let circle = &sine * &sine + &cosine * &cosine;
    let squared = &circle * &circle;
    &squared * &squared * &circle
}

/// Extract a decided value only after requiring Exact certainty; panic on uncertainty.
fn decided<T: std::fmt::Debug>(outcome: PredicateOutcome<T>) -> T {
    match outcome {
        PredicateOutcome::Decided {
            value, certainty, ..
        } => {
            assert_eq!(certainty, Certainty::Exact);
            value
        }
        PredicateOutcome::Unknown { .. } => panic!("predicate must decide"),
    }
}

/// Check exact zero/equality after ordinary normal-form decline, and signs of offsets.
///
/// The offsets are exactly plus and minus `2^-60`. No assertion selects which
/// strict decision stage succeeds.
#[test]
fn degree_ten_unit_circle_zeros_decide_under_strict() {
    let zero = unit_circle_fifth_power() - Real::one();
    // The ordinary normal form declines at its degree limit.
    assert_eq!(zero.exact_rational_normal_form(), None);
    assert_eq!(
        decided(classify_real_sign(&zero, PredicatePolicy::STRICT)),
        Sign::Zero
    );
    assert_eq!(
        decided(compare_reals(
            &unit_circle_fifth_power(),
            &Real::one(),
            PredicatePolicy::STRICT
        )),
        Ordering::Equal
    );
    // Nonzero offsets of plus and minus 2^-60 keep their exact signs.
    for (numerator, sign) in [(-1, Sign::Negative), (1, Sign::Positive)] {
        let offset = Real::new(Rational::fraction(numerator, 1_u64 << 60).unwrap());
        let value = unit_circle_fifth_power() - Real::one() + offset;
        assert_eq!(
            decided(classify_real_sign(&value, PredicatePolicy::STRICT)),
            sign
        );
    }
}

/// Require strict uncertainty for the angle-addition zero at `e + 1`.
///
/// A terminal zero must retain its qualification and leave a later
/// strict query unresolved. Both refusals request real refinement.
#[test]
fn identities_outside_the_extended_attempt_stay_undecided() {
    let zero = terminal::terminally_unresolved_zero();
    let unknown = PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided);
    assert_eq!(classify_real_sign(&zero, PredicatePolicy::STRICT), unknown);
    assert_eq!(
        classify_real_sign(&zero, PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::decided(Sign::Zero, Certainty::Approximate, Escalation::Refined)
    );
    assert_eq!(classify_real_sign(&zero, PredicatePolicy::STRICT), unknown);
}

/// The original overflowing cyclotomic-order witness is positive by its angle
/// domain. Declining that optional proof must preserve exact sign decisions after
/// repeated queries and strict/approximate/strict policy transitions.
#[test]
fn oversized_turn_orders_preserve_exact_positive_signs() {
    let sine = Real::new(Rational::fraction(1, (1_u64 << 62) + 1).unwrap()).sin_pi();
    assert_eq!(sine.exact_rational_normal_form(), None);
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        assert_eq!(decided(classify_real_sign(&sine, policy)), Sign::Positive);
        assert_eq!(
            decided(compare_reals(&sine, &Real::zero(), policy)),
            Ordering::Greater
        );
    }
}

/// A policy-admitted nonzero value at the compact exponent boundary must produce
/// an exact reciprocal usable in the next predicate, under either policy.
#[test]
fn minimum_pi_exponent_policy_reciprocals_remain_exact_operands() {
    let mut base = Real::pi().inverse().unwrap();
    for _ in 0..15 {
        base = &base * &base;
    }
    for value in [base.clone(), base * Real::from(2).sqrt().unwrap()] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let inverse = decided(hyperlimit::reciprocal_real(&value, policy)).unwrap();
            assert_eq!(
                decided(compare_reals(&(&value * inverse), &Real::one(), policy)),
                Ordering::Equal
            );
        }
    }
}

/// A full table of mixed reflected longitudes has zero total sine.
/// Perturb the sum beyond the finite terminal's precision and require
/// exact signs in both policy orders, including after a warm comparison.
#[test]
fn mixed_reflections_distinguish_tiny_offsets() {
    let root = Real::from(2).sqrt().unwrap();
    let gap: Real = "1e-200".parse().unwrap();
    for first in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut sum = Real::zero();
        let mut reflected = Vec::new();
        for i in 1..=16 {
            let q = Real::new(Rational::fraction(i, 64).unwrap());
            let t = if i <= 8 { q * &root } else { q };
            reflected.push((Real::tau() - &t).sin());
            sum += t.sin();
        }
        for sine in reflected {
            sum += sine;
        }
        for policy in [
            first,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            assert_eq!(decided(classify_real_sign(&sum, policy)), Sign::Zero);
            assert_eq!(decided(compare_reals(&sum, &gap, policy)), Ordering::Less);
            assert_eq!(
                decided(compare_reals(&sum, &-&gap, policy)),
                Ordering::Greater
            );
        }
    }
}
