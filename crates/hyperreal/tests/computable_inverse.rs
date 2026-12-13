//! Admission of native reciprocal recipes for defined operands with caller-selected precision.
use hyperreal::{Computable, Problem, Rational, RealSign, ZeroKnowledge};
use std::sync::{Arc, atomic::AtomicBool};

/// Reject exact and constructed zeros before exposing an evaluable reciprocal node.
#[test]
fn proved_zero_is_a_domain_error() {
    for zero in [
        Computable::zero(),
        Computable::pi().add(Computable::pi().negate()),
    ] {
        let result = zero.inverse_until(-64);
        match result {
            Err(Problem::DivideByZero) => (),
            Err(error) => panic!("unexpected error {error}"),
            Ok(node) => panic!("invalid reciprocal evaluated to {}", node.approx(0)),
        }
    }
}

/// Compose signed exact thirds with the result of admission and recover one.
#[test]
fn signed_nonzero_inputs_produce_consumable_reciprocals() {
    for numerator in [-5, 5] {
        let value = Computable::rational(Rational::fraction(numerator, 3).unwrap());
        let inverse = value.clone().inverse_until(-32).unwrap();
        let expected = Computable::rational(Rational::fraction(3 * numerator.signum(), 5).unwrap());
        assert_eq!(
            inverse.try_compare_to_until(&expected, -32),
            Some(std::cmp::Ordering::Equal)
        );
        assert_eq!(inverse.multiply(value).approx(-8), 256.into());
    }
}

/// Monotonicity of exp makes the difference positive even when a shallow query cannot separate it.
#[test]
fn undecided_domain_can_be_retried_with_finer_precision() {
    let tiny = Rational::from_bigint_fraction(1.into(), num::BigUint::from(1u8) << 400).unwrap();
    let shifted = Computable::pi().add(Computable::rational(tiny)).exp();
    let value = shifted.add(Computable::pi().exp().negate());
    // The single perturbed exponential admits a structural nonzero proof.
    assert!(value.inverse_until(-32).is_ok());
    let tiny = Rational::from_bigint_fraction(1.into(), num::BigUint::from(1u8) << 5000).unwrap();
    let left = Computable::pi()
        .add(Computable::rational(&tiny + &tiny))
        .exp();
    let right = Computable::pi().add(Computable::rational(tiny)).exp();
    let value = left.add(right.negate());
    assert!(matches!(
        value.clone().inverse_until(-32),
        Err(Problem::UnknownZero)
    ));
    let inverse = value.clone().inverse_until(-6144).unwrap();
    assert_eq!(inverse.sign_until(-32), Some(RealSign::Positive));
    assert_eq!(inverse.multiply(value).approx(-8), 256.into());
}

/// A stopped attempt leaves the source available for a later independent request.
#[test]
fn stopped_admission_returns_cancellation_and_allows_retry() {
    let mut value = Computable::rational(Rational::new(4));
    value.abort(Arc::new(AtomicBool::new(true)));
    assert!(matches!(
        value.clone().inverse_until(-64),
        Err(Problem::Cancelled)
    ));
    let signal = Arc::new(AtomicBool::new(false));
    value.abort(signal.clone());
    let inverse = value.inverse_until(-64).unwrap();
    assert_eq!(inverse.approx(-8), 64.into());
    signal.store(true, std::sync::atomic::Ordering::Relaxed);
    assert!(matches!(
        inverse.inverse_until(-64),
        Err(Problem::Cancelled)
    ));
}

/// A stopped exponential can return a zero placeholder. Its enclosing sum must
/// keep that partial sample out of the sign cache consumed by reciprocal admission.
#[test]
fn stopped_sign_sample_cannot_poison_later_reciprocal() {
    // exp(1/4) > 1 + 1/4, hence 100 exp(1/4) - 123 > 2.
    let exp = Computable::rational(Rational::fraction(1, 4).unwrap()).exp();
    let clean = exp
        .multiply(Computable::rational(Rational::new(100)))
        .add(Computable::rational(Rational::new(-123)));
    let mut stopped = clean.clone();
    stopped.abort(Arc::new(AtomicBool::new(true)));
    let interrupted = stopped.sign_until(-32);
    let inverse = clean.inverse_until(-64).unwrap();
    assert_eq!(inverse.sign_until(-64), Some(RealSign::Positive));
    // 5/4 < exp(1/4) < 4/3 bounds the reciprocal between 3/31 and 1/2.
    let sample = inverse.approx(-8);
    assert!(sample >= 24.into() && sample <= 128.into());
    assert!(matches!(interrupted, None | Some(RealSign::Positive)));
}

/// An unchecked reciprocal of zero has no real sign or magnitude. Repeating
/// either structural query on a shared node must preserve that lack of evidence.
#[test]
fn unchecked_zero_reciprocal_never_acquires_a_zero_certificate() {
    for facts_first in [false, true] {
        let zero = Computable::zero();
        assert!(matches!(
            zero.clone().inverse_until(-32),
            Err(Problem::DivideByZero)
        ));
        let invalid = zero.inverse();
        if !facts_first {
            assert_eq!(invalid.zero_status(), ZeroKnowledge::Unknown);
        }
        let shared = invalid.clone();
        for value in [&invalid, &shared] {
            let facts = value.structural_facts();
            assert_eq!(facts.sign, None);
            assert_eq!(facts.zero, ZeroKnowledge::Unknown);
            assert_eq!(facts.magnitude, None);
            assert!(!facts.exact_rational);
            assert_eq!(value.zero_status(), ZeroKnowledge::Unknown);
        }
        assert!(std::panic::catch_unwind(|| invalid.approx(0)).is_err());
        assert_eq!(invalid.zero_status(), ZeroKnowledge::Unknown);
    }
}
