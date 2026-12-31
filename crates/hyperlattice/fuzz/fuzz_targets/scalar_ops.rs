//! Fuzz selected scalar operations and algebraic identities from exact dyadic seeds.
//!
//! A Complex seed supplies two exact scalar components. Calls all four
//! ownership combinations of binary arithmetic, selected unary/transcendental APIs,
//! checked reciprocals, integer powers, and structural/lossy queries. General powers
//! use half-integer exponents from -4 to 4; the integer-power list also includes an
//! input i8 exponent. Seeds can span the finite binary64 range, so input magnitudes
//! and nested evaluation cost are not small merely because exponents are bounded.
//!
//! Dyadic cancellation must yield a known zero. The quotient checks
//! require division by zero or exact reconstruction, as appropriate. These
//! identities share arithmetic with the implementation. Discarded calls
//! test panic resistance only. Input length bounds neither total work
//! nor memory use.
//!
//! The manual decoder retains Arbitrary's zero lower size hint. Unit
//! tests replay decoded fixtures through the same callback body. The
//! generated libFuzzer entry points are present only in driver builds.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(input: Input) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

#[path = "../support.rs"]
mod support;
use support::check_division;

use arbitrary::Arbitrary;
use hyperlattice::{
    Complex, Problem, Real, ZeroKnowledge, reciprocal_checked, reciprocal_ref_checked,
};
#[cfg(not(test))]
use libfuzzer_sys::fuzz_target;

/// Decoded controls for this target; field order determines input consumption and the generated fixtures.
#[derive(Debug)]
struct Input {
    /// First exact dyadic/integer seed, decoded before b.
    a: Real,
    /// Second exact dyadic/integer seed; zero and large finite magnitudes are permitted.
    b: Real,
    /// Full i8 exponent (-128..=127); also selects half-integer general-power exponents via remainder modulo 17.
    exp: i8,
}

impl<'a> Arbitrary<'a> for Input {
    /// Generate fields in declaration order from one cursor, propagating the first error.
    ///
    /// No custom size hint is supplied; current primitive decoding can zero-pad short
    /// input, including synthesizing all-zero operands from an empty byte slice.
    fn arbitrary(u: &mut arbitrary::Unstructured<'a>) -> arbitrary::Result<Self> {
        // The aggregate decoder consumes two coordinates in order.
        let Complex { re: a, im: b } = Complex::arbitrary(u)?;
        Ok(Self {
            a,
            b,
            exp: i8::arbitrary(u)?,
        })
    }
}

#[cfg(not(test))]
fuzz_target!(|input: Input| {
    scalar_fuzz(input);
});

/// Run the listed scalar calls, then exact identities and conservative structural consistency assertions.
///
/// Check exact reciprocal and quotient products and the integer-power
/// domain, including zero to nonpositive powers. Sign refinement and
/// lossy exports are exercised without accuracy assertions.
fn scalar_fuzz(input: Input) {
    let Input { a, b, exp } = input;

    // ── No-panic: owned and borrowed arithmetic ──────────────────────────────
    // Every ownership combination is exercised so all four impl variants are hit.
    let _ = a.clone() + b.clone();
    let _ = a.clone() - b.clone();
    let _ = a.clone() * b.clone();
    let _ = a.clone() / b.clone();
    let _ = &a + &b;
    let _ = &a - &b;
    let _ = &a * &b;
    check_division(&a / &b, b == Real::zero(), |q| assert_eq!(q * &b, a));
    let _ = a.clone() + &b;
    let _ = a.clone() - &b;
    let _ = a.clone() * &b;
    let _ = a.clone() / &b;
    let _ = &a + b.clone();
    let _ = &a - b.clone();
    let _ = &a * b.clone();
    let _ = &a / b.clone();
    let _ = -a.clone();

    // ── No-panic: unary operations ───────────────────────────────────────────
    let _ = a.clone().inverse();
    let _ = a.inverse_ref();
    let _ = a.clone().sqrt();
    let _ = a.clone().exp();
    let _ = a.clone().ln();
    let _ = a.clone().log10();
    let _ = a.clone().sin();
    let _ = a.clone().cos();
    let _ = a.clone().tan();
    let _ = a.clone().asin();
    let _ = a.clone().acos();
    let _ = a.clone().atan();
    let _ = a.clone().asinh();
    let _ = a.clone().acosh();
    let _ = a.clone().atanh();
    // Keep general powers representative without allowing an arbitrary exact
    // integer exponent to allocate gigabytes before the remaining API is
    // exercised. Half-integers cover both integer and rational exponent paths.
    let pow_exponent = f64::from(i16::from(exp).rem_euclid(17) - 8) / 2.0;
    let pow_exponent = Real::try_from(pow_exponent).expect("finite dyadic exponent");
    let _ = a.clone().pow(pow_exponent);

    // ── Domain: checked reciprocals and hyperbolic operations ──────────────
    let reciprocal = reciprocal_checked(a.clone());
    assert_eq!(reciprocal, reciprocal_ref_checked(&a));
    let zero_base = a == Real::zero();
    check_division(reciprocal, zero_base, |q| assert_eq!(q * &a, Real::one()));
    let _ = Real::sinh(a.clone());
    let _ = Real::cosh(a.clone());
    let _ = Real::tanh(a.clone());

    // ── Domain: powi with a range of exponents ────────────────────────────
    for e in [0_i64, 1, 2, 3, 4, 5, -1, -2, -3, i64::from(exp)] {
        let power = Real::powi_i64(a.clone(), e);
        if zero_base && e <= 0 {
            assert_eq!(power, Err(Problem::NotANumber));
        } else {
            let value = power.expect("defined integer power");
            if e == 0 {
                assert_eq!(value, Real::one());
            }
        }
    }

    // ── No-panic: query and classification methods ───────────────────────────
    let _ = a.zero_status();
    let _ = a.structural_facts();
    let _ = a.to_f64_lossy();
    let _ = a.definitely_zero();
    let _ = a.refine_sign_until(0);
    let _ = a.refine_sign_until(53);

    // ── Invariant: double negation is exact identity ─────────────────────────
    assert_eq!(-(-a.clone()), a, "double negation must be identity");

    // ── Invariant: dyadic cancellation is exact ──
    assert_eq!(
        (a.clone() + (-a.clone())).zero_status(),
        ZeroKnowledge::Zero,
        "a + (-a) must be known zero"
    );

    // ── Invariant: commutativity ─────────────────────────────────────────────
    assert_eq!(
        a.clone() + b.clone(),
        b.clone() + a.clone(),
        "addition must be commutative"
    );
    assert_eq!(
        a.clone() * b.clone(),
        b.clone() * a.clone(),
        "multiplication must be commutative"
    );

    // ── Invariant: owned and borrowed operators agree ────────────────────────
    // These ownership forms are compared through the same scalar arithmetic API.
    assert_eq!(
        a.clone() + b.clone(),
        a.clone() + &b,
        "Real + Real must equal Real + &Real"
    );
    assert_eq!(
        a.clone() * b.clone(),
        a.clone() * &b,
        "Real * Real must equal Real * &Real"
    );

    // ── Invariant: additive identity ─────────────────────────────────────────
    let zero = Real::zero();
    let one = Real::one();
    assert_eq!(a.clone() + zero.clone(), a, "a + 0 must equal a");
    assert_eq!(zero.clone() + a.clone(), a, "0 + a must equal a");

    // ── Invariant: multiplicative identity ───────────────────────────────────
    assert_eq!(a.clone() * one.clone(), a, "a * 1 must equal a");
    assert_eq!(one.clone() * a.clone(), a, "1 * a must equal a");

    // ── Invariant: zero annihilator ──────────────────────────────────────────
    // Multiplication by exact zero must yield a structurally definite zero.
    assert!(
        (a.clone() * zero.clone()).definitely_zero(),
        "a * 0 must be exactly zero"
    );

    // ── Invariant: zero_status and definitely_zero consistency ───────────────
    let expected = if zero_base {
        ZeroKnowledge::Zero
    } else {
        ZeroKnowledge::NonZero
    };
    assert_eq!(a.zero_status(), expected);
    assert_eq!(a.definitely_zero(), zero_base);

    // ── Invariant: Real::powi_i64(a, 1) is the identity ────────────────────────────────
    match Real::powi_i64(a.clone(), 1) {
        Ok(result) => assert_eq!(result, a, "Real::powi_i64(a, 1) must equal a"),
        Err(e) => panic!("Real::powi_i64(a, 1) must always succeed; got {e:?}"),
    }

    // ── Invariant: Real::powi_i64(a, 2) equals a * a ──────────────────────────────────
    // Both paths route through mul_refs on identical operands so results must
    // compare equal as Real values; this is not a serialized-bit comparison.
    let a_squared = a.clone() * a.clone();
    match Real::powi_i64(a.clone(), 2) {
        Ok(result) => assert_eq!(result, a_squared, "Real::powi_i64(a, 2) must equal a * a"),
        Err(e) => panic!("Real::powi_i64(a, 2) must always succeed; got {e:?}"),
    }
}

/// Replay zero padding, signed integers, a negative power, nonfinite
/// sanitization and a subnormal through the actual scalar decoder.
#[test]
fn replay_scalar_domains() {
    use arbitrary::Unstructured;
    assert_eq!(Input::size_hint(0).0, 0);
    scalar_fuzz(Input::arbitrary_take_rest(Unstructured::new(&[])).unwrap());

    let mut bytes = support::integer_bytes(&[-3, 5]);
    bytes.push(128);
    let input = Input::arbitrary_take_rest(Unstructured::new(&bytes)).unwrap();
    assert_eq!(
        (&input.a, &input.b, input.exp),
        (&Real::from(-3), &Real::from(5), i8::MIN)
    );
    scalar_fuzz(input);

    for bits in [
        f64::NAN.to_bits(),
        f64::INFINITY.to_bits(),
        f64::NEG_INFINITY.to_bits(),
        (-0.0_f64).to_bits(),
    ] {
        let mut bytes = vec![0];
        bytes.extend(bits.to_le_bytes());
        bytes.push(0);
        bytes.extend(1_u64.to_le_bytes());
        bytes.push(127);
        let input = Input::arbitrary_take_rest(Unstructured::new(&bytes)).unwrap();
        assert_eq!(input.a, Real::zero());
        assert_eq!(input.b, Real::try_from(f64::from_bits(1)).unwrap());
        assert_eq!(input.exp, 127);
        scalar_fuzz(input);
    }
}
