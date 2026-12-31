//! Fuzz selected Complex arithmetic and algebraic laws over dyadic coordinate seeds.
//!
//! The feature-gated aggregate generator supplies z then w. Calls four ownership
//! forms of complex arithmetic, owned-left scalar division, reciprocal/domain-checked
//! methods, conjugation/norms, powers at a fixed exponent list, and selected ^ forms.
//! Does not cover every complex API. Exact identities and ownership-result agreement
//! supplement calls whose Results are discarded; neither is an independent kernel.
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
use hyperlattice::{Complex, Problem, Real, ZeroKnowledge};
#[cfg(not(test))]
use libfuzzer_sys::fuzz_target;

/// Decoded controls for this target; field order determines input consumption and the generated fixtures.
#[derive(Debug)]
struct Input {
    /// First complex seed, with independently generated dyadic real/imaginary coordinates.
    z: Complex,
    /// Second complex seed, also used as a complex divisor and as the source of a real divisor.
    w: Complex,
}

impl<'a> Arbitrary<'a> for Input {
    /// Generate fields in declaration order from one cursor, propagating the first error.
    ///
    /// No custom size hint is supplied; current primitive decoding can zero-pad short
    /// input, including synthesizing all-zero operands from an empty byte slice.
    fn arbitrary(u: &mut arbitrary::Unstructured<'a>) -> arbitrary::Result<Self> {
        Ok(Self {
            z: Arbitrary::arbitrary(u)?,
            w: Arbitrary::arbitrary(u)?,
        })
    }
}

#[cfg(not(test))]
fuzz_target!(|input: Input| {
    complex_fuzz(input);
});

/// Run the selected complex operations and assertions using the two decoded seeds.
///
/// The norm product must have a known zero imaginary component.
/// A zero base gives NotANumber at exponent zero and DivideByZero
/// for negative exponents. Every other sampled power must succeed.
fn complex_fuzz(input: Input) {
    let Input { z, w } = input;

    // ── No-panic: owned and borrowed arithmetic ──────────────────────────────
    let _ = z.clone() + w.clone();
    let _ = z.clone() - w.clone();
    let _ = z.clone() * w.clone();
    let _ = z.clone() / w.clone();
    let _ = &z + &w;
    let _ = &z - &w;
    let _ = &z * &w;
    let _ = &z / &w;
    let _ = z.clone() + &w;
    let _ = z.clone() - &w;
    let _ = z.clone() * &w;
    let _ = z.clone() / &w;
    let _ = &z + w.clone();
    let _ = &z - w.clone();
    let _ = &z * w.clone();
    let _ = &z / w.clone();
    let _ = -z.clone();
    let _ = -&z;

    // ── No-panic: scalar divisor ─────────────────────────────────────────────
    let _ = z.clone() / w.re.clone();
    let _ = z.clone() / &w.re;

    // ── Domain: reciprocal and checked variants ─────────────────────────────
    let zero_base = z == Complex::zero();
    let reciprocal = z.clone().reciprocal_checked();
    assert_eq!(reciprocal, z.clone().reciprocal());
    check_division(reciprocal, zero_base, |q| {
        assert_eq!(q * &z, Complex::one())
    });

    // ── Domain: division with checked denominator ──────────────────────────
    let quotient = z.clone().div_checked(w.clone());
    assert_eq!(quotient, &z / &w);
    check_division(quotient, w == Complex::zero(), |q| assert_eq!(q * &w, z));
    check_division(
        z.clone().div_real_checked(w.re.clone()),
        w.re == Real::zero(),
        |q| {
            assert_eq!(q.re * &w.re, z.re);
            assert_eq!(q.im * &w.re, z.im);
        },
    );

    // ── No-panic: norm and conjugate ─────────────────────────────────────────
    let _ = z.norm_squared();
    let _ = z.clone().conjugate();

    // ── Domain: powi across a range of exponents ───────────────────────────
    for e in [0_i64, 1, 2, 3, 4, 5, -1, -2, -3, 7, -7] {
        let power = z.clone().powi(e);
        assert_eq!(power, z.clone().powi_checked(e));
        if e == 0 {
            let expected = if zero_base {
                Err(Problem::NotANumber)
            } else {
                Ok(Complex::one())
            };
            assert_eq!(power, expected);
        } else if zero_base && e < 0 {
            assert_eq!(power, Err(Problem::DivideByZero));
        } else {
            power.expect("defined complex power");
        }
    }

    // ── No-panic: ^ (BitXor) operator (delegates to powi) ────────────────────
    let _ = z.clone() ^ 0_i64;
    let _ = z.clone() ^ 1_i64;
    let _ = z.clone() ^ 2_i64;
    let _ = z.clone() ^ -1_i64;
    let _ = z.clone() ^ -3_i64;

    // ── Invariant: double negation is exact identity ─────────────────────────
    assert_eq!(-(-z.clone()), z, "double negation must be identity");

    // ── Invariant: conjugate is an involution ────────────────────────────────
    // conjugate only flips the sign of im; two flips return the original exactly.
    assert_eq!(
        z.clone().conjugate().conjugate(),
        z,
        "conjugate must be an involution"
    );

    // ── Invariant: known zero cancellation components ────────
    let zero_candidate = z.clone() + (-z.clone());
    assert_eq!(
        zero_candidate.re.zero_status(),
        ZeroKnowledge::Zero,
        "real part of z + (-z) must be known zero"
    );
    assert_eq!(
        zero_candidate.im.zero_status(),
        ZeroKnowledge::Zero,
        "imaginary part of z + (-z) must be known zero"
    );

    // ── Invariant: commutativity ─────────────────────────────────────────────
    assert_eq!(
        z.clone() + w.clone(),
        w.clone() + z.clone(),
        "complex addition must be commutative"
    );
    assert_eq!(
        z.clone() * w.clone(),
        w.clone() * z.clone(),
        "complex multiplication must be commutative"
    );

    // ── Invariant: additive identity ─────────────────────────────────────────
    let complex_zero = Complex::zero();
    assert_eq!(z.clone() + complex_zero.clone(), z, "z + 0 must equal z");
    assert_eq!(complex_zero + z.clone(), z, "0 + z must equal z");

    // ── Invariant: multiplicative identity ───────────────────────────────────
    let complex_one = Complex::one();
    assert_eq!(z.clone() * complex_one.clone(), z, "z * 1 must equal z");
    assert_eq!(complex_one * z.clone(), z, "1 * z must equal z");

    // ── Invariant: z · conj(z) equals norm_squared ───────────────────────────
    // The real component is compared with the same scalar norm-squared arithmetic.
    let z_times_conj = z.clone() * z.clone().conjugate();
    assert_eq!(
        z_times_conj.re,
        z.norm_squared(),
        "real part of z·conj(z) must equal norm_squared"
    );

    assert_eq!(
        z_times_conj.im.zero_status(),
        ZeroKnowledge::Zero,
        "imaginary part of z·conj(z) must be known zero"
    );

    // ── Invariant: owned + borrowed operators agree ───────────────────────────
    assert_eq!(
        z.clone() + w.clone(),
        z.clone() + &w,
        "Complex + Complex must equal Complex + &Complex"
    );
    assert_eq!(
        z.clone() * w.clone(),
        z.clone() * &w,
        "Complex * Complex must equal Complex * &Complex"
    );
    assert_eq!(
        z.clone() / w.clone(),
        z.clone() / &w,
        "Complex / Complex must equal Complex / &Complex"
    );
    assert_eq!(
        z.clone() / w.clone(),
        &z / w.clone(),
        "Complex / Complex must equal &Complex / Complex"
    );
    assert_eq!(
        z.clone() / w.clone(),
        &z / &w,
        "Complex / Complex must equal &Complex / &Complex"
    );

    // ── Invariant: zero complex number has zero norm ──────────────────────────
    // The norm-squared expression for exact complex zero must be definitely_zero.
    assert!(
        Complex::zero().norm_squared().definitely_zero(),
        "norm_squared of Complex::zero() must be exactly zero"
    );
}

/// Exercise both zero-power branches and separate a zero real
/// divisor from a nonzero imaginary one. Partial input pads w with zero.
#[test]
fn replay_complex_domains() {
    assert_eq!(Input::size_hint(0).0, 0);
    for values in [&[][..], &[3], &[0, -2, 0, 7], &[3, 4, -1, 2]] {
        let bytes = support::integer_bytes(values);
        let input = Input::arbitrary_take_rest(arbitrary::Unstructured::new(&bytes)).unwrap();
        let component = |i| Real::from(values.get(i).copied().unwrap_or(0));
        assert_eq!(input.z, Complex::new(component(0), component(1)));
        assert_eq!(input.w, Complex::new(component(2), component(3)));
        complex_fuzz(input);
    }
}
