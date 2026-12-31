//! Fuzz selected Vector3/Vector4 arithmetic and structural laws over dyadic seeds.
//!
//! Exercises vector addition/subtraction ownership forms, owned-left scalar broadcast,
//! dot/magnitude/normalization/division, and shared-scale views. Abort-aware calls use
//! a clear flag. Dot also runs with a pre-set flag on these exact inputs.
//! Checks component identities, dot symmetry, zero annihilation, and one ownership
//! agreement form; no claim of every vector API or operand-ownership path is made.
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

use std::sync::{Arc, atomic::AtomicBool};

#[path = "../support.rs"]
mod support;
use support::check_division;

use arbitrary::Arbitrary;
use hyperlattice::{Problem, Real, Vector3, Vector4, ZeroKnowledge};
#[cfg(not(test))]
use libfuzzer_sys::fuzz_target;

/// Decoded controls for this target; field order determines input consumption and the generated fixtures.
#[derive(Debug)]
struct Input {
    /// Generated v3 operand in field order; zero, dense, and extreme dyadic coordinates are permitted.
    v3a: Vector3,
    /// Generated v3 operand in field order; zero, dense, and extreme dyadic coordinates are permitted.
    v3b: Vector3,
    /// Generated v4 operand in field order; zero, dense, and extreme dyadic coordinates are permitted.
    v4a: Vector4,
    /// Generated v4 operand in field order; zero, dense, and extreme dyadic coordinates are permitted.
    v4b: Vector4,
}

impl<'a> Arbitrary<'a> for Input {
    /// Generate fields in declaration order from one cursor, propagating the first error.
    ///
    /// No custom size hint is supplied; current primitive decoding can zero-pad short
    /// input, including synthesizing all-zero operands from an empty byte slice.
    fn arbitrary(u: &mut arbitrary::Unstructured<'a>) -> arbitrary::Result<Self> {
        Ok(Self {
            v3a: Arbitrary::arbitrary(u)?,
            v3b: Arbitrary::arbitrary(u)?,
            v4a: Arbitrary::arbitrary(u)?,
            v4b: Arbitrary::arbitrary(u)?,
        })
    }
}

#[cfg(not(test))]
fuzz_target!(|input: Input| {
    vector_fuzz(input);
});

/// Check both dot schedules on exact dyadics and the domain of
/// normalization and scalar division. The pre-set dot signal exercises
/// attachment, with no guarantee of interruption. A nonzero vector can
/// have an irrational length. Require successful normalization and
/// reconstruct the vector when its length exposes a rational value.
macro_rules! check_vector {
    ($kind:ident, $a:ident, $b:ident, $signal:ident, $requested:ident) => {{
        let dot = $a.dot(&$b);
        let _ = $a.shared_scale_view();
        let _ = $b.shared_scale_view();
        assert_eq!($a.dot_with_abort(&$b, &$signal), dot);
        assert_eq!($a.dot_with_abort(&$b, &$requested), dot);
        let length = $a.magnitude().expect("nonnegative squared length");
        $a.magnitude_with_abort(&$signal).expect("clear flag");
        let zero = $a == $kind::zero();
        for result in [
            $a.normalize(),
            $a.normalize_checked(),
            $a.normalize_checked_with_abort(&$signal),
        ] {
            if zero {
                assert_eq!(result, Err(Problem::DivideByZero));
            } else {
                let unit = result.expect("nonzero dyadic vector");
                if length.exact_rational_ref().is_some() {
                    assert_eq!(unit * &length, $a);
                }
            }
        }
        let quotient = $a.clone().div_scalar_checked($b[0].clone());
        assert_eq!(
            quotient,
            $a.clone()
                .div_scalar_checked_with_abort($b[0].clone(), &$signal)
        );
        check_division(quotient, $b[0] == Real::zero(), |q| {
            assert_eq!(q * &$b[0], $a)
        });
    }};
}

/// Run the ownership, domain and identity checks in three and four
/// dimensions. The last two vectors follow the two three-lane seeds.
fn vector_fuzz(input: Input) {
    let Input { v3a, v3b, v4a, v4b } = input;

    let signal = Arc::new(AtomicBool::new(false));
    let requested = Arc::new(AtomicBool::new(true));

    // ── Vector3: no-panic — vector-vector arithmetic ─────────────────────────
    let _ = v3a.clone() + v3b.clone();
    let _ = v3a.clone() - v3b.clone();
    let _ = &v3a + &v3b;
    let _ = &v3a - &v3b;
    let _ = v3a.clone() + &v3b;
    let _ = v3a.clone() - &v3b;
    let _ = &v3a + v3b.clone();
    let _ = &v3a - v3b.clone();
    let _ = -v3a.clone();
    let _ = -&v3a;

    // ── Vector3: no-panic — scalar broadcast arithmetic ──────────────────────
    let _ = v3a.clone() * v3a[0].clone();
    let _ = v3a.clone() * &v3a[0];
    let _ = v3a.clone() + v3b[0].clone();
    let _ = v3a.clone() + &v3b[0];
    let _ = v3a.clone() - v3b[0].clone();
    let _ = v3a.clone() - &v3b[0];
    let _ = v3a.clone() / v3b[0].clone();
    let _ = v3a.clone() / &v3b[0];

    check_vector!(Vector3, v3a, v3b, signal, requested);

    // ── Vector4: no-panic — vector-vector arithmetic ─────────────────────────
    let _ = v4a.clone() + v4b.clone();
    let _ = v4a.clone() - v4b.clone();
    let _ = &v4a + &v4b;
    let _ = &v4a - &v4b;
    let _ = v4a.clone() + &v4b;
    let _ = v4a.clone() - &v4b;
    let _ = &v4a + v4b.clone();
    let _ = &v4a - v4b.clone();
    let _ = -v4a.clone();
    let _ = -&v4a;

    // ── Vector4: no-panic — scalar broadcast arithmetic ──────────────────────
    let _ = v4a.clone() * v4a[0].clone();
    let _ = v4a.clone() * &v4a[0];
    let _ = v4a.clone() + v4b[0].clone();
    let _ = v4a.clone() + &v4b[0];
    let _ = v4a.clone() - v4b[0].clone();
    let _ = v4a.clone() - &v4b[0];
    let _ = v4a.clone() / v4b[0].clone();
    let _ = v4a.clone() / &v4b[0];

    check_vector!(Vector4, v4a, v4b, signal, requested);

    // ── Vector3: algebraic invariants ────────────────────────────────────────

    // −(−v) is the exact identity for each component.
    assert_eq!(
        -(-v3a.clone()),
        v3a,
        "Vector3 double negation must be identity"
    );

    // Every dyadic component must cancel exactly.
    let zero3 = v3a.clone() + (-v3a.clone());
    for i in 0..3 {
        assert_eq!(
            zero3[i].zero_status(),
            ZeroKnowledge::Zero,
            "Vector3 component {i} of v + (-v) must be known zero"
        );
    }

    // Vector addition is commutative (scalar add is commutative at every component).
    assert_eq!(
        v3a.clone() + v3b.clone(),
        v3b.clone() + v3a.clone(),
        "Vector3 addition must be commutative"
    );

    // Dot product is symmetric.
    assert_eq!(
        v3a.dot(&v3b),
        v3b.dot(&v3a),
        "Vector3 dot product must be commutative"
    );

    // Real multiplicative identity: v * 1 == v component-wise.
    let one = Real::one();
    assert_eq!(
        v3a.clone() * one.clone(),
        v3a,
        "Vector3 * 1 must equal the vector"
    );

    // Real zero annihilator: every component of v * 0 is exactly zero.
    let scalar_zero = Real::zero();
    let scaled_zero3 = v3a.clone() * scalar_zero.clone();
    for i in 0..3 {
        assert!(
            scaled_zero3[i].definitely_zero(),
            "Vector3 component {i} of v * 0 must be exactly zero"
        );
    }

    // Owned + borrowed agrees with owned + owned (same internal path).
    assert_eq!(
        v3a.clone() + v3b.clone(),
        v3a.clone() + &v3b,
        "Vector3 + Vector3 must equal Vector3 + &Vector3"
    );

    // ── Vector4: algebraic invariants ────────────────────────────────────────

    assert_eq!(
        -(-v4a.clone()),
        v4a,
        "Vector4 double negation must be identity"
    );

    let zero4 = v4a.clone() + (-v4a.clone());
    for i in 0..4 {
        assert_eq!(
            zero4[i].zero_status(),
            ZeroKnowledge::Zero,
            "Vector4 component {i} of v + (-v) must be known zero"
        );
    }

    assert_eq!(
        v4a.clone() + v4b.clone(),
        v4b.clone() + v4a.clone(),
        "Vector4 addition must be commutative"
    );

    assert_eq!(
        v4a.dot(&v4b),
        v4b.dot(&v4a),
        "Vector4 dot product must be commutative"
    );

    assert_eq!(
        v4a.clone() * one.clone(),
        v4a,
        "Vector4 * 1 must equal the vector"
    );

    let scaled_zero4 = v4a.clone() * scalar_zero.clone();
    for i in 0..4 {
        assert!(
            scaled_zero4[i].definitely_zero(),
            "Vector4 component {i} of v * 0 must be exactly zero"
        );
    }

    assert_eq!(
        v4a.clone() + v4b.clone(),
        v4a.clone() + &v4b,
        "Vector4 + Vector4 must equal Vector4 + &Vector4"
    );
}

/// Exercise all-zero vectors and nonzero, non-axis-aligned vectors.
/// The mixed seed divides the 3D vector by zero and the 4D vector by −2.
#[test]
fn replay_vector_domains() {
    use arbitrary::Unstructured;
    assert_eq!(Input::size_hint(0).0, 0);
    vector_fuzz(Input::arbitrary_take_rest(Unstructured::new(&[])).unwrap());
    let bytes = support::integer_bytes(&[3, 4, 0, 0, -1, 2, 1, 2, 3, 4, -2, 3, 0, 5]);
    let input = Input::arbitrary_take_rest(Unstructured::new(&bytes)).unwrap();
    assert_eq!(input.v3a.dot(&input.v3a), Real::from(25));
    assert_eq!(input.v4a.dot(&input.v4a), Real::from(30));
    assert_eq!(input.v3b[0], Real::zero());
    assert_eq!(input.v4b[0], Real::from(-2));
    vector_fuzz(input);
}
