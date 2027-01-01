//! Named Real fixtures for borrowed queries and consuming folds.
//! Keep the one-third exponents and strict bounds used by these suites.
//! The separate representation inventory uses one-seventh exponents
//! and includes an opaque recipe which cannot omit its payload.

use hyperreal::{Rational, Real};
use serde_json::Value;

/// Construct an exact rational fixture using a nonzero denominator.
fn fraction(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).unwrap())
}

/// Generate the 21 named certificate fixtures with strict integer bounds. These follow from
/// 3 < pi < 22/7, 8/3 < e < 11/4, 7/5 < sqrt(2) < 3/2, monotonicity,
/// and the defining power/logarithm identities; they are not float samples.
/// In particular ln(2) < 3/4 and ln(3) < 5/4 imply ln(2)*ln(3) < 1.
pub(crate) fn certificates() -> Vec<(&'static str, Real, i64, i64)> {
    let pi = Real::pi();
    let e = Real::e();
    let pi_squared = &pi * &pi;
    let sqrt_two = Real::from(2).sqrt().unwrap();
    let ln_two = Real::from(2).ln().unwrap();
    let ln_three = Real::from(3).ln().unwrap();
    vec![
        ("One", fraction(3, 2), 1, 2),
        ("Pi", pi.clone(), 3, 4),
        ("PiPow", pi_squared.clone(), 9, 10),
        ("PiInv", pi.clone().inverse().unwrap(), 0, 1),
        ("PiExp", &pi * &e, 8, 9),
        ("PiInvExp", (&e / &pi).unwrap(), 0, 1),
        ("PiSqrt", &pi * &sqrt_two, 4, 5),
        ("ConstProduct", &pi_squared * &e, 24, 28),
        ("ConstOffset", &pi - Real::from(3), 0, 1),
        ("ConstProductSqrt", &(&pi_squared * &e) * &sqrt_two, 33, 42),
        ("Sqrt", sqrt_two, 1, 2),
        ("Exp", Real::from(2).exp().unwrap(), 7, 8),
        ("Ln", ln_three.clone(), 1, 2),
        ("LnAffine", (Real::from(2) * &e).ln().unwrap(), 1, 2),
        ("LnProduct", &ln_two * &ln_three, 0, 1),
        ("Log10", Real::from(2).log10().unwrap(), 0, 1),
        ("Log2", Real::from(3).log2().unwrap(), 1, 2),
        ("Pow10", fraction(1, 3).exp10().unwrap(), 2, 3),
        ("Pow2", fraction(1, 3).exp2().unwrap(), 1, 2),
        ("SinPi", fraction(1, 5).sin_pi(), 0, 1),
        ("TanPi", fraction(1, 5).tan_pi().unwrap(), 0, 1),
    ]
}

/// Require the unit string or the expected key in the tagged object.
/// This checks the name alone. Decoding validates the parameters.
pub(crate) fn assert_tag(wire: &Value, expected: &str) {
    let tag = &wire["class"];
    assert!(
        tag == expected
            || tag
                .as_object()
                .is_some_and(|map| map.contains_key(expected))
    );
}

/// Multiply an existing wire object's rational coefficient by the
/// signed scale. Preserve the class and remove the computable field
/// for omitted payloads or set it to null for explicit absence.
/// A malformed fixture panics before the decoder under test runs.
pub(crate) fn lazy_wire(mut wire: Value, scale: i64, omit: bool) -> Value {
    let original_scale: Rational = serde_json::from_value(wire["rational"].clone()).unwrap();
    wire["rational"] = serde_json::to_value(original_scale * Rational::from(scale)).unwrap();
    if omit {
        wire.as_object_mut().unwrap().remove("computable");
    } else {
        wire["computable"] = Value::Null;
    }
    wire
}

/// Import the modified object through the public JSON decoder and require success.
pub(crate) fn decode_json(wire: &Value) -> Real {
    Real::from_json(&wire.to_string()).unwrap()
}

/// Encode the modified object as CBOR and import it through the public byte decoder.
pub(crate) fn decode_cbor(wire: &Value) -> Real {
    let mut bytes = Vec::new();
    ciborium::ser::into_writer(wire, &mut bytes).unwrap();
    Real::from_bytes(&bytes).unwrap()
}
