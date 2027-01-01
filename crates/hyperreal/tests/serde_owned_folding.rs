//! Check scaled named certificates when the serialized computable payload is absent or null.
//! Each decoder feeds the resulting value directly to an operation that consumes its input.

#![cfg(feature = "serde")]

use hyperreal::{Rational, Real};
use serde_json::Value;

#[path = "support/serde_certificates.rs"]
mod serde_certificates;
use serde_certificates::{assert_tag, certificates, decode_cbor, decode_json, lazy_wire};

/// Consume the original input in ln(exp(x)), check exact zero or strict signed bounds, and return the result for replay comparisons.
fn assert_round_trip(value: Real, scale: i64, lower: i64, upper: i64, context: &str) -> Real {
    // Consume this exact object: cloning a lazy value can materialize its graph
    // and conceal a bug in the missing-payload branch of owned folding.
    let result = value.exp().unwrap().ln().unwrap();
    if scale == 0 {
        assert_eq!(result.exact_rational_normal_form(), Some(Rational::zero()));
    } else {
        let (lower, upper) = if scale < 0 {
            (upper * scale, lower * scale)
        } else {
            (lower * scale, upper * scale)
        };
        assert_bounds(
            &result,
            Rational::from(lower),
            Rational::from(upper),
            context,
        );
    }
    result
}

/// Require the entire certified binary-grid enclosure to lie strictly inside the expected interval.
fn assert_bounds(value: &Real, lower: Rational, upper: Rational, context: &str) {
    let [lo, hi] = value.certified_rational_interval(-32).unwrap();
    assert!(
        lower < lo && lo <= hi && hi < upper,
        "{context}: [{lo}, {hi}]"
    );
}

/// Compare every imported result enclosure with its scaled authored source on grid −64 for both missing-payload encodings.
fn lazy_matrix(decode: fn(&Value) -> Real) {
    for (name, value, lower, upper) in certificates() {
        assert_tag(&serde_json::to_value(&value).unwrap(), name);
        for scale in [0, 1, -3] {
            let source = &value * Real::from(scale);
            let [source_lo, source_hi] = source.certified_rational_interval(-64).unwrap();
            for omit in [false, true] {
                let wire = lazy_wire(serde_json::to_value(&value).unwrap(), scale, omit);
                let decoded = decode(&wire);
                assert!(serde_json::to_value(&decoded).unwrap()["computable"].is_null());
                let result = assert_round_trip(decoded, scale, lower, upper, &wire.to_string());
                let [lo, hi] = result.certified_rational_interval(-64).unwrap();
                assert!(
                    lo <= source_hi && source_lo <= hi,
                    "{name} at scale {scale}"
                );
            }
        }
    }
}

#[test]
/// Apply the missing-payload matrix to JSON imports.
fn json_lazy_certificates_preserve_value_when_consumed() {
    lazy_matrix(decode_json);
}

#[test]
/// Apply the missing-payload matrix to CBOR imports.
fn cbor_lazy_certificates_preserve_value_when_consumed() {
    lazy_matrix(decode_cbor);
}

#[test]
/// Compose the same operations with directly constructed values at all three scales.
fn constructed_certificates_keep_owned_composition_semantics() {
    for (name, value, lower, upper) in certificates() {
        assert_tag(&serde_json::to_value(&value).unwrap(), name);
        for scale in [0, 1, -3] {
            assert_round_trip(&value * Real::from(scale), scale, lower, upper, name);
        }
    }
}

/// Check exp and asinh of scaled lazy π against independent intervals, including exact zero-input identities.
fn forward_bounds(decode: fn(&Value) -> Real) {
    // 3 < pi < 4 and 2 < e < 3 imply 8 < exp(pi) < 81.
    // Cubing and reciprocating give the nonunit-scale bounds. Separately,
    // sinh(1) < pi < sinh(2) and sinh(2) < 3*pi < sinh(4).
    for omit in [false, true] {
        for scale in [0, 1, 3, -3] {
            let wire = lazy_wire(serde_json::to_value(Real::pi()).unwrap(), scale, omit);
            let exponential = decode(&wire).exp().unwrap();
            let inverse_sine = decode(&wire).asinh().unwrap();
            let context = wire.to_string();
            match scale {
                0 => {
                    assert_eq!(
                        exponential.exact_rational_normal_form(),
                        Some(Rational::one())
                    );
                    assert_eq!(
                        inverse_sine.exact_rational_normal_form(),
                        Some(Rational::zero())
                    );
                }
                1 => {
                    assert_bounds(
                        &exponential,
                        Rational::from(8),
                        Rational::from(81),
                        &context,
                    );
                    assert_bounds(&inverse_sine, Rational::one(), Rational::from(2), &context);
                }
                3 => {
                    assert_bounds(
                        &exponential,
                        Rational::from(512),
                        Rational::from(531441),
                        &context,
                    );
                    assert_bounds(
                        &inverse_sine,
                        Rational::from(2),
                        Rational::from(4),
                        &context,
                    );
                }
                -3 => {
                    assert_bounds(
                        &exponential,
                        Rational::fraction(1, 531441).unwrap(),
                        Rational::fraction(1, 512).unwrap(),
                        &context,
                    );
                    assert_bounds(
                        &inverse_sine,
                        Rational::from(-4),
                        Rational::from(-2),
                        &context,
                    );
                }
                _ => unreachable!(),
            }
        }
    }
}

#[test]
/// Check the forward-function bounds with separately decoded JSON inputs.
fn json_lazy_pi_has_independent_forward_function_bounds() {
    forward_bounds(decode_json);
}

#[test]
/// Check the forward-function bounds with separately decoded CBOR inputs.
fn cbor_lazy_pi_has_independent_forward_function_bounds() {
    forward_bounds(decode_cbor);
}
