//! Replay and composition witnesses for lazy named Real certificates.
//!
//! The listed positive bases are tested with zero, positive and negative scales,
//! with omitted and null payloads. Queries/operations must leave the original
//! carrier lazy and its serialized form stable. This is an in-process finite
//! fixture matrix, not exhaustive parameter coverage or fresh-process replay.

#![cfg(feature = "serde")]

use hyperreal::{Rational, Real, RealSign, ZeroKnowledge};
use serde_json::Value;

#[path = "support/serde_certificates.rs"]
mod serde_certificates;
use serde_certificates::{assert_tag, certificates, decode_cbor, decode_json, lazy_wire};

/// Check sign/zero facts at precision sequence 0, -128, 0 for a scaled positive fixture.
/// Detailed/domain fact calls are exercised but their returned fields are not asserted.
/// Require interval bounds before/after translation, exact inverse-product normalization when nonzero,
/// and a root enclosure in [0, 7] when positive. Root bounds rely on this finite fixture set.
/// Finally require the original carrier's JSON/CBOR encodings to remain unchanged after queries and composition.
fn query_and_compose(value: &Real, scale: i64, lower: i64, upper: i64) {
    let sign = match scale.cmp(&0) {
        std::cmp::Ordering::Less => RealSign::Negative,
        std::cmp::Ordering::Equal => RealSign::Zero,
        std::cmp::Ordering::Greater => RealSign::Positive,
    };
    let json = value.to_json();
    let bytes = value.to_bytes();
    for precision in [0, -128, 0] {
        assert_eq!(value.structural_facts().sign, Some(sign));
        let _ = value.detailed_facts();
        let _ = value.domain_facts();
        assert_eq!(value.certified_sign_until(precision).sign(), Some(sign));
        assert_eq!(
            value.zero_status(),
            if scale == 0 {
                ZeroKnowledge::Zero
            } else {
                ZeroKnowledge::NonZero
            }
        );
    }
    let (lower, upper) = if scale < 0 {
        (upper * scale, lower * scale)
    } else {
        (lower * scale, upper * scale)
    };
    let [lo, hi] = value.certified_rational_interval(-32).unwrap();
    assert!(lo >= Rational::from(lower) && hi <= Rational::from(upper));
    let translated = value + Real::one();
    let [lo, hi] = translated.certified_rational_interval(-32).unwrap();
    assert!(lo >= Rational::from(lower + 1) && hi <= Rational::from(upper + 1));
    if scale != 0 {
        let inverse = value.inverse_ref().unwrap();
        let product = value * inverse;
        // Request the existing exact reduction explicitly. Automatic equality
        // refinement alone does not currently decide every reciprocal product.
        assert_eq!(
            product.exact_rational_normal_form(),
            Some(Rational::one()),
            "{json}"
        );
    }
    if scale > 0 {
        let root = value.clone().sqrt().unwrap();
        let [lo, hi] = root.certified_rational_interval(-32).unwrap();
        assert!(lo >= Rational::zero() && hi <= Rational::from(7));
    }
    assert_eq!(value.to_json(), json);
    assert_eq!(value.to_bytes(), bytes);
}

/// For each listed tag, multiply its original scale by 0, 1 or -3 and null/omit its payload.
/// Decode all 126 definitions using the supplied adapter, exercise queries/composition, and require
/// the original decoded carrier still to serialize a null payload; derived clones may materialize graphs.
fn lazy_certificate_matrix(decode: impl Fn(&Value) -> Real) {
    for (name, value, lower, upper) in certificates() {
        let original = serde_json::to_value(&value).unwrap();
        assert_tag(&original, name);
        for scale in [0, 1, -3] {
            for omit in [false, true] {
                let wire = lazy_wire(original.clone(), scale, omit);
                let decoded = decode(&wire);
                query_and_compose(&decoded, scale, lower, upper);
                assert!(serde_json::to_value(&decoded).unwrap()["computable"].is_null());
            }
        }
    }
}

#[test]
/// Run the 126-case lazy-certificate matrix through the public JSON wrapper, panicking on unexpected admission failure.
fn json_lazy_certificates_support_queries_and_composition() {
    lazy_certificate_matrix(decode_json);
}

#[test]
/// Encode each lazy fixture as CBOR and run the same 126-case matrix through the public byte wrapper.
fn cbor_lazy_certificates_support_queries_and_composition() {
    lazy_certificate_matrix(decode_cbor);
}

#[test]
/// Check tags and query/composition witnesses on all 21 public-constructed fixtures at scale one.
/// The constructors may leave their computable payloads lazy.
fn constructed_certificates_support_queries_and_composition() {
    for (name, value, lower, upper) in certificates() {
        assert_tag(&serde_json::to_value(&value).unwrap(), name);
        query_and_compose(&value, 1, lower, upper);
    }
}

#[test]
/// Decode payload-free -3*sqrt(2); require its exact quadratic coefficients, negative tower signs and preserved compact form.
/// Verify the returned annihilating polynomial vanishes by independently reducing even/odd powers via x^2=18.
/// This establishes annihilation, not polynomial minimality or branch selection by the equation alone.
/// Require the original value to remain payload-free after the queries.
fn lazy_quadratic_certificate_supports_normal_forms_and_towers() {
    let value = Real::from(-3) * Real::from(2).sqrt().unwrap();
    let mut wire = serde_json::to_value(value).unwrap();
    assert_tag(&wire, "Sqrt");
    wire["computable"] = Value::Null;
    let value = Real::from_json(&wire.to_string()).unwrap();
    let expected = (Rational::zero(), Rational::from(-3), Rational::from(2));
    assert_eq!(value.exact_rational_normal_form(), None);
    assert_eq!(value.exact_quadratic_normal_form(), Some(expected.clone()));
    assert_eq!(value.quadratic_tower_sign(), Some(RealSign::Negative));
    assert_eq!(value.radical_tower_sign(), Some(RealSign::Negative));
    let compact = value.compact_quadratic_tower().unwrap();
    assert_eq!(compact.exact_quadratic_normal_form(), Some(expected));
    let polynomial = value.quadratic_tower_annihilating_polynomial().unwrap();
    // This value is -3 sqrt(2), hence x^2 = 18. Independently reduce every
    // coefficient into its rational and sqrt(2) parts.
    let mut even = Rational::zero();
    let mut odd = Rational::zero();
    let mut power = Rational::one();
    for (index, coefficient) in polynomial.into_iter().enumerate() {
        if index % 2 == 0 {
            even = even + coefficient * &power;
        } else {
            odd = odd + coefficient * &power;
            power *= Rational::from(18);
        }
    }
    assert_eq!((even, odd), (Rational::zero(), Rational::zero()));
    assert!(serde_json::to_value(&value).unwrap()["computable"].is_null());
}
