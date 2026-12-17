#![cfg(feature = "serde")]

//! Native graph-domain rejection and checked Real replay composition fixtures.
//! Invalid partial functions must remain errors beneath outer identities and
//! collections; valid recipes retain exact wire structure and remain consumable.
//! This finite corpus does not prove arbitrary imported graph validity.

use hyperreal::{Computable, Problem, Rational, Real};
use serde_json::{Value, json};

/// Encode an exact rational fixture as JSON; zero denominators are test-author errors.
fn rational(numerator: i64, denominator: u64) -> Value {
    serde_json::to_value(Rational::fraction(numerator, denominator).unwrap()).unwrap()
}

/// Wrap an exact rational JSON payload in the native Ratio-node envelope.
fn leaf(numerator: i64, denominator: u64) -> Value {
    json!({"internal": {"Ratio": rational(numerator, denominator)}})
}

/// Build a named native recipe envelope without applying its production constructor.
/// This permits deliberately invalid domain fixtures and preserved raw graph shapes.
fn node(kind: &str, argument: Value) -> Value {
    json!({"internal": {kind: argument}})
}

/// Serialize a fixture through Ciborium, treating writer/encoding failures as test failures.
/// The byte vector is used to exercise an independent native format boundary.
fn cbor(value: &impl serde::Serialize) -> Vec<u8> {
    let mut bytes = Vec::new();
    ciborium::ser::into_writer(value, &mut bytes).unwrap();
    bytes
}

/// Build 44 explicit out-of-domain recipes spanning reciprocal, roots and partial functions.
/// Log payloads are ln(1+x) residuals, negative-acos payloads are magnitudes,
/// and quantile seeds are only hints. Include Int/One variants as well as Ratio
/// leaves so domain rejection cannot depend on one scalar spelling.
fn invalid_nodes() -> Vec<Value> {
    let mut cases = vec![
        node("Inverse", leaf(0, 1)),
        node("PrescaledCot", leaf(0, 1)),
        node("Sqrt", leaf(-1, 1)),
        node("NthRoot", json!([leaf(-1, 1), 3])),
        node("IntegralAtan", json!([0, []])),
    ];
    // The logarithm variants store x for ln(1+x), whose domain is x > -1.
    for n in [-2, -1] {
        cases.push(node("PrescaledLn", leaf(n, 1)));
        cases.push(node("PrescaledLnRational", rational(n, 1)));
        cases.push(node(
            "BinaryScaledLnRational",
            json!({"residual": rational(n, 1), "shift": 7}),
        ));
    }
    for n in [-2, 2] {
        cases.push(node("AsinRational", rational(n, 1)));
        for kind in ["PrescaledAsin", "AsinDeferred"] {
            cases.push(node(kind, leaf(n, 1)));
        }
    }
    // The negative-endpoint acos variant stores |x|, not the signed x.
    for n in [-1, 2] {
        for kind in ["AcosPositiveRational", "AcosNegativeRational"] {
            cases.push(node(kind, rational(n, 1)));
        }
        cases.push(node("AcosPositive", leaf(n, 1)));
    }
    for n in [-2, -1, 1, 2] {
        cases.push(node("AtanhRational", rational(n, 1)));
        for kind in ["PrescaledAtanh", "AtanhDirect"] {
            cases.push(node(kind, leaf(n, 1)));
        }
    }
    for kind in ["AcoshNearOne", "AcoshDirect"] {
        cases.push(node(kind, leaf(1, 2)));
    }
    for n in [-1, 0, 1, 2] {
        cases.push(node(
            "NormalQuantile",
            json!({"p": leaf(n, 1), "seed": [0, []], "seed_prec": -16}),
        ));
    }
    // Int and One leaves share the same mathematical domain rules as Ratio.
    cases.push(node("Inverse", json!({"internal": {"Int": [0, []]}})));
    cases.push(node("Sqrt", json!({"internal": {"Int": [-1, [1]]}})));
    cases.push(node("AtanhDirect", json!({"internal": "One"})));
    cases
}

#[test]
/// Require JSON and CBOR decoding to reject all 44 invalid native recipes.
/// Both error messages must identify a domain failure. Collect every accepted
/// case before failing so one regression does not hide the rest of the corpus.
fn native_graph_import_rejects_exact_out_of_domain_arguments() {
    let mut accepted = Vec::new();
    for wire in invalid_nodes() {
        let json = serde_json::from_value::<Computable>(wire.clone());
        let binary = ciborium::de::from_reader::<Computable, _>(cbor(&wire).as_slice());
        match (json, binary) {
            (Err(json), Err(binary)) => {
                assert!(json.to_string().contains("domain"));
                assert!(binary.to_string().contains("domain"));
            }
            _ => accepted.push(wire),
        }
    }
    assert!(
        accepted.is_empty(),
        "accepted undefined nodes: {accepted:?}"
    );
}

#[test]
/// Require invalid children to fail beneath identity-like wrappers, scales and collections.
/// For each invalid recipe test itself, zero multiplication, addition and square,
/// then three Real scales through JSON, CBOR and generic Value import. Repeat
/// inside two-element collections for JSON/CBOR. Check ParseError for explicit
/// Real import and any decoding error for collections; no invalid value may
/// become successful zero merely because an outer scale vanishes.
fn undefined_children_cannot_be_hidden_by_outer_identities_or_collections() {
    let mut accepted = Vec::new();
    for invalid in invalid_nodes() {
        for graph in [
            invalid.clone(),
            node("Multiply", json!([leaf(0, 1), invalid])),
            node("Add", json!([invalid, leaf(1, 1)])),
            node("Square", invalid.clone()),
        ] {
            for scale in [0, 1, -3] {
                let wire = json!({
                    "rational": rational(scale, 1),
                    "class": "Irrational",
                    "computable": graph,
                });
                let bytes = cbor(&wire);
                if Real::from_json(&wire.to_string()) != Err(Problem::ParseError)
                    || Real::from_bytes(&bytes) != Err(Problem::ParseError)
                    || Real::try_from(ciborium::Value::serialized(&wire).unwrap())
                        != Err(Problem::ParseError)
                {
                    accepted.push(wire.clone());
                }
                let collection = json!([Real::one(), wire]);
                if serde_json::from_value::<Vec<Real>>(collection.clone()).is_ok()
                    || ciborium::de::from_reader::<Vec<Real>, _>(cbor(&collection).as_slice())
                        .is_ok()
                {
                    accepted.push(collection);
                }
            }
        }
    }
    assert!(
        accepted.is_empty(),
        "undefined pipeline inputs: {accepted:?}"
    );
}

#[test]
/// Replay 17 valid partial-function fixtures through JSON and CBOR and consume each in addition.
/// Use exact rational enclosures at precision -32 for broad independent value
/// windows, plus separate equality of serialized strings/bytes. Include real
/// endpoints, logarithm residuals and opaque pi operands. Those windows alone
/// do not prove full semantic equality; wire determinism is a separate assertion.
fn valid_partial_functions_preserve_values_and_wire_representation() {
    let mut values = vec![
        (Real::zero().sqrt().unwrap(), 0, 0),
        (Real::from(2).sqrt().unwrap(), 1, 2),
        (Real::from(2).ln().unwrap(), 0, 1),
        (Real::from(2).acosh().unwrap(), 1, 2),
        (
            Real::from(Rational::fraction(1, 2).unwrap())
                .atanh()
                .unwrap(),
            0,
            1,
        ),
        (Real::from(2).inverse().unwrap(), 0, 1),
    ];
    for n in [-1, 0, 1] {
        values.push((Real::from(n).asin().unwrap(), -2, 2));
        values.push((Real::from(n).acos().unwrap(), 0, 4));
    }
    // Keep the full negative and large log1p residuals from the native guard
    // regression; their stored arguments must not be mistaken for ln inputs.
    for (numerator, denominator, lower, upper) in
        [(-255, 256, -6, -5), (-1, 2, -1, 0), (1000, 1, 6, 7)]
    {
        values.push((
            Real::from(Rational::fraction(numerator, denominator).unwrap())
                .ln_1p()
                .unwrap(),
            lower,
            upper,
        ));
    }
    // Defined opaque operands must not be rejected for lacking a leaf proof.
    // 25/8 < pi < 22/7 implies 7 < 1/(pi - 3) < 8 and 1 < sqrt(pi) < 2.
    values.push(((Real::pi() - Real::from(3)).inverse().unwrap(), 7, 8));
    values.push((Real::pi().sqrt().unwrap(), 1, 2));
    for (value, lower, upper) in values {
        let json = value.to_json();
        let bytes = value.to_bytes();
        for restored in [
            Real::from_json(&json).unwrap(),
            Real::from_bytes(&bytes).unwrap(),
        ] {
            let [lo, hi] = restored.certified_rational_interval(-32).unwrap();
            assert!(lo >= Rational::new(lower) && hi <= Rational::new(upper));
            assert_eq!(restored.to_json(), json);
            assert_eq!(restored.to_bytes(), bytes);
            let [lo, hi] = (restored + Real::one())
                .certified_rational_interval(-32)
                .unwrap();
            assert!(lo >= Rational::new(lower + 1) && hi <= Rational::new(upper + 1));
        }
    }
}

#[test]
/// Check three ln(1+x) payload spellings at x=-1/4,0,1/4 in both native formats.
/// Require signed intervals for nonzero inputs, a narrow zero-containing interval
/// at zero, and identical JSON structure after replay. These assertions catch
/// confusing a stored residual with the logarithm's positive input.
fn logarithm_residuals_preserve_zero_and_both_sides_of_one() {
    // For |x| <= 1/4, |ln(1+x)| < 1/2. At x=0 the result is exactly zero.
    // Exercise every stored logarithm residual representation directly.
    for numerator in [-1, 0, 1] {
        for graph in [
            node("PrescaledLn", leaf(numerator, 4)),
            node("PrescaledLnRational", rational(numerator, 4)),
            node(
                "BinaryScaledLnRational",
                json!({"residual": rational(numerator, 4), "shift": 0}),
            ),
        ] {
            let wire = json!({
                "rational": rational(1, 1),
                "class": "Irrational",
                "computable": graph,
            });
            let bytes = cbor(&wire);
            for value in [
                Real::from_json(&wire.to_string()).unwrap(),
                Real::from_bytes(&bytes).unwrap(),
            ] {
                let [lo, hi] = value.certified_rational_interval(-32).unwrap();
                let half = Rational::fraction(1, 2).unwrap();
                assert!(lo > -half.clone() && hi < half);
                match numerator {
                    -1 => assert!(hi < Rational::zero()),
                    1 => assert!(lo > Rational::zero()),
                    0 => {
                        let unit = Rational::fraction(1, 1_u64 << 32).unwrap();
                        assert!(lo <= Rational::zero() && hi >= Rational::zero());
                        assert!(lo >= -unit.clone() && hi <= unit);
                    }
                    _ => unreachable!(),
                }
                assert_eq!(serde_json::to_value(&value).unwrap(), wire);
            }
        }
    }
}

/// A balanced tree contains 128 copies of d = 4 + ∛2 and a separate
/// divisor d. Decoding loses sharing, but 128d/d remains exactly 128.
/// A changed divisor must prevent that cancellation in both formats.
#[test]
fn decoded_quotient_reuses_equal_recipes() {
    let divisor = |n| {
        node(
            "Add",
            json!([leaf(n, 1), node("NthRoot", json!([leaf(2, 1), 3]))]),
        )
    };
    let mut sum = divisor(4);
    for _ in 0..7 {
        sum = node("Add", json!([sum, sum]));
    }
    for n in [4, 5] {
        let quotient = node("Multiply", json!([sum, node("Inverse", divisor(n))]));
        let wire =
            json!({"rational": rational(1, 1), "class": "Irrational", "computable": quotient});
        for value in [
            Real::from_json(&wire.to_string()).unwrap(),
            Real::from_bytes(&cbor(&wire)).unwrap(),
        ] {
            // With n = 5 the result is 128 − 128/(5 + ∛2), irrational.
            assert_eq!(
                value.exact_rational_normal_form(),
                (n == 4).then(|| Rational::new(128))
            );
            assert_eq!(serde_json::to_value(&value).unwrap(), wire);
        }
    }
}
