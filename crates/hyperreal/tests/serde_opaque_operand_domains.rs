//! Checked Real replay validates operand domains and the ranges required by
//! stored kernels, visiting children first. Raw Computable decoding can admit
//! opaque operands whose domain it cannot refute.
#![cfg(feature = "serde")]

use hyperreal::{Computable, Problem, Rational, Real};
use serde_json::{Value, json};

/// Serialize the exact signed fraction in the native rational format. Fixtures require a positive denominator.
fn q(n: i64, d: u64) -> Value {
    serde_json::to_value(Rational::fraction(n, d).unwrap()).unwrap()
}

/// Wrap a supplied payload in a native recipe tag without invoking constructor simplifications.
fn node(kind: &str, argument: Value) -> Value {
    json!({"internal": {kind: argument}})
}

/// Construct a Ratio graph from an exact fraction.
fn leaf(n: i64, d: u64) -> Value {
    node("Ratio", q(n, d))
}

/// Keep both child graphs in their original order under an Add tag.
fn add(a: Value, b: Value) -> Value {
    node("Add", json!([a, b]))
}

/// Retain both graph factors even when a zero factor could hide an invalid operand.
fn multiply(a: Value, b: Value) -> Value {
    node("Multiply", json!([a, b]))
}

/// Wrap the raw child graph in a sign reversal.
fn negate(a: Value) -> Value {
    node("Negate", a)
}

/// Emit the named pi constant as an opaque nonrational operand.
fn pi() -> Value {
    node("Constant", json!("Pi"))
}

/// Retain a square-root recipe over the exact rational two.
fn sqrt2() -> Value {
    node("Sqrt", leaf(2, 1))
}

/// sqrt(2) * sqrt(2) - 2 is exactly zero. Rational admission does not see it.
fn hidden_zero() -> Value {
    add(multiply(sqrt2(), sqrt2()), leaf(-2, 1))
}

/// Attach a cube-root degree or a quantile seed when the tested native tag requires extra fields.
fn function(kind: &str, argument: Value) -> Value {
    match kind {
        "NthRoot" => node(kind, json!([argument, 3])),
        "NormalQuantile" => node(kind, json!({"p":argument,"seed":[0,[]],"seed_prec":-16})),
        _ => node(kind, argument),
    }
}

/// Encode a fixture or collection as native CBOR bytes, failing the test on a writer error.
fn cbor(value: &impl serde::Serialize) -> Vec<u8> {
    let mut bytes = Vec::new();
    ciborium::ser::into_writer(value, &mut bytes).unwrap();
    bytes
}

/// Place the graph under an Irrational class tag and the specified outer rational scale.
fn wire(scale: i64, graph: &Value) -> Value {
    json!({"rational": q(scale, 1), "class": "Irrational", "computable": graph})
}

/// Read the same fixture as JSON text, CBOR bytes and a decoded CBOR value, preserving each typed outcome.
fn import_outcomes(wire: &Value) -> [Result<Real, Problem>; 3] {
    let value = ciborium::Value::serialized(wire).unwrap();
    [
        Real::from_json(&wire.to_string()),
        Real::from_bytes(&cbor(wire)),
        Real::try_from(&value),
    ]
}

/// Defined operand graphs outside the domain or admitted range of the outer
/// stored kernel. Direct NthRoot requires a nonnegative radicand even at odd
/// degree. SincSmall and CoscSmall require a small argument.
fn undefined_operations() -> Vec<(&'static str, Value)> {
    let below_minus_one = negate(pi());
    let above_one = pi();
    let negative = add(sqrt2(), leaf(-2, 1));
    let below_one = add(sqrt2(), leaf(-1, 1));
    vec![
        ("Sqrt", below_minus_one.clone()),
        ("Sqrt", negative.clone()),
        ("NthRoot", negative),
        ("Inverse", hidden_zero()),
        ("PrescaledCot", hidden_zero()),
        ("PrescaledLn", below_minus_one.clone()),
        ("PrescaledAsin", above_one.clone()),
        ("AsinDeferred", below_minus_one.clone()),
        ("AcosPositive", above_one.clone()),
        ("AcosPositive", negate(node("Inverse", pi()))),
        ("AcoshNearOne", below_one.clone()),
        ("AcoshDirect", below_one),
        ("AtanhDirect", above_one.clone()),
        ("PrescaledAtanh", below_minus_one),
        ("NormalQuantile", above_one),
        ("SincSmall", sqrt2()),
        ("CoscSmall", negate(sqrt2())),
    ]
}

#[test]
/// Exercise six graph shapes and three scales for each opaque invalid operand, including rejection inside collections.
fn undefined_opaque_operands_fail_before_wrappers_can_publish_values() {
    let mut accepted = Vec::new();
    for (kind, operand) in undefined_operations() {
        let invalid = function(kind, operand);
        // Native Computable constructors do not check domains either, and
        // rational admission cannot refute these operands.
        assert!(
            serde_json::from_value::<Computable>(invalid.clone()).is_ok(),
            "{kind} is not an opaque-operand case"
        );
        for graph in [
            invalid.clone(),
            multiply(leaf(0, 1), invalid.clone()),
            multiply(invalid.clone(), leaf(0, 1)),
            add(invalid.clone(), negate(invalid.clone())),
            add(invalid.clone(), leaf(1, 1)),
            node("Square", invalid.clone()),
        ] {
            for scale in [0, 1, -3] {
                let wire = wire(scale, &graph);
                if import_outcomes(&wire)
                    .iter()
                    .any(|outcome| outcome != &Err(Problem::ParseError))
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
    assert!(accepted.is_empty(), "undefined imports: {accepted:#?}");
}

#[test]
/// Check raw recipe import and require checked Real rejection at the stored tangent and cotangent poles.
fn poles_of_stored_tangent_kernels_are_rejected() {
    // tan(pi/2) and cot(pi) have no real value. Both operands are total.
    for graph in [
        node("PrescaledTan", node("Offset", json!([pi(), -1]))),
        node("PrescaledCot", pi()),
    ] {
        assert!(serde_json::from_value::<Computable>(graph.clone()).is_ok());
        for outcome in import_outcomes(&wire(1, &graph)) {
            assert_eq!(outcome.map(|_| ()), Err(Problem::ParseError));
        }
    }
}

#[test]
/// Require an unknown-certificate outcome when checked replay cannot decide the domain of the reciprocal of sin(pi).
fn undecided_operand_domains_are_unknown_certificates_not_values() {
    // sin(pi) is zero, but bounded refinement and the algebraic separation
    // bound cannot prove a transcendental zero. Its reciprocal is undefined;
    // an undecided domain is neither a value nor a proof of invalidity.
    let graph = node("Inverse", node("PrescaledSin", pi()));
    for outcome in import_outcomes(&wire(1, &graph)) {
        assert_eq!(outcome.map(|_| ()), Err(Problem::UnknownCertificate));
    }
}

#[test]
/// Replay square roots of proven nonnegative inputs and preserve the native absolute-value recipe.
fn proved_boundary_operands_are_admitted() {
    // sqrt(0) is defined. The hidden zero is proved exactly, not refined to a
    // tolerance, so the import keeps the supplied graph and its exact value.
    let root_of_zero = wire(1, &node("Sqrt", hidden_zero()));
    for outcome in import_outcomes(&root_of_zero) {
        let value = outcome.unwrap();
        assert_eq!(serde_json::to_value(&value).unwrap(), root_of_zero);
        assert!(value.certified_sign_until(-64).sign() == Some(hyperreal::RealSign::Zero));
    }
    // Real::abs stores sqrt(x^2) when the sign of x is unresolved. That is
    // defined for every defined x, including sin(pi) when the domain checker cannot prove it zero.
    let absolute = wire(1, &node("Sqrt", node("Square", node("PrescaledSin", pi()))));
    for outcome in import_outcomes(&absolute) {
        assert_eq!(serde_json::to_value(outcome.unwrap()).unwrap(), absolute);
    }
    let native = (Real::pi() - Real::new(Rational::fraction(355, 113).unwrap())).abs();
    assert_eq!(
        Real::from_json(&native.to_json()).unwrap().to_json(),
        native.to_json()
    );
}

/// The public cube root handles sqrt(2) − 2 by odd symmetry, although the
/// stored positive-root kernel rejects that same negative operand. Since
/// −1 < sqrt(2) − 2 < 0, its real cube root lies in the same open interval.
#[test]
fn signed_cube_root_replays_with_an_admitted_radicand() {
    let negative = Real::from(2).sqrt().unwrap() - Real::from(2);
    let root = negative.root_n(3).unwrap();
    let recipe = serde_json::to_value(&root).unwrap();
    for result in import_outcomes(&recipe) {
        let value = result.unwrap();
        assert_eq!(serde_json::to_value(&value).unwrap(), recipe);
        let [lower, upper] = value.certified_rational_interval(-32).unwrap();
        assert!(lower > Rational::new(-1) && upper < Rational::zero());
    }
}

#[test]
/// Check 17 defined Real constructions for deterministic JSON and CBOR replay and overlapping certified intervals at grid −64.
fn defined_native_values_with_opaque_operands_round_trip_unchanged() {
    let pi = Real::pi;
    let third = Rational::fraction(1, 3).unwrap();
    let values = [
        (pi() - Real::from(3)).inverse().unwrap(),
        pi().sqrt().unwrap(),
        (pi() - Real::from(3)).sqrt().unwrap(),
        pi().root_n(3).unwrap(),
        pi().inverse().unwrap().asin().unwrap(),
        (-pi().inverse().unwrap()).asin().unwrap(),
        pi().inverse().unwrap().acos().unwrap(),
        pi().acosh().unwrap(),
        pi().inverse().unwrap().atanh().unwrap(),
        pi().ln().unwrap(),
        (pi() - Real::from(3)).ln_1p().unwrap(),
        Real::from(2).sqrt().unwrap().tan().unwrap(),
        Real::e().tan().unwrap(),
        (pi() / Real::from(7)).unwrap().cot().unwrap(),
        pi().inverse().unwrap().qnorm().unwrap(),
        (pi() * Real::from(third)).sinc().unwrap(),
        (pi().inverse().unwrap()).cosc().unwrap(),
    ];
    for value in values {
        let json = value.to_json();
        let bytes = value.to_bytes();
        let [lo, hi] = value.certified_rational_interval(-64).unwrap();
        for restored in [
            Real::from_json(&json).unwrap(),
            Real::from_bytes(&bytes).unwrap(),
        ] {
            assert_eq!(restored.to_json(), json);
            assert_eq!(restored.to_bytes(), bytes);
            let [restored_lo, restored_hi] = restored.certified_rational_interval(-64).unwrap();
            assert!(restored_lo <= hi && lo <= restored_hi, "{json}");
        }
    }
}

/// Import the exact reciprocal of a scaled principal arctangent with a divisor
/// below the default formatting search floor. Check its signed sample again
/// after negation following replay in each native format.
#[test]
fn tiny_opaque_divisor_replays_and_composes_on_a_coarse_grid() {
    let floor = i32::MIN / 3;
    let p = -floor + 6;
    for sign in [-1, 1] {
        let angle = node("AtanRational", q(sign, 2));
        let graph = node("Inverse", node("Offset", json!([angle, floor - 10])));
        for x in [
            serde_json::from_value::<Computable>(graph.clone()).unwrap(),
            ciborium::de::from_reader::<Computable, _>(cbor(&graph).as_slice()).unwrap(),
        ] {
            let sample = x.approx(p);
            assert!(sample == (sign * 34).into() || sample == (sign * 35).into());
            assert_eq!(x.negate().approx(p), -sample);
        }
    }
}

/// Checked replay must visit each dot-product coefficient even when its weight
/// is zero. Its reciprocal of π is admissible, yielding an exact sum of two.
/// A reciprocal of sqrt(2)² − 2 has no real value.
#[test]
fn zero_weight_cannot_admit_an_undefined_dot_product_coefficient() {
    for i in 0..3 {
        let mut weights = [q(1, 1), q(1, 1), q(1, 1)];
        weights[i] = q(0, 1);
        for (denominator, defined) in [(pi(), true), (hidden_zero(), false)] {
            let mut coefficients = [leaf(1, 1), leaf(1, 1), leaf(1, 1)];
            coefficients[i] = node("Inverse", denominator);
            let graph = node(
                "LinearCombination3",
                json!({"coefficients": coefficients, "values": weights}),
            );
            for outcome in import_outcomes(&wire(1, &graph)) {
                if defined {
                    assert_eq!(
                        outcome.unwrap().exact_rational_normal_form(),
                        Some(Rational::from(2))
                    );
                } else {
                    assert_eq!(outcome.map(|_| ()), Err(Problem::ParseError));
                }
            }
        }
    }
}

/// The principal sum atan(1/2) + atan(1/3) equals π/4. Its
/// difference from π/4 is a valid square-root argument and an
/// invalid divisor, even if the outer scale would hide the pole.
/// Adding a full turn makes the divisor positive.
#[test]
fn arctangent_sum_controls_imported_domains() {
    let angles = add(node("AtanRational", q(1, 2)), node("AtanRational", q(1, 3)));
    let zero = add(angles, multiply(leaf(-1, 4), pi()));
    for scale in [0, 1, -3] {
        let reciprocal = wire(scale, &node("Inverse", zero.clone()));
        for outcome in import_outcomes(&reciprocal) {
            assert_eq!(outcome.unwrap_err(), Problem::ParseError);
        }
    }
    let root = wire(1, &node("Sqrt", zero.clone()));
    for outcome in import_outcomes(&root) {
        assert_eq!(
            outcome.unwrap().refine_sign_until(0),
            Some(hyperreal::RealSign::Zero)
        );
    }
    let positive = add(zero, multiply(leaf(2, 1), pi()));
    let reciprocal = wire(1, &node("Inverse", positive));
    for outcome in import_outcomes(&reciprocal) {
        assert_eq!(
            outcome.unwrap().refine_sign_until(0),
            Some(hyperreal::RealSign::Positive)
        );
    }
}
