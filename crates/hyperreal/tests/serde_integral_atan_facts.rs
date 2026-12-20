//! Check the real branch of sine and cosine after native replay of atan(1/n).
//! Exact squares determine magnitudes. The sign of the scaled angle determines
//! the sine branch for the unit outer scales used in the square checks.
#![cfg(feature = "serde")]

use hyperreal::{Computable, Problem, Rational, Real, RealSign};
use num::{BigInt, BigUint, One};
use rug::{Float, Rational as Q, float::Round};
use serde_json::{Value, json};
use std::cmp::Ordering;

/// Release the thread-local MPFR cache used by the legacy enclosure oracle.
#[path = "support/mpfr.rs"]
mod mpfr;

/// Encode a source-shaped JSON value as CBOR for the independent binary reader.
fn bytes(value: &Value) -> Vec<u8> {
    let mut bytes = Vec::new();
    ciborium::ser::into_writer(value, &mut bytes).unwrap();
    bytes
}

/// For nonzero n, the right triangle with tangent 1/n gives the sine and
/// cosine squares 1/(1+n²) and n²/(1+n²) on the principal branch.
fn squared_expectations(n: &BigInt) -> [Rational; 2] {
    let square = n * n;
    let denominator = (&square + BigInt::one()).to_biguint().unwrap();
    [
        Rational::from_bigint_fraction(BigInt::one(), denominator.clone()).unwrap(),
        Rational::from_bigint_fraction(square, denominator).unwrap(),
    ]
}

/// Determine the sine sign for scale 0 or ±1 from the signed integer n.
fn sine_sign(n: &BigInt, scale: i64) -> RealSign {
    match (n * scale).sign() {
        num::bigint::Sign::Minus => RealSign::Negative,
        num::bigint::Sign::NoSign => RealSign::Zero,
        num::bigint::Sign::Plus => RealSign::Positive,
    }
}

/// Require the selected sign and an exact zero residual against the independent square.
fn check_native_trig(value: Computable, expected: &Rational, sign: RealSign) {
    assert_eq!(value.sign_until(0), Some(sign));
    assert_eq!(
        value
            .square()
            .add(Computable::rational(-expected.clone()))
            .sign_until(0),
        Some(RealSign::Zero)
    );
}

/// Check the signed branch of a decoded Real and compare its square to the exact rational.
fn check_real_trig(value: &Real, expected: &Rational, sign: RealSign) {
    assert_eq!(value.certified_sign_until(0).sign(), Some(sign));
    assert_eq!(
        (value * value)
            .certified_cmp_until(&Real::from(expected.clone()), 0)
            .ordering(),
        Some(Ordering::Equal)
    );
}

/// Replay signed unit, small and 513-bit denominator nodes through JSON and CBOR.
/// Check exact trig squares and branch signs for the native and unit-scale forms,
/// the zero-scale cotangent failure, and directed enclosures for the double angle.
#[test]
fn integral_atan_retains_trig_facts_through_interchange() {
    let denominators = [
        BigInt::one(),
        BigInt::from(2),
        BigInt::from(5),
        BigInt::from(239),
        BigInt::one() << 512,
    ];
    for n in denominators.into_iter().flat_map(|n| [-n.clone(), n]) {
        // theta=atan(1/n): sin(theta)^2=1/(n^2+1),
        // cos(theta)^2=n^2/(n^2+1), cot(theta)=n.
        let expected = squared_expectations(&n);
        let graph = json!({"internal":{"IntegralAtan":n}});
        let collection = json!([graph]);
        let mut json_values: Vec<Computable> = serde_json::from_value(collection.clone()).unwrap();
        let mut cbor_values: Vec<Computable> =
            ciborium::de::from_reader(bytes(&collection).as_slice()).unwrap();
        let angles = [
            serde_json::from_value::<Computable>(graph.clone()).unwrap(),
            ciborium::de::from_reader(bytes(&graph).as_slice()).unwrap(),
            json_values.pop().unwrap(),
            cbor_values.pop().unwrap(),
        ];
        for angle in angles {
            assert_eq!(serde_json::to_value(&angle).unwrap(), graph);
            for warm in [false, true] {
                if warm {
                    let _ = angle.approx(-128);
                }
                for (value, square, sign) in [
                    (angle.clone().sin(), &expected[0], sine_sign(&n, 1)),
                    (angle.clone().cos(), &expected[1], RealSign::Positive),
                ] {
                    let wire = serde_json::to_value(&value).unwrap();
                    let mut encoded = Vec::new();
                    ciborium::ser::into_writer(&value, &mut encoded).unwrap();
                    check_native_trig(value, square, sign);
                    check_native_trig(serde_json::from_value(wire).unwrap(), square, sign);
                    check_native_trig(
                        ciborium::de::from_reader(encoded.as_slice()).unwrap(),
                        square,
                        sign,
                    );
                }
            }
            assert_eq!(serde_json::to_value(angle).unwrap(), graph);
        }
        for scale in [0, 1, -1, 2] {
            let wire =
                json!({"rational":Rational::new(scale),"class":"Irrational","computable":graph});
            let cbor = ciborium::Value::serialized(&wire).unwrap();
            let collection = json!([wire]);
            let mut json_values: Vec<Real> = serde_json::from_value(collection.clone()).unwrap();
            let mut cbor_values: Vec<Real> =
                ciborium::de::from_reader(bytes(&collection).as_slice()).unwrap();
            let angles = [
                Real::from_json(&wire.to_string()).unwrap(),
                Real::from_bytes(&bytes(&wire)).unwrap(),
                Real::try_from(&cbor).unwrap(),
                Real::try_from(cbor).unwrap(),
                json_values.pop().unwrap(),
                cbor_values.pop().unwrap(),
            ];
            for angle in angles {
                let original_json = angle.to_json();
                let original_cbor = angle.to_bytes();
                for warm in [false, true] {
                    if warm {
                        let _ = angle.certified_rational_interval(-128).unwrap();
                    }
                    let sine = angle.clone().sin();
                    let cosine = angle.clone().cos();
                    if scale == 2 {
                        // A scaled atan must not be mistaken for the unscaled
                        // angle: sin(2 theta)=2n/(n^2+1),
                        // cos(2 theta)=(n^2-1)/(n^2+1).
                        let square = &n * &n;
                        let denominator = (&square + BigInt::one()).to_biguint().unwrap();
                        let twice_sine = Rational::from_bigint_fraction(
                            &n * BigInt::from(2),
                            denominator.clone(),
                        )
                        .unwrap();
                        let twice_cosine =
                            Rational::from_bigint_fraction(square - BigInt::one(), denominator)
                                .unwrap();
                        for (value, target) in [(sine, twice_sine), (cosine, twice_cosine)] {
                            let [lo, hi] = value.certified_rational_interval(-128).unwrap();
                            assert!(lo <= target && hi >= target);
                        }
                    } else {
                        let squares = if scale == 0 {
                            [Rational::zero(), Rational::one()]
                        } else {
                            expected.clone()
                        };
                        for (value, square, sign) in [
                            (sine, &squares[0], sine_sign(&n, scale)),
                            (cosine, &squares[1], RealSign::Positive),
                        ] {
                            check_real_trig(&value, square, sign);
                            let json = value.to_json();
                            let cbor = value.to_bytes();
                            check_real_trig(&Real::from_json(&json).unwrap(), square, sign);
                            check_real_trig(&Real::from_bytes(&cbor).unwrap(), square, sign);
                            assert_eq!(value.to_json(), json);
                            assert_eq!(value.to_bytes(), cbor);
                        }
                        if scale == 0 {
                            assert!(matches!(angle.clone().cot(), Err(Problem::NotANumber)));
                        } else {
                            let cotangent = angle.clone().cot().unwrap();
                            let expected = Real::from(Rational::from_bigint(&n * scale));
                            assert_eq!(
                                cotangent.certified_cmp_until(&expected, 0).ordering(),
                                Some(Ordering::Equal)
                            );
                            assert_eq!(
                                (cotangent - expected).certified_sign_until(0).sign(),
                                Some(RealSign::Zero)
                            );
                        }
                    }
                }
                assert_eq!(angle.to_json(), original_json);
                assert_eq!(angle.to_bytes(), original_cbor);
            }
        }
    }
}

/// Bound the signed principal sine or cosine by outward 512-bit MPFR square
/// roots. The six legacy denominators fit the i64 products used for the radicand.
fn legacy_bounds(n: i64, sine: bool) -> [Rational; 2] {
    let square = Q::from((if sine { 1 } else { n * n }, n * n + 1));
    let mut lo = Float::with_val_round(512, &square, Round::Down).0;
    let mut hi = Float::with_val_round(512, &square, Round::Up).0;
    lo.sqrt_round(Round::Down);
    hi.sqrt_round(Round::Up);
    let [lo, hi] = [lo, hi].map(|v| {
        v.to_rational()
            .unwrap()
            .to_string()
            .parse::<Rational>()
            .unwrap()
    });
    if sine && n < 0 { [-hi, -lo] } else { [lo, hi] }
}

/// Check the signed denominator and native or unit-scale Real source of each
/// archived row. Replay the 24 derived graphs in both encodings and enclose the independent
/// signed root at coarse and fine precision before checking stable JSON.
#[test]
fn prior_integral_atan_trig_graphs_remain_consumable() {
    mpfr::cleanup_on_thread_exit();
    let fixture: Value =
        serde_json::from_str(include_str!("fixtures/integral_atan_legacy_trig.json")).unwrap();
    assert_eq!(
        fixture["target_revision"],
        "d5b16c26471768ff53a59fbce8285e288c447e2f"
    );
    let rows = fixture["rows"].as_array().unwrap();
    assert_eq!(rows.len(), 24);
    let mut seen = std::collections::BTreeSet::new();
    for row in rows {
        let n = row["denominator"].as_i64().unwrap();
        let op = row["operation"].as_str().unwrap();
        let mode = row["mode"].as_str().unwrap();
        assert!([-5, -2, -1, 1, 2, 5].contains(&n));
        assert!(matches!(op, "sin" | "cos"));
        assert!(
            seen.insert((mode, n, op)),
            "duplicate legacy case {mode} {n} {op}"
        );
        let graph = json!({"internal": {"IntegralAtan": BigInt::from(n)}});
        let source = match mode {
            "native" => graph,
            "real" => {
                json!({"rational": Rational::one(), "class": "Irrational", "computable": graph})
            }
            _ => panic!("unknown legacy mode {mode}"),
        };
        assert_eq!(row["source_json"], source, "legacy source {mode} {n} {op}");
        let bounds = legacy_bounds(n, op == "sin");
        let wire = &row["derived_json"];
        let encoded: Vec<u8> = serde_json::from_value(row["derived_cbor"].clone()).unwrap();
        if mode == "native" {
            for value in [
                serde_json::from_value::<Computable>(wire.clone()).unwrap(),
                ciborium::de::from_reader(encoded.as_slice()).unwrap(),
            ] {
                let before = serde_json::to_value(&value).unwrap();
                for p in [0, -128, 0] {
                    let unit = Rational::from_bigint_fraction(BigInt::one(), BigUint::one() << -p)
                        .unwrap();
                    let center = Rational::from_bigint(value.approx(p)) * &unit;
                    assert!(&center - &unit <= bounds[0] && &center + &unit >= bounds[1]);
                }
                assert_eq!(serde_json::to_value(&value).unwrap(), before);
            }
        } else {
            assert_eq!(mode, "real");
            for value in [
                Real::from_json(&wire.to_string()).unwrap(),
                Real::from_bytes(&encoded).unwrap(),
            ] {
                let before = value.to_json();
                for p in [0, -128, 0] {
                    let [lo, hi] = value.certified_rational_interval(p).unwrap();
                    assert!(lo <= bounds[0] && hi >= bounds[1]);
                }
                assert_eq!(value.to_json(), before);
            }
        }
    }
}
