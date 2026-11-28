//! Exact reciprocal closure at the minimum stored signed pi exponent.
//!
//! The input is admitted symbolic geometry data, not an invalid exponent or a
//! resource-exhaustion request. Its reciprocal must retain the exact value even
//! when the positive exponent no longer fits the compact certificate.

use hyperreal::{Rational, Real};

/// Construct pi^-32768 using fifteen exact squarings of the reciprocal of pi.
/// Each intermediate exponent fits the existing signed certificate.
fn minimum_pi_power() -> Real {
    let mut value = Real::pi().inverse().unwrap();
    for _ in 0..15 {
        value = &value * &value;
    }
    value
}

/// Exercise all reciprocal and rational-numerator division routes. The input
/// is nonzero by construction; product cancellation must prove exactly one,
/// independently of any primitive approximation of the enormous reciprocal.
fn assert_reciprocal_routes(value: &Real) {
    for route in 0..6 {
        let inverse = match route {
            0 => value.clone().inverse().unwrap(),
            1 => value.inverse_ref().unwrap(),
            2 => value.inverse_ref_assuming_nonzero().unwrap(),
            3 => (Real::one() / value).unwrap(),
            4 => (&Real::one() / value).unwrap(),
            _ => {
                let mut numerator = Real::one();
                numerator /= value;
                numerator
            }
        };
        assert_eq!(
            (value * &inverse).exact_rational_normal_form(),
            Some(Rational::one()),
            "reciprocal route {route}"
        );
        let size = inverse.representation_size(128);
        assert!(size.complete && size.nodes <= 64 && size.depth <= 32);
        #[cfg(feature = "serde")]
        {
            let replay = Real::from_json(&inverse.to_json()).unwrap();
            assert_eq!(
                (value * replay).exact_rational_normal_form(),
                Some(Rational::one()),
                "native reciprocal replay route {route}"
            );
        }
    }
}

/// Preserve the original plain and radical-product boundary cases through
/// reciprocal construction and exact subsequent multiplication, with both signs
/// and a nonunit rational scale.
#[test]
fn minimum_pi_exponent_reciprocals_preserve_exact_cancellation() {
    let base = minimum_pi_power();
    let root = Real::from(2).sqrt().unwrap();
    let exponential = Real::new(Rational::fraction(1, 3).unwrap()).exp().unwrap();
    for value in [
        base.clone(),
        &base * &root,
        &base * &exponential,
        &base * exponential * root,
    ] {
        for scale in [Rational::one(), Rational::fraction(-3, 5).unwrap()] {
            assert_reciprocal_routes(&(Real::new(scale) * &value));
        }
    }
}

/// The original native inputs omit a computable payload because their named
/// certificates define it. Import must continue admitting both representations,
/// and every reciprocal route must consume the imported value exactly.
#[cfg(feature = "serde")]
#[test]
fn native_minimum_pi_exponent_reciprocals_preserve_exact_cancellation() {
    for class in [
        r#"{"ConstProduct":{"pi_power":-32768,"exp_power":{"sign":0,"numerator":[],"denominator":[1]}}}"#,
        r#"{"ConstProductSqrt":{"pi_power":-32768,"exp_power":{"sign":0,"numerator":[],"denominator":[1]},"radicand":{"sign":1,"numerator":[2],"denominator":[1]}}}"#,
    ] {
        let source = format!(
            r#"{{"rational":{{"sign":1,"numerator":[1],"denominator":[1]}},"class":{class},"computable":null}}"#
        );
        let value = Real::from_json(&source).unwrap();
        assert_reciprocal_routes(&value);
    }
}

/// Reconsume serialized boundary values and their reciprocals in a new process,
/// where no source allocation or warmed proof cache from construction survives.
/// The child receives only native definitions and must prove both products one.
#[cfg(feature = "serde")]
#[test]
fn reciprocal_native_replay_is_independent_of_process_state() {
    use std::io::{Read, Write};
    if std::env::var_os("HYPERREAL_RECIPROCAL_REPLAY_CHILD").is_some() {
        let mut input = String::new();
        std::io::stdin().read_to_string(&mut input).unwrap();
        let pairs: Vec<(String, String)> = serde_json::from_str(&input).unwrap();
        assert_eq!(pairs.len(), 2);
        for (value, inverse) in pairs {
            let value = Real::from_json(&value).unwrap();
            let inverse = Real::from_json(&inverse).unwrap();
            assert_eq!(
                (value * inverse).exact_rational_normal_form(),
                Some(Rational::one())
            );
        }
        return;
    }
    let base = minimum_pi_power();
    let exponential = Real::new(Rational::fraction(1, 3).unwrap()).exp().unwrap();
    let pairs: Vec<_> = [
        base.clone(),
        base * exponential * Real::from(2).sqrt().unwrap(),
    ]
    .into_iter()
    .map(|value| (value.to_json(), value.inverse_ref().unwrap().to_json()))
    .collect();
    let mut child = std::process::Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "reciprocal_native_replay_is_independent_of_process_state",
        ])
        .env("HYPERREAL_RECIPROCAL_REPLAY_CHILD", "1")
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(serde_json::to_string(&pairs).unwrap().as_bytes())
        .unwrap();
    let output = child.wait_with_output().unwrap();
    assert!(
        output.status.success(),
        "fresh replay failed: {}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
}
