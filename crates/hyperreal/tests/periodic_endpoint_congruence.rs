//! Independently serialized circle endpoints retain their common exact angle.
#![cfg(feature = "serde")]
use hyperreal::{Rational, Real};

/// Four archived coordinate pairs from independently represented circle endpoints.
const PAIRS: &str = include_str!("fixtures/periodic-endpoint-pairs.json");

/// Decode all four pairs afresh, including their expression graphs.
fn endpoint_pairs() -> [[Real; 2]; 4] {
    serde_json::from_str(PAIRS).unwrap()
}

/// Require both directed differences of each pair to normalize to exact zero.
#[test]
fn replayed_endpoint_differences_have_exact_zero_certificates() {
    for [a, b] in endpoint_pairs() {
        assert_eq!(
            (&a - &b).exact_rational_normal_form(),
            Some(Rational::zero())
        );
        assert_eq!(
            (&b - &a).exact_rational_normal_form(),
            Some(Rational::zero())
        );
    }
}

/// Perturb each zero difference by ±10⁻¹² and recover that signed rational exactly.
#[test]
fn endpoint_proofs_preserve_small_signed_coordinate_offsets() {
    let epsilon = Rational::fraction(1, 1_000_000_000_000_u64).unwrap();
    for sign in [-1, 1] {
        let offset = &epsilon * Rational::from(sign);
        for [a, b] in endpoint_pairs() {
            assert_eq!(
                (a - b + Real::new(offset.clone())).exact_rational_normal_form(),
                Some(offset.clone())
            );
        }
    }
}

/// Opposite ends of a full turn at √2 can use different Taylor kernels.
/// Each independent coordinate must retain its exact signed residual after replay.
#[test]
fn quarter_turn_reduction_replays_algebraic_phases() {
    for radicand in [2, 3] {
        let phase = Real::from(radicand).sqrt().unwrap();
        for shifted in [&phase + Real::tau(), &phase - Real::tau()] {
            for (first, second) in [
                (phase.clone().sin(), shifted.clone().sin()),
                (phase.clone().cos(), shifted.cos()),
            ] {
                let json = serde_json::to_string(&second).unwrap();
                let decoded: Real = serde_json::from_str(&json).unwrap();
                for (a, b) in [(&first, &decoded), (&decoded, &first)] {
                    assert_eq!((a - b).exact_rational_normal_form(), Some(Rational::zero()));
                    let gap = Rational::fraction(1, 1_000_000_000_000_u64).unwrap();
                    assert_eq!(
                        (a - b + Real::new(gap.clone())).exact_rational_normal_form(),
                        Some(gap)
                    );
                }
            }
        }
    }
}
