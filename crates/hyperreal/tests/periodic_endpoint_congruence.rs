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

/// Reflect signed rational longitudes across a seam. Independent decoding
/// must preserve the proof for small and deferred large rational arguments.
#[test]
fn mirrored_rational_longitudes_survive_replay() {
    let gap = Rational::fraction(1, 1_000_000_000_000_u64).unwrap();
    for (n, d) in [(1, 3), (-1, 4), (2, 3), (5, 7), (6, 7), (8, 1), (-25, 3)] {
        let phase = Real::new(Rational::fraction(n, d).unwrap());
        let reflected = Real::tau() - &phase;
        for (actual, expected) in [
            (reflected.clone().sin(), -phase.clone().sin()),
            (reflected.cos(), phase.cos()),
        ] {
            let bytes = serde_json::to_vec(&actual).unwrap();
            let decoded: Real = serde_json::from_slice(&bytes).unwrap();
            for (a, b) in [(&decoded, &expected), (&expected, &decoded)] {
                assert_eq!((a - b).exact_rational_normal_form(), Some(Rational::zero()));
                assert_eq!(
                    (a - b + Real::new(gap.clone())).exact_rational_normal_form(),
                    Some(gap.clone())
                );
            }
            assert_eq!(serde_json::to_vec(&decoded).unwrap(), bytes);
        }
    }
}

/// Only a successful rational projection may report the trig proof.
#[cfg(feature = "dispatch-trace")]
#[test]
fn reflected_angle_dispatch_uses_one_congruence_proof() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for n in [1, 24] {
        let phase = Real::new(Rational::fraction(n, 3).unwrap());
        let reflected = (Real::tau() - &phase).sin();
        let residual = reflected + phase.sin();
        reset();
        let result = with_recording(|| residual.exact_rational_normal_form());
        let trace = take_trace();
        assert_eq!(result, Some(Rational::zero()));
        assert_eq!(
            trace.path_count("computable", "normal_form", "trig-congruence-quotient"),
            1
        );
    }
}

/// A specialized cos(π/2 − r) stores r and represents sin(r). Its
/// sine counterpart represents cos(r). Check both signs of the source
/// and all four odd quarter turns after independently decoding the result.
#[test]
fn complementary_rational_kernels_replay_odd_quarter_turns() {
    for (n, d) in [(1, 1), (-1, 1), (7, 5), (-7, 5), (149, 100)] {
        let t = Real::new(Rational::fraction(n, d).unwrap());
        let sine = t.clone().sin();
        let cosine = t.clone().cos();
        for k in [-3, -1, 1, 3] {
            let shift = Real::pi() * Real::new(Rational::fraction(k, 2).unwrap());
            let angle = shift - &t;
            let sign = Real::from(if k.rem_euclid(4) == 1 { 1 } else { -1 });
            for (actual, expected) in [
                (angle.clone().sin(), &sign * &cosine),
                (angle.cos(), &sign * &sine),
            ] {
                let bytes = serde_json::to_vec(&actual).unwrap();
                let decoded: Real = serde_json::from_slice(&bytes).unwrap();
                for (a, b) in [(&decoded, &expected), (&expected, &decoded)] {
                    assert_eq!(
                        (a - b).exact_rational_normal_form(),
                        Some(Rational::zero()),
                        "{n}/{d}, k={k}"
                    );
                }
            }
        }
    }
}

/// Sixteen reflected pairs can fill the projection table even though the
/// last coordinate has a signed representative. Replay both a rational
/// and a symbolic last pair and preserve the nonzero residual.
#[test]
fn mixed_reflections_reuse_the_last_coordinate_after_replay() {
    let root = Real::from(2).sqrt().unwrap();
    for symbolic in [1, 8, 15, 16] {
        let mut sum = Real::from(7);
        let mut reflected = Vec::new();
        for i in 1..=16 {
            let q = Real::new(Rational::fraction(i, 64).unwrap());
            let angle = if i <= symbolic { q * &root } else { q };
            reflected.push((Real::tau() - &angle).sin());
            sum += angle.sin();
        }
        for value in reflected {
            sum += value;
        }
        let bytes = serde_json::to_vec(&sum).unwrap();
        let decoded: Real = serde_json::from_slice(&bytes).unwrap();
        for value in [sum, decoded] {
            #[cfg(feature = "dispatch-trace")]
            let result = {
                use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
                reset();
                let result = with_recording(|| value.exact_rational_normal_form());
                assert_eq!(
                    take_trace().path_count(
                        "computable",
                        "normal_form",
                        "trig-congruence-quotient"
                    ),
                    1
                );
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = value.exact_rational_normal_form();
            assert_eq!(result, Some(Rational::from(7)), "{symbolic} symbolic pairs");
        }
    }
}
