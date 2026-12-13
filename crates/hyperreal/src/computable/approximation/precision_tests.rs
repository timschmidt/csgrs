//! Integer-sample exponents and series working grids at word-size boundaries.

use super::*;

#[test]
/// Check both signs and the first/last integers of nine selected bit widths.
/// Seven precision choices per width include representable extreme exponents;
/// all 252 comparisons use an independent `i64` addition for the expected result.
/// Duplicate endpoint patterns at width one remain intentional loop executions.
fn approximation_msd_preserves_representable_endpoints() {
    for bits in [1_u32, 2, 3, 31, 32, 63, 64, 128, 256] {
        let first = BigInt::one() << (bits - 1);
        let last = (&first << 1) - BigInt::one();
        for precision in [
            i32::MIN,
            i32::MIN + 1,
            -129,
            -1,
            0,
            1,
            i32::MAX - (bits as i32 - 1),
        ] {
            let expected = i64::from(precision) + i64::from(bits) - 1;
            for magnitude in [&first, &last] {
                for input in [magnitude.clone(), -magnitude] {
                    assert_eq!(i64::from(msd_from_appr(precision, &input)), expected);
                }
            }
        }
    }
}

#[test]
/// Require a panic for each sign of the two-bit sample at maximum precision.
/// Its exponent is `i32::MAX + 1`; the checked helper must reject it rather than
/// wrap. This verifies the existing panic contract, not a typed error outcome.
fn approximation_msd_does_not_wrap_an_unrepresentable_exponent() {
    for input in [BigInt::from(-2), BigInt::from(2)] {
        assert!(std::panic::catch_unwind(|| msd_from_appr(i32::MAX, &input)).is_err());
    }
}

/// The integer guard is the least k with 2^k strictly greater than the magnitude.
/// Check signed power-of-two neighbours, including the floating-log counterexample.
#[test]
fn guard_bits_cover_every_signed_power_boundary() {
    for power in 0..=63 {
        for offset in [-1_i128, 0, 1] {
            for sign in [-1_i128, 1] {
                let Ok(input) = i64::try_from(sign * ((1_i128 << power) + offset)) else {
                    continue;
                };
                let magnitude = i128::from(input).abs();
                let expected = (0..=64).find(|k| 1_i128 << k > magnitude).unwrap();
                assert_eq!(bound_log2(input), expected, "input {input}");
            }
        }
    }
}

/// The last representable working grid is valid. The next finer request fails before evaluation.
#[test]
fn series_precision_checks_the_final_grid_after_wide_arithmetic() {
    for (extra_terms, guard_bits) in [(2, 2), (2, 4), (4, 4), (4, 5)] {
        for p in [0, -1, -2, -511, -512, -513, -1_000_000, i32::MIN + 128] {
            let terms = -i64::from(p) / 2 + i64::from(extra_terms);
            let bits = (0..=32).find(|bits| 1_i64 << bits > 2 * terms).unwrap();
            assert_eq!(
                series_working_precision(p, extra_terms, guard_bits),
                p - bits - guard_bits
            );
        }
        // At this boundary twice the term estimate lies between 2^30 and 2^31.
        let last = i32::MIN + 31 + guard_bits;
        assert_eq!(
            series_working_precision(last, extra_terms, guard_bits),
            i32::MIN
        );
        for p in [last - 1, i32::MIN + 1, i32::MIN] {
            assert!(
                std::panic::catch_unwind(|| series_working_precision(p, extra_terms, guard_bits))
                    .is_err()
            );
        }
    }
}

/// An impossible integral-atan demand fails before constructing its large fixed-point numerator.
/// A subsequent request agrees with an independent directed rational enclosure for atan(1/2).
#[test]
fn integral_atan_retries_after_unrepresentable_precision() {
    let denominator = BigInt::from(2);
    assert!(std::panic::catch_unwind(|| atan(&None, &denominator, i32::MIN)).is_err());
    let sample = atan(&None, &denominator, -8);
    // The fourth and fifth partial sums of the alternating atan(1/2) series
    // both lie between 118/256 and 119/256.
    assert!(sample == BigInt::from(118) || sample == BigInt::from(119));
}

/// Compare the signed recurrence divisor to an independent wide product on both sides of i32 overflow.
#[test]
fn trig_series_divisors_retain_sign_and_value() {
    for n in [2, 3, 46_340, 46_341, 46_342, 46_343, 65_536, i32::MAX] {
        let expected = i128::from(n) - i128::from(n).pow(2);
        assert_eq!(i128::from(trig_series_divisor(n)), expected);
    }
}

/// Truncation on a fine grid retains the sign and all fraction bits, including zero at minimum precision.
#[test]
fn rational_fine_grid_magnitudes_cover_the_signed_precision_boundary() {
    assert_eq!(ratio(&Rational::zero(), i32::MIN), BigInt::zero());
    for numerator in [-257, -3, 0, 3, 257] {
        let value = Rational::fraction(numerator, 7).unwrap();
        for bits in [1, 2, 31, 32, 65, 127] {
            let expected = (BigInt::from(numerator) << bits) / 7;
            assert_eq!(ratio(&value, -bits), expected);
        }
    }
}

/// A wrapped child grid would let the parent cache zero for the exact integer two.
/// Exercise both the public frame evaluator and the raw kernel, then retry the same node.
#[test]
fn linear_child_grid_underflow_preserves_retry() {
    for recipe in [
        Approximation::Add(Computable::one(), Computable::one()),
        Approximation::Offset(Computable::one(), 1),
    ] {
        let value = raw(recipe.clone());
        assert!(std::panic::catch_unwind(|| value.approx(i32::MIN)).is_err());
        assert!(value.internal.cache_snapshot().is_none());
        assert!(std::panic::catch_unwind(|| recipe.approximate(&None, i32::MIN)).is_err());
        assert_eq!(value.approx(0), BigInt::from(2));
        assert_eq!(recipe.approximate(&None, 0), BigInt::from(2));
    }
}

/// The smallest offset at the coarsest precision transports the request beyond i32::MAX.
/// Both signs are strictly within half a unit of zero, even after applying the offset twice.
#[test]
fn coarse_offset_transport_rounds_at_the_requested_grid() {
    for sign in [-1, 1] {
        let child = Computable::integer(BigInt::from(sign));
        let offset = Approximation::Offset(child, i32::MIN);
        assert_eq!(offset.approximate(&None, i32::MAX), BigInt::zero());
        let value = raw(offset);
        assert_eq!(value.approx(i32::MAX), BigInt::zero());
        assert_eq!(value.approx(i32::MIN), BigInt::from(sign));
        assert_eq!(
            raw(Approximation::Offset(value, i32::MIN)).approx(0),
            BigInt::zero()
        );
    }
}

/// Proved zero has no reciprocal. Neither the raw kernel nor an infallibly constructed
/// expression may publish a numeric sample; checked admission retains the domain error.
#[test]
fn reciprocal_of_certified_zero_cannot_publish_a_sample() {
    let zero = Computable::zero();
    assert!(matches!(
        zero.clone().inverse_until(-32),
        Err(crate::Problem::DivideByZero)
    ));
    let invalid = zero.clone().inverse();
    for precision in [0, -32] {
        assert!(std::panic::catch_unwind(|| invalid.approx(precision)).is_err());
        assert!(invalid.internal.cache_snapshot().is_none());
        assert!(std::panic::catch_unwind(|| inverse(&None, &zero, precision)).is_err());
    }
}

/// Coarsening may still produce a nonzero integer. Odd positive and negative
/// samples put the virtual child grid exactly at a tie on the requested grid.
#[test]
fn offset_above_maximum_grid_preserves_signed_halfway_values() {
    for (n, expected) in [(-7, -3), (-6, -3), (-5, -2), (5, 3), (6, 3), (7, 4)] {
        let large = raw(Approximation::Offset(
            Computable::integer(n.into()),
            i32::MAX,
        ));
        let parent = Approximation::Offset(large, -1);
        assert_eq!(parent.approximate(&None, i32::MAX), BigInt::from(expected));
        assert_eq!(raw(parent).approx(i32::MAX), BigInt::from(expected));
    }
}

/// With no four-bit cutoff available, two guard bits still suffice to add two tiny dyadics.
/// A raw zero operand can also forward the other term at the finest grid without guards.
#[test]
fn addition_completes_when_its_optional_magnitude_cutoff_does_not_fit() {
    let tiny = raw(Approximation::Offset(Computable::one(), i32::MIN));
    let sum = Approximation::Add(tiny.clone(), tiny.clone());
    assert_eq!(sum.approximate(&None, i32::MIN + 2), BigInt::one());
    assert_eq!(raw(sum).approx(i32::MIN + 2), BigInt::one());
    assert_eq!(
        add(&None, &Computable::zero(), &tiny, i32::MIN),
        BigInt::one()
    );
}

/// The quotient 1/(±1) has a zero sample on the coarsest grid. A finer request
/// whose divisor guard cannot fit must fail before allocating an oversized dividend.
#[test]
fn reciprocal_grid_planning_respects_both_precision_endpoints() {
    for n in [-1, 1] {
        let denominator = Computable::integer(n.into());
        assert_eq!(inverse(&None, &denominator, i32::MAX), BigInt::zero());
        assert!(std::panic::catch_unwind(|| inverse(&None, &denominator, i32::MIN)).is_err());
        assert_eq!(inverse(&None, &denominator, -8), BigInt::from(n * 256));
    }
}
