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
                    assert_eq!(msd_from_appr(precision, &input), i128::from(expected));
                }
            }
        }
    }
}

#[test]
/// A two-bit sample at maximum precision exceeds the public exponent range for either sign.
/// Numerical planning retains the wide exponent; the narrow fact query must still decline it.
fn approximation_msd_does_not_wrap_an_unrepresentable_exponent() {
    for input in [BigInt::from(-2), BigInt::from(2)] {
        assert_eq!(msd_from_appr(i32::MAX, &input), i128::from(i32::MAX) + 1);
        assert_eq!(
            crate::verified::word::checked_bit_length_msd(input.bits(), 1, false, i32::MAX),
            None
        );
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

/// Squaring or multiplying one at the finest grid needs guard bits below i32::MIN.
/// A failed request must leave the root usable on an ordinary grid.
#[test]
fn product_and_square_fine_grid_failure_preserves_retry() {
    for recipe in [
        Approximation::Square(Computable::one()),
        Approximation::Multiply(Computable::one(), Computable::one()),
    ] {
        let value = raw(recipe);
        assert!(std::panic::catch_unwind(|| value.approx(i32::MIN)).is_err());
        assert!(value.internal.cache_snapshot().is_none());
        assert_eq!(value.approx(-4), BigInt::from(16));
    }
}

/// A product of two tiny dyadics remains small even when the desired child
/// grid lies above i32::MAX. Use the integer 16 on a grid where their product is exact.
#[test]
fn tiny_product_can_refine_after_a_coarse_request() {
    for n in [-1, 1] {
        let tiny = raw(Approximation::Offset(
            Computable::integer(n.into()),
            -1_000_000_000,
        ));
        let product = raw(Approximation::Multiply(tiny.clone(), tiny));
        assert_eq!(product.approx(i32::MAX), BigInt::zero());
        assert_eq!(product.approx(-2_000_000_004), BigInt::from(16));
    }
}

/// Two representable child exponents can sum below i32::MIN while the output-grid
/// adjustment is just six bits. Squaring and signed multiplication must both complete.
#[test]
fn product_rescaling_preserves_the_minimum_grid() {
    let dyadic = |n: i32| {
        raw(Approximation::Offset(
            Computable::integer(n.into()),
            i32::MIN / 2,
        ))
    };
    let negative = dyadic(-1_i32);
    assert_eq!(
        raw(Approximation::Square(negative.clone())).approx(i32::MIN),
        BigInt::one()
    );
    let signed_product = raw(Approximation::Multiply(dyadic(1), negative));
    assert_eq!(signed_product.approx(i32::MIN), BigInt::from(-1));
}

/// The second magnitude can exceed i32 even when both child requests fit and
/// the product needs only a small integer. Test positive and negative samples.
#[test]
fn oversized_sample_binade_still_plans_a_representable_product() {
    for n in [-4, 4] {
        let large = raw(Approximation::Offset(
            Computable::integer(n.into()),
            i32::MAX,
        ));
        assert_eq!(
            multiply_with_known_msd(&None, &Computable::one(), 0, &large, i32::MAX),
            BigInt::from(n)
        );
    }
}

/// The right-shift distance may exceed the native precision width. Rounding small
/// signed numerators at such a coarse grid needs no large integer allocation.
#[test]
fn wide_product_rounding_preserves_sign_and_halfway_convention() {
    for shift in [i64::MIN, i64::from(i32::MIN) - 1, i64::from(i32::MIN)] {
        for n in [-7, -1, 0, 1, 7] {
            assert_eq!(scale(BigInt::from(n), shift), BigInt::zero());
        }
    }
    for (n, rounded) in [(-3, -1), (-1, 0), (1, 1), (3, 2)] {
        assert_eq!(scale(BigInt::from(n), -1_i64), BigInt::from(rounded));
    }
}

/// A wrapped aggregate grid would cache zero for an exact sum of three. Require
/// failure before publication and an ordinary exact sample on the same node.
#[test]
fn weighted_sum_fine_grid_failure_preserves_retry() {
    let sum = Computable::linear_combination3(
        std::array::from_fn(|_| Computable::one()),
        std::array::from_fn(|_| Rational::one()),
    );
    assert!(std::panic::catch_unwind(|| sum.approx(i32::MIN)).is_err());
    assert!(sum.internal.cache_snapshot().is_none());
    assert_eq!(sum.approx(-4), BigInt::from(48));
}

/// The term grid can be finer than i32::MIN when its coefficient request still fits.
/// Sum three independently scaled integer powers of two on the finest output grid.
#[test]
fn weighted_guards_can_cross_the_finest_output_grid() {
    for sign in [-1, 1] {
        let coefficients = [1, -3, 5].map(|n| {
            raw(Approximation::Offset(
                Computable::integer(BigInt::from(sign * n)),
                i32::MIN + 16,
            ))
        });
        let weights = [1, 2, 3].map(|n| Rational::fraction(n, 65536).unwrap());
        let sum = Computable::linear_combination3(coefficients, weights);
        assert_eq!(sum.approx(i32::MIN), BigInt::from(sign * (1 - 6 + 15)));
    }
}

/// Exercise a physical integer weight whose binade exceeds i32::MAX. Keep the
/// 256 MiB operand in the resource corpus; ordinary tests cover the same word planner.
#[test]
#[ignore = "allocates a weight with more than two billion bits"]
fn out_of_range_rational_weight_contributes_to_the_sum() {
    let weight = Rational::from_bigint(BigInt::one() << (1_u32 << 31));
    assert!(weight.msd_exact().is_none());
    assert_eq!(
        weight.wide_msd_exact_with_offset(0),
        Some((1_i128 << 31, true))
    );
    let coefficient = raw(Approximation::Offset(Computable::one(), i32::MIN + 16));
    let sum = Computable::linear_combination3(
        [coefficient, Computable::zero(), Computable::zero()],
        [weight, Rational::zero(), Rational::zero()],
    );
    assert_eq!(sum.approx(16), BigInt::one());
}

/// On the one-sixteenth term grid, truncate each signed dyadic term toward
/// zero before summation. Check the final rounding with Euclidean division.
#[test]
fn dyadic_weighted_terms_preserve_signed_truncation() {
    for a in -12..=12_i64 {
        for b in [-19, -7, 0, 7, 19] {
            for c in [-9, 9] {
                let coefficients = [a, b, c].map(|v| Computable::integer(v.into()));
                let weights =
                    [(-1, 32), (1, 64), (-1, 128)].map(|(n, d)| Rational::fraction(n, d).unwrap());
                let terms = (-16 * a) / 32 + (16 * b) / 64 - (16 * c) / 128;
                let sum = Computable::linear_combination3(coefficients, weights);
                assert_eq!(sum.approx(0), BigInt::from((terms + 8).div_euclid(16)));
            }
        }
    }
}

/// Pair a negative reciprocal power-of-two weight below the public binade range
/// with a large positive coefficient. Even a clamped child grid must retain sign and scale.
#[test]
#[ignore = "allocates a denominator with more than two billion bits"]
fn subrange_rational_weight_consumes_a_coarsest_grid_sample() {
    let denominator = BigUint::one() << ((1_u32 << 31) + 1);
    let weight = Rational::from_bigint_fraction(BigInt::from(-1), denominator).unwrap();
    assert!(weight.msd_exact().is_none());
    assert_eq!(
        weight.wide_msd_exact_with_offset(1),
        Some((i128::from(i32::MIN), true))
    );
    let coefficient = raw(Approximation::Offset(
        Computable::integer((1 << 20).into()),
        i32::MAX,
    ));
    let sum = Computable::linear_combination3(
        [coefficient, Computable::zero(), Computable::zero()],
        [weight, Rational::zero(), Rational::zero()],
    );
    // 2^(MAX+20) * -2^(-MAX-2) is -2^18, hence -4 on grid 2^16.
    assert_eq!(sum.approx(16), BigInt::from(-4));
}

/// The word planner retains the signed bit-width difference, even when the
/// magnitude exceeds i64. Compare every sign/correction case with unbounded integers.
#[test]
fn wide_binade_planning_matches_unbounded_integer_arithmetic() {
    for numerator in [1, 32, 1 << 31, 1 << 63, u64::MAX] {
        for denominator in [1, 65, (1 << 31) + 1, u64::MAX] {
            for below in [false, true] {
                for offset in [i32::MIN, -1, 0, 1, i32::MAX] {
                    let expected = BigInt::from(numerator) - denominator - u8::from(below) + offset;
                    let actual = crate::verified::word::wide_bit_length_msd(
                        numerator,
                        denominator,
                        below,
                        offset,
                    );
                    assert_eq!(BigInt::from(actual), expected);
                    assert_eq!(
                        crate::verified::word::checked_bit_length_msd(
                            numerator,
                            denominator,
                            below,
                            offset
                        ),
                        expected.to_i32()
                    );
                }
            }
        }
    }
}

/// A separated coarse sample may prove a large magnitude beyond the narrow fact range.
/// It must not take the near-zero shortcut on a later product or square.
#[test]
fn oversized_cached_magnitude_cannot_publish_zero_products() {
    let large = raw(Approximation::Offset(
        Computable::integer(4.into()),
        i32::MAX,
    ));
    assert_eq!(large.approx(i32::MAX), BigInt::from(4));
    for recipe in [
        Approximation::Square(large.clone()),
        Approximation::Multiply(large.clone(), large.clone()),
    ] {
        let value = raw(recipe);
        assert!(std::panic::catch_unwind(|| value.approx(0)).is_err());
        assert!(value.internal.cache_snapshot().is_none());
    }
    let half = Computable::rational(Rational::fraction(-1, 2).unwrap());
    for (a, b) in [(large.clone(), half.clone()), (half, large)] {
        assert_eq!(
            raw(Approximation::Multiply(a, b)).approx(i32::MAX),
            BigInt::from(-2)
        );
    }
}

/// A product's explicit evaluation signal governs both magnitude probes and child
/// samples. An unrelated stopped handle must never supply a near-zero observation.
#[test]
fn product_magnitude_queries_follow_the_evaluation_signal() {
    use std::sync::{Arc, atomic::AtomicBool};
    for square in [false, true] {
        let mut term = raw(Approximation::AtanRational(
            Rational::fraction(1, 2).unwrap(),
        ));
        let stopped = Arc::new(AtomicBool::new(true));
        term.abort(stopped.clone());
        let value = raw(if square {
            Approximation::Square(term)
        } else {
            Approximation::Multiply(term.clone(), term)
        });
        let _ = value.approx_signal(&Some(stopped), -8);
        assert!(value.internal.cache_snapshot().is_none());
        // Alternating bounds give 0.46364 < atan(1/2) < 0.46365.
        // The scaled square lies strictly between 55 and 56.
        let actual = value.approx_signal(&None, -8);
        assert!(actual == 55.into() || actual == 56.into(), "{actual}");
        assert_eq!(value.approx(-8), actual);
    }
}
