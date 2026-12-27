//! Integer-sample exponents and series working grids at word-size boundaries.

use super::*;

/// A grid below the native radicand range can still be exact after
/// transporting a retained binary offset. Exercise both ends of the
/// root precision range with small integers and verify reuse.
#[test]
fn square_root_extreme_offset_grids() {
    for (n, offsets, p, expected) in [
        (1, vec![i32::MIN], i32::MIN / 2, 1),
        (4, vec![i32::MIN], i32::MIN / 2, 2),
        (9, vec![i32::MIN], i32::MIN / 2 - 6, 192),
        (18, vec![i32::MIN + 1], i32::MIN / 2 - 3, 48),
        (25, vec![i32::MIN, i32::MIN], i32::MIN, 5),
        (8, vec![i32::MAX], i32::MAX / 2 + 1, 2),
        (9, vec![i32::MAX, i32::MAX], i32::MAX, 3),
    ] {
        let mut input = Computable::integer(n.into());
        for offset in offsets {
            input = raw(Approximation::Offset(input, offset));
        }
        let root = raw(Approximation::Sqrt(input));
        assert_eq!(root.approx(p), BigInt::from(expected), "{n} at {p}");
        assert_eq!(root.internal.cache_snapshot(), Some((p, expected.into())));
        assert_eq!(root.approx(p), BigInt::from(expected));
    }
}

/// Stopping a root query must not initiate magnitude refinement on
/// an unflagged child. On retry, 0.46 < atan(1/2) < 0.47 by the
/// alternating series, so its square root is between 173 and 176
/// units on the requested grid.
#[test]
fn square_root_probe_respects_outer_cancellation() {
    use std::sync::{Arc, atomic::AtomicBool};
    let angle = raw(Approximation::AtanRational(
        Rational::fraction(1, 2).unwrap(),
    ));
    let root = raw(Approximation::Sqrt(angle.clone()));
    let stop = Some(Arc::new(AtomicBool::new(true)));
    let _ = root.approx_signal(&stop, -8);
    assert!(root.internal.cache_snapshot().is_none());
    assert!(angle.internal.cache_snapshot().is_none());
    let sample = root.approx(-8);
    assert!(sample >= 173.into() && sample <= 176.into());
}

/// For n × 2^(2p + k), the target in root-grid units is sqrt(n × 2^k).
/// Bound it strictly between the neighboring integers by squaring,
/// including fractional radicands, near squares and the seed boundary.
/// A second, coarser query must retain the same fine cache entry.
#[test]
fn square_root_boundary_brackets_survive_coarsening() {
    for p in [
        i32::MIN / 2 - 1,
        i32::MIN / 2,
        i32::MIN / 2 + 1,
        i32::MIN / 2 + 3,
        i32::MIN / 2 + 4,
        i32::MAX / 2,
        i32::MAX / 2 + 1,
        i32::MAX / 2 + 2,
    ] {
        for k in -4_i32..=4 {
            for n in 1..=65 {
                let base = Computable::integer(n.into());
                let scaled = raw(Approximation::Offset(base, p));
                let input = raw(Approximation::Offset(scaled, p + k));
                let root = raw(Approximation::Sqrt(input));
                let first = root.approx(p);
                for (gap, sample) in [(0, first.clone()), (1, root.approx(p + 1))] {
                    let y = sample.to_i64().unwrap();
                    let power = k - 2 * gap;
                    let value = i64::from(n) << power.max(0);
                    let divisor = 1_i64 << (-power).max(0);
                    assert!(y >= 0 && (y == 0 || (y - 1).pow(2) * divisor < value));
                    assert!(value < (y + 1).pow(2) * divisor);
                }
                assert_eq!(root.internal.cache_snapshot(), Some((p, first)));
            }
        }
    }
}

/// The finest request for an unscaled unit would overflow the old
/// digit count and requires a Newton operand below the native grid.
/// Decline before starting a huge recursive sample. A modest retry
/// must still produce the exact integer on the requested grid.
#[test]
fn square_root_unrepresentable_grid_preserves_retry() {
    let root = raw(Approximation::Sqrt(Computable::one()));
    assert!(std::panic::catch_unwind(|| root.approx(i32::MIN)).is_err());
    assert!(root.internal.cache_snapshot().is_none());
    assert_eq!(root.approx(-8), BigInt::from(256));
    assert_eq!(root.approx(0), BigInt::one());
}

/// A retained radicand sample at the coarsest native precision
/// may have a wider exponent. Refinement must use that exponent
/// when selecting the seed, including on a fresh second root.
#[test]
fn square_root_wide_sample_exponent() {
    let source = raw(Approximation::Offset(
        Computable::integer(8.into()),
        i32::MAX,
    ));
    assert_eq!(source.approx(i32::MAX), BigInt::from(8));
    for extra in [0, 1, 10, 58, 59, 60, 120] {
        let p = i32::MAX / 2 + 1 - extra;
        let root = raw(Approximation::Sqrt(source.clone()));
        assert_eq!(root.approx(p), BigInt::from(2) << extra);
    }
}

/// Zero has an exact principal root on every grid. The extreme
/// precision branch must not attempt a logarithm of zero.
#[test]
fn direct_nth_root_zero_on_extreme_grids() {
    for degree in 3..=Computable::MAX_DIRECT_NTH_ROOT_DEGREE {
        for p in [i32::MAX, i32::MIN] {
            let root = Computable::zero().nth_root(degree);
            assert_eq!(root.approx(p), BigInt::zero());
            assert_eq!(root.internal.cache_snapshot(), Some((p, BigInt::zero())));
        }
    }
}

/// The degree-th root of 2^(degree*(p+1)) has sample two.
/// Keep the exponent split into representable offsets and check
/// the native precision endpoints without building a huge integer.
#[test]
fn direct_nth_root_offset_transport() {
    for degree in 3..=Computable::MAX_DIRECT_NTH_ROOT_DEGREE {
        for p in [i32::MAX, i32::MIN] {
            let mut source = Computable::integer((1_u32 << degree).into());
            for _ in 0..degree {
                source = raw(Approximation::Offset(source, p));
            }
            let root = source.nth_root(degree);
            assert_eq!(root.approx(p), BigInt::from(2), "degree {degree} at {p}");
            assert_eq!(root.approx(p), BigInt::from(2));
        }
    }
}

/// On an extreme grid, test both sides of a perfect power and
/// fractional radicands. An entry stop must leave both the root and
/// the sampled integer's enclosing offset unpublished before retry.
#[test]
fn direct_nth_root_fractional_brackets_after_stop() {
    use std::sync::{Arc, atomic::AtomicBool};
    let stop = Some(Arc::new(AtomicBool::new(true)));
    for degree in 3..=Computable::MAX_DIRECT_NTH_ROOT_DEGREE {
        let p = i32::MIN;
        let power = 2_i64.pow(degree + 1);
        for n in [1_i64, power - 1, power, power + 1] {
            let mut source = raw(Approximation::Offset(Computable::integer(n.into()), -1));
            for _ in 0..degree {
                source = raw(Approximation::Offset(source, p));
            }
            let root = source.clone().nth_root(degree);
            let _ = root.approx_signal(&stop, p);
            assert!(root.internal.cache_snapshot().is_none());
            assert!(source.internal.cache_snapshot().is_none());
            let y = root.approx(p).to_i64().unwrap();
            assert!(y >= 0 && (y == 0 || 2 * (y - 1).pow(degree) < n));
            assert!(n < 2 * (y + 1).pow(degree));
        }
    }
}

/// Compare the word Newton step with exact, unbounded quotient
/// arithmetic. Exercise an odd quotient, overflow in each intermediate
/// and both sides of the final shift boundary. A decline must leave
/// the operands available for arbitrary-width evaluation.
#[test]
fn square_root_word_step_matches_wide_quotient() {
    for previous in [1_u128, 2, 3, 5, 1 << 38, u128::from(u64::MAX), 1 << 64] {
        let a = BigInt::from(previous);
        for operand in [0_u128, 1, 2, 5, 5 << 74, u128::MAX - 1, u128::MAX] {
            let b = BigInt::from(operand);
            for shift in [0_u32, 1, 24, 27, 49, 63, 64, 126, 127, 128] {
                let numerator = (&a * &a + &b) << shift;
                let expected = if numerator.bits() <= 128 {
                    let quotient = &numerator / &a;
                    Some(((quotient + 1_u8) / 2_u8).to_u128().unwrap())
                } else {
                    None
                };
                assert_eq!(sqrt_newton_word(&a, &b, shift), expected);
            }
        }
    }
    let wide = BigInt::one() << 128_u32;
    for (a, b) in [
        (BigInt::zero(), BigInt::one()),
        ((-1).into(), BigInt::one()),
        (BigInt::one(), (-1).into()),
        (wide.clone(), BigInt::one()),
        (BigInt::one(), wide),
    ] {
        assert_eq!(sqrt_newton_word(&a, &b, 0), None);
    }
}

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

/// Direct addition must honour the active signal and may only discard a term
/// after a completed probe. The iterative entry point must enclose the same sum.
#[test]
fn addition_magnitude_uses_the_active_signal() {
    use std::sync::{Arc, atomic::AtomicBool};
    let mut angle = raw(Approximation::AtanRational(
        Rational::fraction(1, 2).unwrap(),
    ));
    angle.abort(Arc::new(AtomicBool::new(true)));
    let sum = Approximation::Add(angle.clone(), angle);
    // 2 * atan(1/2) * 256 lies between 237 and 238.
    for sample in [sum.approximate(&None, -8), raw(sum).approx(-8)] {
        assert!(sample == 237.into() || sample == 238.into(), "{sample}");
    }
}

/// Two separated samples of four on the coarsest grid must add to eight,
/// even though neither leading exponent fits narrow magnitude metadata.
#[test]
fn addition_magnitude_retains_wide_samples() {
    for n in [-4, 4] {
        let x = raw(Approximation::Offset(
            Computable::integer(n.into()),
            i32::MAX,
        ));
        assert_eq!(x.approx(i32::MAX), BigInt::from(n));
        let sum = Approximation::Add(x.clone(), x);
        assert_eq!(sum.approximate(&None, i32::MAX), BigInt::from(2 * n));
        assert_eq!(raw(sum).approx(i32::MAX), BigInt::from(2 * n));
    }
}

/// At p = MIN + 4 the optional magnitude probe itself lacks a guard bit.
/// A guarded sum still fits and resolves two scaled principal angles.
#[test]
fn addition_magnitude_at_the_last_probe_grid() {
    let angle = raw(Approximation::AtanRational(
        Rational::fraction(1, 2).unwrap(),
    ));
    let x = raw(Approximation::Offset(angle, i32::MIN + 8));
    let sum = Approximation::Add(x.clone(), x);
    // 32 * atan(1/2) lies between 14 and 15.
    for sample in [
        sum.approximate(&None, i32::MIN + 4),
        raw(sum).approx(i32::MIN + 4),
    ] {
        assert!(sample == 14.into() || sample == 15.into(), "{sample}");
    }
}

/// Resolve a divisor below the formatting search floor, including through
/// an independently stopped child. Its reciprocal is about 34.51 output units.
#[test]
fn reciprocal_magnitude_below_the_default_search_floor() {
    use std::sync::{Arc, atomic::AtomicBool};
    let floor = i32::MIN / 3;
    for stopped_child in [false, true] {
        let angle = raw(Approximation::AtanRational(
            Rational::fraction(1, 2).unwrap(),
        ));
        let mut x = raw(Approximation::Offset(angle, floor - 10));
        if stopped_child {
            x.abort(Arc::new(AtomicBool::new(true)));
        }
        let reciprocal = raw(Approximation::Inverse(x));
        let p = -floor + 6;
        let sample = reciprocal.approx(p);
        // 16 / atan(1/2) lies strictly between 34 and 35.
        assert!(sample == 34.into() || sample == 35.into(), "{sample}");
        assert_eq!(reciprocal.approx(p), sample);
    }
}

/// An opaque zero never separates, even at the finest usable divisor grid.
/// A coarse reciprocal request must leave the parent cache empty on refusal.
#[test]
fn reciprocal_magnitude_failure_cannot_publish_zero() {
    let angle = raw(Approximation::AtanRational(
        Rational::fraction(1, 2).unwrap(),
    ));
    let x = raw(Approximation::Add(
        angle.clone(),
        raw(Approximation::Negate(angle)),
    ));
    assert_ne!(x.certified_sign_and_msd().0, Some(Sign::NoSign));
    // Exact cancellation justifies the zero sample. Seed it to avoid materializing
    // the individual transcendental children at a billion-bit precision.
    x.internal.store_cache_value(i32::MIN, BigInt::zero());
    let reciprocal = raw(Approximation::Inverse(x));
    assert!(std::panic::catch_unwind(|| reciprocal.approx(i32::MAX)).is_err());
    assert!(reciprocal.internal.cache_snapshot().is_none());
}

/// A stopped reciprocal demand must not initiate a fresh divisor-magnitude
/// sample through an unflagged child. A fresh request must still recover.
#[test]
fn reciprocal_magnitude_probe_respects_outer_cancellation() {
    use std::sync::{Arc, atomic::AtomicBool};
    let angle = raw(Approximation::AtanRational(
        Rational::fraction(1, 2).unwrap(),
    ));
    let reciprocal = raw(Approximation::Inverse(angle.clone()));
    let stop = Some(Arc::new(AtomicBool::new(true)));
    let _ = reciprocal.approx_signal(&stop, -8);
    assert!(angle.internal.cache_snapshot().is_none());
    assert!(reciprocal.internal.cache_snapshot().is_none());
    let sample = reciprocal.approx(-8);
    assert!(sample == 552.into() || sample == 553.into(), "{sample}");
}

/// A warm, separated divisor on the coarsest grid can still determine a signed
/// reciprocal at the finest grid. Exercise both sides of the final halfway case.
#[test]
fn reciprocal_magnitude_retains_coarse_divisor_samples() {
    use std::sync::{Arc, atomic::AtomicBool};
    for (n, expected) in [(4, 1), (-4, -1), (8, 0), (-8, 0)] {
        let mut x = raw(Approximation::Offset(
            Computable::integer(n.into()),
            i32::MAX,
        ));
        assert_eq!(x.approx(i32::MAX), BigInt::from(n));
        x.abort(Arc::new(AtomicBool::new(true)));
        let value = raw(Approximation::Inverse(x));
        assert_eq!(value.approx(i32::MIN), BigInt::from(expected));
    }
}

/// Bound both signs of a shifted arctangent reciprocal independently with MPFR.
/// Exact binary rescaling cancels the source shift before constructing the oracle.
/// Vary demand order to cover fresh and cached magnitude probes on each graph.
#[test]
fn reciprocal_magnitude_matches_directed_bounds_across_scales() {
    use rug::{Float, float::Round};
    crate::mpfr_test::cleanup_on_thread_exit();
    for sign in [-1, 1] {
        let bound = |direction, angle_direction| {
            let mut value = Float::with_val(192, f64::from(sign) * 0.5);
            value.atan_round(angle_direction);
            value.recip_round(direction);
            value
        };
        let lower = bound(Round::Down, Round::Up);
        let upper = bound(Round::Up, Round::Down);
        for shift in [i32::MIN / 3 - 10, -512, 0, 24, 192] {
            for demands in [[16, -8, 0, -63], [-63, 0, -8, 16]] {
                let angle = raw(Approximation::AtanRational(
                    Rational::fraction(i64::from(sign), 2).unwrap(),
                ));
                let value = raw(Approximation::Inverse(raw(Approximation::Offset(
                    angle, shift,
                ))));
                for k in demands {
                    crate::mpfr_enclosure::assert_enclosed(
                        value.approx(k - shift),
                        lower.clone() >> k,
                        upper.clone() >> k,
                        "1/(2^shift * atan(±1/2))",
                    );
                }
            }
        }
    }
}

/// A nonzero divisor may be too small to support one reciprocal demand but
/// resolvable at another. A failed root must stay available for the coarser request.
#[test]
fn reciprocal_magnitude_refusal_allows_a_coarser_retry() {
    let angle = raw(Approximation::AtanRational(
        Rational::fraction(1, 2).unwrap(),
    ));
    let x = raw(Approximation::Offset(angle, -1024));
    let reciprocal = raw(Approximation::Inverse(x));
    assert!(std::panic::catch_unwind(|| reciprocal.approx(i32::MIN)).is_err());
    assert!(reciprocal.internal.cache_snapshot().is_none());
    let sample = reciprocal.approx(1020);
    assert!(sample == 34.into() || sample == 35.into(), "{sample}");
    assert_eq!(reciprocal.approx(1020), sample);
}

/// A raw offset of zero has a zero certificate even when scheduling a child
/// at the former fallback grid would underflow. The domain check uses grid zero.
#[test]
fn scientific_proved_zero_checks_only_the_units_grid() {
    let value = raw(Approximation::Offset(Computable::zero(), i32::MAX));
    assert_eq!(format!("{value:+.2E}"), "+0.00E0");
    assert_eq!(format!("{value:e}"), "0e0");
    assert_eq!(value.internal.cache_snapshot(), Some((0, BigInt::zero())));
}

/// Scientific display reports a native range limit for a separated oversized
/// exponent or an unrepresentable mantissa grid. Both exact graphs remain usable.
#[test]
fn scientific_native_range_does_not_wrap_or_erase_the_value() {
    for n in [-4, 4] {
        let large = raw(Approximation::Offset(
            Computable::integer(n.into()),
            i32::MAX,
        ));
        assert_eq!(large.approx(i32::MAX), BigInt::from(n));
        assert_eq!(format!("{large:.2e}"), "[OutOfRange]");
        assert_eq!(large.approx(i32::MAX), BigInt::from(n));
    }
    let tiny = raw(Approximation::Offset(Computable::one(), i32::MIN));
    assert_eq!(format!("{tiny:.1E}"), "[OutOfRange]");
    assert_eq!(tiny.approx(i32::MIN), BigInt::one());
}

/// Distinguish the default search floor from the same numerical exponent.
/// A positive value just below the floor separates on the final guarded probe.
#[test]
fn scientific_search_floor_is_not_a_magnitude_fact() {
    let floor = i32::MIN / 3;
    let power = raw(Approximation::Offset(Computable::one(), floor));
    assert_eq!(power.scientific_msd(32), Ok(Some(floor)));
    let angle = raw(Approximation::AtanRational(
        Rational::fraction(1, 2).unwrap(),
    ));
    let value = raw(Approximation::Offset(angle, floor - 32));
    assert_eq!(format!("{value:.0E}"), "[Exhausted]");
    // atan(1/2) lies in (1/4, 1/2).
    assert_eq!(value.scientific_msd(96), Ok(Some(floor - 34)));
}

/// Structural zero metadata propagates through some unchecked raw recipes.
/// Scientific display must still reach the domain failure of a zero divisor.
#[test]
fn scientific_zero_bound_cannot_hide_an_invalid_reciprocal() {
    let invalid = raw(Approximation::Inverse(Computable::zero()));
    assert!(std::panic::catch_unwind(|| format!("{invalid:e}")).is_err());
    assert!(invalid.internal.cache_snapshot().is_none());
}

/// The iterative metadata traversal must also decline a zero denominator. Raw
/// negations retain the deep graph that public negation would simplify.
#[test]
fn deep_zero_reciprocal_has_no_magnitude_or_sign() {
    let mut zero = Computable::zero();
    for _ in 0..32 {
        zero = raw(Approximation::Negate(zero));
    }
    let reciprocal = raw(Approximation::Inverse(zero));
    for _ in 0..2 {
        assert_eq!(reciprocal.certified_sign_and_msd(), (None, None));
        assert_eq!(reciprocal.zero_status(), crate::ZeroKnowledge::Unknown);
    }
    assert!(reciprocal.internal.cache_snapshot().is_none());
}

/// A stopped quotient must not try to form an unrepresentable working
/// grid or invoke either component. Retry on an ordinary grid gives
/// exactly 1/2 in units of 2^-6.
#[test]
fn trig_grid_stopped_quotient_skips_components() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering::Relaxed},
    };
    let flag = Arc::new(AtomicBool::new(true));
    let signal = Some(flag.clone());
    let _ = divide_scaled_refining(&signal, i32::MIN, |_| panic!("unexpected component"));
    flag.store(false, Relaxed);
    let value = divide_scaled_refining(&signal, -6, |p| {
        (BigInt::one() << (-p - 1), BigInt::one() << (-p))
    });
    assert_eq!(value, 32.into());
}

/// On a running request the first component grid must be representable
/// before sampling. In particular it cannot wrap to a positive grid.
#[test]
#[should_panic(expected = "trigonometric quotient precision outside i32")]
fn trig_grid_unrepresentable_quotient() {
    let _ = divide_scaled_refining(&None, i32::MIN, |_| panic!("unexpected component"));
}

/// A one-bit denominator on this grid needs more than 16384 guard
/// bits. Apply the existing guard before narrowing the next demand.
#[test]
#[should_panic(expected = "ArithmeticException")]
fn trig_grid_wide_quotient_refinement() {
    let _ = divide_scaled_refining(&None, -1_200_000_000, |p| {
        assert_eq!(p, -1_200_000_008);
        (BigInt::one(), BigInt::one())
    });
}

/// Compare both signs of dyadic inputs against directed MPFR endpoints.
/// Cover both sides of pi/2, direct and complementary graphs, several
/// quadrants and a tiny sine denominator. Rebuild the result for every
/// cold grid and repeat both cache orders for each expression.
#[test]
fn trig_grid_directed_quotient_bounds() {
    use rug::{Float, float::Round};
    crate::mpfr_test::cleanup_on_thread_exit();
    for (n, bits, cotangent) in [
        (1_i64, 6_u32, true),
        (1, 62, true),
        (3, 2, false),
        (11, 3, false),
        (3, 1, false),
        (7_074_237_752_028_440, 52, false),
        (7_074_237_752_028_441, 52, false),
        (7, 2, false),
        (31, 2, false),
        (755, 4, false),
    ] {
        for sign in [-1, 1] {
            let angle = Rational::fraction(sign * n, 1_u64 << bits).unwrap();
            let make = || {
                let x = Computable::rational(angle.clone());
                if cotangent {
                    raw(Approximation::PrescaledCot(x))
                } else {
                    x.tan()
                }
            };
            let bound = |direction| {
                let mut x = Float::with_val(384, sign * n) >> bits;
                if cotangent {
                    x.cot_round(direction);
                } else {
                    x.tan_round(direction);
                }
                x
            };
            let lower = bound(Round::Down);
            let upper = bound(Round::Up);
            let check = |x: &Computable, p: i32| {
                let a = x.approx(p);
                crate::mpfr_enclosure::assert_enclosed(
                    a.clone(),
                    lower.clone() >> p,
                    upper.clone() >> p,
                    &format!("angle {angle}, cot={cotangent}, p={p}"),
                );
                assert_eq!(x.approx(p), a);
            };
            let grids = [80, 17, 3, 2, 1, 0, -1, -32, -192];
            let descending = make();
            let ascending = make();
            for p in grids {
                check(&make(), p);
                check(&descending, p);
            }
            for p in grids.into_iter().rev() {
                check(&ascending, p);
            }
            assert!(make().approx(i32::MAX).is_zero());
        }
    }
}

/// For 0 < x = 2^-8200, 1/x-x < cot(x) < 1/x. On grid
/// 8192 the quotient is just below 256. Computing an unscaled
/// integer first would spend more than the 16384 extra bits allowed.
#[test]
fn trig_residual_coarse_cotangent_near_pole() {
    for sign in [-1, 1] {
        let angle = Computable::integer(sign.into()).shift_left(-8200);
        let value = raw(Approximation::PrescaledCot(angle));
        let a = value.approx(8192);
        assert!(a == (sign * 255).into() || a == (sign * 256).into());
        assert_eq!(value.approx(8192), a);
        assert!(value.approx(i32::MAX).is_zero());
    }
}

/// A half-pi residual cannot subtract three guard bits on the
/// finest grid. Fail before either integer sample can be built.
#[test]
#[should_panic(expected = "trigonometric residual precision outside i32")]
fn trig_residual_half_pi_guard() {
    let _ = large_rational_half_pi_residual(&None, &Rational::new(7), &4.into(), i32::MIN);
}

/// The quarter-pi residual has the same final subtraction guard.
#[test]
#[should_panic(expected = "trigonometric residual precision outside i32")]
fn trig_residual_quarter_pi_guard() {
    let _ = large_rational_quarter_pi_residual(&None, &Rational::new(7), &4.into(), 1, i32::MIN);
}

/// The complementary angle needs two guard bits for subtraction.
#[test]
#[should_panic(expected = "trigonometric residual precision outside i32")]
fn trig_residual_complement_guard() {
    let _ = half_pi_minus_rational(&None, &Rational::one(), i32::MIN);
}

/// Seven radians selects four quarter turns and the positive
/// quarter-pi identity. A running request cannot wrap p-8.
#[test]
#[should_panic(expected = "trigonometric quotient precision outside i32")]
fn trig_residual_quarter_quotient_guard() {
    let value = raw(Approximation::TanLargeRational(Rational::new(7)));
    let _ = value.approx(i32::MIN);
}

/// An asserted stop must bypass the quarter-pi residual probe
/// and decline the optional reduction even at ordinary precision.
#[test]
fn trig_residual_stopped_quarter_shortcut() {
    let signal = Some(std::sync::Arc::new(std::sync::atomic::AtomicBool::new(
        true,
    )));
    assert!(tan_large_rational_quarter_pi(&signal, &Rational::new(7), &4.into(), -32).is_none());
}

/// Stopped large rational sine and cosine must skip even the fixed
/// sector classifier and leave no result in the approximation cache.
/// Clearing the flag permits the same graph to select one sector.
#[cfg(feature = "dispatch-trace")]
#[test]
fn trig_residual_stopped_quadrant_retry() {
    use crate::dispatch_trace::{reset, take_trace, with_recording};
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering::Relaxed},
    };
    for recipe in [
        Approximation::SinLargeRational(Rational::new(7)),
        Approximation::CosLargeRational(Rational::new(7)),
    ] {
        let value = raw(recipe);
        let flag = Arc::new(AtomicBool::new(true));
        let signal = Some(flag.clone());
        for stopped in [true, false] {
            flag.store(stopped, Relaxed);
            reset();
            let _ = with_recording(|| value.approx_signal(&signal, -64));
            let t = take_trace();
            assert_eq!(
                t.path_count("computable_approx", "trig", "fixed-half-pi-multiple-4"),
                u64::from(!stopped)
            );
            assert_eq!(value.internal.cache_snapshot().is_none(), stopped);
        }
    }
}

/// Require representable pi precision before sampling the rational.
/// Here grid p-3 fits but an 81-bit multiplier needs another 84 bits.
#[test]
#[should_panic(expected = "trigonometric residual precision outside i32")]
fn trig_residual_multiplier_guard() {
    let multiple = BigInt::one() << 80;
    let _ = large_rational_half_pi_residual(&None, &Rational::zero(), &multiple, i32::MIN + 64);
}

/// Every callback returns an exact floor or ceiling of a bounded
/// dyadic component on the requested grid. Check the quotient by
/// exact cross multiplication, including the ambiguous one-unit
/// denominator samples that require another probe even on coarse grids.
#[test]
fn trig_residual_quotient_rounding_choices() {
    for n in [-65536_i64, -129, -1, 0, 1, 129, 65536] {
        for d in [-65536_i64, -257, -1, 1, 257, 65536] {
            for p in [1_i32, 4, 8, 15, 16, 17, 25, 55] {
                for mask in 0..4 {
                    let result = divide_scaled_refining(&None, p, |g| {
                        let sample = |k: i64, bit: i32| {
                            let scaled = BigInt::from(k) << -g;
                            if mask & bit == 0 {
                                scaled >> 16
                            } else {
                                -((-scaled) >> 16_usize)
                            }
                        };
                        (sample(n, 1), sample(d, 2))
                    });
                    let divisor = BigInt::from(d) << p;
                    assert!((result * &divisor - n).abs() < divisor.abs());
                }
            }
        }
    }
}

/// Check exact dyadic angles and both signs of the quarter anchor
/// against directed MPFR multiples of pi. The raw residual may be
/// large. Selection of a small residual is tested separately.
#[test]
fn trig_residual_directed_pi_products() {
    use rug::{
        Float,
        float::{Constant, Round},
    };
    crate::mpfr_test::cleanup_on_thread_exit();
    for n in [-7_i64, 7] {
        for k in [-129_i64, -4, -1, 0, 1, 4, 129] {
            for selector in [-1_i8, 0, 1] {
                let factor = 2 * k + i64::from(selector);
                let endpoint = |round| {
                    let mut pi = Float::with_val_round(384, Constant::Pi, round).0;
                    pi.mul_assign_round(factor.unsigned_abs(), round);
                    pi >>= 2;
                    if factor < 0 {
                        pi = -pi;
                    }
                    pi
                };
                use rug::ops::{MulAssignRound, SubAssignRound};
                let mut lo = Float::with_val(384, n);
                let mut hi = lo.clone();
                lo.sub_assign_round(
                    endpoint(if factor < 0 { Round::Down } else { Round::Up }),
                    Round::Down,
                );
                hi.sub_assign_round(
                    endpoint(if factor < 0 { Round::Up } else { Round::Down }),
                    Round::Up,
                );
                for p in [-192, -64, -1, 0, 4] {
                    let r = Rational::new(n);
                    let a = if selector == 0 {
                        large_rational_half_pi_residual(&None, &r, &k.into(), p)
                    } else {
                        large_rational_quarter_pi_residual(&None, &r, &k.into(), selector, p)
                    };
                    crate::mpfr_enclosure::assert_enclosed(
                        a,
                        lo.clone() >> p,
                        hi.clone() >> p,
                        "pi residual",
                    );
                }
            }
        }
    }
}
