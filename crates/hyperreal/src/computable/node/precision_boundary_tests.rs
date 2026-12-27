#[cfg(test)]
/// Exact integer rounding and symbolic offset preservation at precision/exponent boundaries.
mod precision_boundary_tests {
    use super::*;
    use num::Integer;

    #[test]
    /// Compare public and raw integer approximation against exact Euclidean-division rounding for 16,995 input/precision pairs.
    /// Halfway cases go toward positive infinity, including negative integers. Also require
    /// both One representations to agree with integer one over the same 33 precisions.
    fn integer_approximation_matches_exact_rounding() {
        for n in -257..=257 {
            let integer = BigInt::from(n);
            let value = Computable::integer(integer.clone());
            let raw = Approximation::Int(integer.clone());
            for p in -16_i32..=16 {
                let expected = if p <= 0 {
                    &integer * BigInt::from(2).pow(p.unsigned_abs())
                } else {
                    let divisor = BigInt::from(2).pow(p as u32);
                    let (quotient, remainder) = integer.div_mod_floor(&divisor);
                    if remainder * 2 >= divisor {
                        quotient + 1
                    } else {
                        quotient
                    }
                };
                assert_eq!(value.approx(p), expected, "integer {n}, precision {p}");
                assert_eq!(raw.approximate(&None, p), expected);
            }
        }
        for p in -16_i32..=16 {
            assert_eq!(
                Computable::one().approx(p),
                Computable::integer(1.into()).approx(p)
            );
            assert_eq!(
                Approximation::One.approximate(&None, p),
                Computable::one().approx(p)
            );
        }
    }

    /// Byte packing must preserve all bits of a grid magnitude, even
    /// when a zero low word precedes the only nonzero digit.
    #[test]
    fn grid_magnitude_preserves_each_bit() {
        assert_eq!(grid_magnitude(0), BigUint::ZERO);
        for bit in 0..128 {
            let unit = 1_u128 << bit;
            for word in [unit, unit - 1, !unit, u128::MAX] {
                assert_eq!(grid_magnitude(word), BigUint::from(word));
            }
        }
    }

    /// Scale both signs across native limb and u128 boundaries. Compare
    /// both integer dispatchers with arbitrary-width multiplication and
    /// verify that the original borrowed integer remains reusable.
    #[test]
    fn integer_leaf_shift_boundaries() {
        for width in [1_u32, 31, 32, 33, 63, 64, 65, 95, 96, 127, 128, 129] {
            let high = BigInt::one() << (width - 1);
            for magnitude in [high.clone(), (&high << 1) - 1] {
                for n in [magnitude.clone(), -magnitude] {
                    let raw = Approximation::Int(n.clone());
                    let leaf = Computable::integer(n.clone());
                    for bits in [0_u32, 31, 32, 33, 63, 64, 65, 95, 96, 126, 127, 128, 129, 512] {
                        let expected = &n * BigInt::from(2).pow(bits);
                        assert_eq!(raw.approximate(&None, -(bits as i32)), expected);
                        assert_eq!(leaf.approx(-(bits as i32)), expected);
                    }
                    assert_eq!(leaf.approx(0), n);
                }
            }
        }
    }

    /// The cold kernel must publish the very integer that supplied both
    /// endpoints. Check cancellation, an independent squared bracket,
    /// reuse after moving the sample and the wide fallback on fresh roots.
    #[test]
    fn cold_root_bounds_publish_only_completed_samples() {
        use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
        for bits in [1_u32, 57, 58, 59, 60, 64, 65, 79, 126, 127, 128, 256, 512] {
            let p = -(bits as i32);
            let mut root = Computable::integer(5.into()).sqrt();
            let stop = Arc::new(AtomicBool::new(true));
            root.abort(stop.clone());
            assert_eq!(root.cached_approximation_bounds(p), None);
            assert_eq!(root.approximation_bounds(p), None);
            assert_eq!(root.internal.cache_snapshot(), None);
            stop.store(false, Relaxed);
            let [lo, hi] = root.approximation_bounds(p).unwrap();
            let target = BigInt::from(5) << (2 * bits);
            assert!(lo >= BigInt::zero() && &lo * &lo <= target && &hi * &hi >= target);
            assert_eq!(&hi - &lo, BigInt::from(2));
            let center = &lo + 1_u8;
            assert_eq!(root.internal.cache_snapshot(), Some((p, center.clone())));
            assert_eq!(root.approx(p), center);
            assert_eq!(root.cached_approximation_bounds(p - 1), None);
            stop.store(true, Relaxed);
            assert_eq!(root.cached_approximation_bounds(p), None);
            stop.store(false, Relaxed);
            assert_eq!(root.cached_approximation_bounds(p), Some([lo, hi]));
        }
    }

    #[test]
    /// Check zero at i32::MIN precision and nine signed small integers under extreme right shifts.
    /// Floor shift preserves a negative sign as -1, while nearest scaling and maximum
    /// positive approximation precision yield zero. No huge nonzero left-shift allocation is attempted.
    fn zero_at_minimum_precision_and_extreme_right_shifts() {
        assert!(Computable::zero().approx(i32::MIN).is_zero());
        assert!(
            Approximation::Int(BigInt::zero())
                .approximate(&None, i32::MIN)
                .is_zero()
        );
        for n in [-65_537, -3, -2, -1, 0, 1, 2, 3, 65_537] {
            let integer = BigInt::from(n);
            assert_eq!(
                shift(integer.clone(), i32::MIN),
                if n < 0 { (-1).into() } else { 0.into() }
            );
            assert!(scale(integer.clone(), i32::MIN).is_zero());
            assert!(Computable::integer(integer).approx(i32::MAX).is_zero());
        }
    }

    /// Interpret the restricted raw syntax as exact exponents (k,e) for pi^k * 2^e.
    /// Use i128 arithmetic to inspect fixture rewrites without evaluating huge integers
    /// or invoking production equality. Unsupported node tags panic as fixture errors;
    /// this recursive oracle is limited to constants pi/inverse-pi, offsets, squares and inverses.
    fn pi_monomial(value: &Computable) -> (i128, i128) {
        match &value.internal.approximation {
            Approximation::Constant(SharedConstant::Pi) => (1, 0),
            Approximation::Constant(SharedConstant::InvPi) => (-1, 0),
            Approximation::Offset(child, exponent) => {
                let (power, offset) = pi_monomial(child);
                (power, offset + i128::from(*exponent))
            }
            Approximation::Square(child) => {
                let (power, offset) = pi_monomial(child);
                (2 * power, 2 * offset)
            }
            Approximation::Inverse(child) => {
                let (power, offset) = pi_monomial(child);
                (-power, -offset)
            }
            _ => panic!("unexpected expression in the pi monomial oracle"),
        }
    }

    /// Twelve signed offsets spanning i32 endpoints and the half-range thresholds that squaring can cross.
    const OFFSET_BOUNDARIES: [i32; 12] = [
        i32::MIN,
        i32::MIN + 1,
        -1_073_741_825,
        -1_073_741_824,
        -8,
        -1,
        0,
        1,
        8,
        1_073_741_823,
        1_073_741_824,
        i32::MAX,
    ];

    /// Check a shifted pi, its square, its inverse and its twice-squared inverse against independent exponent pairs.
    /// Expected exponents use i128, preserving the meaning when no single i32 offset can store the result.
    fn assert_offset_rewrites(value: Computable, exponent: i32) {
        let exponent = i128::from(exponent);
        assert_eq!(pi_monomial(&value), (1, exponent));
        assert_eq!(pi_monomial(&value.clone().square()), (2, 2 * exponent));
        assert_eq!(pi_monomial(&value.clone().inverse()), (-1, -exponent));
        assert_eq!(
            pi_monomial(&value.square().square().inverse()),
            (-4, -4 * exponent)
        );
    }

    #[test]
    /// Apply all twelve boundary offsets through the native constructor and verify the full symbolic rewrite chain.
    fn offset_rewrites_preserve_values_at_exponent_limits() {
        for exponent in OFFSET_BOUNDARIES {
            assert_offset_rewrites(Computable::pi().shift_left(exponent), exponent);
        }
    }

    #[cfg(feature = "serde")]
    #[test]
    /// Deserialize raw pi-offset graphs at all twelve boundaries, then verify the same exponent-preserving rewrites.
    /// This checks semantic replay and later composition in this process, not byte-stable serialization or fresh-process state.
    fn deserialized_offset_rewrites_preserve_values_at_exponent_limits() {
        let pi = serde_json::to_value(Computable::pi()).unwrap();
        for exponent in OFFSET_BOUNDARIES {
            let value = serde_json::from_value(serde_json::json!({
                "internal": { "Offset": [pi, exponent] }
            }))
            .unwrap();
            assert_offset_rewrites(value, exponent);
        }
    }
}
