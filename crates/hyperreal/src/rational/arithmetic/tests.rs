/// Regression witnesses with access to rational storage and private arithmetic schedules.
///
/// Tests compare exact values, representation observations and selected dispatch
/// behavior. Fixture-local arbitrary-precision oracles distinguish mathematical
/// results from native admission limits; finite corpora do not prove universal
/// coverage, resource bounds or the separate policy/topology contracts of consumers.
#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::size_of;
    use std::sync::Arc;

    /// Zero and one remain cheap exact values even when the retained determinant
    /// has a denominator exponent beyond i32. No enormous shifted integer is needed
    /// to materialize zero or equal numerator/denominator words.
    #[test]
    fn compact_line_parameter_zero_avoids_irrelevant_shift_limits() {
        let zero = DyadicWord {
            sign: NoSign,
            magnitude: 0,
            denominator_shift: 0,
        };
        let tiny = DyadicWord {
            sign: Plus,
            magnitude: 1,
            denominator_shift: u64::MAX,
        };
        let parameters = ExactDyadicLineParameters2::from_words([zero, tiny], tiny);
        assert_eq!(parameters.materialize_parameter(0), Rational::zero());
        assert_eq!(parameters.materialize_parameter(1), Rational::one());
    }

    /// Materializing an eligible compact quotient must keep the original native
    /// value and complete dispatch report, including exactly one recorded GCD.
    /// The fallback must not eagerly allocate or reduce a second rational result.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn compact_line_parameter_keeps_native_dispatch() {
        for magnitude in [0, 3, (1_u128 << 120) + 1] {
            let numerator = DyadicWord {
                sign: if magnitude == 0 { NoSign } else { Minus },
                magnitude,
                denominator_shift: 0,
            };
            let denominator = DyadicWord {
                sign: Plus,
                magnitude: 5,
                denominator_shift: 0,
            };
            let parameters = ExactDyadicLineParameters2::from_words([numerator; 2], denominator);
            crate::dispatch_trace::reset();
            let expected = crate::dispatch_trace::with_recording(|| {
                Rational::quotient_dyadic_words(numerator, denominator)
                    .unwrap()
                    .0
            });
            let expected_trace = crate::dispatch_trace::take_trace();
            crate::dispatch_trace::reset();
            let actual =
                crate::dispatch_trace::with_recording(|| parameters.materialize_parameter(0));
            let actual_trace = crate::dispatch_trace::take_trace();
            assert_eq!(actual, expected);
            assert_eq!(actual_trace.rational.gcds, 1);
            assert_eq!(actual_trace, expected_trace);
        }
    }

    /// Check that borrowed raw parts retain their identity before and after canonical observation.
    ///
    /// For both signs, stores 6f/4f with f = 2^8192 + 7, checks pointers to the
    /// original 8195-bit parts and an initially empty product cache, then observes
    /// canonical 3/2 parts and checks the raw view again after the cache warms.
    /// With dispatch tracing enabled, the borrowed view must emit no dispatch events.
    /// Also checks canonical zero's borrowed sign and 0/1 parts. This tests the
    /// product-cache state and view, not every possible cache or allocation.
    #[test]
    fn borrowed_ratio_parts_do_not_canonicalize_or_populate_caches() {
        let factor = (BigUint::one() << 8192_usize) + BigUint::from(7_u8);
        for sign in [Plus, Minus] {
            let value = Rational::from_parts_raw_unreduced(sign, &factor * 6_u8, &factor * 4_u8);
            assert!(value.product_cache.get().is_none());
            let check = || {
                let (actual_sign, numerator, denominator) = value.ratio_parts();
                assert_eq!(actual_sign, sign);
                assert!(std::ptr::eq(numerator, &value.numerator));
                assert!(std::ptr::eq(denominator, &value.denominator));
                assert_eq!(numerator.bits(), 8195);
                assert_eq!(denominator.bits(), 8195);
            };
            #[cfg(feature = "dispatch-trace")]
            {
                crate::dispatch_trace::reset();
                crate::dispatch_trace::with_recording(check);
                assert!(crate::dispatch_trace::take_trace().dispatch.is_empty());
            }
            check();
            assert!(value.product_cache.get().is_none());
            assert_eq!(value.numerator(), &BigUint::from(3_u8));
            assert_eq!(value.denominator(), &BigUint::from(2_u8));
            assert!(value.product_cache.get().is_some());
            // The view and hence size admission do not depend on cache warmth.
            check();
        }
        let zero = Rational::zero();
        let (sign, numerator, denominator) = zero.ratio_parts();
        assert_eq!(sign, NoSign);
        assert!(numerator.is_zero());
        assert!(denominator.is_one());
    }

    /// Compare both enclosure endpoints with exact floor/ceiling multiples of 2^precision.
    ///
    /// The local oracle uses BigRational division by the grid, independently of the
    /// production enclosure path, and checks that returned endpoints are dyadic.
    /// Exercises both signs of n/d for n = 0..20 and d = 1..20 at five precisions,
    /// then four ratios retaining a 1026-bit common factor at seven precisions
    /// through +/-513. Equality to the two grid neighbors proves tightness for
    /// these cases; this fixture does not exercise arbitrary extreme precision.
    #[test]
    fn dyadic_enclosure_rounds_outward_and_is_tight_on_its_grid() {
        let check = |value: Rational, precision: i32| {
            let exact = num::BigRational::new(
                BigInt::from_biguint(value.sign, value.numerator.clone()),
                BigInt::from(value.denominator.clone()),
            );
            let grid = if precision < 0 {
                num::BigRational::new(
                    BigInt::one(),
                    BigInt::one() << precision.unsigned_abs() as usize,
                )
            } else {
                num::BigRational::from_integer(BigInt::one() << precision as usize)
            };
            let scaled = exact / &grid;
            let expected = [scaled.floor(), scaled.ceil()];
            let actual = value.enclosing_dyadic_interval(precision);
            for (actual, expected) in actual.iter().zip(expected) {
                assert!(actual.is_dyadic());
                assert_eq!(
                    num::BigRational::new(
                        BigInt::from_biguint(actual.sign, actual.numerator.clone()),
                        BigInt::from(actual.denominator.clone()),
                    ),
                    expected * &grid,
                );
            }
        };
        for numerator in 0_u8..=20 {
            for denominator in 1_u8..=20 {
                for sign in [Plus, Minus] {
                    for precision in [-8, -1, 0, 1, 8] {
                        check(
                            Rational::from_parts_raw_unreduced(
                                if numerator == 0 { NoSign } else { sign },
                                BigUint::from(numerator),
                                BigUint::from(denominator),
                            ),
                            precision,
                        );
                    }
                }
            }
        }
        let common = (BigUint::one() << 1025_usize) + 7_u8;
        for sign in [Plus, Minus] {
            for (n, d) in [(1_u8, 3_u8), (3, 1), (2, 3), (1, 2)] {
                for precision in [-513, -65, -1, 0, 1, 65, 513] {
                    check(
                        Rational::from_parts_raw_unreduced(sign, &common * n, &common * d),
                        precision,
                    );
                }
            }
        }
    }

    /// Pin eleven exact MSD arithmetic cases around the signed 32-bit output limits.
    ///
    /// Calls the bit-length kernel directly with synthetic u64 metadata, including
    /// u64::MAX, so no enormous rational needs to be allocated. Checks that the
    /// comparison correction and signed offset apply before narrowing, with None
    /// only for the listed out-of-range results. It does not validate whether the
    /// supplied bit lengths and correction describe any particular rational.
    #[test]
    fn magnitude_bit_length_boundaries_apply_offset_before_narrowing() {
        let maximum = i32::MAX as u64;
        for (n, d, below, offset, expected) in [
            (maximum + 1, 1, false, 0, Some(i32::MAX)),
            (maximum + 2, 1, true, 0, Some(i32::MAX)),
            (maximum + 2, 1, false, 0, None),
            (maximum + 3, 1, false, -2, Some(i32::MAX)),
            (1, maximum + 2, false, 0, Some(i32::MIN)),
            (1, maximum + 2, true, 0, None),
            (1, maximum + 3, false, 1, Some(i32::MIN)),
            (u64::MAX, u64::MAX, false, 0, Some(0)),
            (u64::MAX, u64::MAX, true, 0, Some(-1)),
            (u64::MAX, 1, false, i32::MIN, None),
            (1, u64::MAX, false, i32::MAX, None),
        ] {
            assert_eq!(crate::verified::word::checked_bit_length_msd(n, d, below, offset), expected);
        }
    }

    /// Check exact magnitude exponents and power-of-two flags against rational bounds.
    ///
    /// For both signs, compares zero and small ratios with an independent positive
    /// BigRational, then shifted ratios retaining common factors at 129, 257, 1025
    /// and 2048-bit shift positions. Every nonzero result must place the magnitude
    /// in [2^msd, 2^(msd+1)); the flag must mean equality to the lower bound.
    /// Zero must yield None. Uses offset zero; signed-offset narrowing is covered
    /// separately by the metadata-boundary fixture.
    #[test]
    fn rational_magnitude_certificate_matches_exact_intervals() {
        /// Assert the magnitude certificate of one valid lazy fraction using exact bounds.
        ///
        /// Requires a positive denominator and a valid nonzero sign when the numerator
        /// is nonzero. The reference deliberately ignores sign because MSD describes
        /// absolute magnitude. Zero checks None; other cases construct 2^msd and assert
        /// both interval inequalities and the equality flag. Allocates arbitrary-size
        /// integers and unwraps the nonzero certificate for this bounded test corpus.
        fn check(numerator: BigUint, denominator: BigUint, sign: Sign) {
            let expected = num::BigRational::new(BigInt::from(numerator.clone()), BigInt::from(denominator.clone()));
            let value = Rational::from_parts_raw_unreduced(
                if numerator.is_zero() { NoSign } else { sign }, numerator, denominator,
            );
            let actual = value.msd_exact_with_offset(0);
            if expected.is_zero() {
                assert_eq!(actual, None);
                return;
            }
            let (msd, power_of_two) = actual.expect("nonzero magnitude is known");
            let lower = if msd >= 0 {
                num::BigRational::from_integer(BigInt::one() << msd as usize)
            } else {
                num::BigRational::new(BigInt::one(), BigInt::one() << msd.unsigned_abs() as usize)
            };
            assert!(lower <= expected);
            assert!(expected < &lower + &lower);
            assert_eq!(power_of_two, expected == lower);
        }
        for n in 0_u8..=20 {
            for d in 1_u8..=20 {
                for sign in [Plus, Minus] {
                    check(BigUint::from(n), BigUint::from(d), sign);
                }
            }
        }
        for bits in [129_usize, 257, 1025, 2048] {
            let common = (BigUint::one() << bits) + 7_u8;
            for (n, d) in [(1_u8, 1_u8), (2, 1), (1, 2), (3, 2), (2, 3), (1, 3)] {
                for shift in [-513_i32, -65, -1, 0, 1, 65, 513] {
                    let mut numerator = &common * n;
                    let mut denominator = &common * d;
                    if shift >= 0 {
                        numerator <<= shift as usize;
                    } else {
                        denominator <<= shift.unsigned_abs() as usize;
                    }
                    for sign in [Plus, Minus] {
                        check(numerator.clone(), denominator.clone(), sign);
                    }
                }
            }
        }
    }
    use std::sync::atomic::Ordering as AtomicOrdering;

    /// Interpret a little-endian base-2^64 limb slice as an arbitrary-precision integer.
    ///
    /// Reverse traversal builds the value by shifting and adding, independently of
    /// the production limb kernels. Empty input returns zero; leading zero limbs
    /// are allowed. This allocating test oracle has no input-size budget.
    fn limbs_to_biguint(limbs: &[u64]) -> BigUint {
        limbs.iter().rev().fold(BigUint::ZERO, |value, limb| {
            (value << 64) + BigUint::from(*limb)
        })
    }

    /// Decode a signed native carrier as an independent reduced BigRational.
    ///
    /// Uses sign*magnitude/2^denominator_shift, with NoSign denoting zero even
    /// when raw magnitude is nonzero. Does not require a normalized carrier.
    /// The shift must fit usize and its denominator must be practical to allocate;
    /// u64::MAX metadata cases therefore use separate nonmaterializing checks.
    fn reference_dyadic_word(word: DyadicWord) -> num::BigRational {
        num::BigRational::new(
            BigInt::from_biguint(word.sign, BigUint::from(word.magnitude)),
            BigInt::one() << usize::try_from(word.denominator_shift).unwrap(),
        )
    }

    /// Assert canonical sign, numerator magnitude and binary denominator exponent.
    ///
    /// The expected BigRational must already have a power-of-two denominator;
    /// this helper compares its bit-length-derived exponent without rechecking
    /// that precondition. Equality of all three fields checks the returned carrier's
    /// reduction, including zero's NoSign, zero magnitude and zero shift.
    fn assert_dyadic_word_matches(word: DyadicWord, expected: num::BigRational) {
        assert_eq!(word.sign, expected.numer().sign());
        assert_eq!(&BigUint::from(word.magnitude), expected.numer().magnitude());
        assert_eq!(word.denominator_shift, expected.denom().magnitude().bits() - 1);
    }

    /// Check native product admission and reduced output against an independent fraction oracle.
    ///
    /// Covers the empty product, one/two-factor small ratios, ten directed overflow/
    /// zero/cancellation triples and 256 deterministic four-factor rows. Denominators
    /// are positive. The oracle distinguishes a too-large reduced prefix before a
    /// later zero from a successfully formed zero, and checks the rational adapter
    /// against the same native result. This is a finite admission/value corpus,
    /// not an assertion that every mathematically representable product is admitted.
    #[test]
    fn native_cross_cancelled_products_match_independent_fraction_oracle() {
        /// Check one product's native admission using a reduced prefix over all denominators.
        ///
        /// For positive native denominators, reduces the numerator prefix before the
        /// first zero against the complete original denominator product. Its numerator
        /// must fit u128; without a zero its denominator must also fit. This models
        /// prefix overflow independently of the production pairwise cancellation loop.
        /// On success, checks canonical 0/1 or both reduced fraction parts, then compares
        /// the lazy Rational adapter with the kernel result. Empty arrays denote one;
        /// zero denominators violate the reference constructor's precondition.
        fn check<const N: usize>(numerators: [u128; N], denominators: [u128; N]) {
            // Before the first zero, the reduced prefix numerator is exactly
            // the numerator of that prefix over ALL original denominators.
            // Its nonzero factors cannot shrink during later zero processing.
            // This determines overflow without repeating the cancellation loop.
            let zero = numerators.iter().position(|&value| value == 0);
            let numerator = numerators[..zero.unwrap_or(N)]
                .iter()
                .fold(BigUint::one(), |product, &value| product * value);
            let denominator = denominators
                .iter()
                .fold(BigUint::one(), |product, &value| product * value);
            let reference = num::BigRational::new(BigInt::from(numerator), BigInt::from(denominator));
            let limit = BigUint::from(u128::MAX);
            let fits = reference.numer().magnitude() <= &limit
                && (zero.is_some() || reference.denom().magnitude() <= &limit);
            let actual = crate::verified::fraction::cross_cancelled_product(numerators, denominators);
            assert_eq!(actual.is_some(), fits, "{numerators:?} / {denominators:?}");
            if let Some((n, d)) = actual {
                if zero.is_some() {
                    assert_eq!((n, d), (0, 1));
                } else {
                    assert_eq!(BigInt::from(n), *reference.numer());
                    assert_eq!(BigInt::from(d), *reference.denom());
                }
            }
            let factors: [_; N] = std::array::from_fn(|i| Rational::from_parts_raw_unreduced(
                if numerators[i] == 0 { NoSign } else { Plus },
                BigUint::from(numerators[i]), BigUint::from(denominators[i]),
            ));
            assert_eq!(Rational::product_term_words_cross_cancelled(factors.each_ref()), actual);
        }

        check([], []);
        for n in 0..=8 {
            for d in 1..=8 {
                check([n], [d]);
                for n2 in 0..=8 {
                    for d2 in 1..=8 {
                        check([n, n2], [d, d2]);
                    }
                }
            }
        }
        let max = u128::MAX;
        for (ns, ds) in [
            ([max, 2, 0], [1, 1, 1]),
            ([max, 0, 2], [1, 1, 1]),
            ([0, max, 2], [1, 1, 1]),
            ([max, 2, 0], [2, 1, 1]),
            ([max, 2, 0], [1, 1, max]),
            ([max, max, 0], [2, 2, 1]),
            ([max, max, max], [max, max, max]),
            ([max, max - 1, 1], [max - 1, max, 1]),
            ([2, 3, 5], [3, 5, 2]),
            ([1, 1, 1], [max, 2, 1]),
        ] {
            check(ns, ds);
        }
        let mut state = 0xa54f_f53a_5f1d_36f1_u64;
        for case in 0..256 {
            let mut next = || {
                state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                state
            };
            let mut ns = std::array::from_fn::<_, 4, _>(|_| {
                (u128::from(next()) << 64) | u128::from(next())
            });
            let mut ds = std::array::from_fn::<_, 4, _>(|_| {
                ((u128::from(next()) << 64) | u128::from(next())) | 1
            });
            if case % 3 == 0 {
                ds.rotate_left(1);
                ns = ds;
                ns.rotate_left(1);
            }
            if case % 4 == 0 {
                ns[(case / 4) % 4] = 0;
            }
            check(ns, ds);
        }
    }

    /// Compare native numerator/denominator reduction with canonical BigRational parts.
    ///
    /// Crosses a finite list of zero, small values, u128 extrema and neighbors of
    /// selected powers of two, excluding zero denominators. Exact component equality
    /// checks both the value and canonical reduction, including 0/1. This does not
    /// test invalid denominators or a particular GCD dispatch/performance schedule.
    #[test]
    fn native_fraction_reduction_matches_bigrational() {
        let mut values = vec![0, 1, 3, 5, 63, 64, 65, u128::MAX - 1, u128::MAX];
        for bit in [7, 16, 31, 32, 63, 64, 65, 95, 96, 126, 127] {
            let power = 1_u128 << bit;
            values.extend([power - 1, power, power + 1]);
        }
        for &numerator in &values {
            for &denominator in values.iter().filter(|&&value| value != 0) {
                let actual = crate::verified::fraction::reduce(numerator, denominator);
                let expected = num::BigRational::new(BigInt::from(numerator), BigInt::from(denominator));
                assert_eq!(BigInt::from(actual.0), *expected.numer());
                assert_eq!(BigInt::from(actual.1), *expected.denom());
            }
        }
    }

    /// Check native binary-factor cancellation, sign retention and canonical zero.
    ///
    /// For every native bit position, two magnitude shapes and both signs, compares
    /// nine materializable denominator shifts with reduced BigRational parts.
    /// Checks u64::MAX exponent metadata algebraically without building that power
    /// of two. Separate zero cases require inactive, nonnegative, zero-magnitude,
    /// zero-shift output regardless of input sign or exponent.
    #[test]
    fn native_dyadic_normalization_matches_bigrational() {
        for bit in 0..128 {
            for magnitude in [1_u128 << bit, u128::MAX << bit] {
                for negative in [false, true] {
                    for shift in [0, 1, 63, 64, 65, 127, 128, 129, 256] {
                        let actual = crate::verified::dyadic::normalize_word(negative, magnitude, shift);
                        let input = DyadicWord { sign: if negative { Minus } else { Plus }, magnitude, denominator_shift: shift };
                        let expected = reference_dyadic_word(input);
                        assert!(actual.active);
                        assert_eq!(actual.negative, negative);
                        assert_eq!(&BigUint::from(actual.magnitude), expected.numer().magnitude());
                        assert_eq!(actual.shift, expected.denom().magnitude().bits() - 1);
                    }
                    let extreme = crate::verified::dyadic::normalize_word(negative, 1_u128 << bit, u64::MAX);
                    assert!(extreme.active);
                    assert_eq!(extreme.negative, negative);
                    assert_eq!(extreme.magnitude, 1);
                    assert_eq!(extreme.shift, u64::MAX - bit);
                }
            }
        }
        for negative in [false, true] {
            for shift in [0, 127, 128, u64::MAX] {
                let zero = crate::verified::dyadic::normalize_word(negative, 0, shift);
                assert!(!zero.active && !zero.negative);
                assert_eq!((zero.magnitude, zero.shift), (0, 0));
            }
        }
    }

    /// Check native difference admission separately from its normalized exact value.
    ///
    /// Uses all native power-of-two positions, ten alignment exponents, three signs
    /// and 256 deterministic operand pairs with an additional common-scale variant.
    /// Directed cases cover signed overflow, inactive raw-magnitude alignment,
    /// maximal-exponent cancellation and excessive alignment. NoSign can accompany
    /// a nonzero stored magnitude here: these are carrier-level admission probes,
    /// not assertions that such storage is a valid canonical Rational.
    #[test]
    fn native_dyadic_difference_matches_exact_fallbacks() {
        /// Predict native alignment and difference capacity with arbitrary-precision integers.
        ///
        /// Both raw magnitudes must align with shifts below 128 and fit u128, including
        /// inactive inputs. The signed difference must also fit. Checks Some/None exactly
        /// against those conditions, then verifies canonical output against decoded
        /// fractions. Input exponents must be small enough for materialized references;
        /// maximal-metadata cases are checked separately without this helper.
        fn check(left: DyadicWord, right: DyadicWord) {
            let maximum = left.denominator_shift.max(right.denominator_shift);
            let left_shift = maximum - left.denominator_shift;
            let right_shift = maximum - right.denominator_shift;
            let left_raw = BigUint::from(left.magnitude) << usize::try_from(left_shift).unwrap();
            let right_raw = BigUint::from(right.magnitude) << usize::try_from(right_shift).unwrap();
            let limit = BigUint::from(u128::MAX);
            let fits = left_shift < 128 && right_shift < 128 && left_raw <= limit && right_raw <= limit;
            let total = BigInt::from_biguint(left.sign, left_raw) - BigInt::from_biguint(right.sign, right_raw);
            let actual = Rational::difference_dyadic_words(left, right);
            assert_eq!(actual.is_some(), fits && total.magnitude() <= &limit);
            if let Some(word) = actual {
                assert_dyadic_word_matches(word, reference_dyadic_word(left) - reference_dyadic_word(right));
            }
        }
        let unit = DyadicWord { sign: Plus, magnitude: 1, denominator_shift: 0 };
        for bit in 0..128 {
            for shift in [0, 1, 63, 64, 65, 127, 128, 129, 255, 256] {
                for sign in [Minus, NoSign, Plus] {
                    let left = DyadicWord { magnitude: 1_u128 << bit, sign, ..unit };
                    let right = DyadicWord { denominator_shift: shift, ..unit };
                    check(left, right);
                    check(right, left);
                    check(DyadicWord { denominator_shift: shift, ..left }, right);
                }
            }
        }
        let mut state = 0xbb67_ae85_84ca_a73b_u64;
        for index in 0..256 {
            let mut next = || {
                state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                state
            };
            let left = DyadicWord {
                sign: [Minus, NoSign, Plus][index % 3],
                magnitude: (u128::from(next()) << 64) | u128::from(next()),
                denominator_shift: next() % 130,
            };
            let right = DyadicWord {
                sign: [Minus, NoSign, Plus][(index / 3) % 3],
                magnitude: (u128::from(next()) << 64) | u128::from(next()),
                denominator_shift: next() % 130,
            };
            check(left, right);
            check(left, DyadicWord { denominator_shift: left.denominator_shift, ..right });
        }
        check(DyadicWord { magnitude: u128::MAX, ..unit }, DyadicWord { sign: Minus, ..unit });
        // Inactive operands still have their raw alignments checked.
        check(DyadicWord { sign: NoSign, magnitude: u128::MAX, ..unit }, DyadicWord { denominator_shift: 1, ..unit });
        let extreme = DyadicWord { denominator_shift: u64::MAX, ..unit };
        let zero = Rational::difference_dyadic_words(extreme, extreme).unwrap();
        assert_eq!((zero.sign, zero.magnitude, zero.denominator_shift), (NoSign, 0, 0));
        assert!(Rational::difference_dyadic_words(extreme, unit).is_none());
    }

    /// Check the native two-product signed sum's value and precise admission conditions.
    ///
    /// Exercises four polarity patterns across shifts through 129, inactive and
    /// zero-magnitude carriers, overwide products, and 256 deterministic rows.
    /// Additional checks cover exponent addition overflow, cancellation at maximal
    /// metadata, rejection of active Wide factors even when numerically zero, and
    /// skipping inactive Wide factors. The reference checks intermediate limits,
    /// so a small final answer alone does not imply native success.
    #[test]
    fn native_dyadic_product_sums_match_exact_fallbacks() {
        /// Compare two active-product bounds and the signed total with a u128 capacity oracle.
        ///
        /// Forms the common binary scale from both terms, including inactive metadata.
        /// Active raw and aligned products must fit with alignment below 128, then the
        /// final signed magnitude must fit. On success, checks canonical fields against
        /// a separately accumulated BigRational sum. Exponent sums must not overflow
        /// u64 and shifts must be practical to materialize in this helper's corpus.
        fn check(left: [DyadicWord; 2], right: [DyadicWord; 2], positive: [bool; 2]) {
            let shifts: [_; 2] = std::array::from_fn(|i| left[i].denominator_shift + right[i].denominator_shift);
            let maximum = shifts[0].max(shifts[1]);
            let limit = BigUint::from(u128::MAX);
            let mut fits = true;
            let mut total = BigInt::zero();
            let mut expected = num::BigRational::zero();
            for i in 0..2 {
                let raw = BigUint::from(left[i].magnitude) * BigUint::from(right[i].magnitude);
                let shift = maximum - shifts[i];
                if left[i].sign != NoSign && right[i].sign != NoSign {
                    fits &= shift < 128 && raw <= limit
                        && (&raw << usize::try_from(shift).unwrap()) <= limit;
                }
                let term = BigInt::from_biguint(left[i].sign, BigUint::from(left[i].magnitude))
                    * BigInt::from_biguint(right[i].sign, BigUint::from(right[i].magnitude));
                let scaled = term << usize::try_from(shift).unwrap();
                let fraction = reference_dyadic_word(left[i]) * reference_dyadic_word(right[i]);
                if positive[i] { total += scaled; expected += fraction; }
                else { total -= scaled; expected -= fraction; }
            }
            let actual = Rational::product_sum2_dyadic_words_word(left, right, positive);
            assert_eq!(actual.is_some(), fits && total.magnitude() <= &limit);
            if let Some(word) = actual { assert_dyadic_word_matches(word, expected); }
        }
        let unit = DyadicWord { sign: Plus, magnitude: 1, denominator_shift: 0 };
        let large = DyadicWord { magnitude: u128::MAX, ..unit };
        for shift in 0..=129 {
            for positive in [[true, true], [true, false], [false, true], [false, false]] {
                check([large, unit], [unit, DyadicWord { denominator_shift: shift, ..unit }], positive);
                check([large, large], [large, large], positive);
                check([DyadicWord { sign: NoSign, ..large }, large], [large, DyadicWord { denominator_shift: shift, ..unit }], positive);
                check([DyadicWord { magnitude: 0, ..unit }, unit], [unit, DyadicWord { denominator_shift: shift, ..unit }], positive);
            }
        }
        let mut state = 0x3c6e_f372_fe94_f82b_u64;
        for case in 0..256 {
            let mut make = |index: usize| {
                state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                let low = state;
                state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                let magnitude = if case % 2 == 0 { u128::from(low) } else { (u128::from(state) << 64) | u128::from(low) };
                DyadicWord { sign: [Minus, NoSign, Plus][(case + index) % 3], magnitude, denominator_shift: state % 65 }
            };
            let left = std::array::from_fn(&mut make);
            let right = std::array::from_fn(&mut make);
            check(left, right, [case % 2 == 0, case % 3 == 0]);
        }
        let extreme = DyadicWord { denominator_shift: u64::MAX, ..unit };
        let one_shift = DyadicWord { denominator_shift: 1, ..unit };
        assert!(Rational::product_sum2_dyadic_words_word([extreme, unit], [one_shift, unit], [true; 2]).is_none());
        let zero = Rational::product_sum2_dyadic_words_word([extreme; 2], [unit; 2], [true, false]).unwrap();
        assert_eq!((zero.sign, zero.magnitude, zero.denominator_shift), (NoSign, 0, 0));

        use crate::verified::aggregate::{Magnitude, Product, sum_products_word};
        let wide = Product { active: true, negative: false, left: Magnitude::Wide([0; 4]), right: 0, left_shift: 0, right_shift: 0 };
        assert!(sum_products_word(&[wide; 2]).is_none());
        let skipped = sum_products_word(&[Product { active: false, ..wide }; 2]).unwrap();
        assert!(!skipped.active && !skipped.negative);
        assert_eq!((skipped.magnitude, skipped.shift), (0, 0));
    }

    /// Check fixed-buffer success against both unsigned subtotals before cancellation.
    ///
    /// Covers empty and zero-limb buffers, alignment through 384 bits, wide factors,
    /// and a directed case whose final difference fits but positive subtotal does
    /// not. Adds 128 deterministic five-term rows at one, two, six and nine limbs.
    /// Inactive exponent metadata still influences the common scale. BigUint
    /// subtotals decide admission independently; reduced BigRational fields decide
    /// the accepted value. Exponent overflow is tested in a separate fixture.
    #[test]
    fn dyadic_product_sums_match_exact_subtotal_limits() {
        use crate::verified::aggregate::{Magnitude, Product, sum_products};

        /// Assert exact M-limb admission and canonical fields for one N-term product array.
        ///
        /// Builds positive and negative aligned BigUint subtotals from active terms,
        /// using every term's exponent in the scale. Each subtotal must be below
        /// 2^(64*M); cancellation cannot recover admission after either exceeds that
        /// capacity. Successful output is compared with the reduced exact difference.
        /// Requires nonoverflowing exponent sums and practically materializable shifts;
        /// this allocating oracle does not impose a production resource contract.
        fn check<const N: usize, const M: usize>(products: [Product; N]) {
            let shifts: Vec<_> = products.iter().map(|p| p.left_shift + p.right_shift).collect();
            let maximum = shifts.iter().copied().max().unwrap_or(0);
            let mut positive = BigUint::ZERO;
            let mut negative = BigUint::ZERO;
            for (product, shift) in products.iter().zip(shifts) {
                if !product.active { continue; }
                let left = match product.left {
                    Magnitude::Word(word) => BigUint::from(word),
                    Magnitude::Wide(words) => limbs_to_biguint(&words),
                };
                let magnitude = (left * BigUint::from(product.right))
                    << usize::try_from(maximum - shift).unwrap();
                if product.negative { negative += magnitude; } else { positive += magnitude; }
            }
            let capacity = BigUint::one() << (64 * M);
            let actual = sum_products::<N, M>(&products);
            assert_eq!(actual.is_some(), positive < capacity && negative < capacity);
            if let Some((minus, words, shift)) = actual {
                let expected = num::BigRational::new(
                    BigInt::from(positive) - BigInt::from(negative),
                    BigInt::one() << usize::try_from(maximum).unwrap(),
                );
                assert_eq!(minus, expected.numer().sign() == Minus);
                assert_eq!(&limbs_to_biguint(&words), expected.numer().magnitude());
                assert!(shift <= maximum);
                assert_eq!(
                    &(BigUint::one() << usize::try_from(shift).unwrap()),
                    expected.denom().magnitude(),
                );
            }
        }

        let unit = Product {
            active: true, negative: false, left: Magnitude::Word(1), right: 1,
            left_shift: 0, right_shift: 0,
        };
        check::<0, 0>([]);
        check::<0, 6>([]);
        check::<1, 0>([unit]);
        check::<1, 0>([Product { right: 0, ..unit }]);
        for shift in 0..=384 {
            let scale = Product { active: false, left_shift: shift, ..unit };
            check::<2, 6>([unit, scale]);
            check::<2, 6>([Product { negative: true, ..unit }, scale]);
            check::<3, 6>([unit, Product { negative: true, ..unit }, scale]);
        }
        let largest = Product { left: Magnitude::Wide([u64::MAX; 4]), right: u128::MAX, ..unit };
        check::<1, 6>([largest]);
        check::<2, 6>([largest, Product { negative: true, ..largest }]);
        // The final difference fits, but its positive subtotal does not.
        check::<3, 6>([largest, largest, Product { negative: true, ..largest }]);

        let mut state = 0x9e37_79b9_7f4a_7c15_u64;
        for case in 0..128 {
            let mut next = || {
                state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                state
            };
            let products = std::array::from_fn(|index| {
                let left = if index % 2 == 0 {
                    Magnitude::Word((u128::from(next()) << 64) | u128::from(next()))
                } else {
                    Magnitude::Wide(std::array::from_fn(|_| next()))
                };
                let right = match (case + index) % 6 {
                    0 => 0,
                    1 => 1,
                    2 => u128::from(u64::MAX),
                    3 => u128::from(u64::MAX) + 1,
                    4 => u128::MAX,
                    _ => (u128::from(next()) << 64) | u128::from(next()),
                };
                let range = if case % 2 == 0 { 4 } else { 129 };
                Product {
                    active: (case + index) % 5 != 0, negative: (case + index) % 3 == 0,
                    left, right, left_shift: next() % range, right_shift: next() % range,
                }
            });
            check::<5, 1>(products);
            check::<5, 2>(products);
            check::<5, 6>(products);
            check::<5, 9>(products);
        }
    }

    /// Compare native/native and wide/native carrier adapters with independent signed sums.
    ///
    /// Builds 128 deterministic three-term rows with all three sign states, varying
    /// polarities and exponents below four per factor. Inactive magnitudes are zero;
    /// wide/native right factors are masked to 80 bits, keeping this corpus within
    /// the six-limb accumulator. Both adapters must succeed and return canonical
    /// fields matching their own BigRational sum. This fixture does not check
    /// arbitrary-width overflow or all possible sign/polarity combinations.
    #[test]
    fn dyadic_product_sums_preserve_both_carrier_sign_adapters() {
        /// Decode a native signed carrier for this fixture's independent fraction sum.
        ///
        /// Uses the stored sign and magnitude over 2^shift; NoSign becomes zero. This
        /// local oracle accepts unreduced carriers but assumes shifts fit usize and
        /// are small enough to allocate, as ensured by the generator.
        fn word(value: DyadicWord) -> num::BigRational {
            num::BigRational::new(
                BigInt::from_biguint(value.sign, BigUint::from(value.magnitude)),
                BigInt::one() << usize::try_from(value.denominator_shift).unwrap(),
            )
        }
        /// Decode four little-endian magnitude limbs over the carrier's binary denominator.
        ///
        /// Reuses the test-only limb oracle, then lets BigRational reduce the signed
        /// fraction. NoSign denotes zero. Exponents must fit usize and remain small
        /// enough to materialize; the fixture generates shifts below four.
        fn wide(value: DyadicWideWord) -> num::BigRational {
            num::BigRational::new(
                BigInt::from_biguint(value.sign, limbs_to_biguint(&value.magnitude)),
                BigInt::one() << usize::try_from(value.denominator_shift).unwrap(),
            )
        }
        /// Check canonical stack-sum fields against one exact expected dyadic fraction.
        ///
        /// Requires the expected denominator to be a power of two and the fixture's
        /// common exponent to be at most six. Compares sign, reconstructed numerator
        /// and the full denominator, so unreduced or incorrectly signed outputs fail.
        /// The exponent assertion also guards the denominator shift used by this oracle.
        fn check(actual: DyadicStackSum, expected: num::BigRational) {
            assert_eq!(actual.sign, expected.numer().sign());
            assert_eq!(&limbs_to_biguint(&actual.magnitude.0), expected.numer().magnitude());
            assert!(actual.denominator_shift <= 6);
            assert_eq!(
                &(BigUint::one() << usize::try_from(actual.denominator_shift).unwrap()),
                expected.denom().magnitude(),
            );
        }
        let mut state = 0x6a09_e667_f3bc_c909_u64;
        for case in 0..128 {
            let mut next = || {
                state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                state
            };
            let left: [_; 3] = std::array::from_fn(|index| {
                let sign = [Minus, NoSign, Plus][(case + index) % 3];
                let magnitude = (u128::from(next()) << 64) | u128::from(next());
                DyadicWord { sign, magnitude: if sign == NoSign { 0 } else { magnitude }, denominator_shift: next() % 4 }
            });
            let right: [_; 3] = std::array::from_fn(|index| {
                let sign = [Minus, NoSign, Plus][(case / 3 + index) % 3];
                let magnitude = (u128::from(next()) << 64) | u128::from(next());
                DyadicWord { sign, magnitude: if sign == NoSign { 0 } else { magnitude }, denominator_shift: next() % 4 }
            });
            let left_wide = std::array::from_fn(|index| DyadicWideWord {
                sign: left[index].sign,
                magnitude: std::array::from_fn(|_| if left[index].sign == NoSign { 0 } else { next() }),
                denominator_shift: left[index].denominator_shift,
            });
            let right_wide = right.map(|value| DyadicWord {
                magnitude: value.magnitude & ((1_u128 << 80) - 1), ..value
            });
            let positive_terms = std::array::from_fn(|index| case & (1 << index) == 0);
            let mut expected = num::BigRational::zero();
            let mut expected_wide = num::BigRational::zero();
            for index in 0..3 {
                let term = word(left[index]) * word(right[index]);
                let term_wide = wide(left_wide[index]) * word(right_wide[index]);
                if positive_terms[index] {
                    expected += term;
                    expected_wide += term_wide;
                } else {
                    expected -= term;
                    expected_wide -= term_wide;
                }
            }
            check(Rational::product_sum_dyadic_words(left, right, positive_terms).unwrap(), expected);
            check(Rational::product_sum_wide_narrow_words(left_wide, right_wide, positive_terms).unwrap(), expected_wide);
        }
    }

    /// Exercise exponent overflow and alignment without allocating enormous denominators.
    ///
    /// Checks a single term at u64::MAX, exact cancellation to canonical zero,
    /// and exponent-addition rejection for both active and inactive terms. A zero
    /// product may survive huge alignment, while inactive high-scale metadata can
    /// make a nonzero term exceed the buffer. Both native/native and wide/native
    /// Rational adapters must propagate exponent-sum decline. These are metadata
    /// and fixed-buffer outcomes, not allocation or total-work budget tests.
    #[test]
    fn dyadic_product_sums_check_maximal_exponent_metadata() {
        use crate::verified::aggregate::{Magnitude, Product, sum_products};
        let unit = Product {
            active: true, negative: false, left: Magnitude::Word(1), right: 1,
            left_shift: u64::MAX, right_shift: 0,
        };
        assert_eq!(sum_products::<1, 1>(&[unit]), Some((false, [1], u64::MAX)));
        assert_eq!(sum_products::<2, 1>(&[unit, Product { negative: true, ..unit }]), Some((false, [0], 0)));
        for active in [false, true] {
            assert_eq!(sum_products::<1, 1>(&[Product { active, right_shift: 1, ..unit }]), None);
        }
        assert_eq!(sum_products::<2, 1>(&[
            Product { left_shift: 0, right: 0, ..unit }, unit,
        ]), Some((false, [1], u64::MAX)));
        assert_eq!(sum_products::<2, 1>(&[
            Product { left_shift: 0, ..unit }, Product { active: false, ..unit },
        ]), None);

        let left = DyadicWord { sign: Plus, magnitude: 1, denominator_shift: u64::MAX };
        let wide = DyadicWideWord { sign: Plus, magnitude: [1, 0, 0, 0], denominator_shift: u64::MAX };
        let right = DyadicWord { sign: Plus, magnitude: 1, denominator_shift: 1 };
        assert!(Rational::product_sum_dyadic_words([left], [right], [true]).is_none());
        assert!(Rational::product_sum_wide_narrow_words([wide], [right], [true]).is_none());
    }

    /// Require a finite ordered binary64 enclosure containing the exact rational.
    ///
    /// Unwraps enclosure construction and exactly imports both finite endpoints
    /// back into Rational before checking containment. Used by the wide/non-dyadic
    /// and varied-ratio fixtures. Inputs must have an available finite enclosure;
    /// this helper panics on decline and does not test tightness, nearest rounding,
    /// error width or cache/dispatch behavior.
    fn assert_f64_enclosure_contains(value: &Rational) {
        let [lower, upper] = value.to_f64_enclosure().unwrap();
        assert!(lower.is_finite());
        assert!(upper.is_finite());
        assert!(lower <= upper);
        assert!(Rational::try_from(lower).unwrap() <= *value);
        assert!(*value <= Rational::try_from(upper).unwrap());
    }

    /// Compare fixed-buffer multiplication and high padding with an independent BigUint product.
    ///
    /// Exercises nine input/output width combinations, including empty operands
    /// and spare output limbs, with 128 patterns each. Directed patterns cover zero,
    /// all-one limbs, sparse and high-bit inputs; the rest are deterministic.
    /// Also crosses six native u128 boundary values through multiply_u128. Every
    /// supplied output has room for the full product; undersized outputs are not
    /// part of this fixture's kernel contract.
    #[test]
    fn fixed_limb_products_match_biguint_across_carry_boundaries() {
        /// Check one valid L-by-R limb multiplication shape using 128 deterministic patterns.
        ///
        /// Requires O >= L+R, both for the multiplication contract and the padding
        /// slice. Reconstructs the input/output integers independently and asserts
        /// both exact multiplication and zero limbs above L+R. The seed resets for
        /// each shape; this finite corpus is not an exhaustive carry-state proof.
        fn check<const L: usize, const R: usize, const O: usize>() {
            let mut state = 0xa409_3822_299f_31d0_u64;
            for case in 0..128 {
                let mut generate = |index: usize| {
                    state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                    match case {
                        0 => 0,
                        1 => u64::MAX,
                        2 => u64::from(index == 0),
                        3 => if index.is_multiple_of(2) { u64::MAX } else { 0 },
                        4 => 1_u64 << 63,
                        _ => state,
                    }
                };
                let left: [u64; L] = std::array::from_fn(&mut generate);
                let right: [u64; R] = std::array::from_fn(&mut generate);
                let product = crate::verified::product::multiply::<L, R, O>(&left, &right);
                assert_eq!(
                    limbs_to_biguint(&product),
                    limbs_to_biguint(&left) * limbs_to_biguint(&right),
                    "{L} by {R} limbs, output {O}, case {case}"
                );
                assert!(product[L + R..].iter().all(|limb| *limb == 0));
            }
        }

        check::<0, 0, 0>();
        check::<0, 2, 2>();
        check::<2, 0, 2>();
        check::<1, 1, 2>();
        check::<2, 2, 4>();
        check::<4, 1, 5>();
        check::<4, 2, 6>();
        check::<4, 4, 8>();
        check::<3, 5, 10>();

        let words = [0, 1, u128::from(u64::MAX), 1_u128 << 64, 1_u128 << 127, u128::MAX];
        for left in words {
            for right in words {
                assert_eq!(
                    limbs_to_biguint(&crate::verified::product::multiply_u128(left, right)),
                    BigUint::from(left) * BigUint::from(right)
                );
            }
        }
    }

    /// Check six-limb accumulation for one- and two-limb scalar multiplication paths.
    ///
    /// Starts each accumulator at three and crosses three four-limb magnitudes,
    /// five scalar values and nine shifts, including u64::MAX. BigUint bit length
    /// predicts whether a nonzero aligned product can fit before materialization;
    /// zero products bypass huge shifts. Successful addition must equal the exact
    /// sum, and both addend and subtotal overflow must decline. This fixture does
    /// not assert the accumulator's contents after a declined addition.
    #[test]
    fn wide_stack_products_match_biguint_on_both_scalar_paths() {
        let maximum = [u64::MAX; 4];
        let sparse = [1, 0, 0, 1 << 63];
        for left in [[0; 4], maximum, sparse] {
            for right in [0, 1, u128::from(u64::MAX), 1_u128 << 64, u128::MAX] {
                for shift in [0, 1, 63, 64, 127, 128, 383, 384, u64::MAX] {
                    let mut actual = DyadicStackAccumulator::default();
                    actual.0[0] = 3;
                    let product = limbs_to_biguint(&left) * BigUint::from(right);
                    let fits = product.is_zero()
                        || product.bits().checked_add(shift).is_some_and(|bits| bits <= 384);
                    let result = actual.add_wide_word_product(left, right, shift);
                    if fits {
                        let expected = if product.is_zero() {
                            BigUint::from(3_u8)
                        } else {
                            (product << usize::try_from(shift).unwrap()) + 3_u8
                        };
                        if expected.bits() <= 384 {
                            assert_eq!(result, Some(()));
                            assert_eq!(limbs_to_biguint(&actual.0), expected);
                        } else {
                            assert_eq!(result, None);
                        }
                    } else {
                        assert_eq!(result, None);
                    }
                }
            }
        }
    }

    /// Pin both exact shifted addition and the two distinct failure-state contracts.
    ///
    /// Across ten source/destination width pairs, generates sixteen source/buffer
    /// patterns and all shifts through the destination width plus 64, followed by
    /// u64::MAX. An overwide addend must leave the buffer unchanged; an individually
    /// fitting addend leaves the sum modulo buffer capacity, even if the total
    /// overflows and returns None. Includes empty buffers and zero products; huge
    /// nonzero shifts are rejected without allocating an oracle at that exponent.
    #[test]
    fn shifted_accumulation_matches_biguint_and_failure_state() {
        /// Compare one source/destination shape against exact addition and modular failure state.
        ///
        /// For each generated pair, predicts success by initial+addend < 2^(64*M).
        /// If the addend itself cannot fit, requires the original array unchanged;
        /// otherwise checks the modulo-capacity result. A zero source succeeds even
        /// with a huge shift. Arrays and oracle integers must be practical to allocate;
        /// N and M are the small fixed dimensions supplied by the enclosing fixture.
        fn check<const N: usize, const M: usize>() {
            let mut state = 0x082e_fa98_ec4e_6c89_u64;
            let width = u64::try_from(64 * M).unwrap();
            let limit = BigUint::one() << (64 * M);
            for case in 0..16 {
                let product: [u64; N] = std::array::from_fn(|index| {
                    state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                    match case {
                        0 => 0,
                        1 => u64::MAX,
                        2 => if index + 1 == N { 1_u64 << 63 } else { 0 },
                        3 => u64::from(index == 0),
                        _ => state,
                    }
                });
                let original: [u64; M] = std::array::from_fn(|index| match case % 3 {
                    0 => 0,
                    1 => u64::MAX,
                    _ => if index.is_multiple_of(2) { u64::MAX } else { 1 },
                });
                let source = limbs_to_biguint(&product);
                let initial = limbs_to_biguint(&original);
                for shift in (0..=width + 64).chain([u64::MAX]) {
                    let mut accumulator = original;
                    let result = crate::verified::accumulate::add_shifted(
                        &mut accumulator, &product, shift,
                    );
                    // Avoid materializing a giant oracle integer for a shift
                    // that already puts every nonzero source past the buffer.
                    if !source.is_zero() && shift >= width {
                        assert_eq!(result, None);
                        assert_eq!(accumulator, original);
                        continue;
                    }
                    let addend = if source.is_zero() {
                        BigUint::ZERO
                    } else {
                        &source << usize::try_from(shift).unwrap()
                    };
                    let total = &initial + &addend;
                    assert_eq!(result.is_some(), total < limit, "{N}/{M}, case={case}, shift={shift}");
                    if addend >= limit {
                        assert_eq!(accumulator, original);
                    } else {
                        assert_eq!(limbs_to_biguint(&accumulator), total % &limit);
                    }
                }
            }
        }

        check::<0, 0>();
        check::<0, 6>();
        check::<6, 0>();
        check::<1, 1>();
        check::<2, 4>();
        check::<4, 2>();
        check::<4, 6>();
        check::<5, 6>();
        check::<6, 6>();
        check::<9, 3>();
    }

    /// Check subtraction and binary reduction of six-limb positive/negative subtotals.
    ///
    /// Uses every single-bit magnitude through bit 383 at thirteen denominator
    /// shifts, plus 64 deterministic subtotal pairs and equal-pair cancellations.
    /// BigRational expectations check canonical sign, magnitude and denominator.
    /// Maximal-exponent cases instead assert the reduced metadata directly. The
    /// Rational adapter maps equality to canonical zero, whereas the underlying
    /// finish kernel returns None for equality, including empty limb arrays.
    #[test]
    fn finished_dyadic_differences_match_bigrational() {
        /// Assert canonical fields for (positive-negative)/2^shift against BigRational.
        ///
        /// Reconstructs both six-limb integers independently, then checks the sign,
        /// reduced numerator and complete power-of-two denominator. Also requires the
        /// returned exponent not to exceed the input. The supplied shift must fit
        /// usize and be feasible to materialize; u64::MAX cases bypass this helper.
        fn check(positive: [u64; 6], negative: [u64; 6], shift: u64) {
            let actual = Rational::finish_dyadic_stack_sum(
                DyadicStackAccumulator(positive), DyadicStackAccumulator(negative), shift,
            );
            let numerator = BigInt::from(limbs_to_biguint(&positive))
                - BigInt::from(limbs_to_biguint(&negative));
            let expected = num::BigRational::new(
                numerator, BigInt::one() << usize::try_from(shift).unwrap(),
            );
            assert_eq!(actual.sign, expected.numer().sign());
            assert_eq!(&limbs_to_biguint(&actual.magnitude.0), expected.numer().magnitude());
            assert!(actual.denominator_shift <= shift);
            assert_eq!(
                &(BigUint::one() << usize::try_from(actual.denominator_shift).unwrap()),
                expected.denom().magnitude()
            );
        }

        let shifts = [0, 1, 63, 64, 65, 127, 128, 191, 255, 320, 383, 384, 512];
        for bit in 0..384 {
            let mut power = [0; 6];
            power[bit / 64] = 1_u64 << (bit % 64);
            for shift in shifts {
                check(power, [0; 6], shift);
                check([0; 6], power, shift);
                check(power, [1, 0, 0, 0, 0, 0], shift);
            }
        }
        let mut state = 0x4528_21e6_38d0_1377_u64;
        for _ in 0..64 {
            let mut next = |_| {
                state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                state
            };
            let positive = std::array::from_fn(&mut next);
            let negative = std::array::from_fn(&mut next);
            for shift in shifts {
                check(positive, negative, shift);
                check(positive, positive, shift);
            }
        }

        let power = [0, 0, 0, 0, 0, 1_u64 << 63];
        for (positive, negative, sign) in [(power, [0; 6], Plus), ([0; 6], power, Minus)] {
            let actual = Rational::finish_dyadic_stack_sum(
                DyadicStackAccumulator(positive), DyadicStackAccumulator(negative), u64::MAX,
            );
            assert_eq!(actual.sign, sign);
            assert_eq!(actual.magnitude.0, [1, 0, 0, 0, 0, 0]);
            assert_eq!(actual.denominator_shift, u64::MAX - 383);
        }
        let zero = Rational::finish_dyadic_stack_sum(
            DyadicStackAccumulator(power), DyadicStackAccumulator(power), u64::MAX,
        );
        assert_eq!(zero.sign, NoSign);
        assert_eq!(zero.magnitude.0, [0; 6]);
        assert_eq!(zero.denominator_shift, 0);
        assert_eq!(crate::verified::dyadic::finish([], [], u64::MAX), None);
    }

    /// Compare limb resizing with exact capacity for nine source/destination shapes.
    ///
    /// Tests zero, all-one limbs, every source single-bit value and 64 deterministic
    /// arrays for each shape, including zero-width input/output, shrinking and
    /// expansion. Success must coincide with value < 2^(64*output_limbs), and the
    /// output integer must be unchanged. Numeric equality also detects nonzero
    /// padding on expansion; this fixture does not measure allocation or speed.
    #[test]
    fn resized_limb_buffers_reject_exactly_unrepresentable_values() {
        /// Exercise one resize shape against a BigUint capacity and value oracle.
        ///
        /// For practical fixed N/O, tests zero, maximal limbs, all 64*N single bits and
        /// 64 seeded arrays. None must mean the exact value cannot fit; Some must
        /// reconstruct the same integer. With O=0, only zero is admitted. The reference
        /// allocates arbitrary-precision values rather than reusing the resize kernel.
        fn check<const N: usize, const O: usize>() {
            let limit = BigUint::one() << (64 * O);
            let verify = |words: [u64; N]| {
                let value = limbs_to_biguint(&words);
                let actual = crate::verified::limbs::resize::<N, O>(&words);
                assert_eq!(actual.is_some(), value < limit);
                if let Some(output) = actual {
                    assert_eq!(limbs_to_biguint(&output), value);
                }
            };
            verify([0; N]);
            verify([u64::MAX; N]);
            for bit in 0..64 * N {
                let mut words = [0; N];
                words[bit / 64] = 1_u64 << (bit % 64);
                verify(words);
            }
            let mut state = 0xbe54_66cf_34e9_0c6c_u64;
            for _ in 0..64 {
                verify(std::array::from_fn(|_| {
                    state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                    state
                }));
            }
        }
        check::<0, 0>();
        check::<0, 4>();
        check::<4, 0>();
        check::<1, 1>();
        check::<2, 4>();
        check::<6, 4>();
        check::<4, 6>();
        check::<6, 2>();
        check::<9, 3>();
    }

    /// Check directed native-product alignment, carry propagation and six-limb overflow.
    ///
    /// Six fitting u128 product/shift triples must equal independently constructed
    /// BigUint values. A separate unit addition carries from limb zero into limb
    /// one. Full-buffer addition and a 129-bit shift of the maximal native product
    /// must decline. The two failure checks assert None, not the post-failure
    /// scratch contents; shifted_accumulation_matches_biguint_and_failure_state
    /// covers that distinction separately.
    #[test]
    fn direct_shifted_stack_products_match_biguint_boundaries() {
        let cases = [
            (1_u128, 1_u128, 0_u64),
            (u128::MAX, u128::MAX, 1),
            (u128::MAX, u128::MAX - 1, 63),
            (u128::MAX - 1, u128::MAX, 64),
            (u128::MAX, (1_u128 << 127) + 1, 127),
            (u128::MAX, u128::MAX, 128),
        ];
        for (left, right, shift) in cases {
            let mut actual = DyadicStackAccumulator::default();
            assert_eq!(
                actual.add_product(left, right, shift),
                Some(()),
                "left={left} right={right} shift={shift}"
            );
            let expected =
                (BigUint::from(left) * BigUint::from(right)) << usize::try_from(shift).unwrap();
            assert_eq!(limbs_to_biguint(&actual.0), expected);
        }

        let mut carry = DyadicStackAccumulator::default();
        carry.0[0] = u64::MAX;
        assert_eq!(carry.add_product(1, 1, 0), Some(()));
        assert_eq!(&carry.0[..2], &[0, 1]);

        let mut overflow = DyadicStackAccumulator([u64::MAX; DYADIC_STACK_LIMBS]);
        assert_eq!(overflow.add_product(1, 1, 0), None);
        let mut shifted_overflow = DyadicStackAccumulator::default();
        assert_eq!(
            shifted_overflow.add_product(u128::MAX, u128::MAX, 129),
            None
        );
    }

    /// Compare fused native totals with explicitly planned totals on four/six-term rows.
    ///
    /// For 512 deterministic rows of positive dyadic factors, alternates term signs
    /// and compares complete Option results for both shapes. Narrow rows must
    /// succeed, and at least one wider row across the run must decline. This checks
    /// schedule agreement and exercises fallback admission, using two production
    /// paths that share arithmetic authority; it is not an independent proof of
    /// exact product-sum values or a per-shape fallback-coverage assertion.
    #[test]
    fn unplanned_four_and_six_term_dyadic_word_totals_match_two_pass_alignment() {
        let mut state = 0x243f_6a88_85a3_08d3_u64;
        let mut saw_fallback = false;
        for case in 0..512 {
            let narrow = case % 2 == 0;
            let values: [Rational; 12] = std::array::from_fn(|_| {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                let magnitude = if narrow {
                    u128::from((state & 0xfff) | 1)
                } else {
                    u128::from(state | 1)
                };
                let shift = if narrow { state % 16 } else { state % 128 };
                Rational::from_bigint_fraction(
                    BigInt::from(magnitude),
                    BigUint::one() << usize::try_from(shift).unwrap(),
                )
                .unwrap()
            });
            let terms: [[&Rational; 2]; 6] =
                std::array::from_fn(|index| [&values[index * 2], &values[index * 2 + 1]]);
            let signs = [Plus, Minus, Plus, Minus, Plus, Minus];
            let plan = Rational::product_sum_dyadic_plan(terms, signs).unwrap();
            let expected = Rational::signed_product_sum_dyadic_word_totals(
                terms,
                signs,
                plan.denominator_shifts,
                plan.max_shift,
            );
            let actual = Rational::signed_product_sum_dyadic_word_totals_unplanned(
                [true, false, true, false, true, false],
                terms,
            );
            assert_eq!(actual, expected, "case {case}");
            assert!(!narrow || expected.is_some());
            saw_fallback |= expected.is_none();

            let terms: [[&Rational; 2]; 4] =
                std::array::from_fn(|index| [&values[index * 2], &values[index * 2 + 1]]);
            let signs = [Plus, Minus, Plus, Minus];
            let plan = Rational::product_sum_dyadic_plan(terms, signs).unwrap();
            let expected = Rational::signed_product_sum_dyadic_word_totals(
                terms,
                signs,
                plan.denominator_shifts,
                plan.max_shift,
            );
            let actual = Rational::signed_product_sum_dyadic_word_totals_unplanned(
                [true, false, true, false],
                terms,
            );
            assert_eq!(actual, expected, "four-term case {case}");
            assert!(!narrow || expected.is_some());
            saw_fallback |= expected.is_none();
        }
        assert!(saw_fallback);
    }

    /// Check ten fitting four-limb-by-native aligned products against BigUint.
    ///
    /// A fixed sparse magnitude with three nonzero limbs is multiplied by values
    /// just below the u64 and u128 maxima, selecting both scalar-width paths, at
    /// five shifts through 127. Each zero-initialized six-limb accumulator must
    /// succeed and equal the independent integer product. Declines and addition
    /// to existing nonzero totals are covered by separate fixtures.
    #[test]
    fn direct_shifted_wide_narrow_product_matches_biguint() {
        let left = [u64::MAX, u64::MAX - 1, 1, 0];
        for right in [u128::from(u64::MAX) - 17, u128::MAX - 17] {
            for shift in [0_u64, 1, 63, 64, 127] {
                let mut actual = DyadicStackAccumulator::default();
                assert_eq!(
                    actual.add_wide_word_product(left, right, shift),
                    Some(()),
                    "right={right}, shift={shift}"
                );
                let expected = (limbs_to_biguint(&left) * BigUint::from(right))
                    << usize::try_from(shift).unwrap();
                assert_eq!(limbs_to_biguint(&actual.0), expected);
            }
        }
    }

    /// Check both retained parameter orders and both comparison schedules against exact cross-products.
    ///
    /// Builds 20,000 deterministic pairs of two-parameter carriers with shared
    /// nonzero denominators, signed/zero numerators and exponents below 2048.
    /// The oracle compares signs and independently materialized scaled BigUint
    /// cross-products. Checks ordinary and normalized comparisons for both slots,
    /// without materializing Rational quotients. These arbitrary carriers need not
    /// describe line intersections; the fixture proves neither incidence/provenance
    /// nor coverage of every exponent or comparison dispatch branch.
    #[test]
    fn compact_dyadic_parameter_comparison_matches_biguint_cross_products() {
        /// Advance the fixture's reproducible wrapping 64-bit linear-congruential state.
        ///
        /// Returns the updated state for magnitude, sign and exponent construction.
        /// Wraparound is intentional. This deterministic source is not a probabilistic
        /// coverage guarantee or a cryptographic generator.
        fn next(state: &mut u64) -> u64 {
            *state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            *state
        }

        /// Generate one internally consistent signed dyadic carrier with a bounded exponent.
        ///
        /// Combines two state words into a u128 magnitude. When allowed, a later state
        /// can select canonical zero magnitude with NoSign; otherwise selects a sign
        /// and forces magnitude at least one. Exponents lie in 0..2048, including for
        /// zero carriers. Does not cancel binary factors, so nonzero carriers need not
        /// be reduced. Denominator callers pass false to exclude zero.
        fn word(state: &mut u64, allow_zero: bool) -> DyadicWord {
            let magnitude = (u128::from(next(state)) << 64) | u128::from(next(state));
            let sign = if allow_zero && next(state).is_multiple_of(29) {
                NoSign
            } else if next(state) & 1 == 0 {
                Plus
            } else {
                Minus
            };
            DyadicWord {
                sign,
                magnitude: if sign == NoSign { 0 } else { magnitude.max(1) },
                denominator_shift: next(state) % 2_048,
            }
        }

        /// Order two valid signed dyadic quotients by independent integer cross-products.
        ///
        /// Requires consistent signs/magnitudes and nonzero denominator carriers.
        /// Resolves quotient signs and zeros first; same-sign nonzero values compare
        /// numerator times opposite denominator at aligned binary scales, reversing
        /// for negative quotients. The enclosing generator bounds exponent sums and
        /// allocation. Arbitrary u64 exponents could overflow the additions or make
        /// materialized shifts impractical; this is a bounded fixture oracle.
        fn expected(
            left_numerator: DyadicWord,
            left_denominator: DyadicWord,
            right_numerator: DyadicWord,
            right_denominator: DyadicWord,
        ) -> Ordering {
            let left_sign = left_numerator.sign * left_denominator.sign;
            let right_sign = right_numerator.sign * right_denominator.sign;
            if left_sign != right_sign {
                return match (left_sign, right_sign) {
                    (Minus, _) | (_, Plus) => Ordering::Less,
                    (Plus, _) | (_, Minus) => Ordering::Greater,
                    _ => Ordering::Equal,
                };
            }
            if left_sign == NoSign {
                return Ordering::Equal;
            }
            let left_shift = left_denominator.denominator_shift
                + right_numerator.denominator_shift;
            let right_shift = right_denominator.denominator_shift
                + left_numerator.denominator_shift;
            let common_shift = left_shift.min(right_shift);
            let left = (BigUint::from(left_numerator.magnitude)
                * right_denominator.magnitude)
                << usize::try_from(left_shift - common_shift).unwrap();
            let right = (BigUint::from(right_numerator.magnitude)
                * left_denominator.magnitude)
                << usize::try_from(right_shift - common_shift).unwrap();
            let ordering = left.cmp(&right);
            if left_sign == Minus {
                ordering.reverse()
            } else {
                ordering
            }
        }

        let mut state = 0x243f_6a88_85a3_08d3;
        for _ in 0..20_000 {
            let left_numerators = [word(&mut state, true), word(&mut state, true)];
            let left_denominator = word(&mut state, false);
            let right_numerators = [word(&mut state, true), word(&mut state, true)];
            let right_denominator = word(&mut state, false);
            let left = ExactDyadicLineParameters2::from_words(
                left_numerators,
                left_denominator,
            );
            let right = ExactDyadicLineParameters2::from_words(
                right_numerators,
                right_denominator,
            );
            let expected_first = expected(
                left_numerators[0],
                left_denominator,
                right_numerators[0],
                right_denominator,
            );
            let expected_second = expected(
                left_numerators[1],
                left_denominator,
                right_numerators[1],
                right_denominator,
            );
            assert_eq!(left.compare_first_parameter(&right), expected_first);
            assert_eq!(
                left.compare_first_parameter_normalized(&right),
                expected_first
            );
            assert_eq!(left.compare_second_parameter(&right), expected_second);
            assert_eq!(
                left.compare_second_parameter_normalized(&right),
                expected_second
            );
        }
    }

    /// Keep the inline RationalData layout within the existing 88-byte host-target cap.
    ///
    /// Checks size_of on the current compilation target and reports the measured
    /// size on failure. This protects inline representation growth only: pointed-to
    /// magnitudes, caches, retained graphs and temporary allocations are excluded.
    /// Passing on one target does not establish the bound for other targets.
    #[test]
    fn rational_data_layout_stays_bounded() {
        assert!(
            size_of::<RationalData>() <= 88,
            "RationalData grew to {} bytes",
            size_of::<RationalData>()
        );
    }

    /// Exercise concurrent slot publication and total candidate destruction with eight threads.
    ///
    /// Each scoped worker submits one uniquely labeled candidate. The slot releases
    /// rejected values. After joining, the slot must hold a label in
    /// 0..8; dropping the final slot must bring the shared destructor count to eight.
    /// This checks the installed range and aggregate destruction, not a per-label
    /// drop tally, a deterministic winner, or every possible concurrent interleaving.
    /// A zero-sized candidate also has to distinguish occupied from empty
    /// across a rejected write, exclusive clear and reuse.
    #[test]
    fn compact_once_box_publishes_one_value_and_drops_every_candidate() {
        /// Carry a publisher label and shared destructor count through slot ownership.
        ///
        /// Used only by this concurrent publication fixture; destruction contributes
        /// to one aggregate counter rather than recording each label separately.
        struct Counted(
            /// Publisher label checked after all workers join; identifies the installed candidate.
            usize,
            /// Shared count kept alive by every candidate and by the observing test thread.
            Arc<std::sync::atomic::AtomicUsize>
        );

        /// Count destruction regardless of whether this candidate won publication or was rejected.
        impl Drop for Counted {
            /// Increment the shared aggregate once when this candidate is destroyed.
            ///
            /// Uses a relaxed atomic increment; the fixture observes the total only after
            /// joining workers and dropping the final cell. The label is not recorded.
            fn drop(&mut self) {
                self.1
                    .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            }
        }

        let drops = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let cell = Arc::new(CompactOnceBox::new());
        std::thread::scope(|scope| {
            for value in 0..8 {
                let cell = Arc::clone(&cell);
                let drops = Arc::clone(&drops);
                scope.spawn(move || cell.set(Counted(value, drops)));
            }
        });
        assert!(cell.get().is_some_and(|value| value.0 < 8));
        drop(cell);
        assert_eq!(drops.load(std::sync::atomic::Ordering::Relaxed), 8);

        let mut slot = CompactOnceBox::new();
        assert!(slot.set(()));
        assert!(!slot.set(()));
        assert_eq!(slot.get(), Some(&()));
        slot.clear();
        assert_eq!(slot.get(), None);
        assert!(slot.set(()));
    }

    /// Construct a power of the native-word base with the requested original limb count.
    ///
    /// For positive limbs, returns 2^((limbs-1)*usize::BITS), whose low limbs are
    /// zero. Zero limbs panics; callers supply small widths so shift arithmetic
    /// and allocation are practical. This feeds local classifiers, not a guarantee
    /// of the backend's eventual operand width: multiplication can trim low zeros.
    /// The helper neither measures allocated capacity nor exercises a kernel.
    fn magnitude_with_backend_limbs(limbs: usize) -> BigUint {
        assert!(limbs > 0);
        BigUint::one() << ((limbs - 1) * usize::BITS as usize)
    }

    /// Pin five local multiplication-classifier outcomes at width and balance boundaries.
    ///
    /// Checks basecase, half-Karatsuba, Karatsuba and Toom-3 tags using original
    /// native-word counts around 32/33 and 256/257. These powers have low zero
    /// limbs, which the locked backend can trim before selecting its actual kernel.
    /// The assertions preserve the local diagnostic rule; they do not multiply,
    /// observe backend dispatch or establish a measured performance crossover.
    #[test]
    fn backend_multiplication_classifier_matches_locked_num_bigint_thresholds() {
        let limbs = magnitude_with_backend_limbs;
        assert_eq!(
            Rational::backend_multiplication_algorithm(&limbs(32), &limbs(400)),
            BackendMultiplicationAlgorithm::Basecase
        );
        assert_eq!(
            Rational::backend_multiplication_algorithm(&limbs(33), &limbs(66)),
            BackendMultiplicationAlgorithm::HalfKaratsuba
        );
        assert_eq!(
            Rational::backend_multiplication_algorithm(&limbs(33), &limbs(65)),
            BackendMultiplicationAlgorithm::Karatsuba
        );
        assert_eq!(
            Rational::backend_multiplication_algorithm(&limbs(256), &limbs(256)),
            BackendMultiplicationAlgorithm::Karatsuba
        );
        assert_eq!(
            Rational::backend_multiplication_algorithm(&limbs(257), &limbs(257)),
            BackendMultiplicationAlgorithm::Toom3
        );
    }

    /// Check the Toom-4 gate separately from exact candidate multiplication.
    ///
    /// Asserts rejection just below the shorter-width threshold, acceptance at it,
    /// and rejection of one imbalanced pair. Then compares the forced candidate
    /// with BigUint multiplication for all pairs in 0..128 and fifteen generated
    /// pairs at widths 257, 1024, 4096, 16384 and 65536, with equal,
    /// one-bit-shorter and three-quarter right widths. Candidate calls bypass the
    /// production gate; these finite comparisons are not a timing crossover or
    /// proof of every interpolation invariant.
    #[test]
    fn rust_native_toom4_matches_backend_products() {
        let threshold = usize::try_from(Rational::TOOM4_MULTIPLICATION_THRESHOLD_BITS).unwrap();
        assert!(!Rational::should_use_toom4_multiplication(
            &(BigUint::one() << (threshold - 2)),
            &(BigUint::one() << (threshold - 2))
        ));
        assert!(Rational::should_use_toom4_multiplication(
            &(BigUint::one() << (threshold - 1)),
            &(BigUint::one() << (threshold - 1))
        ));
        assert!(!Rational::should_use_toom4_multiplication(
            &(BigUint::one() << (threshold + threshold / 2)),
            &(BigUint::one() << (threshold - 1))
        ));

        for left in 0_u32..128 {
            for right in 0_u32..128 {
                let left = BigUint::from(left);
                let right = BigUint::from(right);
                assert_eq!(
                    Rational::multiply_magnitudes_toom4_candidate(&left, &right),
                    &left * &right
                );
            }
        }

        /// Build a positive BigUint of exactly bits bits from a deterministic wrapping state.
        ///
        /// Concatenates ceil(bits/64) state words, masks to the requested width and
        /// forces its high bit. Requires bits > 0 and practical shift/allocation sizes;
        /// zero underflows bits-1 and is outside the caller's corpus. Updates the shared
        /// seed across operands. This test generator does not sample uniformly or
        /// establish coverage of every coefficient/carry pattern.
        fn generated_magnitude(bits: usize, state: &mut u64) -> BigUint {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                *state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                value = (value << 64_usize) + *state;
            }
            let mask = (BigUint::one() << bits) - 1_u8;
            (value & mask) | (BigUint::one() << (bits - 1))
        }

        let mut state = 0xa409_3822_299f_31d0_u64;
        for bits in [257, 1024, 4096, 16_384, 65_536] {
            for shorter_bits in [bits, bits - 1, bits * 3 / 4] {
                let left = generated_magnitude(bits, &mut state);
                let right = generated_magnitude(shorter_bits, &mut state);
                assert_eq!(
                    Rational::multiply_magnitudes_toom4_candidate(&left, &right),
                    &left * &right,
                    "failed for {bits}-by-{shorter_bits}-bit operands"
                );
            }
        }
    }

    /// Check a forced Toom-4 product and exactly one candidate-wrapper event.
    ///
    /// Uses fixed 4097/4096-bit positive operands, compares with BigUint multiplication
    /// inside recording and requires one multiplication-candidate/rust-native-toom4
    /// event. The candidate bypasses production size/balance gates. The assertion
    /// does not count interpolation subproducts or measure speed, memory or crossover.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn rust_native_toom4_candidate_path_is_traced() {
        let left = (BigUint::one() << 4096_usize) + 17_u8;
        let right = (BigUint::one() << 4095_usize) + 19_u8;
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                Rational::multiply_magnitudes_toom4_candidate(&left, &right),
                &left * &right
            );
        });
        assert_eq!(
            crate::dispatch_trace::take_trace().path_count(
                "rational_algorithm",
                "multiplication-candidate",
                "rust-native-toom4"
            ),
            1
        );
    }

    /// Check production Toom-4 selection at the configured width/balance boundary.
    ///
    /// Uses a shorter width at the Toom-4 threshold and a longer width one fifth
    /// larger, excluding the earlier Toom-8 and Toom-6 balance gates.
    /// Compares the complete product with BigUint and requires exactly one
    /// toom4-selection-test/rust-native-toom4 event. This preserves the configured
    /// selection rule; no timings establish that this boundary is a performance
    /// crossover, and other event categories are not asserted absent.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn rust_native_toom4_selected_path_is_traced_at_crossover() {
        let shorter_bits = usize::try_from(Rational::TOOM4_MULTIPLICATION_THRESHOLD_BITS).unwrap();
        let longer_bits = shorter_bits + shorter_bits / 5;
        let left = (BigUint::one() << (longer_bits - 1)) + 17_u8;
        let right = (BigUint::one() << (shorter_bits - 1)) + 19_u8;
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                Rational::multiply_magnitudes("toom4-selection-test", &left, &right),
                &left * &right
            );
        });
        assert_eq!(
            crate::dispatch_trace::take_trace().path_count(
                "rational_algorithm",
                "toom4-selection-test",
                "rust-native-toom4"
            ),
            1
        );
    }

    /// Check the Toom-6 gate separately from exact candidate multiplication.
    ///
    /// Asserts rejection just below the shorter-width threshold, acceptance at it,
    /// and rejection of one imbalanced pair. Then compares the forced candidate
    /// with BigUint multiplication for all pairs in 0..64 and fifteen generated
    /// pairs at widths 257, 1024, 4096, 65536 and 131072, with equal,
    /// one-bit-shorter and five-sixths right widths. Candidate calls bypass the
    /// production gate; these finite comparisons are not a timing crossover or
    /// proof of every interpolation invariant.
    #[test]
    fn rust_native_toom6_matches_backend_products() {
        let threshold = usize::try_from(Rational::TOOM6_MULTIPLICATION_THRESHOLD_BITS).unwrap();
        assert!(!Rational::should_use_toom6_multiplication(
            &(BigUint::one() << (threshold - 2)),
            &(BigUint::one() << (threshold - 2))
        ));
        assert!(Rational::should_use_toom6_multiplication(
            &(BigUint::one() << (threshold - 1)),
            &(BigUint::one() << (threshold - 1))
        ));
        assert!(!Rational::should_use_toom6_multiplication(
            &(BigUint::one() << (threshold + threshold / 5)),
            &(BigUint::one() << (threshold - 1))
        ));

        for left in 0_u32..64 {
            for right in 0_u32..64 {
                let left = BigUint::from(left);
                let right = BigUint::from(right);
                assert_eq!(
                    Rational::multiply_magnitudes_toom6_candidate(&left, &right),
                    &left * &right
                );
            }
        }

        /// Build a positive BigUint of exactly bits bits from a deterministic wrapping state.
        ///
        /// Concatenates ceil(bits/64) state words, masks to the requested width and
        /// forces its high bit. Requires bits > 0 and practical shift/allocation sizes;
        /// zero underflows bits-1 and is outside the caller's corpus. Updates the shared
        /// seed across operands. This test generator does not sample uniformly or
        /// establish coverage of every coefficient/carry pattern.
        fn generated_magnitude(bits: usize, state: &mut u64) -> BigUint {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                *state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                value = (value << 64_usize) + *state;
            }
            let mask = (BigUint::one() << bits) - 1_u8;
            (value & mask) | (BigUint::one() << (bits - 1))
        }

        let mut state = 0x082e_fa98_ec4e_6c89_u64;
        for bits in [257, 1024, 4096, 65_536, 131_072] {
            for shorter_bits in [bits, bits - 1, bits * 5 / 6] {
                let left = generated_magnitude(bits, &mut state);
                let right = generated_magnitude(shorter_bits, &mut state);
                assert_eq!(
                    Rational::multiply_magnitudes_toom6_candidate(&left, &right),
                    &left * &right,
                    "failed for {bits}-by-{shorter_bits}-bit operands"
                );
            }
        }
    }

    /// Check a forced Toom-6 product and exactly one candidate-wrapper event.
    ///
    /// Uses fixed 4097/4096-bit positive operands, compares with BigUint multiplication
    /// inside recording and requires one multiplication-candidate/rust-native-toom6
    /// event. The candidate bypasses production size/balance gates. The assertion
    /// does not count interpolation subproducts or measure speed, memory or crossover.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn rust_native_toom6_candidate_path_is_traced() {
        let left = (BigUint::one() << 4096_usize) + 23_u8;
        let right = (BigUint::one() << 4095_usize) + 29_u8;
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                Rational::multiply_magnitudes_toom6_candidate(&left, &right),
                &left * &right
            );
        });
        assert_eq!(
            crate::dispatch_trace::take_trace().path_count(
                "rational_algorithm",
                "multiplication-candidate",
                "rust-native-toom6"
            ),
            1
        );
    }

    /// Check production Toom-6 selection at the configured width/balance boundary.
    ///
    /// Uses a shorter width at the Toom-6 threshold and a longer width one seventh
    /// larger, excluding the earlier Toom-8 balance gate.
    /// Compares the complete product with BigUint and requires exactly one
    /// toom6-selection-test/rust-native-toom6 event. This preserves the configured
    /// selection rule; no timings establish that this boundary is a performance
    /// crossover, and other event categories are not asserted absent.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn rust_native_toom6_selected_path_is_traced_at_crossover() {
        let shorter_bits = usize::try_from(Rational::TOOM6_MULTIPLICATION_THRESHOLD_BITS).unwrap();
        let longer_bits = shorter_bits + shorter_bits / 7;
        let left = (BigUint::one() << (longer_bits - 1)) + 31_u8;
        let right = (BigUint::one() << (shorter_bits - 1)) + 37_u8;
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                Rational::multiply_magnitudes("toom6-selection-test", &left, &right),
                &left * &right
            );
        });
        assert_eq!(
            crate::dispatch_trace::take_trace().path_count(
                "rational_algorithm",
                "toom6-selection-test",
                "rust-native-toom6"
            ),
            1
        );
    }

    /// Check the Toom-8 gate separately from exact candidate multiplication.
    ///
    /// Asserts rejection just below the shorter-width threshold, acceptance at it,
    /// and rejection of one imbalanced pair. Then compares the forced candidate
    /// with BigUint multiplication for all pairs in 0..32 and fifteen generated
    /// pairs at widths 257, 1024, 4096, 65536 and 131072, with equal,
    /// one-bit-shorter and seven-eighths right widths. Candidate calls bypass the
    /// production gate; these finite comparisons are not a timing crossover or
    /// proof of every interpolation invariant.
    #[test]
    fn rust_native_toom8_matches_backend_products() {
        let threshold = usize::try_from(Rational::TOOM8_MULTIPLICATION_THRESHOLD_BITS).unwrap();
        assert!(!Rational::should_use_toom8_multiplication(
            &(BigUint::one() << (threshold - 2)),
            &(BigUint::one() << (threshold - 2))
        ));
        assert!(Rational::should_use_toom8_multiplication(
            &(BigUint::one() << (threshold - 1)),
            &(BigUint::one() << (threshold - 1))
        ));
        assert!(!Rational::should_use_toom8_multiplication(
            &(BigUint::one() << (threshold + threshold / 7)),
            &(BigUint::one() << (threshold - 1))
        ));

        for left in 0_u32..32 {
            for right in 0_u32..32 {
                let left = BigUint::from(left);
                let right = BigUint::from(right);
                assert_eq!(
                    Rational::multiply_magnitudes_toom8_candidate(&left, &right),
                    &left * &right
                );
            }
        }

        /// Build a positive BigUint of exactly bits bits from a deterministic wrapping state.
        ///
        /// Concatenates ceil(bits/64) state words, masks to the requested width and
        /// forces its high bit. Requires bits > 0 and practical shift/allocation sizes;
        /// zero underflows bits-1 and is outside the caller's corpus. Updates the shared
        /// seed across operands. This test generator does not sample uniformly or
        /// establish coverage of every coefficient/carry pattern.
        fn generated_magnitude(bits: usize, state: &mut u64) -> BigUint {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                *state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                value = (value << 64_usize) + *state;
            }
            let mask = (BigUint::one() << bits) - 1_u8;
            (value & mask) | (BigUint::one() << (bits - 1))
        }

        let mut state = 0x4528_21e6_38d0_1377_u64;
        for bits in [257, 1024, 4096, 65_536, 131_072] {
            for shorter_bits in [bits, bits - 1, bits * 7 / 8] {
                let left = generated_magnitude(bits, &mut state);
                let right = generated_magnitude(shorter_bits, &mut state);
                assert_eq!(
                    Rational::multiply_magnitudes_toom8_candidate(&left, &right),
                    &left * &right,
                    "failed for {bits}-by-{shorter_bits}-bit operands"
                );
            }
        }
    }

    /// Check a forced Toom-8 product and exactly one candidate-wrapper event.
    ///
    /// Uses fixed 4097/4096-bit positive operands, compares with BigUint multiplication
    /// inside recording and requires one multiplication-candidate/rust-native-toom8
    /// event. The candidate bypasses production size/balance gates. The assertion
    /// does not count interpolation subproducts or measure speed, memory or crossover.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn rust_native_toom8_candidate_path_is_traced() {
        let left = (BigUint::one() << 4096_usize) + 41_u8;
        let right = (BigUint::one() << 4095_usize) + 43_u8;
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                Rational::multiply_magnitudes_toom8_candidate(&left, &right),
                &left * &right
            );
        });
        assert_eq!(
            crate::dispatch_trace::take_trace().path_count(
                "rational_algorithm",
                "multiplication-candidate",
                "rust-native-toom8"
            ),
            1
        );
    }

    /// Check production Toom-8 selection at the configured width/balance boundary.
    ///
    /// Uses equal operand widths at the Toom-8 threshold, selecting the first
    /// eligible family in the production dispatch order.
    /// Compares the complete product with BigUint and requires exactly one
    /// toom8-selection-test/rust-native-toom8 event. This preserves the configured
    /// selection rule; no timings establish that this boundary is a performance
    /// crossover, and other event categories are not asserted absent.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn rust_native_toom8_selected_path_is_traced_at_crossover() {
        let bits = usize::try_from(Rational::TOOM8_MULTIPLICATION_THRESHOLD_BITS).unwrap();
        let left = (BigUint::one() << (bits - 1)) + 47_u8;
        let right = (BigUint::one() << (bits - 1)) + 53_u8;
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                Rational::multiply_magnitudes("toom8-selection-test", &left, &right),
                &left * &right
            );
        });
        assert_eq!(
            crate::dispatch_trace::take_trace().path_count(
                "rational_algorithm",
                "toom8-selection-test",
                "rust-native-toom8"
            ),
            1
        );
    }

    /// Compare the forced NTT/CRT candidate with BigUint multiplication on a finite corpus.
    ///
    /// Crosses all pairs in 0..32, then generates nine positive operand pairs at
    /// widths from one through 262144 bits, with the right width one bit shorter
    /// except at the minimum. The exact reference is the integer backend product.
    /// This exercises the candidate directly, not production selector admission,
    /// transform-capacity exhaustion or a timing/memory advantage.
    #[test]
    fn rust_native_ntt_matches_backend_products() {
        for left in 0_u32..32 {
            for right in 0_u32..32 {
                let left = BigUint::from(left);
                let right = BigUint::from(right);
                assert_eq!(
                    Rational::multiply_magnitudes_ntt_candidate(&left, &right),
                    &left * &right
                );
            }
        }

        /// Build a positive BigUint of exactly bits bits from a deterministic wrapping state.
        ///
        /// Concatenates ceil(bits/64) state words, masks to the requested width and
        /// forces its high bit. Requires bits > 0 and practical shift/allocation sizes;
        /// zero underflows bits-1 and is outside the caller's corpus. Updates the shared
        /// seed across operands. This test generator does not sample uniformly or
        /// establish coverage of every coefficient/carry pattern.
        fn generated_magnitude(bits: usize, state: &mut u64) -> BigUint {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                *state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                value = (value << 64_usize) + *state;
            }
            let mask = (BigUint::one() << bits) - 1_u8;
            (value & mask) | (BigUint::one() << (bits - 1))
        }

        let mut state = 0xbe54_66cf_34e9_0c6c_u64;
        for bits in [1, 15, 16, 31, 32, 257, 4096, 65_536, 262_144] {
            let left = generated_magnitude(bits, &mut state);
            let right = generated_magnitude(bits.saturating_sub(1).max(1), &mut state);
            assert_eq!(
                Rational::multiply_magnitudes_ntt_candidate(&left, &right),
                &left * &right,
                "failed for {bits}-bit operands"
            );
        }
    }

    /// Check a forced NTT/CRT product and exactly one candidate-wrapper trace event.
    ///
    /// For fixed 4097/4096-bit operands, asserts equality with BigUint multiplication
    /// inside recording and requires one rational_algorithm/multiplication-candidate/
    /// rust-native-ntt-crt event. The event identifies the wrapper call; the test does
    /// not inventory modular suboperations or establish production selection or cost.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn rust_native_ntt_candidate_path_is_traced() {
        let left = (BigUint::one() << 4096_usize) + 59_u8;
        let right = (BigUint::one() << 4095_usize) + 61_u8;
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                Rational::multiply_magnitudes_ntt_candidate(&left, &right),
                &left * &right
            );
        });
        assert_eq!(
            crate::dispatch_trace::take_trace().path_count(
                "rational_algorithm",
                "multiplication-candidate",
                "rust-native-ntt-crt"
            ),
            1
        );
    }

    /// Pin the two early labels and both normalized width thresholds.
    /// A 128-limb dividend can gain a limb when the divisor is shifted.
    #[test]
    fn backend_division_classifier_matches_locked_num_bigint_thresholds() {
        let limbs = magnitude_with_backend_limbs;
        assert_eq!(
            Rational::backend_division_algorithm(&limbs(2), &limbs(3)),
            BackendDivisionAlgorithm::TrivialOrSmallQuotient
        );
        assert_eq!(
            Rational::backend_division_algorithm(&limbs(10), &BigUint::from(3_u8)),
            BackendDivisionAlgorithm::SingleLimb
        );
        assert_eq!(
            Rational::backend_division_algorithm(&limbs(128), &limbs(64)),
            BackendDivisionAlgorithm::KnuthBasecase
        );
        assert_eq!(
            Rational::backend_division_algorithm(&limbs(129), &limbs(64)),
            BackendDivisionAlgorithm::KnuthBasecase
        );
        assert_eq!(
            Rational::backend_division_algorithm(&limbs(128), &limbs(65)),
            BackendDivisionAlgorithm::KnuthBasecase
        );
        for dividend in [limbs(128) << 1_usize, limbs(129)] {
            assert_eq!(
                Rational::backend_division_algorithm(&dividend, &limbs(65)),
                BackendDivisionAlgorithm::BurnikelZiegler
            );
        }
        let normalized = &limbs(65) << (usize::BITS - 1);
        assert_eq!(
            Rational::backend_division_algorithm(&(limbs(129) - 1_u8), &normalized),
            BackendDivisionAlgorithm::KnuthBasecase
        );
    }

    /// Compare one-shot Barrett candidate quotient/remainder pairs with the integer backend.
    ///
    /// Builds small dividends from 127 positive divisors, seven quotients and six
    /// residue seeds reduced modulo each divisor. Adds 160 deterministic wide pairs
    /// covering five divisor widths, four block-count choices and eight extra-bit
    /// cases. Divisor one exercises candidate fallback. Full pair equality checks
    /// numeric results, but not preparation count, universal correction bounds,
    /// zero-divisor rejection or a performance/resource contract.
    #[test]
    fn block_wise_barrett_matches_backend_div_rem() {
        /// Build a positive BigUint of exactly bits bits from a deterministic wrapping state.
        ///
        /// Concatenates ceil(bits/64) state words, masks to the requested width and
        /// forces its high bit. Requires bits > 0 and practical shift/allocation sizes;
        /// zero underflows bits-1 and is outside the caller's corpus. Updates the shared
        /// seed across operands. This test generator does not sample uniformly or
        /// establish coverage of every coefficient/carry pattern.
        fn generated_magnitude(bits: usize, state: &mut u64) -> BigUint {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                *state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                value = (value << 64_usize) + *state;
            }
            let mask = (BigUint::one() << bits) - 1_u8;
            (value & mask) | (BigUint::one() << (bits - 1))
        }

        use num::Integer as _;
        for divisor in 1_u32..128 {
            let divisor = BigUint::from(divisor);
            for quotient in [0_u32, 1, 2, 7, 31, 127, 1021] {
                for remainder in [0_u32, 1, 3, 17, 63, 126] {
                    let remainder = BigUint::from(remainder) % &divisor;
                    let dividend = &divisor * quotient + remainder;
                    assert_eq!(
                        Rational::div_rem_magnitudes_barrett_candidate(&dividend, &divisor),
                        dividend.div_rem(&divisor)
                    );
                }
            }
        }

        let mut state = 0x243f_6a88_85a3_08d3_u64;
        for divisor_bits in [64, 65, 192, 1024, 4096] {
            for blocks in [1, 2, 3, 8] {
                for case in 0..8 {
                    let divisor = generated_magnitude(divisor_bits, &mut state);
                    let dividend_bits = divisor_bits * blocks + case;
                    let dividend = generated_magnitude(dividend_bits.max(1), &mut state);
                    assert_eq!(
                        Rational::div_rem_magnitudes_barrett_candidate(&dividend, &divisor),
                        dividend.div_rem(&divisor),
                        "failed for {divisor_bits}-bit divisor, {blocks} blocks, case {case}"
                    );
                }
            }
        }
    }

    /// Check ordered batch division results for sixteen dividends sharing a divisor.
    ///
    /// Uses a fixed 1024-bit divisor and constructs each dividend from a large
    /// shifted multiple, a small multiple and remainder index-1. Compares complete
    /// candidate/backend output vectors. The candidate implementation prepares once
    /// per eligible batch, but this fixture does not count preparations, assert
    /// cross-call retention or measure the benefit of reciprocal reuse.
    #[test]
    fn block_wise_barrett_batch_reuses_one_reciprocal() {
        let divisor = (BigUint::one() << 1023_usize) + 0x9e37_79b9_u64;
        let dividends: Vec<_> = (1_u32..=16)
            .map(|index| {
                (&divisor << (usize::try_from(index).unwrap() * 257))
                    + &divisor * index
                    + (index - 1)
            })
            .collect();
        assert_eq!(
            Rational::div_rem_magnitudes_barrett_batch_candidate(&dividends, &divisor),
            Rational::div_rem_magnitudes_backend_batch(&dividends, &divisor)
        );
    }

    /// Require one division-candidate/block-wise-barrett trace label for a wrapper call.
    ///
    /// Uses a 1024-bit divisor and a shifted multiple plus 19 as dividend. The
    /// returned quotient/remainder is deliberately discarded; this fixture checks
    /// the exact event count only. Numeric comparisons live in neighboring fixtures.
    /// The label alone is not evidence of reciprocal preparation or kernel work.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn block_wise_barrett_candidate_path_is_traced() {
        let divisor = (BigUint::one() << 1023_usize) + 17_u8;
        let dividend = (&divisor << 4096_usize) + 19_u8;
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            let _ = Rational::div_rem_magnitudes_barrett_candidate(&dividend, &divisor);
        });
        assert_eq!(
            crate::dispatch_trace::take_trace().path_count(
                "rational_algorithm",
                "division-candidate",
                "block-wise-barrett"
            ),
            1
        );
    }

    /// Pin the inclusive 32-limb crossover and keep the wider fixtures.
    #[test]
    fn backend_radix_classifier_matches_locked_num_bigint_threshold() {
        for limbs in [31, 32, 63, 64, 65] {
            let expected = if limbs < 32 {
                BackendRadixOutputAlgorithm::RepeatedSingleLimbDivision
            } else {
                BackendRadixOutputAlgorithm::DivideAndConquer
            };
            assert_eq!(
                Rational::backend_radix_output_algorithm(&magnitude_with_backend_limbs(limbs)),
                expected,
                "{limbs} limbs"
            );
        }
    }

    /// Compare one 10240-digit decimal integer with the backend's exact parser.
    ///
    /// Repeats a fixed ten-digit block, parses through Rational's product-tree
    /// eligible input path and compares with BigUint::parse_bytes wrapped as an
    /// integer Rational. The separate public rational oracle checks malformed
    /// separators on both sides of the product-tree crossover.
    #[test]
    fn divide_conquer_decimal_parser_matches_backend_reference() {
        let digits = "1234567890".repeat(1024);
        let expected = Rational::from_bigint(BigInt::from(
            BigUint::parse_bytes(digits.as_bytes(), 10).unwrap(),
        ));
        assert_eq!(digits.parse::<Rational>().unwrap(), expected);
    }

    /// Odd splits can need two powers at one depth. Preserve leading zeros
    /// in each right half, keep one entry per length and stay within the
    /// initial reservation even when the two children stop at different depths.
    #[test]
    fn decimal_tree_borrows_distinct_powers_within_reserved_slots() {
        for width in [8192_usize, 8193, 16381, 16383, 16384, 16385, 32769] {
            let digits = format!("1{}1", "0".repeat(width - 2));
            let mut powers = Rational::decimal_tree_powers(width).unwrap();
            let capacity = powers.capacity();
            let expected = BigUint::from(10_u8).pow((width - 1) as u32) + 1_u8;
            let parsed =
                Rational::parse_decimal_magnitude_tree(digits.as_bytes(), &mut powers);
            assert_eq!(parsed.as_ref(), Some(&expected));
            assert_eq!(powers.capacity(), capacity);
            assert!(powers.iter().any(|(key, _)| *key == width.div_ceil(2)));
            for (i, (places, power)) in powers.iter().enumerate() {
                assert!(powers[..i].iter().all(|(key, _)| key != places));
                assert_eq!(*power, BigUint::from(10_u8).pow(*places as u32));
            }
            if width == 8193 {
                assert_eq!(powers.len(), 3);
                for key in [2048, 2049, 4097] {
                    assert!(powers.iter().any(|(places, _)| *places == key));
                }
            }
        }
    }

    /// The word path still accepts arbitrarily long leading zeros. Dense
    /// values switch once from backend parsing to the product tree at 8192.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn decimal_tree_dispatch_keeps_the_word_and_length_boundaries() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        for (text, path) in [
            ("7".repeat(8191), "backend-chunked-multiply-add"),
            ("7".repeat(8192), "divide-conquer-product-tree"),
            (format!("{}7", "0".repeat(8192)), "word-sized-integer"),
        ] {
            let expected = BigUint::parse_bytes(text.as_bytes(), 10).unwrap();
            reset();
            let parsed = with_recording(|| text.parse::<Rational>().unwrap());
            let trace = take_trace();
            assert_eq!(parsed.integer_magnitude(), Some(&expected));
            let word = path == "word-sized-integer";
            assert_eq!(trace.path_count("rational", "parse", "integer"), 1);
            assert_eq!(
                trace.operation_count("rational", "parse"),
                1 + u64::from(word)
            );
            assert_eq!(
                trace.operation_count("rational_algorithm", "radix-to-binary"),
                u64::from(!word)
            );
            if word {
                assert_eq!(trace.path_count("rational", "parse", path), 1);
            } else {
                assert_eq!(
                    trace.path_count("rational_algorithm", "radix-to-binary", path),
                    1
                );
            }
        }
    }

    /// Pin combined retained-fact and multiplication labels for a fixed operation sequence.
    ///
    /// Queries 7/15 twice as non-dyadic, then multiplies two positive 40-limb
    /// integer rationals with nonzero low limbs. The complete recording must contain
    /// one dyadic-learned, three dyadic-hit and one multiplication-wide-dyadic/
    /// backend-karatsuba event. Counts belong to the whole sequence, not solely to
    /// the two explicit queries; the multiplication result is discarded. This checks
    /// local instrumentation and cache scheduling, not an independent product value.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn retained_dyadic_fact_and_backend_algorithm_paths_are_traced() {
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            let non_dyadic = Rational::fraction(7, 15).unwrap();
            assert!(!non_dyadic.is_dyadic());
            assert!(!non_dyadic.is_dyadic());

            let left = Rational::from_bigint(BigInt::from_biguint(
                Plus,
                magnitude_with_backend_limbs(40) + 1_u8,
            ));
            let right = Rational::from_bigint(BigInt::from_biguint(
                Plus,
                magnitude_with_backend_limbs(40) + 3_u8,
            ));
            let _ = &left * &right;
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("rational", "retained-facts", "dyadic-learned"),
            1
        );
        assert_eq!(
            trace.path_count("rational", "retained-facts", "dyadic-hit"),
            3
        );
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "multiplication-wide-dyadic",
                "backend-karatsuba"
            ),
            1
        );
    }

    /// Check exact cancellation and count one single-limb, two Knuth
    /// and one Burnikel–Ziegler numerator reduction in the same scope.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn exact_reduction_traces_backend_divisions() {
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            let single_limb_numerator = magnitude_with_backend_limbs(10) * 3_u8;
            assert_eq!(
                Rational::from_bigint_fraction(
                    BigInt::from(single_limb_numerator),
                    BigUint::from(3_u8),
                )
                .unwrap(),
                Rational::from_bigint(BigInt::from(magnitude_with_backend_limbs(10)))
            );

            let common = magnitude_with_backend_limbs(10) + 1_u8;
            assert_eq!(
                Rational::from_bigint_fraction(
                    BigInt::from(&common * 3_u8),
                    &common * 5_u8,
                )
                .unwrap(),
                Rational::fraction(3, 5).unwrap()
            );

            for width in [64, 65] {
                let wide_common = magnitude_with_backend_limbs(width) + 1_u8;
                let wide_factor = magnitude_with_backend_limbs(width) + 2_u8;
                let reduced = Rational::from_bigint_fraction(
                    BigInt::from(&wide_common * &wide_factor),
                    &wide_common * 3_u8,
                )
                .unwrap();
                // The power of two has an even exponent, so the factor
                // is divisible by three and the entire denominator cancels.
                assert_eq!(reduced.numerator() * 3_u8, wide_factor);
                assert!(reduced.is_integer());
            }
        });
        let trace = crate::dispatch_trace::take_trace();
        let count = |path| trace.path_count("rational_algorithm", "reduction-numerator", path);
        assert_eq!(count("backend-single-limb"), 1);
        assert_eq!(count("backend-knuth-basecase"), 2);
        assert_eq!(count("backend-burnikel-ziegler"), 1);
    }

    /// Both normalized division families leave exactly 17 over the
    /// original denominator. Each fraction emits one remainder label.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn exact_fractional_remainder_traces_backend_division() {
        for (width, label) in [(64, "backend-knuth-basecase"), (65, "backend-burnikel-ziegler")] {
            let denominator = magnitude_with_backend_limbs(width) + 3_u8;
            let numerator = (&denominator << (64 * usize::BITS as usize)) + 17_u8;
            let value = Rational::from_bigint_fraction(BigInt::from(numerator), denominator.clone()).unwrap();
            crate::dispatch_trace::reset();
            crate::dispatch_trace::with_recording(|| {
                let part = value.fract();
                assert!(!part.is_integer());
                assert_eq!(part.numerator(), &BigUint::from(17_u8));
                assert_eq!(part.denominator(), &denominator);
            });
            let trace = crate::dispatch_trace::take_trace();
            assert_eq!(trace.path_count("rational_algorithm", "exact-fractional-remainder", label), 1);
            assert_eq!(trace.operation_count("rational_algorithm", "exact-fractional-remainder"), 1);
        }
    }

    /// Keep the parse round trip and truncated four-place output of
    /// 1/7. Two short integers use repeated division and the 32- and
    /// 64-limb integers each use large-base conversion.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn radix_conversion_paths_are_traced_at_backend_crossover() {
        let large = Rational::from_bigint(BigInt::from_biguint(
            Plus,
            magnitude_with_backend_limbs(32) + 17_u8,
        ));
        let below = magnitude_with_backend_limbs(31) + 17_u8;
        let below_decimal = below.to_string();
        let below = Rational::from_bigint(BigInt::from(below));
        let large_decimal = large.to_string();
        let crossover = magnitude_with_backend_limbs(64) + 17_u8;
        let expected = crossover.to_string();
        let crossover = Rational::from_bigint(BigInt::from(crossover));

        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(Rational::new(17).to_string(), "17");
            assert_eq!(below.to_string(), below_decimal);
            assert_eq!(large.to_string(), large_decimal);
            assert_eq!(crossover.to_string(), expected);
            assert_eq!(large_decimal.parse::<Rational>().unwrap(), large);
            assert_eq!(format!("{:#.4}", Rational::fraction(1, 7).unwrap()), "0.1428");
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "binary-to-radix",
                "backend-repeated-single-limb-division"
            ),
            2
        );
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "binary-to-radix",
                "backend-divide-and-conquer"
            ),
            2
        );
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "radix-to-binary",
                "backend-chunked-multiply-add"
            ),
            1
        );
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "binary-to-radix",
                "rational-repeated-digit-division"
            ),
            1
        );
    }

    /// Classify each printed component. Across the 32-limb crossover a
    /// wide numerator can print as three small integers. Also exercise
    /// the original 64/63-limb case where the denominator stays wide.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn radix_trace_follows_the_printed_fraction_parts() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let wide = magnitude_with_backend_limbs(64);
        let narrow = magnitude_with_backend_limbs(63);
        let short = magnitude_with_backend_limbs(31);
        let whole = BigUint::one() << usize::BITS;
        for (n, d, expected, small, large) in [
            (magnitude_with_backend_limbs(32) + 1_u8, short.clone(), format!("{whole} 1/{short}"), 3, 0),
            (&wide + 1_u8, narrow.clone(), format!("{whole} 1/{narrow}"), 2, 1),
            (&wide * 3_u8 + 1_u8, BigUint::from(3_u8), format!("{wide} 1/3"), 2, 1),
            (BigUint::one(), wide.clone(), format!("1/{wide}"), 1, 1),
        ] {
            let value = Rational::from_bigint_fraction(BigInt::from(n), d).unwrap();
            reset();
            with_recording(|| assert_eq!(value.to_string(), expected));
            let trace = take_trace();
            let count = |path| trace.path_count("rational_algorithm", "binary-to-radix", path);
            assert_eq!(count("mixed-fraction"), 1);
            assert_eq!(count("backend-repeated-single-limb-division"), small);
            assert_eq!(count("backend-divide-and-conquer"), large);
            assert_eq!(trace.operation_count("rational_algorithm", "binary-to-radix"), small + large + 1);
        }
    }

    /// A common 64-limb factor must not enter the output trace. Both signs
    /// print the reduced components of 3/2. Alternate output records one
    /// long-division event even when zero digits are requested.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn radix_trace_uses_canonical_parts_before_and_after_warming() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let factor = magnitude_with_backend_limbs(64) + 7_u8;
        for (sign, prefix) in [(Plus, "+"), (Minus, "-")] {
            let value = Rational::from_parts_raw_unreduced(sign, &factor * 3_u8, &factor * 2_u8);
            for _ in 0..2 {
                reset();
                with_recording(|| {
                    assert_eq!(format!("{value:+}"), format!("{prefix}1 1/2"));
                    assert_eq!(format!("{value:+#.0}"), format!("{prefix}1."));
                    assert_eq!(format!("{value:+#.4}"), format!("{prefix}1.5"));
                });
                let trace = take_trace();
                let count = |path| trace.path_count("rational_algorithm", "binary-to-radix", path);
                assert_eq!(count("mixed-fraction"), 1);
                assert_eq!(count("backend-repeated-single-limb-division"), 3);
                assert_eq!(count("backend-divide-and-conquer"), 0);
                assert_eq!(count("rational-repeated-digit-division"), 2);
                assert_eq!(trace.operation_count("rational_algorithm", "binary-to-radix"), 6);
            }
        }
    }

    /// Require integer parsing and one product-tree event for a long digit-only input.
    ///
    /// Parses 10240 digits formed by repeating a fixed block, asserts an integer
    /// result and requires exactly one radix-to-binary/divide-conquer-product-tree
    /// event. It does not compare the parsed integer's full value; the neighboring
    /// backend-reference fixture covers a separate long decimal. Malformed grammar,
    /// resource exhaustion and timing are outside this assertion.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn divide_conquer_radix_input_path_is_traced() {
        let digits = "3141592653".repeat(1024);
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            let parsed = digits.parse::<Rational>().unwrap();
            assert!(parsed.is_integer());
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "radix-to-binary",
                "divide-conquer-product-tree"
            ),
            1
        );
    }

    /// Compare the native binary GCD with an independent remainder-based Euclidean loop.
    ///
    /// Covers directed zero/identity/quotient boundaries, all pairs in 0..64,
    /// every pair of trailing-zero positions in a u128 with and without a high bit,
    /// and 20000 deterministic wide pairs. Exact equality includes gcd(0,0)=0.
    /// The reference uses native remainder rather than the production binary kernel;
    /// this finite corpus does not enumerate every native operand or measure cost.
    #[test]
    fn binary_word_gcd_matches_euclidean_reference() {
        /// Return the exact u128 GCD by Euclidean remainders, including zero for two zeros.
        ///
        /// Each nonzero divisor becomes the next left operand and the smaller remainder
        /// becomes the next divisor. No multiplication or growing intermediate is used.
        /// This test oracle deliberately avoids the production binary GCD routine.
        fn reference(mut left: u128, mut right: u128) -> u128 {
            while right != 0 {
                (left, right) = (right, left % right);
            }
            left
        }

        let wide_divisor = (1_u128 << 100) + 151;
        let low_high_limb_divisor = (1_u128 << 64) + u128::from(u64::MAX);
        let near_quotient_five_limit = u128::MAX / 5 - 151;
        let edge_cases = [
            (0, 0),
            (0, 1),
            (1, 0),
            (1, 1),
            (2, 4),
            (u128::MAX, u128::MAX - 1),
            (u128::MAX, u128::from(u64::MAX - 58)),
            (u128::from(u64::MAX - 58), u128::MAX),
            (1_u128 << 127, 1_u128 << 126),
            ((1_u128 << 127) + (1_u128 << 63), 1_u128 << 64),
            (wide_divisor + 77, wide_divisor),
            (2 * wide_divisor + 77, wide_divisor),
            (3 * wide_divisor + 77, wide_divisor),
            (4 * wide_divisor + 77, wide_divisor),
            (5 * wide_divisor + 77, wide_divisor),
            (6 * wide_divisor + 77, wide_divisor),
            (8 * wide_divisor + 77, wide_divisor),
            (17 * wide_divisor + 77, wide_divisor),
            (5 * low_high_limb_divisor + 77, low_high_limb_divisor),
            (9 * low_high_limb_divisor + 77, low_high_limb_divisor),
            (
                5 * near_quotient_five_limit + 77,
                near_quotient_five_limit,
            ),
        ];
        for (left, right) in edge_cases {
            assert_eq!(Rational::gcd_word(left, right), reference(left, right));
        }
        for left in 0..64 {
            for right in 0..64 {
                assert_eq!(Rational::gcd_word(left, right), reference(left, right));
            }
        }

        // Exercise every trailing-zero count on both sides of the 64-bit
        // boundary, including the power-of-two shortcut and mixed high/low
        // limbs. Uniform random inputs almost never reach these cases.
        for left_shift in 0..128 {
            for right_shift in 0..128 {
                let left = 1_u128 << left_shift;
                let right = 1_u128 << right_shift;
                assert_eq!(Rational::gcd_word(left, right), reference(left, right));
                let left = left | (1_u128 << 127);
                let right = right | (1_u128 << 127);
                assert_eq!(Rational::gcd_word(left, right), reference(left, right));
            }
        }

        let mut left = 0x243f_6a88_85a3_08d3_1319_8a2e_0370_7344_u128;
        let mut right = 0xa409_3822_299f_31d0_082e_fa98_ec4e_6c89_u128;
        for _ in 0..20_000 {
            left ^= left << 13;
            left ^= left >> 17;
            left ^= left << 43;
            right ^= right << 29;
            right ^= right >> 31;
            right ^= right << 37;
            assert_eq!(Rational::gcd_word(left, right), reference(left, right));
        }
    }

    /// Check both four- and eight-limb GCD tiers against exact values and backend GCD.
    ///
    /// Includes zero and maximal-width cases, all 512 shift positions in both operand
    /// orders, equal odd parts with common shifts, 20000 generated four-limb pairs,
    /// and directed 257/384/511/512-bit inputs. Equality cases explicitly check
    /// restoration of common whole-limb and intra-limb powers of two. One 513-bit
    /// input must decline the eight-limb tier with None. Despite the name, much of
    /// the corpus exercises 256-bit storage; decline is width ineligibility, not
    /// resource exhaustion or a claim that the mathematical GCD is unavailable.
    #[test]
    fn fixed_512_gcd_matches_biguint_reference() {
        let max_512 = (BigUint::one() << 512_usize) - BigUint::one();
        for (left, right) in [
            (BigUint::zero(), BigUint::zero()),
            (BigUint::zero(), max_512.clone()),
            (max_512.clone(), BigUint::zero()),
            (max_512.clone(), &max_512 - BigUint::one()),
            (BigUint::one() << 511_usize, &max_512 >> 1_usize),
            (
                (BigUint::one() << 384_usize) + BigUint::one(),
                (BigUint::one() << 256_usize) - BigUint::one(),
            ),
        ] {
            assert_eq!(
                Rational::gcd_fixed::<8>(&left, &right),
                Some(num::Integer::gcd(&left, &right)),
            );
        }
        for shift in 0..512_usize {
            let left = BigUint::one() << shift;
            let right = (BigUint::one() << 511_usize)
                | (BigUint::one() << (511 - shift));
            let expected = Some(num::Integer::gcd(&left, &right));
            assert_eq!(Rational::gcd_fixed::<8>(&left, &right), expected);
            assert_eq!(Rational::gcd_fixed::<8>(&right, &left), expected);
        }
        // Equal odd parts stay in the array path and must restore both whole
        // limbs and intra-limb bits without losing the most significant bit.
        for shift in 0..256_usize {
            let equal = ((BigUint::one() << 256_usize) + BigUint::from(21_u8)) << shift;
            assert_eq!(Rational::gcd_fixed::<8>(&equal, &equal), Some(equal));
        }
        for shift in 0..128_usize {
            let equal = ((BigUint::one() << 128_usize) + BigUint::from(21_u8)) << shift;
            assert_eq!(Rational::gcd_fixed::<4>(&equal, &equal), Some(equal));
        }
        let equal_256 = ((BigUint::one() << 200_usize) + BigUint::from(21_u8)) << 37_usize;
        assert_eq!(
            Rational::gcd_fixed::<4>(&equal_256, &equal_256),
            Some(equal_256.clone())
        );
        let equal_512 = ((BigUint::one() << 450_usize) + BigUint::from(35_u8)) << 17_usize;
        assert_eq!(
            Rational::gcd_fixed::<8>(&equal_512, &equal_512),
            Some(equal_512.clone())
        );

        let mut state = [
            0x243f_6a88_85a3_08d3_u64,
            0x1319_8a2e_0370_7344_u64,
            0xa409_3822_299f_31d0_u64,
            0x082e_fa98_ec4e_6c89_u64,
        ];
        let next = |state: &mut [u64; 4]| {
            let result = state[0].wrapping_add(state[3]);
            let temporary = state[1] << 17;
            state[2] ^= state[0];
            state[3] ^= state[1];
            state[1] ^= state[2];
            state[0] ^= state[3];
            state[2] ^= temporary;
            state[3] = state[3].rotate_left(45);
            result
        };
        for index in 0..20_000_u32 {
            let mut left_words = [0_u32; 8];
            let mut right_words = [0_u32; 8];
            for word in &mut left_words[..6] {
                *word = next(&mut state) as u32;
            }
            for word in &mut right_words[..6] {
                *word = next(&mut state) as u32;
            }
            left_words[4] |= 1;
            right_words[4] |= 1;
            let common_shift = index % 64;
            let left = BigUint::from_slice(&left_words) << common_shift;
            let right = BigUint::from_slice(&right_words) << common_shift;
            assert_eq!(
                Rational::gcd_fixed::<4>(&left, &right),
                Some(num::Integer::gcd(&left, &right))
            );
        }
        for bits in [257_usize, 384, 511, 512] {
            let left = (BigUint::one() << (bits - 1))
                + (BigUint::one() << (bits / 2))
                + BigUint::from(15_u8);
            let right = (BigUint::one() << (bits - 2))
                + (BigUint::one() << (bits / 3))
                + BigUint::from(21_u8);
            assert_eq!(
                Rational::gcd_fixed::<8>(&left, &right),
                Some(num::Integer::gcd(&left, &right)),
                "failed for {bits}-bit fixed GCD operands"
            );
        }
        assert_eq!(
            Rational::gcd_fixed::<8>(
                &((BigUint::one() << 512_usize) + BigUint::one()),
                &((BigUint::one() << 511_usize) + BigUint::one()),
            ),
            None
        );
    }

    /// A word factor can alias either operand. A proper divisor needs
    /// independent digits. Verify both outcomes and the zero shortcuts
    /// without changing the measured GCD schedule.
    #[test]
    fn gcd_borrows_dividing_words_and_zero_identities() {
        use std::borrow::Cow;
        let factor = (BigUint::one() << 124_usize) + BigUint::one();
        let multiple = &factor * 3_u8;
        let wide = &factor << 80_usize;
        let zero = BigUint::ZERO;
        #[cfg(feature = "dispatch-trace")]
        crate::dispatch_trace::reset();
        #[cfg(feature = "dispatch-trace")]
        let scope = crate::dispatch_trace::recording_scope();
        for (left, right, expected) in [
            (&factor, &multiple, &factor),
            (&multiple, &factor, &factor),
            (&factor, &factor, &factor),
            (&zero, &wide, &wide),
            (&wide, &zero, &wide),
            (&zero, &zero, &zero),
        ] {
            let gcd = Rational::gcd_magnitudes(left, right);
            assert!(matches!(gcd, Cow::Borrowed(value) if std::ptr::eq(value, expected)));
        }
        let other = &factor * 5_u8;
        assert!(matches!(Rational::gcd_magnitudes(&multiple, &other), Cow::Owned(value) if value == factor));
        #[cfg(feature = "dispatch-trace")]
        {
            drop(scope);
            let trace = crate::dispatch_trace::take_trace();
            assert_eq!(trace.path_count("rational_algorithm", "gcd", "binary-word"), 7);
            assert_eq!(trace.rational.gcds, 7);
            assert_eq!(trace.rational.peak_operand_bits, wide.bits());
        }
    }

    /// Check three exact wide-GCD identities using constructed common factors.
    ///
    /// A balanced pair has coprime multipliers 17 and 19, a wide/word pair contains
    /// 15 exactly, and a zero operand must return the wide counterpart. These
    /// explicit expectations check returned values, without asserting which wide
    /// algorithm ran or exercising both operand orders for every case.
    #[test]
    fn wide_magnitude_gcd_handles_balanced_and_wide_word_operands() {
        let common = (BigUint::one() << 192_usize) + BigUint::one();
        assert_eq!(
            *Rational::gcd_magnitudes(&(&common * 17_u8), &(&common * 19_u8)),
            common
        );

        let word = BigUint::from(15_u8);
        let wide = ((BigUint::one() << 260_usize) + BigUint::from(2_u8)) * &word;
        assert_eq!(*Rational::gcd_magnitudes(&wide, &word), word);
        assert_eq!(
            *Rational::gcd_magnitudes(&BigUint::ZERO, &wide),
            wide
        );
    }

    /// Check exact values across the mixed-width rational-operation GCD entry point.
    ///
    /// Exercises native words, wide/word pairs in both orders, zero, one, equal wide
    /// values and native/wide powers of two. Three further pairs compare with
    /// BigUint GCD across fixed and wider sizes. These fixtures cover value and
    /// shortcut semantics; a separate trace test pins selected labels. No budget,
    /// cancellation or universal dispatch-coverage contract is established here.
    #[test]
    fn rational_operation_gcd_dispatch_handles_mixed_width_and_zero_operands() {
        let left_word = BigUint::from((1_u128 << 127) + (1_u128 << 63));
        let right_word = BigUint::from(1_u128 << 64);
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&left_word, &right_word),
            BigUint::from(1_u128 << 63)
        );

        let word = BigUint::from(15_u8);
        let wide = ((BigUint::one() << 260_usize) + BigUint::from(2_u8)) * &word;
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&wide, &word),
            word
        );
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&word, &wide),
            word
        );
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&BigUint::ZERO, &wide),
            wide
        );
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&wide, &BigUint::ZERO),
            wide
        );

        let one = BigUint::one();
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&one, &wide),
            one
        );
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&wide, &one),
            one
        );
        let word_power_of_two = BigUint::from(8_u8);
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&word_power_of_two, &wide),
            BigUint::from(2_u8)
        );
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&wide, &word_power_of_two),
            BigUint::from(2_u8)
        );
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&wide, &wide),
            wide
        );
        let wide_power_of_two = BigUint::one() << 300_usize;
        let wide_even = (BigUint::one() << 400_usize) + BigUint::from(12_u8);
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(
                &wide_power_of_two,
                &wide_even,
            ),
            BigUint::from(4_u8)
        );
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(
                &wide_even,
                &wide_power_of_two,
            ),
            BigUint::from(4_u8)
        );

        let other = ((BigUint::one() << 259_usize) + BigUint::from(7_u8)) * 21_u8;
        let fixed_left = ((BigUint::one() << 190_usize) + BigUint::from(13_u8)) * 15_u8;
        let fixed_right = ((BigUint::one() << 189_usize) + BigUint::from(11_u8)) * 21_u8;
        let backend_left = ((BigUint::one() << 600_usize) + BigUint::from(13_u8)) * 15_u8;
        let backend_right = ((BigUint::one() << 599_usize) + BigUint::from(11_u8)) * 21_u8;
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&fixed_left, &fixed_right),
            num::Integer::gcd(&fixed_left, &fixed_right)
        );
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&wide, &other),
            num::Integer::gcd(&wide, &other)
        );
        assert_eq!(
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&backend_left, &backend_right),
            num::Integer::gcd(&backend_left, &backend_right)
        );
    }

    /// Check integer content of reduced numerator magnitudes despite different signs and scales.
    ///
    /// Uses a shared odd factor C=2^192+1 in -15C/8 and 21C/32; the expected integer
    /// content is 3C. Pairing zero with the second value must return 21C. Denominators
    /// and signs are deliberately irrelevant to these expectations. The fixture
    /// does not inspect cache state, lazy canonicalization or retained provenance.
    #[test]
    fn numerator_magnitude_gcd_ignores_signs_and_denominators() {
        let common = (BigUint::one() << 192_usize) + BigUint::one();
        let left = -Rational::from_unsigned_integer(&common * 15_u8) / Rational::from(8_u8);
        let right = Rational::from_unsigned_integer(&common * 21_u8) / Rational::from(32_u8);

        assert_eq!(
            left.numerator_magnitude_gcd(&right),
            Rational::from_unsigned_integer(&common * 3_u8)
        );
        assert_eq!(
            Rational::zero().numerator_magnitude_gcd(&right),
            Rational::from_unsigned_integer(&common * 21_u8)
        );
    }

    /// Check unsigned numerator values, equality and nondyadic decline for one dyadic pair.
    ///
    /// For C=2^192+1, compares 9C/32 with 3C/8 and then negates the first operand;
    /// expected numerator magnitudes are 3C and 21C. Equality returns Some(zero),
    /// while a 1/3 operand returns None. The nonzero numerators in this fixture are
    /// already odd, so it does not force nontrivial binary-factor cancellation or
    /// exercise shift-capacity failure.
    #[test]
    fn dyadic_difference_numerator_query_is_reduced_and_unsigned() {
        let wide = (BigUint::one() << 192_usize) + BigUint::one();
        let left = Rational::from_unsigned_integer(&wide * 9_u8) / Rational::from(32_u8);
        let right = Rational::from_unsigned_integer(&wide * 3_u8) / Rational::from(8_u8);
        assert_eq!(
            left.dyadic_difference_numerator_magnitude(&right),
            Some(Rational::from_unsigned_integer(&wide * 3_u8))
        );
        assert_eq!(
            (-&left).dyadic_difference_numerator_magnitude(&right),
            Some(Rational::from_unsigned_integer(&wide * 21_u8))
        );
        assert_eq!(
            left.dyadic_difference_numerator_magnitude(&left),
            Some(Rational::zero())
        );
        assert_eq!(
            left.dyadic_difference_numerator_magnitude(&Rational::fraction(1, 3).unwrap()),
            None
        );
    }

    /// Require one event for each of eight mixed-width GCD routes in a fixed sequence.
    ///
    /// The calls target binary-word, identity-wide, power-of-two-wide, equal-wide,
    /// euclidean-wide-word, binary-fixed-256, binary-fixed-512 and lehmer-leading-limb.
    /// Each named rational_algorithm/gcd path must appear exactly once. Results are
    /// discarded; neighboring value tests provide numeric expectations. The fixture
    /// does not assert absence of every other event or count internal reduction steps.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn rational_operation_gcd_trace_reports_selected_algorithm() {
        let word = BigUint::from(15_u8);
        let wide = ((BigUint::one() << 260_usize) + BigUint::from(2_u8)) * &word;
        let power = BigUint::one() << 300_usize;
        let other = ((BigUint::one() << 259_usize) + BigUint::from(7_u8)) * 21_u8;
        let fixed_left = ((BigUint::one() << 190_usize) + BigUint::from(13_u8)) * 15_u8;
        let fixed_right = ((BigUint::one() << 189_usize) + BigUint::from(11_u8)) * 21_u8;
        let backend_left = ((BigUint::one() << 600_usize) + BigUint::from(13_u8)) * 15_u8;
        let backend_right = ((BigUint::one() << 599_usize) + BigUint::from(11_u8)) * 21_u8;

        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&word, &word);
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&BigUint::one(), &wide);
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&power, &wide);
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&wide, &wide);
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&word, &wide);
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&fixed_left, &fixed_right);
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&wide, &other);
            Rational::gcd_magnitudes_with_mixed_width_fast_path(&backend_left, &backend_right);
        });
        let trace = crate::dispatch_trace::take_trace();
        for path in [
            "binary-word",
            "identity-wide",
            "power-of-two-wide",
            "equal-wide",
            "euclidean-wide-word",
            "binary-fixed-256",
            "binary-fixed-512",
            "lehmer-leading-limb",
        ] {
            assert_eq!(trace.path_count("rational_algorithm", "gcd", path), 1);
        }
    }

    /// Check the head certificate against constructed Euclidean identities.
    /// At exact multiples and either adjacent integer the discarded bits can
    /// decide the quotient. Full remainders must still respect both bounds.
    #[test]
    fn gcd_head_quotient_boundaries() {
        let limit = 64 * usize::BITS as usize;
        for bits in [limit, limit + 1, 2 * limit + 5, 262_144] {
            let divisor = (BigUint::one() << (bits - 1)) + 37_u8;
            let half = &divisor >> 1_usize;
            for q in [1_u64, 2, 17, 1 << 62, (1 << 62) + 1, u64::MAX] {
                let multiple = &divisor * q;
                for r in [BigUint::ZERO, BigUint::one(), half.clone(), &divisor - 1_u8] {
                    let dividend = &multiple + &r;
                    let head = Rational::gcd_head_quotient(&dividend, &divisor);
                    if bits <= limit || q == u64::MAX || r.is_zero() {
                        assert_eq!(head, None);
                    } else if r == half {
                        // Half the divisor contributes exactly 2^62 to A-qB.
                        assert_eq!(head, (q <= 1 << 62).then_some(q));
                    }
                    if let Some(certified) = head {
                        assert_eq!(certified, q);
                    }
                    assert_eq!(Rational::gcd_remainder(&dividend, &divisor), r);
                }
            }
        }
    }

    /// Compare general wide GCD results with the backend on balanced and unbalanced inputs.
    ///
    /// Generates 168 pairs across seven base widths from 192 through 4096 bits,
    /// with small injected common factors, then six initially unbalanced divisions
    /// whose remainder re-enters a nearer-width state. Exact results must match
    /// BigUint GCD. The name does not guarantee that every call selects a Lehmer
    /// batch; this fixture does not record dispatch or benchmark the transition.
    #[test]
    fn lehmer_magnitude_gcd_matches_backend_reference() {
        /// Generate a positive exact-width magnitude while advancing a shared deterministic seed.
        ///
        /// Concatenates wrapping 64-bit states, masks to bits and sets the highest bit.
        /// Requires bits > 0 and practical allocation/shift sizes. Repeated calls advance
        /// the caller's seed; the finite corpus is reproducible, not a uniform sampling
        /// or exhaustive quotient-distribution guarantee.
        fn generated_magnitude(bits: usize, state: &mut u64) -> BigUint {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                *state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                value = (value << 64_usize) + *state;
            }
            let mask = (BigUint::one() << bits) - 1_u8;
            (value & mask) | (BigUint::one() << (bits - 1))
        }

        let mut state = 0x243f_6a88_85a3_08d3_u64;
        for bits in [192, 193, 256, 1024, 1031, 2048, 4096] {
            for case in 0..24 {
                let common = BigUint::from((case % 7) + 1);
                let left = generated_magnitude(bits, &mut state) * &common;
                let right = generated_magnitude(bits - case % 2, &mut state) * &common;
                assert_eq!(
                    *Rational::gcd_magnitudes(&left, &right),
                    num::Integer::gcd(&left, &right),
                    "failed for {bits}-bit case {case}"
                );
            }
        }

        for bits in [191, 192, 256, 512, 1024, 4096] {
            let first = generated_magnitude(bits, &mut state);
            let second = generated_magnitude(bits - 1, &mut state);
            let (divisor, remainder) = if first > second {
                (first, second)
            } else {
                (second, first)
            };
            let dividend =
                &divisor * (BigUint::one() << usize::try_from(divisor.bits()).unwrap())
                    + &remainder;
            assert!(dividend.bits().abs_diff(divisor.bits()) > 1);
            assert_eq!(
                *Rational::gcd_magnitudes(&dividend, &divisor),
                num::Integer::gcd(&dividend, &divisor),
                "failed after an initially unbalanced {bits}-bit state"
            );
        }
    }

    /// Check accepted leading-word matrices and their application to perturbed full magnitudes.
    ///
    /// Pins one exact matrix and several declines, then checks consecutive Fibonacci
    /// pairs below 2^62, requiring more than seventy accepted batches. Also submits
    /// 256 deterministic pairs and one boundary pair without requiring their
    /// acceptance. Accepted matrices must have determinant magnitude one, bounded
    /// coefficients and progressing leading rows; applying them to wider values
    /// with differing low parts must preserve backend GCD. None remains a permitted
    /// batch decline, not failure of the enclosing exact GCD algorithm.
    #[test]
    fn lehmer_batches_preserve_gcd_at_leading_word_boundaries() {
        use crate::verified::lehmer::matrix;

        /// Validate one admitted leading-word matrix, returning false when selection declines.
        ///
        /// Requires 0 <= smaller <= larger < 2^62. On Some, checks determinant +/-1,
        /// u64-bounded coefficient magnitudes and nonnegative rows below the leading
        /// larger input. Then appends unequal low parts to the two operands, requires
        /// full-magnitude application to progress and compares their before/after GCDs.
        /// The latter rows are consumed as absolute magnitudes; the reference does not
        /// assume the discarded low limbs follow exactly the leading pair's quotients.
        fn check_pair(larger: u64, smaller: u64) -> bool {
            let Some(coefficients @ [a, b, c, d]) = matrix(larger.into(), smaller.into()) else {
                return false;
            };
            let determinant = BigInt::from(a) * d - BigInt::from(b) * c;
            assert_eq!(determinant.magnitude(), &BigUint::one());
            assert!(coefficients.iter().all(|value| value.unsigned_abs() <= u128::from(u64::MAX)));
            for (left, right) in [(a, b), (c, d)] {
                let row = BigInt::from(left) * larger + BigInt::from(right) * smaller;
                assert!(row >= BigInt::ZERO && row < BigInt::from(larger));
            }

            // Discarded low limbs need not follow the leading pair's exact
            // quotients. The signed matrix must still preserve the full GCD.
            let wide_larger = (BigUint::from(larger) << 256_usize) + 17_u8;
            let wide_smaller = (BigUint::from(smaller) << 256_usize) + 3_u8;
            let (first, second) =
                Rational::apply_lehmer_gcd_matrix(&wide_larger, &wide_smaller, coefficients)
                    .expect("the transformed magnitudes must fit below the larger input");
            assert_eq!(
                num::Integer::gcd(&first, &second),
                num::Integer::gcd(&wide_larger, &wide_smaller)
            );
            true
        }

        /// Exclusive 2^62 input bound for the signed leading-word matrix fixture.
        ///
        /// Keeps generated and Fibonacci inputs inside the selector's declared domain;
        /// this is a leading-window restriction, not a limit on complete BigUint GCD inputs.
        const LIMIT: u64 = 1 << 62;
        assert_eq!(matrix(55, 34), Some([-1, 2, 2, -3]));
        assert_eq!(matrix(13, 8), None);
        for (larger, smaller) in [(0, 0), (1, 0), (1, 1), (LIMIT - 1, 1), (LIMIT - 1, LIMIT - 1)] {
            assert_eq!(matrix(larger.into(), smaller.into()), None);
        }

        // Consecutive Fibonacci values exercise long runs of quotient one.
        let (mut smaller, mut larger) = (1, 2);
        let mut accepted = 0;
        while larger < LIMIT {
            accepted += usize::from(check_pair(larger, smaller));
            (smaller, larger) = (larger, smaller + larger);
        }
        assert!(accepted > 70);

        let mut state = 0x1319_8a2e_0370_7344_u64;
        for _ in 0..256 {
            state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            let larger = (state & (LIMIT - 1)) | (LIMIT >> 1);
            state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            check_pair(larger, state % larger);
        }
        check_pair(LIMIT - 1, (LIMIT - 1) * 3 / 5);
    }

    /// Check row coefficient magnitudes and sign agreement at native coefficient limits.
    ///
    /// Crosses five signed values from -u64::MAX through zero to u64::MAX, requiring
    /// both magnitudes and the is_negative equality flag. Zero counts as nonnegative
    /// for this flag. Four oversized i128 values must decline in either position.
    /// This checks coefficient admission alone, not matrix determinant or progress.
    #[test]
    fn lehmer_row_coefficients_handle_signed_word_boundaries() {
        use crate::verified::lehmer::row_coefficients;

        let word_max = i128::from(u64::MAX);
        for left in [-word_max, -1, 0, 1, word_max] {
            for right in [-word_max, -1, 0, 1, word_max] {
                assert_eq!(
                    row_coefficients(left, right),
                    Some((
                        u64::try_from(left.unsigned_abs()).unwrap(),
                        u64::try_from(right.unsigned_abs()).unwrap(),
                        left.is_negative() == right.is_negative(),
                    ))
                );
            }
        }
        for oversized in [i128::MIN, -word_max - 1, word_max + 1, i128::MAX] {
            assert_eq!(row_coefficients(oversized, 0), None);
            assert_eq!(row_coefficients(0, oversized), None);
        }
    }

    /// Compare unsigned row evaluation with signed BigInt arithmetic for 625 small matrices.
    ///
    /// Uses one fixed wide input pair and all four-coefficient combinations from
    /// -3, -1, 0, 1 and 3. Exact Option equality checks absolute row values and strict
    /// progress, while two extreme coefficient cases must decline. Arbitrary tested
    /// matrices need not be unimodular, so successful local application here does not
    /// imply GCD preservation. Coefficient admission is tested separately from the
    /// signed reference's value/progress calculation.
    #[test]
    fn unsigned_lehmer_matrix_application_matches_signed_magnitudes() {
        /// Evaluate both signed matrix rows, take magnitudes and require each below larger.
        ///
        /// Uses unrestricted BigInt coefficient arithmetic and returns None when either
        /// absolute row fails strict progress. Does not validate coefficient width,
        /// input order or unimodularity. The comparison corpus supplies small coefficients
        /// for equivalence with the native-coefficient implementation; oversized cases
        /// are checked separately. Wide products and clones allocate without a budget.
        fn signed_reference(
            larger: &BigUint,
            smaller: &BigUint,
            [a, b, c, d]: [i128; 4],
        ) -> Option<(BigUint, BigUint)> {
            let larger_signed = BigInt::from(larger.clone());
            let smaller_signed = BigInt::from(smaller.clone());
            let first = (&larger_signed * a + &smaller_signed * b)
                .magnitude()
                .clone();
            let second = (larger_signed * c + smaller_signed * d)
                .magnitude()
                .clone();
            if &first >= larger || &second >= larger {
                return None;
            }
            Some((first, second))
        }

        let larger = (BigUint::one() << 320_usize) + (BigUint::one() << 127_usize) + 17_u8;
        let smaller = (BigUint::one() << 319_usize) + (BigUint::one() << 191_usize) + 29_u8;
        for a in [-3_i128, -1, 0, 1, 3] {
            for b in [-3_i128, -1, 0, 1, 3] {
                for c in [-3_i128, -1, 0, 1, 3] {
                    for d in [-3_i128, -1, 0, 1, 3] {
                        let matrix = [a, b, c, d];
                        assert_eq!(
                            Rational::apply_lehmer_gcd_matrix(&larger, &smaller, matrix),
                            signed_reference(&larger, &smaller, matrix),
                            "matrix={matrix:?}"
                        );
                    }
                }
            }
        }
        for oversized in [i128::MIN, i128::MAX] {
            assert_eq!(
                Rational::apply_lehmer_gcd_matrix(
                    &larger,
                    &smaller,
                    [oversized, -oversized.saturating_abs(), 1, -1]
                ),
                None
            );
        }
    }

    /// Check exact reconstruction, determinant and the half-GCD difference-width stop rule.
    ///
    /// Four deterministic balanced pairs at 1024, 1025, 2048 and 4096 bits must
    /// produce a reduction. The nonnegative matrix must reconstruct both original
    /// inputs from the returned pair and have determinant one; backend GCD must
    /// also agree. Both remainders must remain wider than the half-width target,
    /// while their absolute difference meets it. This is not a requirement to halve
    /// each remainder, nor a universal recursion/resource proof.
    #[test]
    fn recursive_half_gcd_preserves_matrix_and_stop_invariants() {
        /// Build one positive exact-width magnitude from a by-value deterministic seed.
        ///
        /// Concatenates wrapping 64-bit states, masks to bits and forces the high bit.
        /// Requires positive, practically allocatable bit widths. The caller's seed is
        /// not mutated, so each supplied width/seed pair reproduces its own fixture;
        /// this is not a random or exhaustive family of balanced operands.
        fn generated_magnitude(bits: usize, mut state: u64) -> BigUint {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                value = (value << 64_usize) + state;
            }
            let mask = (BigUint::one() << bits) - 1_u8;
            (value & mask) | (BigUint::one() << (bits - 1))
        }

        for bits in [1024, 1025, 2048, 4096] {
            let left = generated_magnitude(bits, 0x243f_6a88_85a3_08d3);
            let right = generated_magnitude(bits, 0xa409_3822_299f_31d0);
            let reduction = Rational::half_gcd_reduce(&left, &right)
                .unwrap_or_else(|| panic!("half-GCD failed for {bits}-bit operands"));
            let matrix = &reduction.matrix;
            assert_eq!(
                &matrix.u00 * &reduction.left + &matrix.u01 * &reduction.right,
                left
            );
            assert_eq!(
                &matrix.u10 * &reduction.left + &matrix.u11 * &reduction.right,
                right
            );
            assert_eq!(
                &matrix.u00 * &matrix.u11 - &matrix.u01 * &matrix.u10,
                BigUint::one()
            );
            let stop_bits = left.bits().max(right.bits()) / 2 + 1;
            assert!(reduction.left.bits().min(reduction.right.bits()) > stop_bits);
            assert!(
                Rational::magnitude_difference_bits(&reduction.left, &reduction.right)
                    <= stop_bits,
                "{bits}-bit reduction stopped at {} difference bits with [{}, {}]-bit remainders (target {stop_bits})",
                Rational::magnitude_difference_bits(&reduction.left, &reduction.right),
                reduction.left.bits(),
                reduction.right.bits()
            );
            assert_eq!(
                num::Integer::gcd(&reduction.left, &reduction.right),
                num::Integer::gcd(&left, &right)
            );
        }
    }

    /// Compare candidate-enabled and candidate-disabled exact GCD on three wide pairs.
    ///
    /// Uses deterministic balanced operands at 16384, 16391 and 32768 bits.
    /// Both results must agree, but the entry points share lower reduction machinery;
    /// this comparison alone is not an independent GCD oracle or evidence that
    /// recursion ran in every call. It supplies no timing or resource assertion.
    #[test]
    fn half_gcd_candidate_matches_lehmer_baseline() {
        /// Construct a reproducible positive BigUint of exactly bits bits from a local seed.
        ///
        /// Concatenates wrapping state words, masks excess high bits and sets bit bits-1.
        /// Requires bits > 0 and feasible allocation. State is passed by value and reset
        /// per call; differing seeded operands exercise this candidate comparison without
        /// promising exhaustive balance, common-factor or recursion coverage.
        fn generated_magnitude(bits: usize, mut state: u64) -> BigUint {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                value = (value << 64_usize) + state;
            }
            let mask = (BigUint::one() << bits) - 1_u8;
            (value & mask) | (BigUint::one() << (bits - 1))
        }

        for (bits, seed) in [(16_384, 1_u64), (16_391, 2), (32_768, 3)] {
            let left = generated_magnitude(bits, 0x243f_6a88_85a3_08d3 ^ seed);
            let right = generated_magnitude(bits, 0xa409_3822_299f_31d0 ^ seed);
            assert_eq!(
                Rational::gcd_magnitudes_half_gcd_candidate(&left, &right),
                Rational::gcd_magnitudes_lehmer_baseline(&left, &right),
                "failed for {bits}-bit operands"
            );
        }
    }

    /// Compare one threshold-sized candidate GCD with its baseline and require a recursive label.
    ///
    /// Builds two deterministic positive magnitudes using the configured half-GCD
    /// threshold, computes the baseline before recording, then requires value equality
    /// and exactly one rational_algorithm/gcd/recursive-half-gcd event. The label
    /// records the selected overall route, not the number of recursive calls or
    /// successful reductions. No speedup or bounded-work claim follows.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn recursive_half_gcd_path_is_traced() {
        let bits = usize::try_from(Rational::HALF_GCD_THRESHOLD_BITS).unwrap();
        let generated_magnitude = |mut state: u64| {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                value = (value << 64_usize) + state;
            }
            value | (BigUint::one() << (bits - 1))
        };
        let left = generated_magnitude(0x243f_6a88_85a3_08d3);
        let right = generated_magnitude(0xa409_3822_299f_31d0);
        let expected = Rational::gcd_magnitudes_lehmer_baseline(&left, &right);

        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                Rational::gcd_magnitudes_half_gcd_candidate(&left, &right),
                expected
            );
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "gcd",
                "recursive-half-gcd"
            ),
            1
        );
    }

    /// Pin Euclidean and Lehmer route labels on four coprime Fibonacci-derived inputs.
    ///
    /// Tests pairs below and above the configured Lehmer threshold, then creates
    /// an initially unbalanced dividend from each pair without changing its GCD.
    /// Every result must be one. Separate recording scopes require one Euclidean
    /// label in each lower case and one Lehmer label in each higher case. The
    /// expectation follows coprimality and remainder invariance; event counts do
    /// not measure the number of Euclidean steps or selected Lehmer batches.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn lehmer_magnitude_gcd_path_is_traced() {
        /// Return consecutive positive Fibonacci values once the larger reaches a requested bit width.
        ///
        /// Starts at (1,1), repeatedly adds, and returns (current,previous). The pair
        /// has GCD one, with current at least as large as previous; requests through one
        /// bit return (1,1). The loop allocates growing integers without a resource cap,
        /// so this helper is restricted in practice to the fixture's modest thresholds.
        fn fibonacci_pair_at_least(bits: u64) -> (BigUint, BigUint) {
            let (mut previous, mut current) = (BigUint::one(), BigUint::one());
            while current.bits() < bits {
                (previous, current) = (current.clone(), previous + current);
            }
            (current, previous)
        }

        let (below, below_previous) =
            fibonacci_pair_at_least(Rational::LEHMER_GCD_THRESHOLD_BITS - 1);
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                *Rational::gcd_magnitudes(&below, &below_previous),
                BigUint::one()
            );
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "gcd",
                "euclidean-wide-remainder"
            ),
            1
        );

        let dividend =
            &below * (BigUint::one() << usize::try_from(below.bits()).unwrap()) + &below_previous;
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                *Rational::gcd_magnitudes(&dividend, &below),
                BigUint::one()
            );
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "gcd",
                "euclidean-wide-remainder"
            ),
            1
        );

        let (current, previous) =
            fibonacci_pair_at_least(Rational::LEHMER_GCD_THRESHOLD_BITS + 128);
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                *Rational::gcd_magnitudes(&current, &previous),
                BigUint::one()
            );
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "gcd",
                "lehmer-leading-limb"
            ),
            1
        );

        let dividend = &current
            * (BigUint::one() << usize::try_from(current.bits()).unwrap())
            + &previous;
        assert!(dividend.bits().abs_diff(current.bits()) > 1);
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                *Rational::gcd_magnitudes(&dividend, &current),
                BigUint::one()
            );
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "gcd",
                "lehmer-leading-limb"
            ),
            1
        );
    }

    /// Check fixed-array and slice clearing against the same explicit integer tuple.
    ///
    /// For 3/8, -5/12 and zero, the positive denominator LCM is 24, yielding
    /// 9, -10 and zero in the original order. Each entry point must match that
    /// expectation. This checks one shared scale and sign/zero preservation, not
    /// primitive-content removal, cache behavior or arbitrary input coverage.
    #[test]
    fn clear_common_denominator_preserves_one_positive_shared_scale() {
        let values = [
            Rational::fraction(3, 8).unwrap(),
            Rational::fraction(-5, 12).unwrap(),
            Rational::zero(),
        ];
        assert_eq!(
            Rational::clear_common_denominator([&values[0], &values[1], &values[2]]),
            [Rational::new(9), Rational::new(-10), Rational::zero()]
        );
        assert_eq!(
            Rational::clear_common_denominator_slice(&[&values[0], &values[1], &values[2],])
                .collect::<Vec<_>>(),
            vec![Rational::new(9), Rational::new(-10), Rational::zero()]
        );
    }

    /// The unseen fifths must already contribute to the shared scale
    /// when the caller consumes just the leading half.
    #[test]
    fn clear_common_denominator_slice_scales_prefix_by_entire_slice() {
        let values = [
            Rational::fraction(-1, 2).unwrap(),
            Rational::fraction(2, 5).unwrap(),
        ];
        let refs = values.each_ref();
        let mut iter = Rational::clear_common_denominator_slice(&refs);
        assert_eq!(iter.len(), 2);
        assert_eq!(iter.next(), Some(Rational::new(-5)));
        assert_eq!(iter.len(), 1);
        assert_eq!(iter.next(), Some(Rational::new(4)));
        assert_eq!(iter.len(), 0);
    }

    /// An empty denominator set has no first element. It must yield
    /// nothing without entering the nonempty LCM routine.
    #[test]
    fn clear_common_denominator_slice_preserves_empty_input() {
        let mut iter = Rational::clear_common_denominator_slice(&[]);
        assert_eq!(iter.len(), 0);
        assert_eq!(iter.next(), None);
    }

    /// Check positively scaled primitive integer tuples while preserving component signs.
    ///
    /// The main tuple 2/3, -4/3, zero must become 1, -2, zero. Additional assertions
    /// cover an all-zero array, a sole negative entry becoming -1 in its original
    /// slot, and an empty array. These exact outputs distinguish content removal
    /// from denominator clearing and from forcing a positive first nonzero entry;
    /// no representation or trace state is asserted.
    #[test]
    fn primitive_integer_ratio_clears_denominators_and_content() {
        let values = [
            Rational::fraction(2, 3).unwrap(),
            Rational::fraction(-4, 3).unwrap(),
            Rational::zero(),
        ];
        assert_eq!(
            Rational::primitive_integer_ratio([&values[0], &values[1], &values[2]]),
            [Rational::one(), Rational::new(-2), Rational::zero()]
        );
        assert_eq!(
            Rational::primitive_integer_ratio([&Rational::zero(), &Rational::zero()]),
            [Rational::zero(), Rational::zero()]
        );
        assert_eq!(
            Rational::primitive_integer_ratio([
                &Rational::zero(),
                &Rational::fraction(-42, 5).unwrap(),
                &Rational::zero(),
            ]),
            [Rational::zero(), Rational::new(-1), Rational::zero()]
        );
        assert!(Rational::primitive_integer_ratio([]).is_empty());
    }

    /// Check explicit primitive BigInt vectors for shared and differing rational denominators.
    ///
    /// Requires 2/3, -4/3, zero to yield 1, -2, zero, and 3/10, 9/14 to yield 7, 15.
    /// An empty slice must remain empty. These literal expectations check scale,
    /// content and sign semantics directly; this fixture does not call the Rational
    /// output adapter as its reference or cover all-zero/nontrivial lazy inputs.
    #[test]
    fn primitive_bigint_ratio_matches_rational_components() {
        let values = [
            Rational::fraction(2, 3).unwrap(),
            Rational::fraction(-4, 3).unwrap(),
            Rational::zero(),
        ];
        assert_eq!(
            Rational::primitive_bigint_ratio(&[&values[0], &values[1], &values[2]]),
            vec![BigInt::one(), BigInt::from(-2), BigInt::ZERO]
        );
        assert_eq!(
            Rational::primitive_bigint_ratio(&[
                &Rational::fraction(3, 10).unwrap(),
                &Rational::fraction(9, 14).unwrap(),
            ]),
            vec![BigInt::from(7), BigInt::from(15)]
        );
        assert!(Rational::primitive_bigint_ratio(&[]).is_empty());
    }

    /// Check exact integer division success and selected admission failures.
    ///
    /// Directed cases cover a negative quotient, zero dividend, nondivisibility,
    /// a fractional dividend and a zero divisor. A bounded signed grid constructs
    /// products of known quotient/divisor pairs and requires the exact quotient.
    /// None is an input/divisibility decline, not an undecided value or exhaustion.
    /// Fractional divisors and arbitrary-width inputs are not exercised here.
    #[test]
    fn checked_exact_integer_quotient_requires_divisible_integers() {
        assert_eq!(
            Rational::new(-84).checked_exact_integer_quotient(&Rational::new(7)),
            Some(Rational::new(-12))
        );
        assert_eq!(
            Rational::zero().checked_exact_integer_quotient(&Rational::new(-3)),
            Some(Rational::zero())
        );
        assert_eq!(
            Rational::new(5).checked_exact_integer_quotient(&Rational::new(2)),
            None
        );
        assert_eq!(
            Rational::fraction(6, 5)
                .unwrap()
                .checked_exact_integer_quotient(&Rational::new(3)),
            None
        );
        assert_eq!(
            Rational::new(6).checked_exact_integer_quotient(&Rational::zero()),
            None
        );
        for quotient in -32_i64..=32 {
            for divisor in (-32_i64..=32).filter(|divisor| *divisor != 0) {
                assert_eq!(
                    Rational::new(quotient * divisor)
                        .checked_exact_integer_quotient(&Rational::new(divisor)),
                    Some(Rational::new(quotient))
                );
            }
        }
    }

    /// Compare `(left*right-subtract_left*subtract_right)/divisor` with bounded integer arithmetic.
    ///
    /// Enumerates four signed factors in -3..=3 and nonzero divisors in -8..=8;
    /// remainder zero decides Some versus None, and native division supplies the
    /// value. Also rejects a fractional operand despite a cancelling zero numerator,
    /// and zero divisor despite cancellation. Two wide common-factor identities
    /// check positive and negative division. The native oracle cannot overflow on
    /// this grid; it is not a universal input-size or dispatch assertion.
    #[test]
    fn checked_exact_integer_cross_difference_quotient_matches_small_integers() {
        for left in -3_i64..=3 {
            for right in -3_i64..=3 {
                for subtract_left in -3_i64..=3 {
                    for subtract_right in -3_i64..=3 {
                        for divisor in (-8_i64..=8).filter(|divisor| *divisor != 0) {
                            let numerator = left * right - subtract_left * subtract_right;
                            let expected = (numerator % divisor == 0)
                                .then(|| Rational::new(numerator / divisor));
                            assert_eq!(
                                Rational::new(left)
                                    .checked_exact_integer_cross_difference_quotient(
                                        &Rational::new(right),
                                        &Rational::new(subtract_left),
                                        &Rational::new(subtract_right),
                                        &Rational::new(divisor),
                                    ),
                                expected
                            );
                        }
                    }
                }
            }
        }
        assert_eq!(
            Rational::fraction(1, 2)
                .unwrap()
                .checked_exact_integer_cross_difference_quotient(
                    &Rational::new(2),
                    &Rational::new(1),
                    &Rational::new(1),
                    &Rational::new(1),
                ),
            None
        );
        assert_eq!(
            Rational::new(1).checked_exact_integer_cross_difference_quotient(
                &Rational::new(1),
                &Rational::new(1),
                &Rational::new(1),
                &Rational::zero(),
            ),
            None
        );
        let wide =
            Rational::from_unsigned_integer((BigUint::one() << 191_usize) + BigUint::from(17_u8));
        assert_eq!(
            wide.checked_exact_integer_cross_difference_quotient(
                &Rational::new(7),
                &wide,
                &Rational::new(4),
                &Rational::new(3),
            ),
            Some(wide.clone())
        );
        assert_eq!(
            wide.checked_exact_integer_cross_difference_quotient(
                &Rational::new(7),
                &wide,
                &Rational::new(4),
                &Rational::minus_one(),
            ),
            Some(-(&wide * Rational::new(3)))
        );
    }

    /// Compare `left-subtractand*scale` with exact expectations across a signed small grid.
    ///
    /// All three native values range over -8..=8. Fractional left/subtractand cases
    /// must decline even when multiplying a fractional subtractand would produce
    /// an integer. A wide-value identity and i64::MIN scale check additional sign
    /// and magnitude handling, using Rational arithmetic for those expectations.
    /// No cancellation/resource limit or exact trace count is exercised.
    #[test]
    fn checked_exact_integer_scaled_difference_matches_small_integers() {
        for left in -8_i64..=8 {
            for subtractand in -8_i64..=8 {
                for scale in -8_i64..=8 {
                    assert_eq!(
                        Rational::new(left)
                            .checked_exact_integer_scaled_difference(
                                &Rational::new(subtractand),
                                scale,
                            ),
                        Some(Rational::new(left - subtractand * scale))
                    );
                }
            }
        }
        assert_eq!(
            Rational::fraction(1, 2)
                .unwrap()
                .checked_exact_integer_scaled_difference(&Rational::new(2), 3),
            None
        );
        assert_eq!(
            Rational::new(2).checked_exact_integer_scaled_difference(
                &Rational::fraction(1, 3).unwrap(),
                3,
            ),
            None
        );
        let wide =
            Rational::from_unsigned_integer((BigUint::one() << 191_usize) + BigUint::from(17_u8));
        assert_eq!(
            wide.checked_exact_integer_scaled_difference(&wide, -3),
            Some(&wide * Rational::new(4))
        );
        assert_eq!(
            Rational::new(1)
                .checked_exact_integer_scaled_difference(&Rational::new(2), i64::MIN),
            Some(&Rational::new(1) - &(&Rational::new(2) * Rational::new(i64::MIN)))
        );
    }

    /// Compare owned/borrowed iterator products with sequential exact multiplication.
    ///
    /// Checks empty-product identity and eleven lengths through 777, including
    /// 511/512/513 around the reducer's chunk boundary. A 256-factor Wallis product
    /// also matches a sequential fold. Finally, a zero-containing owned iterator
    /// must return zero after all five producer visits, preserving producer effects.
    /// The references share Rational multiplication; values alone do not prove a
    /// balanced schedule, cost improvement or retained-storage identity.
    #[test]
    fn iterator_products_balance_exact_factors_and_preserve_semantics() {
        let empty: Vec<Rational> = Vec::new();
        assert_eq!(empty.clone().into_iter().product::<Rational>(), Rational::one());
        assert_eq!(empty.iter().product::<Rational>(), Rational::one());

        for count in [1_usize, 2, 3, 8, 31, 128, 257, 511, 512, 513, 777] {
            let factors: Vec<Rational> = (0..count)
                .map(|index| {
                    let magnitude = i64::try_from(index % 29 + 1).unwrap();
                    let numerator = if index % 3 == 0 {
                        -magnitude
                    } else {
                        magnitude
                    };
                    Rational::fraction(numerator, u64::try_from(index % 17 + 1).unwrap()).unwrap()
                })
                .collect();
            let expected = factors
                .iter()
                .fold(Rational::one(), |product, factor| &product * factor);
            assert_eq!(
                factors.clone().into_iter().product::<Rational>(),
                expected,
                "owned product with {count} factors"
            );
            assert_eq!(
                factors.iter().product::<Rational>(),
                expected,
                "borrowed product with {count} factors"
            );
        }

        let wallis: Vec<Rational> = (1_i64..=256)
            .map(|index| {
                let square4 = 4 * index * index;
                Rational::fraction(square4, u64::try_from(square4 - 1).unwrap()).unwrap()
            })
            .collect();
        let sequential = wallis
            .iter()
            .fold(Rational::one(), |product, factor| &product * factor);
        assert_eq!(wallis.iter().product::<Rational>(), sequential);

        let visits = std::cell::Cell::new(0);
        let with_zero = (0_i64..5).map(|index| {
            visits.set(visits.get() + 1);
            if index == 1 {
                Rational::zero()
            } else {
                Rational::new(index + 2)
            }
        });
        assert_eq!(with_zero.product::<Rational>(), Rational::zero());
        assert_eq!(visits.get(), 5, "product must consume the whole iterator");
    }

    /// Check four exact multiplication values involving binary64, general fractions and decimals.
    ///
    /// The scaled binary64 input is compared with a literal exact fraction; 35/22
    /// times 121/14 must be 55/4, and products involving parsed 1.6 and 1.5 have
    /// explicit expectations. Those short decimals currently use the reduced word
    /// parser path. Equality against reduced references checks values, not raw-part
    /// coprimality or the order of cancellation, and does not force lazy operands.
    #[test]
    fn word_multiplication_cross_cancellation_stays_reduced() {
        let dyadic = Rational::try_from(0.123_456_789_f64).unwrap();
        let scaled = &dyadic * Rational::new(10);
        assert_eq!(
            scaled,
            Rational::from_bigint_fraction(
                BigInt::from(44_479_995_914_940_635_u64),
                BigUint::from(36_028_797_018_963_968_u64),
            )
            .unwrap()
        );

        let left = Rational::fraction(35, 22).unwrap();
        let right = Rational::fraction(121, 14).unwrap();
        assert_eq!(&left * right, Rational::fraction(55, 4).unwrap());

        // These short decimals take the reduced word-parser path. They check
        // multiplication after decimal conversion, not mandatory lazy storage;
        // the assertions below do not inspect cache or representation state.
        let decimal: Rational = "1.6".parse().unwrap();
        assert_eq!(Rational::fraction(5, 4).unwrap() * decimal, Rational::new(2));
        let odd_common_factor: Rational = "1.5".parse().unwrap();
        assert_eq!(
            Rational::fraction(5, 4).unwrap() * odd_common_factor,
            Rational::fraction(15, 8).unwrap()
        );
    }

    /// Check wide dyadic/general products against explicit exact fractions.
    ///
    /// Covers both operand orders, a sign reversal, dyadic exponent cancellation
    /// and a wide odd denominator. One private raw operand deliberately retains a
    /// common factor without the internal-unreduced marker; its passing value is
    /// not a general admission guarantee for unmarked unreduced storage. The fixture
    /// checks results, not cancellation-before-multiplication order, temporary size
    /// or raw output coprimality; those require separate evidence.
    #[test]
    fn wide_dyadic_multiplication_cross_cancels_before_products() {
        let dyadic = Rational::from_bigint_fraction(
            BigInt::from(35_u8),
            BigUint::one() << 180_usize,
        )
        .unwrap();
        let general = Rational::from_bigint_fraction(
            BigInt::from(11_u8) << 150_usize,
            BigUint::from(21_u8),
        )
        .unwrap();
        let expected = Rational::from_bigint_fraction(
            BigInt::from(55_u8),
            BigUint::from(3_u8) << 30_usize,
        )
        .unwrap();
        assert_eq!(&dyadic * &general, expected);
        assert_eq!(&general * &dyadic, expected);
        assert_eq!((-&dyadic) * &general, -&expected);

        let unreduced_general = Rational::from_parts_raw(
            Plus,
            (BigUint::from(11_u8) << 150_usize) * BigUint::from(3_u8),
            BigUint::from(63_u8),
        );
        assert_eq!(&dyadic * unreduced_general, expected);

        let left = Rational::from_bigint_fraction(
            BigInt::from(3_u8),
            BigUint::one() << 200_usize,
        )
        .unwrap();
        let right = Rational::from_bigint_fraction(
            BigInt::from(5_u8) << 140_usize,
            BigUint::one() << 220_usize,
        )
        .unwrap();
        let expected = Rational::from_bigint_fraction(
            BigInt::from(15_u8),
            BigUint::one() << 280_usize,
        )
        .unwrap();
        assert_eq!(left * right, expected);

        let dyadic = Rational::from_bigint_fraction(
            BigInt::from(1_u8),
            BigUint::one() << 120_usize,
        )
        .unwrap();
        let odd_denominator = (BigUint::one() << 20_usize) + BigUint::one();
        let general = Rational::from_bigint_fraction(
            BigInt::from(1_u8),
            odd_denominator.clone(),
        )
        .unwrap();
        let expected = Rational::from_bigint_fraction(
            BigInt::from(1_u8),
            odd_denominator << 120_usize,
        )
        .unwrap();
        assert_eq!(dyadic * general, expected);
    }

    /// Check a signed dyadic product whose denominator exceeds the native-word tier.
    ///
    /// Imports the exact binary64 value of 1.0e-12, asserts a native-sized numerator
    /// and a squared denominator wider than 128 bits, then multiplies by its negative.
    /// The reference independently multiplies stored BigUint parts and constructs
    /// the negative fraction. This tests exact binary input, not the decimal ratio
    /// 1/10^12, and does not assert which multiplication path was taken.
    #[test]
    fn wide_dyadic_word_numerator_product_matches_biguint_reference() {
        let tiny = Rational::try_from(1.0e-12_f64).unwrap();
        assert!(tiny.denominator.bits() * 2 > u64::from(u128::BITS));
        assert!(tiny.numerator.to_u128().is_some());
        let negative = -tiny.clone();
        let product = &tiny * &negative;
        let expected = Rational::from_bigint_fraction(
            -BigInt::from_biguint(Plus, &tiny.numerator * &tiny.numerator),
            &tiny.denominator * &tiny.denominator,
        )
        .unwrap();
        assert_eq!(product, expected);
    }

    /// Check accepted exact binary64 views by rational reimport over a deterministic bit corpus.
    ///
    /// Generates 20000 bit patterns, skips nonfinite values, and checks every Some
    /// result by exact Rational reimport. Requires more than 19000 recoveries while
    /// permitting other finite inputs to decline. Equality is of rational values,
    /// not float bit patterns, so this does not test signed-zero preservation or
    /// individually require every representable input to succeed.
    #[test]
    fn exact_dyadic_f64_view_round_trips_finite_binary64_values() {
        let mut state = 0xbb67_ae85_84ca_a73b_u64;
        let mut recovered_count = 0_u32;
        for _ in 0..20_000 {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let value = f64::from_bits(state);
            if !value.is_finite() {
                continue;
            }
            let rational = Rational::try_from(value).unwrap();
            if let Some(recovered) = rational.dyadic_to_f64_exact() {
                assert_eq!(Rational::try_from(recovered).unwrap(), rational);
                recovered_count += 1;
            }
        }
        assert!(recovered_count > 19_000);
    }

    /// Compare direct binary64 decoding with canonical Rational-to-word admission.
    ///
    /// For 20000 deterministic bit patterns, both paths must either decline or
    /// return identical sign, numerator magnitude and denominator shift. Nonfinite
    /// inputs have no canonical reference; finite values can also exceed the native
    /// numerator tier. This is representation-envelope agreement between two paths,
    /// not an independent real-value oracle or a guarantee that all floats fit.
    #[test]
    fn direct_binary64_words_match_canonical_rational_words() {
        let mut state = 0x3c6e_f372_fe94_f82b_u64;
        for _ in 0..20_000 {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let value = f64::from_bits(state);
            let direct = Rational::exact_dyadic_f64_word(value);
            let canonical = value
                .is_finite()
                .then(|| Rational::try_from(value).unwrap())
                .and_then(|value| Rational::known_dyadic_word(&value));
            match (direct, canonical) {
                (Some(direct), Some(canonical)) => {
                    assert_eq!(direct.sign, canonical.sign, "value={value:?}");
                    assert_eq!(direct.magnitude, canonical.magnitude, "value={value:?}");
                    assert_eq!(
                        direct.denominator_shift, canonical.denominator_shift,
                        "value={value:?}"
                    );
                }
                (None, None) => {}
                (direct, canonical) => {
                    panic!("binary64 word envelope differs for {value:?}: direct={direct:?} canonical={canonical:?}")
                }
            }
        }
    }

    /// Compare admitted native two-product sums with their six-limb exact counterparts.
    ///
    /// Generates 20000 signed carrier rows and polarities. Every stack result must
    /// succeed; each native success must narrow from that result with equal sign,
    /// magnitude and exponent. Requires more than 10000 native successes and more
    /// than 100 declines, but does not prove each decline unavoidable. The reference
    /// shares aggregate arithmetic authority; no independent fraction oracle or
    /// performance/resource measurement is supplied by this fixture.
    #[test]
    fn native_word_product_sums_match_stack_accumulation() {
        /// Advance the deterministic 64-bit xorshift state used by this carrier corpus.
        ///
        /// Mutates and returns the state using shifts 13, 7 and 17. Fixed seeds make
        /// failures reproducible; this is not a cryptographic source or a guarantee of
        /// uniform or exhaustive coverage of carrier states.
        fn next(state: &mut u64) -> u64 {
            *state ^= *state << 13;
            *state ^= *state >> 7;
            *state ^= *state << 17;
            *state
        }

        /// Generate a sign-consistent raw dyadic word with exponent below 32.
        ///
        /// Produces zero-magnitude NoSign entries, ordinary positive/negative magnitudes
        /// up to 2^56, and a rare negative near-u128-maximum branch. Zero can keep a
        /// nonzero exponent and nonzero words are not normalized. These bounds keep
        /// the two aligned products within the six-limb reference while allowing the
        /// native accumulator to decline. State consumption depends on the chosen branch.
        fn word(state: &mut u64) -> DyadicWord {
            let control = next(state);
            let sign = match control & 15 {
                0 => NoSign,
                value if value & 1 == 0 => Plus,
                _ => Minus,
            };
            let magnitude = if sign == NoSign {
                0
            } else if control & 31 == 1 {
                u128::MAX - u128::from(next(state) & 255)
            } else {
                u128::from(next(state) & ((1_u64 << 56) - 1)) + 1
            };
            DyadicWord {
                sign,
                magnitude,
                denominator_shift: next(state) % 32,
            }
        }

        let mut state = 0xa54f_f53a_5f1d_36f1_u64;
        let mut admitted = 0_u32;
        let mut deferred = 0_u32;
        for _ in 0..20_000 {
            let left = [word(&mut state), word(&mut state)];
            let right = [word(&mut state), word(&mut state)];
            let positive_terms = [next(&mut state) & 1 == 0, next(&mut state) & 1 == 0];
            let stack = Rational::product_sum_dyadic_words(left, right, positive_terms)
                .expect("the 384-bit reference carrier covers the generated products");
            match Rational::product_sum2_dyadic_words_word(left, right, positive_terms) {
                Some(native) => {
                    let reference = Rational::dyadic_stack_sum_word(stack)
                        .expect("a native result must fit the reference word envelope");
                    assert_eq!(native.sign, reference.sign);
                    assert_eq!(native.magnitude, reference.magnitude);
                    assert_eq!(native.denominator_shift, reference.denominator_shift);
                    admitted += 1;
                }
                None => deferred += 1,
            }
        }
        assert!(admitted > 10_000, "only {admitted} native sums admitted");
        assert!(deferred > 100, "only {deferred} wide sums deferred");
    }

    /// Check selected exact-view declines and the least positive/negative subnormal values.
    ///
    /// Rejects 1/3, 2^54+1 and 2^-1075, while 2^54+4 must convert exactly.
    /// The two signed values of magnitude 2^-1074 must have the expected float bits;
    /// the positive value's enclosure must be a singleton at those bits. These are
    /// directed representability witnesses, not complete overflow, sign or midpoint
    /// coverage; separate fixtures exercise finite-enclosure overflow boundaries.
    #[test]
    fn exact_dyadic_f64_view_rejects_unrepresentable_values() {
        let too_precise = Rational::new((1_i64 << 54) + 1);
        let exactly_representable = Rational::new((1_i64 << 54) + 4);
        let non_dyadic = Rational::fraction(1, 3).unwrap();
        let too_small = Rational::from_bigint_fraction(
            BigInt::from(1_u8),
            BigUint::from(1_u8) << 1075,
        )
        .unwrap();
        let least_subnormal = Rational::from_bigint_fraction(
            BigInt::from(1_u8),
            BigUint::from(1_u8) << 1074,
        )
        .unwrap();
        let negative_least_subnormal = -least_subnormal.clone();

        assert_eq!(non_dyadic.dyadic_to_f64_exact(), None);
        assert_eq!(too_precise.dyadic_to_f64_exact(), None);
        assert_eq!(
            exactly_representable.dyadic_to_f64_exact(),
            Some((1_u64 << 54) as f64 + 4.0),
        );
        assert_eq!(
            least_subnormal.dyadic_to_f64_exact().map(f64::to_bits),
            Some(1),
        );
        assert_eq!(
            negative_least_subnormal
                .dyadic_to_f64_exact()
                .map(f64::to_bits),
            Some((1_u64 << 63) | 1),
        );
        assert_eq!(
            least_subnormal.to_f64_enclosure().map(|bounds| bounds.map(f64::to_bits)),
            Some([1, 1]),
        );
        assert_eq!(too_small.dyadic_to_f64_exact(), None);
    }

    /// Bracket both signs of every subnormal binade, including half a unit
    /// and carry into the first normal. Moving one bit far below the midpoint
    /// must still distinguish strict rounding from ties to even.
    #[test]
    fn subnormal_dyadic_cells_keep_sticky_bits_and_signed_bounds() {
        for bits in 0..=52 {
            let floor = (1_u64 << bits) - 1;
            for extra in [2_u32, 64, 65, 128, 4097] {
                let middle = BigInt::from(2 * floor + 1) << (extra - 1);
                for delta in [-1_i32, 0, 1] {
                    let up = delta > 0 || (delta == 0 && floor % 2 == 1);
                    let magnitude = Rational::from_bigint_fraction(
                        &middle + delta,
                        BigUint::one() << (1074 + extra),
                    )
                    .unwrap();
                    for negative in [false, true] {
                        let value = if negative { -magnitude.clone() } else { magnitude.clone() };
                        let sign = u64::from(negative) << 63;
                        let nearest = sign | (floor + u64::from(up));
                        let mut bounds = [sign | floor, sign | (floor + 1)];
                        if negative {
                            bounds.reverse();
                        }
                        assert_eq!(value.to_f64_lossy().map(f64::to_bits), Some(nearest));
                        assert_eq!(value.dyadic_to_f64_exact(), None);
                        assert_eq!(value.to_f64_enclosure().unwrap().map(f64::to_bits), bounds);
                        assert_f64_enclosure_contains(&value);
                        assert!(!value.has_exact_f64_view());
                    }
                }
            }
        }
    }

    /// Check finite binary64 enclosure admission around both signs of the largest finite value.
    ///
    /// Constructs the exact maximum 2^1024-2^971, nine nearby offsets and seven
    /// rational scales, giving 126 signed cases. Independent GMP rationals decide
    /// whether magnitude exceeds the maximum: those cases must decline; all other
    /// listed cases must return finite endpoints enclosing the exact value. This
    /// checks admission and containment, not nearest rounding or minimal width.
    #[test]
    fn f64_enclosure_stays_finite_at_both_overflow_boundaries() {
        use rug::{Integer, Rational as GmpRational, integer::Order};

        let max_integer = (BigUint::one() << 1024_usize) - (BigUint::one() << 971_usize);
        let gmp_max = GmpRational::from((Integer::from(1) << 1024_usize)
            - (Integer::from(1) << 971_usize));
        let mut checked = 0;
        for shift in [0_usize, 1, 11, 64, 129, 1074, 4096] {
            let center = BigInt::from(&max_integer << shift);
            let ulp = BigInt::one() << (971 + shift);
            let offsets = [
                BigInt::zero(), BigInt::one(), -BigInt::one(),
                &ulp >> 2_usize, -(&ulp >> 2_usize), &ulp >> 1_usize, -(&ulp >> 1_usize),
                ulp.clone(), -ulp,
            ];
            for offset in offsets {
                let numerator = &center + offset;
                let gmp_magnitude = GmpRational::from((
                    Integer::from_digits(&numerator.magnitude().to_u64_digits(), Order::Lsf),
                    Integer::from(1) << shift,
                ));
                for negative in [false, true] {
                    let value = Rational::from_bigint_fraction(
                        if negative { -numerator.clone() } else { numerator.clone() },
                        BigUint::one() << shift,
                    ).unwrap();
                    let bounds = value.to_f64_enclosure();
                    if gmp_magnitude > gmp_max {
                        assert!(bounds.is_none(), "finite enclosure above MAX: {bounds:?}");
                    } else {
                        let [lower, upper] = bounds.expect("finite dyadic boundary is supported");
                        assert!(lower.is_finite() && upper.is_finite());
                        let exact = if negative { -gmp_magnitude.clone() } else { gmp_magnitude.clone() };
                        assert!(GmpRational::from_f64(lower).unwrap() <= exact);
                        assert!(GmpRational::from_f64(upper).unwrap() >= exact);
                    }
                    checked += 1;
                }
            }
        }
        assert_eq!(checked, 126);
    }

    /// Check accepted enclosure bounds with GMP and require success in a selected normal range.
    ///
    /// Uses four top-bit positions through 4096, sixteen deterministic low-word
    /// pairs, eleven scale exponents and both signs, totaling 1408 inputs. Wide
    /// values have random low 64 bits rather than dense random interiors. Selected
    /// exponents in -1021..=1021 must succeed; other tested exponents may decline.
    /// Every returned endpoint pair must be finite and contain the independent GMP
    /// value. This is not full finite-range completion or a tightness assertion.
    #[test]
    fn f64_enclosure_bit_length_scaling_matches_gmp() {
        use rug::{Integer, Rational as GmpRational, integer::Order};

        let mut state = 0xa409_3822_299f_31d0_u64;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        };
        let mut checked = 0;
        for width in [8_usize, 54, 129, 4096] {
            let top = BigUint::one() << width;
            let mask = &top - BigUint::one();
            for _ in 0..16 {
                let n = &top | (BigUint::from(next()) & &mask) | BigUint::one();
                let d = &top | (BigUint::from(next()) & &mask) | BigUint::one();
                for exponent in [-1074_i32, -1023, -1022, -1021, -1, 0, 1, 1021, 1022, 1023, 1024] {
                    let numerator = &n << usize::try_from(exponent.max(0)).unwrap();
                    let denominator = &d << usize::try_from((-exponent).max(0)).unwrap();
                    let gmp_magnitude = GmpRational::from((
                        Integer::from_digits(&numerator.to_u64_digits(), Order::Lsf),
                        Integer::from_digits(&denominator.to_u64_digits(), Order::Lsf),
                    ));
                    for negative in [false, true] {
                        let value = Rational::from_bigint_fraction(
                            BigInt::from_biguint(if negative { Minus } else { Plus }, numerator.clone()),
                            denominator.clone(),
                        ).unwrap();
                        let bounds = value.to_f64_enclosure();
                        if (-1021..=1021).contains(&exponent) {
                            assert!(bounds.is_some(), "lost a supported normal enclosure");
                        }
                        if let Some([lower, upper]) = bounds {
                            assert!(lower.is_finite() && upper.is_finite());
                            let exact = if negative { -gmp_magnitude.clone() } else { gmp_magnitude.clone() };
                            assert!(GmpRational::from_f64(lower).unwrap() <= exact);
                            assert!(GmpRational::from_f64(upper).unwrap() >= exact);
                        }
                        checked += 1;
                    }
                }
            }
        }
        assert_eq!(checked, 1408);
    }

    /// Require finite containment for directed wide fractions near one and simple controls.
    ///
    /// Checks 1/3, ratios formed from 2^4096+1 and 2^4096+3 on both sides of one,
    /// a negative counterpart, and 3/8 via the shared exact-reimport helper.
    /// Zero must return the literal pair 0.0, 0.0. The helper requires successful
    /// containment but does not prove minimal width or independently validate the
    /// Rational conversion primitives it uses.
    #[test]
    fn f64_enclosure_contains_wide_non_dyadic_rationals() {
        let wide = BigUint::one() << 4096_usize;
        let below_one = Rational::from_bigint_fraction(
            BigInt::from_biguint(Plus, &wide + BigUint::one()),
            &wide + BigUint::from(3_u8),
        )
        .unwrap();
        let above_one = Rational::from_bigint_fraction(
            BigInt::from_biguint(Plus, &wide + BigUint::from(3_u8)),
            &wide + BigUint::one(),
        )
        .unwrap();
        let negative = -above_one.clone();

        for value in [
            Rational::fraction(1, 3).unwrap(),
            below_one,
            above_one,
            negative,
        ] {
            assert_f64_enclosure_contains(&value);
        }
        assert_f64_enclosure_contains(&Rational::fraction(3, 8).unwrap());
        assert_eq!(Rational::zero().to_f64_enclosure(), Some([0.0, 0.0]));
    }

    /// Require finite enclosure containment for 72 exact ratios spanning nine width pairs.
    ///
    /// Alternates signs across eight cases per pair, from unit inputs through
    /// 4000/4096-bit numerators and denominators. The local generator forces odd,
    /// exact-width magnitudes; Rational construction and the shared helper then
    /// require successful finite containment by exact endpoint reimport. This does
    /// not cover every bit pattern, cancellation factor or enclosure boundary.
    #[test]
    fn f64_enclosure_contains_varied_exact_rational_corpus() {
        /// Construct an odd positive integer of exactly bits bits from successive low-to-high words.
        ///
        /// Advances a shared xorshift state, masks each partial high word, and forces
        /// both low and high bits. Requires bits > 0 and practically allocatable sizes;
        /// zero would underflow the final high-bit index. The seed is deterministic,
        /// and forcing oddness excludes even numerator/denominator fixtures.
        fn generated_magnitude(bits: usize, state: &mut u64) -> BigUint {
            let mut value = BigUint::ZERO;
            let mut offset = 0_usize;
            while offset < bits {
                *state ^= *state << 13;
                *state ^= *state >> 7;
                *state ^= *state << 17;
                let width = (bits - offset).min(64);
                let mask = if width == 64 {
                    u64::MAX
                } else {
                    (1_u64 << width) - 1
                };
                value |= BigUint::from(*state & mask) << offset;
                offset += width;
            }
            value | (BigUint::one() << (bits - 1)) | BigUint::one()
        }

        let mut state = 0x1319_8a2e_0370_7344_u64;
        for (numerator_bits, denominator_bits) in [
            (1, 1),
            (53, 64),
            (64, 53),
            (193, 257),
            (257, 193),
            (997, 1024),
            (1024, 997),
            (4000, 4096),
            (4096, 4000),
        ] {
            for case in 0..8 {
                let numerator = generated_magnitude(numerator_bits, &mut state);
                let denominator = generated_magnitude(denominator_bits, &mut state);
                let sign = if case % 2 == 0 { Plus } else { Minus };
                let value = Rational::from_fraction_parts(sign, numerator, denominator);
                assert_f64_enclosure_contains(&value);
            }
        }
    }

    /// Check three directed wide dyadic values against exact binary64 rounding expectations.
    ///
    /// A 201-bit numerator over 2^180 rounds away its final low bit for both signs,
    /// leaving 2^20+2^-32. A ratio near one with a 2049-bit denominator similarly
    /// retains 1+2^-52. These fixed cases exercise wide storage at an explicit lossy
    /// boundary; they do not assert an exact-view result, error enclosure or dispatch.
    #[test]
    fn lossy_dyadic_view_handles_wide_geometry_coefficients() {
        let numerator = (BigUint::one() << 200_usize)
            + (BigUint::one() << 148_usize)
            + BigUint::one();
        let denominator = BigUint::one() << 180_usize;
        let expected = 2.0_f64.powi(20) + 2.0_f64.powi(-32);
        let positive = Rational::from_fraction_parts(
            Plus,
            numerator.clone(),
            denominator.clone(),
        );
        let negative = Rational::from_fraction_parts(Minus, numerator, denominator);

        assert_eq!(positive.to_f64_lossy(), Some(expected));
        assert_eq!(negative.to_f64_lossy(), Some(-expected));

        let wide_denominator = BigUint::one() << 2048_usize;
        let wide_numerator = &wide_denominator
            + (BigUint::one() << 1996_usize)
            + BigUint::one();
        let balanced = Rational::from_fraction_parts(
            Plus,
            wide_numerator,
            wide_denominator,
        );
        assert_eq!(balanced.to_f64_lossy(), Some(1.0 + 2.0_f64.powi(-52)));
    }

    /// Check exact native dyadic conversion bits, singleton bounds and selected fallback cases.
    ///
    /// Crosses six odd numerators fitting 53 bits with six denominator exponents,
    /// using exact float multiplication by a power of two for normal expectations.
    /// Checks the private fast path, general lossy conversion and singleton enclosures,
    /// including negative general views. Two further cases require the fast path to
    /// decline while general conversion succeeds: a 54-bit significand and exponent
    /// 1023 denominator. This tests that helper's narrower admission, not inability
    /// to represent either value through the general conversion schedule.
    #[test]
    fn exact_word_dyadic_view_is_bit_exact_across_the_fast_path() {
        for numerator in [
            1_u64,
            3,
            (1_u64 << 16) + 1,
            (1_u64 << 32) + 1,
            (1_u64 << 52) + 1,
            (1_u64 << 53) - 1,
        ] {
            for denominator_shift in [0_u64, 1, 17, 40, 511, 1022] {
                let numerator_bits = u64::from(64 - numerator.leading_zeros());
                if i128::from(numerator_bits - 1) - i128::from(denominator_shift) < -1022 {
                    continue;
                }
                let value = Rational::from_fraction_parts(
                    Plus,
                    BigUint::from(numerator),
                    BigUint::one() << denominator_shift,
                );
                let scale = f64::from_bits((1023 - denominator_shift) << 52);
                let expected = (numerator as f64) * scale;

                assert_eq!(
                    value
                        .exact_word_dyadic_f64_magnitude(denominator_shift)
                        .map(f64::to_bits),
                    Some(expected.to_bits())
                );
                assert_eq!(
                    value.to_f64_lossy().map(f64::to_bits),
                    Some(expected.to_bits())
                );
                assert_eq!(value.to_f64_enclosure(), Some([expected, expected]));

                let negative = -value;
                assert_eq!(
                    negative.to_f64_lossy().map(f64::to_bits),
                    Some((-expected).to_bits())
                );
                assert_eq!(negative.to_f64_enclosure(), Some([-expected, -expected]));
            }
        }

        let too_wide = Rational::from_fraction_parts(
            Plus,
            BigUint::from((1_u64 << 53) + 1),
            BigUint::one(),
        );
        assert_eq!(too_wide.exact_word_dyadic_f64_magnitude(0), None);
        assert_eq!(too_wide.to_f64_lossy(), Some(((1_u64 << 53) + 1) as f64));

        let deep_denominator = Rational::from_fraction_parts(
            Plus,
            BigUint::from(3_u8),
            BigUint::one() << 1023_u64,
        );
        let deep_expected = 3.0 * f64::from_bits(1_u64 << 51);
        assert_eq!(
            deep_denominator.exact_word_dyadic_f64_magnitude(1023),
            None
        );
        assert_eq!(deep_denominator.to_f64_lossy(), Some(deep_expected));
    }

    /// Compare a deterministic normal-range dyadic corpus with 53-bit MPFR rounding.
    ///
    /// Generates 5000 positive sparse wide numerators and binary denominators,
    /// filters exact leading exponents to -1022..=1023, and requires more than 3000
    /// checked cases. GMP holds the exact ratio; the 53-bit MPFR value supplies the
    /// expected binary64 bits. Also pins the enclosure to the rounded float's two
    /// outward neighbors, which is not a minimal adjacent bounding pair. Does not
    /// cover negative values, subnormal rounding or every normal-range boundary;
    /// registers MPFR thread-cache cleanup for the fixture.
    #[test]
    fn normal_dyadic_view_matches_gmp_rounding() {
        use rug::{Float, Integer, Rational as GmpRational, integer::Order};
        crate::mpfr_test::cleanup_on_thread_exit();

        let mut state = 0x6a09_e667_f3bc_c909_u64;
        let mut checked = 0;
        for _ in 0..5_000 {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let bits = 65_u64 + state % 1_984;
            let mut numerator = BigUint::from(state | (1_u64 << 63)) << (bits - 64);
            state ^= state.rotate_left(29);
            numerator |= BigUint::from(state) << ((bits - 64) / 2);
            numerator |= BigUint::one();

            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let denominator_shift = state % 3_000;
            let exponent = i128::from(numerator.bits() - 1) - i128::from(denominator_shift);
            if !(-1022..=1023).contains(&exponent) {
                continue;
            }

            let denominator = BigUint::one() << denominator_shift;
            let value = Rational::from_fraction_parts(
                Plus,
                numerator.clone(),
                denominator,
            );
            let gmp_numerator = Integer::from_digits(
                &numerator.to_u64_digits(),
                Order::Lsf,
            );
            let gmp_denominator =
                Integer::from(1) << usize::try_from(denominator_shift).unwrap();
            let gmp = GmpRational::from((gmp_numerator, gmp_denominator));
            let expected = Float::with_val(53, &gmp).to_f64();

            assert_eq!(value.to_f64_lossy().map(f64::to_bits), Some(expected.to_bits()));
            assert_eq!(
                value.to_f64_enclosure(),
                Some([expected.next_down(), expected.next_up()]),
            );
            checked += 1;
        }
        assert!(checked > 3_000);
    }

    /// Check exact nearest-even distance against a finite candidate's finite immediate neighbors.
    ///
    /// Requires candidate to be finite: exact Rational import is unwrapped, as are
    /// exact distance comparisons. Ties with either neighbor require the candidate's
    /// low significand bit to be even. Infinite neighbors are skipped, so this helper
    /// does not enforce overflow-to-infinity thresholds, and rational distance does
    /// not distinguish signed zeros. The positive finite conversion corpus uses it
    /// for local rounding checks; it is not a complete IEEE conversion specification.
    fn is_nearest_f64(value: &Rational, candidate: f64) -> bool {
        let distance = |float: f64| {
            let difference = value - &Rational::try_from(float).unwrap();
            if difference.sign() == Minus { -difference } else { difference }
        };
        let here = distance(candidate);
        [candidate.next_down(), candidate.next_up()]
            .into_iter()
            .filter(|neighbour| neighbour.is_finite())
            .all(|neighbour| match here.partial_cmp(&distance(neighbour)).unwrap() {
                Ordering::Less => true,
                Ordering::Equal => candidate.to_bits() & 1 == 0,
                Ordering::Greater => false,
            })
    }

    /// Pin the binary64 bits of one decimal spelling under parsed and private raw storage.
    ///
    /// Uses the exact 50-fractional-digit spelling of the binary64 quotient 47/6,
    /// with an explicit bit-pattern expectation. Both parsing and an unmarked raw
    /// fraction over 10^50 must compare equal to the imported float and round to
    /// those bits through Rational and Real. The private raw fixture deliberately
    /// omits the lazy marker; success here does not establish general admissibility
    /// of such storage, native replay fidelity or correctness of an OBJ exporter.
    #[test]
    fn unreduced_decimals_convert_by_value() {
        // OBJ export writes 47/6's binary64 value as this exact decimal.
        // Parsing reduces it; the same value stored over 10^50 must convert
        // back to the same binary64 value too, not to its neighbour.
        let digits = "7.83333333333333303727386009995825588703155517578125";
        let parsed: Rational = digits.parse().unwrap();
        let unreduced = Rational::from_parts_raw(
            Plus,
            digits.replace('.', "").parse().unwrap(),
            BigUint::from(10_u8).pow(50),
        );
        let expected = 47.0_f64 / 6.0;
        assert_eq!(expected.to_bits(), 0x401f_5555_5555_5555);
        for value in [parsed, unreduced] {
            assert_eq!(value, Rational::try_from(expected).unwrap());
            assert_eq!(value.to_f64_lossy().map(f64::to_bits), Some(expected.to_bits()));
            assert_eq!(
                crate::Real::new(value).to_f64_lossy().map(f64::to_bits),
                Some(expected.to_bits())
            );
        }
    }

    /// Check accepted positive wide-rational rounding and one common-factor storage variant.
    ///
    /// For 2000 deterministic sparse pairs, shifts the denominator to reach normal,
    /// subnormal and zero outputs; conversion declines are permitted. Each success
    /// must pass the exact finite-neighbor oracle. Normal results also match a 53-bit
    /// MPFR reference; at least one nonzero subnormal must occur. Adding a common
    /// factor through unmarked raw storage must preserve bits. Despite the name,
    /// this covers selected storage constructions, not every representation, sign,
    /// overflow case or mandatory finite-input success; registers MPFR cleanup.
    #[test]
    fn wide_rationals_round_to_the_nearest_f64_in_every_representation() {
        use rug::{Float, Integer, Rational as GmpRational, integer::Order};
        crate::mpfr_test::cleanup_on_thread_exit();

        let mut state = 0x3c6e_f372_fe94_f82b_u64;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        };
        let wide = |bits: u64, next: &mut dyn FnMut() -> u64| {
            let mut value = BigUint::from(next() | (1_u64 << 63)) << (bits - 64);
            value |= BigUint::from(next()) << ((bits - 64) / 2);
            value | BigUint::one()
        };
        let mut subnormal = 0;
        for _ in 0..2_000 {
            let numerator_bits = 64 + next() % 300;
            let numerator = wide(numerator_bits, &mut next);
            let denominator_bits = 64 + next() % 300;
            // A power-of-two scale moves the quotient across the normal and
            // subnormal ranges.
            let scale = next() % 1_400;
            let denominator = wide(denominator_bits, &mut next) << scale;
            let value = Rational::from_fraction_parts(Plus, numerator.clone(), denominator.clone());
            let Some(converted) = value.to_f64_lossy() else {
                continue;
            };
            assert!(is_nearest_f64(&value, converted), "{value:?} -> {converted:e}");
            if converted != 0.0 && !converted.is_normal() {
                subnormal += 1;
            } else if converted.is_normal() {
                let gmp = GmpRational::from((
                    Integer::from_digits(&numerator.to_u64_digits(), Order::Lsf),
                    Integer::from_digits(&denominator.to_u64_digits(), Order::Lsf),
                ));
                assert_eq!(converted.to_bits(), Float::with_val(53, &gmp).to_f64().to_bits());
            }

            // A common factor must not change the result.
            let factor = BigUint::from(next() | 1) * BigUint::from(next() | 1);
            let unreduced =
                Rational::from_parts_raw(Plus, numerator * &factor, denominator * &factor);
            assert_eq!(unreduced.to_f64_lossy().map(f64::to_bits), Some(converted.to_bits()));
        }
        assert!(subnormal > 0, "the corpus must reach subnormal results");
    }

    /// Pin direct binary32 rounding around a midpoint where binary64-first conversion can double-round.
    ///
    /// Uses exact rationals just above/below 1+2^-24 and at the midpoint. The upper
    /// value first rounds to that midpoint in binary64 but must round upward directly
    /// to binary32 through Rational and Real; the midpoint selects even one. Also
    /// checks the upper case's negative, underflow below half the least subnormal,
    /// and overflow at 2^128. These directed outputs do not exhaust binary32 ties,
    /// subnormals or signed-zero behavior.
    #[test]
    fn rationals_next_to_a_binary32_tie_round_once() {
        // 1 + 2^-24 is the binary32 midpoint between 1 and 1 + 2^-23, and a
        // binary64 value. Just above it, the binary64 rounding is the
        // midpoint itself, which narrows to 1 by ties-to-even; the value
        // itself rounds up.
        let above = Rational::from_fraction_parts(
            Plus,
            (BigUint::one() << 80_usize) + (BigUint::one() << 56_usize) + BigUint::one(),
            BigUint::one() << 80_usize,
        );
        assert_eq!(above.to_f64_lossy(), Some(1.0 + 2.0_f64.powi(-24)));
        assert_eq!(crate::Real::new(above.clone()).to_f32_lossy(), Some(1.0 + f32::EPSILON));
        assert_eq!(above.to_f32_correctly_rounded(), Some(1.0 + f32::EPSILON));

        let below = Rational::from_fraction_parts(
            Plus,
            (BigUint::one() << 80_usize) + (BigUint::one() << 56_usize) - BigUint::one(),
            BigUint::one() << 80_usize,
        );
        assert_eq!(crate::Real::new(below.clone()).to_f32_lossy(), Some(1.0));
        let midpoint = Rational::from_fraction_parts(
            Plus,
            (BigUint::one() << 24_usize) + BigUint::one(),
            BigUint::one() << 24_usize,
        );
        assert_eq!(crate::Real::new(midpoint).to_f32_lossy(), Some(1.0));
        assert_eq!(
            crate::Real::new(-above).to_f32_lossy(),
            Some(-(1.0 + f32::EPSILON))
        );
        // Below half the smallest subnormal, binary32 rounds to zero; above
        // the largest finite value it overflows.
        let tiny = Rational::from_fraction_parts(Plus, BigUint::one(), BigUint::one() << 151_usize);
        assert_eq!(tiny.to_f32_correctly_rounded(), Some(0.0));
        let huge = Rational::from_fraction_parts(Plus, BigUint::one() << 128_usize, BigUint::one());
        assert_eq!(huge.to_f32_correctly_rounded(), None);
    }

    /// Compare truncated magnitude with one exact scaled division, including
    /// the last denominator whose largest remainder times ten fits in u128
    /// and the first one that would overflow. Only an exact result permits
    /// dropping trailing zeros. A positive precision can end on a zero digit
    /// even when the underlying expansion continues.
    #[test]
    fn alternate_decimal_matches_scaled_quotient() {
        use num::Integer as _;
        let limit = BigUint::from(u128::MAX / 10 + 1);
        for d in [
            7_u8.into(),
            8_u8.into(),
            101_u8.into(),
            limit.clone(),
            limit + 1_u8,
            BigUint::one() << 130_u32,
            BigUint::from(10_u8).pow(140) + 3_u8,
        ] {
            for n in [
                BigUint::one(),
                &d - 1_u8,
                &d * 7_u8 + 1_u8,
                (&d << 192_u32) - 1_u8,
            ] {
                for places in [0_usize, 1, 2, 3, 32, 39, 128, 161] {
                    let scale = BigUint::from(10_u8).pow(places as u32);
                    let (scaled, residue) = (&n * &scale).div_rem(&d);
                    let (whole, tail) = scaled.div_rem(&scale);
                    let padded = format!("{tail:0places$}");
                    let fraction = if places == 0 {
                        ""
                    } else if residue.is_zero() {
                        padded.trim_end_matches('0')
                    } else {
                        &padded
                    };
                    for (sign, prefix) in [(Plus, "+"), (Minus, "-")] {
                        let value =
                            Rational::from_parts_raw_unreduced(sign, &n * 3_u8, &d * 3_u8);
                        let expected = format!("{prefix}{whole}.{fraction}");
                        assert_eq!(format!("{value:+#.places$}"), expected);
                        assert_eq!(format!("{value:+#080.places$}"), expected);
                    }
                }
            }
        }
        let third = Rational::fraction(1, 3).unwrap();
        assert_eq!(format!("{third:#}"), format!("0.{}", "3".repeat(1000)));
    }

    /// A short sink must report failure at every possible truncation point,
    /// including the sign, integer part, decimal point and fractional digits.
    /// A fresh output request must still produce the full value.
    #[test]
    fn alternate_decimal_propagates_sink_errors() {
        use std::io::Write as _;
        let wide = BigUint::one() << 256_u32;
        for (value, expected) in [
            (Rational::fraction(-13, 8).unwrap(), "-1.625"),
            (
                Rational::from_bigint_fraction((-1).into(), wide.clone()).unwrap(),
                "-0.00000",
            ),
            (
                Rational::from_bigint_fraction((&wide * 23_u8 + 1_u8).into(), wide).unwrap(),
                "+23.00000",
            ),
        ] {
            for available in 0..expected.len() {
                let mut output = [0_u8; 16];
                assert!(write!(&mut output[..available], "{value:+#.5}").is_err());
                assert_eq!(&output[..available], &expected.as_bytes()[..available]);
            }
            assert_eq!(format!("{value:+#.5}"), expected);
        }
    }

    /// Check default integer and mixed-fraction presentation on two exact values.
    ///
    /// Parsing 12345 must display as the same digits, and five times one third must
    /// display as the literal mixed fraction 1 2/3. No parse of that mixed output is
    /// attempted; Display is not established as a general exact replay format here.
    /// Formatting flags, signed values and sink failures are outside this fixture.
    #[test]
    fn display() {
        let many: Rational = "12345".parse().unwrap();
        let s = format!("{many}");
        assert_eq!(s, "12345");
        let five: Rational = "5".parse().unwrap();
        let third: Rational = "1/3".parse().unwrap();
        let s = format!("{}", five * third);
        assert_eq!(s, "1 2/3");
    }

    /// Check selected exact decimal spellings, arithmetic and native-word boundary fallbacks.
    ///
    /// Covers zero, 0.4 times 2.5, a missing whole or fractional part and a leading
    /// plus. Integer parse/display round trips straddle u128::MAX, and a wide half
    /// must display as an explicit mixed fraction. These literals test exact base-ten
    /// values and formatting; the fixture does not validate the complete grammar or
    /// compare decimal 0.1 with binary64 input.
    #[test]
    fn decimals() {
        let first: Rational = "0.0".parse().unwrap();
        assert_eq!(first, Rational::zero());
        let a: Rational = "0.4".parse().unwrap();
        let b: Rational = "2.5".parse().unwrap();
        let answer = a * b;
        assert_eq!(answer, Rational::one());
        assert_eq!(".5".parse::<Rational>().unwrap(), Rational::fraction(1, 2).unwrap());
        assert_eq!("5.".parse::<Rational>().unwrap(), Rational::new(5));
        assert_eq!("+0.25".parse::<Rational>().unwrap(), Rational::fraction(1, 4).unwrap());

        let word_limit = u128::MAX.to_string();
        assert_eq!(word_limit.parse::<Rational>().unwrap().to_string(), word_limit);
        let beyond_word = "340282366920938463463374607431768211456";
        assert_eq!(
            beyond_word.parse::<Rational>().unwrap().to_string(),
            beyond_word
        );
        assert_eq!(
            "18446744073709551616.5"
                .parse::<Rational>()
                .unwrap()
                .to_string(),
            "18446744073709551616 1/2"
        );
    }

    /// Check long-decimal value, canonical observations, hashing and dyadic recognition.
    ///
    /// Uses the exact 51-place decimal spelling of binary64 10/3 with a literal
    /// numerator over 2^51, including negative, trailing-zero and exponent variants. Parsed
    /// values, canonical accessors, hashes and is_dyadic must agree. A long spelling
    /// of 1/8 must expose denominator eight. Accessors can canonicalize lazy storage;
    /// these assertions do not independently inspect raw stored parts or cache state,
    /// and equal hashes alone would not establish equality.
    #[test]
    fn long_decimals_parse_to_reduced_rationals() {
        // The exact decimal spelling of binary64 10/3 has 51 fractional digits,
        // beyond the word-sized path. Its value is m / 2^51.
        let spelling = "3.333333333333333481363069950020872056484222412109375";
        let expected = Rational::from_bigint_fraction(
            BigInt::from(7_505_999_378_950_827_u64),
            BigUint::one() << 51_u32,
        )
        .unwrap();
        let hash = |value: &Rational| {
            use std::hash::{Hash, Hasher};
            let mut state = std::collections::hash_map::DefaultHasher::new();
            value.hash(&mut state);
            state.finish()
        };
        for (text, value) in [
            (spelling.to_owned(), expected.clone()),
            (format!("-{spelling}"), -expected.clone()),
            (format!("{spelling}000"), expected.clone()),
            (format!("{spelling}e0"), expected.clone()),
            (format!("0.{}e1", spelling.replace('.', "")), expected.clone()),
        ] {
            let parsed: Rational = text.parse().unwrap();
            assert_eq!(parsed, value, "{text}");
            // Canonical accessors, hash and dyadic classification must agree.
            // These observations can canonicalize lazy storage; they do not
            // independently establish that the raw stored parts were reduced.
            assert_eq!(parsed.denominator(), value.denominator(), "{text}");
            assert_eq!(parsed.numerator(), value.numerator(), "{text}");
            assert_eq!(hash(&parsed), hash(&value), "{text}");
            assert!(parsed.is_dyadic(), "{text}");
        }
        let long_fraction: Rational = "0.125000000000000000000000000000000000000000".parse().unwrap();
        assert_eq!(long_fraction.denominator(), &BigUint::from(8_u8));
    }

    /// Compare twelve scientific spellings with their stated exact decimal counterparts.
    ///
    /// Covers exponent/sign forms, empty whole or fractional mantissa parts and
    /// magnitudes around the u128 boundary. Both sides use the Rational parser, so
    /// the listed identities check equivalent notation but share parsing authority.
    /// No independent grammar oracle, invalid-input corpus or cost bound is supplied
    /// by this particular fixture.
    #[test]
    fn scientific_notation_parses_as_an_exact_rational() {
        let cases = [
            ("1e3", "1000"),
            ("1E+3", "1000"),
            ("2.5E3", "2500"),
            ("-7.78437e-005", "-0.0000778437"),
            ("1200e-2", "12"),
            (".5e1", "5"),
            ("5.e-1", "0.5"),
            ("+3.125e+2", "312.5"),
            (
                "340282366920938463463374607431768211456e-38",
                "3.40282366920938463463374607431768211456",
            ),
            (
                "340282366920938463463374607431768211455e-1",
                "34028236692093846346337460743176821145.5",
            ),
            (
                "340282366920938463463374607431768211457e-3",
                "340282366920938463463374607431768211.457",
            ),
            (
                "340282366920938463463374607431768211456e2",
                "34028236692093846346337460743176821145600",
            ),
        ];

        for (scientific, decimal) in cases {
            assert_eq!(
                scientific.parse::<Rational>().unwrap(),
                decimal.parse::<Rational>().unwrap(),
                "{scientific}"
            );
        }
    }

    /// Pin selected scientific grammar errors, expansion declines and zero shortcuts.
    ///
    /// Nine malformed inputs must return BadDecimal, including a trailing nondigit
    /// after exponent overflow. Three large valid nonzero exponents must return
    /// Exhausted. A zero mantissa with an enormous exponent and a 10000-digit zero
    /// mantissa must still succeed. These assertions check outcome distinctions;
    /// they do not measure total work or allocation, prove every grammar branch,
    /// or treat the decimal expansion limit as a general memory/cancellation bound.
    #[test]
    fn scientific_notation_validates_grammar_and_bounds_expansion() {
        for malformed in [
            "e1", ".e1", "1e", "1e+", "1e-", "1e1e2", "1.2.3e4", "1/2e3",
            "1e999999999999999999999999x",
        ] {
            assert_eq!(
                malformed.parse::<Rational>(),
                Err(Problem::BadDecimal),
                "{malformed}"
            );
        }

        assert_eq!("1e2000000".parse::<Rational>(), Err(Problem::Exhausted));
        assert_eq!("1e-2000000".parse::<Rational>(), Err(Problem::Exhausted));
        assert_eq!(
            "1e999999999999999999999999".parse::<Rational>(),
            Err(Problem::Exhausted)
        );

        // The exponent is syntactically checked, but zero never allocates an
        // exponent-sized numerator or denominator.
        assert_eq!(
            "0e999999999999999999999999".parse::<Rational>(),
            Ok(Rational::zero())
        );
        let wide_zero = format!("{}e{}", "0".repeat(10_000), "9".repeat(100));
        assert_eq!(wide_zero.parse::<Rational>(), Ok(Rational::zero()));
    }

    /// Check one exact product of decimal integers against a separately parsed literal.
    ///
    /// Multiplies 288230376151711743 by 45 and requires 12970366926827028435.
    /// This combines decimal parsing with Rational multiplication; the reference
    /// uses the same parser, so it is a concrete arithmetic identity rather than
    /// independent coverage of arbitrary-length input or every parse path.
    #[test]
    fn parse() {
        let big: Rational = "288230376151711743".parse().unwrap();
        let small: Rational = "45".parse().unwrap();
        let expected: Rational = "12970366926827028435".parse().unwrap();
        assert_eq!(big * small, expected);
    }

    /// Check one signed fraction expression against an exact parsed fraction literal.
    ///
    /// Computes one third plus negative four times 12/20 and requires -31/15.
    /// Parsing, reduction and arithmetic compose in this example, but the reference
    /// shares their Rational representation. The fixture does not cover malformed
    /// fraction syntax, zero denominators or raw normalization state.
    #[test]
    fn parse_fractions() {
        let third: Rational = "1/3".parse().unwrap();
        let minus_four: Rational = "-4".parse().unwrap();
        let twelve: Rational = "12/20".parse().unwrap();
        let answer = third + minus_four * twelve;
        let expected: Rational = "-31/15".parse().unwrap();
        assert_eq!(answer, expected);
    }

    /// Require typed zero-denominator errors and canonical presentation of one reducible fraction.
    ///
    /// Both 1/0 and 0/0 must return DivideByZero. Parsed 9/18 must equal one half
    /// and display as 1/2. These checks distinguish invalid input from zero and
    /// verify observable value/presentation, not every stored cache/normalization
    /// state or every malformed fraction spelling.
    #[test]
    fn parse_fraction_rejects_zero_denominator_and_reduces() {
        assert_eq!("1/0".parse::<Rational>(), Err(Problem::DivideByZero));
        assert_eq!("0/0".parse::<Rational>(), Err(Problem::DivideByZero));

        let reduced: Rational = "9/18".parse().unwrap();
        assert_eq!(reduced, Rational::fraction(1, 2).unwrap());
        assert_eq!(format!("{reduced}"), "1/2");
    }

    /// Reject a zero denominator in JSON while accepting and reducing a valid unreduced fraction.
    ///
    /// The sign/magnitude wire with an empty denominator limb array must fail.
    /// The 9/18 wire must deserialize successfully, equal one half and display as
    /// 1/2. Despite the name, unreduced valid input is accepted rather than rejected.
    /// Checks one invalid and one valid wire only; it does not assert an error
    /// message, serialize back to bytes, or cover every sign/magnitude inconsistency.
    #[cfg(feature = "serde")]
    #[test]
    fn serde_rejects_invalid_or_uncanonical_rational_state() {
        let bad = r#"{"sign":1,"numerator":[1],"denominator":[]}"#;
        assert!(serde_json::from_str::<Rational>(bad).is_err());

        let unreduced = r#"{"sign":1,"numerator":[9],"denominator":[18]}"#;
        let decoded: Rational = serde_json::from_str(unreduced).unwrap();
        assert_eq!(decoded, Rational::fraction(1, 2).unwrap());
        assert_eq!(format!("{decoded}"), "1/2");
    }

    /// Pin square-factor pairs for 32 and negative one.
    ///
    /// Requires `(4, 2)` for 32 and `(1, -1)` for negative one. The latter
    /// preserves a signed algebraic factorization; it does not construct a real
    /// square root of a negative value. These two pairs do not establish complete
    /// squarefree reduction.
    #[test]
    fn square_reduced() {
        let thirty_two = Rational::new(32);
        let (square, rest) = thirty_two.extract_square_reduced();
        let four = Rational::new(4);
        assert_eq!(square, four);
        let two = Rational::new(2);
        assert_eq!(rest, two);
        let minus_one = Rational::new(-1);
        let (square, rest) = minus_one.clone().extract_square_reduced();
        assert_eq!(square, Rational::one());
        assert_eq!(rest, minus_one);
    }

    /// Require the half-radicand factorization used to align rational surds.
    ///
    /// Checks the literal pair `(1/2, 2)` and reconstructs the original half as
    /// `scale * scale * radicand`. This exercises output as exact arithmetic
    /// input, without testing symbolic-root combination or a general normal form.
    #[test]
    fn square_reduction_rationalizes_the_residual_denominator() {
        let half = Rational::fraction(1, 2).unwrap();
        let (scale, radicand) = half.clone().extract_square_reduced();
        assert_eq!(scale, Rational::fraction(1, 2).unwrap());
        assert_eq!(radicand, Rational::new(2));
        assert_eq!(&scale * &scale * radicand, half);
    }

    /// Check residue-screen acceptance and exact roots for a finite square corpus.
    ///
    /// Verifies the small-square table's product constant, then requires both
    /// screen acceptance and the expected root for squares of 0 through 4096.
    /// Fourteen listed nonsquares must fail exact root recognition; they need
    /// not all fail the preliminary screen. The screen alone is not a square
    /// certificate, and this fixture does not measure its rejection rate.
    #[test]
    fn perfect_square_residue_filter_never_rejects_a_square() {
        assert_eq!(
            Rational::SMALL_SQUARE_FACTORS
                .iter()
                .map(|(_, square)| square)
                .product::<u64>(),
            Rational::SMALL_SQUARE_PRODUCT
        );
        for root in 0_u64..=4096 {
            let root = BigUint::from(root);
            let square = &root * &root;
            assert!(Rational::could_be_perfect_square(&square));
            assert_eq!(Rational::try_perfect(&square), Some(root));
        }

        for nonsquare in [2_u64, 3, 5, 6, 7, 8, 10, 11, 12, 13, 14, 15, 19, 23] {
            assert_eq!(Rational::try_perfect(&BigUint::from(nonsquare)), None);
        }
    }

    /// Pin selected large factor pairs with known squarefree residuals.
    ///
    /// For eight multipliers of `2^80 + 123` and twelve listed residuals, squares
    /// the expected root and multiplies by the residual, then requires extraction
    /// to recover both factors. These 96 constructed cases exercise the large
    /// magnitude schedule; their canonical residuals do not make partial
    /// extraction a universal squarefree normalizer or establish a speedup.
    #[test]
    fn large_square_factor_schedule_preserves_canonical_residuals() {
        let base = (BigUint::one() << 80_usize) + BigUint::from(123_u8);
        for small_factor in [1_u64, 2, 3, 5, 7, 11, 13, 17] {
            let expected_root = &base * small_factor;
            for residual in [1_u64, 2, 3, 5, 6, 7, 10, 11, 13, 15, 17, 19] {
                let value = &expected_root * &expected_root * residual;
                let (root, rest) = Rational::extract_square(value);
                assert_eq!(root, expected_root);
                assert_eq!(rest, BigUint::from(residual));
            }
        }
    }

    /// Check exact reconstruction and residual parity for four large binary powers.
    ///
    /// Exponents 64, 65, 256 and 257 exceed the word-input range. Each returned
    /// pair must reconstruct the input, with residual one for even exponents
    /// and two for odd exponents. This checks the binary-power shortcut without
    /// asserting dispatch counts or the general extraction cutoff.
    #[test]
    fn large_power_of_two_square_extraction_splits_the_exponent() {
        for exponent in [64_usize, 65, 256, 257] {
            let value = BigUint::one() << exponent;
            let (root, rest) = Rational::extract_square(value.clone());
            assert_eq!(&root * &root * &rest, value);
            assert_eq!(rest, BigUint::from(if exponent.is_multiple_of(2) { 1_u8 } else { 2 }));
        }
    }

    /// Check that subtraction and inversion agree on negative one half.
    ///
    /// Forms -1/2 by parsing 4/8 and subtracting one, then compares with
    /// the inverse of `0 - 2`. This is a composition witness with shared rational
    /// arithmetic, not an independent sign or zero-divisor oracle.
    #[test]
    fn signs() {
        let half: Rational = "4/8".parse().unwrap();
        let one = Rational::one();
        let minus_half = half - one;
        let two = Rational::new(2);
        let zero = Rational::zero();
        let minus_two = zero - two;
        let i2 = minus_two.inverse().unwrap();
        assert_eq!(i2, minus_half);
    }

    /// Check the exact chain `(inverse(2) + 1) * 2 = 3`.
    ///
    /// Consumes the reciprocal and sum in subsequent owned arithmetic and
    /// compares with an integer literal. All denominators here are nonzero.
    #[test]
    fn half_plus_one_times_two() {
        let two = Rational::new(2);
        let half = two.inverse().unwrap();
        let one = Rational::one();
        let two = Rational::new(2);
        let three = Rational::new(3);
        let sum = half + one;
        assert_eq!(sum * two, three);
    }

    /// Compare pair means with expanded arithmetic in both operand orders.
    ///
    /// Five pairs cover equal fractions, mixed signs, zero, deep dyadic
    /// denominators and a same-sign integer sum exceeding `u128`. The expected
    /// value uses ordinary rational addition and multiplication by one half,
    /// so this checks agreement and symmetry rather than an independent kernel.
    /// Raw dyadic fixture parts are already coprime; no lazy-reduction or path
    /// count assertion is made.
    #[test]
    fn average_pair_matches_expanded_exact_arithmetic() {
        let cases = [
            (
                Rational::fraction(5, 8).unwrap(),
                Rational::fraction(5, 8).unwrap(),
            ),
            (
                Rational::fraction(-7, 12).unwrap(),
                Rational::fraction(11, 18).unwrap(),
            ),
            (
                Rational::zero(),
                Rational::fraction(-13, 32).unwrap(),
            ),
            (
                Rational::from_parts_raw(
                    Plus,
                    BigUint::from(3_u8),
                    BigUint::one() << 200_usize,
                ),
                Rational::from_parts_raw(
                    Minus,
                    BigUint::from(5_u8),
                    BigUint::one() << 201_usize,
                ),
            ),
            (
                Rational::from_unsigned_integer(BigUint::one() << 127_usize),
                Rational::from_unsigned_integer(
                    (BigUint::one() << 127_usize) + BigUint::from(2_u8),
                ),
            ),
        ];
        let half = Rational::fraction(1, 2).unwrap();
        for (left, right) in cases {
            let expanded = (&left + &right) * &half;
            assert_eq!(Rational::average_pair(&left, &right), expanded);
            assert_eq!(Rational::average_pair(&right, &left), expanded);
        }
    }

    /// Pin the GCD count for a mean with consecutive wide denominators.
    ///
    /// Uses `1 / 2^300` and `1 / (2^300 + 1)`; their denominator GCD is one,
    /// so the final possible cancellation factor is two. Computes the expanded
    /// reference before recording, then requires exact equality, one rational
    /// GCD event and one arbitrary-precision mean dispatch. These counts cover
    /// this call, not total work, allocations or a timing bound.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn average_pair_bounds_final_reduction_by_shared_denominator_content() {
        let power = BigUint::one() << 300_usize;
        let left = Rational::from_parts_raw(Plus, BigUint::one(), power.clone());
        let right = Rational::from_parts_raw(
            Plus,
            BigUint::one(),
            &power + BigUint::one(),
        );
        let expected = (&left + &right) * Rational::fraction(1, 2).unwrap();

        crate::dispatch_trace::reset();
        let actual = crate::dispatch_trace::with_recording(|| {
            Rational::average_pair(&left, &right)
        });
        let trace = crate::dispatch_trace::take_trace();

        assert_eq!(actual, expected);
        assert_eq!(trace.rational.gcds, 1);
        assert_eq!(
            trace.path_count("rational", "average_pair", "arbitrary-precision"),
            1,
        );
    }

    /// Compare slice means with a rational fold divided by the full length.
    ///
    /// Four schedules include dyadic alignment, equal non-dyadic denominators,
    /// mixed denominators, signed wide dyadics and zeros that still count in
    /// the divisor. Empty input must return `None`. The expected sums share
    /// rational arithmetic with the implementation; no independent rounding,
    /// allocation or dispatch-count claim follows.
    #[test]
    fn mean_refs_matches_expanded_exact_arithmetic() {
        let schedules = [
            vec![
                Rational::fraction(1, 8).unwrap(),
                Rational::fraction(-5, 16).unwrap(),
                Rational::fraction(9, 32).unwrap(),
                Rational::zero(),
            ],
            vec![
                Rational::fraction(2, 15).unwrap(),
                Rational::fraction(-7, 15).unwrap(),
                Rational::fraction(11, 15).unwrap(),
            ],
            vec![
                Rational::fraction(5, 12).unwrap(),
                Rational::fraction(-7, 18).unwrap(),
                Rational::fraction(13, 35).unwrap(),
                Rational::zero(),
                Rational::fraction(17, 22).unwrap(),
            ],
            vec![
                Rational::from_parts_raw(
                    Plus,
                    (BigUint::one() << 160_usize) + BigUint::one(),
                    BigUint::one() << 220_usize,
                ),
                Rational::from_parts_raw(
                    Minus,
                    (BigUint::one() << 159_usize) + BigUint::one(),
                    BigUint::one() << 221_usize,
                ),
                Rational::zero(),
            ],
        ];

        assert_eq!(Rational::mean_refs(&[]), None);
        for values in schedules {
            let sum = values
                .iter()
                .fold(Rational::zero(), |sum, value| &sum + value);
            let count = Rational::new(i64::try_from(values.len()).unwrap());
            let expected = &sum / &count;
            let refs = values.iter().collect::<Vec<_>>();
            assert_eq!(Rational::mean_refs(&refs), Some(expected));
        }
    }

    /// Compare the fixed three-value reducer with the general slice mean.
    ///
    /// Six triples cover dyadic, equal and mixed denominators, all zero, one
    /// zero, and signed wide raw fractions. The expected value comes from
    /// `mean_refs`, rather than a separately expanded literal oracle. This
    /// checks agreement between schedules, including the divisor three for
    /// zeros, without proving general raw-state admission or dispatch counts.
    #[test]
    fn mean3_refs_matches_expanded_exact_arithmetic() {
        let schedules = [
            [
                Rational::fraction(1, 8).unwrap(),
                Rational::fraction(-5, 16).unwrap(),
                Rational::fraction(9, 32).unwrap(),
            ],
            [
                Rational::fraction(2, 15).unwrap(),
                Rational::fraction(-7, 15).unwrap(),
                Rational::fraction(11, 15).unwrap(),
            ],
            [
                Rational::fraction(5, 12).unwrap(),
                Rational::fraction(-7, 18).unwrap(),
                Rational::fraction(13, 35).unwrap(),
            ],
            [
                Rational::zero(),
                Rational::zero(),
                Rational::zero(),
            ],
            [
                Rational::zero(),
                Rational::fraction(-11, 21).unwrap(),
                Rational::fraction(17, 26).unwrap(),
            ],
            [
                Rational::from_parts_raw(
                    Plus,
                    (BigUint::one() << 193_usize) + BigUint::from(17_u8),
                    (BigUint::one() << 211_usize) + BigUint::from(39_u8),
                ),
                Rational::from_parts_raw(
                    Minus,
                    (BigUint::one() << 181_usize) + BigUint::from(29_u8),
                    (BigUint::one() << 207_usize) + BigUint::from(51_u8),
                ),
                Rational::fraction(23, 35).unwrap(),
            ],
        ];

        for values in schedules {
            let expected = Rational::mean_refs(&values.iter().collect::<Vec<_>>()).unwrap();
            assert_eq!(
                Rational::mean3_refs([&values[0], &values[1], &values[2]]),
                expected
            );
        }
    }

    /// Check that owned integer division produces the exact parsed half.
    ///
    /// The nonzero divisor six exercises successful rational reduction; this
    /// fixture makes no zero-divisor or error-contract assertion.
    #[test]
    fn three_divided_by_six() {
        let three = Rational::new(3);
        let six = Rational::new(6);
        let half: Rational = "1/2".parse().unwrap();
        assert_eq!(three / six, half);
    }

    /// Pin owned rational addition of one and two to the integer three.
    #[test]
    fn one_plus_two() {
        let one = Rational::one();
        let two = Rational::new(2);
        let three = Rational::new(3);
        assert_eq!(one + two, three);
    }

    /// Two minus one reuses the positive unit without copying either
    /// magnitude. Canonicalize a marked 6/3 once, then subtract again.
    /// Nearby fractions and negative two must keep their own values.
    #[test]
    fn two_minus_one() {
        let two = Rational::new(2);
        let one = Rational::one();
        let result = two - one;
        assert_eq!(result, Rational::one());
        assert!(Payload::ptr_eq(&result.0, &Rational::one().0));
        let lazy = Rational::from_parts_raw_unreduced(Plus, 6_u8.into(), 3_u8.into());
        let one = Rational::one();
        for cold in [1, 0] {
            #[cfg(feature = "dispatch-trace")]
            let result = {
                use crate::dispatch_trace::{reset, take_trace, with_recording};
                reset();
                let result = with_recording(|| &lazy - &one);
                let trace = take_trace();
                assert_eq!(
                    trace.path_count("rational", "canonicalization", "lazy-internal-coordinate"),
                    cold
                );
                assert_eq!(trace.rational.temporary_rationals, 1 + cold);
                assert_eq!(trace.rational.reductions, cold);
                assert_eq!(trace.operation_count("rational", "sub"), 0);
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = {
                let _ = cold;
                &lazy - &one
            };
            assert!(Payload::ptr_eq(&result.0, &one.0));
        }
        for (n, d, expected) in [(3, 1, 2), (2, 3, -1), (-2, 1, -3), (5, 3, 2)] {
            assert_eq!(
                Rational::fraction(n, d).unwrap() - &one,
                Rational::fraction(expected, d).unwrap()
            );
        }
    }

    /// Pin owned rational multiplication of two by three to the integer six.
    #[test]
    fn two_times_three() {
        let two = Rational::new(2);
        let three = Rational::new(3);
        assert_eq!(two * three, Rational::new(6));
    }

    /// Pin signed fractional remainders for positive and negative 70/9.
    ///
    /// Requires `7/9` and `-7/9`, respectively, matching truncation toward zero,
    /// and requires an integer input of six to have zero fractional part.
    #[test]
    fn fract() {
        let seventy_ninths = Rational::fraction(70, 9).unwrap();
        assert_eq!(seventy_ninths.fract(), Rational::fraction(7, 9).unwrap());
        assert_eq!(
            seventy_ninths.neg().fract(),
            Rational::fraction(-7, 9).unwrap()
        );
        let six = Rational::new(6);
        assert_eq!(six.fract(), Rational::zero());
    }

    /// Check exact recomposition from integer and fractional parts.
    ///
    /// For 70/9 and -405/11, adds the two returned parts and compares with the
    /// original value. At zero it also requires the parts to agree. This paired
    /// identity does not independently assert the nonzero integer parts or
    /// distinguish every possible rounding convention.
    #[test]
    fn trunc() {
        let seventy_ninths = Rational::fraction(70, 9).unwrap();
        let whole = seventy_ninths.trunc();
        let frac = seventy_ninths.fract();
        assert_eq!(whole + frac, seventy_ninths);
        let shrink = Rational::fraction(-405, 11).unwrap();
        let whole = shrink.trunc();
        let frac = shrink.fract();
        assert_eq!(whole + frac, shrink);
        let zero = Rational::zero();
        let whole = zero.trunc();
        let frac = zero.fract();
        assert_eq!(whole, frac);
        assert_eq!(whole + frac, zero);
    }

    /// Check signed integer powers, exact float-derived input and size declines.
    ///
    /// Pins `5^-3`, `7^11` and odd, even and reciprocal powers of `-7/5` to
    /// literal rational values. Compares the fifth power of the exact binary64
    /// value `1.0e-12_f64` with repeated multiplication; that input is not the
    /// exact decimal `10^-12`. Both signs of exponent 20,000 for base ten must
    /// return `Problem::Exhausted` under eager-size admission. This is not a
    /// total-work or memory measurement, and zero/unit special cases are absent.
    #[test]
    fn power() {
        let one_two_five = Rational::new(5).powi(BigInt::from(-3));
        assert_eq!(one_two_five, Rational::fraction(1, 125));
        let more = Rational::new(7).powi(11i32.into()).unwrap();
        assert_eq!(more, Rational::new(1_977_326_743));

        let dyadic = Rational::try_from(1.0e-12_f64).unwrap();
        let powered = dyadic.clone().powi(5_i32.into()).unwrap();
        let square = &dyadic * &dyadic;
        let fourth = &square * &square;
        assert_eq!(powered, fourth * dyadic);

        let negative = Rational::fraction(-7, 5).unwrap();
        assert_eq!(
            negative.clone().powi(3_i32.into()),
            Rational::fraction(-343, 125)
        );
        assert_eq!(
            negative.clone().powi(4_i32.into()),
            Rational::fraction(2_401, 625)
        );
        assert_eq!(
            negative.powi((-3_i32).into()),
            Rational::fraction(-125, 343)
        );

        assert_eq!(
            Rational::new(10).powi(BigInt::from(20_000_u32)),
            Err(Problem::Exhausted)
        );
        assert_eq!(
            Rational::new(10).powi(BigInt::from(-20_000_i32)),
            Err(Problem::Exhausted)
        );
    }

    /// Preserve ten literal square-factor regression expectations.
    ///
    /// Checks the exact ordered root/residual pairs for positive integers from
    /// one through 715716, including 1323 as `(21, 3)` and 123456 as `(8, 1929)`.
    /// These expected factors are specified directly, not obtained from another
    /// root wrapper; the finite table does not establish complete factorization.
    #[test]
    fn sqrt_trouble() {
        for (n, root, rest) in [
            (1, 1, 1),
            (2, 1, 2),
            (3, 1, 3),
            (4, 2, 1),
            (16, 4, 1),
            (400, 20, 1),
            (1323, 21, 3),
            (4761, 69, 1),
            (123456, 8, 1929),
            (715716, 846, 1),
        ] {
            let n = Rational::new(n);
            let reduced = n.extract_square_reduced();
            assert_eq!(reduced, (Rational::new(root), Rational::new(rest)));
        }
    }

    /// Check factor-product conservation on seven positive word magnitudes.
    ///
    /// Includes small squares and nonsquares, 123456, 715716, `u32::MAX` and
    /// `u64::MAX`. Multiplying the returned root twice by the residual must
    /// recover the input. No particular root or residual is required, so this
    /// invariant alone would also accept the trivial factorization `(1, input)`.
    /// Zero is excluded by the private extraction kernel's positive-input contract.
    #[test]
    fn word_sized_square_extraction_preserves_exact_product() {
        for value in [
            1_u64,
            2,
            18,
            123_456,
            715_716,
            u32::MAX as u64,
            u64::MAX,
        ] {
            let (root, rest) = Rational::extract_square(BigUint::from(value));
            assert_eq!(&root * &root * rest, BigUint::from(value));
        }
    }

    /// Check shared cloning and value-preserving separation during negation.
    ///
    /// For 7/11, the clone must share the original payload. Consuming that
    /// clone in negation must leave the original value unchanged and produce
    /// -7/11 in a different payload. This witnesses alias safety for one
    /// operation, not independence of all learned facts or caches.
    #[test]
    fn clones_share_storage_without_sharing_arithmetic_results() {
        let value = Rational::fraction(7, 11).unwrap();
        let clone = value.clone();
        assert!(Payload::ptr_eq(&value.0, &clone.0));

        let negated = -clone;
        assert_eq!(value, Rational::fraction(7, 11).unwrap());
        assert_eq!(negated, Rational::fraction(-7, 11).unwrap());
        assert!(!Payload::ptr_eq(&value.0, &negated.0));
    }

    /// Pin repeated zero and one construction to separate shared payloads.
    ///
    /// Two zero handles must share, as must two one handles, while the zero
    /// and one payloads must differ. These are allocation-identity assertions;
    /// the fixture does not independently inspect their numeric parts.
    #[test]
    fn identity_constructors_share_canonical_storage() {
        let zero = Rational::zero();
        let another_zero = Rational::zero();
        let one = Rational::one();
        let another_one = Rational::one();

        assert!(Payload::ptr_eq(&zero.0, &another_zero.0));
        assert!(Payload::ptr_eq(&one.0, &another_one.0));
        assert!(!Payload::ptr_eq(&zero.0, &one.0));
    }

    /// Check cross-constructor interning for signed four and the positive boundary.
    ///
    /// Unsigned 8/128-bit imports and new(4) must share; signed 8/128-bit imports
    /// and new(-4) must share a different payload. Positive 64 shares across
    /// constructors, whereas two constructions of 65 must be equal in value but
    /// distinct in storage. This samples the pool rather than exhausting every
    /// integer, primitive type or negative boundary.
    #[test]
    fn primitive_small_integer_constructors_share_canonical_storage() {
        let positive_u8 = Rational::from(4_u8);
        let positive_u128 = Rational::from(4_u128);
        let positive_new = Rational::new(4);
        let negative_i8 = Rational::from(-4_i8);
        let negative_i128 = Rational::from(-4_i128);
        let negative_new = Rational::new(-4);

        assert!(Payload::ptr_eq(&positive_u8.0, &positive_u128.0));
        assert!(Payload::ptr_eq(&positive_u8.0, &positive_new.0));
        assert!(Payload::ptr_eq(&negative_i8.0, &negative_i128.0));
        assert!(Payload::ptr_eq(&negative_i8.0, &negative_new.0));
        assert!(!Payload::ptr_eq(&positive_u8.0, &negative_i8.0));

        let upper_boundary = Rational::from(64_u128);
        let repeated_upper_boundary = Rational::new(64);
        assert!(Payload::ptr_eq(
            &upper_boundary.0,
            &repeated_upper_boundary.0
        ));

        let outside_boundary = Rational::from(65_u128);
        let repeated_outside_boundary = Rational::new(65);
        assert_eq!(outside_boundary, repeated_outside_boundary);
        assert!(!Payload::ptr_eq(
            &outside_boundary.0,
            &repeated_outside_boundary.0
        ));
    }

    /// Check exact float-import sharing and three exclusions from the small pool.
    ///
    /// Binary64 imports of both units, four and signed 3/8 must reuse their
    /// canonical handles; binary32 positive 3/8 must share too. The two signs
    /// remain distinct. Four and positive 3/8 must retain the exact-f64-view fact.
    /// Repeated imports of 65, 65/2 and `3 / 2^64` must have distinct payloads,
    /// exercising integer, numerator and denominator-shift limits. This checks
    /// selected finite values, not exceptional imports or a full conversion oracle.
    #[test]
    fn finite_float_imports_reuse_small_canonical_storage() {
        let positive_one = Rational::try_from(1.0_f64).unwrap();
        let negative_one = Rational::try_from(-1.0_f64).unwrap();
        let positive_integer = Rational::try_from(4.0_f64).unwrap();
        let canonical_integer = Rational::from(4_u8);
        let positive_dyadic = Rational::try_from(0.375_f64).unwrap();
        let positive_dyadic_f32 = Rational::try_from(0.375_f32).unwrap();
        let canonical_dyadic = Rational::from_reduced_word_parts(Plus, 3, 8);
        let negative_dyadic = Rational::try_from(-0.375_f64).unwrap();
        let canonical_negative = Rational::from_reduced_word_parts(Minus, 3, 8);

        assert!(Payload::ptr_eq(&positive_one.0, &Rational::one().0));
        assert!(Payload::ptr_eq(&negative_one.0, &Rational::minus_one().0));
        assert!(Payload::ptr_eq(&positive_integer.0, &canonical_integer.0));
        assert!(Payload::ptr_eq(&positive_dyadic.0, &canonical_dyadic.0));
        assert!(Payload::ptr_eq(&positive_dyadic_f32.0, &canonical_dyadic.0));
        assert!(Payload::ptr_eq(&negative_dyadic.0, &canonical_negative.0));
        assert!(!Payload::ptr_eq(&positive_dyadic.0, &negative_dyadic.0));
        assert!(positive_integer.has_exact_f64_view());
        assert!(positive_dyadic.has_exact_f64_view());

        let outside_integer = Rational::try_from(65.0_f64).unwrap();
        let repeated_outside_integer = Rational::try_from(65.0_f64).unwrap();
        let outside_magnitude = Rational::try_from(32.5_f64).unwrap();
        let repeated_outside_magnitude = Rational::try_from(32.5_f64).unwrap();
        let outside_shift = Rational::try_from(3.0_f64 * 2.0_f64.powi(-64)).unwrap();
        let repeated_outside_shift = Rational::try_from(3.0_f64 * 2.0_f64.powi(-64)).unwrap();
        assert!(!Payload::ptr_eq(
            &outside_integer.0,
            &repeated_outside_integer.0
        ));
        assert!(!Payload::ptr_eq(
            &outside_magnitude.0,
            &repeated_outside_magnitude.0
        ));
        assert!(!Payload::ptr_eq(
            &outside_shift.0,
            &repeated_outside_shift.0
        ));
    }

    /// Check borrowed-negation reuse and release of the original large fraction.
    ///
    /// Two negatives of the same noninterned owner must share a payload. After
    /// dropping that owner and both results, its weak observer must no longer
    /// upgrade. This excludes a retained strong cycle keeping this owner alive;
    /// it does not count all allocations or independently check the negative value.
    #[test]
    fn repeated_negation_reuses_exact_storage_without_a_cycle() {
        let value = Rational::fraction(5_000_000_003, 7_000_000_009).unwrap();
        let owner = Payload::downgrade(&value.0);

        let first = -&value;
        let second = -&value;
        assert!(Payload::ptr_eq(&first.0, &second.0));

        drop(value);
        drop(first);
        drop(second);
        assert!(owner.upgrade().is_none());
    }

    /// Require two consumed aliases to reuse one retained negative payload.
    ///
    /// Clones a noninterned large fraction, then negates both owned handles.
    /// Pointer equality checks the shared-owner route; there is no separate
    /// numeric expectation, lifetime assertion or unique-owner mutation check.
    #[test]
    fn shared_owned_negation_reuses_retained_storage() {
        let value = Rational::fraction(5_000_000_003, 7_000_000_009).unwrap();
        let shared = value.clone();

        let first = -value;
        let second = -shared;
        assert!(Payload::ptr_eq(&first.0, &second.0));
    }

    /// Check coexistence when negation initializes an owner's arithmetic cache.
    ///
    /// On the large integer owner, creates negation, reciprocal and two sums
    /// with exact binary64-derived right operands, then repeats every operation.
    /// Each result must reuse its corresponding payload. This checks this
    /// publication order; it does not independently verify values, inspect slot
    /// tags or measure retained memory.
    #[test]
    fn negation_first_cache_still_retains_inverse_and_two_linear_results() {
        let left = Rational::new(5_000_000_000);
        let _shared_left = left.clone();
        let negation = -&left;
        let inverse = left.clone().inverse().unwrap();
        let first_right = Rational::try_from(11.0e-9_f64).unwrap();
        let second_right = Rational::try_from(13.0e-9_f64).unwrap();

        let first = &left + &first_right;
        let second = &left + &second_right;
        let negation_reused = -&left;
        let inverse_reused = left.clone().inverse().unwrap();
        let first_reused = &left + &first_right;
        let second_reused = &left + &second_right;

        assert!(Payload::ptr_eq(&negation.0, &negation_reused.0));
        assert!(Payload::ptr_eq(&inverse.0, &inverse_reused.0));
        assert!(Payload::ptr_eq(&first.0, &first_reused.0));
        assert!(Payload::ptr_eq(&second.0, &second_reused.0));
    }

    /// Guard against reusing a positive sum after consuming and negating its owner.
    ///
    /// First observes and retains `5_000_000_000 + 1/7`, checking warm payload
    /// reuse. After owned negation, adding 1/7 must equal `-34_999_999_999/7`.
    /// The exact expectation detects stale arithmetic evidence for the old sign;
    /// the fixture does not directly assert in-place mutation or inspect cleared slots.
    #[test]
    fn unique_owned_negation_discards_results_for_the_old_sign() {
        let left = Rational::new(5_000_000_000);
        let right = Rational::fraction(1, 7).unwrap();

        let _cold = &left + &right;
        let retained = &left + &right;
        let reused = &left + &right;
        assert!(Payload::ptr_eq(&retained.0, &reused.0));

        let negated = -left;
        assert_eq!(&negated + &right, Rational::fraction(-34_999_999_999_i64, 7).unwrap());
    }

    /// Check warm result sharing for exponents two through five on one large base.
    ///
    /// Each exponent starts with a fresh noninterned fraction, compares the
    /// first two power results by value, then requires the second and third
    /// to share a payload. This exercises the retained-product schedule without
    /// an independent power oracle, a cold/warm pointer inequality assertion,
    /// or a claim about powers outside this range.
    #[test]
    fn repeated_small_power_reuses_the_retained_product_chain() {
        for exponent in 2..=5 {
            let base = Rational::fraction(5_000_000_003, 7_000_000_009).unwrap();

            let cold = base.clone().powi_i64(exponent).unwrap();
            let retained = base.clone().powi_i64(exponent).unwrap();
            let reused = base.powi_i64(exponent).unwrap();

            assert_eq!(cold, retained);
            assert!(Payload::ptr_eq(&retained.0, &reused.0));
        }
    }

    /// Check repeated factor-pair sharing and release of its noninterned owner.
    ///
    /// Compares the first and second reductions by value, then requires both
    /// factor payloads from the second and third calls to match. After dropping
    /// the source and all pairs, its weak observer must expire. No literal pair
    /// or reconstructed product is asserted here, and source release alone is
    /// not a complete allocation-lifetime measurement.
    #[test]
    fn repeated_square_reduction_reuses_exact_factors_without_a_cycle() {
        let value = Rational::fraction(90_000_000_054_i64, 49_000_000_063).unwrap();
        let owner = Payload::downgrade(&value.0);

        let cold = value.clone().extract_square_reduced_retained();
        let retained = value.clone().extract_square_reduced_retained();
        let reused = value.clone().extract_square_reduced_retained();

        assert_eq!(cold, retained);
        assert!(Payload::ptr_eq(&retained.0.0, &reused.0.0));
        assert!(Payload::ptr_eq(&retained.1.0, &reused.1.0));

        drop(value);
        drop(cold);
        drop(retained);
        drop(reused);
        assert!(owner.upgrade().is_none());
    }

    /// Check factor, reciprocal, negative and two-sum reuse after factor retention.
    ///
    /// Calls square reduction twice on a large integer before constructing the
    /// other results. Repeating them must preserve both factor payloads and each
    /// unary/sum payload. The exact float-derived right operands remain distinct;
    /// this fixture checks coexistence for this order without independent value,
    /// slot-layout, cycle-freedom or memory-bound assertions.
    #[test]
    fn square_reduction_first_cache_retains_both_unary_and_linear_pairs() {
        let left = Rational::new(5_000_000_000);
        let _shared_left = left.clone();
        let _cold_reduction = left.clone().extract_square_reduced_retained();
        let reduction = left.clone().extract_square_reduced_retained();
        let inverse = left.clone().inverse().unwrap();
        let negation = -&left;
        let first_right = Rational::try_from(11.0e-9_f64).unwrap();
        let second_right = Rational::try_from(13.0e-9_f64).unwrap();

        let first = &left + &first_right;
        let second = &left + &second_right;
        let reduction_reused = left.clone().extract_square_reduced_retained();
        let inverse_reused = left.clone().inverse().unwrap();
        let negation_reused = -&left;
        let first_reused = &left + &first_right;
        let second_reused = &left + &second_right;

        assert!(Payload::ptr_eq(&reduction.0.0, &reduction_reused.0.0));
        assert!(Payload::ptr_eq(&reduction.1.0, &reduction_reused.1.0));
        assert!(Payload::ptr_eq(&inverse.0, &inverse_reused.0));
        assert!(Payload::ptr_eq(&negation.0, &negation_reused.0));
        assert!(Payload::ptr_eq(&first.0, &first_reused.0));
        assert!(Payload::ptr_eq(&second.0, &second_reused.0));
    }

    /// Pin two dyadic product values and repeated-result payload sharing.
    ///
    /// Requires `(5/4) * (5/2) = 25/8` and `(-11/4) * (1/8) = -11/32`.
    /// Repeating each product on the same operands must share its payload.
    /// Since retained products can also supply these hits, the pointer checks
    /// alone do not isolate canonical-pool lookup as their cause.
    #[test]
    fn small_dyadic_products_share_canonical_storage() {
        let left = Rational::fraction(5, 4).unwrap();
        let right = Rational::fraction(5, 2).unwrap();
        let first = &left * &right;
        let second = &left * &right;
        assert_eq!(first, Rational::fraction(25, 8).unwrap());
        assert!(Payload::ptr_eq(&first.0, &second.0));

        let negative = -Rational::fraction(11, 4).unwrap();
        let eighth = Rational::fraction(1, 8).unwrap();
        let first = &negative * &eighth;
        let second = &negative * &eighth;
        assert_eq!(first, Rational::fraction(-11, 32).unwrap());
        assert!(Payload::ptr_eq(&first.0, &second.0));
    }

    /// Check equal reduced results from different small non-dyadic products.
    ///
    /// Two distinct factorizations of each of 7/5, -5/7 and 63/62 must yield
    /// the expected value and share result storage. This witnesses canonical
    /// sharing across these factorizations, including numerator 63, without
    /// exhausting the pool or measuring its lifetime and allocation cost.
    #[test]
    fn small_general_products_share_canonical_storage() {
        let first =
            Rational::fraction(7, 3).unwrap() * Rational::fraction(3, 5).unwrap();
        let second =
            Rational::fraction(14, 3).unwrap() * Rational::fraction(3, 10).unwrap();
        assert_eq!(first, Rational::fraction(7, 5).unwrap());
        assert!(Payload::ptr_eq(&first.0, &second.0));

        let first =
            Rational::fraction(-5, 3).unwrap() * Rational::fraction(3, 7).unwrap();
        let second =
            Rational::fraction(-5, 2).unwrap() * Rational::fraction(2, 7).unwrap();
        assert_eq!(first, Rational::fraction(-5, 7).unwrap());
        assert!(Payload::ptr_eq(&first.0, &second.0));

        let first =
            Rational::fraction(63, 5).unwrap() * Rational::fraction(5, 62).unwrap();
        let second =
            Rational::fraction(63, 2).unwrap() * Rational::fraction(2, 62).unwrap();
        assert_eq!(first, Rational::fraction(63, 62).unwrap());
        assert!(Payload::ptr_eq(&first.0, &second.0));
    }

    /// Check same-order and reversed-order reuse of nontrivial product payloads.
    ///
    /// Squares the exact binary64 value 1.0e-12 twice, then multiplies a billion
    /// by the exact binary64 value 1.0e-9 in both orders. Pointer equality pins
    /// reuse; no independent product value is asserted. Those float literals
    /// remain their exact binary values, not decimal powers of ten.
    #[test]
    fn products_retain_exact_results_in_both_operand_orders() {
        let value = Rational::try_from(1.0e-12_f64).unwrap();
        let positive = &value * &value;
        let retained_positive = &value * &value;
        assert!(Payload::ptr_eq(&positive.0, &retained_positive.0));

        let left = Rational::new(1_000_000_000);
        let right = Rational::try_from(1.0e-9_f64).unwrap();
        let product = &left * &right;
        let retained = &left * &right;
        let reversed = &right * &left;
        assert!(Payload::ptr_eq(&product.0, &retained.0));
        assert!(Payload::ptr_eq(&product.0, &reversed.0));
    }

    /// Inspect asymmetric primary retention and commutative lookup for one pair.
    ///
    /// After multiplying two large fractions, the left primary product slot
    /// must be occupied and the right empty. Reversing the operands must return
    /// the same product payload. The fixture inspects only these primary slots;
    /// it does not establish a global slot count, retained-byte bound or literal
    /// product expectation.
    #[test]
    fn product_retention_occupies_only_one_primary_slot() {
        let left = Rational::fraction(1_000_000_007, 1_000_000_009).unwrap();
        let right = Rational::fraction(1_000_000_021, 1_000_000_033).unwrap();
        let product = &left * &right;

        assert!(left.product_cache.get().is_some());
        assert!(right.product_cache.get().is_none());
        assert!(Payload::ptr_eq(&product.0, &(&right * &left).0));
    }

    /// Check product reuse after priming both operands with different partners.
    ///
    /// Multiplies each large dyadic operand by its own blocker, then requires
    /// their mutual product to reuse one payload in repeated and reversed order.
    /// This exercises fallback retention after the priming operations, but does
    /// not directly inspect secondary slot tags, assert dispatch counts or
    /// compare with an independent product value.
    #[test]
    fn secondary_product_retention_handles_two_occupied_primary_slots() {
        let left = Rational::fraction(123_456_789_012_345_i64, 1_u64 << 50).unwrap();
        let right = Rational::fraction(234_567_890_123_457_i64, 1_u64 << 49).unwrap();
        let left_blocker = Rational::fraction(345_678_901_234_569_i64, 1_u64 << 48).unwrap();
        let right_blocker = Rational::fraction(456_789_012_345_671_i64, 1_u64 << 47).unwrap();
        let _ = &left * &left_blocker;
        let _ = &right * &right_blocker;

        let product = &left * &right;
        let retained = &left * &right;
        let reversed = &right * &left;
        assert!(Payload::ptr_eq(&product.0, &retained.0));
        assert!(Payload::ptr_eq(&product.0, &reversed.0));
    }

    /// Check sum, directed-difference and product reuse on one operand pair.
    ///
    /// Extra operand clones remain alive, yet the first sum is only an
    /// observation: it must equal the second sum while using a different payload.
    /// The reversed sum reuses the second; subsequent differences and products
    /// also reuse their respective results. This checks coexistence and observed
    /// reuse, not retention caused by cloning alone or independently expected values.
    #[test]
    fn observed_linear_operations_retain_exact_results_without_competing_for_one_slot() {
        let left = Rational::new(1_000_000_000);
        let right = Rational::try_from(1.0e-9_f64).unwrap();
        let _retained_left = left.clone();
        let _retained_right = right.clone();

        let cold_sum = &left + &right;
        let retained_sum = &left + &right;
        let reversed_sum = &right + &left;
        assert_eq!(cold_sum, retained_sum);
        assert!(!Payload::ptr_eq(&cold_sum.0, &retained_sum.0));
        assert!(Payload::ptr_eq(&retained_sum.0, &reversed_sum.0));

        let difference = &left - &right;
        let retained_difference = &left - &right;
        assert!(Payload::ptr_eq(&difference.0, &retained_difference.0));

        let product = &left * &right;
        let retained_product = &left * &right;
        assert!(Payload::ptr_eq(&product.0, &retained_product.0));
    }

    /// Pin the cold/retained/reused transition for separate borrowed sums and differences.
    ///
    /// For each fresh large-operand pair, the first and second values must agree
    /// but their payloads must differ; the third must share the second payload.
    /// This witnesses delayed retention in these sequences, without inspecting
    /// observation bits or proving the behavior of every possible cache state.
    #[test]
    fn borrowed_linear_operations_retain_only_after_reuse_evidence() {
        let left = Rational::new(1_000_000_000);
        let right = Rational::try_from(1.0e-9_f64).unwrap();

        let cold_sum = &left + &right;
        let retained_sum = &left + &right;
        let reused_sum = &left + &right;
        assert_eq!(cold_sum, retained_sum);
        assert!(!Payload::ptr_eq(&cold_sum.0, &retained_sum.0));
        assert!(Payload::ptr_eq(&retained_sum.0, &reused_sum.0));

        let difference_left = Rational::new(2_000_000_000);
        let difference_right = Rational::try_from(3.0e-9_f64).unwrap();
        let cold_difference = &difference_left - &difference_right;
        let retained_difference = &difference_left - &difference_right;
        let reused_difference = &difference_left - &difference_right;
        assert_eq!(cold_difference, retained_difference);
        assert!(!Payload::ptr_eq(
            &cold_difference.0,
            &retained_difference.0
        ));
        assert!(Payload::ptr_eq(
            &retained_difference.0,
            &reused_difference.0
        ));
    }

    /// Check directed-difference reuse while an extra right-hand alias remains live.
    ///
    /// The first and second results must agree in value but differ in payload,
    /// and the third must reuse the second. Despite the fixture name, it does
    /// not inspect which operand owns the retained entry or compare against a
    /// literal difference; both operands receive arithmetic observations.
    #[test]
    fn observed_right_operand_can_retain_a_directed_difference() {
        let left = Rational::new(3_000_000_000);
        let right = Rational::try_from(7.0e-9_f64).unwrap();
        let _shared_right = right.clone();

        let cold = &left - &right;
        let retained = &left - &right;
        let reused = &left - &right;
        assert_eq!(cold, retained);
        assert!(!Payload::ptr_eq(&cold.0, &retained.0));
        assert!(Payload::ptr_eq(&retained.0, &reused.0));
    }

    /// Check two sum results retained around a shared large left operand.
    ///
    /// The first sum must be numerically equal but pointer-distinct from its
    /// second evaluation, whose third evaluation reuses storage. A sum with a
    /// different exact float-derived right operand must already reuse its first
    /// result on repetition. These assertions distinguish the first observation
    /// from later cache admission without asserting internal slot placement.
    #[test]
    fn observed_operand_retains_two_distinct_linear_results() {
        let left = Rational::new(5_000_000_000);
        let _shared_left = left.clone();
        let first_right = Rational::try_from(11.0e-9_f64).unwrap();
        let second_right = Rational::try_from(13.0e-9_f64).unwrap();

        let first = &left + &first_right;
        let second = &left + &second_right;
        let first_reused = &left + &first_right;
        let second_reused = &left + &second_right;
        let first_retained = &left + &first_right;

        assert_eq!(first, first_reused);
        assert!(!Payload::ptr_eq(&first.0, &first_reused.0));
        assert!(Payload::ptr_eq(&first_reused.0, &first_retained.0));
        assert!(Payload::ptr_eq(&second.0, &second_reused.0));
    }

    /// Check reciprocal reuse, reverse identity and release while an inverse survives.
    ///
    /// Two inversions of shared aliases must reuse a payload, and inverting
    /// that reciprocal must recover the original payload. After dropping all
    /// explicit original handles, the original weak observer must expire even
    /// though the reused inverse remains live. This witnesses a nonowning return
    /// relation for this pair, not all cache cycles or an independent reciprocal value.
    #[test]
    fn shared_inverse_is_retained_with_weak_reverse_link() {
        let value = Rational::fraction(5_000_000_003, 7_000_000_009).unwrap();
        let shared = value.clone();

        let inverse = value.clone().inverse().unwrap();
        let reused = shared.clone().inverse().unwrap();
        assert!(Payload::ptr_eq(&inverse.0, &reused.0));

        let reversed = inverse.inverse().unwrap();
        assert!(Payload::ptr_eq(&value.0, &reversed.0));

        let owner = Payload::downgrade(&value.0);
        drop(value);
        drop(shared);
        drop(reversed);
        assert!(owner.upgrade().is_none());
    }

    /// Check that reciprocal-first initialization leaves two sums reusable.
    ///
    /// Keeps a reciprocal of the shared large integer alive, computes sums with
    /// two exact binary64-derived operands, and requires each repeated sum to
    /// share its first payload. The reciprocal itself is not repeated or compared;
    /// this checks the resulting reuse opportunities, not every slot arrangement
    /// or an independent arithmetic result.
    #[test]
    fn inverse_first_cache_still_retains_two_linear_results() {
        let left = Rational::new(5_000_000_000);
        let _shared_left = left.clone();
        let _inverse = left.clone().inverse().unwrap();
        let first_right = Rational::try_from(11.0e-9_f64).unwrap();
        let second_right = Rational::try_from(13.0e-9_f64).unwrap();

        let first = &left + &first_right;
        let second = &left + &second_right;
        let first_reused = &left + &first_right;
        let second_reused = &left + &second_right;

        assert!(Payload::ptr_eq(&first.0, &first_reused.0));
        assert!(Payload::ptr_eq(&second.0, &second_reused.0));
    }

    /// Pin three exact cube roots and three distinct reasons for declining a root.
    ///
    /// Requires roots 3, -3 and 2/3 for 27, -27 and 8/27. A nonperfect cube,
    /// a negative even-root request and degree zero each return `None`; the
    /// Option does not distinguish those reasons. This finite fixture does not
    /// cover degree one, zero radicands or a resource-exhaustion outcome.
    #[test]
    fn perfect_nth_root_detects_exact_rational_roots() {
        assert_eq!(
            Rational::new(27).perfect_nth_root(3),
            Some(Rational::new(3))
        );
        assert_eq!(
            Rational::new(-27).perfect_nth_root(3),
            Some(Rational::new(-3))
        );
        assert_eq!(
            Rational::fraction(8, 27).unwrap().perfect_nth_root(3),
            Some(Rational::fraction(2, 3).unwrap())
        );
        assert_eq!(Rational::new(2).perfect_nth_root(3), None);
        assert_eq!(Rational::new(-16).perfect_nth_root(4), None);
        assert_eq!(Rational::new(16).perfect_nth_root(0), None);
    }

    /// Check selected rational perfect powers, including the zero/unit convention.
    ///
    /// Nine positive classifications include signed integer powers, 8/27 and
    /// `101^7 / 103^7`; five negative classifications include reduced 4/8 and
    /// `101^7 / 103^5`, whose component exponents have no common divisor above one.
    /// The property is existence of a rational base and integer exponent greater
    /// than one, not necessarily an integer base. No base/exponent witness is
    /// returned, and these cases do not cover the implementation's exponent cap.
    #[test]
    fn general_perfect_power_detection_matches_integer_definition() {
        for value in [
            Rational::zero(),
            Rational::one(),
            Rational::new(-1),
            Rational::new(64),
            Rational::new(729),
            Rational::new(-27),
            Rational::new(-512),
            Rational::fraction(8, 27).unwrap(),
            Rational::fraction(101_i64.pow(7), 103_u64.pow(7)).unwrap(),
        ] {
            assert!(value.is_perfect_power(), "expected {value} to be a perfect power");
        }
        for value in [
            Rational::new(2),
            Rational::new(12),
            Rational::new(-16),
            Rational::fraction(4, 8).unwrap(),
            Rational::fraction(101_i64.pow(7), 103_u64.pow(5)).unwrap(),
        ] {
            assert!(!value.is_perfect_power(), "expected {value} not to be a perfect power");
        }
    }

    /// Pin one multiplicity rejection and one exact prime-root success event.
    ///
    /// Inside recording, 12 must fail perfect-power recognition and
    /// `101^7 / 103^7` must pass. The two named terminal paths must each occur
    /// once. Candidate-root attempts, iteration counts and total cost are not
    /// asserted, so terminal event counts are not a work bound.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn general_perfect_power_paths_are_traced() {
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert!(!Rational::new(12).is_perfect_power());
            assert!(
                Rational::fraction(101_i64.pow(7), 103_u64.pow(7))
                    .unwrap()
                    .is_perfect_power()
            );
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "perfect-power",
                "factor-multiplicity-reject"
            ),
            1
        );
        assert_eq!(
            trace.path_count(
                "rational_algorithm",
                "perfect-power",
                "prime-root-exact"
            ),
            1
        );
    }

    /// Check fraction-format preference for two terminating ratios and one third.
    ///
    /// Parsed 7.125 and 4/8 must not prefer fraction presentation; parsed 2/6
    /// must prefer it. This exercises value-based decimal termination after
    /// parsing, without asserting display text or permitting rounding.
    #[test]
    fn decimal() {
        let decimal: Rational = "7.125".parse().unwrap();
        assert!(!decimal.prefer_fraction());
        let half: Rational = "4/8".parse().unwrap();
        assert!(!half.prefer_fraction());
        let third: Rational = "2/6".parse().unwrap();
        assert!(third.prefer_fraction());
    }

    /// A reduced denominator d with b bits terminates in decimal exactly
    /// when it divides 10^b. No factor of two or five can occur more than b
    /// times in d. Compare that independent criterion with both signs and
    /// unreduced input across word, shift and repeated block boundaries.
    #[test]
    fn decimal_termination_matches_exact_power_of_ten_divisibility() {
        assert!(!Rational::zero().prefer_fraction());
        for twos in [0_u32, 1, 63, 64, 65, 129, 4096] {
            for fives in [0_u32, 1, 26, 27, 28, 53, 54, 55, 240] {
                for cofactor in [1_u64, 3, 7, u64::MAX] {
                    let denominator = (BigUint::from(5_u8).pow(fives) * cofactor) << twos;
                    let places = u32::try_from(denominator.bits()).unwrap();
                    let repeats = !(BigUint::from(10_u8).pow(places) % &denominator).is_zero();
                    for sign in [Plus, Minus] {
                        let reduced = Rational::from_parts_raw(
                            sign,
                            BigUint::one(),
                            denominator.clone(),
                        );
                        let lazy = Rational::from_parts_raw_unreduced(
                            sign,
                            7_u8.into(),
                            &denominator * 7_u8,
                        );
                        for value in [reduced, lazy] {
                            assert_eq!(
                                value.prefer_fraction(),
                                repeats,
                                "{twos} {fives} {cofactor}"
                            );
                            assert_eq!(crate::Real::from(value).prefer_fraction(), repeats);
                        }
                    }
                }
            }
        }
        assert!(!crate::Real::pi().prefer_fraction());
    }

    /// Canonical and unreduced inputs must distinguish two and one half
    /// from three, one third, negative values and nonintegral powers of two.
    /// A signed minimum is an integer outside the conservative 63-bit flag.
    #[test]
    fn canonical_magnitude_checks_preserve_sign_and_width_boundaries() {
        for sign in [Plus, Minus] {
            for (n, d) in [(2_u8, 1_u8), (3, 1), (1, 2), (1, 3), (1, 4), (2, 3)] {
                let value =
                    Rational::from_parts_raw_unreduced(sign, (5 * n).into(), (5 * d).into());
                assert_eq!(value.is_two(), sign == Plus && (n, d) == (2, 1));
                assert_eq!(value.is_one_half(), sign == Plus && (n, d) == (1, 2));
                assert_eq!(value.is_integer(), d == 1);
                assert_eq!(value.integer_magnitude().cloned(), (d == 1).then(|| n.into()));
                let facts = value.detailed_rational_facts();
                assert_eq!(facts.exact_integer, d == 1);
                assert_eq!(facts.exact_dyadic, d.is_power_of_two());
            }
        }
        let min = Rational::new(i64::MIN);
        let facts = min.detailed_rational_facts();
        assert!(facts.exact_integer && facts.exact_dyadic && facts.power_of_two);
        assert!(!facts.exact_small_integer_i64);
        assert_eq!(min.to_integer_i64(), None);
        assert_eq!(min.to_big_integer(), Some(i64::MIN.into()));
    }

    /// Cold even denominators pass the cheap filter. Once an exact query
    /// resolves the denominator, reuse that result without another scan.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn dyadic_prefilter_preserves_cold_and_learned_decisions() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        for d in [1_u8, 2, 3, 4, 6, 10, 64] {
            let value = Rational::from_parts_raw(Plus, BigUint::one(), d.into());
            reset();
            with_recording(|| {
                assert_eq!(
                    value.denominator_could_be_dyadic(),
                    d == 1 || d.is_multiple_of(2)
                );
                assert_eq!(value.is_dyadic(), d.is_power_of_two());
                assert_eq!(value.denominator_could_be_dyadic(), d.is_power_of_two());
                assert_eq!(value.is_dyadic(), d.is_power_of_two());
            });
            let trace = take_trace();
            for path in ["dyadic-learned", "dyadic-prefilter-hit", "dyadic-hit"] {
                assert_eq!(trace.path_count("rational", "retained-facts", path), 1);
            }
            assert_eq!(trace.operation_count("rational", "retained-facts"), 3);
            assert_eq!(trace.rational.temporary_rationals, 0);
        }
    }

    /// Pin signed binary-scale recognition for three powers and three declines.
    ///
    /// Checks 8, 1/8 and reduced -4/32 against literal exponent/sign pairs;
    /// 7/8, 5/6 and zero must return `None`. These small values do not exercise
    /// exponent-range failure, which also uses `None`, or marked lazy storage.
    #[test]
    fn power_of_two_shift_detects_only_power_of_two_ratios() {
        assert_eq!(
            Rational::fraction(8, 1).unwrap().power_of_two_shift(),
            Some((3, Plus))
        );
        assert_eq!(
            Rational::fraction(1, 8).unwrap().power_of_two_shift(),
            Some((-3, Plus))
        );
        assert_eq!(
            Rational::fraction(-4, 32).unwrap().power_of_two_shift(),
            Some((-3, Minus))
        );
        assert_eq!(Rational::fraction(7, 8).unwrap().power_of_two_shift(), None);
        assert_eq!(Rational::fraction(5, 6).unwrap().power_of_two_shift(), None);
        assert_eq!(Rational::zero().power_of_two_shift(), None);
    }

    /// Compare unit-step helpers with generic arithmetic on seven signed values.
    ///
    /// Zero, both units and positive/negative 7/4 and 3/5 cover cancellation
    /// and sign crossings. Generic addition/subtraction are shared authority
    /// and can route to the same helpers; this agreement is not an independent
    /// oracle or an assertion that no reduction work occurred.
    #[test]
    fn add_and_subtract_one_helpers_match_generic_arithmetic() {
        for value in [
            Rational::zero(),
            Rational::one(),
            Rational::new(-1),
            Rational::fraction(7, 4).unwrap(),
            Rational::fraction(3, 5).unwrap(),
            Rational::fraction(-7, 4).unwrap(),
            Rational::fraction(-3, 5).unwrap(),
        ] {
            assert_eq!(value.add_one(), value.clone() + Rational::one());
            assert_eq!(value.subtract_one(), value.clone() - Rational::one());
        }
    }

    /// Pin small mixed-sign sums and differences plus one wide cancellation chain.
    ///
    /// For -17/30 and 11/42, requires the literal results -32/105 and -29/35.
    /// Then adds 11/42 to `2^200` and subtracts that integer to recover 11/42.
    /// This checks small results and wide composition separately; it does not
    /// force two implementations to evaluate the same operands or assert paths.
    #[test]
    fn word_sized_add_sub_matches_arbitrary_precision_fallback() {
        let left = Rational::fraction(-17, 30).unwrap();
        let right = Rational::fraction(11, 42).unwrap();
        assert_eq!(&left + &right, Rational::fraction(-32, 105).unwrap());
        assert_eq!(&left - &right, Rational::fraction(-29, 35).unwrap());

        let huge = Rational::from_bigint(BigInt::from(1_u8) << 200);
        assert_eq!(&huge + &right - &huge, right);
    }

    /// Check small product/quotient literals and wide reciprocal identities.
    ///
    /// Pins multiplication and division of -17/30 by 11/42. Ratios built from
    /// `2^80` and its predecessor, then values based on `2^200`, exercise inverse,
    /// unit and cancellation identities, including parsed reciprocal fractions.
    /// All divisors are nonzero. Large operands do not force the general kernel:
    /// unit, equal-magnitude or reciprocal shortcuts can satisfy these assertions.
    /// No matched fallback comparison or dispatch count is asserted.
    #[test]
    fn word_sized_mul_div_matches_arbitrary_precision_fallback() {
        let left = Rational::fraction(-17, 30).unwrap();
        let right = Rational::fraction(11, 42).unwrap();
        assert_eq!(&left * &right, Rational::fraction(-187, 1260).unwrap());
        assert_eq!(&left / &right, Rational::fraction(-119, 55).unwrap());

        let a = BigUint::one() << 80_usize;
        let b = &a - BigUint::one();
        let ratio = Rational::from_bigint_fraction(BigInt::from(a.clone()), b.clone()).unwrap();
        let reciprocal =
            Rational::from_bigint_fraction(BigInt::from(b), a).unwrap();
        assert_eq!(&ratio * &reciprocal, Rational::one());
        assert_eq!(&ratio / &ratio, Rational::one());

        let huge = Rational::from_bigint(BigInt::from(1_u8) << 200);
        assert_eq!(&huge * &right / &huge, right);
        assert_eq!(&huge * Rational::one(), huge);
        assert_eq!(&huge / &huge, Rational::one());

        let huge_ratio: Rational = format!("{}/3", BigInt::from(1_u8) << 200)
            .parse()
            .unwrap();
        let huge_reciprocal: Rational = format!("3/{}", BigInt::from(1_u8) << 200)
            .parse()
            .unwrap();
        assert_eq!(&huge_ratio * &huge_reciprocal, Rational::one());
    }

    /// Compare two already-coprime native-part constructions with reduced fractions.
    ///
    /// Uses adjacent magnitudes around `u64::MAX` and an odd numerator above
    /// `2^100` over `2^99`. Each private reduced-word result must equal the
    /// general BigInt/BigUint fraction constructor's result. This checks exact
    /// values, not raw limb layout, cache state or validation of noncoprime inputs.
    #[test]
    fn reduced_word_construction_preserves_narrow_and_wide_parts() {
        for (magnitude, denominator) in [
            (
                u128::from(u64::MAX),
                u128::from(u64::MAX).saturating_sub(1),
            ),
            ((1_u128 << 100) + 3, 1_u128 << 99),
        ] {
            let expected = Rational::from_bigint_fraction(
                BigInt::from(magnitude),
                BigUint::from(denominator),
            )
            .unwrap();
            assert_eq!(
                Rational::from_reduced_word_parts(Plus, magnitude, denominator),
                expected
            );
        }
    }

    /// Require one trace label for each of seven odd-denominator classes.
    ///
    /// Constructs `1/d` for 25, 27, 49, 75, 11, 65537 and `2^65 + 1`, then
    /// requires one event per named power, smoothness or width class. Results
    /// are discarded and numerator one needs no cancellation; the test checks
    /// classification events, not quotient values or seven distinct algorithms.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn word_reduction_trace_classifies_odd_denominator_shapes() {
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            for denominator in [
                25_u128,
                27,
                49,
                75,
                11,
                65_537,
                (1_u128 << 65) + 1,
            ] {
                let _ = Rational::from_word_magnitude_difference(1, 0, denominator);
            }
        });
        let trace = crate::dispatch_trace::take_trace();
        for path in [
            "power-of-five-denominator",
            "power-of-three-denominator",
            "power-of-seven-denominator",
            "mixed-357-smooth-denominator",
            "other-small-odd-denominator",
            "other-word-odd-denominator",
            "other-wide-odd-denominator",
        ] {
            assert_eq!(
                trace.path_count("rational", "word-reduction", path),
                1,
                "missing {path}"
            );
        }
    }

    /// Pin the inclusive absolute-magnitude comparison against eight.
    ///
    /// Requires false for 7, 15/2 and zero, and true for 8, -9 and reduced 16/2.
    /// The negative case checks magnitude rather than signed ordering. Only
    /// exponent three is tested; no general exponent or allocation bound follows.
    #[test]
    fn magnitude_at_least_power_of_two_handles_threshold_boundaries() {
        assert!(
            !Rational::fraction(7, 1)
                .unwrap()
                .magnitude_at_least_power_of_two(3)
        );
        assert!(
            Rational::fraction(8, 1)
                .unwrap()
                .magnitude_at_least_power_of_two(3)
        );
        assert!(
            Rational::fraction(-9, 1)
                .unwrap()
                .magnitude_at_least_power_of_two(3)
        );
        assert!(
            !Rational::fraction(15, 2)
                .unwrap()
                .magnitude_at_least_power_of_two(3)
        );
        assert!(
            Rational::fraction(16, 2)
                .unwrap()
                .magnitude_at_least_power_of_two(3)
        );
        assert!(!Rational::zero().magnitude_at_least_power_of_two(3));
    }

    /// Compare exact binary magnitude with a floating reference on a small grid.
    ///
    /// For all 16384 positive ratios with numerator and denominator in 1..=128,
    /// compares with binary64 division followed by log2 and floor. This reference
    /// is approximate and platform-dependent, not an independent exact oracle
    /// for arbitrary boundary inputs. Zero, signs and exponent-range failure are absent.
    #[test]
    fn exact_msd_matches_f64_floor_for_small_rationals() {
        for numerator in 1..=128 {
            for denominator in 1..=128 {
                let rational = Rational::fraction(numerator, denominator).unwrap();
                let expected = ((numerator as f64) / (denominator as f64))
                    .log2()
                    .floor() as i32;
                assert_eq!(rational.msd_exact(), Some(expected));
            }
        }
    }

    /// Pin exact binades at a binary power, its predecessor and its reciprocal.
    ///
    /// Requires 4096 for `2^4096`, 4095 for `2^4096 - 1`, and -4096 for
    /// `1 / 2^4096`. Integer-constructed inputs and literal exponents avoid a
    /// floating reference here; the fixture does not cover every boundary or
    /// instrument allocation and internal dispatch.
    #[test]
    fn exact_msd_handles_large_shift_boundaries_without_rounding() {
        let power = BigUint::one() << 4096usize;
        let exact = Rational::from_fraction_parts(Plus, power.clone(), BigUint::one());
        let below = Rational::from_fraction_parts(Plus, &power - BigUint::one(), BigUint::one());
        let reciprocal = Rational::from_fraction_parts(Plus, BigUint::one(), power);

        assert_eq!(exact.msd_exact(), Some(4096));
        assert_eq!(below.msd_exact(), Some(4095));
        assert_eq!(reciprocal.msd_exact(), Some(-4096));
    }

    /// Check learned exponent encoding and the encoder's upper boundary.
    ///
    /// A raw reduced `3 / 2^300` starts with an empty exponent field. Querying
    /// must return 300, store 301 in the field and return 300 again. The largest
    /// encodable exponent maps to the full mask; the next maps to zero. These
    /// last assertions test encoding alone, without allocating those denominators
    /// or treating an unencodable exponent as non-dyadic.
    #[test]
    fn dyadic_denominator_shift_is_retained() {
        let value =
            Rational::from_parts_raw(Plus, BigUint::from(3_u8), BigUint::one() << 300usize);
        assert_eq!(
            value
                .retained_facts
                .load(std::sync::atomic::Ordering::Relaxed)
                & RETAINED_DYADIC_SHIFT_MASK,
            0
        );

        assert_eq!(value.dyadic_denominator_shift(), Some(300));
        let retained = value
            .retained_facts
            .load(std::sync::atomic::Ordering::Relaxed);
        assert_eq!(
            (retained & RETAINED_DYADIC_SHIFT_MASK) >> RETAINED_DYADIC_SHIFT_OFFSET,
            301
        );
        assert_eq!(value.dyadic_denominator_shift(), Some(300));

        assert_eq!(
            Rational::encoded_dyadic_denominator_shift(RETAINED_DYADIC_SHIFT_MAX),
            RETAINED_DYADIC_SHIFT_MASK
        );
        assert_eq!(
            Rational::encoded_dyadic_denominator_shift(RETAINED_DYADIC_SHIFT_MAX + 1),
            0
        );
    }

    /// Check conversion and dyadic evidence for four selected representation states.
    ///
    /// For `3 / 2^300`, pins the float value, known/dyadic bits and exponent-plus-one
    /// encoding, then requires the complete fact word to remain stable on reuse.
    /// For 2/3, pins the rounded quotient and known-nondyadic fields. Marked 6/8
    /// must convert to 0.75 and expose exponent encoding three on its canonical
    /// owner; a fresh raw zero must convert to zero without learning any facts.
    /// The broad name does not cover every encoding, sign or representation, and
    /// lossy success alone is not a retained proof of exact float representability.
    #[test]
    fn lossy_view_preserves_every_retained_dyadic_fact_path() {
        let dyadic =
            Rational::from_parts_raw(Plus, BigUint::from(3_u8), BigUint::one() << 300usize);
        assert_eq!(dyadic.to_f64_lossy(), Some(3.0 * 2.0_f64.powi(-300)));
        let dyadic_facts = dyadic
            .retained_facts
            .load(std::sync::atomic::Ordering::Relaxed);
        assert_eq!(
            dyadic_facts & (RETAINED_DYADIC_KNOWN | RETAINED_DYADIC_VALUE),
            RETAINED_DYADIC_KNOWN | RETAINED_DYADIC_VALUE
        );
        assert_eq!(
            (dyadic_facts & RETAINED_DYADIC_SHIFT_MASK) >> RETAINED_DYADIC_SHIFT_OFFSET,
            301
        );
        assert_eq!(dyadic.to_f64_lossy(), Some(3.0 * 2.0_f64.powi(-300)));
        assert_eq!(
            dyadic
                .retained_facts
                .load(std::sync::atomic::Ordering::Relaxed),
            dyadic_facts
        );

        let non_dyadic =
            Rational::from_parts_raw(Plus, BigUint::from(2_u8), BigUint::from(3_u8));
        assert_eq!(non_dyadic.to_f64_lossy(), Some(2.0 / 3.0));
        let non_dyadic_facts = non_dyadic
            .retained_facts
            .load(std::sync::atomic::Ordering::Relaxed);
        assert_ne!(non_dyadic_facts & RETAINED_DYADIC_KNOWN, 0);
        assert_eq!(
            non_dyadic_facts & (RETAINED_DYADIC_VALUE | RETAINED_DYADIC_SHIFT_MASK),
            0
        );
        assert_eq!(non_dyadic.to_f64_lossy(), Some(2.0 / 3.0));

        let unreduced = Rational::from_parts_raw_unreduced(
            Plus,
            BigUint::from(6_u8),
            BigUint::from(8_u8),
        );
        assert_eq!(unreduced.to_f64_lossy(), Some(0.75));
        let canonical_facts = unreduced
            .canonicalized_ref()
            .retained_facts
            .load(std::sync::atomic::Ordering::Relaxed);
        assert_eq!(
            (canonical_facts & RETAINED_DYADIC_SHIFT_MASK) >> RETAINED_DYADIC_SHIFT_OFFSET,
            3
        );

        let zero = Rational::from_parts_raw(NoSign, BigUint::zero(), BigUint::one());
        assert_eq!(zero.to_f64_lossy(), Some(0.0));
        assert_eq!(
            zero.retained_facts
                .load(std::sync::atomic::Ordering::Relaxed),
            0
        );
    }

    /// Distinguish a reduced dyadic exponent from a declined lazy-state probe.
    ///
    /// Repeated queries of raw reduced `3 / 2^300` return 300; 2/3 returns `None`.
    /// Marked 6/8 also returns `None` from the reduced-only probe, although the
    /// canonicalizing query then returns two. Finally, multiplying marked
    /// `6 / 2^200` by reduced `5 / 2^200` must equal `15 / 2^399`.
    /// This checks selected representation paths and subsequent exact consumption,
    /// not every raw state or absence of allocation during the declined probe.
    #[test]
    fn reduced_dyadic_shift_probe_preserves_every_representation_path() {
        let dyadic =
            Rational::from_parts_raw(Plus, BigUint::from(3_u8), BigUint::one() << 300usize);
        assert_eq!(
            dyadic.dyadic_denominator_shift_if_reduced(),
            Some(300)
        );
        assert_eq!(
            dyadic.dyadic_denominator_shift_if_reduced(),
            Some(300)
        );

        let non_dyadic = Rational::fraction(2, 3).unwrap();
        assert_eq!(
            non_dyadic.dyadic_denominator_shift_if_reduced(),
            None
        );

        let unreduced = Rational::from_parts_raw_unreduced(
            Plus,
            BigUint::from(6_u8),
            BigUint::from(8_u8),
        );
        assert_eq!(
            unreduced.dyadic_denominator_shift_if_reduced(),
            None
        );
        assert_eq!(unreduced.dyadic_denominator_shift(), Some(2));

        let wide_unreduced = Rational::from_parts_raw_unreduced(
            Plus,
            BigUint::from(6_u8),
            BigUint::one() << 200usize,
        );
        let wide_dyadic = Rational::from_parts_raw(
            Plus,
            BigUint::from(5_u8),
            BigUint::one() << 200usize,
        );
        let expected = Rational::from_bigint_fraction(
            BigInt::from(15_u8),
            BigUint::one() << 399usize,
        )
        .unwrap();
        assert_eq!(wide_unreduced * wide_dyadic, expected);
    }

    /// Pin four dyadic addition/subtraction values, including exact cancellation.
    ///
    /// For 3/8 and 5/16, requires sum 11/16, directed differences 1/16 and -1/16,
    /// and zero from self-subtraction. Rational equality checks these exact values;
    /// it does not directly inspect raw stored coprimality or prove shift-only reduction.
    #[test]
    fn dyadic_add_sub_stay_reduced() {
        let three_eighths = Rational::fraction(3, 8).unwrap();
        let five_sixteenths = Rational::fraction(5, 16).unwrap();

        assert_eq!(
            &three_eighths + &five_sixteenths,
            Rational::fraction(11, 16).unwrap()
        );
        assert_eq!(
            &three_eighths - &five_sixteenths,
            Rational::fraction(1, 16).unwrap()
        );
        assert_eq!(
            &five_sixteenths - &three_eighths,
            Rational::fraction(-1, 16).unwrap()
        );
        assert_eq!(&three_eighths - &three_eighths, Rational::zero());
    }

    /// Compare wide signed dyadic sums and differences with aligned integer references.
    ///
    /// Six denominator exponents on each side and both signs give 144 operand
    /// pairs with odd numerators above `2^180`. Aligns signed BigInts explicitly
    /// before using the general fraction constructor for each expected value;
    /// that constructor remains shared normalization authority. A separate
    /// self-subtraction must yield zero. No dispatch or raw-layout assertion is made.
    #[test]
    fn wide_dyadic_add_sub_matches_fraction_construction() {
        let magnitude = (BigUint::one() << 180_usize) + 3_u8;
        for left_shift in [0_u64, 1, 127, 128, 255, 300] {
            for right_shift in [0_u64, 1, 127, 128, 255, 300] {
                let common_shift = left_shift.max(right_shift);
                for left_sign in [Plus, Minus] {
                    for right_sign in [Plus, Minus] {
                        let left_magnitude = &magnitude + BigUint::from(left_shift * 2);
                        let right_magnitude =
                            &magnitude + BigUint::from(right_shift * 2 + 2);
                        let left = Rational::from_parts_raw(
                            left_sign,
                            left_magnitude.clone(),
                            BigUint::one() << usize::try_from(left_shift).unwrap(),
                        );
                        let right = Rational::from_parts_raw(
                            right_sign,
                            right_magnitude.clone(),
                            BigUint::one() << usize::try_from(right_shift).unwrap(),
                        );
                        let signed = |sign, value: BigUint| match sign {
                            Plus => BigInt::from(value),
                            Minus => -BigInt::from(value),
                            NoSign => BigInt::zero(),
                        };
                        let left_aligned = left_magnitude
                            << usize::try_from(common_shift - left_shift).unwrap();
                        let right_aligned = right_magnitude
                            << usize::try_from(common_shift - right_shift).unwrap();
                        let left_integer = signed(left_sign, left_aligned);
                        let right_integer = signed(right_sign, right_aligned);
                        let denominator = BigUint::one()
                            << usize::try_from(common_shift).unwrap();
                        let expected_sum = Rational::from_bigint_fraction(
                            &left_integer + &right_integer,
                            denominator.clone(),
                        )
                        .unwrap();
                        let expected_difference = Rational::from_bigint_fraction(
                            &left_integer - &right_integer,
                            denominator,
                        )
                        .unwrap();

                        assert_eq!(&left + &right, expected_sum);
                        assert_eq!(&left - &right, expected_difference);
                    }
                }
            }
        }

        let value = Rational::from_parts_raw(
            Plus,
            (BigUint::one() << 180_usize) + 3_u8,
            BigUint::one() << 300_usize,
        );
        assert_eq!(&value - &value, Rational::zero());
    }

    /// Pin wide-dyadic dispatch and zero general-GCD events in two recording windows.
    ///
    /// The first window adds and subtracts reduced wide inputs, requiring one
    /// wide-dyadic event per operation and no rational GCD; it discards results.
    /// The second subtracts a negative operand from marked `6 / 2^300`, checks
    /// an aligned-integer fraction reference, and requires one lazy canonicalization,
    /// one wide-dyadic subtraction and no rational GCD. These event counts do not
    /// measure total work or independently inspect every reduction instruction.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn wide_dyadic_add_sub_uses_shift_only_reduction() {
        let left = Rational::from_parts_raw(
            Plus,
            (BigUint::one() << 180_usize) + 3_u8,
            BigUint::one() << 300_usize,
        );
        let right = Rational::from_parts_raw(
            Minus,
            (BigUint::one() << 181_usize) + 5_u8,
            BigUint::one() << 255_usize,
        );
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            let _ = &left + &right;
            let _ = &left - &right;
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(trace.path_count("rational", "add", "wide-dyadic"), 1);
        assert_eq!(trace.path_count("rational", "sub", "wide-dyadic"), 1);
        assert_eq!(trace.rational.gcds, 0);

        let unreduced = Rational::from_parts_raw_unreduced(
            Plus,
            BigUint::from(6_u8),
            BigUint::one() << 300_usize,
        );
        let expected = Rational::from_bigint_fraction(
            BigInt::from(6_u8)
                + (BigInt::from_biguint(Plus, right.numerator.clone()) << 45_usize),
            BigUint::one() << 300_usize,
        )
        .unwrap();
        crate::dispatch_trace::reset();
        let actual = crate::dispatch_trace::with_recording(|| &unreduced - &right);
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(actual, expected);
        // Canonicalize the lazy dyadic once using shifts, then reuse the
        // ordinary reduced-input kernel without any general GCD.
        assert_eq!(trace.path_count("rational", "canonicalization", "lazy-internal-coordinate"), 1);
        assert_eq!(trace.path_count("rational", "sub", "wide-dyadic"), 1);
        assert_eq!(trace.rational.gcds, 0);
    }

    /// Pin six signed integer/fraction combinations and their canonical denominator.
    ///
    /// Combines 3/8 with positive or negative five in the listed addition and
    /// subtraction orders. Every result must match its literal fraction and
    /// report denominator eight. The accessor observes canonical parts; it does
    /// not establish raw-storage identity or absence of intermediate reduction.
    #[test]
    fn integer_add_sub_preserves_reduced_fraction_denominator() {
        let three_eighths = Rational::fraction(3, 8).unwrap();
        let five = Rational::from(5_u8);
        let negative_five = Rational::from(-5_i8);

        for (actual, expected) in [
            (&three_eighths + &five, Rational::fraction(43, 8).unwrap()),
            (&five + &three_eighths, Rational::fraction(43, 8).unwrap()),
            (&three_eighths - &five, Rational::fraction(-37, 8).unwrap()),
            (&five - &three_eighths, Rational::fraction(37, 8).unwrap()),
            (
                &three_eighths + &negative_five,
                Rational::fraction(-37, 8).unwrap(),
            ),
            (
                &negative_five - &three_eighths,
                Rational::fraction(-43, 8).unwrap(),
            ),
        ] {
            assert_eq!(actual, expected);
            assert_eq!(actual.denominator(), &BigUint::from(8_u8));
        }
    }

    /// Check common reduced denominators independently of sign and value.
    ///
    /// 3/10 shares its denominator with -7/10 and constructed 6/20, but not 1/3.
    /// The fraction constructor has already reduced 6/20; this fixture does not
    /// exercise lazy canonicalization or equate a shared denominator with equality.
    #[test]
    fn same_denominator_reports_reduced_common_scale() {
        let a = Rational::fraction(3, 10).unwrap();
        let b = Rational::fraction(-7, 10).unwrap();
        let reduced = Rational::fraction(6, 20).unwrap();
        let c = Rational::fraction(1, 3).unwrap();

        assert!(a.same_denominator(&b));
        assert!(a.same_denominator(&reduced));
        assert!(!a.same_denominator(&c));
    }

    /// Compare a four-lane mixed rational dot product with expanded arithmetic.
    ///
    /// Includes positive and negative products and a zero lane whose other
    /// factor has denominator nineteen. The reference multiplies and adds with
    /// the ordinary rational operators, so it checks aggregate agreement rather
    /// than independent scalar correctness, a particular schedule or GCD counts.
    #[test]
    fn dot_products_match_pairwise_arithmetic() {
        let left = [
            Rational::fraction(3, 8).unwrap(),
            Rational::fraction(-5, 16).unwrap(),
            Rational::zero(),
            Rational::fraction(7, 10).unwrap(),
        ];
        let right = [
            Rational::fraction(11, 32).unwrap(),
            Rational::fraction(13, 64).unwrap(),
            Rational::fraction(17, 19).unwrap(),
            Rational::fraction(-23, 25).unwrap(),
        ];
        let expected = &(&left[0] * &right[0])
            + &(&left[1] * &right[1])
            + &(&left[2] * &right[2])
            + &(&left[3] * &right[3]);

        assert_eq!(
            Rational::dot_products(
                [&left[0], &left[1], &left[2], &left[3]],
                [&right[0], &right[1], &right[2], &right[3]],
            ),
            expected
        );
    }

    /// Check a signed three-lane dyadic dot against expanded products.
    ///
    /// Requires both rational equality with the ordinary multiply/add expression
    /// and dyadic classification of the result. This checks value and denominator
    /// family without asserting which accumulator ran or inspecting raw reduction.
    #[test]
    fn dot_products_preserve_dyadic_exactness() {
        let left = [
            Rational::fraction(1, 8).unwrap(),
            Rational::fraction(3, 16).unwrap(),
            Rational::fraction(-5, 32).unwrap(),
        ];
        let right = [
            Rational::fraction(7, 4).unwrap(),
            Rational::fraction(-11, 8).unwrap(),
            Rational::fraction(13, 16).unwrap(),
        ];

        let dot = Rational::dot_products(
            [&left[0], &left[1], &left[2]],
            [&right[0], &right[1], &right[2]],
        );
        assert!(dot.is_dyadic());
        assert_eq!(
            dot,
            &(&left[0] * &right[0]) + &(&left[1] * &right[1]) + &(&left[2] * &right[2])
        );
    }

    /// Check native accumulation with a wide scale and decline on an oversized factor.
    ///
    /// A supplied plan for `3 / 2^200` times five and seven must materialize a
    /// result matching the general dot with canonical denominator `2^198`.
    /// A separate factor `2^130` cannot enter u128 numerator storage: the private
    /// word attempt must return `None`, while the general dot must match expanded
    /// arithmetic. That decline is tier ineligibility, not exhausted total resources.
    #[test]
    fn dyadic_dot_word_accumulator_handles_wide_denominators_and_falls_back() {
        let tiny = Rational::from_reduced_dyadic_word(Plus, 3, 200);
        let five = Rational::from(5_u8);
        let seven = Rational::from(7_u8);
        let word = Rational::dot_products_dyadic_words(
            [&tiny, &tiny],
            [&five, &seven],
            [Plus, Plus],
            [200, 200],
            200,
        )
        .unwrap();
        assert_eq!(word, Rational::dot_products([&tiny, &tiny], [&five, &seven]));
        assert_eq!(word.denominator(), &(BigUint::one() << 198));

        let too_wide = Rational::from_unsigned_integer(BigUint::one() << 130);
        assert!(Rational::dot_products_dyadic_words(
            [&too_wide, &five],
            [&seven, &tiny],
            [Plus, Plus],
            [0, 200],
            200,
        )
        .is_none());
        assert_eq!(
            Rational::dot_products([&too_wide, &five], [&seven, &tiny]),
            &too_wide * &seven + &five * &tiny
        );
    }

    /// Check signed square subtraction and wide alignment in the stack accumulator.
    ///
    /// The explicit private sign plan subtracts the square of `u128::MAX - 2`
    /// from that of `u128::MAX`, despite both input magnitudes being positive.
    /// A second plan aligns a large integer product with `15 / 2^120`; both
    /// results must match expanded arithmetic and the latter canonical numerator
    /// must have at least 350 bits. This tests selected borrow/alignment cases,
    /// not every limb carry, plan validation or allocation-free materialization.
    #[test]
    fn dyadic_dot_stack_accumulator_handles_wide_products_alignment_and_borrow() {
        let largest = Rational::from_unsigned_integer(BigUint::from(u128::MAX));
        let nearby = Rational::from_unsigned_integer(BigUint::from(u128::MAX - 2));
        let difference = Rational::dot_products_dyadic_stack(
            [&largest, &nearby],
            [&largest, &nearby],
            [Plus, Minus],
            [0, 0],
            0,
        )
        .unwrap();
        assert_eq!(
            difference,
            &largest * &largest - &nearby * &nearby
        );

        let wide_left = Rational::from_unsigned_integer(BigUint::from((1_u128 << 119) + 1));
        let wide_right = Rational::from_unsigned_integer(BigUint::from((1_u128 << 117) + 3));
        let tiny_left = Rational::from_bigint_fraction(
            BigInt::from(3_u8),
            BigUint::one() << 60_usize,
        )
        .unwrap();
        let tiny_right = Rational::from_bigint_fraction(
            BigInt::from(5_u8),
            BigUint::one() << 60_usize,
        )
        .unwrap();
        let aligned = Rational::dot_products_dyadic_stack(
            [&wide_left, &tiny_left],
            [&wide_right, &tiny_right],
            [Plus, Plus],
            [0, 120],
            120,
        )
        .unwrap();
        assert_eq!(
            aligned,
            &wide_left * &wide_right + &tiny_left * &tiny_right
        );
        assert!(aligned.numerator().bits() >= 350);
    }

    /// Require stack decline and exact general completion for an overwide alignment.
    ///
    /// Aligning the square of `u128::MAX` with `3 / 2^400` exceeds the six-limb
    /// accumulator, so the explicit stack attempt must return `None`. The general
    /// dot must still equal the expanded sum. This preserves exact fallback,
    /// without treating compact failure as mathematical failure or measuring cost.
    #[test]
    fn dyadic_dot_stack_accumulator_preserves_arbitrary_precision_fallback() {
        let largest = Rational::from_unsigned_integer(BigUint::from(u128::MAX));
        let tiny = Rational::from_reduced_dyadic_word(Plus, 3, 400);
        let one = Rational::one();
        assert!(
            Rational::dot_products_dyadic_stack(
                [&largest, &tiny],
                [&largest, &one],
                [Plus, Plus],
                [0, 400],
                400,
            )
            .is_none()
        );
        assert_eq!(
            Rational::dot_products([&largest, &tiny], [&largest, &one]),
            &largest * &largest + &tiny
        );
    }

    /// Check self-dot observation, result sharing, zero-lane decline and cache conflicts.
    ///
    /// A fresh dense three-lane row first declines, then succeeds and agrees
    /// with the aggregate dot; the next result must share its payload. A row
    /// containing zero must decline this shortcut. Priming another row with
    /// non-square products must still permit two self-dot calls to share a result.
    /// Only the first dense row has a separate value comparison; declines concern
    /// reuse scheduling, not the existence of its mathematical squared norm.
    #[test]
    fn self_dot_admits_after_observation_and_reuses_result() {
        let values = [
            Rational::fraction(123_456_789_012_345_i64, 1_u64 << 50).unwrap(),
            Rational::fraction(-234_567_890_123_457_i64, 1_u64 << 49).unwrap(),
            Rational::fraction(345_678_901_234_569_i64, 1_u64 << 48).unwrap(),
        ];
        let refs = [&values[0], &values[1], &values[2]];

        assert!(Rational::self_dot_if_reused(refs).is_none());
        let second = Rational::self_dot_if_reused(refs).unwrap();
        let third = Rational::self_dot_if_reused(refs).unwrap();
        assert_eq!(second, Rational::dot_products(refs, refs));
        assert!(std::ptr::eq(&*second, &*third));

        let zero = Rational::zero();
        assert!(Rational::self_dot_if_reused([&values[0], &values[1], &zero]).is_none());

        let conflicted = [
            Rational::fraction(456_789_012_345_671_i64, 1_u64 << 50).unwrap(),
            Rational::fraction(-567_890_123_456_781_i64, 1_u64 << 49).unwrap(),
            Rational::fraction(678_901_234_567_893_i64, 1_u64 << 48).unwrap(),
        ];
        let scale = Rational::fraction(789_012_345_678_905_i64, 1_u64 << 47).unwrap();
        for value in &conflicted {
            let _ = value * &scale;
        }
        let refs = [&conflicted[0], &conflicted[1], &conflicted[2]];
        let admitted = Rational::self_dot_if_reused(refs).unwrap();
        let retained = Rational::self_dot_if_reused(refs).unwrap();
        assert!(Payload::ptr_eq(&admitted.0, &retained.0));
    }

    /// Compare a three-lane dot with common product denominators against expansion.
    ///
    /// The left denominators are ten and the right denominators seven, with
    /// mixed product signs. Checks exact equality with ordinary products and
    /// sums; it does not force the equal-denominator path, since a native reducer
    /// can finish first, or assert a reduction/work saving.
    #[test]
    fn dot_products_handle_equal_non_dyadic_denominators() {
        let left = [
            Rational::fraction(7, 10).unwrap(),
            Rational::fraction(-9, 10).unwrap(),
            Rational::fraction(11, 10).unwrap(),
        ];
        let right = [
            Rational::fraction(13, 7).unwrap(),
            Rational::fraction(5, 7).unwrap(),
            Rational::fraction(-3, 7).unwrap(),
        ];

        assert_eq!(
            Rational::dot_products(
                [&left[0], &left[1], &left[2]],
                [&right[0], &right[1], &right[2]],
            ),
            &(&left[0] * &right[0]) + &(&left[1] * &right[1]) + &(&left[2] * &right[2])
        );
    }

    /// Compare three signed triple products with an expanded rational expression.
    ///
    /// The outer polarities add, subtract and add, while factor signs also
    /// contribute to each term. Mixed non-dyadic denominators exercise composition
    /// of those signs and exact values. The reference shares rational arithmetic;
    /// no independent literal result, schedule or reduction count is asserted.
    #[test]
    fn signed_product_sum_matches_pairwise_arithmetic() {
        let terms = [
            [
                Rational::fraction(3, 8).unwrap(),
                Rational::fraction(-5, 12).unwrap(),
                Rational::fraction(7, 11).unwrap(),
            ],
            [
                Rational::fraction(13, 9).unwrap(),
                Rational::fraction(17, 25).unwrap(),
                Rational::fraction(-19, 6).unwrap(),
            ],
            [
                Rational::fraction(-23, 10).unwrap(),
                Rational::fraction(29, 14).unwrap(),
                Rational::fraction(31, 15).unwrap(),
            ],
        ];
        let expected = &(&terms[0][0] * &terms[0][1] * &terms[0][2])
            - &(&terms[1][0] * &terms[1][1] * &terms[1][2])
            + &(&terms[2][0] * &terms[2][1] * &terms[2][2]);

        assert_eq!(
            Rational::signed_product_sum(
                [true, false, true],
                [
                    [&terms[0][0], &terms[0][1], &terms[0][2]],
                    [&terms[1][0], &terms[1][1], &terms[1][2]],
                    [&terms[2][0], &terms[2][1], &terms[2][2]],
                ],
            ),
            expected
        );
    }

    /// Check general and known-dyadic two-factor sums against expanded arithmetic.
    ///
    /// Three terms combine outer add/subtract polarities with a negative factor.
    /// The general result must be dyadic, equal the known-dyadic entry point and
    /// equal the ordinary product/sum expression. Both aggregate paths share
    /// scalar helpers; these checks do not independently prove every dyadic case
    /// or exercise invalid input to the known-dyadic entry point.
    #[test]
    fn signed_product_sum_preserves_dyadic_exactness() {
        let terms = [
            [
                Rational::fraction(1, 8).unwrap(),
                Rational::fraction(3, 16).unwrap(),
            ],
            [
                Rational::fraction(5, 32).unwrap(),
                Rational::fraction(7, 64).unwrap(),
            ],
            [
                Rational::fraction(-9, 4).unwrap(),
                Rational::fraction(11, 8).unwrap(),
            ],
        ];
        let product_terms = [
            [&terms[0][0], &terms[0][1]],
            [&terms[1][0], &terms[1][1]],
            [&terms[2][0], &terms[2][1]],
        ];
        let sum = Rational::signed_product_sum([true, false, true], product_terms);

        assert!(sum.is_dyadic());
        assert_eq!(
            Rational::signed_product_sum_known_dyadic(
                [true, false, true],
                product_terms,
            ),
            sum
        );
        assert_eq!(
            sum,
            &(&terms[0][0] * &terms[0][1]) - &(&terms[1][0] * &terms[1][1])
                + &(&terms[2][0] * &terms[2][1])
        );
    }

    /// Pin the value and positive ordering of two products at a wide binary scale.
    ///
    /// Two copies of `(1 / 2^130) * 1` must sum to the literal ratio `1 / 2^129`,
    /// and the ordering-only API must report Greater. This checks materialized
    /// value and sign but does not assert the word-accumulator trace named in
    /// the fixture or measure denominator allocation.
    #[test]
    fn signed_product_sum_dyadic_word_accumulator_materializes_a_wide_denominator() {
        let tiny = Rational::from_bigint_fraction(
            BigInt::one(),
            BigUint::one() << 130_usize,
        )
        .unwrap();
        let one = Rational::one();
        let terms = [[&tiny, &one], [&tiny, &one]];
        let sum = Rational::signed_product_sum([true, true], terms);

        assert_eq!(
            sum,
            Rational::from_bigint_fraction(
                BigInt::one(),
                BigUint::one() << 129_usize,
            )
            .unwrap(),
        );
        assert_eq!(
            Rational::signed_product_sum_ordering([true, true], terms),
            Ordering::Greater,
        );
    }

    /// Check exact known-dyadic completion after native-width alignment is insufficient.
    ///
    /// Adds `2^100 * 1` and `2^-100 * 1` and compares with ordinary rational
    /// addition. The aligned magnitude exceeds u128, but the stack schedule can
    /// handle it; this fixture neither requires BigUint fallback specifically nor
    /// asserts the selected dispatch event.
    #[test]
    fn signed_product_sum_falls_back_when_dyadic_alignment_exceeds_a_word() {
        let wide_word = Rational::from_bigint(BigInt::from(1_u8) << 100_usize);
        let one = Rational::one();
        let tiny = Rational::from_bigint_fraction(
            BigInt::one(),
            BigUint::one() << 100_usize,
        )
        .unwrap();
        let actual = Rational::signed_product_sum_known_dyadic(
            [true, true],
            [[&wide_word, &one], [&tiny, &one]],
        );

        assert_eq!(actual, &wide_word + &tiny);
    }

    /// Compare three signed two-factor terms sharing denominator seventy.
    ///
    /// Factors have denominators ten and seven, with add/subtract/add polarity.
    /// The exact result must equal expanded arithmetic. This checks the common-
    /// scale input shape, not exclusive use of the equal-denominator schedule,
    /// since native reduction precedes it when eligible.
    #[test]
    fn signed_product_sum_handles_equal_non_dyadic_denominators() {
        let terms = [
            [
                Rational::fraction(7, 10).unwrap(),
                Rational::fraction(13, 7).unwrap(),
            ],
            [
                Rational::fraction(9, 10).unwrap(),
                Rational::fraction(5, 7).unwrap(),
            ],
            [
                Rational::fraction(11, 10).unwrap(),
                Rational::fraction(3, 7).unwrap(),
            ],
        ];

        assert_eq!(
            Rational::signed_product_sum(
                [true, false, true],
                [
                    [&terms[0][0], &terms[0][1]],
                    [&terms[1][0], &terms[1][1]],
                    [&terms[2][0], &terms[2][1]],
                ],
            ),
            &(&terms[0][0] * &terms[0][1]) - &(&terms[1][0] * &terms[1][1])
                + &(&terms[2][0] * &terms[2][1])
        );
    }

    /// Check exact completion with a factor already wider than native storage.
    ///
    /// For `huge = 2^200`, compares `huge * 3 - huge * 2` with expanded arithmetic.
    /// The input magnitude itself cannot fit u128; the fixture does not provoke
    /// only an overflowing native multiplication or assert a fallback trace.
    /// Agreement with the expanded expression is not an independent literal oracle.
    #[test]
    fn signed_product_sum_word_overflow_falls_back_to_biguint() {
        let huge = Rational::from_bigint(BigInt::one() << 200_usize);
        let two = Rational::new(2);
        let three = Rational::new(3);
        let expected = &huge * &three - &huge * &two;

        assert_eq!(
            Rational::signed_product_sum(
                [true, false],
                [[&huge, &three], [&huge, &two]],
            ),
            expected
        );
    }

    /// Pin an exact unit result from a reciprocal pair with overwide naive products.
    ///
    /// Uses `2^80 / (2^80 - 1)` and its reciprocal in one positive product term.
    /// Each component fits u128 but the unreduced products do not. The result
    /// must equal one; without a dispatch assertion this alone does not prove
    /// cross-cancellation preceded every wide multiplication or bound the work.
    #[test]
    fn signed_product_sum_cross_cancels_before_word_overflow() {
        let a = BigUint::one() << 80_usize;
        let b = &a - BigUint::one();
        let ratio = Rational::from_bigint_fraction(BigInt::from(a.clone()), b.clone()).unwrap();
        let reciprocal = Rational::from_bigint_fraction(BigInt::from(b), a).unwrap();

        assert_eq!(
            Rational::signed_product_sum([true], [[&ratio, &reciprocal]]),
            Rational::one(),
        );
    }

    /// Check literal orderings and agreement with two wide materialized sums.
    ///
    /// Small zero/single/multiple-live cases require Equal, Less and Greater;
    /// `-3 * 2^200 + 2 * 2^200` must be negative. Wide non-dyadic and dyadic
    /// sums compare with the sign of the general materialized reducer. Those
    /// references share scalar authority, and the fixture does not assert a
    /// particular fallback event or an allocation saving.
    #[test]
    fn signed_product_sum_ordering_matches_materialized_result_and_overflow_fallback() {
        let one = Rational::one();
        let zero = Rational::zero();
        let two = Rational::new(2);
        let three = Rational::new(3);
        assert_eq!(
            Rational::signed_product_sum_ordering(
                [true, false],
                [[&zero, &three], [&two, &zero]],
            ),
            Ordering::Equal,
        );
        assert_eq!(
            Rational::signed_product_sum_ordering(
                [true, false],
                [[&zero, &three], [&two, &one]],
            ),
            Ordering::Less,
        );
        assert_eq!(
            Rational::signed_product_sum_ordering(
                [true, false],
                [[&three, &one], [&two, &one]],
            ),
            Ordering::Greater,
        );

        let huge = Rational::from_bigint(BigInt::from(1_u8) << 200);
        assert_eq!(
            Rational::signed_product_sum_ordering(
                [false, true],
                [[&huge, &three], [&huge, &two]],
            ),
            Ordering::Less,
        );

        let wide_a = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 220_usize) + BigUint::from(7_u8)),
            BigUint::from(15_u8),
        )
        .unwrap();
        let wide_b = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 180_usize) + BigUint::from(11_u8)),
            BigUint::from(77_u8),
        )
        .unwrap();
        let wide_c = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 160_usize) + BigUint::from(13_u8)),
            BigUint::from(143_u16),
        )
        .unwrap();
        let wide_d = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 140_usize) + BigUint::from(17_u8)),
            BigUint::from(221_u16),
        )
        .unwrap();
        let terms = [[&wide_a, &wide_b], [&wide_c, &wide_d], [&wide_b, &wide_d]];
        let signs = [true, false, true];
        let materialized = Rational::signed_product_sum(signs, terms);
        assert_eq!(
            Rational::signed_product_sum_ordering(signs, terms),
            materialized.partial_cmp(&Rational::zero()).unwrap(),
        );

        let dyadic_a = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 200_usize) + BigUint::one()),
            BigUint::one() << 127_usize,
        )
        .unwrap();
        let dyadic_b = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 170_usize) + BigUint::one()),
            BigUint::one() << 93_usize,
        )
        .unwrap();
        let dyadic_terms = [[&dyadic_a, &dyadic_b], [&dyadic_b, &dyadic_b]];
        let dyadic_signs = [false, true];
        let materialized = Rational::signed_product_sum(dyadic_signs, dyadic_terms);
        assert_eq!(
            Rational::signed_product_sum_ordering(dyadic_signs, dyadic_terms),
            materialized.partial_cmp(&Rational::zero()).unwrap(),
        );
    }

    /// Check zero, single-live and mixed factor/polarity signs for four/six terms.
    ///
    /// Four zero products must compare Equal and a lone negative product Less.
    /// A six-term mixture, including a zero term, compares with its materialized
    /// sum. This witnesses sign composition for the unplanned-dispatch shapes;
    /// without trace assertions it does not identify which shortcut completed.
    #[test]
    fn fused_unplanned_signs_preserve_zero_single_and_mixed_product_ordering() {
        let zero = Rational::zero();
        let one = Rational::one();
        let two = Rational::new(2);
        let minus_three = Rational::new(-3);
        let five = Rational::new(5);
        let minus_seven = Rational::new(-7);

        let all_zero = [[&zero, &one]; 4];
        assert_eq!(
            Rational::signed_product_sum_ordering([true, false, true, false], all_zero),
            Ordering::Equal,
        );

        let single = [
            [&zero, &one],
            [&zero, &five],
            [&minus_three, &two],
            [&zero, &minus_seven],
        ];
        assert_eq!(
            Rational::signed_product_sum_ordering([true; 4], single),
            Ordering::Less,
        );

        let mixed = [
            [&minus_three, &two],
            [&five, &minus_seven],
            [&two, &five],
            [&minus_seven, &minus_three],
            [&zero, &five],
            [&one, &minus_seven],
        ];
        let positive_terms = [true, false, true, false, true, false];
        let materialized = Rational::signed_product_sum(positive_terms, mixed);
        assert_eq!(
            Rational::signed_product_sum_ordering(positive_terms, mixed),
            materialized.partial_cmp(&zero).unwrap(),
        );
    }

    /// An extra polarity must fail even with no products. A missing
    /// polarity must fail even if the only product vanishes.
    #[test]
    fn dynamic_signed_product_sum_rejects_mismatched_slices() {
        let zero = Rational::zero();
        let product = [[&zero, &zero]];
        assert_eq!(
            Rational::signed_product_sum2_ordering_slice(&[true], &[]),
            Err(Problem::DimensionMismatch)
        );
        assert_eq!(
            Rational::signed_product_sum2_ordering_slice(&[], &product),
            Err(Problem::DimensionMismatch)
        );
    }

    /// The Real adapter rejects odd denominators. The scalar reducer can
    /// still invert a diagonal matrix with a deferred third by falling back
    /// in both the cofactors and determinant. Repeat with a singular row.
    #[test]
    fn matrix3_dyadic_preference_preserves_rational_cofactors() {
        let zero = Rational::zero();
        let one = Rational::one();
        let third = Rational::from_parts_raw_unreduced(Plus, 2_u8.into(), 6_u8.into());
        let mut matrix = [
            [&one, &zero, &zero],
            [&zero, &third, &zero],
            [&zero, &zero, &one],
        ];
        assert_eq!(
            Rational::matrix3_inverse_components_known_dyadic(matrix),
            Ok([[1, 0, 0], [0, 3, 0], [0, 0, 1]].map(|row| row.map(Rational::new)))
        );
        matrix[2] = matrix[1];
        assert_eq!(
            Rational::matrix3_inverse_components_known_dyadic(matrix),
            Err(Problem::DivideByZero)
        );
    }

    /// Check running LCM rescaling and replay after native overflow. Cancellation
    /// must preserve the tiny residual even when each unsigned subtotal is wide.
    #[test]
    fn dynamic_signed_product_sum_replays_every_live_term() {
        let one = Rational::one();
        let zero = Rational::zero();
        let half = Rational::from_parts_raw_unreduced(Plus, 3_u8.into(), 6_u8.into());
        let third = Rational::new(-1) / Rational::new(3);
        let sixth = Rational::new(1) / Rational::new(6);
        let max = Rational::from_parts_raw(Plus, u128::MAX.into(), BigUint::one());
        let tiny = Rational::from_parts_raw(Plus, BigUint::one(), BigUint::one() << 127_usize);
        let wide = Rational::from_parts_raw(Plus, BigUint::one() << 320_usize, BigUint::one());
        let check = |terms: &[(bool, &Rational)], expected, _path: &str| {
            let run = || {
                Rational::signed_product_sum2_ordering_iter(
                    terms.iter().map(|&(add, x)| (add, [x, &one])),
                )
            };
            assert_eq!(run(), expected);
            #[cfg(feature = "dispatch-trace")]
            {
                use crate::dispatch_trace as trace;
                trace::reset();
                assert_eq!(trace::with_recording(run), expected);
                let rows = trace::take_trace();
                assert_eq!(
                    rows.path_count("rational", "product_sum_ordering_slice", _path),
                    1
                );
                assert_eq!(
                    rows.operation_count("rational", "product_sum_ordering_slice"),
                    1
                );
            }
        };
        check(&[], Ordering::Equal, "all-zero");
        check(
            &[(true, &zero), (false, &wide)],
            Ordering::Less,
            "single-term-product",
        );
        check(
            &[(true, &half), (true, &third), (false, &sixth)],
            Ordering::Equal,
            "word-sized",
        );
        check(
            &[(false, &third), (false, &half), (true, &sixth)],
            Ordering::Equal,
            "word-sized",
        );
        check(
            &[(true, &max), (true, &one), (false, &max)],
            Ordering::Greater,
            "arbitrary-precision",
        );
        check(
            &[(false, &max), (true, &half), (true, &max)],
            Ordering::Greater,
            "arbitrary-precision",
        );
        check(
            &[(true, &tiny), (true, &third), (false, &tiny)],
            Ordering::Less,
            "arbitrary-precision",
        );
        check(
            &[(true, &one), (false, &half), (false, &wide), (true, &wide)],
            Ordering::Greater,
            "arbitrary-precision",
        );
    }

    /// A/6 − A/15 − A/10 vanishes for A = 2^192. Insert a
    /// tiny residual after both subtotals become nonzero so that a
    /// later LCM increase must rescale both. Keep the stored factors
    /// unreduced and exercise every cyclic position of the residual.
    #[test]
    fn dynamic_signed_product_sum_rescales_both_wide_subtotals() {
        let one = Rational::one();
        let fraction = |d: u32| {
            Rational::from_parts_raw_unreduced(Plus, BigUint::one() << 192_usize, BigUint::from(d))
        };
        let sixth = fraction(6);
        let fifteenth = fraction(15);
        let tenth = fraction(10);
        let tiny = Rational::from_parts_raw(Plus, BigUint::one(), BigUint::one() << 367_usize);
        let zero = Rational::zero();
        for (add, tail, expected) in [
            (true, &zero, Ordering::Equal),
            (true, &tiny, Ordering::Greater),
            (false, &tiny, Ordering::Less),
        ] {
            let mut products = [
                [&sixth, &one],
                [&one, &fifteenth],
                [tail, &one],
                [&tenth, &one],
            ];
            let mut signs = [true, false, add, false];
            for _ in 0..4 {
                assert_eq!(
                    Rational::signed_product_sum2_ordering_slice(&signs, &products).unwrap(),
                    expected
                );
                products.rotate_left(1);
                signs.rotate_left(1);
            }
        }
        for value in [&sixth, &fifteenth, &tenth] {
            assert!(value.is_internally_unreduced());
        }
    }

    /// Compare runtime-slice ordering with fixed-shape materialized sums.
    ///
    /// Uses three small non-dyadic products and two wide raw-fraction products
    /// near `2^320`, with mixed factor signs and outer polarities. Both slice
    /// results must match comparison of the materialized value with zero.
    /// The two paths share scalar helpers; no length-mismatch, empty-slice,
    /// raw-state admission or allocation-bound assertion is made.
    #[test]
    fn dynamic_signed_product_sum_ordering_matches_materialized_result() {
        let values = [
            Rational::new(7) / Rational::new(11),
            Rational::new(-13) / Rational::new(17),
            Rational::new(19) / Rational::new(23),
            Rational::new(29) / Rational::new(31),
            Rational::new(-37) / Rational::new(41),
            Rational::new(43) / Rational::new(47),
        ];
        let signs = [true, false, true];
        let terms = [
            [&values[0], &values[1]],
            [&values[2], &values[3]],
            [&values[4], &values[5]],
        ];
        let materialized = Rational::signed_product_sum(signs, terms);
        assert_eq!(
            Rational::signed_product_sum2_ordering_slice(&signs, &terms).unwrap(),
            materialized.partial_cmp(&Rational::zero()).unwrap()
        );

        let huge = BigUint::one() << 320_usize;
        let wide = [
            Rational::from_parts_raw(Plus, &huge + BigUint::from(7_u8), BigUint::from(11_u8)),
            Rational::from_parts_raw(Minus, &huge - BigUint::from(3_u8), BigUint::from(13_u8)),
            Rational::from_parts_raw(Plus, &huge + BigUint::from(5_u8), BigUint::from(17_u8)),
            Rational::from_parts_raw(Plus, &huge - BigUint::from(9_u8), BigUint::from(19_u8)),
        ];
        let wide_signs = [true, false];
        let wide_terms = [[&wide[0], &wide[1]], [&wide[2], &wide[3]]];
        let wide_materialized = Rational::signed_product_sum(wide_signs, wide_terms);
        assert_eq!(
            Rational::signed_product_sum2_ordering_slice(&wide_signs, &wide_terms).unwrap(),
            wide_materialized
                .partial_cmp(&Rational::zero())
                .unwrap()
        );
    }

    /// Check four-product ordering on three wide dyadic schedules.
    ///
    /// Compares each alternating-sign sum with its materialized value: one
    /// four-limb-by-native schedule, one full six-limb subtotal boundary, and
    /// one schedule with a factor over 256 bits and pairs lacking a native factor.
    /// The middle case's unsigned subtotals fit exactly 384 bits; it does not
    /// exercise carry overflow. The fixture asserts values, not dispatch counts
    /// or every compact-decline condition; closures only construct and compare cases.
    #[test]
    fn signed_product_sum_ordering_four_products_preserves_wide_dyadic_fallbacks() {
        let wide = |bits: usize, add: u8, shift: usize| {
            Rational::from_bigint_fraction(
                BigInt::from((BigUint::one() << bits) + BigUint::from(add)),
                BigUint::one() << shift,
            )
            .unwrap()
        };
        let assert_matches_materialized = |values: &[Rational; 8]| {
            let terms = [
                [&values[0], &values[1]],
                [&values[2], &values[3]],
                [&values[4], &values[5]],
                [&values[6], &values[7]],
            ];
            let signs = [true, false, true, false];
            let materialized = Rational::signed_product_sum(signs, terms);
            assert_eq!(
                Rational::signed_product_sum_ordering(signs, terms),
                materialized.partial_cmp(&Rational::zero()).unwrap(),
            );
        };

        // Four-limb by native-word products fit the fixed stack path.
        assert_matches_materialized(&[
            wide(220, 3, 101),
            wide(90, 5, 43),
            wide(210, 7, 97),
            wide(88, 9, 41),
            wide(200, 11, 89),
            wide(84, 13, 37),
            wide(190, 15, 83),
            wide(80, 17, 31),
        ]);
        // Both unsigned subtotals fit exactly six limbs (384 bits); this is
        // a successful boundary case, not an overflowing carry.
        assert_matches_materialized(&[
            wide(255, 1, 1),
            wide(127, 1, 1),
            wide(255, 3, 1),
            wide(127, 3, 1),
            wide(255, 5, 1),
            wide(127, 5, 1),
            wide(255, 7, 1),
            wide(127, 7, 1),
        ]);
        // Numerators wider than four limbs and pairs with no native-word
        // factor retain the general arbitrary-precision reducer.
        assert_matches_materialized(&[
            wide(270, 3, 109),
            wide(90, 5, 43),
            wide(220, 7, 97),
            wide(150, 9, 61),
            wide(210, 11, 89),
            wide(145, 13, 59),
            wide(200, 15, 83),
            wide(140, 17, 53),
        ]);
    }

    /// Check one oriented plane coefficient tuple and three compact admission declines.
    ///
    /// Expands the cross product of two point differences as signed products,
    /// then forms the negative dot with the first point for the offset. The
    /// compact constructor must return those exact coefficients, without allowing
    /// an arbitrary common rescaling. Replacing one coordinate by 1/3, `2^129 + 1`
    /// or `2^-300` must return `None`. No fallback is invoked for these declines,
    /// and no independent point-incidence, degeneracy or total-resource test is made.
    #[test]
    fn affine_plane3_dyadic_stack_matches_expanded_determinants_and_falls_back() {
        let dyadic = |numerator: i64, shift: usize| {
            Rational::from_bigint_fraction(
                BigInt::from(numerator),
                BigUint::one() << shift,
            )
            .unwrap()
        };
        let points = [
            [dyadic(17, 3), dyadic(-29, 5), dyadic(43, 4)],
            [dyadic(61, 6), dyadic(73, 4), dyadic(-89, 7)],
            [dyadic(-101, 5), dyadic(113, 8), dyadic(127, 6)],
        ];
        let references = points.each_ref().map(|point| point.each_ref());
        let [x0, y0, z0] = references[0];
        let [x1, y1, z1] = references[1];
        let [x2, y2, z2] = references[2];
        let signs = [true, false, false, false, true, true];
        let x = Rational::signed_product_sum(
            signs,
            [[y1, z2], [y1, z0], [y0, z2], [z1, y2], [z1, y0], [z0, y2]],
        );
        let y = Rational::signed_product_sum(
            signs,
            [[z1, x2], [z1, x0], [z0, x2], [x1, z2], [x1, z0], [x0, z2]],
        );
        let z = Rational::signed_product_sum(
            signs,
            [[x1, y2], [x1, y0], [x0, y2], [y1, x2], [y1, x0], [y0, x2]],
        );
        let offset = Rational::signed_product_sum(
            [false; 3],
            [[&x, x0], [&y, y0], [&z, z0]],
        );
        assert_eq!(
            Rational::affine_plane3_coefficients_known_dyadic(references),
            Some([x, y, z, offset]),
        );

        let non_dyadic = Rational::fraction(1, 3).unwrap();
        let mut ineligible = references;
        ineligible[0][0] = &non_dyadic;
        assert!(
            Rational::affine_plane3_coefficients_known_dyadic(ineligible).is_none()
        );

        let over_width = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 129_usize) + BigUint::one()),
            BigUint::one(),
        )
        .unwrap();
        let mut ineligible = references;
        ineligible[0][0] = &over_width;
        assert!(
            Rational::affine_plane3_coefficients_known_dyadic(ineligible).is_none()
        );

        let over_shift = Rational::from_bigint_fraction(
            BigInt::one(),
            BigUint::one() << 300_usize,
        )
        .unwrap();
        let mut ineligible = references;
        ineligible[0][0] = &over_shift;
        assert!(
            Rational::affine_plane3_coefficients_known_dyadic(ineligible).is_none()
        );
    }

    /// Require a negative four-product ordering and exactly one stack dispatch.
    ///
    /// A shared positive wide factor multiplies `5/8 - 3/4 + 7/16 - 1/2`,
    /// which is -3/16. The recorded ordering must be Less and the named dyadic
    /// stack event must occur once. Some small operands are constructed inside
    /// recording; the fixture does not assert total GCD, allocation or event counts.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn signed_product_sum_ordering_traces_four_product_dyadic_stack_path() {
        let wide = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 220_usize) + BigUint::from(3_u8)),
            BigUint::one() << 101_usize,
        )
        .unwrap();
        let narrow = Rational::fraction(5, 8).unwrap();
        crate::dispatch_trace::reset();
        crate::dispatch_trace::with_recording(|| {
            assert_eq!(
                Rational::signed_product_sum_ordering(
                    [true, false, true, false],
                    [
                        [&wide, &narrow],
                        [&wide, &Rational::fraction(3, 4).unwrap()],
                        [&wide, &Rational::fraction(7, 16).unwrap()],
                        [&wide, &Rational::fraction(1, 2).unwrap()],
                    ],
                ),
                Ordering::Less,
            );
        });
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "rational",
                "product_sum_ordering",
                "dyadic-stack-accumulator"
            ),
            1
        );
    }

    /// Compare six-product signs with materialization on three input schedules.
    ///
    /// Covers small signed dyadics, generated wide dyadics and small non-dyadic
    /// fractions under the fixed outer-polarity pattern. The broad name does not
    /// establish every fallback: no dispatch counts are asserted, and the reference
    /// shares the general product-sum arithmetic. Local closures build operands
    /// and compare the same selected expression in both APIs.
    #[test]
    fn signed_product_sum_ordering_six_products_preserves_all_fallbacks() {
        let assert_matches_materialized = |values: &[Rational; 12]| {
            let terms = [
                [&values[0], &values[1]],
                [&values[2], &values[3]],
                [&values[4], &values[5]],
                [&values[6], &values[7]],
                [&values[8], &values[9]],
                [&values[10], &values[11]],
            ];
            let signs = [true, true, false, true, false, false];
            let materialized = Rational::signed_product_sum(signs, terms);
            assert_eq!(
                Rational::signed_product_sum_ordering(signs, terms),
                materialized.partial_cmp(&Rational::zero()).unwrap(),
            );
        };

        assert_matches_materialized(&[
            Rational::fraction(3, 8).unwrap(),
            Rational::new(5),
            Rational::fraction(-7, 16).unwrap(),
            Rational::new(2),
            Rational::fraction(11, 4).unwrap(),
            Rational::fraction(13, 2).unwrap(),
            Rational::new(17),
            Rational::fraction(-19, 32).unwrap(),
            Rational::fraction(23, 8).unwrap(),
            Rational::new(29),
            Rational::fraction(31, 16).unwrap(),
            Rational::new(37),
        ]);

        let wide = |bits, add| {
            Rational::from_bigint_fraction(
                BigInt::from((BigUint::one() << bits) + BigUint::from(add)),
                BigUint::one() << (bits / 2),
            )
            .unwrap()
        };
        assert_matches_materialized(&std::array::from_fn(|index| {
            wide(150 + index * 7, 2 * index + 1)
        }));

        assert_matches_materialized(&[
            Rational::fraction(2, 3).unwrap(),
            Rational::fraction(5, 7).unwrap(),
            Rational::fraction(-11, 13).unwrap(),
            Rational::fraction(17, 19).unwrap(),
            Rational::fraction(23, 29).unwrap(),
            Rational::fraction(31, 37).unwrap(),
            Rational::fraction(-41, 43).unwrap(),
            Rational::fraction(47, 53).unwrap(),
            Rational::fraction(59, 61).unwrap(),
            Rational::fraction(67, 71).unwrap(),
            Rational::fraction(73, 79).unwrap(),
            Rational::fraction(83, 89).unwrap(),
        ]);
    }

    /// Check a shared stored-factor denominator and one active mismatch.
    ///
    /// All six original factors have denominator fifteen; the signed three-term
    /// sum must equal expanded arithmetic. Replacing one live factor by 1/7 must
    /// return `None` from the specialized API. This checks eligibility as well as
    /// value; it does not evaluate a general fallback for the mismatch or cover
    /// zero-term exemptions and equivalent differently stored fractions.
    #[test]
    fn signed_product_sum_shared_denominator_consumes_common_scale() {
        let terms = [
            [
                Rational::fraction(7, 15).unwrap(),
                Rational::fraction(13, 15).unwrap(),
            ],
            [
                Rational::fraction(8, 15).unwrap(),
                Rational::fraction(-2, 15).unwrap(),
            ],
            [
                Rational::fraction(11, 15).unwrap(),
                Rational::fraction(14, 15).unwrap(),
            ],
        ];
        let expected = &(&terms[0][0] * &terms[0][1]) - &(&terms[1][0] * &terms[1][1])
            + &(&terms[2][0] * &terms[2][1]);

        assert_eq!(
            Rational::signed_product_sum_shared_denominator(
                [true, false, true],
                [
                    [&terms[0][0], &terms[0][1]],
                    [&terms[1][0], &terms[1][1]],
                    [&terms[2][0], &terms[2][1]],
                ],
            ),
            Some(expected)
        );

        let mixed = Rational::fraction(1, 7).unwrap();
        assert_eq!(
            Rational::signed_product_sum_shared_denominator(
                [true, false, true],
                [
                    [&terms[0][0], &terms[0][1]],
                    [&terms[1][0], &mixed],
                    [&terms[2][0], &terms[2][1]],
                ],
            ),
            None
        );
    }

    /// Compare paired complex components with scalar expansions on three cases.
    ///
    /// Small non-dyadic fractions and exactly representable binary-float dyadics
    /// check `(ac - bd, ad + bc)`. A wide conjugate pair checks real component
    /// `wide^2 + 1` and zero imaginary component. Despite the name, scalar
    /// operations remain shared authority; these are separately expanded formulas,
    /// not an independent kernel or an asserted paired-dispatch trace.
    #[test]
    fn paired_complex_product_matches_independent_exact_arithmetic() {
        let cases = [
            [
                Rational::fraction(3, 7).unwrap(),
                Rational::fraction(-5, 11).unwrap(),
                Rational::fraction(13, 17).unwrap(),
                Rational::fraction(19, 23).unwrap(),
            ],
            [
                Rational::try_from(3.25_f64).unwrap(),
                Rational::try_from(-2.125_f64).unwrap(),
                Rational::try_from(1.75_f64).unwrap(),
                Rational::try_from(0.625_f64).unwrap(),
            ],
        ];

        for [a, b, c, d] in &cases {
            let (re, im) = Rational::complex_product_components([a, b], [c, d]);
            assert_eq!(re, a * c - b * d);
            assert_eq!(im, a * d + b * c);
        }

        let wide = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 170_usize) + BigUint::from(3_u8)),
            (BigUint::one() << 149_usize) + BigUint::one(),
        )
        .unwrap();
        let (re, im) = Rational::complex_product_components(
            [&wide, &Rational::one()],
            [&wide, &Rational::minus_one()],
        );
        assert_eq!(re, &wide * &wide + Rational::one());
        assert_eq!(im, Rational::zero());
    }

    /// Check complex quotient components and a typed zero-divisor failure.
    ///
    /// Small non-dyadic, exact binary64-derived and wide fraction cases compare
    /// with conjugate numerators divided by `c^2 + d^2`, using ordinary rational
    /// arithmetic. The float-derived values retain their binary meanings, not
    /// exact decimal powers of ten. A nonzero dividend over the zero pair must
    /// return `Problem::DivideByZero`; zero-over-zero is not tested. These formulas
    /// share scalar authority and do not establish a dispatch or resource bound.
    #[test]
    fn paired_complex_quotient_matches_independent_exact_arithmetic() {
        let cases = [
            [
                Rational::fraction(3, 7).unwrap(),
                Rational::fraction(-5, 11).unwrap(),
                Rational::fraction(13, 17).unwrap(),
                Rational::fraction(19, 23).unwrap(),
            ],
            [
                Rational::try_from(1.0e-9_f64).unwrap(),
                Rational::try_from(-2.0e-9_f64).unwrap(),
                Rational::try_from(-1.0e-9_f64).unwrap(),
                Rational::try_from(2.0e-9_f64).unwrap(),
            ],
        ];
        for [a, b, c, d] in &cases {
            let denominator = c * c + d * d;
            let (re, im) = Rational::complex_quotient_components([a, b], [c, d]).unwrap();
            assert_eq!(re, (a * c + b * d) / &denominator);
            assert_eq!(im, (b * c - a * d) / &denominator);
        }

        let wide = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 170_usize) + BigUint::from(3_u8)),
            (BigUint::one() << 149_usize) + BigUint::one(),
        )
        .unwrap();
        let wide_other = Rational::from_bigint_fraction(
            BigInt::from((BigUint::one() << 163_usize) + BigUint::from(5_u8)),
            (BigUint::one() << 137_usize) + BigUint::from(3_u8),
        )
        .unwrap();
        let denominator = &wide_other * &wide_other + Rational::one();
        let (re, im) = Rational::complex_quotient_components(
            [&wide, &Rational::minus_one()],
            [&wide_other, &Rational::one()],
        )
        .unwrap();
        assert_eq!(
            re,
            (&wide * &wide_other - Rational::one()) / &denominator
        );
        assert_eq!(
            im,
            (-&wide_other - &wide) / &denominator
        );

        let a = &cases[0][0];
        let b = &cases[0][1];

        assert_eq!(
            Rational::complex_quotient_components(
                [a, b],
                [&Rational::zero(), &Rational::zero()],
            ),
            Err(crate::Problem::DivideByZero),
        );
    }

    /// Pin four strict comparisons across integers, signs and fractional scales.
    ///
    /// Checks one above zero, five above four, negative ten below five and
    /// one quarter below one third. This finite set does not test equality,
    /// transitivity, alternate representations or the selected comparison path.
    #[test]
    fn compare() {
        assert!(Rational::one() > Rational::zero());
        assert!(Rational::new(5) > Rational::new(4));
        assert!(Rational::new(-10) < Rational::new(5));
        assert!(Rational::fraction(1, 4).unwrap() < Rational::fraction(1, 3).unwrap());
    }

    /// Pin strict sign queries at both units and zero, plus stable borrowed one.
    ///
    /// Zero must be neither positive nor negative; each unit has only its own
    /// sign. The borrowed one must equal constructed one and repeated borrowed
    /// calls must return the same address. These are value and reference-identity
    /// checks, not a claim about every constructor or cached predicate.
    #[test]
    fn sign_queries_are_strict() {
        assert!(Rational::new(-1).is_negative());
        assert!(!Rational::new(-1).is_positive());
        assert!(!Rational::zero().is_negative());
        assert!(!Rational::zero().is_positive());
        assert!(!Rational::one().is_negative());
        assert!(Rational::one().is_positive());
        assert_eq!(Rational::one_ref(), &Rational::one());
        assert!(std::ptr::eq(Rational::one_ref(), Rational::one_ref()));
    }

    /// Check value equality of one half in three stored fraction forms.
    ///
    /// Compares canonical 1/2 with unmarked raw 2/4 and then raw 3/6. These
    /// private states exercise comparison only; they do not establish general
    /// admission of unreduced unmarked payloads. No dispatch assertion requires
    /// arbitrary-width cross multiplication rather than an earlier exact shortcut.
    #[test]
    fn equality_cross_multiplies_unequal_denominators() {
        let half = Rational::fraction(1, 2).unwrap();
        let two_quarters = Rational::from_parts_raw(
            Plus,
            BigUint::from(2_u8),
            BigUint::from(4_u8),
        );
        let three_sixths = Rational::from_parts_raw(
            Plus,
            BigUint::from(3_u8),
            BigUint::from(6_u8),
        );
        assert_eq!(half, two_quarters);
        assert_eq!(two_quarters, three_sixths);
    }

    /// Compare equality and equality-of-order against exact stored cross products.
    ///
    /// Builds 110 values: two zeros, signed small marked fractions, and raw plus
    /// common-factor-marked wide pairs at five scales through 4097 bits. All
    /// 12100 ordered pairs are checked twice, including any definite immediate
    /// equality result and whether partial ordering is Equal. Immediate `None`
    /// is allowed. Repetition exercises learned evidence without isolating every
    /// cold/warm state; the corpus does not validate every raw payload or hash rule.
    #[test]
    fn equality_matches_cross_products_across_retained_representations() {
        let mut values = vec![
            Rational::zero(),
            Rational::from_parts_raw_unreduced(NoSign, BigUint::ZERO, BigUint::from(17_u8)),
        ];
        for sign in [Plus, Minus] {
            for (numerator, denominator) in [(1_u8, 2_u8), (3, 7), (6, 14), (4, 7)] {
                values.push(Rational::from_parts_raw_unreduced(
                    sign,
                    BigUint::from(numerator),
                    BigUint::from(denominator),
                ));
            }
            for bits in [129_usize, 257, 521, 1025, 4097] {
                let scale = BigUint::one() << bits;
                for (numerator, denominator) in [
                    (&scale + (&scale >> 2_usize) + 3_u8, &scale + 65_537_u32),
                    (&scale + (&scale >> 3_usize) + 5_u8, &scale + 131_071_u32),
                    (&scale + 1_u8, &scale + 3_u8),
                    (&scale + 3_u8, &scale + 5_u8),
                    (BigUint::from(5_u8), scale.clone()),
                ] {
                    values.push(Rational::from_parts_raw(
                        sign,
                        numerator.clone(),
                        denominator.clone(),
                    ));
                    values.push(Rational::from_parts_raw_unreduced(
                        sign,
                        numerator * 7_u8,
                        denominator * 7_u8,
                    ));
                }
            }
        }
        for (i, left) in values.iter().enumerate() {
            for (j, right) in values.iter().enumerate() {
                let expected = left.sign == right.sign
                    && &left.numerator * &right.denominator == &right.numerator * &left.denominator;
                for _ in 0..2 {
                    assert_eq!(left == right, expected, "pair {i}, {j}");
                    if let Some(equal) = left.immediate_equality(right) {
                        assert_eq!(equal, expected, "immediate pair {i}, {j}");
                    }
                    assert_eq!(
                        left.partial_cmp(right) == Some(Ordering::Equal),
                        expected,
                        "ordering pair {i}, {j}",
                    );
                }
            }
        }
    }

    /// Compare lazy arithmetic and observable canonical parts with BigRational.
    ///
    /// Eleven signed values, including zero and two wide fractions, use common
    /// factors `2^bits + 2` at bits 0, 129 and 513. Unary operations and three
    /// binary storage arrangements exercise reduced/lazy operands in both positions,
    /// independent common factors, unit steps, reciprocal, binary scaling, means,
    /// products and dots. Zero reciprocals/divisors are skipped. Every result checks
    /// value, canonical queries and equal-value hashes; these observations may
    /// warm normalization and do not prove raw parts were reduced beforehand.
    #[test]
    fn unreduced_arithmetic_preserves_canonical_queries_and_hashes() {
        use std::collections::hash_map::DefaultHasher;
        use std::hash::{Hash, Hasher};

        /// Construct one oracle value with reduced or explicitly marked scaled storage.
        ///
        /// A common factor of one uses the general fraction constructor. Other
        /// positive factors multiply both magnitudes and preserve the BigRational
        /// numerator sign, including zero. Callers supply the positive common factor;
        /// this helper does not validate arbitrary raw fraction states.
        fn retained(value: &num::BigRational, common: &BigUint) -> Rational {
            if common.is_one() {
                return Rational::from_bigint_fraction(
                    value.numer().clone(), value.denom().magnitude().clone(),
                ).unwrap();
            }
            Rational::from_parts_raw_unreduced(
                value.numer().sign(),
                value.numer().magnitude() * common,
                value.denom().magnitude() * common,
            )
        }

        /// Check exact value, canonical observations and hash consistency after arithmetic.
        ///
        /// Uses BigRational for the expected sign, reduced parts, integer conversion
        /// and unit/zero classifications. Also builds a canonical Rational for value
        /// and DefaultHasher comparisons. Accessors can populate normalization caches;
        /// equal hashes supplement the value check and are not a stable wire checksum
        /// or proof that the original payload was already canonical.
        fn check(actual: Rational, expected: num::BigRational) {
            let canonical = Rational::from_bigint_fraction(
                expected.numer().clone(), expected.denom().magnitude().clone(),
            ).unwrap();
            // Numeric equality alone can hide a lost unreduced flag: it uses
            // cross-products, whereas payload queries and hashing need the
            // unique reduced representation.
            assert!(actual == canonical, "exact numeric value");
            assert_eq!(actual.sign(), expected.numer().sign());
            assert!(actual.numerator() == expected.numer().magnitude(), "canonical numerator");
            assert!(actual.denominator() == expected.denom().magnitude(), "canonical denominator");
            assert_eq!(actual.is_zero(), expected.is_zero());
            assert_eq!(actual.is_one(), expected.is_one());
            assert_eq!(actual.is_minus_one(), expected == -num::BigRational::one());
            assert_eq!(actual.is_integer(), expected.is_integer());
            assert_eq!(actual.to_big_integer(), expected.is_integer().then(|| expected.to_integer()));
            let mut actual_hash = DefaultHasher::new();
            let mut canonical_hash = DefaultHasher::new();
            actual.hash(&mut actual_hash);
            canonical.hash(&mut canonical_hash);
            assert_eq!(actual_hash.finish(), canonical_hash.finish(), "equal values hash equally");
        }

        let one = num::BigRational::one();
        let two = &one + &one;
        let mut values = [
            (-2, 1), (-1, 1), (0, 1), (1, 1), (2, 1),
            (-3, 2), (2, 3), (3, 2), (5, 7),
        ].map(|(n, d)| num::BigRational::new(BigInt::from(n), BigInt::from(d))).to_vec();
        let wide: BigInt = (BigInt::one() << 193_usize) + 1;
        values.push(num::BigRational::new(wide.clone(), BigInt::from(3)));
        values.push(num::BigRational::new(BigInt::from(-2), wide));
        for bits in [0_usize, 129, 513] {
            let common = (BigUint::one() << bits) + 2_u8;
            for left in &values {
                let lazy = retained(left, &common);
                check(lazy.add_one(), left + &one);
                check(lazy.subtract_one(), left - &one);
                check(-&lazy, -left);
                check(-retained(left, &common), -left);
                if !left.is_zero() {
                    check(lazy.clone().inverse().unwrap(), left.recip());
                }
                for shift in [0_i32, 1, 129] {
                    check(
                        lazy.divide_by_power_of_two(shift).unwrap(),
                        left / num::BigRational::from_integer(BigInt::one() << shift as usize),
                    );
                }
                for right in &values {
                    // Both operand positions, and two independently scaled
                    // lazy payloads, reach native and arbitrary-width kernels.
                    for (left_scale, right_scale) in [
                        (BigUint::one(), common.clone()),
                        (common.clone(), BigUint::one()),
                        (common.clone(), &common + 1_u8),
                    ] {
                        let a = retained(left, &left_scale);
                        let b = retained(right, &right_scale);
                        check(&a + &b, left + right);
                        check(&a - &b, left - right);
                        check(&a * &b, left * right);
                        if !right.is_zero() {
                            check(&a / &b, left / right);
                        }
                        check(Rational::average_pair(&a, &b), (left + right) / &two);
                        check(Rational::mean_refs(&[&a, &b]).unwrap(), (left + right) / &two);
                        check(Rational::signed_product_sum([true, false], [[&a, &a], [&b, &b]]),
                            left * left - right * right);
                        check(Rational::dot_products([&a, &b], [&b, &a]), left * right * &two);
                    }
                }
            }
        }
    }

    /// Exercise canonical queries and subsequent arithmetic from marked 6/4.
    ///
    /// Compares with 3/2 across value/order, parts, formatting, hashing, decimal
    /// and dyadic queries, integer/fractional parts and float views. Then consumes
    /// the value in scalar, power, dot, mean and known-dyadic operations with literal
    /// expectations. Marked 12/4 checks integer observations, and marked 16/36 checks
    /// root extraction. Earlier queries can warm later operations; this is neither
    /// a cold-cache test of every boundary nor proof of rewritten original parts.
    #[test]
    fn lazy_internal_fraction_is_canonical_at_observable_boundaries() {
        use std::collections::hash_map::DefaultHasher;
        use std::hash::{Hash, Hasher};

        let lazy = Rational::from_parts_raw_unreduced(
            Plus,
            BigUint::from(6_u8),
            BigUint::from(4_u8),
        );
        let canonical = Rational::fraction(3, 2).unwrap();
        assert!(lazy.is_internally_unreduced());
        assert_eq!(lazy, canonical);
        assert_eq!(lazy.partial_cmp(&canonical), Some(Ordering::Equal));
        assert_eq!(lazy.numerator(), canonical.numerator());
        assert_eq!(lazy.denominator(), canonical.denominator());
        assert_eq!(lazy.to_string(), canonical.to_string());
        assert_eq!(format!("{lazy:?}"), format!("{canonical:?}"));
        assert!(lazy.is_dyadic());
        assert!(lazy.same_denominator(&Rational::fraction(1, 2).unwrap()));
        assert!(!lazy.is_integer());
        assert_eq!(lazy.trunc(), Rational::one());
        assert_eq!(lazy.fract(), Rational::fraction(1, 2).unwrap());
        assert!(!lazy.prefer_fraction());
        assert_eq!(lazy.shifted_big_integer(1), BigInt::from(3_u8));
        assert_eq!(lazy.to_f64_lossy(), Some(1.5));
        assert_eq!(lazy.dyadic_to_f64_exact(), Some(1.5));

        let mut lazy_hash = DefaultHasher::new();
        lazy.hash(&mut lazy_hash);
        let mut canonical_hash = DefaultHasher::new();
        canonical.hash(&mut canonical_hash);
        assert_eq!(lazy_hash.finish(), canonical_hash.finish());

        assert_eq!(&lazy + Rational::fraction(1, 2).unwrap(), Rational::new(2));
        assert_eq!(&lazy * Rational::new(2), Rational::new(3));
        assert_eq!(&lazy / Rational::new(3), Rational::fraction(1, 2).unwrap());
        assert_eq!(-&lazy, Rational::fraction(-3, 2).unwrap());
        assert_eq!(
            lazy.clone().inverse().unwrap(),
            Rational::fraction(2, 3).unwrap()
        );
        assert_eq!(
            lazy.clone().powi_i64(2).unwrap(),
            Rational::fraction(9, 4).unwrap()
        );
        let two = Rational::new(2);
        let half = Rational::fraction(1, 2).unwrap();
        assert_eq!(Rational::dot_products([&lazy], [&two]), Rational::new(3));
        assert_eq!(
            Rational::signed_product_sum_known_dyadic([true], [[&lazy, &two]]),
            Rational::new(3)
        );
        assert_eq!(
            Rational::mean_refs(&[&lazy, &half]),
            Some(Rational::one())
        );
        assert_eq!(
            Rational::quotient_known_dyadic(&lazy, &half).unwrap(),
            Rational::new(3)
        );

        let integer = Rational::from_parts_raw_unreduced(
            Plus,
            BigUint::from(12_u8),
            BigUint::from(4_u8),
        );
        assert!(integer.is_integer());
        assert!(integer.is_perfect_power() == Rational::new(3).is_perfect_power());
        assert_eq!(integer.to_big_integer(), Some(BigInt::from(3_u8)));

        let square = Rational::from_parts_raw_unreduced(
            Plus,
            BigUint::from(16_u8),
            BigUint::from(36_u8),
        );
        assert_eq!(
            square.perfect_nth_root(2),
            Some(Rational::fraction(2, 3).unwrap())
        );
        let (root, rest) = square.extract_square_reduced();
        assert_eq!(root, Rational::fraction(2, 3).unwrap());
        assert_eq!(rest, Rational::one());
    }

    /// Require eight cloned lazy handles to observe the same canonical payload identity.
    ///
    /// Scoped workers request canonicalization of marked 6/4 and return only
    /// storage identities. All joined identities must match. This checks shared
    /// publication for the observed execution, not the normalized numeric parts,
    /// all race interleavings, allocation counts or owner release.
    #[test]
    fn lazy_internal_canonicalization_is_shared_across_threads() {
        let lazy = Rational::from_parts_raw_unreduced(
            Plus,
            BigUint::from(6_u8),
            BigUint::from(4_u8),
        );
        let identities = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..8)
                .map(|_| {
                    let lazy = lazy.clone();
                    scope.spawn(move || lazy.canonicalized_ref().storage_identity())
                })
                .collect();
            handles
                .into_iter()
                .map(|handle| handle.join().unwrap())
                .collect::<Vec<_>>()
        });
        assert!(identities.iter().all(|identity| *identity == identities[0]));
    }

    /// Round-trip marked 6/4 through JSON and check the decoded reduced fraction.
    ///
    /// The decoded value must equal 3/2 and expose numerator three and denominator
    /// two. Because deserialization normalizes, these assertions alone do not
    /// prove the serialized fields were reduced; no emitted-byte expectation or
    /// cache/source-identity replay is checked.
    #[cfg(feature = "serde")]
    #[test]
    fn lazy_internal_fraction_serializes_canonically() {
        let lazy = Rational::from_parts_raw_unreduced(
            Plus,
            BigUint::from(6_u8),
            BigUint::from(4_u8),
        );
        let encoded = serde_json::to_string(&lazy).unwrap();
        let decoded: Rational = serde_json::from_str(&encoded).unwrap();
        assert_eq!(decoded, Rational::fraction(3, 2).unwrap());
        assert_eq!(decoded.numerator(), &BigUint::from(3_u8));
        assert_eq!(decoded.denominator(), &BigUint::from(2_u8));
    }

    /// Check exact unequal ordering when stored cross products exceed u128.
    ///
    /// Compares raw `u128::MAX / 3` with `(u128::MAX - 1) / 2`, requiring inequality
    /// and Less. Their unmarked parts are comparison fixtures, not general reduced
    /// admission. No trace or private-helper assertion proves that the full cross-
    /// product fallback ran; magnitude or leading-significand evidence can decide.
    #[test]
    fn word_comparison_falls_back_exactly_when_cross_products_overflow() {
        use std::cmp::Ordering;

        let left = Rational::from_parts_raw(
            Plus,
            BigUint::from(u128::MAX),
            BigUint::from(3_u8),
        );
        let right = Rational::from_parts_raw(
            Plus,
            BigUint::from(u128::MAX - 1),
            BigUint::from(2_u8),
        );
        assert_ne!(left, right);
        assert_eq!(left.partial_cmp(&right), Some(Ordering::Less));
    }

    /// Compare large rational orderings with direct BigUint cross-product references.
    ///
    /// Three size choices and sixteen offset pairs give 48 positive comparisons;
    /// negating both operands must reverse each expected order. Inputs are private
    /// raw ratios. Public comparison may finish before the interval filter, so
    /// this tests exact ordering without requiring a particular leading-bit path.
    #[test]
    fn leading_bit_interval_comparison_matches_large_cross_products() {
        for bits in [129_usize, 257, 521] {
            for left_offset in [3_u32, 17, 257, 65_537] {
                for right_offset in [5_u32, 31, 1_025, 131_071] {
                    let left = Rational::from_parts_raw(
                        Plus,
                        (BigUint::one() << bits) + BigUint::from(left_offset),
                        (BigUint::one() << (bits - 1)) + BigUint::from(right_offset | 1),
                    );
                    let right = Rational::from_parts_raw(
                        Plus,
                        (BigUint::one() << bits)
                            + (BigUint::from(right_offset) << (bits / 3))
                            + BigUint::from(1_u8),
                        (BigUint::one() << (bits - 1))
                            + (BigUint::from(left_offset) << (bits / 4))
                            + BigUint::from(1_u8),
                    );
                    let expected = (&left.numerator * &right.denominator)
                        .cmp(&(&right.numerator * &left.denominator));
                    assert_eq!(left.partial_cmp(&right), Some(expected));

                    let left_negative = Rational::from_parts_raw(
                        Minus,
                        left.numerator.clone(),
                        left.denominator.clone(),
                    );
                    let right_negative = Rational::from_parts_raw(
                        Minus,
                        right.numerator.clone(),
                        right.denominator.clone(),
                    );
                    assert_eq!(
                        left_negative.partial_cmp(&right_negative),
                        Some(expected.reverse())
                    );
                }
            }
        }
    }

    /// Require the normalized interval filter to separate four same-binade pairs.
    ///
    /// At four scales through 1025, explicitly checks both exact magnitudes are
    /// in binade zero, then requires Greater and Less in reversed helper calls.
    /// The directed numerator construction separates the fractions over a shared
    /// denominator; equality, overlapping bounds and rejection cases are absent.
    #[test]
    fn leading_significand_cross_products_certify_exact_order() {
        for bits in [129_usize, 257, 521, 1025] {
            let denominator = (BigUint::one() << bits) + BigUint::from(65_537_u32);
            let larger = Rational::from_parts_raw(
                Plus,
                (BigUint::one() << bits)
                    + (BigUint::one() << (bits - 2))
                    + BigUint::from(3_u8),
                denominator.clone(),
            );
            let smaller = Rational::from_parts_raw(
                Plus,
                (BigUint::one() << bits)
                    + (BigUint::one() << (bits - 3))
                    + BigUint::from(5_u8),
                denominator,
            );
            assert_eq!(larger.msd_exact(), Some(0));
            assert_eq!(smaller.msd_exact(), Some(0));
            assert_eq!(
                compare_normalized_magnitude_intervals(&larger, &smaller, 0),
                Some(Ordering::Greater)
            );
            assert_eq!(
                compare_normalized_magnitude_intervals(&smaller, &larger, 0),
                Some(Ordering::Less)
            );
        }
    }

    /// Check integer significand enclosures and accepted rational interval comparisons.
    ///
    /// 10000 generated positive integers at widths 1..=1024 must have exact
    /// singleton endpoints through 53 bits or an inclusive lower/strict upper
    /// integer enclosure above that. Of 5000 wide rational pairs, only matching
    /// binades and accepted interval decisions are compared with exact cross
    /// products; at least 1000 must certify. Declines are allowed, and the quota
    /// is coverage for this deterministic corpus rather than a universal hit rate.
    #[test]
    fn normalized_significand_intervals_match_biguint_reference() {
        /// Generate a positive integer with exactly the requested number of bits.
        ///
        /// Advances a caller-owned xorshift state once per full 64-bit block, trims
        /// excess low bits, then forces the requested highest bit. Callers use positive
        /// widths through 1024; zero width would underflow the final shift. This is
        /// a reproducible fixture generator, not a random-distribution guarantee.
        fn generated(bits: usize, state: &mut u64) -> BigUint {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                *state ^= *state << 13;
                *state ^= *state >> 7;
                *state ^= *state << 17;
                value = (value << 64_usize) | BigUint::from(*state);
            }
            value >>= bits.div_ceil(64) * 64 - bits;
            value | (BigUint::one() << (bits - 1))
        }

        let mut state = 0x0243_f6a8_885a_308d_u64;
        for index in 0..10_000_usize {
            let bits = 1 + (state as usize + index * 17) % 1_024;
            let value = generated(bits, &mut state);
            let (lower, upper, actual_bits) =
                normalized_biguint_significand_interval(&value).unwrap();
            assert_eq!(actual_bits, bits as u64);
            if bits <= 53 {
                assert_eq!(lower, upper);
                assert_eq!(BigUint::from(lower), &value << (53 - bits));
            } else {
                let shift = bits - 53;
                assert!(BigUint::from(lower) << shift <= value);
                assert!(value < BigUint::from(upper) << shift);
            }
        }

        let mut certified = 0_usize;
        for index in 0..5_000_usize {
            let numerator_bits = 129 + (state as usize + index * 29) % 896;
            let denominator_bits = 129 + ((state >> 13) as usize + index * 11) % 896;
            let left = Rational::from_parts_raw(
                Plus,
                generated(numerator_bits, &mut state),
                generated(denominator_bits, &mut state),
            );
            let right = Rational::from_parts_raw(
                Plus,
                generated(numerator_bits, &mut state),
                generated(denominator_bits, &mut state),
            );
            let Some(common_msd) = left
                .msd_exact()
                .filter(|msd| right.msd_exact() == Some(*msd))
            else {
                continue;
            };
            let Some(ordering) =
                compare_normalized_magnitude_intervals(&left, &right, common_msd)
            else {
                continue;
            };
            let reference = (&left.numerator * &right.denominator)
                .cmp(&(&right.numerator * &left.denominator));
            assert_eq!(ordering, reference, "generated comparison {index}");
            certified += 1;
        }
        assert!(certified >= 1_000, "only {certified} comparisons certified");
    }

    /// Pin reflexive partial-order equality at zero, one and negative ten.
    ///
    /// Requires Some(Equal) for each pair of separately requested values. It
    /// does not require distinct allocations or cover general ordering laws.
    #[test]
    fn same() {
        use std::cmp::Ordering;

        assert_eq!(
            Rational::zero().partial_cmp(&Rational::zero()),
            Some(Ordering::Equal)
        );
        assert_eq!(
            Rational::one().partial_cmp(&Rational::one()),
            Some(Ordering::Equal)
        );
        assert_eq!(
            Rational::new(-10).partial_cmp(&Rational::new(-10)),
            Some(Ordering::Equal)
        );
    }

    /// Compare a five-value signed dyadic grid with explicit signed cross products.
    ///
    /// Checks all 25 ordered pairs, reversing magnitude order for two negative
    /// values and using sign order otherwise. Also compares canonical half with
    /// unmarked raw 2/4. The test does not trace production dispatch; its own
    /// reference intentionally materializes cross products, and the raw fixture
    /// is not a general arithmetic-admission guarantee.
    #[test]
    fn dyadic_comparison_handles_unequal_denominators_without_cross_products() {
        use std::cmp::Ordering;

        let values = [
            Rational::fraction(-17, 32).unwrap(),
            Rational::fraction(-1, 2).unwrap(),
            Rational::fraction(3, 16).unwrap(),
            Rational::fraction(1, 2).unwrap(),
            Rational::fraction(17, 32).unwrap(),
        ];
        for left in &values {
            for right in &values {
                let cross_products = match left.sign.cmp(&right.sign) {
                    Ordering::Equal if left.sign == Plus => (&left.numerator
                        * &right.denominator)
                        .cmp(&(&right.numerator * &left.denominator)),
                    Ordering::Equal if left.sign == Minus => (&right.numerator
                        * &left.denominator)
                        .cmp(&(&left.numerator * &right.denominator)),
                    ordering => ordering,
                };
                assert_eq!(left.partial_cmp(right), Some(cross_products));
            }
        }

        let two_quarters = Rational::from_parts_raw(
            Plus,
            BigUint::from(2_u8),
            BigUint::from(4_u8),
        );
        assert_eq!(Rational::fraction(1, 2).unwrap(), two_quarters);
    }

    /// Check wide dyadic ordering, learned exponent fields and stable repeated facts.
    ///
    /// Orders `5 / 2^512` below `3 / 2^511`, then requires packed exponents 513
    /// and 512. Repeats the comparison 128 times and checks both full fact words
    /// remain unchanged. Marked `10 / 2^513` must equal the left value. This
    /// observes retained facts, not proof that every call avoided rescanning or
    /// that every cache/policy transition preserves them.
    #[test]
    fn wide_dyadic_comparison_reuses_retained_denominator_shifts() {
        use std::cmp::Ordering;

        let left = Rational::from_parts_raw(
            Plus,
            BigUint::from(5_u8),
            BigUint::one() << 512_usize,
        );
        let right = Rational::from_parts_raw(
            Plus,
            BigUint::from(3_u8),
            BigUint::one() << 511_usize,
        );
        assert_eq!(
            left.retained_facts.load(AtomicOrdering::Relaxed)
                & RETAINED_DYADIC_SHIFT_MASK,
            0
        );
        assert_eq!(left.partial_cmp(&right), Some(Ordering::Less));

        let left_facts = left.retained_facts.load(AtomicOrdering::Relaxed);
        let right_facts = right.retained_facts.load(AtomicOrdering::Relaxed);
        assert_eq!(
            (left_facts & RETAINED_DYADIC_SHIFT_MASK) >> RETAINED_DYADIC_SHIFT_OFFSET,
            513
        );
        assert_eq!(
            (right_facts & RETAINED_DYADIC_SHIFT_MASK) >> RETAINED_DYADIC_SHIFT_OFFSET,
            512
        );
        for _ in 0..128 {
            assert_eq!(left.partial_cmp(&right), Some(Ordering::Less));
        }
        assert_eq!(
            left.retained_facts.load(AtomicOrdering::Relaxed),
            left_facts
        );
        assert_eq!(
            right.retained_facts.load(AtomicOrdering::Relaxed),
            right_facts
        );

        let unreduced = Rational::from_parts_raw_unreduced(
            Plus,
            BigUint::from(10_u8),
            BigUint::one() << 513_usize,
        );
        assert_eq!(unreduced.partial_cmp(&left), Some(Ordering::Equal));
    }

    /// Pin 17/32 below 9/16 and one borrowed-dyadic comparison dispatch.
    ///
    /// Records only the comparison after constructing operands. The named path
    /// must occur once; this is not an allocation measurement or a count of every
    /// internal digit visit or other dispatch event.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn dyadic_comparison_trace_reports_borrowed_digit_path() {
        let left = Rational::fraction(17, 32).unwrap();
        let right = Rational::fraction(9, 16).unwrap();
        crate::dispatch_trace::reset();
        let ordering = crate::dispatch_trace::with_recording(|| left.partial_cmp(&right));
        assert_eq!(ordering, Some(Ordering::Less));
        let trace = crate::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("rational", "comparison", "dyadic-borrowed-digits"),
            1
        );
    }

    /// Compare borrowed shifted magnitudes with fully materialized BigUint references.
    ///
    /// A fixed boundary value checks equality in both operand orders at shifts
    /// 1..63 and 64, 65, 127, 128, 129. Another 5000 generated positive pairs use
    /// shifts 0..384 and compare exact orders. The generator can exceed its
    /// requested width up to the next 64-bit boundary. Zero inputs, width overflow
    /// and unbounded shift costs are outside this fixture.
    #[test]
    fn shifted_biguint_comparison_matches_materialized_shifts() {
        /// Generate a positive block-built magnitude at least as wide as requested.
        ///
        /// Advances the xorshift state once per rounded-up 64-bit block, then forces
        /// the requested highest bit without trimming higher bits. For positive
        /// widths through 512, actual width lies between the request and its next
        /// 64-bit boundary. Zero width is invalid; this generator is deliberately
        /// different from the exact-width significand fixture.
        fn generated(bits: usize, state: &mut u64) -> BigUint {
            let mut value = BigUint::ZERO;
            for _ in 0..bits.div_ceil(64) {
                *state ^= *state << 13;
                *state ^= *state >> 7;
                *state ^= *state << 17;
                value = (value << 64_usize) | BigUint::from(*state);
            }
            value | (BigUint::one() << (bits - 1))
        }

        let boundary_value =
            (BigUint::one() << 130_usize) | (BigUint::one() << 63_usize) | BigUint::one();
        for shift in 1_u64..64 {
            let shifted = &boundary_value << shift as usize;
            assert_eq!(
                compare_shifted_biguints(&boundary_value, shift, &shifted, 0),
                Ordering::Equal
            );
            assert_eq!(
                compare_shifted_biguints(&shifted, 0, &boundary_value, shift),
                Ordering::Equal
            );
        }
        for shift in [64_u64, 65, 127, 128, 129] {
            let shifted = &boundary_value << shift as usize;
            assert_eq!(
                compare_shifted_biguints(&boundary_value, shift, &shifted, 0),
                Ordering::Equal
            );
            assert_eq!(
                compare_shifted_biguints(&shifted, 0, &boundary_value, shift),
                Ordering::Equal
            );
        }

        let mut state = 0x9e37_79b9_7f4a_7c15_u64;
        for index in 0..5_000_usize {
            let left_bits = 1 + (state as usize % 512);
            let left = generated(left_bits, &mut state);
            let right_bits = 1 + (state as usize % 512);
            let right = generated(right_bits, &mut state);
            let left_shift = ((state >> 11) + index as u64) % 385;
            let right_shift = ((state >> 29) + index as u64 * 3) % 385;
            let expected = (&left << left_shift as usize).cmp(&(&right << right_shift as usize));
            assert_eq!(
                compare_shifted_biguints(&left, left_shift, &right, right_shift),
                expected,
                "generated case {index}"
            );
        }
    }

    /// Pin typed DivideByZero for a zero-denominator constructor and zero reciprocal.
    ///
    /// Checks fraction(1, 0) and inverse(zero). The division operator is not
    /// called, so this fixture does not establish its failure behavior.
    #[test]
    fn divide_by_zero() {
        let err = Rational::fraction(1, 0).unwrap_err();
        assert_eq!(err, Problem::DivideByZero);
        let zero = Rational::zero();
        let err = zero.inverse().unwrap_err();
        assert_eq!(err, Problem::DivideByZero);
    }

    /// Check the divisor domain before reducing marked storage. A lazy zero has
    /// no quotient as divisor, while lazy nonzero parts reduce on the success path.
    #[test]
    fn checked_division_accepts_marked_fractions_and_rejects_marked_zero() {
        let zero = Rational::from_parts_raw_unreduced(NoSign, BigUint::ZERO, BigUint::from(9_u8));
        let half = Rational::from_parts_raw_unreduced(Minus, BigUint::from(3_u8), BigUint::from(6_u8));
        assert_eq!(zero.checked_div(&zero), Err(Problem::DivideByZero));
        assert_eq!(half.checked_div(&zero), Err(Problem::DivideByZero));
        assert_eq!(zero.checked_div(&half), Ok(Rational::zero()));
        assert_eq!(Rational::new(5).checked_div(&half), Ok(Rational::new(-10)));
    }

    /// Check owned-left arithmetic with borrowed right operands on small integers.
    ///
    /// Multiplication, nonzero division, subtraction and addition match literal
    /// values; borrowed negation is also checked. This witnesses these adapter
    /// forms without a general ownership, allocation or error-path comparison.
    #[test]
    fn operations_work_on_refs_on_rhs() {
        let a = Rational::new(2);
        let b = Rational::new(3);
        let c = Rational::new(6);
        assert_eq!(a.clone() * &b, c.clone());
        assert_eq!(c.clone() / &b, a.clone());
        assert_eq!(c.clone() - &a, Rational::new(4));
        assert_eq!(-&c, Rational::new(-6));
        assert_eq!(a.clone() + &b, Rational::new(5));
    }

    /// Check both-borrowed arithmetic and negation on small exact integers.
    ///
    /// Requires the literal product, nonzero quotient, difference, negative and
    /// sum for values two, three and six. This covers the listed adapters, not
    /// all representations or all behavior shared with owned arithmetic.
    #[test]
    fn operations_work_on_refs() {
        let a = Rational::new(2);
        let b = Rational::new(3);
        let c = Rational::new(6);
        assert_eq!(&a * &b, c.clone());
        assert_eq!(&c / &b, a.clone());
        assert_eq!(&c - &a, Rational::new(4));
        assert_eq!(-&c, Rational::new(-6));
        assert_eq!(&a + &b, Rational::new(5));
    }
}
