//! Compare exact rational operations with independent integer and ratio expectations.
use hyperreal::{Problem, Rational};
use num::{BigInt, BigRational, BigUint, Zero};
use proptest::prelude::*;

/// Construct the Hyperreal operand from a signed numerator and positive denominator.
fn hyper(numerator: i64, denominator: u64) -> Rational {
    Rational::fraction(numerator, denominator).expect("generated denominator is nonzero")
}

/// Reduce the same integer parts with num-rational for an independent expectation.
fn oracle(numerator: i64, denominator: u64) -> BigRational {
    BigRational::new(BigInt::from(numerator), BigInt::from(denominator))
}

/// Transfer the reference fraction through checked arbitrary-width rational construction.
fn from_oracle(value: &BigRational) -> Rational {
    Rational::from_bigint_fraction(
        value.numer().clone(),
        BigUint::try_from(value.denom().clone()).expect("BigRational denominator is positive"),
    )
    .expect("BigRational denominator is nonzero")
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(2_048))]

    /// Compare binary32 imports by their exact reduced parts and classify nonfinite encodings.
    #[test]
    fn binary32_import_matches_independent_exact_rational(bits in any::<u32>()) {
        let value = f32::from_bits(bits);
        let actual = Rational::try_from(value);
        if let Some(expected) = BigRational::from_float(value) {
            let actual = actual.expect("finite binary32 value");
            prop_assert_eq!(BigInt::from_biguint(actual.sign(), actual.numerator().clone()), expected.numer().clone());
            prop_assert_eq!(BigInt::from(actual.denominator().clone()), expected.denom().clone());
        } else if value.is_nan() {
            prop_assert_eq!(actual, Err(Problem::NotANumber));
        } else {
            prop_assert_eq!(actual, Err(Problem::Infinity));
        }
    }

    /// Compare binary64 imports by their exact reduced parts and classify nonfinite encodings.
    #[test]
    fn binary64_import_matches_independent_exact_rational(bits in any::<u64>()) {
        let value = f64::from_bits(bits);
        let actual = Rational::try_from(value);
        if let Some(expected) = BigRational::from_float(value) {
            let actual = actual.expect("finite binary64 value");
            prop_assert_eq!(BigInt::from_biguint(actual.sign(), actual.numerator().clone()), expected.numer().clone());
            prop_assert_eq!(BigInt::from(actual.denominator().clone()), expected.denom().clone());
        } else if value.is_nan() {
            prop_assert_eq!(actual, Err(Problem::NotANumber));
        } else {
            prop_assert_eq!(actual, Err(Problem::Infinity));
        }
    }

    /// Check signed 128-bit fraction reduction against the canonical reference parts.
    #[test]
    fn two_limb_reduction_matches_independent_gcd(
        numerator in any::<u128>(),
        denominator in 1_u128..=u128::MAX,
        negative in any::<bool>(),
    ) {
        let numerator = if negative { -BigInt::from(numerator) } else { BigInt::from(numerator) };
        let expected = BigRational::new(numerator.clone(), BigInt::from(denominator));
        let actual = Rational::from_bigint_fraction(numerator, BigUint::from(denominator)).unwrap();
        // Compare canonical parts directly, so a defect in Hyperreal's own
        // equality implementation cannot make this oracle check pass.
        prop_assert_eq!(BigInt::from_biguint(actual.sign(), actual.numerator().clone()), expected.numer().clone());
        prop_assert_eq!(BigInt::from(actual.denominator().clone()), expected.denom().clone());
    }

    /// Compare exact field operations, ordering, truncation and signed residuals with BigRational.
    #[test]
    fn construction_and_arithmetic_match_big_rational(
        an in -1_000_000_i64..=1_000_000,
        ad in 1_u64..=1_000_000,
        bn in -1_000_000_i64..=1_000_000,
        bd in 1_u64..=1_000_000,
    ) {
        let a = hyper(an, ad);
        let b = hyper(bn, bd);
        let ao = oracle(an, ad);
        let bo = oracle(bn, bd);

        prop_assert_eq!(a.clone(), from_oracle(&ao));
        prop_assert_eq!(&a + &b, from_oracle(&(&ao + &bo)));
        prop_assert_eq!(&a - &b, from_oracle(&(&ao - &bo)));
        prop_assert_eq!(&a * &b, from_oracle(&(&ao * &bo)));
        prop_assert_eq!(a.partial_cmp(&b), ao.partial_cmp(&bo));

        if !bo.is_zero() {
            let expected = from_oracle(&(&ao / &bo));
            prop_assert_eq!(a.checked_div(&b), Ok(expected.clone()));
            prop_assert_eq!(&a / &b, expected);
        } else {
            prop_assert_eq!(a.checked_div(&b), Err(Problem::DivideByZero));
        }

        let truncated = BigRational::from_integer(ao.to_integer());
        prop_assert_eq!(a.trunc(), from_oracle(&truncated));
        prop_assert_eq!(a.fract(), from_oracle(&(ao - truncated)));
    }

    /// Compare signed pairs with an independently materialized BigRational sum.
    /// Vary both factor signs and the outer polarity. Binary shifts take some
    /// products beyond native width while small odd denominators exercise LCM
    /// rescaling. Keep empty rows and zero factors in the generated domain.
    #[test]
    fn signed_product_slice_matches_big_rational(
        rows in prop::collection::vec(
            (any::<bool>(), -8_i64..=8, 1_u64..=11, -8_i64..=8, 1_u64..=11,
             prop_oneof![Just(0_usize), 1_usize..=400]),
            0..=6,
        )
    ) {
        let mut expected = BigRational::zero();
        let mut signs = Vec::new();
        let mut factors = Vec::new();
        for (add, a, b, c, d, shift) in rows {
            let left = BigRational::new(BigInt::from(a) << shift, BigInt::from(b));
            let right = oracle(c, d);
            signs.push(add);
            factors.push([from_oracle(&left), hyper(c, d)]);
            let product = left * right;
            expected += if add { product } else { -product };
        }
        let terms: Vec<_> = factors.iter().map(|pair| pair.each_ref()).collect();
        prop_assert_eq!(
            Rational::signed_product_sum2_ordering_slice(&signs, &terms),
            Ok(expected.cmp(&BigRational::zero()))
        );
    }

    /// Check positive and negative integer powers and the zero-base domain error.
    #[test]
    fn integer_powers_match_big_rational(
        numerator in -10_000_i64..=10_000,
        denominator in 1_u64..=10_000,
        exponent in -12_i32..=12,
    ) {
        let value = hyper(numerator, denominator);
        let reference = oracle(numerator, denominator);

        if numerator == 0 && exponent < 0 {
            prop_assert_eq!(value.powi(BigInt::from(exponent)), Err(Problem::DivideByZero));
        } else {
            let expected = reference.pow(exponent);
            prop_assert_eq!(
                value.powi(BigInt::from(exponent)).expect("defined rational power"),
                from_oracle(&expected),
            );
        }
    }
}

/// At zero fractional digits, the alternate formatter retains the radix point.
#[test]
fn alternate_decimal_format_honors_zero_precision() {
    let value = hyper(1, 3);
    assert_eq!(format!("{value:#.0}"), "0.");
}

/// Check the stored value and zero classification after truncating either sign toward zero.
#[test]
fn truncating_proper_fractions_returns_canonical_zero() {
    for numerator in [-1, 1] {
        let truncated = hyper(numerator, 2).trunc();
        assert_eq!(truncated, Rational::zero());
        assert!(truncated.is_zero());
    }
}

/// Check integer ingress, unit recognition, truncation after signed shifts, square-extraction sizing and zero powers.
#[test]
fn remaining_public_rational_helpers_cover_boundaries() {
    let negative = Rational::from_bigint(BigInt::from(-7));
    assert_eq!(negative, Rational::new(-7));
    assert!(Rational::one().is_one());
    assert!(!negative.is_one());

    let seven_fifths = hyper(7, 5);
    assert_eq!(seven_fifths.shifted_big_integer(3), BigInt::from(11));
    assert_eq!(seven_fifths.shifted_big_integer(-1), BigInt::from(0));
    assert_eq!(hyper(-11, 3).shifted_big_integer(-1), BigInt::from(-1));

    assert!(Rational::new(144).is_small_for_square_extraction());
    let oversized = Rational::from_bigint(BigInt::from(1_u8) << 5_000_usize);
    assert!(!oversized.is_small_for_square_extraction());

    assert_eq!(
        Rational::zero().powi(BigInt::from(-1)),
        Err(Problem::DivideByZero),
    );
    assert_eq!(Rational::zero().powi(BigInt::from(0)), Ok(Rational::one()),);
}

/// The exact text grammar must consume only decimal digits in unsigned components.
/// Backend syntax extensions previously changed positional scale or the error category.
#[test]
fn malformed_magnitude_never_changes_the_decimal_scale() {
    for (text, expected) in [
        ("1.2_5", Problem::BadDecimal),
        ("++1", Problem::BadInteger),
        ("-+1", Problem::BadInteger),
        ("1_0", Problem::BadInteger),
        ("1/+2", Problem::BadFraction),
        ("1_2/3", Problem::BadFraction),
        ("0/0_", Problem::BadFraction),
        (".+5", Problem::BadDecimal),
        ("1.+5", Problem::BadDecimal),
        ("1.2_5e2", Problem::BadDecimal),
    ] {
        assert_eq!(text.parse::<Rational>().unwrap_err(), expected, "{text}");
        assert_eq!(
            text.parse::<hyperreal::Real>().unwrap_err(),
            expected,
            "{text}"
        );
    }
}

/// Check a misplaced separator and its exact digit-only control on both sides of
/// the radix conversion crossover and at the product-tree split.
#[test]
fn decimal_tree_splits_never_count_a_separator_as_a_digit() {
    for length in [8192, 4095, 4096, 8191, 8193, 10240] {
        let digits = format!("1{}", "0".repeat(length - 1));
        let expected = BigUint::from(10_u8).pow((length - 1) as u32);
        let parsed = digits.parse::<Rational>().unwrap();
        assert_eq!(parsed.numerator(), &expected);
        assert_eq!(parsed.denominator(), &BigUint::from(1_u8));
        for position in [length - 1, length / 2] {
            let mut malformed = digits.clone();
            malformed.replace_range(position..=position, "_");
            assert!(
                matches!(malformed.parse::<Rational>(), Err(Problem::BadInteger)),
                "accepted a separator at byte {position} of {length}"
            );
        }
    }
}

/// Pin the strict bit threshold for each magnitude and distinguish the sizing
/// hint from exact root existence and completeness of partial extraction.
#[test]
fn square_extraction_hint_checks_both_stored_widths() {
    for (shift, small) in [(4998, true), (4999, false), (6000, false)] {
        let power = BigUint::from(1_u8) << shift as usize;
        let integer = Rational::from_bigint(BigInt::from(power.clone()));
        let reciprocal = Rational::from_bigint_fraction(BigInt::from(1), power).unwrap();
        for value in [integer, reciprocal] {
            assert_eq!(value.is_small_for_square_extraction(), small);
            assert_eq!(value.perfect_nth_root(2).is_some(), shift % 2 == 0);
        }
    }
    // Admission also includes inputs with no nontrivial square to extract.
    assert!(Rational::new(23).is_small_for_square_extraction());
    assert_eq!(
        Rational::new(23).extract_square_reduced(),
        (Rational::one(), Rational::new(23))
    );

    // Keep the harder repeated-prime fixture and permit stronger future extraction.
    let radicand = Rational::new(19 * 19 * 23);
    assert!(radicand.is_small_for_square_extraction());
    assert!(radicand.perfect_nth_root(2).is_none());
    let (factor, residual) = radicand.clone().extract_square_reduced();
    assert!(factor.is_positive());
    assert_eq!(&factor * &factor * residual, radicand);
}

/// A zero divisor wins even for a zero dividend. A successful wide quotient
/// can be multiplied by the divisor to recover the original rational exactly.
#[test]
fn checked_rational_division_preserves_domain_and_exact_quotient() {
    let zero = Rational::zero();
    for numerator in [zero.clone(), Rational::new(-1)] {
        assert_eq!(numerator.checked_div(&zero), Err(Problem::DivideByZero));
    }
    let a = (BigInt::from(1) << 300_usize) + 1_u8;
    let b = (BigInt::from(1) << 259_usize) - 1_u8;
    let dividend = BigRational::new(-&a * &b, 5.into());
    let divisor = BigRational::new(b, 17.into());
    let exact = BigRational::new(-a * 17, 5.into());
    let (dividend, divisor) = (from_oracle(&dividend), from_oracle(&divisor));
    let quotient = dividend.checked_div(&divisor).unwrap();
    assert_eq!(quotient, from_oracle(&exact));
    assert_eq!(&quotient * &divisor, dividend);
}

/// Just below, at and just above a multiple of d*2^k, truncation
/// changes by one at the multiple for both signs. Exercise discarded
/// bits across limb boundaries and consume the signed integer again.
#[test]
fn negative_shifts_truncate_the_magnitude_before_restoring_sign() {
    for bits in [1, 31, 32, 63, 64, 65, 127, 128, 129, 4097] {
        for divisor in [3_u64, 10, u64::MAX] {
            let boundary = (BigInt::from(divisor) * 7_u8) << bits as usize;
            for offset in [-1, 0, 1] {
                for sign in [-1, 1] {
                    let numerator = (&boundary + offset) * sign;
                    let ratio = Rational::from_bigint_fraction(numerator, divisor.into()).unwrap();
                    let expected = sign * if offset < 0 { 6 } else { 7 };
                    let result = ratio.shifted_big_integer(-bits);
                    assert_eq!(result, BigInt::from(expected));
                    assert_eq!(Rational::from_bigint(result), Rational::from(expected));
                }
            }
        }
    }
}

/// A fraction-free pivot step can return a small signed quotient
/// through either division or a fused cross difference. Check both
/// divisor signs and the unit shortcut against a published result.
#[test]
fn elimination_quotients_reuse_signed_integer_storage() {
    for n in -64..=64 {
        let expected = Rational::new(n);
        for d in [-3, -1, 1, 3] {
            let divisor = Rational::new(d);
            let dividend = Rational::new(n * d);
            let results = [
                dividend.checked_exact_integer_quotient(&divisor),
                Rational::new(n * d + 2).checked_exact_integer_cross_difference_quotient(
                    &Rational::one(),
                    &Rational::new(2),
                    &Rational::one(),
                    &divisor,
                ),
            ];
            for value in results {
                let value = value.unwrap();
                assert_eq!(value, expected);
                assert_eq!(value.storage_identity(), expected.storage_identity());
            }
        }
    }
}

/// Back substitution in the unit and weighted quadratic systems
/// uses signed units, halves and three halves as pivots. Their
/// reciprocals are already representable in the same fixed pools.
#[test]
fn signed_small_pivots_share_their_reciprocals() {
    for sign in [1_i64, -1] {
        for (n, d) in [(1, 1), (1, 2), (3, 2), (2, 3)] {
            let pivot = Rational::new(sign * n) / Rational::new(d);
            let expected = Rational::new(sign * d) / Rational::new(n);
            let inverse = pivot.clone().inverse().unwrap();
            assert_eq!(inverse, expected);
            assert_eq!(inverse.storage_identity(), expected.storage_identity());
            let back = inverse.inverse().unwrap();
            assert_eq!(back, pivot);
            assert_eq!(back.storage_identity(), pivot.storage_identity());
        }
    }
}
