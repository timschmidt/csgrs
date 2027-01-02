//! Independent integer polynomial identities and reconstruction checks.

use super::*;
use proptest::prelude::*;

/// Wrap a signed fixture coefficient as an exact integer scalar.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Construct a fixture coefficient from its exact numerator and positive denominator.
fn rational(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).unwrap())
}

/// Orientation matters even for repeated roots. Clearing seventeenths
/// gives primitive input rows. The two ordinary remainders are −1
/// and 1−2x², so a Sturm step must reverse their signs.
#[test]
fn signed_sturm_rows_preserve_orientation() {
    for (input, derivative, last) in [
        (&[1, -8, 8][..], &[-1, 2][..], &[1][..]),
        (&[1, 0, -4, 0, 4][..], &[0, -1, 0, 2][..], &[-1, 0, 2][..]),
    ] {
        for sign in [-1, 1] {
            let row: Vec<_> = input.iter().map(|x| rational(sign * x, 17)).collect();
            let expected = [input, derivative, last]
                .map(|values| values.iter().map(|x| real(sign * x)).collect::<Vec<_>>());
            assert_eq!(
                primitive_integer_sturm_sequence(&row).unwrap().unwrap(),
                expected
            );
        }
    }
}

/// Both orientations divide by the same positive content even
/// when its high bits lie outside the native GCD path.
#[test]
fn coprime_leading_terms_retain_both_signs() {
    for scale in [BigInt::one(), (BigInt::one() << 193_usize) + 7] {
        for (a, b) in [(-1, 3), (4, -1), (-5, -7), (0, -1)] {
            assert_eq!(
                coprime_leading_terms(&(&scale * a), &(&scale * b)),
                (BigInt::from(a), BigInt::from(b))
            );
        }
    }
}

/// Form a dense reference product and reduce by strict rational field division.
fn ordinary_product_remainder(left: &[Real], right: &[Real], modulus: &[Real]) -> Vec<Real> {
    let mut product = vec![Real::zero(); left.len() + right.len() - 1];
    for (i, first) in left.iter().enumerate() {
        for (j, second) in right.iter().enumerate() {
            product[i + j] += first * second;
        }
    }
    crate::root_isolation::divide_for_proof(product, modulus, crate::PredicatePolicy::STRICT)
        .unwrap()
        .1
}

proptest! {
    /// Compare primitive-integer multiplication and scale restoration with ordinary rational
    /// field division on generated coefficient vectors.
    #[test]
    fn rational_product_modulo_preserves_the_exact_scale(
        left in prop::collection::vec((-20_i64..=20, 1_u64..=17), 1..10),
        right in prop::collection::vec((-20_i64..=20, 1_u64..=17), 1..10),
        modulus in prop::collection::vec((-20_i64..=20, 1_u64..=17), 2..10),
    ) {
        prop_assume!(modulus.last().unwrap().0 != 0);
        let values = |coefficients: Vec<(i64, u64)>| coefficients.into_iter()
            .map(|(numerator, denominator)| rational(numerator, denominator)).collect::<Vec<_>>();
        let (left, right, modulus) = (values(left), values(right), values(modulus));
        prop_assert_eq!(
            rational_polynomial_product_modulo(&left, &right, &modulus).unwrap(),
            Some(ordinary_product_remainder(&left, &right, &modulus)),
        );
    }

    /// Exercise remainders of rational dividends carrying controlled common factors as large
    /// as 6^300.
    #[test]
    fn rational_remainder_modulo_matches_field_division_with_any_content(
        polynomial in prop::collection::vec((-20_i64..=20, 1_u64..=17), 1..14),
        modulus in prop::collection::vec((-20_i64..=20, 1_u64..=17), 2..7),
        content_exponent in 0_u32..=300,
    ) {
        // The remainder is unique over Q, so a dividend that shares a
        // large integer content must reduce exactly as field division
        // does, whether or not that content is removed first.
        prop_assume!(modulus.last().unwrap().0 != 0);
        let values = |coefficients: Vec<(i64, u64)>| coefficients.into_iter()
            .map(|(numerator, denominator)| rational(numerator, denominator)).collect::<Vec<_>>();
        let content = Real::from(Rational::from_bigint(BigInt::from(6_u8).pow(content_exponent)));
        let polynomial: Vec<_> = values(polynomial)
            .into_iter()
            .map(|coefficient| coefficient * &content)
            .collect();
        let modulus = values(modulus);
        // Field division returns the trimmed remainder, with `[0]` for
        // zero; local-field reduction relies on the same storage.
        let expected = crate::root_isolation::divide_for_proof(
            polynomial.clone(),
            &modulus,
            crate::PredicatePolicy::STRICT,
        )
        .unwrap()
        .1;
        prop_assert_eq!(
            rational_polynomial_remainder_modulo(&polynomial, &modulus)
                .unwrap().map(|row| row.collect::<Vec<_>>()),
            Some(expected),
        );
    }
}

/// Reduce 4,096-bit numerators against a negative-leading modulus and exercise unsupported
/// inputs alongside exact zero.
#[test]
fn rational_product_modulo_handles_wide_coefficients_and_guards_its_domain() {
    let values = |count: usize, shift: usize| {
        (0..count)
            .map(|index| {
                let numerator = (BigInt::one() << (4096 + 17 * index)) + (index + 1);
                let denominator = (BigInt::one() << (shift + index)) + 3_u8;
                Real::from(
                    Rational::from_bigint_fraction(numerator, denominator.magnitude().clone())
                        .unwrap(),
                )
            })
            .collect::<Vec<_>>()
    };
    let left = values(10_usize, 192_usize);
    let right = values(9_usize, 256_usize);
    let mut modulus = vec![Real::zero(); 12];
    modulus[0] = rational(-2, 7);
    modulus[3] = rational(3, 11);
    modulus[11] = rational(-5, 13);
    assert_eq!(
        rational_polynomial_product_modulo(&left, &right, &modulus).unwrap(),
        Some(ordinary_product_remainder(&left, &right, &modulus))
    );
    assert_eq!(
        rational_polynomial_product_modulo(&[Real::zero()], &right, &modulus).unwrap(),
        Some(vec![Real::zero()])
    );
    let irrational = Real::from(2).sqrt().unwrap();
    assert!(
        rational_polynomial_product_modulo(std::slice::from_ref(&irrational), &right, &modulus)
            .unwrap()
            .is_none()
    );
    assert!(
        rational_polynomial_product_modulo(&left, std::slice::from_ref(&irrational), &modulus)
            .unwrap()
            .is_none()
    );
    assert!(
        rational_polynomial_product_modulo(&left, &right, &[irrational, Real::one()])
            .unwrap()
            .is_none()
    );
    for invalid in [vec![], vec![Real::zero()], vec![Real::one()]] {
        assert!(
            rational_polynomial_product_modulo(&left, &right, &invalid)
                .unwrap()
                .is_none()
        );
    }
    assert!(
        rational_polynomial_product_modulo(&[], &right, &modulus)
            .unwrap()
            .is_none()
    );
}

/// Recover x−2 from two rationally rescaled products with coprime cofactors.
#[test]
fn primitive_integer_gcd_avoids_rational_coefficient_growth() {
    // (x - 2)(x + 3) and (x - 2)(x² + 1), with unrelated rational
    // scales, have the primitive gcd x - 2.
    let left = [rational(-3, 1), rational(1, 2), rational(1, 2)];
    let right = [
        rational(-2, 3),
        rational(1, 3),
        rational(-2, 3),
        rational(1, 3),
    ];

    assert_eq!(
        primitive_gcd_rows(&left, &right).unwrap(),
        Some(vec![real(-2), real(1)])
    );
}

/// Stored zeros above either polynomial’s degree leave exact integer division unchanged.
#[test]
fn exact_integer_quotient_accepts_padded_divisors() {
    let dividend = [-6, -1, 1, 0].map(BigInt::from);
    for divisor in [vec![-3, 1], vec![-3, 1, 0], vec![-3, 1, 0, 0]] {
        let divisor: Vec<_> = divisor.into_iter().map(BigInt::from).collect();
        assert_eq!(
            integer_quotient_rows(&dividend, &divisor).unwrap(),
            Some(vec![BigInt::from(2), BigInt::one()])
        );
    }
    assert_eq!(integer_quotient_rows(&dividend, &[]).unwrap(), None);
    assert_eq!(
        integer_quotient_rows(&dividend, &[BigInt::zero(), BigInt::zero()]).unwrap(),
        None
    );
}

/// Distinguish the zero quotient from a zero divisor, nondivisibility and a nonrational
/// coefficient.
#[test]
fn exact_quotient_declines_nondivisibility_and_nonrational_coefficients() {
    assert_eq!(
        rational_polynomial_exact_quotient(&[Real::zero()], &[real(1), real(2)]).unwrap(),
        Some(vec![Real::zero()]),
    );
    assert!(
        rational_polynomial_exact_quotient(&[Real::one()], &[Real::zero()])
            .unwrap()
            .is_none()
    );
    assert!(
        rational_polynomial_exact_quotient(&[real(1), real(1)], &[real(1), real(2)])
            .unwrap()
            .is_none()
    );
    assert!(
        rational_polynomial_exact_quotient(&[real(2).sqrt().unwrap()], &[real(1)])
            .unwrap()
            .is_none()
    );
}

/// In y, divide y⁴ + x by xy² − 1. Pseudo-division needs the
/// full multiplier x³ despite skipping a power. The signed row
/// is −x⁴ − x. Empty inner coefficients still occupy their powers.
#[test]
fn fiber_rows_keep_skipped_powers_and_stop_at_the_requested_prefix() {
    let a = [
        vec![real(0), real(1)],
        vec![],
        vec![],
        vec![],
        vec![real(1)],
    ];
    let b = [vec![real(-1)], vec![], vec![real(0), real(1)]];
    let second = vec![vec![real(-1)], vec![real(0)], vec![real(0), real(1)]];
    let last = vec![vec![real(0), real(-1), real(0), real(0), real(-1)]];
    for limit in [1, 2] {
        let mut rows = Vec::new();
        let result = rational_fiber_subresultants(
            a.iter().map(Vec::as_slice),
            b.iter().map(Vec::as_slice),
            |row| {
                rows.push(row);
                Ok::<_, TryReserveError>(rows.len() < limit)
            },
        );
        assert_eq!(result.unwrap(), Some(()));
        assert_eq!(rows, [second.clone(), last.clone()][..limit]);
    }
}

/// Require a unit GCD for exact sparse polynomials of degree 128 and 127.
#[test]
fn modular_gcd_certifies_coprimality_without_integer_coefficient_growth() {
    let mut left = vec![Real::zero(); 129];
    left[0] = real(1);
    left[128] = real(1);
    let mut right = vec![Real::zero(); 128];
    right[0] = real(3);
    right[127] = real(128);
    assert_eq!(
        primitive_gcd_rows(&left, &right).unwrap(),
        Some(vec![Real::one()])
    );
}

/// Compare signed multi-limb reduction against the independent floor remainder.
#[test]
fn limb_modulo_matches_exact_signed_remainders() {
    let wide = (BigInt::one() << 521_usize) + (BigInt::one() << 257_usize) + 123_456_789_u64;
    for value in [wide.clone(), -wide, BigInt::zero()] {
        for modulus in [65_521_u64, 2_147_483_647] {
            assert_eq!(
                BigInt::from(bigint_modulo_u64(&value, modulus)),
                value.mod_floor(&BigInt::from(modulus))
            );
        }
    }
}

/// Require the common monic linear factor from the modular GCD path.
#[test]
fn modular_gcd_retains_a_shared_factor() {
    let shared = [real(-2), real(1)];
    let left = [real(-6), real(1), real(1)];
    let right = [real(-2), real(1), real(-2), real(1)];
    assert_eq!(
        primitive_gcd_rows(&left, &right).unwrap(),
        Some(shared.to_vec())
    );
}

/// Recover a quadratic common factor whose coefficients require several modular images.
#[test]
fn modular_reconstruction_certifies_a_wide_primitive_gcd() {
    let wide = BigInt::one() << 192_usize;
    let factor = vec![&wide + 17_u8, -(&wide >> 1_usize) + 5_u8, BigInt::one()];
    let left = multiply_integer_polynomials(&factor, &[BigInt::from(-2_i8), BigInt::one()]);
    let right = multiply_integer_polynomials(&factor, &[BigInt::from(3_i8), BigInt::one()]);

    assert_eq!(
        modular_integer_polynomial_gcd(&left, &right).unwrap(),
        Some(factor)
    );
}

/// In F₅[x] modulo (x−1)²(x+1), a unit is nonzero at both
/// 1 and −1. Its product with the inverse must equal one there
/// and have zero derivative at 1. These three conditions determine
/// the residue modulo this cubic, including its repeated factor.
#[test]
fn modular_inverse_replays_a_repeated_factor() {
    for code in 0..5_u64.pow(6) {
        let source: Vec<_> = (0..6).map(|i| code / 5_u64.pow(i) % 5).collect();
        let at_one = |row: &[u64]| row.iter().sum::<u64>() % 5;
        let at_minus_one = |row: &[u64]| {
            row.iter()
                .enumerate()
                .map(|(i, x)| if i % 2 == 0 { *x } else { 5 - x })
                .sum::<u64>()
                % 5
        };
        let derivative = |row: &[u64]| {
            row.iter()
                .enumerate()
                .map(|(i, x)| i as u64 * x)
                .sum::<u64>()
                % 5
        };
        let result = modular_polynomial_inverse(source.clone(), vec![1, 4, 4, 1], 5).unwrap();
        assert_eq!(
            result.is_some(),
            at_one(&source) != 0 && at_minus_one(&source) != 0
        );
        if let Some(inverse) = result {
            assert_eq!(inverse.len(), 3);
            assert_eq!(at_one(&source) * at_one(&inverse) % 5, 1);
            assert_eq!(at_minus_one(&source) * at_minus_one(&inverse) % 5, 1);
            assert_eq!(
                (derivative(&source) * at_one(&inverse) + at_one(&source) * derivative(&inverse))
                    % 5,
                0
            );
        }
    }
}

/// Compare a degree-17 modular inverse with its finite geometric sum
/// and decline zero divisors and unsupported inputs.
#[test]
fn modular_inverse_reconstructs_wide_coefficients_and_rejects_nonunits() {
    let wide = BigInt::one() << 64_usize;
    let degree = 17_usize;
    let mut modulus = vec![Real::zero(); degree + 1];
    modulus[0] = Real::one();
    modulus[degree] = Real::one();
    let source = vec![Real::from(Rational::from_bigint(-&wide)), Real::one()];
    let denominator = wide.pow(degree as u32) + BigInt::one();
    let expected = (0..degree)
        .map(|power| {
            Real::from(
                Rational::from_bigint_fraction(
                    -wide.pow((degree - 1 - power) as u32),
                    denominator.magnitude().clone(),
                )
                .unwrap(),
            )
        })
        .collect::<Vec<_>>();
    assert_eq!(
        rational_polynomial_inverse_modulo(&source, &modulus).unwrap(),
        Some(expected)
    );
    assert!(
        rational_polynomial_inverse_modulo(&[real(-2), real(1)], &[real(-4), real(0), real(1)])
            .unwrap()
            .is_none()
    );
    assert!(
        rational_polynomial_inverse_modulo(&[Real::zero()], &modulus)
            .unwrap()
            .is_none()
    );
    assert!(
        rational_polynomial_inverse_modulo(&source, &[Real::one()])
            .unwrap()
            .is_none()
    );
    assert!(
        rational_polynomial_inverse_modulo(&[real(2).sqrt().unwrap()], &modulus)
            .unwrap()
            .is_none()
    );
}

/// Compute a direct coefficient convolution as an independent test oracle, preserving zero
/// slots.
fn multiply_integer_polynomials(left: &[BigInt], right: &[BigInt]) -> Vec<BigInt> {
    if left.is_empty() || right.is_empty() {
        return Vec::new();
    }
    let mut product = vec![BigInt::zero(); left.len() + right.len() - 1];
    for (left_index, left_coefficient) in left.iter().enumerate() {
        for (right_index, right_coefficient) in right.iter().enumerate() {
            product[left_index + right_index] += left_coefficient * right_coefficient;
        }
    }
    product
}

/// Compare packed and sparse products with coefficient convolution across sign choices,
/// cancellation, padding and operand widths.
#[test]
fn packed_integer_products_preserve_signed_coefficients_and_zero_slots() {
    for (left_len, right_len) in [(0, 0), (0, 17), (1, 33), (7, 101), (32, 32), (65, 71)] {
        for bits in [1_usize, 63, 257, 1024] {
            let wide = (BigInt::one() << bits) - 1_u8;
            for signs in 0..4 {
                let coefficients = |length: usize, alternate: bool| {
                    (0..length)
                        .map(|index| {
                            let value = &wide + BigInt::from(index % 5);
                            if alternate && index.is_multiple_of(2) {
                                value
                            } else {
                                -value
                            }
                        })
                        .collect::<Vec<_>>()
                };
                let mut left = coefficients(left_len, signs & 1 != 0);
                let mut right = coefficients(right_len, signs & 2 != 0);
                for sparse in [false, true] {
                    if sparse {
                        for polynomial in [&mut left, &mut right] {
                            for coefficient in polynomial.iter_mut().step_by(3) {
                                *coefficient = BigInt::zero();
                            }
                            if let Some(last) = polynomial.last_mut() {
                                *last = BigInt::zero();
                            }
                        }
                    }
                    assert_eq!(
                        integer_polynomial_product(&left, &right).unwrap(),
                        Some(multiply_integer_polynomials(&left, &right)),
                        "lengths=({left_len},{right_len}), bits={bits}, signs={signs}, sparse={sparse}",
                    );
                }
            }
        }
    }
    let ones = vec![BigInt::one(); 64];
    let alternating = (0..64)
        .map(|i| BigInt::from(1 - 2 * (i % 2)))
        .collect::<Vec<_>>();
    assert_eq!(
        integer_polynomial_product(&ones, &alternating).unwrap(),
        Some(multiply_integer_polynomials(&ones, &alternating)),
    );
}

proptest! {
    /// Generate signed coefficients with wide shifts and compare each product coefficient
    /// against convolution.
    #[test]
    fn generated_integer_products_match_independent_convolution(
        left in prop::collection::vec(-100_i64..=100, 1..=80),
        right in prop::collection::vec(-100_i64..=100, 1..=80),
        shift in 0_usize..=160,
    ) {
        let left = left.into_iter().map(|value| BigInt::from(value) << shift).collect::<Vec<_>>();
        let right = right.into_iter().map(BigInt::from).collect::<Vec<_>>();
        prop_assert_eq!(
            integer_polynomial_product(&left, &right).unwrap(),
            Some(multiply_integer_polynomials(&left, &right)),
        );
    }

    /// Multiply integer factors and rescale dividend and divisor independently before
    /// recovering the known rational quotient.
    #[test]
    fn generated_exact_quotient_preserves_independent_rational_scales(
        divisor in prop::collection::vec(-9_i64..=9, 1..=8),
        quotient in prop::collection::vec(-9_i64..=9, 1..=8),
        dividend_scale in -7_i64..=7,
        divisor_scale in -7_i64..=7,
        denominator in 1_u64..=9,
    ) {
        prop_assume!(divisor.last().is_some_and(|coefficient| *coefficient != 0));
        prop_assume!(quotient.last().is_some_and(|coefficient| *coefficient != 0));
        prop_assume!(dividend_scale != 0 && divisor_scale != 0);
        let divisor = divisor.into_iter().map(BigInt::from).collect::<Vec<_>>();
        let quotient = quotient.into_iter().map(BigInt::from).collect::<Vec<_>>();
        let product = multiply_integer_polynomials(&divisor, &quotient);
        let numerator_scale = rational(dividend_scale, denominator);
        let divisor_scale = real(divisor_scale);
        let scaled = |polynomial: &[BigInt], scale: &Real| polynomial.iter()
            .map(|coefficient| Real::new(Rational::from_bigint(coefficient.clone())) * scale)
            .collect::<Vec<_>>();
        let expected = scaled(&quotient, &(&numerator_scale / &divisor_scale).unwrap());
        prop_assert_eq!(
            rational_polynomial_exact_quotient(
                &scaled(&product, &numerator_scale),
                &scaled(&divisor, &divisor_scale),
            ).unwrap(),
            Some(expected),
        );
    }

    /// Compare the inverse of a scaled linear form modulo x²+c with its conjugate divided by
    /// its norm.
    #[test]
    fn generated_modular_inverse_preserves_rational_scales(
        constant in -9_i64..=9,
        linear in -9_i64..=9,
        denominator in 1_u64..=9,
        positive in 1_i64..=9,
        modulus_scale in -9_i64..=9,
    ) {
        prop_assume!(constant != 0 || linear != 0);
        prop_assume!(modulus_scale != 0);
        // In Q[x]/(x^2+positive), (b+a*x)^-1 is
        // (b-a*x)/(b^2+positive*a^2), with no real-factor ambiguity.
        let source = [rational(constant, denominator), rational(linear, denominator)];
        let modulus = [real(positive * modulus_scale), Real::zero(), real(modulus_scale)];
        let norm = (constant * constant + positive * linear * linear) as u64;
        let mut expected = vec![rational(constant * denominator as i64, norm), rational(-linear * denominator as i64, norm)];
        if linear == 0 { expected.pop(); }
        prop_assert_eq!(rational_polynomial_inverse_modulo(&source, &modulus).unwrap(), Some(expected));
    }

    /// Multiply a known primitive factor by distinct monic linear cofactors and recover that
    /// factor exactly.
    #[test]
    fn generated_primitive_integer_gcd_recovers_shared_factor(
        factor in prop::collection::vec(-5_i64..=5, 1..=4),
        left_root in -5_i64..=5,
        right_root in -5_i64..=5,
    ) {
        prop_assume!(factor.last().is_some_and(|coefficient| *coefficient != 0));
        prop_assume!(left_root != right_root);
        let factor = primitive_integer_part(
            factor.into_iter().map(BigInt::from).collect()
        );
        let left = multiply_integer_polynomials(
            &factor,
            &[BigInt::from(-left_root), BigInt::one()],
        );
        let right = multiply_integer_polynomials(
            &factor,
            &[BigInt::from(-right_root), BigInt::one()],
        );
        let as_reals = |polynomial: Vec<BigInt>| {
            polynomial
                .into_iter()
                .map(Rational::from_bigint)
                .map(Real::from)
                .collect::<Vec<_>>()
        };
        let expected = as_reals(factor);

        prop_assert_eq!(
            primitive_gcd_rows(&as_reals(left), &as_reals(right)).unwrap(),
            Some(expected),
        );
    }
}

/// Check a cubic and an integer-valued quadratic with fractional power-basis coefficients.
#[test]
fn scaled_integer_interpolation_preserves_primitive_power_basis() {
    let samples = [real(5), real(4), real(15), real(50)];
    let scaled = interpolate_integer_samples_up_to_scale(&samples)
        .unwrap()
        .unwrap();
    assert_eq!(scaled, vec![real(5), real(-3), Real::zero(), real(2)]);

    let integer_valued_samples = [Real::zero(), Real::zero(), Real::one()];
    let scaled = interpolate_integer_samples_up_to_scale(&integer_valued_samples)
        .unwrap()
        .unwrap();
    assert_eq!(scaled, vec![Real::zero(), real(-1), Real::one()]);
}

/// Recover the constant one from 23 samples, retaining the 22 high zero slots.
#[test]
fn scaled_integer_interpolation_supports_factorials_beyond_i64() {
    let samples = vec![Real::one(); 23];
    let scaled = interpolate_integer_samples_up_to_scale(&samples)
        .unwrap()
        .unwrap();

    assert_eq!(scaled[0], Real::one());
    assert!(
        scaled[1..]
            .iter()
            .all(|coefficient| coefficient == &Real::zero())
    );
}

/// A noninteger rational sample declines integer interpolation.
#[test]
fn scaled_integer_interpolation_rejects_fractional_samples() {
    let fractional = Real::from(Rational::fraction(1, 2).unwrap());
    assert!(
        interpolate_integer_samples_up_to_scale(&[fractional])
            .unwrap()
            .is_none()
    );
}

/// The common multiplier is 14/3. Preserve a negative leading term,
/// structural padding and the full input if a late entry is irrational.
#[test]
fn positive_scale_preserves_orientation_and_shape() {
    let mut row = [rational(9, 14), real(0), rational(-3, 7), real(0)];
    normalize_positive_scale(&mut row).unwrap();
    assert_eq!(row, [real(3), real(0), real(-2), real(0)]);
    let mut mixed = [rational(9, 14), real(2).sqrt().unwrap()];
    let before = mixed.clone();
    normalize_positive_scale(&mut mixed).unwrap();
    assert_eq!(mixed, before);
    let mut zeros = [real(0), real(0)];
    normalize_positive_scale(&mut zeros).unwrap();
    assert_eq!(zeros, [real(0), real(0)]);
    normalize_positive_scale(&mut []).unwrap();
}

/// A warmed primitive row can borrow each small signed integer. The
/// coefficients outside the machine word must survive the same conversion
/// without truncation or a change of sign, order or multiplicity.
#[test]
fn integer_row_reuses_published_coefficients() {
    let expected: Vec<_> = (-64..=64).map(Rational::new).collect();
    let wide = (BigInt::one() << 260_usize) + 3_u8;
    let input: Vec<_> = (-64..=64)
        .map(BigInt::from)
        .chain([-&wide, wide.clone(), BigInt::zero()])
        .collect();
    for transient in [false, true] {
        let build = || real_row(input.clone()).unwrap();
        let row = if transient {
            hyperreal::TransientArithmetic::ReuseOnly.run(build)
        } else {
            build()
        };
        assert_eq!(row.len(), input.len());
        for (value, integer) in row.iter().zip(&input) {
            assert_eq!(
                value
                    .exact_rational_ref()
                    .unwrap()
                    .to_big_integer()
                    .as_ref(),
                Some(integer)
            );
        }
        for (value, pooled) in row.iter().zip(&expected) {
            assert_eq!(
                value.exact_rational_ref().unwrap().storage_identity(),
                pooled.storage_identity(),
                "{pooled}"
            );
        }
    }
}
