/// Compare sparse admission with explicitly materialized small powers.
#[cfg(test)]
mod angle_scale_tests {
    use super::*;
    use num::{BigRational, Integer};

    /// Compute the exact grid value with a dense independent rational.
    /// Only π admits reduction modulo two. Test atan weights on the
    /// finest allowed grid, before joint weight admission.
    #[test]
    fn mixed_scales_match_dense_rationals() {
        for shift in [
            -321_i64, -13, -12, -11, -10, -1, 0, 1, 10, 255, 256, 257, 321,
        ] {
            for delta in [-4, -1, 0, 1, 7] {
                for numerator in [-7, -4, -2, -1, 0, 1, 2, 4, 7] {
                    for denominator in [1, 3, 6, 15] {
                        let mut dense = BigRational::zero();
                        let mut parts = Vec::new();
                        for (e, n, d) in [
                            (shift, numerator, denominator),
                            (shift + delta, -2, 3),
                            (-1, 1, 6),
                        ] {
                            parts.push((e, Rational::fraction(n, d).unwrap()));
                            dense += BigRational::new(
                                BigInt::from(n) << e.max(0) as u64,
                                BigInt::from(d) << (-e).max(0) as u64,
                            );
                        }
                        for pi in [false, true] {
                            let bits = if pi { 11 } else { 10 };
                            let scaled = &dense * (BigInt::one() << bits as usize);
                            let expected =
                                if scaled.is_integer() && (pi || scaled.numer().bits() <= 266) {
                                    let n = if pi {
                                        scaled.numer().mod_floor(&BigInt::from(4096))
                                    } else {
                                        scaled.to_integer()
                                    };
                                    Some(
                                        Rational::from_bigint_fraction(
                                            n,
                                            BigUint::one() << bits as usize,
                                        )
                                        .unwrap(),
                                    )
                                } else {
                                    None
                                };
                            let weight = AngleWeight {
                                parts: parts.clone(),
                            };
                            assert_eq!(weight.resolve(pi), expected, "{parts:?}, π={pi}");
                        }
                    }
                }
            }
        }
    }

    /// The largest admitted integer and its immediate neighbors can
    /// result from subtracting nearly equal high digits of either sign.
    #[test]
    fn high_digits_cancel_before_width_check() {
        for sign in [-1_i32, 1] {
            for shift in [256_i64, i64::from(i32::MAX) * 2] {
                let mut parts = vec![
                    (shift, Rational::from(sign)),
                    (shift - 1, Rational::from(-2 * sign)),
                ];
                parts.push((256, Rational::from(sign)));
                assert_eq!(
                    AngleWeight {
                        parts: parts.clone()
                    }
                    .resolve(false),
                    None
                );
                parts.push((0, Rational::from(-sign)));
                let expected = BigInt::from(sign) * ((BigInt::one() << 256_usize) - 1);
                assert_eq!(
                    AngleWeight { parts }.resolve(false),
                    Some(Rational::from_bigint(expected))
                );
            }
        }
    }
}
