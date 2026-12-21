//! Exercise finite proposal bits, native estimates and checked replay at each IEEE width.
#![cfg(feature = "float-proposal")]

use hyperinterval::{F32ProposalInterval, F64ProposalInterval, IntervalError};

/// Run the same proposal contracts with the native arithmetic and unsigned encodings of each width.
macro_rules! cases {
    ($module:ident, $interval:ident, $enclosure:ident, $float:ty, $bits:ty) => {
        /// Width-specific ingress, native arithmetic, midpoint and optional wire replay cases.
        mod $module {
            use super::*;

            /// Check the native half-width against an integer ties-to-even oracle and maximum finite inputs.
            #[test]
            fn radius_rounds_the_exact_half_width_once() {
                let grid = |n: i32| {
                    let value = <$float>::from_bits(n.unsigned_abs() as $bits);
                    if n < 0 { -value } else { value }
                };
                for lo in -32..=32 {
                    for hi in lo..=32 {
                        let width: i32 = hi - lo;
                        let floor = width / 2;
                        let expected = grid(floor + i32::from(width % 2 == 1 && floor % 2 == 1));
                        let span = $interval::new(grid(lo), grid(hi)).unwrap();
                        assert_eq!(
                            span.radius_estimate(),
                            Some(expected),
                            "subnormal units [{lo}, {hi}]"
                        );
                    }
                }
                assert_eq!($interval::empty().radius_estimate(), None);
                let max = <$float>::MAX;
                let prev = <$float>::from_bits(max.to_bits() - 1);
                for (lo, hi, radius) in [
                    (-max, max, max),
                    (-max, prev, prev),
                    (prev, max, (max - prev) * 0.5),
                    (0.0, max, max * 0.5),
                    (-0.0, 0.0, 0.0),
                    (max, max, 0.0),
                ] {
                    let span = $interval::new(lo, hi).unwrap();
                    assert_eq!(span.radius_estimate().unwrap().to_bits(), radius.to_bits());
                }
            }

            /// Compare every small signed subnormal midpoint with exact integer half-to-even rounding.
            #[test]
            fn midpoint_rounds_once_on_the_subnormal_grid() {
                let grid = |units: i32| {
                    let value = <$float>::from_bits(units.unsigned_abs() as $bits);
                    if units < 0 { -value } else { value }
                };
                for lo in -31..=31 {
                    for hi in lo..=31 {
                        let sum: i32 = lo + hi;
                        let floor = sum.div_euclid(2);
                        let rounded = floor + i32::from(sum % 2 != 0 && floor % 2 != 0);
                        let expected = if rounded == 0 && sum < 0 {
                            -0.0
                        } else {
                            grid(rounded)
                        };
                        let image = $interval::new(grid(lo), grid(hi)).unwrap();
                        assert_eq!(
                            image.midpoint_estimate().unwrap().to_bits(),
                            expected.to_bits(),
                            "units [{lo},{hi}]"
                        );
                    }
                }
                let tiny = <$float>::MIN_POSITIVE;
                for value in [<$float>::from_bits(tiny.to_bits() + 1), <$float>::MAX] {
                    assert_eq!(
                        $interval::point(value).unwrap().midpoint_estimate(),
                        Some(value)
                    );
                    assert_eq!(
                        $interval::point(-value).unwrap().midpoint_estimate(),
                        Some(-value)
                    );
                }
            }

            /// On each side of every normal power of two, the exact mean of adjacent
            /// values is a tie. The power of two has the even significand at both ties.
            #[test]
            fn midpoint_ties_at_every_normal_binade_boundary() {
                let fraction_bits = <$float>::MANTISSA_DIGITS - 1;
                let last_exponent = <$float>::MAX.to_bits() >> fraction_bits;
                for exponent in 1..=last_exponent {
                    let bits = exponent << fraction_bits;
                    let power = <$float>::from_bits(bits);
                    let below = <$float>::from_bits(bits - 1);
                    let above = <$float>::from_bits(bits + 1);
                    for (a, b, expected) in [
                        (below, power, power),
                        (power, above, power),
                        (-power, -below, -power),
                        (-above, -power, -power),
                    ] {
                        let pair = $interval::new(a, b).unwrap();
                        assert_eq!(
                            pair.midpoint_estimate().unwrap().to_bits(),
                            expected.to_bits()
                        );
                    }
                }
            }

            /// Require ordered finite bounds, canonical input zeros, preserved subnormals and a distinct empty state.
            #[test]
            fn finite_order_and_special_values() {
                assert_eq!(
                    $interval::new(2.0, 1.0),
                    Err(IntervalError::ReversedEndpoints)
                );
                for invalid in [<$float>::NAN, <$float>::INFINITY, <$float>::NEG_INFINITY] {
                    assert_eq!(
                        $interval::point(invalid),
                        Err(IntervalError::NonFiniteEndpoint)
                    );
                    assert_eq!(
                        $interval::new(0.0, invalid),
                        Err(IntervalError::NonFiniteEndpoint)
                    );
                    assert_eq!(
                        $interval::new(invalid, 0.0),
                        Err(IntervalError::NonFiniteEndpoint)
                    );
                }
                for zero in [-0.0, 0.0] {
                    let (a, b) = $interval::point(zero).unwrap().estimates().unwrap();
                    assert_eq!(a.to_bits(), 0);
                    assert_eq!(b.to_bits(), 0);
                }
                let tiny = <$float>::from_bits(1);
                assert_eq!(
                    $interval::new(tiny, 0.0),
                    Err(IntervalError::ReversedEndpoints)
                );
                assert_eq!(
                    $interval::new(0.0, -tiny),
                    Err(IntervalError::ReversedEndpoints)
                );
                assert_eq!(
                    $interval::new(-tiny, tiny).unwrap().estimates(),
                    Some((-tiny, tiny))
                );
                assert_ne!(
                    $interval::point(tiny).unwrap(),
                    $interval::point(0.0).unwrap()
                );
                let empty = $interval::empty();
                assert!(empty.is_empty());
                assert_eq!(empty.estimates(), None);
                assert_eq!(empty.midpoint_estimate(), None);
                assert!(!($interval::point(0.0).unwrap().is_empty()));
            }

            /// Exercise native corner estimates, empty and error precedence, and a rounded sum that misses the exact value.
            #[test]
            fn arithmetic_remains_approximate_and_failures_stay_explicit() {
                let x = $interval::new(-2.0, 3.0).unwrap();
                let y = $interval::new(4.0, 8.0).unwrap();
                assert_eq!(x.add(&y).unwrap().estimates(), Some((2.0, 11.0)));
                assert_eq!(x.sub(&y).unwrap().estimates(), Some((-10.0, -1.0)));
                assert_eq!(x.mul(&y).unwrap().estimates(), Some((-16.0, 24.0)));
                assert_eq!(x.div(&y).unwrap().estimates(), Some((-0.5, 0.75)));
                assert_eq!(x.neg().estimates(), Some((-3.0, 2.0)));
                assert_eq!(x.midpoint_estimate(), Some(0.5));
                assert_eq!(x.affine(-2.0, 1.0).unwrap().estimates(), Some((-5.0, 5.0)));
                let empty = $interval::empty();
                assert!(x.add(&empty).unwrap().is_empty());
                assert!(x.sub(&empty).unwrap().is_empty());
                assert!(x.mul(&empty).unwrap().is_empty());
                assert!(x.div(&empty).unwrap().is_empty());
                assert!(empty.div(&y).unwrap().is_empty());
                assert!(empty.neg().is_empty());
                assert_eq!(empty.div(&x), Err(IntervalError::ContainsZero));
                assert_eq!(
                    x.div(&$interval::point(-0.0).unwrap()),
                    Err(IntervalError::ContainsZero)
                );
                assert_eq!(
                    empty.affine(<$float>::NAN, 0.0),
                    Err(IntervalError::NonFiniteEndpoint)
                );
                assert_eq!(
                    empty.affine(0.0, <$float>::INFINITY),
                    Err(IntervalError::NonFiniteEndpoint)
                );
                let max = $interval::point(<$float>::MAX).unwrap();
                // The exact affine result is MAX, but the native product overflows first.
                assert_eq!(
                    max.affine(2.0, -<$float>::MAX),
                    Err(IntervalError::Overflow)
                );
                assert_eq!(max.add(&max), Err(IntervalError::Overflow));
                assert_eq!(
                    max.mul(&$interval::point(2.0).unwrap()),
                    Err(IntervalError::Overflow)
                );
                assert_eq!(max.midpoint_estimate(), Some(<$float>::MAX));
                // This rounded proposal excludes the exact real sum; it must
                // never acquire a certified-enclosure type by conversion.
                let rounded = $interval::point(1.0)
                    .unwrap()
                    .add(&$interval::point(<$float>::EPSILON * 0.25).unwrap())
                    .unwrap();
                assert_eq!(rounded.estimates(), Some((1.0, 1.0)));
            }

            /// Compare 10,000 reproducible input pairs with native finite classification and numerical order.
            #[test]
            fn random_bit_ingress_matches_ieee_order() {
                let mut seed = 0x972b_fea9_c713_d021u64;
                for _ in 0..10_000 {
                    seed ^= seed << 13;
                    seed ^= seed >> 7;
                    seed ^= seed << 17;
                    let a = <$float>::from_bits(seed as $bits);
                    seed = seed.rotate_left(23).wrapping_add(0x9e37_79b9_7f4a_7c15);
                    let b = <$float>::from_bits(seed as $bits);
                    let result = $interval::new(a, b);
                    if !a.is_finite() || !b.is_finite() {
                        assert_eq!(result, Err(IntervalError::NonFiniteEndpoint));
                    } else if a > b {
                        assert_eq!(result, Err(IntervalError::ReversedEndpoints));
                    } else {
                        let (lo, hi) = result.unwrap().estimates().unwrap();
                        assert_eq!(lo, a);
                        assert_eq!(hi, b);
                    }
                }
            }

            /// Revalidate native-width bit pairs and reject invalid encodings on import.
            #[cfg(feature = "serde")]
            #[test]
            fn replay_uses_validated_bits_and_preserves_proposal_type() {
                for value in [
                    $interval::empty(),
                    $interval::new(-<$float>::MAX, <$float>::from_bits(1)).unwrap(),
                    $interval::point(-0.0).unwrap(),
                ] {
                    let bytes = serde_json::to_vec(&value).unwrap();
                    assert_eq!(serde_json::from_slice::<$interval>(&bytes).unwrap(), value);
                }
                for (a, b) in [(2.0, 1.0), (0.0, <$float>::INFINITY), (<$float>::NAN, 1.0)] {
                    let invalid = serde_json::to_vec(&(a.to_bits(), b.to_bits())).unwrap();
                    assert!(serde_json::from_slice::<$interval>(&invalid).is_err());
                }
            }

            /// Translation can round away an exact half. Decoding the resulting bits as a
            /// finite enclosure adopts zero, while exact source replay yields the original half.
            #[cfg(all(feature = "serde", feature = "float-enclosure", feature = "rational"))]
            #[test]
            fn reading_proposal_bits_as_endpoints_cannot_recover_the_source() {
                use hyperinterval::$enclosure;
                if !$enclosure::backend_supported() {
                    return;
                }
                let offset = (1_u64 << <$float>::MANTISSA_DIGITS) as $float;
                let shift = $interval::point(offset).unwrap();
                let translated = $interval::point(0.5).unwrap().add(&shift).unwrap();
                let returned = translated.sub(&shift).unwrap();
                let wire = serde_json::to_vec(&returned).unwrap();
                assert_eq!(wire, b"[0,0]");
                let adopted: $enclosure = serde_json::from_slice(&wire).unwrap();
                assert_eq!(adopted, $enclosure::point(0.0).unwrap());
                assert!(!adopted.contains_point(0.5).unwrap());
                let half = hyperreal::Rational::fraction(1, 2).unwrap();
                let shift = hyperreal::Rational::try_from(offset).unwrap();
                let replayed = (&half + &shift) - &shift;
                assert_eq!(replayed, half);
                assert!(!adopted.to_rational().contains_point(&replayed));
            }
        }
    };
}

cases!(binary32, F32ProposalInterval, F32Enclosure, f32, u32);
cases!(binary64, F64ProposalInterval, F64Enclosure, f64, u64);

/// JSON carries the unsigned bits only. A binary32 one decodes as a binary64
/// subnormal if the receiving application supplies the wrong proposal type.
#[cfg(feature = "serde")]
#[test]
fn proposal_replay_requires_the_original_ieee_width() {
    let one = F32ProposalInterval::point(1.0).unwrap();
    let wire = serde_json::to_string(&one).unwrap();
    assert_eq!(wire, "[1065353216,1065353216]");
    assert_eq!(
        serde_json::from_str::<F32ProposalInterval>(&wire).unwrap(),
        one
    );
    let (lo, hi) = serde_json::from_str::<F64ProposalInterval>(&wire)
        .unwrap()
        .estimates()
        .unwrap();
    assert_eq!((lo.to_bits(), hi.to_bits()), (0x3f80_0000, 0x3f80_0000));
    assert!(lo.is_subnormal());
}
