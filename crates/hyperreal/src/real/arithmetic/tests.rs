/// Exact arithmetic, retained structure, certified filters and representation-size regressions.
#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::size_of;

    /// Restore the neighbors of floor(√2 × 2^shift) on both sides of
    /// the 64-bit and 128-bit shift boundaries. Use exact integer square
    /// roots for the approximations and wide shifts for the expected scale.
    #[test]
    fn approximation_grid_denominators() {
        let root = Real::from(2).sqrt().unwrap();
        for shift in [1_u32, 63, 64, 65, 127, 128, 129, 512] {
            let denominator = BigUint::from(1_u8) << shift;
            let center = BigInt::from((BigUint::from(2_u8) << (2 * shift)).sqrt());
            for scale in [-3_i32, 1, 3] {
                let value = Real::from(scale) * &root;
                let scaled = |integer: BigInt| {
                    Rational::from_bigint_fraction(integer * scale, denominator.clone()).unwrap()
                };
                let mut expected = [scaled(&center - 1), scaled(&center + 1)];
                if scale < 0 {
                    expected.reverse();
                }
                assert_eq!(
                    value.interval_from_units([&center - 1, &center + 1], -(shift as i32)),
                    expected
                );
            }
        }
    }

    /// A unit scale keeps the same two exact endpoints without a
    /// rational product dispatch. Check both fresh evaluation and
    /// cache-only replay against the positive root of x²−5.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn unit_enclosure_dispatch() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        for precision in [-16, -64, -128, -512] {
            let root = Real::from(5).sqrt().unwrap();
            reset();
            let bounds = with_recording(|| root.certified_rational_interval(precision)).unwrap();
            assert_eq!(take_trace().operation_count("rational", "mul"), 0);
            let [lo, hi] = &bounds;
            assert!(lo.is_positive() && lo < hi);
            assert!(lo * lo <= Rational::from(5) && hi * hi >= Rational::from(5));
            reset();
            let replay = with_recording(|| root.cached_rational_interval(precision));
            assert_eq!(take_trace().operation_count("rational", "mul"), 0);
            assert_eq!(replay, Some(bounds));
        }
    }

    /// A cold or cached √5 at the requested or a finer precision needs one
    /// exact multiplication per endpoint to enclose −3√5. Independently
    /// bracket the negative root of x²−45 and compare cache-only access.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn cached_enclosure_dispatch() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let value = Real::from(-3) * Real::from(5).sqrt().unwrap();
        for precision in [None, Some(-64), Some(-256)] {
            if let Some(precision) = precision {
                value.certified_rational_interval(precision).unwrap();
            }
            reset();
            let bounds = with_recording(|| value.certified_rational_interval(-64)).unwrap();
            let trace = take_trace();
            assert_eq!(trace.path_count("rational", "mul", "word-sized"), 2);
            assert_eq!(trace.operation_count("rational", "mul"), 2);
            let [lo, hi] = &bounds;
            assert!(lo < hi && hi.is_negative());
            assert!(lo * lo >= Rational::from(45) && hi * hi <= Rational::from(45));
            assert_eq!(value.cached_rational_interval(-64), Some(bounds));
        }
    }

    /// Keep the dedicated u8 pi-power graph shape, while the former deep boundary
    /// graph uses fifteen squares and one shared pi leaf. Measure actual computable
    /// nodes rather than the named Real certificate's one-node accounting.
    #[test]
    fn pi_power_graphs_preserve_small_shapes_and_bound_large_depth() {
        for power in [0_u16, 1, 2, 127, 255] {
            let mut expected = if power == 0 {
                Computable::one()
            } else {
                Computable::pi()
            };
            for _ in 1..power {
                expected = expected.multiply(Computable::pi());
            }
            assert!(Computable::internal_structural_eq(
                &Class::pi_power_computable(power),
                &expected
            ));
        }
        #[cfg(feature = "dispatch-trace")]
        crate::dispatch_trace::reset();
        #[cfg(feature = "dispatch-trace")]
        let graph = crate::dispatch_trace::with_recording(|| Class::pi_power_computable(32768));
        #[cfg(not(feature = "dispatch-trace"))]
        let graph = Class::pi_power_computable(32768);
        #[cfg(feature = "dispatch-trace")]
        assert_eq!(
            crate::dispatch_trace::take_trace().path_count("real", "pi-power", "binary-squaring"),
            1
        );
        let size = graph.representation_size(64);
        assert!(size.complete);
        assert_eq!((size.nodes, size.depth), (16, 16));
        // Independent high-bit construction of pi^-n checks the produced graph's
        // value across the compact threshold, parity cases and the u16 boundary.
        // Keep this oracle within the existing normalizer's 512-node contract.
        for power in [256_u16, 257, 32767, 32768, u16::MAX] {
            let mut reciprocal = Computable::one();
            for bit in (0..16).rev() {
                reciprocal = reciprocal.square();
                if power & (1 << bit) != 0 {
                    reciprocal = reciprocal.multiply(Computable::pi_inverse_constant());
                }
            }
            let product = Class::pi_power_computable(power).multiply(reciprocal);
            assert_eq!(
                product.bounded_laurent_rational(64),
                Some(Rational::one()),
                "power {power}"
            );
        }
    }

    /// Scaling four square roots by signed powers of two translates their exact leading-bit
    /// exponents.
    #[test]
    fn radical_magnitude_facts_follow_signed_binary_scales() {
        for (radicand, root_msd) in [(2, 0), (3, 0), (5, 1), (7, 1)] {
            let root = Real::from(radicand).sqrt().unwrap();
            for shift in -8_i32..=8 {
                let scale = if shift >= 0 {
                    Rational::new(1_i64 << shift)
                } else {
                    Rational::fraction(1, 1_u64 << -shift).unwrap()
                };
                for scale in [scale.clone(), -scale] {
                    let expected_sign = if scale.sign() == Sign::Minus {
                        RealSign::Negative
                    } else {
                        RealSign::Positive
                    };
                    let value = &root * &Real::new(scale);
                    let facts = value.structural_facts();
                    assert_eq!(facts.sign, Some(expected_sign));
                    assert_eq!(facts.magnitude, Some(MagnitudeBits {
                        msd: root_msd + shift,
                        exact_msd: true,
                    }));
                }
            }
        }
    }

    /// Classify the sign and magnitude of scaled sqrt(2) with unreduced common factors and 257-bit
    /// shifts. The non-power-of-two scales in this fixture report an inexact exponent.
    #[test]
    fn radical_magnitude_facts_preserve_lazy_and_wide_scales() {
        let root = Real::from(2).sqrt().unwrap();
        for common_bits in [0_usize, 129, 257, 1025] {
            let common = (BigUint::from(1_u8) << common_bits) + 1_u8;
            for (numerator, denominator, msd, exact_msd) in [
                (1_u8, 1_u8, 0, true),
                (2, 1, 1, true),
                (1, 2, -1, true),
                (3, 2, 0, false),
                (2, 3, -1, false),
                (5, 4, 0, false),
            ] {
                for sign in [Sign::Plus, Sign::Minus] {
                    // Keep lazy storage intact rather than having multiplication
                    // canonicalize the test input before the facts query.
                    let mut value = root.clone();
                    value.rational = Rational::from_parts_raw_unreduced(
                        sign, &common * numerator, &common * denominator,
                    );
                    let facts = value.structural_facts();
                    assert_eq!(facts.sign, Some(if sign == Sign::Plus {
                        RealSign::Positive
                    } else {
                        RealSign::Negative
                    }));
                    assert_eq!(facts.magnitude, Some(MagnitudeBits { msd, exact_msd }));
                }
            }
        }
        for shift in [-257_i32, 257] {
            let power = BigUint::from(1_u8) << shift.unsigned_abs() as usize;
            let (numerator, denominator) = if shift > 0 {
                (power, BigUint::from(1_u8))
            } else {
                (BigUint::from(1_u8), power)
            };
            let mut value = root.clone();
            value.rational = Rational::from_parts_raw_unreduced(Sign::Plus, numerator, denominator);
            assert_eq!(value.structural_facts().magnitude, Some(MagnitudeBits {
                msd: shift, exact_msd: true,
            }));
        }
    }

    /// Exercise borrowed operators on the integers 2, 3 and 6, including checked division.
    #[test]
    fn operations_work_on_refs() {
        let a = Real::new(Rational::new(2));
        let b = Real::new(Rational::new(3));
        let c = Real::new(Rational::new(6));
        assert_eq!(&a * &b, c.clone());
        assert_eq!(&c / &b, Ok(a.clone()));
        assert_eq!(&c - &a, Real::new(Rational::new(4)));
        assert_eq!(-&c, Real::new(Rational::new(-6)));
        assert_eq!(&a + &b, Real::new(Rational::new(5)));
    }

    /// Cross multiplication checks every coefficient, including signs and
    /// leading zeros. No common scale is inferred from a missing pivot.
    #[test]
    fn structural_scale_sign_requires_one_exact_ratio() {
        let zero = Real::zero();
        let sine = Real::one().sin();
        let input = [zero.clone(), -Real::pi(), sine.clone(), Real::from(7)];
        let scale = Real::new(Rational::fraction(5, 13).unwrap());
        let mut output = input.each_ref().map(|v| v * &scale);
        assert_eq!(Real::structural_scale_sign(&input, &output), Some(RealSign::Positive));
        let opposite = output.each_ref().map(|v| -v);
        assert_eq!(Real::structural_scale_sign(&opposite, &input), Some(RealSign::Negative));
        output[3] = -&output[3];
        assert_eq!(Real::structural_scale_sign(&input, &output), None);
        output[3] = Real::from(8) * &scale;
        assert_eq!(Real::structural_scale_sign(&input, &output), None);
        assert_eq!(Real::structural_scale_sign(&[sine], &[Real::pi()]), None);
        let zeros = [zero];
        let nonzero = [scale];
        assert_eq!(Real::structural_scale_sign(&zeros, &nonzero), None);
        assert_eq!(Real::structural_scale_sign(&nonzero, &zeros), None);
        assert_eq!(Real::structural_scale_sign(&zeros, &zeros), None);
        assert_eq!(Real::structural_scale_sign(&[], &[]), None);
    }

    /// Recognize opposite scales of a shared rational, named or opaque basis in either order,
    /// including zero paired with itself.
    #[test]
    fn structural_negation_query_certifies_shared_exact_bases() {
        let rational = Real::new(Rational::fraction(7, 11).unwrap());
        let pi = Real::from(3_i8) * Real::pi();
        let sqrt_two = Real::from(2_i8).sqrt().unwrap();
        let opaque = Real::one().sin();

        for value in [&rational, &pi, &sqrt_two, &opaque] {
            assert!(value.is_structural_negation_of(&(-value)));
            assert!((-value).is_structural_negation_of(value));
            assert!(!value.is_structural_negation_of(value));
        }
        assert!(Real::zero().is_structural_negation_of(&Real::zero()));
        assert!(!Real::pi().is_structural_negation_of(&Real::e()));
    }

    /// Check rational means, shared π terms and cancellation of symmetric rational offsets about
    /// symbolic centers.
    #[test]
    fn average_pair_preserves_exact_and_symbolic_fast_paths() {
        let left = Real::new(Rational::fraction(-7, 12).unwrap());
        let right = Real::new(Rational::fraction(11, 18).unwrap());
        assert_eq!(
            Real::average_pair(&left, &right),
            Real::new(Rational::average_pair(
                left.exact_rational_ref().unwrap(),
                right.exact_rational_ref().unwrap(),
            ))
        );

        let pi_third = &Real::pi() * &Real::new(Rational::fraction(1, 3).unwrap());
        let five_pi_thirds = &Real::pi() * &Real::new(Rational::fraction(5, 3).unwrap());
        assert_eq!(
            Real::average_pair(&pi_third, &five_pi_thirds),
            Real::pi()
        );
        assert_eq!(
            Real::average_pair(&Real::zero(), &Real::pi()),
            &Real::pi() * &Real::new(rationals::HALF.clone())
        );

        let mixed = Real::average_pair(&Real::pi(), &Real::e());
        let expanded = ((&Real::pi() + &Real::e()) / Real::from(2_u8)).unwrap();
        assert_eq!(mixed, expanded);
        let width = Real::new(Rational::fraction(7, 11).unwrap());
        for center in [Real::one().sin(), Real::from(3).ln().unwrap()] {
            let mean = Real::average_pair(&(&center - &width), &(&center + &width));
            assert_eq!((&mean - &center).certified_sign_until(0).sign(), Some(RealSign::Zero));
            assert_eq!((&center - &mean).certified_sign_until(0).sign(), Some(RealSign::Zero));
            assert_eq!((-&mean + &center).certified_sign_until(0).sign(), Some(RealSign::Zero));
        }
    }

    /// Toggle each input's flag after logarithm construction. Shared constants and other
    /// handles stay usable, while stopped nonrational results decline both fresh and cached
    /// enclosures. Rational results keep their exact point interval and the same flag.
    #[test]
    fn logarithm_identities_preserve_the_operand_stop_flag() {
        use std::sync::atomic::Ordering;
        let third = Real::from(Rational::fraction(1, 3).unwrap());
        let stop = Arc::new(AtomicBool::new(false));
        for mut input in [
            Real::one(),
            Real::from(2),
            Real::from(2).sqrt().unwrap(),
            third.clone().exp2().unwrap(),
            third.clone().exp10().unwrap(),
            Real::e(),
            Real::from(2) * Real::e(),
            Real::from(3) * third.exp().unwrap(),
            Real::pi(),
        ] {
            let independent = input.clone().ln().unwrap();
            input.abort(stop.clone());
            let value = input.ln().unwrap();
            assert!(Arc::ptr_eq(value.abort_signal().unwrap(), &stop));
            let reference = independent.certified_rational_interval(-128).unwrap();
            let warm = value.certified_rational_interval(-128).unwrap();
            assert!(warm[0] <= reference[1] && reference[0] <= warm[1]);
            stop.store(true, Ordering::Relaxed);
            if let Some(rational) = value.exact_rational_ref() {
                assert_eq!(
                    value.certified_rational_interval(-128),
                    Some([rational.clone(), rational.clone()])
                );
            } else {
                assert!(value.certified_rational_interval(-128).is_none());
                assert!(value.cached_rational_interval(-128).is_none());
            }
            assert!(independent.certified_rational_interval(-128).is_some());
            stop.store(false, Ordering::Relaxed);
            let retry = value.certified_rational_interval(-192).unwrap();
            assert!(retry[0] <= reference[1] && reference[0] <= retry[1]);
        }
    }

    /// Compare in-place rational and scaled-π operations with their borrowed forms, including
    /// multiplication by zero and self-cancellation.
    #[test]
    fn same_basis_assignments_match_borrowed_arithmetic() {
        let mut exact = Real::new(Rational::fraction(5, 7).unwrap());
        let exact_rhs = Real::new(Rational::fraction(11, 13).unwrap());
        let expected_sum = &exact + &exact_rhs;
        exact += &exact_rhs;
        assert_eq!(exact, expected_sum);

        let expected_difference = &exact - &exact_rhs;
        exact -= &exact_rhs;
        assert_eq!(exact, expected_difference);

        let expected_product = &exact * &exact_rhs;
        exact *= &exact_rhs;
        assert_eq!(exact, expected_product);

        exact *= Real::zero();
        assert_eq!(exact, Real::zero());

        let mut symbolic = Real::from(2_i32) * Real::pi();
        let symbolic_rhs = Real::from(3_i32) * Real::pi();
        let expected_symbolic = &symbolic + &symbolic_rhs;
        symbolic += &symbolic_rhs;
        assert_eq!(symbolic, expected_symbolic);

        let expected_scaled_symbolic = &symbolic * &exact_rhs;
        symbolic *= &exact_rhs;
        assert_eq!(symbolic, expected_scaled_symbolic);

        let cancellation_rhs = symbolic.clone();
        symbolic -= &cancellation_rhs;
        assert_eq!(symbolic, Real::zero());
    }

    /// Bound the inline byte sizes of scalar handles, query records and symbolic class payloads on
    /// the compiled target. Heap allocations are outside this measurement.
    #[test]
    fn layout_sizes() {
        /// Maximum inline bytes allowed for one Real on this target.
        const MAX_REAL_SIZE: usize = 48;

        assert!(
            size_of::<Real>() <= MAX_REAL_SIZE,
            "Real grew to {} bytes",
            size_of::<Real>()
        );
        assert!(
            size_of::<Rational>() <= 8,
            "Rational grew to {} bytes",
            size_of::<Rational>()
        );
        assert!(
            size_of::<RationalLinearForm4Filter>() <= 32,
            "RationalLinearForm4Filter grew to {} bytes",
            size_of::<RationalLinearForm4Filter>()
        );
        assert!(
            size_of::<RationalLinearForm4Query>() <= 32,
            "RationalLinearForm4Query grew to {} bytes",
            size_of::<RationalLinearForm4Query>()
        );
        assert!(
            size_of::<crate::ExactDyadicLineParameters2>() <= 80,
            "ExactDyadicLineParameters2 grew to {} bytes",
            size_of::<crate::ExactDyadicLineParameters2>()
        );
        assert!(
            size_of::<crate::ExactDyadicLinePoint2>() <= 160,
            "ExactDyadicLinePoint2 grew to {} bytes",
            size_of::<crate::ExactDyadicLinePoint2>()
        );
        assert!(
            size_of::<crate::ExactDyadicWideLineParameters2>() <= 128,
            "ExactDyadicWideLineParameters2 grew to {} bytes",
            size_of::<crate::ExactDyadicWideLineParameters2>()
        );
        assert!(
            size_of::<crate::ExactDyadicWideLinePoint2>() <= 176,
            "ExactDyadicWideLinePoint2 grew to {} bytes",
            size_of::<crate::ExactDyadicWideLinePoint2>()
        );
        assert!(
            size_of::<Class>() <= 16,
            "Class grew to {} bytes",
            size_of::<Class>()
        );
        assert!(
            size_of::<AtomicPrimitiveApproxCache>() <= 8,
            "atomic primitive cache grew to {} bytes",
            size_of::<AtomicPrimitiveApproxCache>()
        );
        assert!(
            size_of::<PrimitiveApproxCache>() <= 16,
            "PrimitiveApproxCache grew to {} bytes",
            size_of::<PrimitiveApproxCache>()
        );
        assert!(
            size_of::<ConstProductClass>() <= 16,
            "ConstProductClass grew to {} bytes",
            size_of::<ConstProductClass>()
        );
        assert!(
            size_of::<ConstOffsetClass>() <= 24,
            "ConstOffsetClass grew to {} bytes",
            size_of::<ConstOffsetClass>()
        );
        assert!(
            size_of::<ConstProductSqrtClass>() <= 24,
            "ConstProductSqrtClass grew to {} bytes",
            size_of::<ConstProductSqrtClass>()
        );
        assert!(
            size_of::<LnAffineClass>() <= 16,
            "LnAffineClass grew to {} bytes",
            size_of::<LnAffineClass>()
        );
        assert!(
            size_of::<LnProductClass>() <= 16,
            "LnProductClass grew to {} bytes",
            size_of::<LnProductClass>()
        );
    }

    /// Distinguish zero, a word-sized fraction and the multi-limb integers 2^128 and 2^5000 by
    /// their storage categories.
    #[test]
    fn rational_storage_class_is_a_conservative_exact_cost_fact() {
        let multi_limb = Rational::new(2)
            .powi(128_i64.into())
            .expect("positive integer powers remain rational");
        let very_large = Rational::new(2)
            .powi(5_000_i64.into())
            .expect("positive integer powers remain rational");
        assert_eq!(Rational::zero().storage_class(), RationalStorageClass::Zero);
        assert_eq!(
            Rational::fraction(7, 11).unwrap().storage_class(),
            RationalStorageClass::WordSized
        );
        assert_eq!(multi_limb.storage_class(), RationalStorageClass::MultiLimb);
        assert_eq!(very_large.storage_class(), RationalStorageClass::VeryLarge);
    }

    /// Check the sum, mean and sample standard deviation of 1, 3, 5 and the affine expression 1 +
    /// 2·3.
    #[test]
    fn aggregate_helpers_keep_values_in_real_space() {
        let values = [Real::from(1_i32), Real::from(3_i32), Real::from(5_i32)];

        assert_eq!(Real::sum_refs(values.iter()), Real::from(9_i32));
        assert_eq!(Real::mean(&values), Some(Real::from(3_i32)));
        assert_eq!(
            Real::affine(&Real::from(1_i32), &Real::from(2_i32), &Real::from(3_i32)),
            Real::from(7_i32)
        );

        let stddev = Real::sample_stddev(&values).unwrap();
        assert_eq!(stddev, Real::from(4_i32).sqrt().unwrap());
    }

    /// Enclose a sum of square roots through all four ownership and iterator entry points. Integer
    /// square roots independently bracket every term on a dyadic grid.
    #[test]
    fn long_symbolic_sums_enclose_an_independent_dyadic_reference() {
        /// Choose a known-length iterator above the balanced summation threshold.
        const TERMS: usize = BALANCED_REAL_SUM_THRESHOLD + 1;
        /// Fractional bits in the independently computed square-root bounds.
        const REFERENCE_BITS: usize = 384;
        /// Binary precision requested for each candidate sum enclosure.
        const RESULT_PRECISION: i32 = -256;

        let values: Vec<_> = (2..TERMS + 2)
            .map(|value| {
                Real::from(u64::try_from(value).expect("test term fits u64"))
                    .sqrt()
                    .expect("positive integer has a square root")
            })
            .collect();

        // floor(sqrt(n) * 2^k) and its successor independently bracket every
        // term using only exact integer arithmetic.
        let mut lower_numerator = BigUint::from(0_u8);
        let mut upper_numerator = BigUint::from(0_u8);
        for value in 2..TERMS + 2 {
            let scaled_radicand = BigUint::from(value) << (2 * REFERENCE_BITS);
            let floor = scaled_radicand.sqrt();
            lower_numerator += &floor;
            upper_numerator += floor + BigUint::from(1_u8);
        }
        let denominator = BigUint::from(1_u8) << REFERENCE_BITS;
        let reference_lower = Rational::from_bigint_fraction(
            BigInt::from(lower_numerator),
            denominator.clone(),
        )
        .expect("dyadic denominator is nonzero");
        let reference_upper =
            Rational::from_bigint_fraction(BigInt::from(upper_numerator), denominator)
                .expect("dyadic denominator is nonzero");

        let candidates = [
            Real::sum_refs(values.iter()),
            Real::sum_owned(values.clone()),
            values.iter().sum(),
            values.clone().into_iter().sum(),
        ];
        for candidate in candidates {
            let [lower, upper] = candidate
                .certified_rational_interval(RESULT_PRECISION)
                .expect("unaborted sum has a certified interval");
            assert!(lower <= reference_lower);
            assert!(upper >= reference_upper);
        }
    }

    /// Compare all four sum entry points on alternating fractions with the independent rational
    /// fold, requiring a recoverable rational result.
    #[test]
    fn long_homogeneous_sums_collapse_to_the_exact_rational() {
        /// Number of alternating rational summands.
        const TERMS: usize = 1_024;

        let rationals: Vec<_> = (0..TERMS)
            .map(|index| {
                let magnitude = i64::try_from(index % 97 + 1).expect("small numerator fits i64");
                let numerator = if index % 2 == 0 {
                    magnitude
                } else {
                    -magnitude
                };
                let denominator =
                    u64::try_from(1_009 + 2 * index).expect("test denominator fits u64");
                Rational::fraction(numerator, denominator).expect("nonzero denominator")
            })
            .collect();
        let expected = rationals
            .iter()
            .fold(Rational::zero(), |sum, value| sum + value);
        let values: Vec<_> = rationals.into_iter().map(Real::new).collect();

        let candidates = [
            Real::sum_refs(values.iter()),
            Real::sum_owned(values.clone()),
            values.iter().sum(),
            values.into_iter().sum(),
        ];
        for candidate in candidates {
            assert_eq!(candidate.exact_rational(), Some(expected.clone()));
        }
    }

    /// Sum repeated copies of sqrt(2) through all four entry points and require the same symbolic
    /// basis and exact outer coefficient.
    #[test]
    fn long_homogeneous_symbolic_sums_preserve_one_scaled_basis() {
        /// Multiplicity of the common radical basis.
        const TERMS: usize = 1_024;

        let basis = Real::from(2_u8)
            .sqrt()
            .expect("positive integer has a square root");
        let expected = Real::from(u64::try_from(TERMS).expect("test size fits u64")) * &basis;
        let values = vec![basis; TERMS];
        let candidates = [
            Real::sum_refs(values.iter()),
            Real::sum_owned(values.clone()),
            values.iter().sum(),
            values.into_iter().sum(),
        ];

        for candidate in candidates {
            assert!(candidate.same_symbolic_basis(&expected));
            assert_eq!(candidate.rational, expected.rational);
        }
    }

    /// Exercise fused sums and differences of products, a five-term rational dot product and the
    /// typed refusal for unequal slice lengths.
    #[test]
    fn product_sum_helpers_preserve_exact_geometry_kernels() {
        assert_eq!(
            Real::mul_add(&Real::from(2_i32), &Real::from(3_i32), &Real::from(4_i32)),
            Real::from(10_i32)
        );
        assert_eq!(
            Real::mul_add(&Real::zero(), &Real::pi(), &Real::from(4_i32)),
            Real::from(4_i32)
        );
        assert_eq!(
            Real::diff_of_products(
                &Real::from(2_i32),
                &Real::from(5_i32),
                &Real::from(3_i32),
                &Real::from(4_i32),
            ),
            Real::from(-2_i32)
        );
        let left = [
            Real::new(Rational::fraction(1, 2).unwrap()),
            Real::new(Rational::fraction(1, 3).unwrap()),
            Real::new(Rational::fraction(1, 5).unwrap()),
            Real::new(Rational::fraction(1, 7).unwrap()),
            Real::new(Rational::fraction(1, 11).unwrap()),
        ];
        let right = [
            Real::new(Rational::fraction(2, 3).unwrap()),
            Real::new(Rational::fraction(3, 5).unwrap()),
            Real::new(Rational::fraction(5, 7).unwrap()),
            Real::new(Rational::fraction(7, 11).unwrap()),
            Real::new(Rational::fraction(11, 13).unwrap()),
        ];
        let expected = left
            .iter()
            .zip(&right)
            .map(|(l, r)| l * r)
            .fold(Real::zero(), |sum, term| &sum + &term);
        assert_eq!(Real::sum_products(&left, &right).unwrap(), expected);
        assert_eq!(
            Real::sum_products(&left[..2], &right[..3]),
            Err(Problem::DimensionMismatch)
        );
    }

    /// Return the orientation of three rational fixture points from the exact determinant
    /// of the two edge vectors. Collinearity gives zero.
    fn exact_affine_det2_sign(a: [&Real; 2], b: [&Real; 2], c: [&Real; 2]) -> RealSign {
        let [ax, ay] = a.map(|value| value.exact_rational().unwrap());
        let [bx, by] = b.map(|value| value.exact_rational().unwrap());
        let [cx, cy] = c.map(|value| value.exact_rational().unwrap());
        let determinant = (bx - &ax) * (cy - &ay) - (by - ay) * (cx - ax);
        if determinant.is_positive() {
            RealSign::Positive
        } else if determinant.is_negative() {
            RealSign::Negative
        } else {
            RealSign::Zero
        }
    }

    /// Compare the chosen projection axis with squared rational cross-product components.
    /// The reference takes the first maximum. Exercise a collapsed triangle and
    /// unrelated coordinate denominators.
    #[test]
    fn dominant_affine_cross_axis_word_path_is_exact() {
        let rational = |numerator, denominator| {
            Real::new(Rational::fraction(numerator, denominator).unwrap())
        };
        let a = [rational(7, 11), rational(-5, 13), rational(2, 17)];
        let b = [
            &a[0] + &rational(1, 2),
            a[1].clone(),
            a[2].clone(),
        ];
        let c = [
            a[0].clone(),
            &a[1] + &rational(2, 3),
            &a[2] + &rational(3, 5),
        ];

        assert_eq!(
            Real::exact_rational_dominant_affine_cross_axis(
                [&a[0], &a[1], &a[2]],
                [&b[0], &b[1], &b[2]],
                [&c[0], &c[1], &c[2]],
            ),
            Some((2, RealSign::Positive))
        );
        assert_eq!(
            Real::exact_rational_dominant_affine_cross_axis(
                [&a[0], &a[1], &a[2]],
                [&a[0], &a[1], &a[2]],
                [&c[0], &c[1], &c[2]],
            ),
            None
        );

        let mut state = 0x6a09_e667_f3bc_c909_u64;
        let mut random_real = || {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            let numerator = i64::try_from((state >> 32) % 101).unwrap() - 50;
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            let denominator = (state >> 32) % 19 + 1;
            Real::new(Rational::fraction(numerator, denominator).unwrap())
        };
        for _ in 0..256 {
            let points: [[Real; 3]; 3] =
                core::array::from_fn(|_| core::array::from_fn(|_| random_real()));
            let rationals = points.each_ref().map(|point| {
                point
                    .each_ref()
                    .map(|value| value.exact_rational_ref().unwrap())
            });
            let ab: [Rational; 3] =
                core::array::from_fn(|axis| rationals[1][axis] - rationals[0][axis]);
            let ac: [Rational; 3] =
                core::array::from_fn(|axis| rationals[2][axis] - rationals[0][axis]);
            let components = [
                Rational::signed_product_sum2(
                    [true, false],
                    [[&ab[1], &ac[2]], [&ab[2], &ac[1]]],
                ),
                Rational::signed_product_sum2(
                    [true, false],
                    [[&ab[2], &ac[0]], [&ab[0], &ac[2]]],
                ),
                Rational::signed_product_sum2(
                    [true, false],
                    [[&ab[0], &ac[1]], [&ab[1], &ac[0]]],
                ),
            ];
            let squares = components.each_ref().map(|value| value * value);
            let mut axis = 0;
            for candidate in 1..3 {
                if squares[candidate] > squares[axis] {
                    axis = candidate;
                }
            }
            let expected = if components[axis].is_positive() {
                Some((axis, RealSign::Positive))
            } else if components[axis].is_negative() {
                Some((axis, RealSign::Negative))
            } else {
                None
            };
            assert_eq!(
                Real::exact_rational_dominant_affine_cross_axis(
                    points[0].each_ref(),
                    points[1].each_ref(),
                    points[2].each_ref(),
                ),
                expected
            );
        }
    }

    /// Evaluate ax + by + cz + d over exact rational fixture values, including points on
    /// the plane.
    fn exact_linear_form3_sign(coefficients: [&Real; 4], point: [&Real; 3]) -> RealSign {
        let [a, b, c, d] = coefficients.map(|value| value.exact_rational().unwrap());
        let [x, y, z] = point.map(|value| value.exact_rational().unwrap());
        let value = a * x + b * y + c * z + d;
        if value.is_positive() {
            RealSign::Positive
        } else if value.is_negative() {
            RealSign::Negative
        } else {
            RealSign::Zero
        }
    }

    /// Return the sign of the rational determinant with rows a−d, b−d and c−d. A coplanar
    /// tetrahedron gives zero.
    fn exact_affine_det3_sign(
        a: [&Real; 3],
        b: [&Real; 3],
        c: [&Real; 3],
        d: [&Real; 3],
    ) -> RealSign {
        let [ax, ay, az] = a.map(|value| value.exact_rational().unwrap());
        let [bx, by, bz] = b.map(|value| value.exact_rational().unwrap());
        let [cx, cy, cz] = c.map(|value| value.exact_rational().unwrap());
        let [dx, dy, dz] = d.map(|value| value.exact_rational().unwrap());
        let adx = ax - &dx;
        let bdx = bx - &dx;
        let cdx = cx - dx;
        let ady = ay - &dy;
        let bdy = by - &dy;
        let cdy = cy - dy;
        let adz = az - &dz;
        let bdz = bz - &dz;
        let cdz = cz - dz;
        let determinant = adz * (&bdx * &cdy - &cdx * &bdy)
            + bdz * (&cdx * &ady - &adx * &cdy)
            + cdz * (adx * bdy - bdx * ady);
        if determinant.is_positive() {
            RealSign::Positive
        } else if determinant.is_negative() {
            RealSign::Negative
        } else {
            RealSign::Zero
        }
    }

    /// Translate the three rational circle points by the query point and lift each by its
    /// squared length. The determinant gives the oriented incircle sign.
    fn exact_incircle2d_sign(
        a: [&Real; 2],
        b: [&Real; 2],
        c: [&Real; 2],
        d: [&Real; 2],
    ) -> RealSign {
        let [ax, ay] = a.map(|value| value.exact_rational().unwrap());
        let [bx, by] = b.map(|value| value.exact_rational().unwrap());
        let [cx, cy] = c.map(|value| value.exact_rational().unwrap());
        let [dx, dy] = d.map(|value| value.exact_rational().unwrap());
        let adx = ax - &dx;
        let bdx = bx - &dx;
        let cdx = cx - dx;
        let ady = ay - &dy;
        let bdy = by - &dy;
        let cdy = cy - dy;
        let alift = &adx * &adx + &ady * &ady;
        let blift = &bdx * &bdx + &bdy * &bdy;
        let clift = &cdx * &cdx + &cdy * &cdy;
        let determinant = alift * (&bdx * &cdy - &cdx * &bdy)
            + blift * (&cdx * &ady - &adx * &cdy)
            + clift * (adx * bdy - bdx * ady);
        if determinant.is_positive() {
            RealSign::Positive
        } else if determinant.is_negative() {
            RealSign::Negative
        } else {
            RealSign::Zero
        }
    }

    /// Translate the four rational sphere points by the query and append squared lengths.
    /// Expand the resulting determinant in rational arithmetic to obtain the oriented sign.
    fn exact_insphere3d_sign(
        a: [&Real; 3],
        b: [&Real; 3],
        c: [&Real; 3],
        d: [&Real; 3],
        e: [&Real; 3],
    ) -> RealSign {
        let [ax, ay, az] = a.map(|value| value.exact_rational().unwrap());
        let [bx, by, bz] = b.map(|value| value.exact_rational().unwrap());
        let [cx, cy, cz] = c.map(|value| value.exact_rational().unwrap());
        let [dx, dy, dz] = d.map(|value| value.exact_rational().unwrap());
        let [ex, ey, ez] = e.map(|value| value.exact_rational().unwrap());
        let aex = ax - &ex;
        let bex = bx - &ex;
        let cex = cx - &ex;
        let dex = dx - ex;
        let aey = ay - &ey;
        let bey = by - &ey;
        let cey = cy - &ey;
        let dey = dy - ey;
        let aez = az - &ez;
        let bez = bz - &ez;
        let cez = cz - &ez;
        let dez = dz - ez;
        let ab = &aex * &bey - &bex * &aey;
        let bc = &bex * &cey - &cex * &bey;
        let cd = &cex * &dey - &dex * &cey;
        let da = &dex * &aey - &aex * &dey;
        let ac = &aex * &cey - &cex * &aey;
        let bd = &bex * &dey - &dex * &bey;
        let abc = &aez * &bc - &bez * &ac + &cez * &ab;
        let bcd = &bez * &cd - &cez * &bd + &dez * &bc;
        let cda = &cez * &da + &dez * &ac + &aez * &cd;
        let dab = &dez * &ab + &aez * &bd + &bez * &da;
        let alift = &aex * &aex + &aey * &aey + &aez * &aez;
        let blift = &bex * &bex + &bey * &bey + &bez * &bez;
        let clift = &cex * &cex + &cey * &cey + &cez * &cez;
        let dlift = &dex * &dex + &dey * &dey + &dez * &dez;
        let determinant = dlift * abc - clift * dab + blift * cda - alift * bcd;
        if determinant.is_positive() {
            RealSign::Positive
        } else if determinant.is_negative() {
            RealSign::Negative
        } else {
            RealSign::Zero
        }
    }

    /// Check both orientations of a dyadic triangle and require the filter to defer on
    /// degeneracy, unsupported coordinates and overflowing products.
    #[test]
    fn certified_affine_det2_sign_only_returns_exact_signs() {
        let positive = [
            Real::try_from(0.25_f64).unwrap(),
            Real::try_from(-0.5_f64).unwrap(),
        ];
        let right = [
            Real::try_from(2.0_f64).unwrap(),
            Real::try_from(-0.5_f64).unwrap(),
        ];
        let above = [
            Real::try_from(0.25_f64).unwrap(),
            Real::try_from(1.5_f64).unwrap(),
        ];
        assert_eq!(
            Real::certified_affine_det2_sign(
                [&positive[0], &positive[1]],
                [&right[0], &right[1]],
                [&above[0], &above[1]],
            ),
            Some(RealSign::Positive),
        );
        assert_eq!(
            Real::certified_affine_det2_sign(
                [&positive[0], &positive[1]],
                [&above[0], &above[1]],
                [&right[0], &right[1]],
            ),
            Some(RealSign::Negative),
        );

        let collinear = [Real::from(3_i32), Real::from(3_i32)];
        assert_eq!(
            Real::certified_affine_det2_sign(
                [&positive[0], &positive[1]],
                [&collinear[0], &collinear[1]],
                [&collinear[0], &collinear[1]],
            ),
            None,
        );

        let third = Real::new(Rational::fraction(1, 3).unwrap());
        assert_eq!(
            Real::certified_affine_det2_sign(
                [&third, &positive[1]],
                [&right[0], &right[1]],
                [&above[0], &above[1]],
            ),
            None,
        );
        assert_eq!(
            Real::certified_affine_det2_sign(
                [&Real::pi(), &positive[1]],
                [&right[0], &right[1]],
                [&above[0], &above[1]],
            ),
            None,
        );

        let huge = Real::try_from(f64::MAX).unwrap();
        assert_eq!(
            Real::certified_affine_det2_sign(
                [&Real::zero(), &Real::zero()],
                [&huge, &Real::zero()],
                [&Real::zero(), &huge],
            ),
            None,
        );
    }

    /// Exercise an underflowed product beside a normal determinant and a determinant whose
    /// entire scale is subnormal. Only the former has enough separation to certify
    /// orientation.
    #[test]
    fn certified_affine_det2_sign_bounds_subnormal_products_absolutely() {
        let zero = Real::zero();
        let min_normal = Real::try_from(f64::MIN_POSITIVE).unwrap();
        let one = Real::one();
        let small = Real::try_from(2.0_f64.powi(-100)).unwrap();

        // The first product underflows into the subnormal range, but the
        // normal aggregate bound dominates its absolute rounding error.
        assert_eq!(
            Real::certified_affine_det2_sign(
                [&zero, &zero],
                [&min_normal, &one],
                [&one, &small],
            ),
            Some(RealSign::Negative),
        );

        // When the aggregate itself is subnormal, the filter stays
        // inconclusive and leaves the decision to the exact fallback.
        let half = Real::try_from(0.5_f64).unwrap();
        assert_eq!(
            Real::certified_affine_det2_sign(
                [&zero, &zero],
                [&min_normal, &zero],
                [&zero, &half],
            ),
            None,
        );
    }

    /// Prepare the dyadic plane with coefficients 2, −3, 5 and −7. Check both open half-
    /// spaces and the filter's response to cancellation, non-dyadic data and overflow.
    #[test]
    fn linear_form3_filter_only_returns_exact_signs() {
        let coefficients = [
            Real::from(2_i32),
            Real::from(-3_i32),
            Real::from(5_i32),
            Real::from(-7_i32),
        ];
        let positive = [Real::from(4_i32), Real::zero(), Real::zero()];
        let negative = [Real::zero(), Real::zero(), Real::zero()];
        let boundary = [Real::one(), Real::zero(), Real::one()];
        let coefficient_refs = [
            &coefficients[0],
            &coefficients[1],
            &coefficients[2],
            &coefficients[3],
        ];
        let filter =
            LinearForm3Filter::from_reals(coefficient_refs).expect("dyadic coefficients should fit");
        for point in [&positive, &negative] {
            let point_refs = [&point[0], &point[1], &point[2]];
            assert_eq!(
                filter.sign(point_refs),
                Some(exact_linear_form3_sign(coefficient_refs, point_refs)),
            );
        }
        assert_eq!(
            filter.sign([&boundary[0], &boundary[1], &boundary[2]]),
            None,
        );

        let third = Real::new(Rational::fraction(1, 3).unwrap());
        assert!(
            LinearForm3Filter::from_reals([
                &third,
                &coefficients[1],
                &coefficients[2],
                &coefficients[3],
            ])
            .is_none(),
        );
        assert_eq!(
            filter.sign([&Real::pi(), &positive[1], &positive[2]]),
            None,
        );

        let huge = Real::try_from(f64::MAX).unwrap();
        let huge_filter = LinearForm3Filter::from_reals([
            &huge,
            &coefficients[1],
            &coefficients[2],
            &coefficients[3],
        ])
        .expect("finite dyadic coefficients should fit");
        assert_eq!(
            huge_filter.sign([&huge, &positive[1], &positive[2]]),
            None,
        );
    }

    /// Exercise a rational homogeneous plane with coefficient 1/3. Compare signs on each
    /// side of its boundary through retained queries and the affine lift.
    #[test]
    fn rational_linear_form4_filter_preserves_exact_signs() {
        let third = Rational::fraction(1, 3).unwrap();
        let coefficients = [
            Real::new(third),
            Real::from(-3_i32),
            Real::from(5_i32),
            Real::from(-7_i32),
        ];
        let filter = RationalLinearForm4Filter::from_reals([
            &coefficients[0],
            &coefficients[1],
            &coefficients[2],
            &coefficients[3],
        ])
        .expect("finite rational coefficients should fit");
        let zero = Rational::zero();
        let three = Rational::new(3);
        let positive = Rational::new(66);
        let negative = Rational::new(60);
        let boundary = Rational::new(63);
        assert_eq!(
            filter.sign_rationals([
                &positive,
                &zero,
                &zero,
                &three,
            ]),
            Some(RealSign::Positive),
        );
        assert_eq!(
            filter.sign_rationals([
                &negative,
                &zero,
                &zero,
                &three,
            ]),
            Some(RealSign::Negative),
        );
        assert_eq!(
            filter.sign_rationals([
                &boundary,
                &zero,
                &zero,
                &three,
            ]),
            None,
        );
        assert_eq!(
            Real::certified_rational_linear_form4_sign(
                [
                    &coefficients[0],
                    &coefficients[1],
                    &coefficients[2],
                    &coefficients[3],
                ],
                [&positive, &zero, &zero, &three],
            ),
            Some(RealSign::Positive),
        );

        let positive_query =
            RationalLinearForm4Query::from_rationals([
                &positive,
                &zero,
                &zero,
                &three,
            ])
            .expect("finite rational query should fit");
        assert_eq!(
            filter.sign(&positive_query),
            Some(RealSign::Positive),
        );
        let negative_query =
            RationalLinearForm4Query::from_rationals([
                &negative,
                &zero,
                &zero,
                &three,
            ])
            .expect("finite rational query should fit");
        assert_eq!(
            filter.sign(&negative_query),
            Some(RealSign::Negative),
        );
        let boundary_query =
            RationalLinearForm4Query::from_rationals([
                &boundary,
                &zero,
                &zero,
                &three,
            ])
            .expect("finite rational query should fit");
        assert_eq!(filter.sign(&boundary_query), None);

        let affine_query =
            RationalLinearForm4Query::from_affine_point3([
                &positive,
                &zero,
                &zero,
            ])
            .expect("finite affine rational query should fit");
        let affine_coefficients = [
            Real::new(Rational::fraction(1, 3).unwrap()),
            Real::zero(),
            Real::zero(),
            Real::from(-21_i32),
        ];
        let affine_filter =
            RationalLinearForm4Filter::from_reals([
                &affine_coefficients[0],
                &affine_coefficients[1],
                &affine_coefficients[2],
                &affine_coefficients[3],
            ])
            .expect("finite affine coefficients should fit");
        assert_eq!(
            affine_filter.sign(&affine_query),
            Some(RealSign::Positive),
        );
    }

    /// Check the normalized coefficients of (3, −4, 12, 7) lane by lane after division by
    /// eight so orientation and relative magnitudes are preserved.
    #[test]
    fn rational_linear_form4_filter_exposes_positive_scale_normalization() {
        let coefficients = [
            Real::from(3_i32),
            Real::from(-4_i32),
            Real::from(12_i32),
            Real::from(7_i32),
        ];
        let filter = RationalLinearForm4Filter::from_reals([
            &coefficients[0],
            &coefficients[1],
            &coefficients[2],
            &coefficients[3],
        ])
        .expect("small integer coefficients should fit");

        assert_eq!(
            filter.normalized_coefficients(),
            [0.375, -0.5, 1.5, 0.875],
        );
    }

    /// Scale minimum-normal coefficient and query vectors independently to units and
    /// certify their positive dot product. A query containing only a smallest subnormal and
    /// zeros must defer.
    #[test]
    fn rational_linear_form4_relative_conversion_normalizes_minimum_normal() {
        let minimum = Real::try_from(f64::MIN_POSITIVE).unwrap();
        let minimum_rational = minimum.exact_rational_ref().unwrap();
        assert!(Real::exact_rational_real_f64_with_error(&minimum).is_none());

        let zero = Real::zero();
        let zero_rational = zero.exact_rational_ref().unwrap();
        let filter = RationalLinearForm4Filter::from_reals([
            &minimum,
            &zero,
            &zero,
            &zero,
        ])
        .expect("relative normalization rescales the minimum normal");
        let query = RationalLinearForm4Query::from_rationals([
            minimum_rational,
            zero_rational,
            zero_rational,
            zero_rational,
        ])
        .expect("relative normalization rescales the minimum normal");
        assert_eq!(filter.coefficients, [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(query.values, [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(filter.sign(&query), Some(RealSign::Positive));

        let subnormal = Real::try_from(f64::from_bits(1)).unwrap();
        assert!(RationalLinearForm4Query::from_rationals([
            subnormal.exact_rational_ref().unwrap(),
            zero_rational,
            zero_rational,
            zero_rational,
        ])
        .is_none());
    }

    /// Compare relative normalization with explicit power-of-two scaling across every
    /// normal binary64 exponent. Exercise signed lanes, a wide exponent spread and
    /// nonfinite inputs.
    #[test]
    fn rational_linear_form4_normalization_handles_every_normal_exponent() {
        /// Scale the four lanes by the reciprocal leading power of two of their largest
        /// magnitude. Preserve all-zero input and decline invalid scales or loss of a
        /// nonzero normal lane.
        fn reference(mut values: [f64; 4]) -> Option<[f64; 4]> {
            /// Select the eleven exponent bits of a binary64 magnitude to construct its
            /// leading power of two.
            const EXPONENT_MASK: u64 = 0x7ff0_0000_0000_0000;
            /// Smallest unsigned magnitude encoding accepted for a normalized nonzero lane.
            const MIN_NORMAL_MAGNITUDE_BITS: u64 = f64::MIN_POSITIVE.to_bits();
            let max_magnitude_bits = values
                .iter()
                .map(|value| value.to_bits() & i64::MAX as u64)
                .max()
                .unwrap_or(0);
            if max_magnitude_bits == 0 {
                return Some(values);
            }
            let scale_bits = max_magnitude_bits & EXPONENT_MASK;
            if scale_bits == 0 || scale_bits == EXPONENT_MASK {
                return None;
            }
            let inverse_scale = 1.0 / f64::from_bits(scale_bits);
            for value in &mut values {
                let was_nonzero = value.to_bits() << 1 != 0;
                *value *= inverse_scale;
                let magnitude_bits = value.to_bits() & i64::MAX as u64;
                if was_nonzero && magnitude_bits < MIN_NORMAL_MAGNITUDE_BITS {
                    return None;
                }
            }
            Some(values)
        }

        for exponent in 1..=2046_u64 {
            let scale = f64::from_bits(exponent << 52);
            for span in [0, 1, 499, 500, 501, 511, 512, 1022, 2045] {
                let lane_exponent = exponent.saturating_sub(span).max(1);
                let lane = f64::from_bits(
                    (lane_exponent << 52)
                        | [0, 1, 1_u64 << 51, (1_u64 << 52) - 1]
                            [(span % 4) as usize],
                );
                let values = [scale, -lane, 0.0, -0.0];
                assert_eq!(
                    Real::normalize_rational_linear_form4_values(values),
                    reference(values),
                    "normal exponent {exponent}, span {span}",
                );
            }
        }
        for values in [
            [f64::INFINITY, 1.0, 0.0, 0.0],
            [f64::NAN, 1.0, 0.0, 0.0],
        ] {
            assert_eq!(
                Real::normalize_rational_linear_form4_values(values),
                reference(values),
            );
        }
        for values in [
            [f64::MIN_POSITIVE, f64::from_bits(1), -0.0, 0.0],
            [
                f64::MIN_POSITIVE,
                f64::from_bits((1_u64 << 52) - 1),
                0.0,
                0.0,
            ],
            [f64::MAX, f64::from_bits(1), 0.0, -0.0],
        ] {
            assert_eq!(
                Real::normalize_rational_linear_form4_values(values),
                reference(values),
            );
        }
    }

    /// Check a positive dot product, then require deferral on overflow, a subnormal product
    /// and near cancellation at the bottom of the normal range.
    #[test]
    fn rational_linear_form4_filter_rejects_unsafe_f64_ranges() {
        assert_eq!(
            Real::certified_rational_linear_form4_sign_f64(
                [1.0, 2.0, 3.0, 4.0],
                [1.0; 4],
            ),
            Some(RealSign::Positive),
        );
        assert_eq!(
            Real::certified_rational_linear_form4_sign_f64(
                [f64::MAX, 0.0, 0.0, 0.0],
                [2.0, 0.0, 0.0, 0.0],
            ),
            None,
        );
        assert_eq!(
            Real::certified_rational_linear_form4_sign_f64(
                [f64::MIN_POSITIVE, 0.0, 0.0, 0.0],
                [0.5, 0.0, 0.0, 0.0],
            ),
            None,
        );

        let twice_minimum = 2.0 * f64::MIN_POSITIVE;
        let adjacent = f64::from_bits(twice_minimum.to_bits() - 1);
        assert_eq!(
            Real::certified_rational_linear_form4_sign_f64(
                [twice_minimum, -adjacent, 0.0, 0.0],
                [1.0; 4],
            ),
            None,
        );
    }

    /// Compare certified crossing coordinates with rational interpolation at opposite-sign
    /// endpoints. Require enough completed crossings to detect a filter that always defers.
    #[test]
    fn rational_linear_form4_segment_intersection_enclosure_contains_exact_coordinates() {
        /// Evaluate the signed affine plane functional at a rational endpoint for the
        /// independent crossing calculation.
        fn support(coefficients: &[Rational; 4], point: &[Rational; 3]) -> Rational {
            Rational::signed_product_sum(
                [true; 4],
                [
                    [&coefficients[0], &point[0]],
                    [&coefficients[1], &point[1]],
                    [&coefficients[2], &point[2]],
                    [&coefficients[3], Rational::one_ref()],
                ],
            )
        }

        let mut state = 0x6a09_e667_f3bc_c909_u64;
        let mut certified = 0_usize;
        for _ in 0..20_000 {
            let mut next_rational = || {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let numerator = i64::try_from(state % 2_000_001).unwrap() - 1_000_000;
                let denominator = state.rotate_left(29) % 1_000_003 + 1;
                Rational::fraction(numerator, denominator).unwrap()
            };
            let coefficients: [Rational; 4] = core::array::from_fn(|_| next_rational());
            if coefficients[..3].iter().all(Rational::is_zero) {
                continue;
            }
            let first: [Rational; 3] = core::array::from_fn(|_| next_rational());
            let second: [Rational; 3] = core::array::from_fn(|_| next_rational());
            let first_support = support(&coefficients, &first);
            let second_support = support(&coefficients, &second);
            if !((first_support.is_positive() && second_support.is_negative())
                || (first_support.is_negative() && second_support.is_positive()))
            {
                continue;
            }

            let coefficient_reals = coefficients.clone().map(Real::new);
            let Some(filter) = RationalLinearForm4Filter::from_reals([
                &coefficient_reals[0],
                &coefficient_reals[1],
                &coefficient_reals[2],
                &coefficient_reals[3],
            ]) else {
                continue;
            };
            let Some(first_query) = RationalLinearForm4Query::from_affine_point3([
                &first[0], &first[1], &first[2],
            ]) else {
                continue;
            };
            let Some(second_query) = RationalLinearForm4Query::from_affine_point3([
                &second[0],
                &second[1],
                &second[2],
            ]) else {
                continue;
            };
            let axis = (state as usize) % 3;
            let Some(enclosure) = filter.segment_intersection_coordinate_enclosure(
                &first_query,
                &second_query,
                axis,
            ) else {
                continue;
            };
            let numerator = Rational::signed_product_sum(
                [true, false],
                [
                    [&first_support, &second[axis]],
                    [&second_support, &first[axis]],
                ],
            );
            let denominator = &first_support - &second_support;
            let exact = &numerator / &denominator;
            let exact_enclosure = exact.to_f64_enclosure().unwrap();
            assert!(
                enclosure[0] <= exact_enclosure[0] && enclosure[1] >= exact_enclosure[1],
                "{enclosure:?} does not contain {exact_enclosure:?}"
            );
            certified += 1;
        }
        assert!(certified > 4_000, "only {certified} crossings certified");
    }

    /// Pair a proper crossing with same-side and on-plane endpoints, an invalid projection
    /// axis and an overflowing input. Each unsafe case must decline its enclosure.
    #[test]
    fn rational_linear_form4_segment_intersection_enclosure_declines_every_unsafe_boundary() {
        let coefficients = [Real::zero(), Real::one(), Real::zero(), Real::zero()];
        let filter = RationalLinearForm4Filter::from_reals([
            &coefficients[0],
            &coefficients[1],
            &coefficients[2],
            &coefficients[3],
        ])
        .unwrap();
        let point = |x: i64, y: i64| {
            let [x, y, zero] = [Rational::new(x), Rational::new(y), Rational::zero()];
            RationalLinearForm4Query::from_affine_point3([&x, &y, &zero]).unwrap()
        };
        let positive = point(3, 1);
        let negative = point(-5, -1);
        let on_plane = point(7, 0);
        let same_side = point(11, 2);

        let enclosure = filter
            .segment_intersection_coordinate_enclosure(&positive, &negative, 0)
            .expect("a finite proper crossing is certifiable");
        assert!(enclosure[0] <= -1.0 && enclosure[1] >= -1.0);
        assert!(
            filter
                .segment_intersection_coordinate_enclosure(&positive, &negative, 3)
                .is_none()
        );
        assert!(
            filter
                .segment_intersection_coordinate_enclosure(&positive, &same_side, 0)
                .is_none()
        );
        assert!(
            filter
                .segment_intersection_coordinate_enclosure(&positive, &on_plane, 0)
                .is_none()
        );

        let positive_overflow = RationalLinearForm4Query {
            values: [f64::MAX, 1.0, 0.0, 1.0],
        };
        let negative_overflow = RationalLinearForm4Query {
            values: [f64::MAX, -1.0, 0.0, 1.0],
        };
        assert!(
            filter
                .segment_intersection_coordinate_enclosure(
                    &positive_overflow,
                    &negative_overflow,
                    0,
                )
                .is_none()
        );
    }

    /// A stop flag materializes the unit basis without changing the rational
    /// coefficient. Check fresh and shared eligibility, reversal, and the line
    /// boundary as the same flag changes on an endpoint and a query.
    #[test]
    fn rational_line_with_attached_signal() {
        use std::sync::atomic::Ordering;
        let stop = Arc::new(AtomicBool::new(false));
        let mut third = Real::from(Rational::fraction(1, 3).unwrap());
        third.abort(stop.clone());
        let query = third.clone();
        let zero = Real::zero();
        let one = Real::one();
        let from = [&zero, &zero];
        let to = [&third, &zero];
        let line = RationalLine2Filter::from_reals(from, to).unwrap();
        for cancelled in [false, true, false] {
            stop.store(cancelled, Ordering::Relaxed);
            assert_eq!(line.sign_reals([&zero, &one]), Some(RealSign::Positive));
            assert_eq!(line.sign_reals([&one, &query]), Some(RealSign::Positive));
            assert_eq!(line.sign_reals([&query, &zero]), None);
            assert_eq!(
                Real::certified_rational_line2_sign(to, from, [&one, &query]),
                Some(RealSign::Negative)
            );
            assert!(Arc::ptr_eq(query.abort_signal().unwrap(), &stop));
        }
    }

    /// A tiny displacement has a certified box even when its nearest
    /// projection is zero. Retain a separated line sign, and decline a
    /// side that the compact point enclosure cannot distinguish.
    #[test]
    fn subnormal_dyadic_point_query_preserves_uncertainty() {
        let zero = Rational::zero();
        let one = Rational::one();
        let tiny = Rational::new(2).powi((-1076).into()).unwrap();
        let negative = -tiny.clone();
        let point = RationalPoint3Query::from_rationals([&negative, &one, &tiny]).unwrap();
        for (axis, coordinate) in [(0, &negative), (2, &tiny)] {
            let [lo, hi] = point.certified_enclosure(axis);
            assert!(Rational::try_from(lo).unwrap() <= *coordinate);
            assert!(*coordinate <= Rational::try_from(hi).unwrap());
        }
        let from = RationalPoint3Query::from_rationals([&zero, &zero, &zero]).unwrap();
        let to = RationalPoint3Query::from_rationals([&one, &zero, &zero]).unwrap();
        let sign = |axes| RationalLine2Filter::from_point3(&from, &to, axes)
            .unwrap()
            .sign_point3(&point, axes);
        assert_eq!(sign([0, 1]), Some(RealSign::Positive));
        assert_eq!(sign([0, 2]), None);
        assert_eq!(sign([1, 0]), Some(RealSign::Negative));
        assert_eq!(sign([2, 0]), None);
        let projected = RationalLine2Filter::from_point3(&to, &from, [0, 1]).unwrap();
        assert_eq!(
            projected.sign_point3_pair([&point, &from], [0, 1]),
            [Some(RealSign::Negative), None]
        );

        // The unused x difference overflows. The determinant is still
        // exactly positive in the xy plane and negative after swapping axes.
        let start = RationalPoint3Query::from_certified_enclosures([
            [-f64::MAX / 2.0; 2], [0.0; 2], [0.0; 2],
        ]).unwrap();
        let distant = RationalPoint3Query::from_certified_enclosures([
            [f64::MAX; 2], [1.0; 2], [0.0; 2],
        ]).unwrap();
        for (axes, expected) in [([0, 1], RealSign::Positive), ([1, 0], RealSign::Negative)] {
            let line = RationalLine2Filter::from_point3(&start, &from, axes).unwrap();
            assert_eq!(line.sign_point3(&distant, axes), Some(expected));
        }

        // A zero center alone cannot eliminate a term. The possible y
        // slope spans both signs of the determinant for the distant point.
        let uncertain = RationalPoint3Query::from_certified_enclosures([
            [1.0, 1.0], [-1.0, 1.0], [0.0, 0.0],
        ]).unwrap();
        let far = RationalPoint3Query::from_rationals([&Rational::new(2), &one, &zero]).unwrap();
        let tilted = RationalLine2Filter::from_point3(&from, &uncertain, [0, 1]).unwrap();
        assert_eq!(tilted.sign_point3(&far, [0, 1]), None);
        let vertical = RationalLine2Filter::from_point3(&from, &uncertain, [1, 0]).unwrap();
        assert_eq!(vertical.sign_point3(&far, [1, 0]), None);
    }

    /// Check projected line signs and paired endpoint queries for a rational slope,
    /// including degenerate projections. Exercise the size bound and keep untrusted
    /// primitive cache entries from supplying sign evidence.
    #[test]
    fn rational_line2_filter_preserves_exact_signs() {
        let retained_numerator = (BigUint::from(1_u8) << 96_usize) + BigUint::from(1_u8);
        let retained_denominator = (BigUint::from(1_u8) << 80_usize) + BigUint::from(3_u8);
        let retained = Rational::from_bigint_fraction(
            BigInt::from_biguint(Sign::Plus, retained_numerator),
            retained_denominator,
        )
        .unwrap();
        assert!(!retained.has_relative_f64_filter_view());
        let prewarmed_real = Real::from(retained.clone());
        let prewarmed_view = prewarmed_real
            .to_f64_lossy()
            .expect("stable rational should have a generic lossy view");
        let retained_real = Real::from(retained.clone());
        let first_view = Real::exact_rational_real_f64_with_error(&retained_real)
            .expect("ordinary rational should support a relative filter view");
        assert!(retained.has_relative_f64_filter_view());
        assert_eq!(
            Real::exact_rational_real_f64_with_error(&retained_real),
            Some(first_view)
        );
        assert!(retained.has_relative_f64_filter_view());
        assert_eq!(
            Real::exact_rational_real_f64_with_error(&retained_real),
            Some(first_view)
        );
        assert_eq!(
            Real::exact_rational_real_f64_with_error(&prewarmed_real),
            Some(first_view),
            "shared eligibility must certify an independently prewarmed Real cache"
        );
        assert_eq!(prewarmed_view, first_view.0);

        let concurrent_numerator = (BigUint::from(1_u8) << 112_usize) + BigUint::from(5_u8);
        let concurrent_denominator = (BigUint::from(1_u8) << 93_usize) + BigUint::from(7_u8);
        let concurrent = Rational::from_bigint_fraction(
            BigInt::from_biguint(Sign::Plus, concurrent_numerator),
            concurrent_denominator,
        )
        .unwrap();
        let concurrent_reals = (0..8)
            .map(|_| Real::from(concurrent.clone()))
            .collect::<Vec<_>>();
        std::thread::scope(|scope| {
            for value in &concurrent_reals {
                scope.spawn(move || {
                    for _ in 0..64 {
                        assert!(Real::exact_rational_real_f64_with_error(value).is_some());
                    }
                });
            }
        });
        assert!(concurrent.has_relative_f64_filter_view());

        let huge_numerator = (BigUint::from(1_u8) << 2048_usize) + BigUint::from(1_u8);
        let huge_denominator = &huge_numerator + BigUint::from(2_u8);
        let huge = Rational::from_bigint_fraction(
            BigInt::from_biguint(Sign::Plus, huge_numerator),
            huge_denominator,
        )
        .unwrap();
        // Operands wider than binary64 now take the direct, correctly rounded
        // conversion, so this value can carry a certified view. A cache entry
        // that the direct route did not establish is still never consumed as
        // predicate evidence: poison the cache first.
        let huge_real = Real::from(huge.clone());
        huge_real
            .primitive_approx_cache
            .set(PrimitiveApproxCache::F64(Some(2.0)));
        assert!(!huge.has_relative_f64_filter_view());
        assert_eq!(
            Real::exact_rational_real_f64_with_error(&huge_real),
            Some((1.0, 32.0 * f64::EPSILON)),
            "a generic lossy cache entry is not certified predicate evidence"
        );
        assert!(huge.has_relative_f64_filter_view());
        assert_eq!(huge_real.to_f64_lossy(), Some(1.0));

        let zero = Rational::zero();
        let third = Rational::fraction(1, 3).unwrap();
        let two_thirds = Rational::fraction(2, 3).unwrap();
        let one = Rational::one();
        let two = Rational::new(2);
        let three = Rational::new(3);
        let zero_real = Real::from(zero.clone());
        let third_real = Real::from(third.clone());
        let two_thirds_real = Real::from(two_thirds.clone());
        let one_real = Real::from(one.clone());
        let two_real = Real::from(two.clone());
        let three_real = Real::from(three.clone());
        let line = RationalLine2Filter::from_reals(
            [&zero_real, &zero_real],
            [&third_real, &two_thirds_real],
        )
        .expect("finite rational line should construct");
        assert_eq!(
            line.sign_reals([&one_real, &three_real]),
            Some(RealSign::Positive),
        );
        assert_eq!(
            line.sign_reals([&two_real, &three_real]),
            Some(RealSign::Negative),
        );
        assert_eq!(line.sign_reals([&one_real, &two_real]), None);
        assert_eq!(
            Real::certified_rational_line2_sign(
                [&zero_real, &zero_real],
                [&third_real, &two_thirds_real],
                [&one_real, &three_real],
            ),
            Some(RealSign::Positive),
        );

        let height = Rational::new(9);
        let from = RationalPoint3Query::from_rationals([&zero, &zero, &height])
            .expect("finite rational point should construct");
        let to = RationalPoint3Query::from_rationals([&third, &two_thirds, &height])
            .expect("finite rational point should construct");
        let projected = RationalLine2Filter::from_point3(&from, &to, [0, 1])
            .expect("distinct valid axes should construct");
        let positive = RationalPoint3Query::from_rationals([&one, &three, &height])
            .expect("finite rational point should construct");
        let negative = RationalPoint3Query::from_rationals([&two, &three, &height])
            .expect("finite rational point should construct");
        let boundary = RationalPoint3Query::from_rationals([&one, &two, &height])
            .expect("finite rational point should construct");
        assert_eq!(
            projected.sign_point3(&positive, [0, 1]),
            Some(RealSign::Positive),
        );
        assert_eq!(
            projected.sign_point3(&negative, [0, 1]),
            Some(RealSign::Negative),
        );
        assert_eq!(projected.sign_point3(&boundary, [0, 1]), None);
        assert_eq!(
            projected.sign_point3_pair([&positive, &negative], [0, 1]),
            [Some(RealSign::Positive), Some(RealSign::Negative)],
        );
        assert_eq!(
            projected.sign_point3_pair([&boundary, &positive], [0, 1]),
            [None, Some(RealSign::Positive)],
        );
        assert!(RationalLine2Filter::from_point3(&from, &to, [1, 1]).is_none());
        assert!(projected.sign_point3(&positive, [0, 3]).is_none());
        assert_eq!(
            projected.sign_point3_pair([&positive, &negative], [0, 3]),
            [None, None],
        );

        assert_eq!(core::mem::size_of::<RationalPoint3Query>(), 48);
        let supplied_bounds = [[-1.0, -0.5], [2.0, 2.0_f64.next_up()], [-3.0, 4.0]];
        let bounded = RationalPoint3Query::from_certified_enclosures(supplied_bounds)
            .expect("finite certified point bounds should construct");
        for (axis, [lower, upper]) in supplied_bounds.into_iter().enumerate() {
            let retained = bounded.certified_enclosure(axis);
            assert!(retained[0] <= lower);
            assert!(retained[1] >= upper);
        }
        let least_subnormal = f64::from_bits(1);
        let subnormal = RationalPoint3Query::from_certified_enclosures([
            [0.0, least_subnormal],
            [0.0, 0.0],
            [-0.0, 0.0],
        ])
        .expect("a finite subnormal-width enclosure should remain representable");
        let retained = subnormal.certified_enclosure(0);
        assert!(retained[0] <= 0.0 && retained[1] >= least_subnormal);
        assert!(RationalPoint3Query::from_certified_enclosures([
            [-f64::MAX, f64::MAX],
            [0.0, 0.0],
            [0.0, 0.0],
        ])
        .is_none());

        let enclosed = |point: [&Rational; 3]| {
            RationalPoint3Query::from_certified_enclosures(
                point.map(|coordinate| coordinate.to_f64_enclosure().unwrap()),
            )
            .expect("finite rational enclosures should construct")
        };
        let enclosed_from = enclosed([&zero, &zero, &height]);
        let enclosed_to = enclosed([&third, &two_thirds, &height]);
        let enclosed_line =
            RationalLine2Filter::from_point3(&enclosed_from, &enclosed_to, [0, 1]).unwrap();
        assert_eq!(
            enclosed_line.sign_point3(&enclosed([&one, &three, &height]), [0, 1]),
            Some(RealSign::Positive)
        );
        assert_eq!(
            enclosed_line.sign_point3(&enclosed([&two, &three, &height]), [0, 1]),
            Some(RealSign::Negative)
        );
        assert_eq!(
            enclosed_line.sign_point3(&enclosed([&one, &two, &height]), [0, 1]),
            None
        );
        assert!(
            RationalPoint3Query::from_certified_enclosures([
                [1.0, 0.0],
                [0.0, 0.0],
                [0.0, 0.0],
            ])
            .is_none()
        );
        assert!(
            RationalPoint3Query::from_certified_enclosures([
                [0.0, f64::INFINITY],
                [0.0, 0.0],
                [0.0, 0.0],
            ])
            .is_none()
        );
    }

    /// Check every certified planar orientation against the rational determinant and
    /// require more than half of the sampled triples to receive an answer.
    #[test]
    fn certified_enclosure_line_filter_matches_exact_randomized_rationals() {
        let mut state = 0xbb67_ae85_84ca_a73b_u64;
        let mut certified = 0_u32;
        for _ in 0..20_000 {
            let rationals: [Rational; 9] = core::array::from_fn(|_| {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let numerator = i64::try_from(state % 2_000_001).unwrap() - 1_000_000;
                let denominator = state.rotate_left(23) % 1_000_003 + 1;
                Rational::fraction(numerator, denominator).unwrap()
            });
            let query = |offset: usize| {
                RationalPoint3Query::from_certified_enclosures([
                    rationals[offset].to_f64_enclosure().unwrap(),
                    rationals[offset + 1].to_f64_enclosure().unwrap(),
                    rationals[offset + 2].to_f64_enclosure().unwrap(),
                ])
                .unwrap()
            };
            let a_query = query(0);
            let b_query = query(3);
            let c_query = query(6);
            let filter = RationalLine2Filter::from_point3(&a_query, &b_query, [0, 1]).unwrap();
            let Some(filtered) = filter.sign_point3(&c_query, [0, 1]) else {
                continue;
            };
            let values = rationals.clone().map(Real::from);
            assert_eq!(
                filtered,
                exact_affine_det2_sign(
                    [&values[0], &values[1]],
                    [&values[3], &values[4]],
                    [&values[6], &values[7]],
                )
            );
            certified += 1;
        }
        assert!(certified > 10_000, "filter certified only {certified} cases");
    }

    /// Check signed plane evaluations using the one-shot dyadic filter and require deferral
    /// when a coefficient falls outside its exact conversion domain.
    #[test]
    fn certified_linear_form3_filter_only_returns_exact_signs() {
        let coefficients = [
            Real::from(2_i32),
            Real::from(-3_i32),
            Real::from(5_i32),
            Real::from(-7_i32),
        ];
        let positive = [Real::from(4_i32), Real::zero(), Real::zero()];
        let negative = [Real::zero(), Real::zero(), Real::zero()];
        let boundary = [Real::one(), Real::zero(), Real::one()];
        let coefficient_refs = [
            &coefficients[0],
            &coefficients[1],
            &coefficients[2],
            &coefficients[3],
        ];

        for point in [&positive, &negative] {
            let point_refs = [&point[0], &point[1], &point[2]];
            assert_eq!(
                Real::certified_linear_form3_sign(coefficient_refs, point_refs),
                Some(exact_linear_form3_sign(coefficient_refs, point_refs)),
            );
        }
        assert_eq!(
            Real::certified_linear_form3_sign(
                coefficient_refs,
                [&boundary[0], &boundary[1], &boundary[2]],
            ),
            None,
        );

        let third = Real::new(Rational::fraction(1, 3).unwrap());
        assert_eq!(
            Real::certified_linear_form3_sign(
                [
                    &third,
                    &coefficients[1],
                    &coefficients[2],
                    &coefficients[3],
                ],
                [&positive[0], &positive[1], &positive[2]],
            ),
            None,
        );
    }

    /// Compare certified signs of sampled dyadic affine forms with rational evaluation and
    /// enforce a minimum number of certified queries.
    #[test]
    fn linear_form3_filter_matches_exact_randomized_values() {
        let mut state = 0xbb67_ae85_84ca_a73b_u64;
        let mut certified = 0_u32;

        for _ in 0..20_000 {
            let mut coordinates = [0.0_f64; 7];
            for coordinate in &mut coordinates {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let exponent = ((state >> 52) % 201 + 923) << 52;
                *coordinate = f64::from_bits((state & 0x800f_ffff_ffff_ffff) | exponent);
            }
            let values = coordinates.map(|value| Real::try_from(value).unwrap());
            let coefficients = [&values[0], &values[1], &values[2], &values[3]];
            let point = [&values[4], &values[5], &values[6]];
            let filter = LinearForm3Filter::from_reals(coefficients)
                .expect("finite dyadic coefficients should fit");
            if let Some(filtered) = filter.sign(point) {
                assert_eq!(
                    filtered,
                    exact_linear_form3_sign(coefficients, point),
                    "coordinates={coordinates:?}",
                );
                certified += 1;
            }
        }

        assert!(certified > 10_000, "filter certified only {certified} cases");
    }

    /// Compare prepared and one-shot orientations on both sides of a fixed line and on the
    /// line itself. Check refusal for an unrepresentable direction.
    #[test]
    fn affine_det2_filter_matches_one_shot_filter() {
        let a = [Real::try_from(-1.0_f64).unwrap(), Real::try_from(-1.0_f64).unwrap()];
        let b = [Real::try_from(1.0_f64).unwrap(), Real::try_from(1.0_f64).unwrap()];
        let filter = AffineDet2Filter::from_reals([&a[0], &a[1]], [&b[0], &b[1]])
            .expect("dyadic fixed points should fit");

        for c in [
            [Real::try_from(0.25_f64).unwrap(), Real::try_from(0.5_f64).unwrap()],
            [Real::try_from(0.25_f64).unwrap(), Real::try_from(0.25_f64).unwrap()],
            [Real::try_from(0.5_f64).unwrap(), Real::try_from(0.25_f64).unwrap()],
        ] {
            assert_eq!(
                filter.sign([&c[0], &c[1]]),
                Real::certified_affine_det2_sign(
                    [&a[0], &a[1]],
                    [&b[0], &b[1]],
                    [&c[0], &c[1]],
                )
            );
        }

        let retained = AffineDet2Filter::from_f64(
            [-1.0, -1.0],
            [1.0, 1.0],
        )
        .expect("normal exact-dyadic direction should fit");
        assert_eq!(
            retained.signs_exact_dyadic_f64([[0.25, 0.5], [0.5, 0.25]]),
            (Some(RealSign::Positive), Some(RealSign::Negative)),
        );
        assert!(
            AffineDet2Filter::from_f64(
                [-f64::MAX, 0.0],
                [f64::MAX, 0.0],
            )
            .is_none()
        );
    }

    /// Compare paired segment queries with separate directed orientations for crossings and
    /// parallel segments. Exercise a nonfinite direction alongside a usable query.
    #[test]
    fn affine_det2_pair_filter_matches_one_shot_directions() {
        /// Borrow both coordinates of a fixture point for the direction predicates without
        /// cloning their scalar representations.
        fn point(value: &[Real; 2]) -> [&Real; 2] {
            [&value[0], &value[1]]
        }

        let first = [
            [Real::try_from(-2.0_f64).unwrap(), Real::try_from(-1.0_f64).unwrap()],
            [Real::try_from(3.0_f64).unwrap(), Real::try_from(2.0_f64).unwrap()],
        ];
        for second in [
            [
                [Real::try_from(-1.0_f64).unwrap(), Real::try_from(2.0_f64).unwrap()],
                [Real::try_from(2.0_f64).unwrap(), Real::try_from(-2.0_f64).unwrap()],
            ],
            [
                [Real::try_from(-2.0_f64).unwrap(), Real::try_from(3.0_f64).unwrap()],
                [Real::try_from(3.0_f64).unwrap(), Real::try_from(6.0_f64).unwrap()],
            ],
        ] {
            let filter = AffineDet2PairFilter::from_reals(
                point(&first[0]),
                point(&first[1]),
                point(&second[0]),
                point(&second[1]),
            )
            .expect("dyadic segment endpoints should fit");
            assert_eq!(
                filter.first_signs(),
                (
                    Real::certified_affine_det2_sign(
                        point(&first[0]),
                        point(&first[1]),
                        point(&second[0]),
                    ),
                    Real::certified_affine_det2_sign(
                        point(&first[0]),
                        point(&first[1]),
                        point(&second[1]),
                    ),
                ),
            );
            assert_eq!(
                filter.second_signs(),
                (
                    Real::certified_affine_det2_sign(
                        point(&second[0]),
                        point(&second[1]),
                        point(&first[0]),
                    ),
                    Real::certified_affine_det2_sign(
                        point(&second[0]),
                        point(&second[1]),
                        point(&first[1]),
                    ),
                ),
            );
        }

        let third = Real::new(Rational::fraction(1, 3).unwrap());
        assert!(
            AffineDet2PairFilter::from_reals(
                [&third, &first[0][1]],
                [&first[1][0], &first[1][1]],
                [&first[0][0], &first[0][1]],
                [&first[1][0], &first[1][1]],
            )
            .is_none()
        );

        let retained = AffineDet2PairFilter::from_f64(
            [[-2.0, -1.0], [3.0, 2.0]],
            [[-1.0, 2.0], [2.0, -2.0]],
        );
        assert_eq!(
            retained.first_signs(),
            (Some(RealSign::Positive), Some(RealSign::Negative))
        );
        assert_eq!(
            AffineDet2PairFilter::from_f64(
                [[0.0, 0.0], [1.0, 1.0]],
                [[f64::INFINITY, 0.0], [0.0, 1.0]],
            )
            .first_signs(),
            (None, Some(RealSign::Positive))
        );
    }

    /// Exercise every word boundary used by the checked homogeneous filters.
    /// Magnitudes must fit before applying a sign, including for −2¹²⁷.
    /// A representable numerator can still overflow after scaling.
    #[test]
    fn homogeneous_word_boundaries() {
        let zero = Real::zero();
        for n in [0, 1, u64::MAX as i128, 1_i128 << 64, i128::MAX] {
            for signed in [n, -n] {
                let x = Real::integer(signed.into());
                assert_eq!(
                    Real::exact_rational_homogeneous_point2_i128([&x, &zero]),
                    Some([signed, 0, 1])
                );
                assert_eq!(
                    Real::exact_rational_homogeneous_point3_i128([&zero, &x, &zero]),
                    Some([0, signed, 0, 1])
                );
            }
        }
        let half = Real::new(Rational::fraction(1, 2).unwrap());
        let x = Real::integer(i128::MAX.into());
        assert_eq!(Real::exact_rational_homogeneous_point2_i128([&x, &half]), None);
        assert_eq!(Real::exact_rational_homogeneous_point3_i128([&zero, &half, &x]), None);

        let x = Real::integer((-(1_i128 << 126)).into());
        assert_eq!(
            Real::exact_rational_homogeneous_point2_i128([&x, &half]),
            Some([i128::MIN, 1, 2])
        );
        assert_eq!(
            Real::exact_rational_homogeneous_point3_i128([&x, &half, &zero]),
            Some([i128::MIN, 1, 0, 2])
        );

        let reciprocal = |d: u128| {
            Real::new(Rational::from_bigint_fraction(BigInt::from(1), d.into()).unwrap())
        };
        let last = reciprocal(i128::MAX as u128);
        assert_eq!(
            Real::exact_rational_homogeneous_point2_i128([&last, &zero]),
            Some([1, 0, i128::MAX])
        );
        let (x, y) = (reciprocal(1 << 64), reciprocal(1 << 63));
        assert_eq!(Real::exact_rational_homogeneous_point2_i128([&x, &y]), None);
        assert_eq!(Real::exact_rational_homogeneous_point3_i128([&x, &zero, &y]), None);

        for width in [127_usize, 128, 192, 257] {
            let magnitude = (BigUint::from(1_u8) << width) + u8::from(width > 127);
            let positive = Real::integer(BigInt::from(magnitude.clone()));
            let negative = Real::integer(-BigInt::from(magnitude.clone()));
            let reciprocal = Real::new(
                Rational::from_bigint_fraction(BigInt::from(1), magnitude).unwrap(),
            );
            for wide in [&positive, &negative, &reciprocal] {
                assert_eq!(Real::exact_rational_homogeneous_point2_i128([&zero, wide]), None);
                assert_eq!(Real::exact_rational_homogeneous_point3_i128([wide, &zero, &zero]), None);
            }
        }
    }

    /// Check the exact common weights and the order of lazy reductions.
    /// A symbolic axis rejects the whole point before reduction. A wide
    /// denominator stops later axes, while a wide numerator is examined
    /// only after all denominators. Reusing a reduced value costs no GCD.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn homogeneous_word_reduction_order() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let common = (BigUint::from(1_u8) << 257_usize) + 1_u8;
        let lazy = |n: u128, d: u128| {
            Real::new(Rational::from_parts_raw_unreduced(
                Sign::Plus, &common * n, &common * d,
            ))
        };
        let reductions = || {
            take_trace().path_count("rational", "canonicalization", "lazy-internal-coordinate")
        };
        let point2 = Real::exact_rational_homogeneous_point2_i128;
        let point3 = Real::exact_rational_homogeneous_point3_i128;
        let (x, y, z) = (lazy(1, 3), lazy(2, 5), lazy(3, 7));
        let symbolic = Real::pi();
        reset();
        assert_eq!(with_recording(|| point3([&x, &y, &symbolic])), None);
        assert_eq!(reductions(), 0);
        assert_eq!(with_recording(|| point2([&x, &y])), Some([5, 6, 15]));
        assert_eq!(reductions(), 2);
        assert_eq!(with_recording(|| point3([&x, &y, &z])), Some([35, 42, 45, 105]));
        assert_eq!(reductions(), 1);
        assert_eq!(with_recording(|| point3([&z, &x, &y])), Some([45, 35, 42, 105]));
        assert_eq!(reductions(), 0);

        let zero = Real::zero();
        let diagonal = |a: &Real| {
            Real::exact_rational_det3_word_sign(
                [a, &zero, &zero], [&zero, &y, &zero], [&zero, &zero, &z],
            )
        };
        assert_eq!(with_recording(|| diagonal(&x)), Some(RealSign::Positive));
        let trace = take_trace();
        assert_eq!(trace.path_count("real", "det3_sign", "exact-rational-word"), 1);
        assert_eq!(trace.path_count("rational", "canonicalization", "lazy-internal-coordinate"), 0);
        let overflow = Real::integer(i128::MAX.into());
        assert_eq!(with_recording(|| diagonal(&overflow)), None);
        assert_eq!(take_trace().path_count("real", "det3_sign", "exact-rational-word"), 0);

        let huge = 1_u128 << 127;
        let (x, y, z) = (lazy(huge, 1), lazy(1, huge), lazy(1, 7));
        assert_eq!(with_recording(|| point3([&x, &y, &z])), None);
        assert_eq!(reductions(), 2);
        assert_eq!(with_recording(|| point2([&y, &z])), None);
        assert_eq!(reductions(), 0);
        assert_eq!(with_recording(|| point2([&x, &z])), None);
        assert_eq!(reductions(), 1);
    }

    /// Positive denominator clearing preserves turns and reversal. Even
    /// exact cancellation cannot justify an overflowing word operation.
    #[test]
    fn affine_det2_word_direction_cross_sign() {
        use RealSign::{Negative, Positive, Zero};
        let filter = |a: &[Real; 2], b: &[Real; 2]| {
            AffineDet2ExactWordFilter::from_reals([&a[0], &a[1]], [&b[0], &b[1]]).unwrap()
        };
        let ratio = |n, d| Real::new(Rational::fraction(n, d).unwrap());
        let a = [ratio(1, 2), ratio(-1, 3)];
        let b = [ratio(5, 2), ratio(8, 3)];
        let c = [ratio(-5, 7), ratio(3, 5)];
        let d = [ratio(-26, 7), ratio(13, 5)];
        let parallel = [ratio(2, 7), ratio(21, 10)];
        let forward = filter(&a, &b);
        let left = filter(&c, &d);
        assert_eq!(forward.direction_cross_sign(&left), Some(Positive));
        assert_eq!(left.direction_cross_sign(&forward), Some(Negative));
        assert_eq!(filter(&b, &a).direction_cross_sign(&left), Some(Negative));
        assert_eq!(forward.direction_cross_sign(&filter(&c, &parallel)), Some(Zero));
        assert_eq!(forward.direction_cross_sign(&filter(&d, &d)), Some(Zero));
        let origin = [Real::zero(), Real::zero()];
        let wide: Real = "1e20".parse().unwrap();
        let diagonal = filter(&origin, &[wide.clone(), wide]);
        assert_eq!(diagonal.direction_cross_sign(&diagonal), None);
        let high = Real::from(i64::MIN);
        let up = filter(&origin, &[high.clone(), high.clone()]);
        let down = filter(&origin, &[-high.clone(), high]);
        // Each product has magnitude 2^126. Only the negative turn fits.
        assert_eq!(up.direction_cross_sign(&down), None);
        assert_eq!(down.direction_cross_sign(&up), Some(Negative));

        // The translations cancel and the weights are positive. The directions
        // (2,3) and (−3,2) are perpendicular. The linear form 3x−2y
        // annihilates the first one.
        let zero = Real::zero();
        let one = Real::one();
        assert_eq!(
            forward.direction_cross_dot_sign(&left, [&zero, &one]),
            Some(Zero)
        );
        assert_eq!(
            forward.direction_cross_dot_sign(&left, [&ratio(-2, 3), &one]),
            Some(Negative)
        );
        assert_eq!(
            forward.direction_linear_form_sign([&ratio(3, 5), &ratio(-2, 5)]),
            Some(Zero)
        );
        assert_eq!(
            forward.direction_linear_form_sign([&ratio(1, 2), &ratio(-1, 4)]),
            Some(Positive)
        );
        assert_eq!(forward.direction_linear_form_sign([&Real::pi(), &zero]), None);
        // A skipped dot would overflow. The cross still fits. Conversely
        // the mixed pair has an overflowing cross but vanishing dot.
        assert_eq!(up.direction_cross_dot_sign(&up, [&one, &zero]), Some(Zero));
        assert_eq!(up.direction_cross_dot_sign(&up, [&zero, &one]), None);
        assert_eq!(up.direction_cross_dot_sign(&down, [&zero, &one]), Some(Zero));
        assert_eq!(up.direction_cross_dot_sign(&down, [&one, &zero]), None);
        assert_eq!(
            down.direction_cross_dot_sign(&up, [&ratio(-1, 1), &zero]),
            None
        );
        assert_eq!(
            diagonal.direction_cross_dot_sign(&diagonal, [&zero, &zero]),
            Some(Zero)
        );
        // Both scaled terms fit individually, but their sum is 2^127.
        let east = filter(&origin, &[-Real::from(i64::MIN), Real::zero()]);
        let northeast = filter(&origin, &[-Real::from(i64::MIN), -Real::from(i64::MIN)]);
        assert_eq!(east.direction_cross_dot_sign(&northeast, [&one, &one]), None);
        assert_eq!(
            east.direction_cross_dot_sign(&northeast, [&one, &ratio(-1, 1)]),
            Some(Zero)
        );
    }

    /// Check prepared and direct word-sized rational orientations with unrelated
    /// denominators, zero at the endpoints and a symbolic coordinate outside the word
    /// domain.
    #[test]
    fn affine_det2_exact_word_filter_handles_unrelated_denominators() {
        let a = [
            Real::new(Rational::fraction(1, 3).unwrap()),
            Real::new(Rational::fraction(2, 5).unwrap()),
        ];
        let b = [
            Real::new(Rational::fraction(7, 11).unwrap()),
            Real::new(Rational::fraction(-3, 7).unwrap()),
        ];
        let filter = AffineDet2ExactWordFilter::from_reals(
            [&a[0], &a[1]],
            [&b[0], &b[1]],
        )
        .expect("small exact rationals should fit the word filter");

        for c in [
            [Real::zero(), Real::zero()],
            [Real::one(), Real::zero()],
            [
                Real::new(Rational::fraction(5, 13).unwrap()),
                Real::new(Rational::fraction(17, 19).unwrap()),
            ],
            a.clone(),
            b.clone(),
        ] {
            let c_refs = [&c[0], &c[1]];
            let query = AffineDet2ExactWordQuery::from_reals(c_refs)
                .expect("small exact-rational query should fit the word carrier");
            let expected = Some(exact_affine_det2_sign(
                [&a[0], &a[1]],
                [&b[0], &b[1]],
                c_refs,
            ));
            assert_eq!(filter.sign_query(&query), expected);
            assert_eq!(
                filter.sign(c_refs),
                expected,
            );
        }

        assert_eq!(filter.sign([&Real::pi(), &Real::zero()]), None);
        assert!(AffineDet2ExactWordQuery::from_reals([&Real::pi(), &Real::zero()]).is_none());
    }

    /// Require checked orientation, weighted edge relation and linear
    /// projection for every generated small rational triangle. Compare
    /// each sign with independent affine rational evaluation.
    #[test]
    fn affine_det2_exact_word_filter_matches_randomized_rationals() {
        let mut state = 0x3c6e_f372_fe94_f82b_u64;
        for _ in 0..20_000 {
            let mut values = Vec::with_capacity(6);
            for _ in 0..6 {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let numerator = i64::try_from(state % 1001).unwrap() - 500;
                let denominator = (state.rotate_left(19) % 97) + 1;
                values.push(Real::new(
                    Rational::fraction(numerator, denominator).unwrap(),
                ));
            }
            let a = [&values[0], &values[1]];
            let b = [&values[2], &values[3]];
            let c = [&values[4], &values[5]];
            let filter = AffineDet2ExactWordFilter::from_reals(a, b)
                .expect("small randomized rationals should fit the word filter");
            assert_eq!(
                filter.sign(c),
                Some(exact_affine_det2_sign(a, b, c)),
                "values={values:?}",
            );

            // The second edge shares the origin, not the denominator.
            // Evaluate in affine rational coordinates so this oracle never
            // consumes either filter's homogeneous normal or weight.
            let second = AffineDet2ExactWordFilter::from_reals(a, c).unwrap();
            let [ax, ay] = a.map(|v| v.exact_rational().unwrap());
            let [bx, by] = b.map(|v| v.exact_rational().unwrap());
            let [cx, cy] = c.map(|v| v.exact_rational().unwrap());
            let (x, y) = (&bx - &ax, &by - &ay);
            let (u, v) = (&cx - ax, &cy - ay);
            let cross = &x * &v - &y * &u;
            let dot = &x * &u + &y * &v;
            let combined = bx * cross + by * dot;
            let projection = cx * x + cy * y;
            assert_eq!(
                filter.direction_cross_dot_sign(&second, b),
                Some(real_sign_from_num(combined.sign())),
                "values={values:?}",
            );
            assert_eq!(
                filter.direction_linear_form_sign(c),
                Some(real_sign_from_num(projection.sign())),
                "values={values:?}",
            );
        }
    }

    /// Compare accepted binary64 orientation signs with rational determinants and exercise
    /// the raw dyadic filter on the same coordinates.
    #[test]
    fn certified_affine_det2_sign_matches_exact_randomized_determinants() {
        let mut state = 0x6a09_e667_f3bc_c909_u64;
        let mut certified = 0_u32;

        for _ in 0..20_000 {
            let mut coordinates = [0.0_f64; 6];
            for coordinate in &mut coordinates {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let exponent = ((state >> 52) % 1_801 + 100) << 52;
                *coordinate = f64::from_bits((state & 0x800f_ffff_ffff_ffff) | exponent);
            }
            let values = coordinates.map(|value| Real::try_from(value).unwrap());
            let a = [&values[0], &values[1]];
            let b = [&values[2], &values[3]];
            let c = [&values[4], &values[5]];
            let filtered = Real::certified_affine_det2_sign(a, b, c);
            assert_eq!(
                Real::certified_affine_det2_sign_exact_dyadic_f64(
                    [coordinates[0], coordinates[1]],
                    [coordinates[2], coordinates[3]],
                    [coordinates[4], coordinates[5]],
                ),
                filtered,
            );
            if let Some(filtered) = filtered {
                assert_eq!(filtered, exact_affine_det2_sign(a, b, c));
                certified += 1;
            }
        }

        assert!(certified > 1_000, "filter certified only {certified} cases");
    }

    /// Orient the unit simplex in both orders. Check deferral on repeated vertices,
    /// unsupported inputs, overflow and a positive determinant whose primitive products
    /// underflow.
    #[test]
    fn certified_affine_det3_sign_only_returns_exact_signs() {
        let a = [Real::zero(), Real::zero(), Real::zero()];
        let b = [Real::one(), Real::zero(), Real::zero()];
        let c = [Real::zero(), Real::one(), Real::zero()];
        let d = [Real::zero(), Real::zero(), Real::one()];
        assert_eq!(
            Real::certified_affine_det3_sign(
                [&a[0], &a[1], &a[2]],
                [&b[0], &b[1], &b[2]],
                [&c[0], &c[1], &c[2]],
                [&d[0], &d[1], &d[2]],
            ),
            Some(RealSign::Negative),
        );
        assert_eq!(
            Real::certified_affine_det3_sign(
                [&a[0], &a[1], &a[2]],
                [&c[0], &c[1], &c[2]],
                [&b[0], &b[1], &b[2]],
                [&d[0], &d[1], &d[2]],
            ),
            Some(RealSign::Positive),
        );
        assert_eq!(
            Real::certified_affine_det3_sign(
                [&a[0], &a[1], &a[2]],
                [&b[0], &b[1], &b[2]],
                [&c[0], &c[1], &c[2]],
                [&a[0], &a[1], &a[2]],
            ),
            None,
        );

        let third = Real::new(Rational::fraction(1, 3).unwrap());
        assert_eq!(
            Real::certified_affine_det3_sign(
                [&third, &a[1], &a[2]],
                [&b[0], &b[1], &b[2]],
                [&c[0], &c[1], &c[2]],
                [&d[0], &d[1], &d[2]],
            ),
            None,
        );
        assert_eq!(
            Real::certified_affine_det3_sign(
                [&Real::pi(), &a[1], &a[2]],
                [&b[0], &b[1], &b[2]],
                [&c[0], &c[1], &c[2]],
                [&d[0], &d[1], &d[2]],
            ),
            None,
        );

        let huge = Real::try_from(f64::MAX).unwrap();
        assert_eq!(
            Real::certified_affine_det3_sign(
                [&a[0], &a[1], &a[2]],
                [&huge, &b[1], &b[2]],
                [&c[0], &huge, &c[2]],
                [&d[0], &d[1], &huge],
            ),
            None,
        );

        // Products in this determinant underflow in a primitive view. The
        // exact determinant is positive, so the filter must defer rather than
        // report the negative sign produced by unchecked primitive arithmetic.
        let underflowing = [
            0.293_308_562_306_798_3,
            0.000_117_695_530_075_658_08,
            5.014_598_122_862_727e236,
            -1.707_596_861_323_451_8e-218,
            2.549_579_668_395_940_3e-273,
            5.756_438_810_906_876e-276,
            -9.235_605_227_468_39e-106,
            6.262_889_985_948_481e-131,
            -7.969_424_444_885_476e131,
            -2.619_996_137_683_515e-251,
            -4.296_141_750_179_595_6e-221,
            -1.775_889_244_141_220_4e-69,
        ]
        .map(|value| Real::try_from(value).unwrap());
        assert_eq!(
            exact_affine_det3_sign(
                [&underflowing[0], &underflowing[1], &underflowing[2]],
                [&underflowing[3], &underflowing[4], &underflowing[5]],
                [&underflowing[6], &underflowing[7], &underflowing[8]],
                [&underflowing[9], &underflowing[10], &underflowing[11]],
            ),
            RealSign::Positive,
        );
        assert_eq!(
            Real::certified_affine_det3_sign(
                [&underflowing[0], &underflowing[1], &underflowing[2]],
                [&underflowing[3], &underflowing[4], &underflowing[5]],
                [&underflowing[6], &underflowing[7], &underflowing[8]],
                [&underflowing[9], &underflowing[10], &underflowing[11]],
            ),
            None,
        );
    }

    /// Prepare a fixed plane and compare tetrahedron signs with one-shot queries above,
    /// below and on the plane.
    #[test]
    fn affine_det3_filter_matches_one_shot_filter() {
        let a = [Real::zero(), Real::zero(), Real::zero()];
        let b = [Real::one(), Real::zero(), Real::zero()];
        let c = [Real::zero(), Real::one(), Real::zero()];
        let filter = AffineDet3Filter::from_reals(
            [&a[0], &a[1], &a[2]],
            [&b[0], &b[1], &b[2]],
            [&c[0], &c[1], &c[2]],
        )
        .expect("dyadic fixed points should fit");

        for d in [
            [Real::zero(), Real::zero(), Real::one()],
            [Real::zero(), Real::zero(), Real::zero()],
            [Real::zero(), Real::zero(), Real::from(-1_i32)],
        ] {
            assert_eq!(
                filter.sign([&d[0], &d[1], &d[2]]),
                Real::certified_affine_det3_sign(
                    [&a[0], &a[1], &a[2]],
                    [&b[0], &b[1], &b[2]],
                    [&c[0], &c[1], &c[2]],
                    [&d[0], &d[1], &d[2]],
                )
            );
        }
    }

    /// Compare word-sized matrix determinants with rational simplex determinants at the
    /// origin. A matrix containing π falls outside the word path.
    #[test]
    fn exact_rational_det3_word_sign_matches_randomized_rationals() {
        let mut state = 0x8b8b_8b8b_35e2_91f3_u64;
        let zero = [Real::zero(), Real::zero(), Real::zero()];
        for _ in 0..10_000 {
            let mut values = Vec::with_capacity(9);
            for _ in 0..9 {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let numerator = i64::try_from(state % 101).unwrap() - 50;
                let denominator = (state.rotate_left(19) % 23) + 1;
                values.push(Real::new(
                    Rational::fraction(numerator, denominator).unwrap(),
                ));
            }
            let a = [&values[0], &values[1], &values[2]];
            let b = [&values[3], &values[4], &values[5]];
            let c = [&values[6], &values[7], &values[8]];
            assert_eq!(
                Real::exact_rational_det3_word_sign(a, b, c),
                Some(exact_affine_det3_sign(
                    a,
                    b,
                    c,
                    [&zero[0], &zero[1], &zero[2]],
                )),
                "values={values:?}",
            );
        }

        assert_eq!(
            Real::exact_rational_det3_word_sign(
                [&Real::pi(), &zero[1], &zero[2]],
                [&zero[0], &zero[1], &zero[2]],
                [&zero[0], &zero[1], &zero[2]],
            ),
            None,
        );
    }

    /// Require the direct and prepared word filters to reproduce exact rational
    /// orientations for the full sample of small rational tetrahedra.
    #[test]
    fn affine_det3_exact_word_filter_matches_randomized_rationals() {
        let mut state = 0xa54f_f53a_5f1d_36f1_u64;
        for _ in 0..10_000 {
            let mut values = Vec::with_capacity(12);
            for _ in 0..12 {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let numerator = i64::try_from(state % 101).unwrap() - 50;
                let denominator = (state.rotate_left(23) % 23) + 1;
                values.push(Real::new(
                    Rational::fraction(numerator, denominator).unwrap(),
                ));
            }
            let a = [&values[0], &values[1], &values[2]];
            let b = [&values[3], &values[4], &values[5]];
            let c = [&values[6], &values[7], &values[8]];
            let d = [&values[9], &values[10], &values[11]];
            let filter = AffineDet3ExactWordFilter::from_reals(a, b, c)
                .expect("small randomized rationals should fit the word filter");
            assert_eq!(
                filter.sign(d),
                Some(exact_affine_det3_sign(a, b, c, d)),
                "values={values:?}",
            );
            assert_eq!(
                Real::exact_rational_affine_det3_word_sign(a, b, c, d),
                Some(exact_affine_det3_sign(a, b, c, d)),
                "values={values:?}",
            );
        }
    }

    /// Check every certified tetrahedron orientation against rational evaluation and
    /// require the filter to decide a minimum number of sampled inputs.
    #[test]
    fn certified_affine_det3_sign_matches_exact_randomized_determinants() {
        let mut state = 0x3c6e_f372_fe94_f82b_u64;
        let mut certified = 0_u32;

        for _ in 0..10_000 {
            let mut coordinates = [0.0_f64; 12];
            for coordinate in &mut coordinates {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let exponent = ((state >> 52) % 1_801 + 100) << 52;
                *coordinate = f64::from_bits((state & 0x800f_ffff_ffff_ffff) | exponent);
            }
            let values = coordinates.map(|value| Real::try_from(value).unwrap());
            let a = [&values[0], &values[1], &values[2]];
            let b = [&values[3], &values[4], &values[5]];
            let c = [&values[6], &values[7], &values[8]];
            let d = [&values[9], &values[10], &values[11]];
            if let Some(filtered) = Real::certified_affine_det3_sign(a, b, c, d) {
                assert_eq!(
                    filtered,
                    exact_affine_det3_sign(a, b, c, d),
                    "coordinates={coordinates:?}",
                );
                certified += 1;
            }
        }

        assert!(certified > 500, "filter certified only {certified} cases");
    }

    /// Use rational lifted determinants to check interior and exterior queries on an
    /// oriented unit circle and exercise boundary and conversion refusals.
    #[test]
    fn certified_incircle2_sign_only_returns_exact_signs() {
        let a = [Real::one(), Real::zero()];
        let b = [Real::zero(), Real::one()];
        let c = [Real::from(-1_i32), Real::zero()];
        let inside = [Real::zero(), Real::zero()];
        let outside = [Real::zero(), Real::from(-2_i32)];
        assert_eq!(
            Real::certified_incircle2_sign(
                [&a[0], &a[1]],
                [&b[0], &b[1]],
                [&c[0], &c[1]],
                [&inside[0], &inside[1]],
            ),
            Some(RealSign::Positive),
        );
        assert_eq!(
            Real::certified_incircle2_sign(
                [&a[0], &a[1]],
                [&b[0], &b[1]],
                [&c[0], &c[1]],
                [&outside[0], &outside[1]],
            ),
            Some(RealSign::Negative),
        );
        assert_eq!(
            Real::certified_incircle2_sign(
                [&a[0], &a[1]],
                [&b[0], &b[1]],
                [&c[0], &c[1]],
                [&a[0], &a[1]],
            ),
            None,
        );

        let third = Real::new(Rational::fraction(1, 3).unwrap());
        assert_eq!(
            Real::certified_incircle2_sign(
                [&third, &a[1]],
                [&b[0], &b[1]],
                [&c[0], &c[1]],
                [&inside[0], &inside[1]],
            ),
            None,
        );
        assert_eq!(
            Real::certified_incircle2_sign(
                [&Real::pi(), &a[1]],
                [&b[0], &b[1]],
                [&c[0], &c[1]],
                [&inside[0], &inside[1]],
            ),
            None,
        );

        let huge = Real::try_from(f64::MAX).unwrap();
        assert_eq!(
            Real::certified_incircle2_sign(
                [&huge, &a[1]],
                [&b[0], &huge],
                [&c[0], &c[1]],
                [&inside[0], &inside[1]],
            ),
            None,
        );
    }

    /// Prepare three unit-circle points and compare the retained filter with direct calls
    /// on interior, exterior and boundary queries.
    #[test]
    fn incircle2_filter_matches_one_shot_filter() {
        let a = [Real::one(), Real::zero()];
        let b = [Real::zero(), Real::one()];
        let c = [Real::from(-1_i32), Real::zero()];
        let filter = Incircle2Filter::from_reals(
            [&a[0], &a[1]],
            [&b[0], &b[1]],
            [&c[0], &c[1]],
        )
        .expect("dyadic fixed points should construct a filter");

        for d in [
            [Real::zero(), Real::zero()],
            [Real::zero(), Real::from(-2_i32)],
            [Real::one(), Real::zero()],
        ] {
            assert_eq!(
                filter.sign([&d[0], &d[1]]),
                Real::certified_incircle2_sign(
                    [&a[0], &a[1]],
                    [&b[0], &b[1]],
                    [&c[0], &c[1]],
                    [&d[0], &d[1]],
                )
            );
        }
    }

    /// Compare accepted circle-query signs with exact translated lifted determinants.
    /// Require successful filtering on a minimum number of sampled quadruples.
    #[test]
    fn certified_incircle2_sign_matches_exact_randomized_determinants() {
        let mut state = 0xa54f_f53a_5f1d_36f1_u64;
        let mut certified = 0_u32;

        for _ in 0..20_000 {
            let mut coordinates = [0.0_f64; 8];
            for coordinate in &mut coordinates {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let exponent = ((state >> 52) % 1_201 + 400) << 52;
                *coordinate = f64::from_bits((state & 0x800f_ffff_ffff_ffff) | exponent);
            }
            let values = coordinates.map(|value| Real::try_from(value).unwrap());
            let a = [&values[0], &values[1]];
            let b = [&values[2], &values[3]];
            let c = [&values[4], &values[5]];
            let d = [&values[6], &values[7]];
            if let Some(filtered) = Real::certified_incircle2_sign(a, b, c, d) {
                assert_eq!(
                    filtered,
                    exact_incircle2d_sign(a, b, c, d),
                    "coordinates={coordinates:?}",
                );
                certified += 1;
            }
        }

        assert!(certified > 500, "filter certified only {certified} cases");
    }

    /// Check the center and an exterior point against an exact lifted determinant. Exercise
    /// refusal on a repeated sphere vertex, a non-dyadic coordinate and π.
    #[test]
    fn certified_insphere3_sign_only_returns_exact_signs() {
        let a = [Real::one(), Real::zero(), Real::zero()];
        let b = [Real::zero(), Real::one(), Real::zero()];
        let c = [Real::zero(), Real::zero(), Real::one()];
        let d = [Real::from(-1_i32), Real::zero(), Real::zero()];
        let inside = [Real::zero(), Real::zero(), Real::zero()];
        let outside = [Real::zero(), Real::from(-2_i32), Real::zero()];
        for point in [&inside, &outside] {
            let a_refs = [&a[0], &a[1], &a[2]];
            let b_refs = [&b[0], &b[1], &b[2]];
            let c_refs = [&c[0], &c[1], &c[2]];
            let d_refs = [&d[0], &d[1], &d[2]];
            let point_refs = [&point[0], &point[1], &point[2]];
            assert_eq!(
                Real::certified_insphere3_sign(a_refs, b_refs, c_refs, d_refs, point_refs),
                Some(exact_insphere3d_sign(
                    a_refs, b_refs, c_refs, d_refs, point_refs,
                )),
            );
        }
        assert_eq!(
            Real::certified_insphere3_sign(
                [&a[0], &a[1], &a[2]],
                [&b[0], &b[1], &b[2]],
                [&c[0], &c[1], &c[2]],
                [&d[0], &d[1], &d[2]],
                [&a[0], &a[1], &a[2]],
            ),
            None,
        );

        let third = Real::new(Rational::fraction(1, 3).unwrap());
        assert_eq!(
            Real::certified_insphere3_sign(
                [&third, &a[1], &a[2]],
                [&b[0], &b[1], &b[2]],
                [&c[0], &c[1], &c[2]],
                [&d[0], &d[1], &d[2]],
                [&inside[0], &inside[1], &inside[2]],
            ),
            None,
        );
        assert_eq!(
            Real::certified_insphere3_sign(
                [&Real::pi(), &a[1], &a[2]],
                [&b[0], &b[1], &b[2]],
                [&c[0], &c[1], &c[2]],
                [&d[0], &d[1], &d[2]],
                [&inside[0], &inside[1], &inside[2]],
            ),
            None,
        );
    }

    /// Prepare the unit sphere from four points and compare the filter with one-shot
    /// queries at the center, outside the sphere and at a defining vertex.
    #[test]
    fn insphere3_filter_matches_one_shot_filter() {
        let a = [Real::one(), Real::zero(), Real::zero()];
        let b = [Real::zero(), Real::one(), Real::zero()];
        let c = [Real::zero(), Real::zero(), Real::one()];
        let d = [Real::from(-1_i32), Real::zero(), Real::zero()];
        let filter = Insphere3Filter::from_reals(
            [&a[0], &a[1], &a[2]],
            [&b[0], &b[1], &b[2]],
            [&c[0], &c[1], &c[2]],
            [&d[0], &d[1], &d[2]],
        )
        .expect("dyadic fixed points should construct a filter");

        for e in [
            [Real::zero(), Real::zero(), Real::zero()],
            [Real::zero(), Real::from(-2_i32), Real::zero()],
            [Real::one(), Real::zero(), Real::zero()],
        ] {
            assert_eq!(
                filter.sign([&e[0], &e[1], &e[2]]),
                Real::certified_insphere3_sign(
                    [&a[0], &a[1], &a[2]],
                    [&b[0], &b[1], &b[2]],
                    [&c[0], &c[1], &c[2]],
                    [&d[0], &d[1], &d[2]],
                    [&e[0], &e[1], &e[2]],
                )
            );
        }
    }

    /// Check every certified sphere-query sign against a rational lifted determinant and
    /// require a minimum number of certified samples.
    #[test]
    fn certified_insphere3_sign_matches_exact_randomized_determinants() {
        let mut state = 0x510e_527f_ade6_82d1_u64;
        let mut certified = 0_u32;

        for _ in 0..10_000 {
            let mut coordinates = [0.0_f64; 15];
            for coordinate in &mut coordinates {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let exponent = ((state >> 52) % 801 + 600) << 52;
                *coordinate = f64::from_bits((state & 0x800f_ffff_ffff_ffff) | exponent);
            }
            let values = coordinates.map(|value| Real::try_from(value).unwrap());
            let a = [&values[0], &values[1], &values[2]];
            let b = [&values[3], &values[4], &values[5]];
            let c = [&values[6], &values[7], &values[8]];
            let d = [&values[9], &values[10], &values[11]];
            let e = [&values[12], &values[13], &values[14]];
            if let Some(filtered) = Real::certified_insphere3_sign(a, b, c, d, e) {
                assert_eq!(
                    filtered,
                    exact_insphere3d_sign(a, b, c, d, e),
                    "coordinates={coordinates:?}",
                );
                certified += 1;
            }
        }

        assert!(certified > 250, "filter certified only {certified} cases");
    }

    /// The signed numerator of (1−2x²)²/17 at 3/4 is one. The
    /// denominator is essential for full-value consumers. Negating the
    /// row reverses its sign, and an exact root must give zero.
    #[test]
    fn polynomial_word_numerator_preserves_the_full_value_path() {
        let x = Real::new(Rational::fraction(3, 4).unwrap());
        for sign in [-1, 1] {
            let row = [1, 0, -4, 0, 4].map(|n| Real::new(Rational::fraction(sign * n, 17).unwrap()));
            assert_eq!(Real::eval_poly_up_to_positive_scale(&row, &x), Real::from(sign));
            assert_eq!(Real::eval_poly(&row, &x), Real::new(Rational::fraction(sign, 1088).unwrap()));
        }
        let zero_at_x = [Real::from(-3), Real::from(4)];
        assert_eq!(Real::eval_poly_up_to_positive_scale(&zero_at_x, &x), Real::zero());
    }

    /// Compare against a direct sum over GMP rationals. The small
    /// fractions and up to four products fit the native word schedule,
    /// so the expected result is the reduced signed numerator.
    #[test]
    fn polynomial_word_numerator_matches_independent_powers() {
        for den in 2_i64..=9 {
            for num in -9..=9 {
                if num == 0 || num == den {
                    continue;
                }
                let x = Real::new(Rational::fraction(num, den as u64).unwrap());
                let mut power = rug::Rational::from(1);
                let mut sum = rug::Rational::new();
                let mut row = Vec::new();
                for i in 0..5 {
                    let n = (num * i + den).rem_euclid(13_i64) - 6;
                    let d = den + i;
                    row.push(Real::new(Rational::fraction(n, d as u64).unwrap()));
                    let mut term = power.clone();
                    term *= rug::Rational::from((n, d));
                    sum += term;
                    power *= rug::Rational::from((num, den));
                    if i != 0 {
                        assert_eq!(
                            Real::eval_poly_up_to_positive_scale(&row, &x),
                            Real::from(sum.numer().to_i64().unwrap())
                        );
                    }
                }
            }
        }
    }

    /// The first multiplication in the quadratic exceeds u128 even
    /// though cancellation leaves a small final value. Refusing the
    /// native calculation must restart from the original coefficients.
    #[test]
    fn polynomial_word_numerator_falls_back_on_carry_and_symbolic_data() {
        let huge = Real::integer(BigInt::from(u128::MAX));
        let two = Real::from(2);
        let half = Real::new(Rational::fraction(1, 2).unwrap());
        let row = [half.clone(), -&huge, huge];
        let x = Real::one();
        assert_eq!(Real::eval_poly_up_to_positive_scale(&row, &x), half);
        let row = [half.clone(), -&row[2], half.clone() * &row[2]];
        assert_eq!(Real::eval_poly_up_to_positive_scale(&row, &two), half);
        let symbolic = [Real::pi(), Real::one()];
        assert_eq!(Real::eval_poly_up_to_positive_scale(&symbolic, &two), Real::pi() + &two);
        assert_eq!(Real::eval_poly_up_to_positive_scale(&[], &two), Real::zero());
    }

    /// Stored 6/8 is enough to evaluate 6/8 − 2/3 = 1/12. The
    /// numerator probe should leave both reduction slots cold. Reading
    /// the exact fractions afterward exercises the original owners.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn polynomial_word_numerator_preserves_lazy_inputs() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let x = Real::new(Rational::from_parts_raw_unreduced(
            Sign::Plus, BigUint::from(6_u8), BigUint::from(8_u8),
        ));
        let row = [
            Real::new(Rational::from_parts_raw_unreduced(
                Sign::Minus, BigUint::from(4_u8), BigUint::from(6_u8),
            )),
            Real::one(),
        ];
        reset();
        let result = with_recording(|| Real::eval_poly_up_to_positive_scale(&row, &x));
        let trace = take_trace();
        assert_eq!(result, Real::one());
        assert_eq!(trace.path_count("real", "polynomial", "word-horner-numerator"), 1);
        assert_eq!(trace.path_count("rational", "canonicalization", "lazy-internal-coordinate"), 0);
        reset();
        with_recording(|| {
            assert_eq!(x.rational.denominator(), &BigUint::from(4_u8));
            assert_eq!(row[0].rational.denominator(), &BigUint::from(3_u8));
        });
        assert_eq!(take_trace().path_count("rational", "canonicalization", "lazy-internal-coordinate"), 2);
    }

    /// Check empty and ascending-order polynomial evaluation, a rational-function quotient
    /// and typed failure at a pole.
    #[test]
    fn polynomial_helpers_preserve_evaluation_forms() {
        let coeffs = [Real::from(1_i32), Real::from(2_i32), Real::from(3_i32)];
        assert_eq!(Real::eval_poly(&coeffs, &Real::from(2_i32)), Real::from(17_i32));
        assert_eq!(Real::eval_poly(&[], &Real::from(2_i32)), Real::zero());

        let numerator = [Real::one(), Real::one()];
        let denominator = [Real::one(), Real::from(-1_i32)];
        assert_eq!(
            Real::eval_rational_poly(&numerator, &denominator, &Real::from(2_i32)),
            Ok(Real::from(-3_i32))
        );
        assert_eq!(
            Real::eval_rational_poly(&[Real::one()], &[Real::from(-2_i32), Real::one()], &Real::from(2_i32)),
            Err(Problem::DivideByZero)
        );
    }

    /// Evaluate scaled copies of a quadratic at its symbolic roots and on either side using
    /// displacements of 2⁻⁶⁰⁰ to probe sign retention.
    #[test]
    fn polynomial_evaluation_retains_nested_quadratic_root_certificates() {
        let half = Real::new(Rational::fraction(1, 2).unwrap());
        let quarter = Real::new(Rational::fraction(1, 4).unwrap());
        let alpha = half.clone().sqrt().unwrap();
        let delta = (&alpha + &quarter).sqrt().unwrap();
        let epsilon = Real::new(Rational::from_bigint_fraction(
            BigInt::from(1_u8), BigUint::from(1_u8) << 600_usize,
        ).unwrap());
        for (scale_index, scale) in [Real::one(), Real::from(-3_i8), Real::pi(), -Real::pi()].into_iter().enumerate() {
            let coefficients = [-&alpha * &scale, scale.clone(), scale];
            for (root_index, root) in [-&half - &delta, -&half + &delta].into_iter().enumerate() {
                let value = Real::eval_poly(&coefficients, &root);
                assert_eq!(
                    value.certified_sign_until(-512).sign(),
                    Some(RealSign::Zero),
                    "root={root_index}, scale={scale_index}",
                );
                for (direction, displacement) in [-&epsilon, epsilon.clone()].into_iter().enumerate() {
                    let sign = if (root_index == 0) ^ (scale_index % 2 == 1) ^ (direction == 0) {
                        RealSign::Negative
                    } else {
                        RealSign::Positive
                    };
                    assert_eq!(
                        Real::eval_poly(&coefficients, &(&root + displacement))
                            .certified_sign_until(-1024).sign(),
                        Some(sign),
                        "root={root_index}, scale={scale_index}, direction={direction}",
                    );
                }
            }
        }
    }

    /// Recover quadratic roots from symmetric interval endpoints using four midpoint
    /// expressions. Check exact zero and the signs of nearby evaluations.
    #[test]
    fn polynomial_evaluation_retains_reconstructed_quadratic_midpoints() {
        let half = Real::new(Rational::fraction(1, 2).unwrap());
        let alpha = half.clone().sqrt().unwrap();
        let delta = (&alpha + &half * &half).sqrt().unwrap();
        let epsilon = Real::new(Rational::from_bigint_fraction(
            BigInt::from(1_u8), BigUint::from(1_u8) << 600_usize,
        ).unwrap());
        for (root_index, root) in [-&half - &delta, -&half + &delta].into_iter().enumerate() {
            for width in [
                Real::new(Rational::fraction(1, 8).unwrap()),
                Real::new(Rational::fraction(2, 7).unwrap()),
            ] {
                let lower = &root - &width;
                let upper = &root + &width;
                for midpoint in [
                    Real::average_pair(&lower, &upper),
                    Real::average_pair(&upper, &lower),
                    &half * &lower + &half * &upper,
                    Real::mul_add(&half, &lower, &(&half * &upper)),
                ] {
                    assert_eq!(
                        (&midpoint - &root).certified_sign_until(-512).sign(),
                        Some(RealSign::Zero),
                    );
                    for (scale_index, scale) in [Real::one(), Real::pi(), -Real::pi()].into_iter().enumerate() {
                        let coefficients = [-&alpha * &scale, scale.clone(), scale];
                        assert_eq!(
                            Real::eval_poly(&coefficients, &midpoint)
                                .certified_sign_until(-512).sign(),
                            Some(RealSign::Zero),
                        );
                        for (direction, displacement) in [-&epsilon, epsilon.clone()].into_iter().enumerate() {
                            let sign = if (root_index == 0) ^ (scale_index == 2) ^ (direction == 0) {
                                RealSign::Negative
                            } else {
                                RealSign::Positive
                            };
                            assert_eq!(
                                Real::eval_poly(&coefficients, &(&midpoint + displacement))
                                    .certified_sign_until(-1024).sign(),
                                Some(sign),
                            );
                        }
                    }
                }
            }
        }
    }

    /// Expand quadratic factorizations and evaluate them at a defining root. Preserve zero
    /// certificates obtained by the reference evaluation and reject any nonzero sign.
    #[test]
    fn polynomial_evaluation_preserves_factored_root_cancellation() {
        let mut reference_certificates = 0;
        for (root_index, root) in [
            Real::pi(),
            Real::e(),
            Real::from(2_i8).sqrt().unwrap(),
            Real::one().sin(),
            Real::from(3_i8).ln().unwrap(),
        ].into_iter().enumerate() {
            for (leading_index, leading) in [Real::one(), Real::pi(), -Real::pi()].into_iter().enumerate() {
                for (linear_index, linear) in [Real::one(), Real::pi()].into_iter().enumerate() {
                    // (t - root) * (leading*t + linear).
                    let coefficients = [
                        -&linear * &root,
                        &linear - &leading * &root,
                        leading.clone(),
                    ];
                    let fused = Real::mul_add(&Real::mul_add(&leading, &root, &coefficients[1]), &root, &coefficients[0]);
                    let actual = Real::eval_poly(&coefficients, &root);
                    let actual_sign = actual.certified_sign_until(-512).sign();
                    assert!(matches!(actual_sign, None | Some(RealSign::Zero)));
                    // An alternate quadratic form must not discard a zero
                    // certificate available in the original fused expression.
                    if fused.certified_sign_until(-512).sign() == Some(RealSign::Zero) {
                        reference_certificates += 1;
                        assert_eq!(actual_sign, Some(RealSign::Zero), "case={root_index},{leading_index},{linear_index}");
                    }
                }
            }
        }
        assert!(reference_certificates >= 13);
    }

    /// Compare ascending-order evaluation with a GMP rational power sum across six
    /// coefficient counts. Check immediate sign and exact reentry through addition and
    /// subtraction.
    #[test]
    fn polynomial_evaluation_matches_independent_rational_power_sum() {
        let to_gmp = |value: &Rational| {
            let numerator = BigInt::from_biguint(value.sign(), value.numerator().clone());
            format!("{numerator}/{}", value.denominator()).parse::<rug::Rational>().unwrap()
        };
        let tiny = Rational::from_bigint_fraction(BigInt::from(1_u8), BigUint::from(3_u8) << 600_usize).unwrap();
        for count in [0, 1, 3, 9, 33, 65] {
            let coefficients = (0..count).map(|index| {
                let magnitude = (BigInt::from(index * 37 + 1) << (index % 3 * 130)) - BigInt::from(index * 5);
                Rational::from_bigint_fraction(
                    if index % 2 == 0 { magnitude } else { -magnitude },
                    BigUint::from(index as u32 * 2 + 1),
                ).unwrap()
            }).collect::<Vec<_>>();
            let reals = coefficients.iter().cloned().map(Real::new).collect::<Vec<_>>();
            let oracle_coefficients = coefficients.iter().map(to_gmp).collect::<Vec<_>>();
            for x in [Rational::new(-3), Rational::new(-1), Rational::zero(), Rational::one(), Rational::fraction(1, 3).unwrap(), Rational::fraction(-2, 7).unwrap(), tiny.clone()] {
                let oracle_x = to_gmp(&x);
                let mut expected = rug::Rational::new();
                let mut power = rug::Rational::from(1);
                for coefficient in &oracle_coefficients {
                    let mut term = coefficient.clone();
                    term *= &power;
                    expected += term;
                    power *= &oracle_x;
                }
                let actual = Real::eval_poly(&reals, &Real::new(x));
                let expected_sign = match expected.cmp(&rug::Rational::new()) {
                    std::cmp::Ordering::Less => RealSign::Negative,
                    std::cmp::Ordering::Equal => RealSign::Zero,
                    std::cmp::Ordering::Greater => RealSign::Positive,
                };
                assert_eq!(actual.immediate_sign(), Some(expected_sign));
                assert_eq!((&actual + Real::one()) - &actual, Real::one());
                assert_eq!(to_gmp(actual.exact_rational_ref().unwrap()), expected, "count={count}");
            }
        }
    }

    /// At x = p/q each paired factor qx − p vanishes. Check the scaled residual by an
    /// independent GMP sum and verify canonical successor coordinates for reduced and
    /// unreduced inputs.
    #[test]
    fn polynomial_evaluation_retains_rational_scale_and_cancelled_suffixes() {
        let to_gmp = |value: &Rational| {
            let numerator = BigInt::from_biguint(value.sign(), value.numerator().clone());
            format!("{numerator}/{}", value.denominator())
                .parse::<rug::Rational>()
                .unwrap()
        };
        for bits in [0_usize, 129, 513] {
            let magnitude = (BigInt::from(1_u8) << bits) + BigInt::from(3_u8);
            let denominator = (BigUint::from(1_u8) << (bits + 1)) + BigUint::from(7_u8);
            for sign in [-1_i32, 1] {
                let numerator = &magnitude * sign;
                let x =
                    Rational::from_bigint_fraction(numerator.clone(), denominator.clone()).unwrap();
                for count in [2, 16, 64] {
                    // At x=p/q every adjacent pair q*x-p vanishes. Preserve
                    // the independently chosen residual and coefficient scale,
                    // including zeros beyond the actual polynomial degree.
                    let mut coefficients = vec![Rational::fraction(-7, 11).unwrap()];
                    for _ in 0..count / 2 {
                        coefficients.push(Rational::from_bigint(-&numerator));
                        coefficients.push(Rational::from_unsigned_integer(denominator.clone()));
                    }
                    coefficients.extend([Rational::zero(), Rational::zero()]);
                    for scale in [Rational::one(), Rational::fraction(-13, 17).unwrap()] {
                        let coefficients = coefficients
                            .iter()
                            .map(|value| value * &scale)
                            .collect::<Vec<_>>();
                        let mut power = rug::Rational::from(1);
                        let mut expected = rug::Rational::new();
                        let oracle_x = to_gmp(&x);
                        for coefficient in &coefficients {
                            let mut term = to_gmp(coefficient);
                            term *= &power;
                            expected += term;
                            power *= &oracle_x;
                        }
                        let residual = &Rational::fraction(-7, 11).unwrap() * &scale;
                        assert_eq!(expected, to_gmp(&residual));
                        for lazy in [false, true] {
                            let retain = |value: &Rational| {
                                let mut real = Real::new(value.clone());
                                if lazy && !value.is_zero() {
                                    let common =
                                        (BigUint::from(1_u8) << 257_usize) + BigUint::from(1_u8);
                                    real.rational = Rational::from_parts_raw_unreduced(
                                        value.sign(),
                                        value.numerator() * &common,
                                        value.denominator() * common,
                                    );
                                }
                                real
                            };
                            let reals = coefficients.iter().map(retain).collect::<Vec<_>>();
                            let actual = Real::eval_poly(&reals, &retain(&x));
                            // Reentry must preserve canonical payload queries,
                            // not just numeric equality after GMP normalizes.
                            let successor = &actual + Real::one();
                            let successor = successor.exact_rational_ref().unwrap();
                            let expected_successor = &residual + Rational::one();
                            assert_eq!(successor.numerator(), expected_successor.numerator());
                            assert_eq!(successor.denominator(), expected_successor.denominator());
                            assert_eq!(
                                to_gmp(actual.exact_rational_ref().unwrap()),
                                expected,
                                "bits={bits}, sign={sign}, count={count}, lazy={lazy}"
                            );
                        }
                    }
                }
            }
        }
        let wide = Real::new(Rational::from_bigint(BigInt::from(1_u8) << 1024_usize));
        assert_eq!(Real::eval_poly(&[], &wide), Real::zero());
        assert_eq!(
            Real::eval_poly(&vec![Real::zero(); 65], &wide),
            Real::zero()
        );
        assert_eq!(
            Real::eval_poly(&[Real::from(7), Real::zero()], &wide),
            Real::from(7)
        );
    }

    /// Check a positive nonroot at a tiny symbolic argument with a large linear
    /// coefficient. Its sign must be available at the requested 64-bit refinement limit.
    #[test]
    fn polynomial_evaluation_keeps_horner_for_ill_conditioned_nonroots() {
        let scale = Real::new(Rational::from_bigint(BigInt::from(1_u8) << 2_000_usize));
        let x = (Real::one().sin() / (&scale * &scale)).unwrap();
        let coefficients = [Real::one(), Real::from(-2_i8) * scale * Real::pi(), Real::one()];
        assert_eq!(Real::eval_poly(&coefficients, &x).certified_sign_until(-64).sign(), Some(RealSign::Positive));
    }

    /// Evaluate symbolic coefficients at zero and one, then exercise empty, constant and
    /// trailing-zero coefficient slices at √2.
    #[test]
    fn polynomial_evaluation_preserves_endpoint_and_zero_leading_forms() {
        let coefficients = [
            Real::pi(),
            Real::e(),
            Real::from(2_i8).sqrt().unwrap(),
            Real::from(3_i8).ln().unwrap(),
            Real::from(5_i8).sqrt().unwrap(),
        ];
        assert_eq!(Real::eval_poly(&coefficients, &Real::zero()), coefficients[0]);
        assert_eq!(Real::eval_poly(&coefficients, &Real::one()), Real::sum_refs(&coefficients));
        let x = Real::from(2_i8).sqrt().unwrap();
        assert_eq!(Real::eval_poly(&[], &x), Real::zero());
        assert_eq!(Real::eval_poly(&[Real::pi()], &x), Real::pi());
        assert_eq!(
            Real::eval_poly(&[Real::pi(), Real::one(), Real::zero()], &x),
            &x + Real::pi()
        );
    }

    /// At √2, split 129 coefficients into rational even and odd power sums and certify
    /// equality with the balanced result. Trace-enabled runs also check the dispatch count.
    #[test]
    fn long_polynomial_evaluation_matches_exact_even_odd_decomposition() {
        let coefficients = (0_i32..129)
            .map(|index| Real::from(index % 7 - 3))
            .collect::<Vec<_>>();
        let root_two = Real::from(2_i32).sqrt().unwrap();

        #[cfg(feature = "dispatch-trace")]
        crate::dispatch_trace::reset();
        #[cfg(feature = "dispatch-trace")]
        let actual = crate::dispatch_trace::with_recording(|| {
            Real::eval_poly(&coefficients, &root_two)
        });
        #[cfg(not(feature = "dispatch-trace"))]
        let actual = Real::eval_poly(&coefficients, &root_two);
        #[cfg(feature = "dispatch-trace")]
        {
            let trace = crate::dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("real", "polynomial", "eval-poly-balanced"),
                1,
            );
        }

        let mut even = Rational::zero();
        let mut odd = Rational::zero();
        let mut power = Rational::one();
        for pair in coefficients.chunks(2) {
            even = &even + &(pair[0].exact_rational_ref().unwrap() * &power);
            if let Some(coefficient) = pair.get(1) {
                odd = &odd + &(coefficient.exact_rational_ref().unwrap() * &power);
            }
            power = &power * &Rational::new(2_i64);
        }
        let expected = Real::new(even) + Real::new(odd) * root_two;
        assert_eq!(
            actual.certified_eq_until(&expected, -256).as_bool(),
            Some(true)
        );
    }

    /// Set the flag between the two polls without a scheduler race. Both a
    /// completed candidate and an inconclusive decision must yield to the stop.
    #[test]
    fn cancellation_before_integer_publication_overrides_the_inner_result() {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicBool, Ordering::Relaxed};

        let stop = Arc::new(AtomicBool::new(false));
        let mut value = Real::pi();
        value.abort(stop.clone());
        for candidate in [Ok(BigInt::from(3)), Err(Problem::Exhausted)] {
            let result = value.with_rounding_signal(|| {
                stop.store(true, Relaxed);
                candidate
            });
            assert_eq!(result, Err(Problem::Cancelled));
            stop.store(false, Relaxed);
            assert_eq!(value.floor_certified(), Ok(BigInt::from(3)));
        }
    }

    /// Check integer and fractional parts on both sides of zero, nearest-integer ties and
    /// π. Exercise Euclidean remainder with a positive modulus and typed failure for
    /// invalid moduli.
    #[test]
    fn certified_integer_helpers_make_discontinuous_decisions() {
        let seven_thirds = Real::new(Rational::fraction(7, 3).unwrap());
        assert_eq!(seven_thirds.floor_certified(), Ok(BigInt::from(2_i32)));
        assert_eq!(seven_thirds.ceil_certified(), Ok(BigInt::from(3_i32)));
        assert_eq!(seven_thirds.trunc_certified(), Ok(BigInt::from(2_i32)));
        assert_eq!(seven_thirds.round_certified(), Ok(BigInt::from(2_i32)));
        assert_eq!(
            seven_thirds.fract_certified().unwrap(),
            Real::new(Rational::fraction(1, 3).unwrap())
        );

        let negative_seven_thirds = Real::new(Rational::fraction(-7, 3).unwrap());
        assert_eq!(
            negative_seven_thirds.floor_certified(),
            Ok(BigInt::from(-3_i32))
        );
        assert_eq!(
            negative_seven_thirds.ceil_certified(),
            Ok(BigInt::from(-2_i32))
        );
        assert_eq!(
            negative_seven_thirds.trunc_certified(),
            Ok(BigInt::from(-2_i32))
        );
        assert_eq!(
            negative_seven_thirds.round_certified(),
            Ok(BigInt::from(-2_i32))
        );
        assert_eq!(
            negative_seven_thirds.fract_certified().unwrap(),
            Real::new(Rational::fraction(-1, 3).unwrap())
        );

        assert_eq!(
            Real::new(Rational::fraction(1, 2).unwrap()).round_certified(),
            Ok(BigInt::from(1_i32))
        );
        assert_eq!(
            Real::new(Rational::fraction(-1, 2).unwrap()).round_certified(),
            Ok(BigInt::from(-1_i32))
        );

        assert_eq!(Real::pi().floor_certified(), Ok(BigInt::from(3_i32)));
        assert_eq!(Real::pi().ceil_certified(), Ok(BigInt::from(4_i32)));
        assert_eq!(Real::pi().trunc_certified(), Ok(BigInt::from(3_i32)));
        assert_eq!(Real::pi().round_certified(), Ok(BigInt::from(3_i32)));
        assert_eq!(
            Real::pi().fract_certified().unwrap(),
            Real::pi() - Real::from(3_i32)
        );

        assert_eq!(
            Real::from(-7_i32)
                .rem_euclid_certified(&Real::from(3_i32))
                .unwrap(),
            Real::from(2_i32)
        );
        assert_eq!(
            Real::pi()
                .rem_euclid_certified(&Real::from(2_i32))
                .unwrap(),
            Real::pi() - Real::from(2_i32)
        );
        assert_eq!(
            Real::from(7_i32).rem_euclid_certified(&Real::zero()),
            Err(Problem::NotANumber)
        );
        assert_eq!(
            Real::from(7_i32).rem_euclid_certified(&Real::from(-3_i32)),
            Err(Problem::NotANumber)
        );
    }

    /// Normalization must preserve orientation and unit length for both
    /// rational and irrational lengths. Defining equations avoid relying
    /// on a second implementation of the normalization algorithm.
    #[test]
    fn normalize2_exact_orientation_and_length() {
        let zero = Real::zero();
        assert_eq!(
            Real::normalize2(&zero, &zero),
            Err(Problem::DivideByZero)
        );
        for (a, b) in [(1, 1), (1, -1), (-1, -1), (-1, 1), (-4, 3), (0, -7), (8, 0), (7, 11)] {
            let x = Real::from(a);
            let y = Real::from(b);
            let (u, v) = Real::normalize2(&x, &y).unwrap();
            let eager = (&x * &x + &y * &y).sqrt().unwrap();
            for (component, original) in [(&u, &x), (&v, &y)] {
                let expected = (original / &eager).unwrap();
                assert_eq!(component.structural_facts(), expected.structural_facts());
                assert_eq!(component.certified_sign_until(-64), expected.certified_sign_until(-64));
                assert_eq!(component.certified_cmp_until(&zero, -64), expected.certified_cmp_until(&zero, -64));
            }
            assert_eq!(&u * &u + &v * &v, Real::one());
            assert_eq!(&u * &y, &v * &x);
            assert!(
                (&u * &x + &v * &y)
                    .certified_cmp_until(&zero, Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering()
                    .unwrap()
                    .is_gt()
            );
            if (a, b) == (-4, 3) {
                assert_eq!(u, Real::new(Rational::fraction(-4, 5).unwrap()));
                assert_eq!(v, Real::new(Rational::fraction(3, 5).unwrap()));
            }
        }
        let root = Real::from(2).sqrt().unwrap();
        let (u, v) = Real::normalize2(&root, &root).unwrap();
        assert_eq!(u, v);
        assert_eq!(u * Real::from(2), root);
    }

    /// A named radical should survive clones, cancellation of one
    /// independent view and native replay. Positive rational endpoints
    /// bracket the first coordinate exactly by squaring at each precision.
    #[test]
    fn normalize2_lazy_radical_replay() {
        let (x, y) = Real::normalize2(&Real::from(1), &Real::from(-1)).unwrap();
        let half = Rational::fraction(1, 2).unwrap();
        for value in [&x, &y] {
            assert!(matches!(&value.class, Sqrt(q) if q == &Rational::new(2)));
            assert!(value.computable.is_none());
            let copy = value.clone();
            assert!(copy.computable.is_none());
            assert_eq!(&copy * &copy, Real::new(half.clone()));
            #[cfg(feature = "serde")]
            for decoded in [
                Real::from_json(&value.to_json()).unwrap(),
                Real::from_bytes(&value.to_bytes()).unwrap(),
            ] {
                assert_eq!(decoded, copy);
                assert!(decoded.computable.is_none());
                assert_eq!(&decoded * &decoded, Real::new(half.clone()));
            }
        }
        assert_eq!(-&x, y);
        assert!(x.cached_rational_interval(-64).is_none());
        let mut stopped = x.clone();
        let flag = Arc::new(AtomicBool::new(true));
        stopped.abort(flag.clone());
        let retry = stopped.clone();
        assert!(Arc::ptr_eq(retry.abort_signal().unwrap(), &flag));
        assert!(retry.certified_rational_interval(-64).is_none());
        assert!(x.abort_signal().is_none());
        flag.store(false, std::sync::atomic::Ordering::Relaxed);
        for value in [&x, &retry] {
            for precision in [-64, -128] {
                let [lo, hi] = value.certified_rational_interval(precision).unwrap();
                assert!(lo > Rational::zero());
                assert!(&lo * &lo < half);
                assert!(&hi * &hi > half);
            }
        }
        assert!(x.computable.is_none());
        assert!(retry.cached_rational_interval(-64).is_some());
    }

    /// Check direct extraction independently of the shared reduction
    /// slot. Then populate the slot and verify a single self dot and a
    /// deferred radical. Cloning, negation and facts need no graph.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn normalize2_diagonal_dispatch() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let two = Rational::new(2);
        reset();
        let factors = with_recording(|| two.clone().extract_square_reduced());
        assert_eq!(factors, (Rational::one(), two.clone()));
        let trace = take_trace();
        assert_eq!(trace.path_count("rational", "square_extraction", "pooled-integer"), 1);
        for _ in 0..2 {
            assert_eq!(two.clone().extract_square_reduced_retained(), factors);
        }

        reset();
        let (x, y) = with_recording(|| Real::normalize2(&Real::one(), &Real::from(-1))).unwrap();
        let trace = take_trace();
        assert_eq!(trace.operation_count("real", "dot_product"), 1);
        assert_eq!(trace.path_count("real", "sqrt", "deferred-rational-radical"), 1);
        assert_eq!(trace.path_count("real", "div", "lhs-rational-symbolic-inverse"), 2);
        assert_eq!(trace.path_count("rational", "inverse", "pooled-reciprocal"), 2);
        assert_eq!(trace.path_count("rational", "square_extraction", "retained-reduction"), 1);
        reset();
        with_recording(|| (x.structural_facts(), y.structural_facts()));
        let trace = take_trace();
        assert_eq!(trace.path_count("real", "radical_facts", "direct-radicand"), 2);
        assert_eq!(trace.operation_count("computable", "structural_facts"), 0);
        assert!(x.clone().computable.is_none());
        assert!((-y).computable.is_none());
    }

    /// A rational turn hides the common scale of a 3–4–5 triangle.
    /// Check a stopped attempt and retry with the same operands. Include a negative
    /// first component, a vanishing component and an exact zero norm.
    #[test]
    fn hypot2_recovers_hidden_rational_legs() {
        let angle = Real::new(Rational::fraction(1, 10_000).unwrap()).to_radians();
        let (s, c) = (angle.clone().sin(), angle.cos());
        let unit = &s * &s + &c * &c;
        let step = Real::from(2).powi_i64(-1500).unwrap();
        let leg = |k: i32| &unit + &(Real::from(k) * step.clone()) - Real::one();
        let mut stopped = leg(-3);
        let stop = Arc::new(AtomicBool::new(true));
        stopped.abort(stop.clone());
        let other = leg(4);
        assert_eq!(Real::hypot2(&stopped, &other), Err(Problem::Exhausted));
        stop.store(false, std::sync::atomic::Ordering::Relaxed);
        #[cfg(feature = "dispatch-trace")]
        crate::dispatch_trace::reset();
        #[cfg(feature = "dispatch-trace")]
        let retry = crate::dispatch_trace::with_recording(|| Real::hypot2(&stopped, &other));
        #[cfg(not(feature = "dispatch-trace"))]
        let retry = Real::hypot2(&stopped, &other);
        assert_eq!(retry.unwrap(), Real::from(5) * step.clone());
        #[cfg(feature = "dispatch-trace")]
        assert_eq!(
            crate::dispatch_trace::take_trace().path_count("real", "hypot", "hypot2-rational-recovery"),
            1
        );
        for (x, y, length) in [(-3, 4, 5), (0, -4, 4), (0, 0, 0)] {
            assert_eq!(
                Real::hypot2(&leg(x), &leg(y)).unwrap(),
                Real::from(length) * step.clone()
            );
        }
    }

    /// Check planar and spatial Pythagorean lengths, zero coordinates and both signs of the
    /// subtracted leg in hypot-minus.
    #[test]
    fn hypot_helpers_preserve_exact_lengths() {
        assert_eq!(
            Real::hypot2(&Real::from(3_i32), &Real::from(4_i32)).unwrap(),
            Real::from(5_i32)
        );
        assert_eq!(
            Real::hypot3(&Real::from(2_i32), &Real::from(3_i32), &Real::from(6_i32)).unwrap(),
            Real::from(7_i32)
        );

        assert_eq!(
            Real::hypot2(&Real::zero(), &Real::from(-11_i32)).unwrap(),
            Real::from(11_i32)
        );
        assert_eq!(
            Real::hypot3(&Real::zero(), &Real::zero(), &(-Real::pi())).unwrap(),
            Real::pi()
        );
        assert_eq!(
            Real::hypot_minus(&Real::from(3_i32), &Real::from(4_i32)).unwrap(),
            Real::from(2_i32)
        );
        assert_eq!(
            Real::hypot_minus(&Real::from(-3_i32), &Real::from(4_i32)).unwrap(),
            Real::from(8_i32)
        );
        assert_eq!(
            Real::hypot_minus(&Real::zero(), &Real::from(-7_i32)).unwrap(),
            Real::from(7_i32)
        );
        assert!(Real::hypot_minus(&Real::from(7_i32), &Real::zero())
            .unwrap()
            .definitely_zero());
        assert_eq!(
            Real::hypot_minus(&Real::from(-7_i32), &Real::zero()).unwrap(),
            Real::from(14_i32)
        );
    }

    /// Check absolute values at zero and on negative rational and π inputs. Degree and
    /// radian conversions must recover the exact half-turn and a 45-degree round trip.
    #[test]
    fn abs_and_angle_conversions_preserve_exact_real_structure() {
        assert_eq!(Real::from(-7_i32).abs(), Real::from(7_i32));
        assert_eq!((-Real::pi()).abs(), Real::pi());
        assert_eq!(Real::zero().abs(), Real::zero());

        assert_eq!(Real::from(180_i32).to_radians(), Real::pi());
        assert_eq!(Real::pi().to_degrees(), Real::from(180_i32));
        assert_eq!(
            Real::from(45_i32).to_radians().to_degrees(),
            Real::from(45_i32)
        );
    }
}
