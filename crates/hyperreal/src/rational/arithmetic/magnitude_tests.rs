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
                Rational::multiply_magnitudes_ntt_candidate(&left, &right).unwrap(),
                &left * &right
            );
        }
    }

    let mut state = 0xbe54_66cf_34e9_0c6c_u64;
    for bits in [1, 15, 16, 31, 32, 257, 4096, 65_536, 262_144] {
        let left = generated_magnitude(bits, &mut state);
        let right = generated_magnitude(bits.saturating_sub(1).max(1), &mut state);
        assert_eq!(
            Rational::multiply_magnitudes_ntt_candidate(&left, &right).unwrap(),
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
            Rational::multiply_magnitudes_ntt_candidate(&left, &right).unwrap(),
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
    use num::Integer as _;
    for divisor in 1_u32..128 {
        let divisor = BigUint::from(divisor);
        for quotient in [0_u32, 1, 2, 7, 31, 127, 1021] {
            for remainder in [0_u32, 1, 3, 17, 63, 126] {
                let remainder = BigUint::from(remainder) % &divisor;
                let dividend = &divisor * quotient + remainder;
                assert_eq!(
                    Rational::div_rem_magnitudes_barrett_candidate(&dividend, &divisor).unwrap(),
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
                    Rational::div_rem_magnitudes_barrett_candidate(&dividend, &divisor).unwrap(),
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
            (&divisor << (usize::try_from(index).unwrap() * 257)) + &divisor * index + (index - 1)
        })
        .collect();
    assert_eq!(
        Rational::div_rem_magnitudes_barrett_batch_candidate(&dividends, &divisor).unwrap(),
        Rational::div_rem_magnitudes_backend_batch(&dividends, &divisor).unwrap()
    );
}

/// Require one division-candidate/block-wise-barrett trace label for a wrapper call.
///
/// Check the quotient and remainder of a shifted multiple plus 19
/// independently of the dispatch count for the 1024-bit divisor.
/// The label alone is not evidence of reciprocal preparation or kernel work.
#[cfg(feature = "dispatch-trace")]
#[test]
fn block_wise_barrett_candidate_path_is_traced() {
    let divisor = (BigUint::one() << 1023_usize) + 17_u8;
    let dividend = (&divisor << 4096_usize) + 19_u8;
    crate::dispatch_trace::reset();
    let pair = crate::dispatch_trace::with_recording(|| {
        Rational::div_rem_magnitudes_barrett_candidate(&dividend, &divisor)
    });
    assert_eq!(
        pair,
        Ok((BigUint::one() << 4096_usize, BigUint::from(19_u8)))
    );
    assert_eq!(
        crate::dispatch_trace::take_trace().path_count(
            "rational_algorithm",
            "division-candidate",
            "block-wise-barrett"
        ),
        1
    );
}

/// Plan using bit lengths alone, including the maximum common transform
/// size, a carry into the next digit and widths beyond usize on 32-bit.
#[test]
fn ntt_admission_uses_the_linear_convolution_width() {
    let limit = 1 << 23;
    let bits = 15 * limit;
    for (a, b, expected) in [
        (0, u64::MAX, Ok(0)),
        (15, 15, Ok(1)),
        (16, 15, Ok(2)),
        (16, 16, Ok(4)),
        (bits, 15, Ok(limit as usize)),
        (bits - 15, 16, Ok(limit as usize)),
        (bits + 1, 1, Err(Problem::Exhausted)),
        (bits, 16, Err(Problem::Exhausted)),
        (u64::MAX, u64::MAX, Err(Problem::Exhausted)),
    ] {
        assert_eq!(Rational::ntt_length(a, b), expected);
        assert_eq!(Rational::ntt_length(b, a), expected);
    }
}

/// The first chunk width that puts the leading coefficient above
/// u32::MAX still has a valid exact bit offset. Exercise it without
/// constructing half-gigabyte products. Also check the full width
/// accepted by the offset calculation independent of backend storage.
#[test]
fn toom_coefficient_positions_cross_the_32_bit_boundary() {
    for (degree, width, expected) in [
        (6, 715_827_883, 4_294_967_298),
        (10, 429_496_730, 4_294_967_300),
        (14, 306_783_379, 4_294_967_306),
    ] {
        assert_eq!(Rational::toom_bit_offset(degree, width), expected);
        assert!(Rational::toom_bit_offset(degree, width - 1) <= u128::from(u32::MAX));
    }
    assert_eq!(
        Rational::toom_bit_offset(14, u64::MAX),
        (14_u128 << 64) - 14
    );
}

/// Recover every monomial of a two-input convolution in isolation.
/// Each operand carries a common leading chunk to fix the split width.
/// Subtracting the two single-perturbation products and adding back the
/// unperturbed square leaves only the cross term, including at the ends.
#[test]
fn toom_interpolation_recovers_every_coefficient() {
    /// Use 65-bit chunks to exercise recombination across limb boundaries.
    fn check(chunks: usize, multiply: fn(&BigUint, &BigUint) -> BigUint) {
        let leading = BigUint::one() << (chunks * 65 - 2);
        let square = multiply(&leading, &leading);
        for i in 0..chunks {
            for j in 0..chunks {
                let a = &leading + (BigUint::one() << (i * 65));
                let b = &leading + (BigUint::one() << (j * 65));
                let delta =
                    multiply(&a, &b) + &square - multiply(&a, &leading) - multiply(&leading, &b);
                assert_eq!(delta, BigUint::one() << ((i + j) * 65));
            }
        }
    }
    check(4, Rational::multiply_magnitudes_toom4_candidate);
    check(6, Rational::multiply_magnitudes_toom6_candidate);
    check(8, Rational::multiply_magnitudes_toom8_candidate);
}

/// A damaged interpolation row must fail even with debug checks disabled.
/// The private helper receives 3/2 here, which cannot be a coefficient
/// of an integer product. Public inputs never supply their own weights.
#[test]
#[should_panic(expected = "Toom interpolation must be exact")]
fn toom_interpolation_rejects_a_nonintegral_row() {
    Rational::toom_exact_linear_combination(&[BigInt::from(3)], [1], 2);
}
