#[cfg(test)]
/// Preserve sign/nonzero evidence when exponent metadata is absent, estimated or unrepresentable.
mod magnitude_boundary_tests {
    use super::*;

    /// The exponential series puts this value between five and six, away from a binade boundary.
    fn magnitude_probe() -> Computable {
        Computable::rational(Rational::fraction(1, 4).unwrap())
            .exp()
            .multiply(Computable::rational(Rational::new(100)))
            .add(Computable::rational(Rational::new(-123)))
    }

    /// A stopped probe may lack a cache. Retrying on the same node must recover its magnitude.
    #[test]
    fn stopped_magnitude_probe_allows_clean_retry() {
        let clean = magnitude_probe();
        let mut stopped = clean.clone();
        stopped.abort(Arc::new(AtomicBool::new(true)));
        assert_eq!(stopped.msd(-32), None);
        assert_eq!(clean.msd(-32), Some(2));
        assert_eq!(stopped.msd(-32), Some(2));
    }

    /// The minimum precision can consume an existing magnitude but cannot fund a fresh guard bit.
    #[test]
    fn minimum_precision_magnitude_probe() {
        let value = magnitude_probe();
        assert_eq!(value.msd(i32::MIN), None);
        assert_eq!(value.msd(-32), Some(2));
        assert_eq!(value.msd(i32::MIN), Some(2));
        assert_eq!(Computable::one().msd(i32::MIN), Some(0));
    }

    /// Known zero has no leading bit even when the caller permits the full precision range.
    #[test]
    fn minimum_precision_magnitude_search_terminates_for_zero() {
        assert_eq!(Computable::zero().iter_msd_stop(i32::MIN), None);
    }

    /// A cached zero sample for cos(2) − cos(1)² + sin(1)² is valid at every
    /// precision. Refinement to the smallest exponent must terminate without
    /// turning that unseparated numerical evidence into a nonzero decision.
    #[test]
    fn minimum_precision_sign_search_with_a_fine_zero_sample() {
        let cosine = Computable::one().cos();
        let sine = Computable::one().sin();
        let identity = Computable::rational(Rational::new(2))
            .cos()
            .add(cosine.clone().multiply(cosine).negate())
            .add(sine.clone().multiply(sine));
        identity.internal.store_cache_value(i32::MIN, BigInt::zero());
        let query = || identity.sign_until(i32::MIN);
        #[cfg(not(feature = "dispatch-trace"))]
        let result = query();
        #[cfg(feature = "dispatch-trace")]
        let result = {
            use crate::dispatch_trace;
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(query);
            let trace = dispatch_trace::take_trace();
            // Truncating the exact 3p/2 − 16 recurrence reaches the floor on
            // the 46th sample. The final 35 requests are finer than −2048.
            assert_eq!(
                trace.operation_count("computable", "sign_until_attempt_precision"),
                46
            );
            assert_eq!(
                trace.path_count("computable", "sign_until_attempt_precision", "p<-2048"),
                35
            );
            result
        };
        assert_eq!(result, None);
    }

    #[test]
    /// Transport both known signs without an exponent through seven bound forms and require unresolved magnitude.
    /// Contrast known zero, whose nested Option is Some(None), with absence of any magnitude certificate.
    fn absent_nonzero_magnitude_does_not_certify_zero() {
        for sign in [Sign::Plus, Sign::Minus] {
            let bound = BoundInfo::with_sign(sign, None);
            assert_eq!(bound.known_sign(), Some(sign));
            for result in [
                bound,
                bound.negate(),
                bound.inverse(),
                bound.square(),
                bound.map_msd(|exponent| exponent.checked_add(1)),
                bound.multiply(BoundInfo::with_sign(Sign::Plus, Some(0))),
                bound.add(BoundInfo::Zero),
            ] {
                assert_ne!(result, BoundInfo::Zero);
                assert_eq!(result.known_msd(), None);
                assert_eq!(result.planning_msd(), None);
                assert_eq!(result.magnitude_bits(), None);
            }
        }
        assert_eq!(BoundInfo::Zero.known_msd(), Some(None));
        assert_eq!(BoundInfo::Zero.planning_msd(), Some(None));
    }

    #[test]
    /// Check eight boundary exponents and 64 offset/product pairs against widened arithmetic.
    /// Inverse and square expectations concern stored estimates 1-e and 2*e; square-root
    /// metadata uses exact floor(e/2). Preserve signs when an exponent cannot fit, and
    /// keep an opposed-sign maximum-exponent sum Unknown. This is a metadata-transform
    /// fixture, not an independent enclosure proof for every represented real.
    fn bound_transforms_check_the_complete_exponent() {
        let exponents = [
            i32::MIN,
            i32::MIN + 1,
            -1_073_741_824,
            -1,
            0,
            1,
            i32::MAX / 2,
            i32::MAX,
        ];
        for exponent in exponents {
            let bound = BoundInfo::with_sign(Sign::Plus, Some(exponent));
            let inverse = bound.inverse();
            assert_eq!(
                inverse.magnitude_bits().map(|bits| bits.msd),
                i32::try_from(1_i64 - i64::from(exponent)).ok()
            );
            assert_eq!(inverse.known_sign(), Some(Sign::Plus));
            let square = bound.square();
            assert_eq!(
                square.magnitude_bits().map(|bits| bits.msd),
                i32::try_from(2 * i64::from(exponent)).ok()
            );
            assert_eq!(square.known_sign(), Some(Sign::Plus));
            assert_eq!(
                bound.sqrt().magnitude_bits(),
                Some(MagnitudeBits {
                    msd: exponent.div_euclid(2),
                    exact_msd: true
                })
            );
            for offset in exponents {
                let expected = i32::try_from(i64::from(exponent) + i64::from(offset)).ok();
                let shifted = bound.map_msd(|msd| msd.checked_add(offset));
                assert_eq!(shifted.magnitude_bits().map(|bits| bits.msd), expected);
                assert_eq!(shifted.known_sign(), Some(Sign::Plus));
                let product = bound.multiply(BoundInfo::with_sign(Sign::Minus, Some(offset)));
                assert_eq!(product.magnitude_bits().map(|bits| bits.msd), expected);
                assert_eq!(product.known_sign(), Some(Sign::Minus));
            }
        }
        assert_eq!(
            BoundInfo::with_sign(Sign::Plus, Some(i32::MAX))
                .add(BoundInfo::with_sign(Sign::Minus, Some(i32::MAX))),
            BoundInfo::Unknown,
        );
    }

    #[test]
    /// Use four separated approximation/precision pairs to retain sign while checking exponent representability.
    /// Require exact-MSD queries to decline even when an in-range planning estimate exists.
    fn approximation_bound_retains_sign_without_wrapped_magnitude() {
        for (precision, integer, expected) in [
            (i32::MAX, 2, None),
            (i32::MAX, -2, None),
            (i32::MAX - 1, 2, Some(i32::MAX)),
            (i32::MIN, 2, Some(i32::MIN + 1)),
        ] {
            let value = BigInt::from(integer);
            let bound = Computable::bound_from_approx(precision, &value);
            assert_eq!(bound.known_sign(), Some(value.sign()));
            assert_eq!(bound.magnitude_bits().map(|bits| bits.msd), expected);
            assert_eq!(bound.known_msd(), None);
            assert_eq!(bound.planning_msd(), expected.map(Some));
        }
    }
}
