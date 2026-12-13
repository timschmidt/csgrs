#[cfg(test)]
/// Large-quotient and unrepresentable-scale regressions for optional range reduction.
mod range_reduction_tests {
    use super::*;

    #[test]
    /// For three positive divisors and both signs of 2^1100, check quotient recovery from divisor*n+1/8.
    /// The positive perturbation is less than one divisor, so only n and n+1 are within one unit.
    /// The fixture does not assert a uniquely nearest or correctly rounded quotient,
    /// nor validate arbitrary divisor domains or interrupted evaluation.
    fn opaque_huge_arguments_have_a_certified_near_integer_quotient() {
        let huge = BigInt::one() << 1100;
        for divisor in [
            Computable::pi(),
            Computable::pi().shift_left(-1),
            Computable::ln2(),
        ] {
            for sign in [-1, 1] {
                let n: BigInt = &huge * sign;
                let input = divisor
                    .clone()
                    .multiply(Computable::rational(Rational::from_bigint(n.clone())))
                    .add(Computable::rational(Rational::fraction(1, 8).unwrap()));
                let actual = input.near_integer_quotient(&divisor, &None);
                assert!(
                    actual == n || actual == n + BigInt::one(),
                    "range reduction lost periods"
                );
            }
        }
    }

    /// An asserted stop must decline the optional exponential reduction before sampling.
    /// After clearing it, 17 ln(2) reduces by 17 and its exponential is exactly 2^17.
    #[test]
    fn stopped_exponential_reduction_can_retry_without_cached_samples() {
        let signal = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let mut input = Computable::ln2().multiply_rational(Rational::from(17));
        input.abort(signal.clone());
        assert!(input.reduced_exp(&input.signal).is_none());
        assert!(input.cached().is_none());
        signal.store(false, std::sync::atomic::Ordering::Relaxed);
        let reduced = input.reduced_exp(&input.signal).unwrap();
        assert_eq!(reduced.approx(-32), BigInt::one() << 49);
    }

    /// The kernel supplies the outer evaluation signal even when its child has a different attachment.
    #[test]
    fn deferred_exponential_reduction_uses_the_evaluators_signal() {
        let signal = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let stopped = Some(signal.clone());
        let mut input = Computable::ln2().multiply_rational(Rational::from(17));
        assert!(input.reduced_exp(&stopped).is_none());
        assert!(input.cached().is_none());
        input.abort(signal);
        let exponential = input.clone().prescaled_exp();
        assert_eq!(exponential.approx_signal(&None, -32), BigInt::one() << 49);
        assert!(input.cached().is_some());
        assert!(input.reduced_exp(&stopped).is_none());
    }

    /// A zero correction allowance must leave the input cold.
    #[test]
    fn zero_reduction_attempts_skip_the_quotient_probe() {
        let input = Computable::ln2().multiply_rational(Rational::from(17));
        assert!(
            input
                .reduce_by_divisor(&Computable::ln2(), -4, 0, &None)
                .is_none()
        );
        assert!(input.cached().is_none());
    }

    #[test]
    /// Require both signs of a 2^1100 exponent to decline the optional reduced-exp representation.
    /// Public construction must retain a PrescaledExp node with no numeric cache.
    /// This checks lazy construction only; it does not approximate
    /// the enormous exponential or claim a bounded completed evaluation.
    fn optional_exp_reduction_declines_unrepresentable_binary_scales() {
        let huge = BigInt::one() << 1100;
        for sign in [-1, 1] {
            let exponent = Computable::rational(Rational::from_bigint(&huge * sign));
            assert!(exponent.reduced_exp(&None).is_none());
            let lazy = exponent.exp();
            assert!(matches!(
                lazy.internal.approximation,
                Approximation::PrescaledExp(_)
            ));
            assert!(lazy.cached().is_none());
        }
    }
}
