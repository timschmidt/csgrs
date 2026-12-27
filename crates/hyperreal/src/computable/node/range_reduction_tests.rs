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

    /// The coarse sample of 2^4 is exact even with a stop set. An
    /// interrupted expm1 must not start ln(2) reduction on a fresh
    /// unflagged clone. Retry must still enclose exp(16)-1 at grid 0.
    #[test]
    fn stopped_expm1_keeps_the_reduction_input_cold() {
        use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
        let input = Computable::one().shift_left(4);
        let value = input.clone().expm1();
        let flag = Arc::new(AtomicBool::new(true));
        let signal = Some(flag.clone());
        let _ = value.approx_signal(&signal, 0);
        assert!(value.cached().is_none());
        assert!(input.cached().is_none());
        flag.store(false, Relaxed);
        let sample = value.approx_signal(&signal, 0);
        assert!(sample == 8_886_109.into() || sample == 8_886_110.into());
        assert_eq!(value.cached(), Some((0, sample)));
    }

    /// A stopped quarter must not enter the Taylor precision planner.
    /// At grid -4, 1/4 < exp(1/4)-1 < 5/16 by the exponential
    /// series and a geometric bound on terms from degree two onward.
    #[test]
    fn stopped_expm1_skips_the_finest_series_request() {
        let value = Computable::rational(Rational::fraction(1, 4).unwrap()).expm1();
        let stop = Some(Arc::new(std::sync::atomic::AtomicBool::new(true)));
        let _ = value.approx_signal(&stop, i32::MIN);
        assert!(value.cached().is_none());
        let sample = value.approx(-4);
        assert!(sample == 4.into() || sample == 5.into());
    }

    /// An unrepresentable series grid must still fail on a running
    /// expm1 request even though cancellation can bypass the planner.
    #[test]
    #[should_panic(expected = "series working precision outside i32")]
    fn running_expm1_rejects_an_unrepresentable_grid() {
        let value = Computable::rational(Rational::fraction(1, 4).unwrap()).expm1();
        let _ = value.approx(i32::MIN);
    }

    /// An explicit running evaluation of expm1(17 ln(2)) must use
    /// the same reduction as the unflagged input, without disturbing
    /// the child's own asserted signal.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn expm1_reduction_uses_the_evaluators_signal() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        for attached in [false, true] {
            let mut input = Computable::ln2().multiply_rational(Rational::from(17));
            if attached {
                input.abort(Arc::new(std::sync::atomic::AtomicBool::new(true)));
            }
            let value = input.clone().expm1();
            reset();
            let sample = with_recording(|| value.approx_signal(&None, -32));
            let trace = take_trace();
            assert_eq!(sample, BigInt::from(131_071) << 32);
            assert_eq!(should_stop(&input.signal), attached);
            assert_eq!(
                trace.path_count("computable", "exp", "ln2-range-reduction-fallback"),
                0
            );
            assert_eq!(
                trace.path_count("computable", "exp", "ln2-range-reduction"),
                1
            );
        }
    }

    /// Sampling at -4 through this offset would require a child
    /// precision below i32::MIN. A stopped constructor must keep
    /// the exact exponential without trying that optional probe.
    #[test]
    fn stopped_exp_constructor_defers_an_unrepresentable_probe() {
        let mut input = Computable::integer(2.into()).shift_left(i32::MAX);
        input.abort(Arc::new(std::sync::atomic::AtomicBool::new(true)));
        let value = input.clone().exp();
        assert!(matches!(
            value.internal.approximation,
            Approximation::PrescaledExp(_)
        ));
        assert!(input.cached().is_none());
        assert!(value.cached().is_none());
    }
}
