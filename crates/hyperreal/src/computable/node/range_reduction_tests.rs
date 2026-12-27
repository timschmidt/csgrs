#[cfg(test)]
/// Exponential and trigonometric reduction, cancellation and precision boundary regressions.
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

    /// The exact leading bit of twice the largest binary scale is
    /// above i32::MAX. Inspect the range decision without materializing
    /// the enormous quadrant index or evaluating a transcendental.
    #[test]
    fn trig_grid_above_the_precision_range() {
        let x = Computable::integer(2.into()).shift_left(i32::MAX);
        assert_eq!(x.trig_reduction_msd(), Some(1_i128 << 31));
        assert!(x.cached().is_none());
    }

    /// Half the smallest binary scale must still reach the small
    /// kernels. At grid -64 its sine and tangent lie in (0,1) grid
    /// units and its cosine lies strictly between 2^64-1 and 2^64.
    #[test]
    fn trig_grid_below_the_precision_range() {
        assert!(Computable::power_of_two_rational(i32::MIN).is_none());
        let x = Computable::half().shift_left(i32::MIN);
        assert_eq!(x.trig_reduction_msd(), Some(i128::from(i32::MIN) - 1));
        let sin = x.clone().sin();
        let cos = x.clone().cos();
        let tan = x.clone().tan();
        assert!(x.cached().is_none());
        for value in [sin, tan] {
            let a = value.approx(-64);
            assert!(a.is_zero() || a.is_one());
        }
        let a = cos.approx(-64);
        let unit = BigInt::one() << 64;
        assert!(a == unit || a == unit - 1);
    }

    /// Since pi/2 < 7/4 < pi, cos(7/4) is strictly negative.
    /// In units of two only -1 and 0 can be within one unit.
    #[test]
    fn trig_grid_negative_cosine() {
        let x = Computable::rational(Rational::fraction(7, 4).unwrap()).cos();
        for p in [1, 2, i32::MAX] {
            let a = x.approx(p);
            assert!(a.is_zero() || a == (-1).into(), "{a}");
        }
    }

    /// The complement is between 0.17 and 0.171 radians.
    /// Bounding its sine and cosine by alternating Taylor terms
    /// gives 5 < tan(7/5) < 6.
    #[test]
    fn trig_grid_rational_complement() {
        let x = Computable::rational(Rational::fraction(7, 5).unwrap()).tan();
        let a = x.approx(1);
        assert!(a == 2.into() || a == 3.into(), "{a}");
    }

    /// The alternating sine/cosine bounds at pi/2-3/2 in
    /// (0.0707,0.0708) imply 14 < tan(3/2) < 15.
    #[test]
    fn trig_grid_structural_tangent() {
        let x = Computable::rational(Rational::fraction(3, 2).unwrap()).tan();
        let a = x.approx(1);
        assert!(a == 7.into() || a == 8.into(), "{a}");
    }

    /// The complement 5*pi/2-39/5 lies in (0.0539,0.054).
    /// Alternating sine/cosine bounds give 18 < tan(39/5) < 19.
    #[test]
    fn trig_grid_large_rational_tangent() {
        let x = Computable::rational(Rational::fraction(39, 5).unwrap()).tan();
        let a = x.approx(1);
        assert!(a == 9.into() || a == 10.into(), "{a}");
    }

    /// Require the small-angle dispatch on the tiny shifted source.
    /// The large rational must use one direct quotient for its coarse
    /// request, skip the fine-grid shortcut and reuse the cached sample.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn trig_grid_dispatch_and_reuse() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let tiny = Computable::half().shift_left(i32::MIN);
        let large = Computable::rational(Rational::fraction(39, 5).unwrap());
        reset();
        with_recording(|| {
            let _ = tiny.clone().sin();
            let _ = tiny.clone().cos();
            let _ = tiny.tan();
            let tangent = large.tan();
            let sample = tangent.approx(1);
            assert_eq!(tangent.approx(1), sample);
        });
        let trace = take_trace();
        for operation in ["sin", "cos", "tan"] {
            assert_eq!(
                trace.path_count("computable", operation, "structural-small-prescaled"),
                1
            );
        }
        assert_eq!(
            trace.path_count("computable_approx", "tan", "large-rational-direct-quotient"),
            1
        );
        assert_eq!(
            trace.path_count("computable_approx", "tan", "quarter-pi-large-rational"),
            0
        );
    }

    /// A right shift by the minimum signed exponent means scaling
    /// up by 2^(2^31). Its sample on the largest grid is exactly two.
    /// Undoing the scale must recover the original unit.
    #[test]
    fn trig_residual_right_shift_endpoint() {
        let value = Computable::one().shift_right(i32::MIN);
        assert_eq!(value.approx(i32::MAX), 2.into());
        assert_eq!(value.shift_left(i32::MIN).approx(-4), 16.into());
    }

    /// An aborted expm1 sample can look like zero. It cannot justify
    /// retaining exp(2)-1 as a small angle. Construction must keep the
    /// same exact reduction and the original attachment must survive.
    #[cfg(feature = "serde")]
    #[test]
    fn trig_residual_constructor_never_uses_an_interrupted_quadrant() {
        for build in [Computable::sin, Computable::cos, Computable::tan] {
            let make = || Computable::rational(Rational::new(2)).expm1();
            let expected = build(make());
            let mut angle = make();
            angle.abort(Arc::new(std::sync::atomic::AtomicBool::new(true)));
            let actual = build(angle.clone());
            assert!(should_stop(&angle.signal));
            assert_eq!(
                serde_json::to_value(&actual).unwrap(),
                serde_json::to_value(&expected).unwrap()
            );
            assert_eq!(actual.approx_signal(&None, -64), expected.approx(-64));
        }
    }
}
