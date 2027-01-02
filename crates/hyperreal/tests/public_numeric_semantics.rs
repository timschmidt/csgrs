//! Public numeric convenience API witnesses with exact rational/integer expectations.
//!
//! The finite corpus covers integer rounding, rational remainder, angle/aggregate
//! helpers, selected linear algebra aliases, exponentials and logarithms.
//! Adjacent-integer choices may differ after refinement while remaining valid.
//! Cancellation cases exercise a held root signal, exact reductions and retry.
//! These tests do not establish arbitrary symbolic completion or resource bounds.

use hyperreal::{Computable, Problem, Rational, Real};
use num::BigInt;
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

/// Construct an exact signed fixture fraction; panic if the supplied denominator is zero.
fn r(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).expect("nonzero denominator"))
}

#[test]
/// Check nine zero/half-integer fixtures from -7/2 to 7/2 against explicit floor, ceiling, truncation and round results.
/// Require the fractional result to equal x-trunc(x); half ties round away from zero.
fn certified_integer_operations_cover_signs_and_half_ties() {
    let cases = [
        (-7, 2, -4, -3, -3, -4),
        (-5, 2, -3, -2, -2, -3),
        (-3, 2, -2, -1, -1, -2),
        (-1, 2, -1, 0, 0, -1),
        (0, 2, 0, 0, 0, 0),
        (1, 2, 0, 1, 0, 1),
        (3, 2, 1, 2, 1, 2),
        (5, 2, 2, 3, 2, 3),
        (7, 2, 3, 4, 3, 4),
    ];

    for (numerator, denominator, floor, ceil, trunc, round) in cases {
        let value = r(numerator, denominator);
        assert_eq!(value.floor_certified().unwrap(), BigInt::from(floor));
        assert_eq!(value.ceil_certified().unwrap(), BigInt::from(ceil));
        assert_eq!(value.trunc_certified().unwrap(), BigInt::from(trunc));
        assert_eq!(value.round_certified().unwrap(), BigInt::from(round));
        assert_eq!(value.fract_certified().unwrap(), value - Real::from(trunc),);
    }
}

/// An angle-addition identity perturbed by a signed dyadic can straddle zero
/// at the sign predicate's precision. The nearest and truncated integer
/// are both zero throughout that enclosure. Scaling the same value can
/// cross integer boundaries and then requires its own proof.
#[test]
fn rounding_within_the_zero_cell_does_not_require_the_sign() {
    let addition_zero = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    let unit = Real::from(2).powi_i64(-2048).unwrap();
    for direction in [-1, 0, 1] {
        let value = &addition_zero + Real::from(direction) * &unit;
        assert_eq!(value.round_certified(), Ok(BigInt::from(0)));
        assert_eq!(value.trunc_certified(), Ok(BigInt::from(0)));
        assert_eq!(value.fract_certified().unwrap(), value);
        if direction != 0 {
            let scaled = &value * Real::from(2).powi_i64(2050).unwrap();
            for integer in [scaled.round_certified(), scaled.trunc_certified()] {
                match integer {
                    Ok(n) => assert_eq!(n, BigInt::from(4 * direction)),
                    Err(problem) => assert_eq!(problem, Problem::Exhausted),
                }
            }
        }
    }
    let mut interrupted = addition_zero + &unit;
    let flag = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true));
    interrupted.abort(flag.clone());
    assert_eq!(interrupted.round_certified(), Err(Problem::Cancelled));
    assert_eq!(interrupted.trunc_certified(), Err(Problem::Cancelled));
    flag.store(false, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(interrupted.round_certified(), Ok(BigInt::from(0)));
    assert_eq!(interrupted.trunc_certified(), Ok(BigInt::from(0)));
}

#[test]
/// Check 8,224 numerator/denominator pairs against integer Euclidean floor/ceiling oracles for both Real and Computable.
/// Also check +/-pi, sqrt(2), exp(sqrt(2)), and 2^4096+pi before/after formatting separate instances.
/// Each result may choose either adjacent integer; cache-state bitwise agreement is not required.
/// The sine-square plus cosine-square identity must return one at the exact integer boundary.
fn near_integer_is_a_total_adjacent_integer_choice() {
    for denominator in 1_i64..=32 {
        for numerator in -128_i64..=128 {
            let exact = Rational::fraction(numerator, denominator as u64).unwrap();
            let value = Real::new(exact.clone());
            let choice = value.near_integer();
            let computable_choice = Computable::rational(exact).near_integer();
            let floor = numerator.div_euclid(denominator);
            let ceil = -(-numerator).div_euclid(denominator);
            assert!(
                choice == BigInt::from(floor) || choice == BigInt::from(ceil),
                "near_integer({numerator}/{denominator}) returned {choice}"
            );
            assert!(
                computable_choice == BigInt::from(floor) || computable_choice == BigInt::from(ceil),
                "Computable::near_integer({numerator}/{denominator}) returned {computable_choice}"
            );
        }
    }

    for (make, floor, ceil) in [
        (Real::pi as fn() -> Real, 3_i64, 4_i64),
        (|| -Real::pi(), -4, -3),
        (|| Real::from(2_i32).sqrt().unwrap(), 1, 2),
        (|| Real::from(2_i32).sqrt().unwrap().exp().unwrap(), 4, 5),
    ] {
        let choice = make().near_integer();
        assert!(choice == BigInt::from(floor) || choice == BigInt::from(ceil));
        let warmed = make();
        let _ = warmed.to_string();
        let choice = warmed.near_integer();
        assert!(choice == BigInt::from(floor) || choice == BigInt::from(ceil));
    }

    let huge = BigInt::from(1_u8) << 4_096_usize;
    let shifted = Real::integer(huge.clone()) + Real::pi();
    let cold = shifted.near_integer();
    assert!(cold == &huge + 3_u8 || cold == &huge + 4_u8);

    // A finer query may change which permitted adjacent integer a cache yields,
    // but it cannot make the multivalued result leave the certified pair.
    let warmed = Real::integer(huge.clone()) + Real::pi();
    let _ = warmed.to_string();
    let warm_choice = warmed.near_integer();
    assert!(warm_choice == &huge + 3_u8 || warm_choice == huge + 4_u8);

    let angle = Real::from(2_i32).sqrt().unwrap();
    let sine = angle.clone().sin();
    let cosine = angle.cos();
    let trig_identity = &sine * &sine + &cosine * &cosine;
    // This exact integer boundary needs no equality decision: either adjacent
    // choice is necessarily the integer itself.
    assert_eq!(trig_identity.near_integer(), BigInt::from(1_u8));
}

#[test]
/// Check floor, ceiling and nearest integer for pi, and truncation toward zero for negative pi.
fn certified_integer_operations_handle_irrational_values() {
    assert_eq!(Real::pi().floor_certified().unwrap(), BigInt::from(3));
    assert_eq!(Real::pi().ceil_certified().unwrap(), BigInt::from(4));
    assert_eq!((-Real::pi()).trunc_certified().unwrap(), BigInt::from(-3));
    assert_eq!(Real::pi().round_certified().unwrap(), BigInt::from(3));
}

#[test]
/// For 41 quarter-integers, require the remainder modulo 3/2 to lie in [0, 3/2),
/// leave an integer quotient and reconstruct the exact dividend. Separately require NotANumber for zero modulus.
fn euclidean_remainder_is_nonnegative_and_reconstructs_input() {
    let modulus = r(3, 2);
    for numerator in -20_i64..=20 {
        let value = r(numerator, 4);
        let remainder = value.rem_euclid_certified(&modulus).unwrap();
        assert!(
            remainder
                .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .unwrap()
                .is_ge()
        );
        assert!(
            remainder
                .certified_cmp_until(&modulus, Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .unwrap()
                .is_lt()
        );

        let quotient = ((value.clone() - remainder.clone()) / modulus.clone()).unwrap();
        assert!(quotient.is_integer());
        assert_eq!(quotient * modulus.clone() + remainder, value);
    }

    assert_eq!(
        Real::one().rem_euclid_certified(&Real::zero()),
        Err(Problem::NotANumber),
    );
}

#[test]
/// Check exact 180-degree/pi conversion and the mean/sample deviation of [1, 2, 3].
/// Require None for an empty mean and one-element sample deviation; no generic failure category is inspected.
fn angle_and_aggregate_helpers_preserve_exact_results() {
    assert_eq!(Real::from(180).to_radians(), Real::pi());
    assert_eq!(Real::pi().to_degrees(), Real::from(180));
    assert_eq!(Real::mean(&[]), None);

    let values = [Real::from(1), Real::from(2), Real::from(3)];
    assert_eq!(Real::mean(&values), Some(Real::from(2)));
    assert_eq!(Real::sample_stddev(&values), Some(Real::one()));
    assert_eq!(Real::sample_stddev(&values[..1]), None);
}

#[test]
/// Check the 3-4-5 and 2-3-6-7 norm identities, plus hypot(x, 4)-x at x=3 and x=-3.
fn hypot_helpers_match_exact_pythagorean_values() {
    assert_eq!(
        Real::hypot2(&Real::from(3), &Real::from(4)).unwrap(),
        Real::from(5),
    );
    assert_eq!(
        Real::hypot3(&Real::from(2), &Real::from(3), &Real::from(6)).unwrap(),
        Real::from(7),
    );
    assert_eq!(
        Real::hypot_minus(&Real::from(3), &Real::from(4)).unwrap(),
        Real::from(2),
    );
    assert_eq!(
        Real::hypot_minus(&Real::from(-3), &Real::from(4)).unwrap(),
        Real::from(8),
    );
}

#[test]
/// Compare selected dot/linear/affine entry points with explicit integer expectations.
/// Check mismatched sum-products lengths return DimensionMismatch, ascending-coefficient polynomial evaluation
/// at two returns 17, the empty polynomial gives zero, and the rational polynomial gives 17/3.
/// Agreement between active/convenience variants does not independently prove their algorithms.
fn public_linear_algebra_helpers_match_expanded_arithmetic() {
    let a = [Real::from(1), Real::from(2), Real::from(3), Real::from(4)];
    let b = [Real::from(5), Real::from(6), Real::from(7), Real::from(8)];
    let dot3 = Real::from(38);
    let dot4 = Real::from(70);

    assert_eq!(Real::mul_add(&a[1], &b[1], &a[0]), Real::from(13));
    assert_eq!(Real::sum_products(&a, &b).unwrap(), dot4);
    assert_eq!(
        Real::sum_products(&a[..3], &b[..2]),
        Err(Problem::DimensionMismatch)
    );
    assert_eq!(
        Real::diff_of_products(&a[3], &b[2], &a[1], &b[0]),
        Real::from(18)
    );

    assert_eq!(
        Real::dot3_refs([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]]),
        dot3
    );
    assert_eq!(
        Real::active_dot3_refs([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]]),
        dot3
    );
    assert_eq!(
        Real::dot4_refs([&a[0], &a[1], &a[2], &a[3]], [&b[0], &b[1], &b[2], &b[3]]),
        dot4
    );
    assert_eq!(
        Real::active_dot4_refs([&a[0], &a[1], &a[2], &a[3]], [&b[0], &b[1], &b[2], &b[3]]),
        dot4
    );
    assert_eq!(
        Real::linear_combination3_refs([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]]),
        dot3
    );
    assert_eq!(
        Real::active_linear_combination3_refs([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]]),
        dot3
    );
    assert_eq!(
        Real::linear_combination4_refs([&a[0], &a[1], &a[2], &a[3]], [&b[0], &b[1], &b[2], &b[3]]),
        dot4
    );
    assert_eq!(
        Real::active_linear_combination4_refs(
            [&a[0], &a[1], &a[2], &a[3]],
            [&b[0], &b[1], &b[2], &b[3]]
        ),
        dot4
    );
    assert_eq!(
        Real::affine_combination3_refs(
            [&a[0], &a[1], &a[2]],
            [&b[0], &b[1], &b[2]],
            &Real::from(9)
        ),
        Real::from(47)
    );
    assert_eq!(
        Real::affine_combination4_refs(
            [&a[0], &a[1], &a[2], &a[3]],
            [&b[0], &b[1], &b[2], &b[3]],
            &Real::from(9)
        ),
        Real::from(79)
    );
    assert_eq!(Real::affine(&a[0], &a[1], &a[2]), Real::from(7));

    let coeffs = [Real::from(1), Real::from(2), Real::from(3)];
    assert_eq!(Real::eval_poly(&coeffs, &Real::from(2)), Real::from(17));
    assert_eq!(Real::eval_poly(&[], &Real::from(2)), Real::zero());
    assert_eq!(
        Real::eval_rational_poly(&coeffs, &[Real::from(1), Real::from(1)], &Real::from(2)).unwrap(),
        r(17, 3)
    );
}

#[test]
/// Require four signed-product-sum paths to yield 2*3-4*5=-14.
/// Integral fixtures meet the known-exact/shared-denominator preconditions; no heterogeneous denominator case is covered.
fn exact_product_sum_entry_points_agree() {
    let a = Real::from(2);
    let b = Real::from(3);
    let c = Real::from(4);
    let d = Real::from(5);
    let signs = [true, false];
    let terms = [[&a, &b], [&c, &d]];
    let expected = Real::from(-14);

    assert_eq!(
        Real::exact_rational_signed_product_sum(signs, terms),
        Some(expected.clone())
    );
    assert_eq!(
        Real::exact_rational_signed_product_sum_known_exact(signs, terms),
        expected
    );
    assert_eq!(
        Real::exact_rational_signed_product_sum_known_shared_denominator(signs, terms),
        expected
    );
    assert_eq!(Real::active_signed_product_sum(signs, terms), expected);
}

#[test]
/// Check selected rational/identity accessors, inversion, two-element sums and ordered min/max values.
/// Compare the lbeta alias with ln_beta for (2, 3); this is alias agreement, not an independent logarithmic oracle.
fn public_aliases_and_structural_accessors_are_consistent() {
    let third = r(1, 3);
    assert!(third.is_rational());
    assert!(third.prefer_fraction());
    assert_eq!(
        third.exact_rational_ref(),
        Some(&Rational::fraction(1, 3).unwrap())
    );
    assert_eq!(third.inverse_ref().unwrap(), Real::from(3));
    assert!(third.definitely_not_equal(&Real::one()));
    assert!(Real::one().definitely_one());
    assert_eq!(Real::zero().zero_or_one(), Some(false));
    assert_eq!(Real::one().zero_or_one(), Some(true));
    assert_eq!(Real::sum_owned([Real::one(), Real::from(2)]), Real::from(3));
    let values = [Real::one(), Real::from(2)];
    assert_eq!(Real::sum_refs(values.iter()), Real::from(3));
    assert_eq!(
        Real::from(1).min_until(&Real::from(2), Real::DEFAULT_COMPARISON_FLOOR),
        Some(&Real::from(1))
    );
    assert_eq!(
        Real::from(1).max_until(&Real::from(2), Real::DEFAULT_COMPARISON_FLOOR),
        Some(&Real::from(2))
    );
    assert_eq!(
        Real::lbeta(&Real::from(2), &Real::from(3)),
        Real::ln_beta(&Real::from(2), &Real::from(3))
    );
}

/// The alternating sine series gives 5/6 < sin(1) < 1. The same handle
/// must permit a complete retry, and cancellation must still win after
/// the retry has warmed the graph. Check each remainder operand separately.
#[test]
fn cancelled_integer_decisions_preserve_the_signal_and_allow_retry() {
    let stop = Arc::new(AtomicBool::new(true));
    let mut x = Real::one().sin();
    x.abort(stop.clone());
    for _ in 0..2 {
        for result in [
            x.floor_certified(),
            x.ceil_certified(),
            x.round_certified(),
            x.trunc_certified(),
        ] {
            assert_eq!(result, Err(Problem::Cancelled));
        }
        assert_eq!(x.fract_certified(), Err(Problem::Cancelled));
        assert_eq!(
            x.rem_euclid_certified(&Real::one()),
            Err(Problem::Cancelled)
        );
        assert_eq!(
            Real::one().rem_euclid_certified(&x),
            Err(Problem::Cancelled)
        );
        assert_eq!(
            x.rem_euclid_certified(&Real::zero()),
            Err(Problem::NotANumber)
        );

        stop.store(false, Ordering::Relaxed);
        assert_eq!(x.floor_certified(), Ok(BigInt::from(0)));
        assert_eq!(x.ceil_certified(), Ok(BigInt::from(1)));
        assert_eq!(x.round_certified(), Ok(BigInt::from(1)));
        assert_eq!(x.trunc_certified(), Ok(BigInt::from(0)));
        assert_eq!(x.fract_certified(), Ok(x.clone()));
        assert_eq!(x.rem_euclid_certified(&Real::one()), Ok(x.clone()));
        assert_eq!(Real::one().rem_euclid_certified(&x), Ok(Real::one() - &x));
        stop.store(true, Ordering::Relaxed);
    }

    let mut exact = r(-3, 2);
    exact.abort(stop);
    assert_eq!(exact.floor_certified(), Ok(BigInt::from(-2)));
    assert_eq!(exact.ceil_certified(), Ok(BigInt::from(-1)));
    assert_eq!(exact.trunc_certified(), Ok(BigInt::from(-1)));
    assert_eq!(exact.round_certified(), Ok(BigInt::from(-2)));
    assert_eq!(exact.fract_certified(), Ok(r(-1, 2)));
    assert_eq!(exact.rem_euclid_certified(&Real::one()), Ok(r(1, 2)));
}

/// Check the live controller before and after refinement. Exact rational
/// points remain readable while stopped. Every result lies strictly inside
/// the supplied integer bounds, including after clearing a warm stop.
fn check_signal(value: Real, stop: &Arc<AtomicBool>, lower: i32, upper: i32) {
    assert!(
        value
            .abort_signal()
            .is_some_and(|flag| Arc::ptr_eq(flag, stop))
    );
    for precision in [-64, -128, -32] {
        stop.store(true, Ordering::Relaxed);
        if let Some(point) = value.exact_rational() {
            assert_eq!(
                value.certified_rational_interval(precision),
                Some([point.clone(), point])
            );
        } else {
            assert!(value.certified_rational_interval(precision).is_none());
            assert!(value.cached_rational_interval(precision).is_none());
        }
        stop.store(false, Ordering::Relaxed);
        let [lo, hi] = value.certified_rational_interval(precision).unwrap();
        assert!(lo > Rational::from(lower) && lo <= hi && hi < Rational::from(upper));
    }
}

/// Exercise exp(k ln(3)) at k = 1, ±1/2, 3/2 and 1/3. The exact integer result must
/// carry the same controller into a subsequent nonrational exponential.
#[test]
fn logarithm_collapses_keep_the_exponential_signal() {
    let stop = Arc::new(AtomicBool::new(false));
    for (scale, lo, hi) in [
        (r(1, 1), 2, 4),
        (r(1, 2), 1, 2),
        (r(-1, 2), 0, 1),
        (r(3, 2), 5, 6),
        (r(1, 3), 1, 2),
    ] {
        let unit_scale = scale == Real::one();
        let mut input = scale * Real::from(3).ln().unwrap();
        input.abort(stop.clone());
        let result = input.clone().exp().unwrap();
        if unit_scale {
            assert_eq!(result.exact_rational(), Some(Rational::from(3)));
            check_signal(result.clone().exp().unwrap(), &stop, 20, 21);
            check_signal(input.expm1(), &stop, 1, 3);
        }
        check_signal(result, &stop, lo, hi);
    }
}

/// Check both bases through fractional powers, inverse certificates,
/// integer powers, half powers and ordinary nonintegral logarithms.
#[test]
fn binary_and_decimal_identities_keep_the_signal() {
    let stop = Arc::new(AtomicBool::new(false));
    for (power, log, base) in [
        (Real::exp2 as fn(Real) -> _, Real::log2 as fn(Real) -> _, 2),
        (Real::exp10, Real::log10, 10),
    ] {
        for mut exponent in [r(1, 3), r(1, 2), Real::one()] {
            let expected = exponent.exact_rational();
            exponent.abort(stop.clone());
            let value = power(exponent).unwrap();
            check_signal(value.clone(), &stop, 1, base + 1);
            let recovered = log(value).unwrap();
            assert_eq!(recovered.exact_rational(), expected);
            check_signal(recovered, &stop, 0, 2);
        }
        for mut invalid in [Real::zero(), Real::from(-1)] {
            invalid.abort(stop.clone());
            assert!(matches!(log(invalid), Err(Problem::NotANumber)));
        }
        let mut three = Real::from(3);
        three.abort(stop.clone());
        let value = log(three).unwrap();
        check_signal(value.clone(), &stop, 0, 2);
        let recovered = power(value).unwrap();
        assert_eq!(recovered.exact_rational(), Some(Rational::from(3)));
        #[cfg(feature = "serde")]
        {
            let json = recovered.to_json();
            let replay = Real::from_json(&json).unwrap();
            assert!(replay.abort_signal().is_none());
            assert_eq!(replay.exact_rational(), Some(Rational::from(3)));
            assert_eq!(replay.to_json(), json);
        }
        check_signal(recovered, &stop, 2, 4);
    }
}

/// Retain the signal at zero and for rational residuals on either side
/// of zero. Endpoint and out-of-domain errors still precede publication.
#[test]
fn residual_functions_keep_the_signal_and_domain_errors() {
    let stop = Arc::new(AtomicBool::new(false));
    for mut input in [Real::zero(), r(1, 2), r(-1, 2)] {
        input.abort(stop.clone());
        check_signal(input.clone().log1p().unwrap(), &stop, -1, 1);
        check_signal(input.clone().log1m().unwrap(), &stop, -1, 1);
        check_signal(input.clone().expm1(), &stop, -1, 1);
        check_signal(input.exp().unwrap(), &stop, 0, 2);
    }
    for mut input in [Real::one(), Real::from(2)] {
        input.abort(stop.clone());
        assert!(matches!(input.clone().ln_1m(), Err(Problem::NotANumber)));
        assert!(matches!((-input).ln_1p(), Err(Problem::NotANumber)));
    }
}

/// Generic positive and negative inputs still need domain decisions.
/// With 0.4 < π − e < 0.5, the natural, binary and decimal logarithms
/// are negative, and both residual logarithms are defined. Exercise
/// rejected domains separately from the live flag on successful values.
#[test]
fn deferred_logarithms_and_exponentials_keep_the_signal() {
    let mut x = Real::pi() - Real::e();
    let stop = Arc::new(AtomicBool::new(false));
    x.abort(stop.clone());
    // Query log2 before ln can cache a positive sign on the shared argument.
    check_signal(x.clone().log2().unwrap(), &stop, -2, -1);
    check_signal(x.clone().ln().unwrap(), &stop, -1, 0);
    check_signal(x.clone().log10().unwrap(), &stop, -1, 0);
    check_signal(x.clone().ln_1p().unwrap(), &stop, 0, 1);
    check_signal(x.clone().ln_1m().unwrap(), &stop, -1, 0);
    check_signal(x.clone().exp().unwrap(), &stop, 1, 2);
    check_signal(x.clone().expm1(), &stop, 0, 1);
    check_signal(x.clone().exp2().unwrap(), &stop, 1, 2);
    check_signal(x.exp10().unwrap(), &stop, 2, 4);
    for mut invalid in [Real::e() - Real::pi(), -Real::pi()] {
        invalid.abort(stop.clone());
        assert!(matches!(invalid.clone().log2(), Err(Problem::NotANumber)));
        assert!(matches!(invalid.clone().log10(), Err(Problem::NotANumber)));
        assert!(matches!(invalid.ln(), Err(Problem::NotANumber)));
    }
    assert!(matches!((-Real::pi()).ln_1p(), Err(Problem::NotANumber)));
    assert!(matches!(Real::pi().ln_1m(), Err(Problem::NotANumber)));
}

/// The exact and generic constructors must keep the same dispatch paths
/// when the argument carries a flag. Set up all inputs before recording.
#[cfg(feature = "dispatch-trace")]
#[test]
fn signal_preserves_exponential_and_logarithm_dispatch() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let stop = Arc::new(AtomicBool::new(false));
    let mut third = r(1, 3);
    let mut logarithm = Real::from(3).ln().unwrap();
    let mut zero = Real::zero();
    for value in [&mut third, &mut logarithm, &mut zero] {
        value.abort(stop.clone());
    }
    reset();
    with_recording(|| {
        zero.clone().exp().unwrap();
        third.clone().exp().unwrap();
        logarithm.clone().exp().unwrap();
        third.clone().exp2().unwrap().log2().unwrap();
        third.clone().exp10().unwrap().log10().unwrap();
        third.clone().ln_1p().unwrap();
        third.clone().ln_1m().unwrap();
        logarithm.expm1();
        zero.expm1();
        third.expm1();
    });
    let trace = take_trace();
    for (op, paths) in [
        (
            "exp",
            &[
                "exact-zero-one",
                "rational-exp-special-form",
                "integer-log-collapse",
            ][..],
        ),
        ("exp2", &["rational-power-certificate"]),
        ("exp10", &["rational-power-certificate"]),
        ("log2", &["rational-power-inverse"]),
        ("log10", &["rational-power-inverse"]),
        ("ln_1p", &["exact-rational-computable"]),
        ("ln_1m", &["exact-rational-computable"]),
        (
            "expm1",
            &["exact-zero", "exact-ln-term", "generic-computable"],
        ),
    ] {
        assert_eq!(
            trace.operation_count("real", op),
            paths.len() as u64,
            "{op}"
        );
        for path in paths {
            assert_eq!(trace.path_count("real", op, path), 1, "{op} {path}");
        }
    }
}

/// Exact integer quotients used in periodic reduction can borrow a
/// published signed slot. Outside the pool, retain every magnitude bit
/// including both neighbors of the unsigned word limit.
#[test]
fn integer_payloads_preserve_sign_and_width() {
    use hyperreal::TransientArithmetic;
    for n in -64..=64 {
        let pooled = Rational::new(n);
        let build = || Real::integer(BigInt::from(n));
        for value in [build(), TransientArithmetic::ReuseOnly.run(build)] {
            let actual = value.exact_rational_ref().unwrap();
            assert_eq!(actual, &pooled);
            assert_eq!(actual.storage_identity(), pooled.storage_identity());
        }
    }
    for n in [
        BigInt::from(65),
        BigInt::from(u128::MAX),
        BigInt::from(1) << 128_usize,
        (BigInt::from(1) << 521_usize) + 3_u8,
    ] {
        for signed in [-&n, n] {
            let value = Real::integer(signed.clone());
            assert_eq!(
                value.exact_rational_ref().unwrap().to_big_integer(),
                Some(signed)
            );
        }
    }
}

/// Truncation divides unsigned magnitudes. Only a noninteger needs
/// the one-step correction toward the requested infinity. A reduced
/// denominator decides that correction without a second remainder.
#[test]
fn signed_integer_rounding_uses_one_quotient() {
    let check = || {
        for (n, floor, trunc, ceil) in [
            (-10, -3, -2, -2),
            (-8, -2, -2, -2),
            (-1, -1, 0, 0),
            (0, 0, 0, 0),
            (1, 0, 0, 1),
            (8, 2, 2, 2),
            (10, 2, 2, 3),
        ] {
            let x = r(n, 4);
            assert_eq!(x.floor_certified().unwrap(), BigInt::from(floor));
            assert_eq!(x.trunc_certified().unwrap(), BigInt::from(trunc));
            assert_eq!(x.ceil_certified().unwrap(), BigInt::from(ceil));
        }
    };
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace as trace;
        trace::reset();
        trace::with_recording(check);
        let events = trace::take_trace();
        for path in [
            "floor-exact-rational",
            "trunc-exact-rational",
            "ceil-exact-rational",
        ] {
            assert_eq!(events.path_count("real", "integer-rounding", path), 7);
        }
        assert_eq!(
            events.operation_count("rational_algorithm", "exact-fractional-remainder"),
            0
        );
    }
    #[cfg(not(feature = "dispatch-trace"))]
    check();
    for (n, expected) in [(10, 2), (-10, 2), (9, 1), (-9, 3)] {
        assert_eq!(
            Real::from(n).rem_euclid_certified(&Real::from(4)).unwrap(),
            Real::from(expected)
        );
    }
}
