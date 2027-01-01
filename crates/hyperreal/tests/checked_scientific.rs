//! Scientific and binary32 and binary64 rounding tests with exact literals. Scientific
//! output also has independent MPFR brackets.
//!
//! The finite corpus separates rounding correctness, presentation case, unresolved
//! zero, ambiguous rounding, resource rejection and abort/retry. MPFR oracle
//! endpoints must round to one common string before that string is an expectation.

/// Thread-exit cleanup for the independent Rug/MPFR oracle workers.
#[path = "support/mpfr.rs"]
mod mpfr;

use hyperreal::{Problem, Real, ScientificCase};
use rug::float::Round;
use rug::{Float, Rational as Mpq};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

/// Parse exact rational/scientific fixture text; invalid fixture syntax panics.
fn scalar(text: &str) -> Real {
    text.parse().unwrap()
}

/// Retain sin(e)^2 + cos(e)^2 - 1 as the unresolved mathematical-zero witness.
fn unresolved_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    &sine * &sine + &cosine * &cosine - Real::one()
}

/// Preserve the original cancellation chain through add/subtract one and hypot2 with zero.
/// Keeping this larger regression complements the directly minimized zero identity.
fn original_hypot() -> Real {
    let delta = (Real::one() + unresolved_zero()) - Real::one();
    Real::hypot2(&delta, &Real::zero()).unwrap()
}

/// Render a finite MPFR endpoint using places+1 significant decimal digits, nearest rounding.
/// Convert MPFR exponent placement to one leading digit and the requested e/E marker;
/// normalize either signed zero to unsigned exponent zero. Callers provide small place
/// counts and finite values; nonzero exponents and digit slicing rely on those preconditions.
/// This helper formats one endpoint; callers establish an exact expectation by agreement of both bounds.
fn mpfr_text(value: &Float, places: usize, case: ScientificCase) -> String {
    let (negative, digits, exponent) =
        value.to_sign_string_exp_round(10, Some(places + 1), Round::Nearest);
    let (digits, exponent) = if value.is_zero() {
        ("0".repeat(places + 1), 0)
    } else {
        (digits, exponent.unwrap() - 1)
    };
    let sign = if negative && !value.is_zero() {
        "-"
    } else {
        ""
    };
    let fraction = if places == 0 {
        String::new()
    } else {
        format!(".{}", &digits[1..])
    };
    let marker = match case {
        ScientificCase::Lower => 'e',
        ScientificCase::Upper => 'E',
    };
    format!("{sign}{}{fraction}{marker}{exponent}", &digits[..1])
}

#[test]
/// Check nine exact rational fixtures in both exponent cases, including unsigned exact zero
/// and scales beyond primitive-float range, without requiring negative refinement precision.
fn rational_outputs_preserve_sign_precision_scale_and_case() {
    for (input, places, expected) in [
        ("0", 6, "0.000000e0"),
        ("-0", 0, "0e0"),
        ("7/8", 6, "8.750000e-1"),
        ("-7/8", 6, "-8.750000e-1"),
        ("100", 3, "1.000e2"),
        ("0.001", 3, "1.000e-3"),
        ("1e400", 6, "1.000000e400"),
        ("-1e-400", 6, "-1.000000e-400"),
        ("1e-400", 0, "1e-400"),
    ] {
        let value = scalar(input);
        assert_eq!(
            value.try_scientific(places, 0, ScientificCase::Lower),
            Ok(expected.into())
        );
        assert_eq!(
            value.try_scientific(places, 0, ScientificCase::Upper),
            Ok(expected.replace('e', "E"))
        );
    }
}

#[test]
/// Check nine exact halfway fixtures with both signs against literal nearest-even outputs.
/// Include carries across decimal decades and zero fractional places.
fn exact_halfway_values_round_to_even_including_decade_carries() {
    for (input, places, expected) in [
        ("2.5", 0, "2e0"),
        ("3.5", 0, "4e0"),
        ("9.5", 0, "1e1"),
        ("998.5", 2, "9.98e2"),
        ("999.5", 2, "1.00e3"),
        ("99.95", 2, "1.00e2"),
        ("0.009995", 2, "1.00e-2"),
        ("1.234565", 5, "1.23456e0"),
        ("1.234575", 5, "1.23458e0"),
    ] {
        for negative in [false, true] {
            let prefix = if negative { "-" } else { "" };
            let value = scalar(&format!("{prefix}{input}"));
            assert_eq!(
                value.try_scientific(places, -128, ScientificCase::Lower),
                Ok(format!("{prefix}{expected}"))
            );
        }
    }
}

#[test]
/// Check 576 numerator/denominator pairs at four place counts in both cases (4,608 outputs).
/// Construct 256-bit downward/upward MPFR bounds directly from each exact rational;
/// require their rounded strings to agree before comparing Hyperreal. Pairs include
/// repeated zero values; this is a finite oracle corpus, not a universal rounding proof.
fn generated_exact_rationals_match_directed_mpfr_reference_brackets() {
    mpfr::cleanup_on_thread_exit();
    for denominator in [3_i64, 7, 11, 13, 17, 19, 23, 31, 97] {
        for index in -32_i64..32 {
            let numerator = index * 7919;
            let exact = Mpq::from((numerator, denominator));
            let (lower, _) = Float::with_val_round(256, &exact, Round::Down);
            let (upper, _) = Float::with_val_round(256, &exact, Round::Up);
            let value = scalar(&format!("{numerator}/{denominator}"));
            for places in [0, 1, 6, 20] {
                for case in [ScientificCase::Lower, ScientificCase::Upper] {
                    let expected = mpfr_text(&lower, places, case);
                    assert_eq!(
                        expected,
                        mpfr_text(&upper, places, case),
                        "reference rounding must be certified by both bounds"
                    );
                    assert_eq!(
                        value.try_scientific(places, 0, case),
                        Ok(expected),
                        "{numerator}/{denominator}, {places}, {case:?}"
                    );
                }
            }
        }
    }
}

#[test]
/// Bracket pi and positive sqrt(2) independently with directed 256-bit MPFR operations.
/// Require endpoint-string agreement at four place counts through fifty digits and
/// both cases, then compare the checked Hyperreal output at refinement floor -512.
fn pi_and_square_root_match_directed_mpfr_reference_brackets() {
    mpfr::cleanup_on_thread_exit();
    let pi = Real::pi();
    let root = Real::from(2).sqrt().unwrap();
    let (pi_lower, _) = Float::with_val_round(256, rug::float::Constant::Pi, Round::Down);
    let (pi_upper, _) = Float::with_val_round(256, rug::float::Constant::Pi, Round::Up);
    let mut root_lower = Float::with_val(256, 2);
    let mut root_upper = root_lower.clone();
    root_lower.sqrt_round(Round::Down);
    root_upper.sqrt_round(Round::Up);
    for (value, lower, upper) in [(pi, pi_lower, pi_upper), (root, root_lower, root_upper)] {
        for places in [0, 6, 20, 50] {
            for case in [ScientificCase::Lower, ScientificCase::Upper] {
                let expected = mpfr_text(&lower, places, case);
                assert_eq!(expected, mpfr_text(&upper, places, case));
                assert_eq!(value.try_scientific(places, -512, case), Ok(expected));
            }
        }
    }
}

#[test]
/// Check pi scaled by 10^400 and signed 10^-400 against six-place scientific strings.
/// The retained exact scale must survive beyond primitive-float overflow and underflow.
fn rational_scale_is_preserved_outside_primitive_float_range() {
    for (scale, expected) in [
        ("1e400", "3.141593e400"),
        ("1e-400", "3.141593e-400"),
        ("-1e-400", "-3.141593e-400"),
    ] {
        let value = Real::pi() * scalar(scale);
        assert_eq!(
            value.try_scientific(6, -128, ScientificCase::Lower),
            Ok(expected.into())
        );
    }
}

#[test]
/// Require UnknownZero for three cancellation forms at four floors and both cases.
/// After a successful finer interval query, repeat through a clone; cached evidence
/// must not turn an unresolved coarse formatting search into numeric zero.
fn original_unresolved_zero_forms_return_typed_failure() {
    for value in [
        unresolved_zero(),
        (Real::one() + unresolved_zero()) - Real::one(),
        original_hypot(),
    ] {
        for floor in [-64, -128, -256, -512] {
            for case in [ScientificCase::Lower, ScientificCase::Upper] {
                assert_eq!(
                    value.try_scientific(6, floor, case),
                    Err(Problem::UnknownZero)
                );
                assert!(value.certified_rational_interval(-512).is_some());
                assert_eq!(
                    value.clone().try_scientific(6, floor, case),
                    Err(Problem::UnknownZero)
                );
            }
        }
    }
}

#[test]
/// Offset unresolved zero by signed 10^-40: coarse search stays UnknownZero while finer search succeeds.
/// After a still-finer enclosure, repeat the coarse failure and fine uppercase clone success.
fn tiny_unresolved_nonzero_values_need_sufficient_enclosure_precision() {
    for (offset, expected) in [("1e-40", "1.000000e-40"), ("-1e-40", "-1.000000e-40")] {
        let value = unresolved_zero() + scalar(offset);
        assert_eq!(
            value.try_scientific(6, -64, ScientificCase::Lower),
            Err(Problem::UnknownZero)
        );
        assert_eq!(
            value.try_scientific(6, -256, ScientificCase::Lower),
            Ok(expected.into())
        );
        assert!(value.certified_rational_interval(-512).is_some());
        assert_eq!(
            value.try_scientific(6, -64, ScientificCase::Lower),
            Err(Problem::UnknownZero)
        );
        assert_eq!(
            value.clone().try_scientific(6, -256, ScientificCase::Upper),
            Ok(expected.replace('e', "E"))
        );
    }
}

#[test]
/// At a nonzero halfway boundary, require Exhausted for the unresolved expression
/// but exact ties-to-even output for the direct rational with the same mathematical value.
fn ambiguous_rounding_is_distinct_from_unresolved_zero() {
    let value = unresolved_zero() + scalar("1.234565");
    assert_eq!(
        value.try_scientific(5, -256, ScientificCase::Lower),
        Err(Problem::Exhausted)
    );
    assert_eq!(
        scalar("1.234565").try_scientific(5, -256, ScientificCase::Lower),
        Ok("1.23456e0".into())
    );
}

#[test]
/// Toggle one attached flag through abort, clear/succeed, abort and clear/succeed again.
/// Require absent enclosures and explicit cancellation even after warming.
/// Exercise sequential retry without imposing a cancellation latency bound.
fn final_value_abort_is_honored_after_warming_and_clearing() {
    let flag = Arc::new(AtomicBool::new(true));
    let mut value = unresolved_zero() + scalar("1e-40");
    value.abort(flag.clone());
    assert!(value.certified_rational_interval(-256).is_none());
    assert_eq!(
        value.try_scientific(6, -256, ScientificCase::Lower),
        Err(Problem::Cancelled)
    );
    assert!(value.certified_rational_interval(-256).is_none());
    flag.store(false, Ordering::Relaxed);
    assert_eq!(
        value.try_scientific(6, -256, ScientificCase::Lower),
        Ok("1.000000e-40".into())
    );
    flag.store(true, Ordering::Relaxed);
    assert!(value.certified_rational_interval(-256).is_none());
    assert_eq!(
        value.try_scientific(6, -256, ScientificCase::Lower),
        Err(Problem::Cancelled)
    );
    flag.store(false, Ordering::Relaxed);
    assert_eq!(
        value.try_scientific(6, -256, ScientificCase::Upper),
        Ok("1.000000E-40".into())
    );
}

#[test]
/// Require successful direct formatting of zero and 1/8 despite an asserted abort flag.
/// Compare the exact lower- and uppercase strings while the flag remains asserted.
fn direct_rational_output_does_not_require_numeric_refinement() {
    let flag = Arc::new(AtomicBool::new(true));
    for (input, expected) in [("0", "0.000000e0"), ("1/8", "1.250000e-1")] {
        let mut value = scalar(input);
        value.abort(flag.clone());
        assert_eq!(
            value.try_scientific(6, 0, ScientificCase::Lower),
            Ok(expected.into())
        );
        assert_eq!(
            value.try_scientific(6, 0, ScientificCase::Upper),
            Ok(expected.replace('e', "E"))
        );
    }
}

#[test]
/// Check positive floors, usize::MAX/excessive places, i32::MIN refinement and an oversized rational.
/// The last fixture already allocates a 4,000,001-bit numerator before the formatter
/// rejects it; typed outcomes do not establish a total allocation or runtime bound.
fn invalid_or_excessive_requests_fail_before_formatting() {
    let value = Real::one();
    assert_eq!(
        value.try_scientific(6, 1, ScientificCase::Lower),
        Err(Problem::OutOfRange)
    );
    assert_eq!(
        value.try_scientific(usize::MAX, -128, ScientificCase::Lower),
        Err(Problem::Exhausted)
    );
    assert_eq!(
        value.try_scientific(1_000_001, -128, ScientificCase::Lower),
        Err(Problem::Exhausted)
    );
    assert_eq!(
        value.try_scientific(6, i32::MIN, ScientificCase::Lower),
        Err(Problem::Exhausted)
    );
    let huge = Real::new(hyperreal::Rational::from_bigint(
        num::BigInt::from(1_u8) << 4_000_000_usize,
    ));
    assert_eq!(
        huge.try_scientific(6, 0, ScientificCase::Lower),
        Err(Problem::Exhausted)
    );
}

#[test]
/// Contrast zero-looking fixed output for the original hypot witness and -10^-400
/// with checked scientific output retaining the latter nonzero scale and negative sign.
fn existing_fixed_decimal_view_remains_separate() {
    assert_eq!(
        format!("{:.6}", original_hypot().fixed_decimal()),
        "0.000000"
    );
    let tiny = scalar("-1e-400");
    assert_eq!(format!("{:.6}", tiny.fixed_decimal()), "-0.000000");
    assert_eq!(
        tiny.try_scientific(6, -128, ScientificCase::Lower),
        Ok("-1.000000e-400".into())
    );
}

/// The standard Real formatters carry an attached stop through rational-scale
/// folding. An interrupted read on a clone must leave a clean retry available.
#[test]
fn native_scientific_stop_survives_folding_and_retry() {
    let mut value = Real::pi() * scalar("-1/2");
    let stop = Arc::new(AtomicBool::new(true));
    value.abort(stop.clone());
    assert_eq!(format!("{value:+.3E}"), "[Exhausted]");
    assert_eq!(format!("{:.3e}", value.clone()), "[Exhausted]");
    assert_eq!(
        value.try_scientific(3, -128, ScientificCase::Lower),
        Err(Problem::Cancelled)
    );
    stop.store(false, Ordering::Relaxed);
    assert_eq!(format!("{value:.3E}"), "-1.571E0");
    assert_eq!(format!("{value:.3e}"), "-1.571e0");
}

/// Resolve even ties on both sides of an odd significand, including
/// underflow, and separate the finite maximum from overflow.
#[test]
fn checked_binary64_endpoints() {
    let unit = Real::from(1_u64 << 53);
    for (add, bits) in [(1, 0), (3, 2)] {
        let midpoint = ((&unit + Real::from(add)) / unit.clone()).unwrap();
        let expected = f64::from_bits(1.0_f64.to_bits() + bits);
        assert_eq!(midpoint.to_f64_rounded(0), Ok(expected));
        assert_eq!((-midpoint).to_f64_rounded(0), Ok(-expected));
    }
    let half = (Real::try_from(f64::from_bits(1)).unwrap() / Real::from(2)).unwrap();
    assert_eq!(half.to_f64_rounded(0).unwrap().to_bits(), 0);
    assert_eq!(
        (-half.clone()).to_f64_rounded(0).unwrap().to_bits(),
        1 << 63
    );
    assert_eq!(
        (half * Real::from(3)).to_f64_rounded(0),
        Ok(f64::from_bits(2))
    );
    let max = Real::try_from(f64::MAX).unwrap();
    assert_eq!(max.to_f64_rounded(0), Ok(f64::MAX));
    assert_eq!(
        (max * Real::from(2)).to_f64_rounded(0),
        Err(Problem::OutOfRange)
    );
    assert_eq!(Real::zero().to_f64_rounded(1), Err(Problem::OutOfRange));
    assert_eq!(
        Real::one().to_f64_rounded(i32::MIN),
        Err(Problem::Exhausted)
    );
}

/// Neither a warm approximation nor a previous successful proof bypasses
/// a caller's floor or cancellation. A wider retry can resolve a close tie.
#[test]
fn checked_binary64_refinement() {
    assert_eq!(
        unresolved_zero().to_f64_rounded(-256),
        Err(Problem::UnknownZero)
    );
    assert_eq!(Real::pi().to_f64_rounded(-128), Ok(std::f64::consts::PI));
    let flag = Arc::new(AtomicBool::new(false));
    let mut value =
        unresolved_zero() + scalar("1.000000000000000111022302462515654042363166809082031251");
    value.abort(flag.clone());
    assert!(value.to_f64_lossy().is_some_and(f64::is_finite));
    assert_eq!(value.to_f64_rounded(-80), Err(Problem::Exhausted));
    assert_eq!(value.to_f64_rounded(-256), Ok(1.0_f64.next_up()));
    flag.store(true, Ordering::Relaxed);
    assert_eq!(value.to_f64_rounded(-256), Err(Problem::Cancelled));
    flag.store(false, Ordering::Relaxed);
    assert_eq!(value.to_f64_rounded(-256), Ok(1.0_f64.next_up()));
}

/// Powers and an exponential divided by pi can round to zero before
/// rescaling. Bound each positive factor with directed MPFR operations.
/// Division takes the opposite bound on pi. The binary shift is exact.
#[test]
fn scaled_power_and_pi_products_keep_both_display_widths() {
    mpfr::cleanup_on_thread_exit();
    let bounds = |round, opposite| {
        let mut binary = Float::with_val_round(256, Mpq::from((-3226, 3)), round).0;
        binary.exp2_round(round);
        let mut decimal = Float::with_val_round(256, Mpq::from((-973, 3)), round).0;
        decimal.exp10_round(round);
        let mut exp = Float::with_val(256, -746);
        exp.exp_round(round);
        let pi = Float::with_val_round(256, rug::float::Constant::Pi, round).0;
        let divisor = Float::with_val_round(256, rug::float::Constant::Pi, opposite).0;
        [
            binary,
            decimal,
            Float::with_val_round(256, &exp * &pi, round).0,
            Float::with_val_round(256, &exp / &divisor, round).0,
        ]
        .map(|mut x| {
            x <<= 1023;
            (x.to_f32(), x.to_f64())
        })
    };
    let expected = bounds(Round::Down, Round::Up);
    assert_eq!(expected, bounds(Round::Up, Round::Down));
    let exp = Real::from(-746).exp().unwrap();
    let factors = [
        scalar("-3226/3").exp2().unwrap(),
        scalar("-973/3").exp10().unwrap(),
        Real::pi() * &exp,
        Real::pi().inverse().unwrap() * exp,
    ];
    for (factor, (narrow, wide)) in factors.into_iter().zip(expected) {
        assert!(narrow.is_normal());
        let x = Real::from(2).powi_i64(1023).unwrap() * factor;
        for (value, sign) in [(x.clone(), 1.0), (-x, -1.0)] {
            assert_eq!(value.to_f64_lossy(), Some(sign * wide));
            assert_eq!(value.to_f32_lossy(), Some(sign as f32 * narrow));
            assert_eq!(value.to_f64_rounded(-2048), Ok(sign * wide));
        }
    }
}

/// An exact displacement beyond the former 64 guard bits distinguishes
/// either side of the midpoint. Narrowing the rounded binary64 midpoint
/// would also lose the displacement at binary32. Check both cache orders.
#[test]
fn binary_rounding_resolves_remote_bits_in_both_widths() {
    let power = |n| Real::from(2).powi_i64(n).unwrap();
    let step = power(-220);
    for sign in [1, -1] {
        for (offset, up) in [
            (-step.clone(), false),
            (Real::zero(), false),
            (step.clone(), true),
        ] {
            let small = (Real::one() + power(-24) + &offset) * Real::from(sign);
            let large = (Real::one() + power(-53) + offset) * Real::from(sign);
            let narrow = f32::from_bits(1_f32.to_bits() + u32::from(up)) * sign as f32;
            let wide = f64::from_bits(1_f64.to_bits() + u64::from(up)) * f64::from(sign);
            assert_eq!(small.to_f64_lossy().unwrap() as f32, sign as f32);
            assert_eq!(small.to_f32_rounded(0), Ok(narrow));
            assert_eq!(small.to_f32_lossy(), Some(narrow));
            assert_eq!(large.to_f32_lossy(), Some(sign as f32));
            assert_eq!(large.to_f64_rounded(0), Ok(wide));
            assert_eq!(large.to_f64_lossy(), Some(wide));
        }
    }
}

/// Exercise the signed underflow midpoint, carry to the least normal,
/// and overflow at the exact midpoint beyond the largest finite binary32.
#[test]
fn checked_binary32_endpoints() {
    let half = Real::from(2).powi_i64(-150).unwrap();
    let limit = Real::try_from(f32::MAX).unwrap() + Real::from(2).powi_i64(103).unwrap();
    for sign in [-1, 1] {
        let signed = |x: &Real| x * Real::from(sign);
        let s = sign as f32;
        assert_eq!(
            signed(&half).to_f32_rounded(0).unwrap().to_bits(),
            (s * 0.0).to_bits()
        );
        assert_eq!(
            (signed(&half) * Real::from(3)).to_f32_rounded(0),
            Ok(s * f32::from_bits(2))
        );
        let edge = Real::try_from(f32::MIN_POSITIVE).unwrap() - &half;
        assert_eq!(signed(&edge).to_f32_rounded(0), Ok(s * f32::MIN_POSITIVE));
        assert_eq!(
            signed(&(&limit - Real::one())).to_f32_rounded(0),
            Ok(s * f32::MAX)
        );
        assert_eq!(signed(&limit).to_f32_rounded(0), Err(Problem::OutOfRange));
    }
}

/// The numerical search distinguishes an unresolved sign, an undecided
/// rounding transition and a stopped value. Warm caches certify none of them.
#[test]
fn checked_binary32_refinement_and_projection_stops() {
    assert_eq!(
        unresolved_zero().to_f32_rounded(-256),
        Err(Problem::UnknownZero)
    );
    let close = unresolved_zero() + scalar("1.00000005960464477539062500000000000000001");
    assert_eq!(close.to_f32_rounded(-64), Err(Problem::Exhausted));
    assert_eq!(close.to_f32_rounded(-256), Ok(1_f32.next_up()));
    let flag = Arc::new(AtomicBool::new(false));
    for n in [-9, 9] {
        let mut value = Real::from(n).sin();
        value.abort(flag.clone());
        let wide = value.to_f64_rounded(-256).unwrap();
        let narrow = value.to_f32_rounded(-128).unwrap();
        assert_ne!(wide, 0.0);
        assert_ne!(narrow, 0.0);
        assert_eq!(value.to_f64_lossy(), Some(wide));
        assert_eq!(value.to_f32_lossy(), Some(narrow));
        flag.store(true, Ordering::Relaxed);
        assert_eq!(value.to_f32_rounded(1), Err(Problem::OutOfRange));
        assert_eq!(value.to_f32_rounded(i32::MIN), Err(Problem::Exhausted));
        assert_eq!(value.to_f32_rounded(-128), Err(Problem::Cancelled));
        assert_eq!(value.to_f64_rounded(-256), Err(Problem::Cancelled));
        assert_eq!(value.to_f64_lossy(), None);
        assert_eq!(value.to_f32_lossy(), None);
        flag.store(false, Ordering::Relaxed);
        assert_eq!(value.to_f32_rounded(-128), Ok(narrow));
        assert_eq!(value.to_f64_rounded(-256), Ok(wide));
    }
    let mut quarter = scalar("1/4");
    quarter.abort(Arc::new(AtomicBool::new(true)));
    assert_eq!(quarter.to_f32_rounded(0), Ok(0.25));
}

/// Quantile seed projection must preserve rational direct admission and
/// the exact half shortcut. The upper half uses the retained complement.
#[cfg(feature = "dispatch-trace")]
#[test]
fn quantile_seed_routes_keep_their_dispatch_counts() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for (input, half) in [("1/4", false), ("1/2", true), ("3/4", false)] {
        let p = scalar(input);
        reset();
        let value = with_recording(|| p.qnorm().unwrap());
        let trace = take_trace();
        assert_eq!(
            trace.path_count("real", "qnorm", "exact-half-zero"),
            u64::from(half)
        );
        for path in [
            "exact-rational-safe-subwindow",
            "normal-quantile-computable",
        ] {
            assert_eq!(trace.path_count("real", "qnorm", path), u64::from(!half));
        }
        assert_eq!(
            trace.operation_count("real", "qnorm"),
            if half { 1 } else { 2 }
        );
        assert_eq!(
            value.to_f64_rounded(-128).unwrap().is_sign_negative(),
            input == "1/4"
        );
    }
}

/// Directed MPFR parses and exponentials straddle the exact value.
/// Both bounds must pick the same nearest binary32 result, including
/// at underflow and overflow. Exercise both orders and a warmed clone.
#[test]
fn symbolic_narrowing_ignores_host_exponential_roundoff() {
    mpfr::cleanup_on_thread_exit();
    for (input, bits) in [
        ("69.31471811559917394075", 0x7180_0000),
        ("76.24618992119862703494", 0x7680_0001),
        ("49.90659705992070527707", 0x6380_0000),
        ("-83.17766160758879413104", 0x0380_0000),
        ("-103.97207708399179641259", 0),
        ("88.72283908187067677363", f32::INFINITY.to_bits()),
    ] {
        for round in [Round::Down, Round::Up] {
            let mut bound = Float::with_val_round(256, Float::parse(input).unwrap(), round).0;
            bound.exp_round(round);
            assert_eq!(
                bound.to_f32_round(Round::Nearest).to_bits(),
                bits,
                "{input}"
            );
        }
        for sign in [1, -1] {
            let make = || Real::from(sign) * scalar(input).exp().unwrap();
            let result = f32::from_bits(bits) * sign as f32;
            let expected = result.is_finite().then_some(result.to_bits());
            let check = |x: &Real| {
                assert_eq!(
                    x.to_f32_lossy().map(f32::to_bits),
                    expected,
                    "{input} * {sign}"
                );
            };
            assert_eq!(
                make().to_f32_rounded(-512).map(f32::to_bits),
                expected.ok_or(Problem::OutOfRange)
            );
            let x = make();
            check(&x);
            let wide = x.to_f64_lossy().unwrap();
            check(&x);
            assert_eq!(x.to_f64_lossy(), Some(wide));
            let y = make();
            assert_eq!(y.to_f64_lossy(), Some(wide));
            check(&y);
            check(&y.clone());
        }
    }
}

/// A quarter of a least subnormal below twice the smallest normal
/// rounds up. For these positive arguments x, x³/6 bounds the sine
/// deficit by much less than the remaining quarter. Use odd symmetry
/// and prime the node with a fine sample before requesting display bits.
#[test]
fn symbolic_narrowing_carries_past_the_first_normal_binade() {
    let power = |n| Real::from(2).powi_i64(n).unwrap();
    for sign in [1, -1] {
        let make =
            |n, bits: i64| (Real::from(sign) * power(n) * (Real::one() - power(-bits))).sin();
        let x = make(-125, 26);
        let narrow = sign as f32 * 2.0 * f32::MIN_POSITIVE;
        assert_eq!(x.to_f32_rounded(-256), Ok(narrow));
        assert_eq!(x.to_f32_lossy(), Some(narrow));
        let y = make(-1021, 55);
        let wide = f64::from(sign) * 2.0 * f64::MIN_POSITIVE;
        assert_eq!(y.to_f64_rounded(-1536), Ok(wide));
        assert_eq!(y.to_f64_lossy(), Some(wide));
    }
}

/// The scaled negative sine has known sign and magnitude below
/// one quarter of a least subnormal, even if the MSD search stops.
#[test]
fn symbolic_narrowing_preserves_known_underflow_signs() {
    for sign in [1, -1] {
        let x = Real::from(sign).sin() * Real::from(2).powi_i64(-1076).unwrap();
        let zero = f64::from(sign) * 0.0;
        assert_eq!(x.to_f64_lossy().unwrap().to_bits(), zero.to_bits());
        assert_eq!(x.to_f32_lossy().unwrap().to_bits(), (zero as f32).to_bits());
        assert_eq!(x.to_f64_rounded(-1536).unwrap().to_bits(), zero.to_bits());
    }
}

/// Check the rational scale and its sign when filtering a warmed pi.
/// The consecutive dyadics straddle (1 + 2^-24)/pi, where outward
/// binary64 products can overlap the binary32 rounding boundary.
#[test]
fn symbolic_narrowing_checks_both_scaled_interval_endpoints() {
    mpfr::cleanup_on_thread_exit();
    for (n, shift, expected) in [
        (13_i64, 0, 0x4223_5ce2),
        (1_433_540_370_251_324, 52, 0x3f80_0000),
        (1_433_540_370_251_325, 52, 0x3f80_0001),
    ] {
        for round in [Round::Down, Round::Up] {
            let pi = Float::with_val_round(256, rug::float::Constant::Pi, round).0;
            let mut product = Float::with_val_round(256, &pi * n, round).0;
            product >>= shift;
            assert_eq!(product.to_f32_round(Round::Nearest).to_bits(), expected);
        }
        for sign in [1, -1] {
            let scale = Real::from(n * sign) * Real::from(2).powi_i64(-i64::from(shift)).unwrap();
            let flag = Arc::new(AtomicBool::new(false));
            let mut value = scale * Real::pi();
            value.abort(flag.clone());
            let target = f32::from_bits(expected) * sign as f32;
            let wide = value.to_f64_lossy().unwrap();
            assert_eq!(value.to_f32_lossy(), Some(target));
            assert_eq!(value.to_f64_lossy(), Some(wide));
            assert_eq!(value.to_f32_rounded(-128), Ok(target));
            flag.store(true, Ordering::Relaxed);
            assert_eq!(value.to_f32_lossy(), None);
            flag.store(false, Ordering::Relaxed);
            assert_eq!(value.to_f32_lossy(), Some(target));
        }
    }
}
