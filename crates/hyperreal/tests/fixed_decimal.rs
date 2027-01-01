//! Regression corpus for the approximate fixed-fractional-place display view.
//!
//! These strings test presentation behavior, not certified rounding or exact
//! zero recognition. The checked decimal/scientific suites own typed failures.

use hyperreal::Real;

/// Construct the unresolved zero identity sin(e)^2 + cos(e)^2 - 1 without replacing its graph by zero.
fn cancellation() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    &sine * &sine + &cosine * &cosine - Real::one()
}

#[test]
/// Require six-place output for unresolved cancellation and its hypot2 distance to zero.
/// The zero-looking string is an approximate display result, not an exact-zero proof.
fn unresolved_zero_and_native_distance_need_no_nonzero_certificate() {
    let value = cancellation();
    assert_eq!(format!("{:.6}", value.fixed_decimal()), "0.000000");
    let distance = Real::hypot2(&value, &Real::zero()).unwrap();
    assert_eq!(format!("{:.6}", distance.fixed_decimal()), "0.000000");
}

#[test]
/// Check fixed fractional padding for five rational fixtures, plus explicit positive sign and default trimming.
fn explicit_fractional_precision_and_sign_are_preserved() {
    for (text, expected) in [
        ("0", "0.000"),
        ("1/8", "0.125"),
        ("-1/8", "-0.125"),
        ("2", "2.000"),
        ("1/3", "0.333"),
    ] {
        let value: Real = text.parse().unwrap();
        assert_eq!(format!("{:.3}", value.fixed_decimal()), expected);
    }
    assert_eq!(format!("{:+.0}", Real::one().fixed_decimal()), "+1");
    assert_eq!(format!("{}", Real::one().fixed_decimal()), "1");
}

#[test]
/// Check six-place pi and positive sqrt(2) strings against literal display expectations.
fn symbolic_values_use_the_requested_decimal_places() {
    assert_eq!(format!("{:.6}", Real::pi().fixed_decimal()), "3.141593");
    assert_eq!(
        format!("{:.6}", Real::from(2).sqrt().unwrap().fixed_decimal()),
        "1.414214"
    );
}

#[test]
/// For both signs of pi*10^-100, preserve six-place fixed output after 110-place scientific display.
/// Check the scientific prefix, precision and exponent, then the sign of rounded display zero.
fn tiny_symbolic_values_keep_fixed_notation_after_cache_warming() {
    for sign in [1, -1] {
        let tiny: Real = "1e-100".parse().unwrap();
        let value = Real::from(sign) * Real::pi() * tiny;
        let before = format!("{:.6}", value.fixed_decimal());
        let scientific = format!("{value:.110e}");
        let mantissa = scientific.strip_suffix("e-100").unwrap();
        let unsigned = if sign < 0 {
            mantissa.strip_prefix('-').unwrap()
        } else {
            mantissa
        };
        assert!(unsigned.starts_with("3.14159265"));
        assert_eq!(unsigned.len(), 112);
        assert_eq!(format!("{:.6}", value.fixed_decimal()), before);
        assert_eq!(before, if sign > 0 { "0.000000" } else { "-0.000000" });
    }
}

#[test]
/// Require 10^40 to print all forty trailing integer zeros and two fractional zeros without an exponent.
fn large_values_do_not_switch_notation() {
    let value: Real = "1e40".parse().unwrap();
    assert_eq!(
        format!("{:.2}", value.fixed_decimal()),
        format!("1{}.00", "0".repeat(40))
    );
}

/// A cold or previously displayed scaled value retains its stop flag when
/// borrowed for fixed display. A retry on the same view restores its digits.
#[test]
fn fixed_display_refuses_a_stopped_sample_and_retries() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };

    for warm in [false, true] {
        let mut value = (-Real::pi() / Real::from(2)).unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        value.abort(stop.clone());
        let view = value.fixed_decimal();
        if warm {
            assert_eq!(format!("{view:+.3}"), "-1.571");
        }
        stop.store(true, Ordering::Relaxed);
        assert_eq!(format!("{view:+.3}"), "[Exhausted]");
        assert_eq!(format!("{value:+#.3}"), "[Exhausted]");
        stop.store(false, Ordering::Relaxed);
        assert_eq!(format!("{view:+.3}"), "-1.571");
        assert_eq!(format!("{value:+#.3}"), "-1.571");
    }
}

/// Checked decimal rounding can use a rational directly while native fixed
/// display observes the active stop, including on exact zero.
#[test]
fn checked_rational_rounding_and_stopped_fixed_display() {
    use std::sync::{Arc, atomic::AtomicBool};
    let stop = Arc::new(AtomicBool::new(true));
    for (token, rounded) in [("0", "0.000e0"), ("1/8", "0.125")] {
        let mut value: Real = token.parse().unwrap();
        value.abort(stop.clone());
        assert_eq!(format!("{:+.3}", value.fixed_decimal()), "[Exhausted]");
        assert_eq!(value.try_decimal(3, 0).unwrap(), rounded);
    }
}
