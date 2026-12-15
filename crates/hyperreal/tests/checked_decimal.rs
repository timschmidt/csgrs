//! Acceptance corpus for checked fixed and adaptive decimal output and diagnostic display.
//!
//! Exact strings, notation boundaries and typed failures are distinct assertions.
//! Fixtures exercise direct rationals, retained computable forms and unresolved
//! identities; a displayed zero is never treated as an exact zero certificate.

use hyperreal::{Problem, Real};
use std::sync::{Arc, atomic::AtomicBool};

/// Parse a fixture through exact numeric ingress; malformed authored test data panics.
fn scalar(token: &str) -> Real {
    token.parse().unwrap()
}

/// Build sin(e)^2 + cos(e)^2 - 1, mathematically zero but unresolved by the tested formatting search.
fn unresolved_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    &sine * &sine + &cosine * &cosine - Real::one()
}

#[test]
/// Check eighteen exact rational cases at precision floor zero against literal nearest-even strings.
/// Include fixed/scientific places, signed rounded zero, halfway parity and a carry into the next integer.
fn decimal_rounding_keeps_fixed_places_scientific_places_and_exact_ties_distinct() {
    for (token, places, expected) in [
        ("1/8", 3, "0.125"),
        ("1/8", 6, "0.125000"),
        ("1/8", 0, "0"),
        ("-1/8", 0, "-0"),
        ("1/2", 0, "0"),
        ("3/2", 0, "2"),
        ("5/2", 0, "2"),
        ("-5/2", 0, "-2"),
        ("1.2345665", 6, "1.234566"),
        ("1.2345675", 6, "1.234568"),
        ("9.9999995", 6, "10.000000"),
        ("0", 6, "0.000000e0"),
        ("1e-40", 6, "1.000000e-40"),
        ("1e-400", 3, "1.000e-400"),
        ("1e400", 3, "1.000e400"),
        ("-1e-40", 3, "-1.000e-40"),
        ("1.25e-40", 1, "1.2e-40"),
        ("1.35e-40", 1, "1.4e-40"),
    ] {
        assert_eq!(
            scalar(token).try_decimal(places, 0).unwrap(),
            expected,
            "{token}"
        );
    }
}

#[test]
/// Check the notation marker for eight signed rational boundary/near-boundary inputs.
/// Repeat after an interval query whose return is discarded; this asserts notation stability,
/// not a specific cache transition or complete output digits.
fn notation_boundaries_are_defined_by_exact_magnitude() {
    for (token, scientific) in [
        ("1/524288", false),
        ("-1/524288", false),
        ("1/1048576", true),
        ("-1/1048576", true),
        ("1152921504606846975", false),
        ("-1152921504606846975", false),
        ("1152921504606846976", true),
        ("-1152921504606846976", true),
    ] {
        let value = scalar(token);
        for prepared in [false, true] {
            if prepared {
                let _ = value.certified_rational_interval(-256);
            }
            assert_eq!(
                value.try_decimal(6, -256).unwrap().contains('e'),
                scientific,
                "{token}"
            );
        }
    }
}

#[test]
/// Check six-place pi/root/scaled-pi strings before and after a finer interval query.
/// The query result is discarded; equality of the repeated output is the asserted contract.
fn computable_values_use_certified_enclosures_in_both_notations() {
    for (value, expected) in [
        (Real::pi(), "3.141593"),
        (Real::from(2).sqrt().unwrap(), "1.414214"),
        (Real::pi() * scalar("1e-40"), "3.141593e-40"),
        (Real::pi() * scalar("1e40"), "3.141593e40"),
    ] {
        assert_eq!(value.try_decimal(6, -256).unwrap(), expected);
        let _ = value.certified_rational_interval(-512);
        assert_eq!(value.try_decimal(6, -256).unwrap(), expected);
    }
}

#[test]
/// Distinguish unresolved zero, ambiguous halfway rounding and a notation-boundary ambiguity.
/// Repeat the expected errors after a finer interval query, and require coarse pi rounding to exhaust.
fn unresolved_zero_rounding_and_notation_remain_typed() {
    for (value, error) in [
        (unresolved_zero(), Problem::UnknownZero),
        (unresolved_zero() + scalar("1.2345665"), Problem::Exhausted),
        (unresolved_zero() + scalar("1/524288"), Problem::Exhausted),
    ] {
        assert_eq!(value.try_decimal(6, -256), Err(error));
        let _ = value.certified_rational_interval(-512);
        assert_eq!(value.try_decimal(6, -256), Err(error));
    }
    assert_eq!(Real::pi().try_decimal(6, 0), Err(Problem::Exhausted));
}

#[test]
/// Require an asserted final-value abort flag to produce Exhausted and its diagnostic marker.
/// Exercise pi with and without a preceding interval query; do not claim mid-evaluation cancellation.
fn final_value_abort_does_not_become_a_number() {
    for prepared in [false, true] {
        let mut value = Real::pi();
        if prepared {
            let _ = value.certified_rational_interval(-256);
        }
        value.abort(Arc::new(AtomicBool::new(true)));
        assert_eq!(value.try_decimal(6, -256), Err(Problem::Exhausted));
        assert_eq!(
            format!("{:.6}", value.diagnostic_decimal(-256)),
            "[Exhausted]"
        );
    }
}

#[test]
/// Check default trimming without stripping integer/exponent zeros, explicit sign/zero padding,
/// alternate formatting, and a nonnumeric marker for unresolved zero.
fn diagnostic_text_trims_only_fractional_zeros_and_preserves_formatter_signs() {
    for (token, expected) in [
        ("0", "0e0"),
        ("1/8", "0.125"),
        ("1200", "1200"),
        ("1e-40", "1e-40"),
        ("1e-400", "1e-400"),
        ("1e400", "1e400"),
    ] {
        assert_eq!(
            format!("{}", scalar(token).diagnostic_decimal(-256)),
            expected
        );
    }
    assert_eq!(
        format!("{:+012.3}", scalar("1/8").diagnostic_decimal(-256)),
        "+0000000.125"
    );
    assert_eq!(
        format!("{:#.6}", scalar("1e-40").diagnostic_decimal(-256)),
        "1.000000e-40"
    );
    assert_eq!(
        format!("{}", unresolved_zero().diagnostic_decimal(-256)),
        "[UnknownZero]"
    );
}

#[test]
/// Require typed errors for a positive precision floor, excessive places and excessive refinement.
/// Also check the diagnostic marker; these assertions do not measure allocation or total work.
fn invalid_or_excessive_requests_fail_before_decimal_expansion() {
    assert_eq!(Real::one().try_decimal(6, 1), Err(Problem::OutOfRange));
    assert_eq!(
        Real::one().try_decimal(1_000_001, -256),
        Err(Problem::Exhausted)
    );
    assert_eq!(
        Real::one().try_decimal(6, -1_000_001),
        Err(Problem::Exhausted)
    );
    assert_eq!(
        format!("{:.6}", Real::one().diagnostic_decimal(-1_000_001)),
        "[Exhausted]"
    );
}

/// Fixed places count from the decimal point at every magnitude, including
/// negative rounded zero and ties that carry into a larger integer.
#[test]
fn checked_fixed_places_do_not_switch_notation() {
    for (token, places, expected) in [
        ("0", 3, "0.000"),
        ("-1e-400", 2, "-0.00"),
        ("1e-8", 9, "0.000000010"),
        ("1.5e-8", 8, "0.00000002"),
        ("2.5e-8", 8, "0.00000002"),
        ("-2.675", 2, "-2.68"),
        ("9.995", 2, "10.00"),
        ("9007199254740993", 0, "9007199254740993"),
        ("1e24", 1, "1000000000000000000000000.0"),
    ] {
        assert_eq!(
            scalar(token).try_fixed_decimal(places, 0).unwrap(),
            expected,
            "{token}"
        );
    }
    assert_eq!(
        scalar("1e400").try_fixed_decimal(2, 0).unwrap(),
        format!("1{}.00", "0".repeat(400))
    );
    let tiny = Real::pi() * scalar("1e-8");
    assert_eq!(tiny.try_fixed_decimal(11, -256).unwrap(), "0.00000003142");
}

/// Refusals cannot publish approximate digits. A finer retry can certify pi.
#[test]
fn fixed_decimal_retains_search_and_request_errors() {
    let pi = Real::pi();
    assert_eq!(pi.try_fixed_decimal(6, 0), Err(Problem::Exhausted));
    assert_eq!(pi.try_fixed_decimal(6, -256).unwrap(), "3.141593");
    assert_eq!(
        unresolved_zero().try_fixed_decimal(6, -256),
        Err(Problem::UnknownZero)
    );
    assert_eq!(
        (unresolved_zero() + scalar("2.675")).try_fixed_decimal(2, -256),
        Err(Problem::Exhausted)
    );
    assert_eq!(
        Real::one().try_fixed_decimal(usize::MAX, 0),
        Err(Problem::Exhausted)
    );
    assert_eq!(
        Real::one().try_fixed_decimal(1, 1),
        Err(Problem::OutOfRange)
    );
    let mut stopped = pi;
    stopped.abort(Arc::new(AtomicBool::new(true)));
    assert_eq!(stopped.try_fixed_decimal(6, -256), Err(Problem::Exhausted));
}

/// Pin both sides of word scaling, multiplication and carry limits. A
/// near-maximal denominator makes doubling the remainder overflow a word.
#[test]
fn fixed_decimal_word_boundaries_preserve_large_remainders() {
    let max = u128::MAX;
    for (token, places, expected) in [
        (max.to_string(), 0, max.to_string()),
        (max.to_string(), 1, format!("{max}.0")),
        (format!("{}/{}", max - 1, max), 0, "1".into()),
        (format!("{}/{}", max / 2, max), 0, "0".into()),
        (format!("1/{max}"), 38, format!("0.{}", "0".repeat(38))),
        ("1".into(), 39, format!("1.{}", "0".repeat(39))),
        ("-1/2".into(), 0, "-0".into()),
        ("-3/2".into(), 0, "-2".into()),
    ] {
        assert_eq!(
            scalar(&token).try_fixed_decimal(places, 0).unwrap(),
            expected,
            "{token}"
        );
    }
}
