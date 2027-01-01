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
/// Require a certified enclosure before repeating the marker check. This does
/// not establish a particular cache transition or check the remaining digits.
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
                assert!(value.certified_rational_interval(-256).is_some());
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
/// Require the finer enclosure to succeed and the rounded strings to remain identical.
fn computable_values_use_certified_enclosures_in_both_notations() {
    for (value, expected) in [
        (Real::pi(), "3.141593"),
        (Real::from(2).sqrt().unwrap(), "1.414214"),
        (Real::pi() * scalar("1e-40"), "3.141593e-40"),
        (Real::pi() * scalar("1e40"), "3.141593e40"),
    ] {
        assert_eq!(value.try_decimal(6, -256).unwrap(), expected);
        assert!(value.certified_rational_interval(-512).is_some());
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
        assert!(value.certified_rational_interval(-512).is_some());
        assert_eq!(value.try_decimal(6, -256), Err(error));
    }
    assert_eq!(Real::pi().try_decimal(6, 0), Err(Problem::Exhausted));
}

#[test]
/// Require an asserted final-value abort flag to produce Cancelled and its diagnostic marker.
/// Exercise pi with and without a preceding interval query; do not claim mid-evaluation cancellation.
fn final_value_abort_does_not_become_a_number() {
    for prepared in [false, true] {
        let mut value = Real::pi();
        if prepared {
            assert!(value.certified_rational_interval(-256).is_some());
        }
        value.abort(Arc::new(AtomicBool::new(true)));
        assert_eq!(value.try_decimal(6, -256), Err(Problem::Cancelled));
        assert_eq!(
            format!("{:.6}", value.diagnostic_decimal(-256)),
            "[Cancelled]"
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
    assert_eq!(stopped.try_fixed_decimal(6, -256), Err(Problem::Cancelled));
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

/// Exercise the actual allocator in this integration executable only.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// Refuse each former byte string, then the output buffer itself.
/// The old layouts must be gone. A failed output reservation must
/// produce a typed refusal and leave a clean retry on the same value.
fn check_text_storage(
    run: impl Fn() -> Result<String, Problem>,
    expected: &str,
    removed: &[usize],
) {
    use std::alloc::Layout;
    let text = run().unwrap();
    assert_eq!(text, expected);
    for &size in removed {
        let layout = Layout::array::<u8>(size).unwrap();
        let (result, refused) = test_allocation::try_refuse(Some(layout), 0, &run);
        assert_eq!(refused, None, "unexpected temporary of {size} bytes");
        assert_eq!(result.as_deref(), Ok(expected));
    }
    let output = Layout::array::<u8>(text.capacity()).unwrap();
    assert_eq!(
        test_allocation::refuse(Some(output), 0, &run),
        Err(Problem::Exhausted)
    );
    assert_eq!(run().as_deref(), Ok(expected));
}

/// Isolate padding, both exponent length inputs, the rounded magnitude,
/// a decade carry, adaptive digits and both kinds of wide fixed output.
#[test]
fn checked_digit_storage_is_recoverable() {
    use hyperreal::ScientificCase::Lower;
    let zero = Real::zero();
    let eighth = scalar("1/8");
    let carry = scalar("99999/10000");
    let nines = "9".repeat(71);
    let wide = scalar(&nines);
    check_text_storage(
        || zero.try_scientific(17, 0, Lower),
        "0.00000000000000000e0",
        &[18],
    );
    check_text_storage(
        || eighth.try_scientific(6, 0, Lower),
        "1.250000e-1",
        &[1, 2, 7],
    );
    check_text_storage(|| carry.try_scientific(3, 0, Lower), "1.000e1", &[5]);
    check_text_storage(|| eighth.try_decimal(6, 0), "0.125000", &[6]);
    check_text_storage(
        || eighth.try_fixed_decimal(52, 0),
        &format!("0.125{}", "0".repeat(49)),
        &[52],
    );
    check_text_storage(|| wide.try_fixed_decimal(0, 0), &nines, &[72]);
}

/// Keep full-width interior zeros when whole decimal blocks vanish.
/// A run of nines must propagate a nearest-even carry across the same
/// boundaries. The negative half-unit cases distinguish zero and two.
#[test]
fn wide_decimal_blocks_keep_padding_and_even_carries() {
    use hyperreal::ScientificCase::Upper;
    for width in [37, 38, 39, 75, 76, 77, 151, 152, 153, 609, 4096] {
        let zeros = "0".repeat(width);
        let integral = format!("1{zeros}7");
        let value = scalar(&integral);
        assert_eq!(
            value.try_fixed_decimal(2, 0).unwrap(),
            format!("{integral}.00")
        );
        assert_eq!(
            value.try_scientific(width + 1, 0, Upper).unwrap(),
            format!("1.{zeros}7E{}", width + 1)
        );
        let carry = scalar(&format!("-9.{}5", "9".repeat(width)));
        assert_eq!(
            carry.try_scientific(width, 0, Upper).unwrap(),
            format!("-1.{zeros}E1")
        );
        assert_eq!(
            carry.try_fixed_decimal(width, 0).unwrap(),
            format!("-10.{zeros}")
        );
        let small = scalar(&format!("-0.{zeros}5"));
        assert_eq!(
            small.try_fixed_decimal(width, 0).unwrap(),
            format!("-0.{zeros}")
        );
        let up = scalar(&format!("-0.{}15", &zeros[1..]));
        assert_eq!(
            up.try_fixed_decimal(width, 0).unwrap(),
            format!("-0.{}2", &zeros[1..])
        );
    }
}

/// Zero takes no decimal power even at the output limit. Check the last
/// admitted place, both exponent cases and refusal one place above it.
#[test]
fn zero_padding_reaches_the_decimal_place_limit() {
    use hyperreal::ScientificCase::{Lower, Upper};
    let zeros = "0".repeat(1_000_000);
    let value = Real::zero();
    assert_eq!(
        value.try_fixed_decimal(zeros.len(), 0).unwrap(),
        format!("0.{zeros}")
    );
    for (case, marker) in [(Lower, 'e'), (Upper, 'E')] {
        assert_eq!(
            value.try_scientific(zeros.len(), 0, case).unwrap(),
            format!("0.{zeros}{marker}0")
        );
        assert_eq!(
            value.try_scientific(zeros.len() + 1, 0, case),
            Err(Problem::Exhausted)
        );
    }
}

/// A high binary limb can contribute two base-10^19 chunks. Compare
/// powers of the limb radix and their neighbors with independent digits,
/// including full limbs, zero limbs and values spanning several splits.
#[test]
fn decimal_chunks_preserve_binary_carries() {
    use num::BigUint;
    for limbs in [2, 3, 6, 7, 8, 9, 15, 16, 17, 32, 65] {
        let power = BigUint::from(1_u8) << (64_usize * limbs);
        for value in [&power - 1_u8, &power + 1_u8, &power * u64::MAX, power] {
            let expected = value.to_str_radix(10);
            let real = scalar(&expected);
            assert_eq!(real.try_fixed_decimal(0, 0).unwrap(), expected);
        }
    }
}

/// A 609-digit integer needs three divisors for splits at 152, 304 and
/// 608 digits. Refusing the table must discard the pending output and
/// permit a fresh conversion.
#[test]
fn decimal_power_table_refusal_is_recoverable() {
    let expected = "9".repeat(609);
    let value = scalar(&expected);
    let layout = std::alloc::Layout::array::<num::BigUint>(3).unwrap();
    let run = || value.try_fixed_decimal(0, 0);
    assert_eq!(
        test_allocation::refuse(Some(layout), 0, run),
        Err(Problem::Exhausted)
    );
    assert_eq!(run().unwrap(), expected);
}
