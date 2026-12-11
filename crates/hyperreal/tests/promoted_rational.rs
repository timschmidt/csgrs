//! Independent fraction expectations for the rational fields in promoted benchmark rows.

use hyperreal::Rational;
use num::bigint::{BigInt, BigUint};

#[path = "../benches/support/promoted_rational.rs"]
mod promoted_rational;

/// Display emits integers, proper fractions and mixed numbers. Include controls
/// beyond the signed numerator and unsigned denominator limits of the old readers.
#[test]
fn default_display_replays_the_exact_value() {
    let wide = BigInt::from(1u8) << 140usize;
    let denominator = (BigUint::from(1u8) << 80usize) + 7u8;
    for value in [
        Rational::zero(),
        Rational::new(i64::MIN),
        Rational::from_bigint(-&wide),
        Rational::from_bigint_fraction(1.into(), denominator.clone()).unwrap(),
        Rational::from_bigint_fraction(-&wide, denominator.clone()).unwrap(),
        Rational::from_bigint_fraction(wide, denominator).unwrap(),
    ] {
        assert_eq!(promoted_rational::parse(&value.to_string()), Some(value));
    }
}

/// Historical signed mixed numerators and a zero integer part retain their
/// original arithmetic. A large positive remainder previously panicked.
#[test]
fn mixed_components_keep_their_signed_values() {
    for (text, numerator, denominator) in [
        ("-2 1/3", -7, 3),
        (
            include_str!("../fuzz/corpus/string_parsing/signed_mixed"),
            -5,
            3,
        ),
        ("2 -1/3", 5, 3),
        ("-0 1/2", 1, 2),
        ("+2 +1/+3", 7, 3),
        ("1/+9", 1, 9),
    ] {
        assert_eq!(
            promoted_rational::parse(text),
            Some(Rational::fraction(numerator, denominator).unwrap())
        );
    }
    let expected =
        Rational::from_bigint_fraction((BigInt::from(1u8) << 63usize) + 6, 3u8.into()).unwrap();
    assert_eq!(
        promoted_rational::parse(include_str!("../fuzz/corpus/string_parsing/wide_mixed")),
        Some(expected)
    );
}

/// Reject zero denominators in both constructors and keep the report grammar
/// distinct from the decimal/scientific inputs accepted by the scalar library.
#[test]
fn invalid_report_values_are_rejected() {
    for text in [
        "",
        "1/0",
        "0/0",
        "3 -2/+0",
        "18446744073709551616/0",
        "1.5",
        "1e3",
        "+",
        "-+2",
        "1/-2",
        "1/++2",
        "3/2 1/3",
        "1/2/3",
        " 2",
        "2  1/3",
        "2 1/3 ",
        "1_0",
        "1/1_0",
        "3\t1/2",
    ] {
        assert_eq!(promoted_rational::parse(text), None, "{text:?}");
    }
}
