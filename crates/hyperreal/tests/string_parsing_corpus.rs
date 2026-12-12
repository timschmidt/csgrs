//! Check the exact bytes consumed by the string parser fuzz target against known scalar values.

use hyperreal::{Problem, Rational, Real};
use num::bigint::{BigInt, BigUint};

/// The corpus files go directly to libFuzzer with every byte intact. Keep one
/// positive witness for each advertised literal family, including the original
/// long scientific seed, and exercise the actual zero-denominator error.
#[test]
fn raw_corpus_seeds_reach_the_intended_parser_branches() {
    let ten = BigUint::from(10u8);
    let literal = |n, d| Rational::from_bigint_fraction(n, d).unwrap();
    let cases = [
        (
            include_str!("../fuzz/corpus/string_parsing/integer_literal"),
            Rational::from_bigint(-(BigInt::from(1u8) << 127usize)),
        ),
        (
            include_str!("../fuzz/corpus/string_parsing/fraction_literal"),
            literal(
                -((BigInt::from(1u8) << 128usize) + 1u8),
                (BigUint::from(1u8) << 64usize) + 1u8,
            ),
        ),
        (
            include_str!("../fuzz/corpus/string_parsing/decimal_literal"),
            literal(1u8.into(), ten.pow(50)),
        ),
        (
            include_str!("../fuzz/corpus/string_parsing/scientific_literal"),
            literal(
                BigInt::from(-12_345_678_901_234_567_890_123_456_789i128),
                ten.pow(335),
            ),
        ),
        (
            include_str!("../fuzz/corpus/string_parsing/seed_literal"),
            literal(
                BigInt::from(-12_345_678_901_234_567_890_000_000_125i128),
                ten.pow(46),
            ),
        ),
    ];
    for (text, expected) in cases {
        assert_eq!(text.parse::<Rational>().unwrap(), expected, "{text:?}");
        assert_eq!(text.parse::<Real>().unwrap(), expected, "{text:?}");
    }
    let invalid = include_str!("../fuzz/corpus/string_parsing/invalid_literal");
    assert_eq!(
        invalid.parse::<Rational>().unwrap_err(),
        Problem::DivideByZero
    );
    assert_eq!(invalid.parse::<Real>().unwrap_err(), Problem::DivideByZero);
}

/// The six original files carry a final newline. Both scalar parsers receive it
/// verbatim and decline the input before it can serve as a positive seed.
#[test]
fn original_line_terminated_seeds_remain_rejection_controls() {
    for text in [
        include_str!("../fuzz/corpus/string_parsing/integer"),
        include_str!("../fuzz/corpus/string_parsing/fraction"),
        include_str!("../fuzz/corpus/string_parsing/decimal"),
        include_str!("../fuzz/corpus/string_parsing/scientific"),
        include_str!("../fuzz/corpus/string_parsing/seed"),
        include_str!("../fuzz/corpus/string_parsing/invalid"),
    ] {
        assert!(text.ends_with('\n'));
        assert!(text.parse::<Rational>().is_err(), "{text:?}");
        assert!(text.parse::<Real>().is_err(), "{text:?}");
    }
}

/// A removable significand zero puts the actual denominator scale on the inclusive
/// expansion boundary. Check canonical parts and their reuse by Real, plus one
/// step outside the allowance and a malformed literal at the same scale.
#[test]
fn scientific_expansion_charges_only_the_retained_power() {
    let expected =
        Rational::from_bigint_fraction(BigInt::from(-1), BigUint::from(10_u8).pow(1_000_002))
            .unwrap();
    for token in ["-10e-1000003", "-1.0E-1000002"] {
        let parsed = token.parse::<Rational>().unwrap();
        assert!(parsed == expected);
        assert!(token.parse::<Real>().unwrap().exact_rational_ref() == Some(&expected));
    }
    assert_eq!("10e-1000004".parse::<Rational>(), Err(Problem::Exhausted));
    assert_eq!(
        "1.0e-1000003x".parse::<Rational>(),
        Err(Problem::BadDecimal)
    );
}

/// Exercise the wide significand on both sides of the decimal point. Keep all
/// significant digits when a suffix crosses the point or ends inside the fraction.
#[test]
fn wide_scientific_significands_preserve_digits_across_the_point() {
    let significant = "340282366920938463463374607431768211457";
    let expected = BigInt::from(u128::MAX) + 2_u8;
    for token in [
        format!("{significant}00.000e-2"),
        format!("{}.{}000e2", &significant[..37], &significant[37..]),
        format!(".{significant}000e39"),
    ] {
        assert_eq!(
            token.parse::<Rational>().unwrap(),
            Rational::from_bigint(expected.clone())
        );
    }
}
