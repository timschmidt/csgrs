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
