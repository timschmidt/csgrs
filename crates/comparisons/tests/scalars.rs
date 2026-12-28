//! Compare exact rational text, expression signs and integer rounding.
//! Floating-point agreement on the sampled elementary values supplies no
//! proof of expression equality. Run the native calls serially.

use exactcore_hyper_comparison::{
    ExprBinary, ExprUnary, OracleError, expr_binary, expr_constant, expr_floor_ceil,
    expr_sign_unary, expr_unary,
    rational::{self, Binary, Unary},
};
use hyperreal::{Problem, Rational, Real, RealSign};
use proptest::prelude::*;

/// Parse an exact fraction and include the input in any fixture failure.
fn rational(text: &str) -> Rational {
    text.parse()
        .unwrap_or_else(|error| panic!("failed to parse {text:?}: {error:?}"))
}

/// Embed the parsed fraction directly without a floating-point conversion.
fn real(text: &str) -> Real {
    Real::new(rational(text))
}

/// Parse an owned native result so comparison uses rational equality.
fn oracle_rational(text: String) -> Rational {
    rational(&text)
}

/// Observe the expression in binary64 and require a successful conversion.
fn real_f64(value: Real) -> f64 {
    value
        .to_f64_lossy()
        .expect("test value has a finite approximation")
}

/// Reject nonfinite projections and allow error up to 2e-12 times the larger magnitude or one.
fn assert_close(left: f64, right: f64, context: &str) {
    assert!(left.is_finite(), "{context}: exactCore returned {left}");
    assert!(right.is_finite(), "{context}: Hyperreal returned {right}");
    let scale = 1.0_f64.max(left.abs()).max(right.abs());
    assert!(
        (left - right).abs() <= 2.0e-12 * scale,
        "{context}: exactCore={left:.17e}, Hyperreal={right:.17e}"
    );
}

/// Encode the signed numerator and positive test denominator for both parsers.
fn rational_text(numerator: i64, denominator: u64) -> String {
    format!("{numerator}/{denominator}")
}

#[test]
/// Compare reduction and classification through the native normalized parts, including large numerators.
fn rational_construction_reduction_parts_and_queries_match() {
    let cases = [
        (0, 1),
        (1, 1),
        (-1, 1),
        (6, 8),
        (-42, 30),
        (i64::MAX, 97),
        (i64::MIN + 1, 65_537),
    ];

    for (numerator, denominator) in cases {
        let text = rational_text(numerator, denominator);
        let hyper = rational(&text);
        let (core_numerator, core_denominator) = rational::parts(&text).unwrap();
        let core = rational(&format!("{core_numerator}/{core_denominator}"));

        assert_eq!(hyper, core, "normalization mismatch for {text}");
        assert_eq!(hyper.is_negative(), core_numerator.starts_with('-'));
        assert_eq!(
            hyper.numerator().to_string(),
            core_numerator.trim_start_matches('-')
        );
        assert_eq!(hyper.denominator().to_string(), core_denominator);
        assert_eq!(hyper.is_zero(), core_numerator == "0");
        assert_eq!(hyper.is_one(), core_numerator == core_denominator);
        assert_eq!(hyper.is_integer(), core_denominator == "1");

        let denominator_value: u64 = core_denominator.parse().unwrap();
        assert_eq!(hyper.is_dyadic(), denominator_value.is_power_of_two());
    }
}

#[test]
/// Check exact binary operations with nonzero divisors and compare the three possible order codes.
fn rational_arithmetic_and_comparison_tables_match() {
    let cases = [
        ("1/3", "2/5"),
        ("-7/11", "13/17"),
        ("0", "19/23"),
        ("123456789/1000003", "-987654321/1000033"),
        ("9223372036854775807/97", "-9223372036854775807/89"),
    ];

    for (left_text, right_text) in cases {
        let left = rational(left_text);
        let right = rational(right_text);
        let expected = [
            (Binary::Add, &left + &right),
            (Binary::Subtract, &left - &right),
            (Binary::Multiply, &left * &right),
            (Binary::Divide, &left / &right),
        ];
        for (operation, hyper) in expected {
            let core = oracle_rational(rational::binary(operation, left_text, right_text).unwrap());
            assert_eq!(core, hyper, "{operation:?}({left_text}, {right_text})");
        }

        let core_ordering = rational::compare(left_text, right_text).unwrap();
        let hyper_ordering = left.partial_cmp(&right).unwrap();
        assert_eq!(
            core_ordering, hyper_ordering,
            "cmp({left_text}, {right_text})"
        );
    }
}

#[test]
/// Check negation, absolute value and reciprocal of positive and negative nonzero fractions.
fn rational_unary_operations_match() {
    for text in ["1", "-1", "7/11", "-123456789/97"] {
        let value = rational(text);

        let negated = oracle_rational(rational::unary(Unary::Negate, text).unwrap());
        assert_eq!(negated, -&value, "negate({text})");

        let absolute = oracle_rational(rational::unary(Unary::Absolute, text).unwrap());
        let hyper_absolute = if value.is_negative() {
            -&value
        } else {
            value.clone()
        };
        assert_eq!(absolute, hyper_absolute, "abs({text})");

        let reciprocal = oracle_rational(rational::unary(Unary::Reciprocal, text).unwrap());
        assert_eq!(reciprocal, value.inverse().unwrap(), "inverse({text})");
    }
}

/// Reuse the actual decimal result across every rational query.
/// The native reciprocal alone can put the sign on the denominator.
#[test]
fn negative_reciprocal_round_trip() {
    use std::cmp::Ordering;
    for input in ["-2/3", "6/-9", "-02/0x3"] {
        let inverse = rational::unary(Unary::Reciprocal, input).unwrap();
        assert_eq!(inverse, "-3/2");
        assert_eq!(rational::compare(&inverse, "0"), Ok(Ordering::Less));
        assert_eq!(rational::compare(&inverse, "6/-4"), Ok(Ordering::Equal));
        assert_eq!(rational::compare("0", &inverse), Ok(Ordering::Greater));
        let (n, d) = rational::parts(&inverse).unwrap();
        assert_eq!((n.as_str(), d.as_str()), ("-3", "2"));
        assert_eq!(
            rational::binary(Binary::Multiply, &inverse, input).unwrap(),
            "1"
        );
        assert_eq!(
            rational::unary(Unary::Reciprocal, &inverse).unwrap(),
            "-2/3"
        );
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    #[test]
    /// Generate signed fractions with denominators 1 through 10000. Skip only division by zero.
    fn rational_binary_properties_match(
        a in -1_000_000_i64..=1_000_000,
        b in 1_u64..=10_000,
        c in -1_000_000_i64..=1_000_000,
        d in 1_u64..=10_000,
    ) {
        let left_text = rational_text(a, b);
        let right_text = rational_text(c, d);
        let left = rational(&left_text);
        let right = rational(&right_text);

        for (operation, hyper) in [
            (Binary::Add, &left + &right),
            (Binary::Subtract, &left - &right),
            (Binary::Multiply, &left * &right),
        ] {
            let core = oracle_rational(rational::binary(operation, &left_text, &right_text).unwrap());
            prop_assert_eq!(
                core,
                hyper,
                "{:?}({}, {})",
                operation,
                left_text,
                right_text
            );
        }

        if !right.is_zero() {
            let core = oracle_rational(
                rational::binary(Binary::Divide, &left_text, &right_text).unwrap()
            );
            prop_assert_eq!(
                core,
                &left / &right,
                "divide({}, {})",
                left_text,
                right_text
            );
        }

        let core_ordering = rational::compare(&left_text, &right_text).unwrap();
        let hyper_ordering = left.partial_cmp(&right).unwrap();
        prop_assert_eq!(core_ordering, hyper_ordering);
    }
}

#[test]
/// Compare finite projections of arithmetic, constants, powers and unary expressions on valid inputs.
fn real_arithmetic_and_elementary_projections_match() {
    let binary_cases = [
        (
            ExprBinary::Add,
            "7/3",
            "-5/11",
            0,
            real("7/3") + real("-5/11"),
        ),
        (
            ExprBinary::Subtract,
            "7/3",
            "-5/11",
            0,
            real("7/3") - real("-5/11"),
        ),
        (
            ExprBinary::Multiply,
            "7/3",
            "-5/11",
            0,
            real("7/3") * real("-5/11"),
        ),
        (
            ExprBinary::Divide,
            "7/3",
            "-5/11",
            0,
            (real("7/3") / real("-5/11")).unwrap(),
        ),
        (
            ExprBinary::IntegerPower,
            "7/3",
            "1",
            5,
            real("7/3").powi_i64(5).unwrap(),
        ),
        (
            ExprBinary::IntegerPower,
            "7/3",
            "1",
            -4,
            real("7/3").powi_i64(-4).unwrap(),
        ),
    ];
    for (operation, left, right, parameter, hyper) in binary_cases {
        assert_close(
            expr_binary(operation, left, right, parameter),
            real_f64(hyper),
            &format!("{operation:?}({left}, {right}, {parameter})"),
        );
    }

    assert_close(expr_constant(0), real_f64(Real::pi()), "pi");
    assert_close(expr_constant(1), real_f64(Real::e()), "e");

    let unary_cases: Vec<(ExprUnary, &str, u32, Real)> = vec![
        (ExprUnary::Negate, "7/3", 0, -real("7/3")),
        (ExprUnary::Absolute, "-7/3", 0, real("-7/3").abs()),
        (ExprUnary::Sqrt, "2", 0, real("2").sqrt().unwrap()),
        (ExprUnary::Cbrt, "-8", 0, real("-8").cbrt().unwrap()),
        (ExprUnary::RootN, "81", 4, real("81").root_n(4).unwrap()),
        (ExprUnary::Exp, "1/3", 0, real("1/3").exp().unwrap()),
        (ExprUnary::Ln, "7/3", 0, real("7/3").ln().unwrap()),
        (ExprUnary::Log2, "8", 0, real("8").log2().unwrap()),
        (ExprUnary::Log10, "1000", 0, real("1000").log10().unwrap()),
        (ExprUnary::Sin, "1/3", 0, real("1/3").sin()),
        (ExprUnary::Cos, "1/3", 0, real("1/3").cos()),
        (ExprUnary::Tan, "1/3", 0, real("1/3").tan().unwrap()),
        (ExprUnary::Asin, "1/3", 0, real("1/3").asin().unwrap()),
        (ExprUnary::Acos, "1/3", 0, real("1/3").acos().unwrap()),
        (ExprUnary::Atan, "1/3", 0, real("1/3").atan().unwrap()),
        (
            ExprUnary::Square,
            "-7/3",
            0,
            real("-7/3").powi_i64(2).unwrap(),
        ),
        (
            ExprUnary::Exp2,
            "1/3",
            0,
            real("2").pow(real("1/3")).unwrap(),
        ),
        (
            ExprUnary::Exp10,
            "1/3",
            0,
            real("10").pow(real("1/3")).unwrap(),
        ),
        (
            ExprUnary::Cot,
            "1/3",
            0,
            (real("1/3").cos() / real("1/3").sin()).unwrap(),
        ),
    ];

    for (operation, input, degree, hyper) in unary_cases {
        assert_close(
            expr_unary(operation, input, degree),
            real_f64(hyper),
            &format!("{operation:?}({input}, {degree})"),
        );
    }
}

#[test]
/// Check signs against independent expectations at a −128 refinement limit, then compare exact floor and ceiling text.
fn exact_real_sign_floor_and_ceil_match() {
    let sign_cases = [
        (ExprUnary::Sqrt, "2", 0, RealSign::Positive),
        (ExprUnary::Negate, "7/3", 0, RealSign::Negative),
        (ExprUnary::Sin, "0", 0, RealSign::Zero),
        (ExprUnary::Ln, "1/2", 0, RealSign::Negative),
        (ExprUnary::RootN, "-32", 5, RealSign::Negative),
    ];
    for (operation, input, degree, expected) in sign_cases {
        let core = expr_sign_unary(operation, input, degree);
        let expected_number = match expected {
            RealSign::Negative => -1,
            RealSign::Zero => 0,
            RealSign::Positive => 1,
        };
        assert_eq!(core, expected_number, "CORE sign {operation:?}({input})");

        let hyper = match operation {
            ExprUnary::Sqrt => real(input).sqrt().unwrap(),
            ExprUnary::Negate => -real(input),
            ExprUnary::Sin => real(input).sin(),
            ExprUnary::Ln => real(input).ln().unwrap(),
            ExprUnary::RootN => real(input).root_n(degree).unwrap(),
            _ => unreachable!(),
        };
        assert_eq!(hyper.refine_sign_until(-128), Some(expected));
    }

    for text in ["0", "1", "-1", "7/3", "-7/3", "1000000000001/10"] {
        let value = real(text);
        assert_eq!(
            expr_floor_ceil(false, text).unwrap(),
            value.floor_certified().unwrap().to_string(),
            "floor({text})"
        );
        assert_eq!(
            expr_floor_ceil(true, text).unwrap(),
            value.ceil_certified().unwrap().to_string(),
            "ceil({text})"
        );
    }
}

#[test]
/// Compare the native zero-divisor status with checked Hyperreal division,
/// including zero over zero. The infallible operator requires a nonzero divisor.
fn rational_zero_divisors_preserve_the_failure() {
    for numerator in ["0", "-7/11"] {
        assert_eq!(
            rational::binary(Binary::Divide, numerator, "0/5"),
            Err(OracleError {
                operation: "rational_binary",
                status: -3
            })
        );
        assert_eq!(
            rational(numerator).checked_div(&rational("0/5")),
            Err(Problem::DivideByZero)
        );
    }
    assert_eq!(
        rational::unary(Unary::Reciprocal, "0/5"),
        Err(OracleError {
            operation: "rational_unary",
            status: -3
        })
    );
    assert_eq!(rational("0/5").inverse(), Err(Problem::DivideByZero));
}

#[test]
/// Require the specific Hyperreal domain errors. Invalid native expressions may abort the process.
fn hyperreal_domain_failures_are_typed() {
    assert_eq!(real("-1").sqrt(), Err(Problem::SqrtNegative));
    assert_eq!(real("0").ln(), Err(Problem::NotANumber));
    assert_eq!(real("2").asin(), Err(Problem::NotANumber));
    assert_eq!(real("0").inverse(), Err(Problem::DivideByZero));
    assert_eq!(rational("0").inverse(), Err(Problem::DivideByZero));
}

/// The reciprocal of 10^400 rounds to zero in binary64. Preserve both
/// nonzero signs and keep an invalid degree distinct from a zero result.
#[test]
fn native_expression_sign_precedes_projection() {
    let tiny = format!("1/1{}", "0".repeat(400));
    assert_eq!(expr_unary(ExprUnary::Negate, &tiny, 0), 0.0);
    assert_eq!(expr_sign_unary(ExprUnary::Negate, &tiny, 0), -1);
    assert_eq!(expr_sign_unary(ExprUnary::Absolute, &tiny, 0), 1);
    assert_eq!(expr_sign_unary(ExprUnary::RootN, "1", 0), -2);
}

/// CORE writes an escape warning in the working directory when it cannot
/// separate ln(1 + 10^−4000) from zero. Isolate the native call so this
/// diagnostic cannot append to a user's log or affect concurrent tests.
#[test]
fn unproved_log_sign_is_distinct_from_zero() {
    /// Select the isolated invocation so the child runs the probe exactly once.
    const WORKER: &str = "CSGRS_CORE_LOG_SIGN_WORKER";
    if std::env::var_os(WORKER).is_some() {
        let near_one = format!("1{}1/1{}", "0".repeat(3999), "0".repeat(4000));
        let sign = expr_sign_unary(ExprUnary::Ln, &near_one, 0);
        assert!(
            matches!(sign, 1 | -3),
            "positive logarithm or explicit refusal required, got {sign}"
        );
        return;
    }
    let directory =
        std::env::temp_dir().join(format!("csgrs-core-log-sign-{}", std::process::id()));
    std::fs::create_dir(&directory).unwrap();
    let result = std::process::Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "unproved_log_sign_is_distinct_from_zero",
            "--test-threads=1",
        ])
        .env(WORKER, "1")
        .current_dir(&directory)
        .output();
    std::fs::remove_dir_all(directory).unwrap();
    let output = result.unwrap();
    assert!(output.status.success(), "{output:?}");
    assert!(String::from_utf8_lossy(&output.stdout).contains("1 passed"));
}

/// Zero-valued operations must recognize equivalent rational spellings
/// without requiring a transcendental escape to stand in for proof.
#[test]
fn native_unary_zeros_follow_the_exact_input() {
    for operation in [
        ExprUnary::Negate,
        ExprUnary::Absolute,
        ExprUnary::Square,
        ExprUnary::Sqrt,
        ExprUnary::Cbrt,
        ExprUnary::RootN,
        ExprUnary::Sin,
        ExprUnary::Tan,
        ExprUnary::Asin,
        ExprUnary::Atan,
    ] {
        assert_eq!(expr_sign_unary(operation, "0/5", 3), 0, "{operation:?}");
    }
    for operation in [
        ExprUnary::Ln,
        ExprUnary::Log2,
        ExprUnary::Log10,
        ExprUnary::Acos,
    ] {
        assert_eq!(expr_sign_unary(operation, "5/5", 0), 0, "{operation:?}");
    }
    assert_eq!(expr_unary(ExprUnary::Acos, "5/5", 0), 0.0);
    assert_eq!(expr_sign_unary(ExprUnary::RootN, "0", 0), -2);
    assert!(expr_unary(ExprUnary::RootN, "0", 0).is_nan());
    assert_eq!(expr_sign_unary(ExprUnary::Cos, "0", 0), 1);
    assert_eq!(expr_sign_unary(ExprUnary::Exp, "0", 0), 1);
}

/// Incomplete fractions and zero denominators must never reach canonicalization.
/// Keep GMP's base detection, signed denominators and legitimate zeros.
#[test]
fn rational_text_must_parse_before_normalization() {
    use exactcore_hyper_comparison::complex;
    for bad in ["x", "", "1x", "1/", "0/0", "4/00", "7/-0", "1\0", "1\0/2"] {
        assert_eq!(rational::parts(bad).unwrap_err().status, -4, "{bad:?}");
        assert_eq!(rational::compare("0", bad).unwrap_err().status, -2);
        assert_eq!(
            rational::binary(Binary::Add, "1", bad).unwrap_err().status,
            -4
        );
        assert_eq!(
            rational::unary(Unary::Absolute, bad).unwrap_err().status,
            -4
        );
        assert_eq!(expr_floor_ceil(false, bad).unwrap_err().status, -4);
        assert_eq!(
            complex::binary(complex::Binary::Add, ("0", "0"), (bad, "1"))
                .unwrap_err()
                .status,
            -4
        );
        assert_eq!(complex::norm_squared(("1", bad)).unwrap_err().status, -4);
        assert!(expr_unary(ExprUnary::Negate, bad, 0).is_nan());
        assert!(expr_binary(ExprBinary::IntegerPower, "2", bad, 2).is_nan());
        assert_eq!(expr_sign_unary(ExprUnary::Sin, bad, 0), -2);
    }
    assert_eq!(
        rational::parts("0x10/02").unwrap(),
        ("8".into(), "1".into())
    );
    assert_eq!(rational::parts("3/-9").unwrap(), ("-1".into(), "3".into()));
    assert_eq!(rational::parts("0/7").unwrap(), ("0".into(), "1".into()));
}

/// Reject rational inputs outside the real operation's domain before
/// the pinned CORE implementation terminates the process.
#[test]
fn native_expression_domain_checks_precede_construction() {
    for (operation, text) in [
        (ExprUnary::Sqrt, "-1"),
        (ExprUnary::RootN, "-3"),
        (ExprUnary::Ln, "0"),
        (ExprUnary::Log2, "-1"),
        (ExprUnary::Log10, "0"),
        (ExprUnary::Asin, "-2"),
        (ExprUnary::Acos, "2"),
        (ExprUnary::Cot, "0"),
    ] {
        assert!(expr_unary(operation, text, 2).is_nan());
        assert_eq!(expr_sign_unary(operation, text, 2), -2);
    }
    assert!(expr_binary(ExprBinary::Divide, "1", "0", 0).is_nan());
    assert!(expr_binary(ExprBinary::IntegerPower, "0", "0", -1).is_nan());
    assert!(expr_binary(ExprBinary::IntegerPower, "1", "1", i64::MIN).is_nan());
    assert_eq!(expr_binary(ExprBinary::IntegerPower, "0", "0", 0), 1.0);
    assert_eq!(expr_unary(ExprUnary::RootN, "-8", 3), -2.0);
}

/// Round-trip integers across the old 65,535-digit payload boundary.
/// A paired result must preserve a large second component independently
/// of its small first component, even when fed back to the one-shot API.
#[test]
fn decimal_output_keeps_every_digit_across_the_old_limit() {
    for digits in [1_000, 65_535, 65_536] {
        let seven = "7".repeat(digits);
        let integer = rational::unary(Unary::Absolute, &seven).unwrap();
        assert_eq!(integer, seven);
        let fraction = rational::unary(Unary::Reciprocal, &integer).unwrap();
        assert_eq!(fraction, format!("1/{seven}"));
        let (num, den) = rational::parts(&fraction).unwrap();
        assert_eq!(num, "1");
        assert_eq!(den, seven);
        assert_eq!(
            rational::binary(Binary::Multiply, &fraction, &den).unwrap(),
            "1"
        );
    }
}
