//! Compare exact rational text, expression signs and integer rounding.
//! Floating-point agreement on the sampled elementary values supplies no
//! proof of expression equality. Run the native calls serially.

use exactcore_hyper_comparison::{
    OracleError,
    rational::{self, Binary, Unary},
    real::{self, Rounding},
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
        ("1/2", "2/4"),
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
            real::Binary::Add,
            "7/3",
            "-5/11",
            real("7/3") + real("-5/11"),
        ),
        (
            real::Binary::Subtract,
            "7/3",
            "-5/11",
            real("7/3") - real("-5/11"),
        ),
        (
            real::Binary::Multiply,
            "7/3",
            "-5/11",
            real("7/3") * real("-5/11"),
        ),
        (
            real::Binary::Divide,
            "7/3",
            "-5/11",
            (real("7/3") / real("-5/11")).unwrap(),
        ),
    ];
    for (operation, left, right, hyper) in binary_cases {
        assert_close(
            real::binary_projection(operation, left, right).unwrap(),
            real_f64(hyper),
            &format!("{operation:?}({left}, {right})"),
        );
    }
    for exponent in [5, -4] {
        assert_close(
            real::power_projection("7/3", exponent).unwrap(),
            real_f64(real("7/3").powi_i64(exponent).unwrap()),
            &format!("(7/3)^{exponent}"),
        );
    }
    assert_close(
        real::constant_projection(real::Constant::Pi).unwrap(),
        real_f64(Real::pi()),
        "pi",
    );
    assert_close(
        real::constant_projection(real::Constant::E).unwrap(),
        real_f64(Real::e()),
        "e",
    );

    let unary_cases: Vec<(real::Unary, &str, Real)> = vec![
        (real::Unary::Negate, "7/3", -real("7/3")),
        (real::Unary::Absolute, "-7/3", real("-7/3").abs()),
        (real::Unary::Sqrt, "2", real("2").sqrt().unwrap()),
        (real::Unary::Cbrt, "-8", real("-8").cbrt().unwrap()),
        (real::Unary::Root(4), "81", real("81").root_n(4).unwrap()),
        (real::Unary::Exp, "1/3", real("1/3").exp().unwrap()),
        (real::Unary::Ln, "7/3", real("7/3").ln().unwrap()),
        (real::Unary::Log2, "8", real("8").log2().unwrap()),
        (real::Unary::Log10, "1000", real("1000").log10().unwrap()),
        (real::Unary::Sin, "1/3", real("1/3").sin()),
        (real::Unary::Cos, "1/3", real("1/3").cos()),
        (real::Unary::Tan, "1/3", real("1/3").tan().unwrap()),
        (real::Unary::Asin, "1/3", real("1/3").asin().unwrap()),
        (real::Unary::Acos, "1/3", real("1/3").acos().unwrap()),
        (real::Unary::Atan, "1/3", real("1/3").atan().unwrap()),
        (
            real::Unary::Square,
            "-7/3",
            real("-7/3").powi_i64(2).unwrap(),
        ),
        (
            real::Unary::Exp2,
            "1/3",
            real("2").pow(real("1/3")).unwrap(),
        ),
        (
            real::Unary::Exp10,
            "1/3",
            real("10").pow(real("1/3")).unwrap(),
        ),
        (
            real::Unary::Cot,
            "1/3",
            (real("1/3").cos() / real("1/3").sin()).unwrap(),
        ),
    ];

    for (operation, input, hyper) in unary_cases {
        assert_close(
            real::unary_projection(operation, input).unwrap(),
            real_f64(hyper),
            &format!("{operation:?}({input})"),
        );
    }
}

#[test]
/// Check signs against independent expectations at a −128 refinement limit, then compare exact floor and ceiling text.
fn exact_real_sign_floor_and_ceil_match() {
    let sign_cases = [
        (real::Unary::Sqrt, "2", RealSign::Positive),
        (real::Unary::Negate, "7/3", RealSign::Negative),
        (real::Unary::Sin, "0", RealSign::Zero),
        (real::Unary::Ln, "1/2", RealSign::Negative),
        (real::Unary::Root(5), "-32", RealSign::Negative),
    ];
    for (operation, input, expected) in sign_cases {
        assert_eq!(
            real::sign(operation, input).unwrap(),
            expected,
            "CORE sign {operation:?}({input})"
        );

        let hyper = match operation {
            real::Unary::Sqrt => real(input).sqrt().unwrap(),
            real::Unary::Negate => -real(input),
            real::Unary::Sin => real(input).sin(),
            real::Unary::Ln => real(input).ln().unwrap(),
            real::Unary::Root(degree) => real(input).root_n(degree).unwrap(),
            _ => unreachable!(),
        };
        assert_eq!(hyper.refine_sign_until(-128), Some(expected));
    }

    for text in ["0", "1", "-1", "7/3", "-7/3", "1000000000001/10"] {
        let value = real(text);
        assert_eq!(
            real::round(Rounding::Floor, text).unwrap(),
            value.floor_certified().unwrap().to_string(),
            "floor({text})"
        );
        assert_eq!(
            real::round(Rounding::Ceil, text).unwrap(),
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
    assert_eq!(
        real::unary_projection(real::Unary::Negate, &tiny).unwrap(),
        0.0
    );
    assert_eq!(
        real::sign(real::Unary::Negate, &tiny).unwrap(),
        RealSign::Negative
    );
    assert_eq!(
        real::sign(real::Unary::Absolute, &tiny).unwrap(),
        RealSign::Positive
    );
    assert_eq!(
        real::sign(real::Unary::Root(0), "1").unwrap_err().status,
        -2
    );
}

/// Fractions on either side of an integer round to the same binary64
/// value. Integer rounding must retain the side and reverse it on negation.
#[test]
fn integer_bounds_survive_lost_fractional_bits() {
    let below = format!("{}/1{}", "9".repeat(100), "0".repeat(100));
    let above = format!("1{}1/1{}", "0".repeat(99), "0".repeat(100));
    for (input, floor, ceil) in [(&below, 0, 1), (&above, 1, 2)] {
        for (text, lo, hi) in [
            (input.clone(), floor.to_string(), ceil.to_string()),
            (
                format!("-{input}"),
                (-ceil).to_string(),
                (-floor).to_string(),
            ),
        ] {
            assert_eq!(real::round(Rounding::Floor, &text).unwrap(), lo);
            assert_eq!(real::round(Rounding::Ceil, &text).unwrap(), hi);
            let x = real(&text);
            assert_eq!(x.floor_certified().unwrap().to_string(), lo);
            assert_eq!(x.ceil_certified().unwrap().to_string(), hi);
        }
    }
}

/// Unary, binary and power queries must reject overflow before publishing
/// a projection. A subsequent valid call must still succeed.
#[test]
fn nonfinite_projections_are_failures() {
    let huge = format!("1{}", "0".repeat(400));
    assert_eq!(
        real::unary_projection(real::Unary::Absolute, &huge)
            .unwrap_err()
            .status,
        -7
    );
    assert_eq!(
        real::binary_projection(real::Binary::Add, &huge, "1")
            .unwrap_err()
            .status,
        -7
    );
    assert_eq!(real::power_projection("10", 400).unwrap_err().status, -7);
    assert_close(real::power_projection("10", 2).unwrap(), 100., "retry");
}

/// A direct CORE call can stall before returning an expression. Bound
/// the child so the failure stays local to this regression.
#[test]
fn arccosine_half_angle_avoids_recursion() {
    /// The child exercises both sides of the reduction threshold.
    const WORKER: &str = "CSGRS_CORE_ACOS_WORKER";
    if std::env::var_os(WORKER).is_some() {
        for (text, x) in [
            ("-1", -1.0_f64),
            ("-4/5", -0.8),
            ("-1/2", -0.5),
            ("1/2", 0.5),
            ("4/5", 0.8),
            ("1", 1.),
        ] {
            let angle = real::unary_projection(real::Unary::Acos, text).unwrap();
            assert_close(angle, x.acos(), text);
            assert_close(angle, real_f64(real(text).acos().unwrap()), text);
            assert_eq!(
                real::sign(real::Unary::Acos, text).unwrap(),
                if x == 1. {
                    RealSign::Zero
                } else {
                    RealSign::Positive
                }
            );
        }
        let near = "99999999999999999999/100000000000000000000";
        let angle = real::unary_projection(real::Unary::Acos, near).unwrap();
        // The next half-angle series term has relative size below 10^-20.
        assert_close(angle / 1e-10, std::f64::consts::SQRT_2, near);
        return;
    }
    let mut child = std::process::Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "arccosine_half_angle_avoids_recursion",
            "--test-threads=1",
        ])
        .env(WORKER, "1")
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    let start = std::time::Instant::now();
    while child.try_wait().unwrap().is_none() {
        if start.elapsed() > std::time::Duration::from_secs(10) {
            let _ = child.kill();
            child.wait().unwrap();
            panic!("arccosine regression timed out");
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    let output = child.wait_with_output().unwrap();
    let report = String::from_utf8_lossy(&output.stdout);
    assert!(
        output.status.success() && report.contains("1 passed"),
        "{report}"
    );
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
        let sign = real::sign(real::Unary::Ln, &near_one);
        assert!(
            matches!(
                sign,
                Ok(RealSign::Positive) | Err(OracleError { status: -3, .. })
            ),
            "positive logarithm or explicit refusal required, got {sign:?}"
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
        real::Unary::Negate,
        real::Unary::Absolute,
        real::Unary::Square,
        real::Unary::Sqrt,
        real::Unary::Cbrt,
        real::Unary::Root(3),
        real::Unary::Sin,
        real::Unary::Tan,
        real::Unary::Asin,
        real::Unary::Atan,
    ] {
        assert_eq!(
            real::sign(operation, "0/5").unwrap(),
            RealSign::Zero,
            "{operation:?}"
        );
    }
    for operation in [
        real::Unary::Ln,
        real::Unary::Log2,
        real::Unary::Log10,
        real::Unary::Acos,
    ] {
        assert_eq!(
            real::sign(operation, "5/5").unwrap(),
            RealSign::Zero,
            "{operation:?}"
        );
    }
    assert_eq!(
        real::unary_projection(real::Unary::Acos, "5/5").unwrap(),
        0.
    );
    assert_eq!(
        real::sign(real::Unary::Root(0), "0").unwrap_err().status,
        -2
    );
    assert_eq!(
        real::unary_projection(real::Unary::Root(0), "0")
            .unwrap_err()
            .status,
        -2
    );
    assert_eq!(
        real::sign(real::Unary::Cos, "0").unwrap(),
        RealSign::Positive
    );
    assert_eq!(
        real::sign(real::Unary::Exp, "0").unwrap(),
        RealSign::Positive
    );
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
        assert_eq!(real::round(Rounding::Floor, bad).unwrap_err().status, -4);
        assert_eq!(
            complex::binary(complex::Binary::Add, ("0", "0"), (bad, "1"))
                .unwrap_err()
                .status,
            -4
        );
        assert_eq!(complex::norm_squared(("1", bad)).unwrap_err().status, -4);
        assert_eq!(
            real::unary_projection(real::Unary::Negate, bad)
                .unwrap_err()
                .status,
            -4
        );
        assert_eq!(
            real::binary_projection(real::Binary::Add, "2", bad)
                .unwrap_err()
                .status,
            -4
        );
        assert_eq!(real::power_projection(bad, 2).unwrap_err().status, -4);
        assert_eq!(real::sign(real::Unary::Sin, bad).unwrap_err().status, -4);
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
        (real::Unary::Sqrt, "-1"),
        (real::Unary::Root(2), "-3"),
        (real::Unary::Ln, "0"),
        (real::Unary::Log2, "-1"),
        (real::Unary::Log10, "0"),
        (real::Unary::Asin, "-2"),
        (real::Unary::Acos, "2"),
        (real::Unary::Cot, "0"),
    ] {
        assert_eq!(
            real::unary_projection(operation, text).unwrap_err().status,
            -2
        );
        assert_eq!(real::sign(operation, text).unwrap_err().status, -2);
    }
    assert_eq!(
        real::binary_projection(real::Binary::Divide, "1", "0")
            .unwrap_err()
            .status,
        -2
    );
    assert_eq!(real::power_projection("0", -1).unwrap_err().status, -2);
    assert_eq!(
        real::power_projection("1", i64::MIN).unwrap_err().status,
        -2
    );
    assert_eq!(real::power_projection("0", 0).unwrap(), 1.);
    assert_eq!(
        real::unary_projection(real::Unary::Root(3), "-8").unwrap(),
        -2.
    );
}

/// Rust rejects hidden suffixes before calling C++. The native degree
/// and exponent guards then run before parsing the rational operand.
#[test]
fn invalid_parameter_and_literal_precedence() {
    for (text, status) in [("1/0", -2), ("1\0/0", -4)] {
        let root = real::Unary::Root(0);
        assert_eq!(real::sign(root, text).unwrap_err().status, status);
        assert_eq!(
            real::unary_projection(root, text).unwrap_err().status,
            status
        );
        assert_eq!(
            real::power_projection(text, i64::MIN).unwrap_err().status,
            status
        );
    }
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
