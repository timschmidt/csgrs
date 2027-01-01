//! Cross-check exact polynomial arithmetic, elimination and real-root isolation against exactCorelib.
//! Ignored witnesses exercise the standard resultant and discriminant conventions.

use exactcore_hyper_comparison::polynomial::{
    self, Binary, Degree, Eliminate,
    RealRootCount::{Finite, Infinite},
};
use hyperlimit::PredicatePolicy;
use hyperreal::{Rational, Real};
use hypersolve::{
    BivariatePolynomial, CurveIntersectionResultantConfig, CurveIntersectionResultantStatus,
    CurveResultantParameter, Expr, Problem, RootIsolationStatus, SymbolId,
    isolate_univariate_polynomial_expr, polynomial_has_one_distinct_root_in_open_interval,
    resultant_bivariate_polynomial_system, resultant_univariate_polynomials, square_free_part,
    subresultant_chain_univariate_polynomials,
};
use proptest::prelude::*;

/// Parse an exact rational returned by the C++ bridge, reporting the offending text on failure.
fn rational(text: &str) -> Rational {
    text.parse()
        .unwrap_or_else(|error| panic!("failed to parse {text:?}: {error:?}"))
}

/// Embed a signed fixture integer exactly in the scalar used by Hypersolve.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Embed all power-basis coefficients exactly, retaining order and trailing zeros.
fn reals(coefficients: &[i64]) -> Vec<Real> {
    coefficients.iter().copied().map(real).collect()
}

/// Compare the rational printed by the bridge with the exact scalar at the named fixture step.
fn assert_core_equals_real(core: String, hyper: &Real, context: &str) {
    let core = rational(&core);
    assert_eq!(
        hyper, &core,
        "{context}: exactCore={core}, Hyperreal={hyper:?}"
    );
}

/// Evaluate ascending integer coefficients at an integer argument using exact scalar arithmetic.
fn eval_i64(coefficients: &[i64], x: i64) -> Real {
    Real::eval_poly(&reals(coefficients), &real(x))
}

/// Add fixture coefficients by power, treating absent high powers as zero.
fn add(left: &[i64], right: &[i64]) -> Vec<i64> {
    let mut result = vec![0; left.len().max(right.len())];
    for (index, value) in left.iter().enumerate() {
        result[index] += value;
    }
    for (index, value) in right.iter().enumerate() {
        result[index] += value;
    }
    result
}

/// Subtract the right coefficient at each power, padding the shorter fixture with zeros.
fn subtract(left: &[i64], right: &[i64]) -> Vec<i64> {
    let mut result = vec![0; left.len().max(right.len())];
    for (index, value) in left.iter().enumerate() {
        result[index] += value;
    }
    for (index, value) in right.iter().enumerate() {
        result[index] -= value;
    }
    result
}

/// Convolve two nonempty fixture polynomials whose sums of coefficient products fit in i64.
fn multiply(left: &[i64], right: &[i64]) -> Vec<i64> {
    let mut result = vec![0; left.len() + right.len() - 1];
    for (left_index, left_value) in left.iter().enumerate() {
        for (right_index, right_value) in right.iter().enumerate() {
            result[left_index + right_index] += left_value * right_value;
        }
    }
    result
}

/// Differentiate ascending coefficients repeatedly, representing the derivative of a constant as `[0]`.
fn derivative(mut coefficients: Vec<i64>, order: u32) -> Vec<i64> {
    for _ in 0..order {
        coefficients = coefficients
            .iter()
            .enumerate()
            .skip(1)
            .map(|(power, coefficient)| coefficient * power as i64)
            .collect();
        if coefficients.is_empty() {
            coefficients.push(0);
        }
    }
    coefficients
}

/// Build a univariate Horner expression over the supplied symbol for the isolation API.
fn polynomial_expr(coefficients: &[i64], symbol: &Expr) -> Expr {
    coefficients
        .iter()
        .rev()
        .fold(Expr::zero(), |accumulator, coefficient| {
            accumulator * symbol.clone() + Expr::int(*coefficient)
        })
}

/// Compare integer-point arithmetic and outer-after-inner composition using exact rational values.
#[test]
fn evaluation_addition_subtraction_multiplication_and_composition_match() {
    let tables = [
        (vec![3], vec![-7, 2], -4),
        (vec![-6, 11, -6, 1], vec![2, -3, 1], 5),
        (vec![9, 0, -4, 0, 1], vec![-2, 0, 3], -3),
    ];

    for (left, right, x) in tables {
        assert_core_equals_real(
            polynomial::eval(&left, x).unwrap(),
            &eval_i64(&left, x),
            "polynomial evaluation",
        );
        for (operation, coefficients, name) in [
            (Binary::Add, add(&left, &right), "addition"),
            (Binary::Subtract, subtract(&left, &right), "subtraction"),
            (Binary::Multiply, multiply(&left, &right), "multiplication"),
        ] {
            assert_core_equals_real(
                polynomial::binary_eval(operation, &left, &right, x).unwrap(),
                &eval_i64(&coefficients, x),
                name,
            );
        }

        let inner = eval_i64(&right, x);
        let composed = Real::eval_poly(&reals(&left), &inner);
        assert_core_equals_real(
            polynomial::binary_eval(Binary::Compose, &left, &right, x).unwrap(),
            &composed,
            "Horner composition",
        );
    }
}

/// Compare derivative orders zero through seven on a quintic, including its vanishing higher derivatives.
#[test]
fn iterated_derivatives_match() {
    let coefficients = [17, -5, 0, 7, -3, 2];
    for order in 0..=7 {
        for x in [-4, -1, 0, 2, 9] {
            let expected = eval_i64(&derivative(coefficients.to_vec(), order), x);
            assert_core_equals_real(
                polynomial::derivative_eval(&coefficients, order, x).unwrap(),
                &expected,
                &format!("derivative order {order} at {x}"),
            );
        }
    }
}

/// Check the ordinary pseudo-remainder against the negated first Hypersolve remainder at three integers.
#[test]
fn pseudo_remainder_value_matches_hypersolve_chain_first_step() {
    let cases = [
        (vec![-1, 0, 0, 1], vec![-1, 0, 1]),
        (vec![2, -3, 0, 2], vec![1, -1, 1]),
        (vec![-6, 11, -6, 1], vec![-2, 1]),
    ];
    for (left, right) in cases {
        let chain =
            subresultant_chain_univariate_polynomials(&reals(&left), &reals(&right), -128).unwrap();
        let signed_hyper_remainder = &chain.steps[0].remainder;
        for x in [-3, 0, 4] {
            // hypersolve stores the negated pseudo-remainder as the next PRS row.
            let expected = -Real::eval_poly(signed_hyper_remainder, &real(x));
            assert_core_equals_real(
                polynomial::binary_eval(Binary::PseudoRemainder, &left, &right, x).unwrap(),
                &expected,
                "pseudo-remainder",
            );
        }
    }
}

/// Check the bridge’s opposite sign on nonconstant inputs, including a pair with a common root.
#[test]
fn univariate_resultants_match_after_the_documented_argument_orientation() {
    let cases = [
        (vec![-2, 1], vec![-5, 1]),
        (vec![-1, 0, 1], vec![-1, 1]),
        (vec![2, -3, 0, 2], vec![1, 4, -2]),
        (vec![-6, 11, -6, 1], vec![2, 0, 1]),
    ];

    for (left, right) in cases {
        let core = polynomial::resultant(&left, &right).unwrap();
        let hyper = resultant_univariate_polynomials(&reals(&left), &reals(&right), -128)
            .unwrap()
            .resultant;
        // These fixtures agree after correcting the sign of the bridge result.
        let core_orientation = -hyper;
        assert_core_equals_real(core, &core_orientation, "univariate resultant");
    }
}

/// Check GCD degrees from terminal chain members and square-free degrees for repeated and simple factors.
#[test]
fn gcd_and_square_free_degrees_match() {
    let gcd_cases = [
        (vec![-1, 0, 1], vec![-1, 1]),
        (vec![-6, 11, -6, 1], vec![2, -3, 1]),
        (vec![1, 0, 1], vec![-1, 1]),
        (vec![0, 0, 1], vec![0, 1]),
    ];
    for (left, right) in gcd_cases {
        let hyper =
            subresultant_chain_univariate_polynomials(&reals(&left), &reals(&right), -128).unwrap();
        assert_eq!(
            polynomial::gcd_degree(&left, &right),
            Ok(Degree::Finite(hyper.last_nonzero_degree)),
            "GCD degree for {left:?}, {right:?}",
        );
    }

    let square_free_cases = [
        vec![-6, 11, -6, 1],
        vec![-4, 0, 3, 1], // (x - 1) (x + 2)^2
        vec![1, -4, 6, -4, 1],
        vec![1, 0, 1],
    ];
    for coefficients in square_free_cases {
        let hyper = square_free_part(reals(&coefficients), PredicatePolicy::STRICT).unwrap();
        assert_eq!(
            polynomial::square_free_degree(&coefficients),
            Ok(Degree::Finite(hyper.len() - 1)),
            "square-free degree for {coefficients:?}",
        );
    }
}

/// Compare distinct real-root counts and check that each bridge interval overlaps a Hyper interval after binary64 projection.
#[test]
fn sturm_root_counts_and_isolating_intervals_match() {
    let cases = [
        (vec![-2, 0, 1], 2),
        (vec![-2, 0, 0, 1], 1),
        (vec![-6, 11, -6, 1], 3),
        (vec![1, 0, 1], 0),
    ];

    for (coefficients, expected_distinct_roots) in cases {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", Real::zero());
        let report = isolate_univariate_polynomial_expr(
            0,
            &polynomial_expr(&coefficients, &x),
            &problem,
            PredicatePolicy::APPROXIMATE_512,
        );
        assert!(
            matches!(
                report.status,
                RootIsolationStatus::Isolated
                    | RootIsolationStatus::MultipleRoot
                    | RootIsolationStatus::NoRealRoots
            ),
            "unexpected isolation result for {coefficients:?}: {report:?}",
        );
        assert_eq!(report.intervals.len(), expected_distinct_roots);
        assert_eq!(
            polynomial::root_count(&coefficients),
            Ok(Finite(expected_distinct_roots)),
            "root count for {coefficients:?}",
        );

        let core_intervals = polynomial::root_interval_projections(&coefficients).unwrap();
        assert_eq!(core_intervals.len(), report.intervals.len());
        for [lower, upper] in core_intervals {
            assert!(lower <= upper && lower.is_finite() && upper.is_finite());
            assert!(
                report.intervals.iter().any(|interval| {
                    let hyper_lower = interval.lower.to_f64_lossy().unwrap();
                    let hyper_upper = interval.upper.to_f64_lossy().unwrap();
                    hyper_lower <= upper && lower <= hyper_upper
                }),
                "CORE interval ({lower}, {upper}) did not overlap a Hyper interval: {:?}",
                report.intervals,
            );
        }
    }
}

/// Count roots of x²−2 between integer nonroots and check the strict one-root predicate on zero- and one-root intervals.
#[test]
fn sturm_integer_interval_counts_match_hyper_open_interval_certification() {
    let coefficients = [-2, 0, 1];
    for (lower, upper, count) in [(-4, -2, 0), (-2, 0, 1), (0, 2, 1), (-4, 4, 2)] {
        assert_eq!(
            polynomial::root_count_interval(&coefficients, lower, upper),
            Ok(Finite(count))
        );
        if count <= 1 {
            assert_eq!(
                polynomial_has_one_distinct_root_in_open_interval(
                    &reals(&coefficients),
                    &real(lower),
                    &real(upper),
                    PredicatePolicy::STRICT,
                ),
                Some(count == 1),
            );
        }
    }
}

/// Evaluate u−t on an integer grid and compare both coordinate eliminations against u+t−1 at four retained values.
#[test]
fn bivariate_evaluation_and_resultant_specializations_match() {
    // Coefficients are [first power][second power], each axis ascending.
    let left_flat = [0, 1, -1, 0]; // u - t
    let right_flat = [-1, 1, 1, 0]; // u + t - 1
    let left = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1), real(0)]]);
    let right = BivariatePolynomial::new(vec![vec![real(-1), real(1)], vec![real(1), real(0)]]);

    for first in [-3, 0, 2, 7] {
        for second in [-2, 1, 5] {
            let hyper = Real::eval_poly(
                &left
                    .coefficients
                    .iter()
                    .map(|row| Real::eval_poly(row, &real(second)))
                    .collect::<Vec<_>>(),
                &real(first),
            );
            assert_core_equals_real(
                polynomial::bivariate_eval(&left_flat, 2, 2, first, second).unwrap(),
                &hyper,
                "bivariate evaluation",
            );
        }
    }

    for (eliminate, retained_parameter) in [
        (Eliminate::Y, CurveResultantParameter::First),
        (Eliminate::X, CurveResultantParameter::Second),
    ] {
        let report = resultant_bivariate_polynomial_system(
            &left,
            &right,
            retained_parameter,
            CurveIntersectionResultantConfig::default(),
        );
        assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
        for retained_value in [-4, 0, 2, 9] {
            let hyper = Real::eval_poly(&report.resultant_coefficients, &real(retained_value));
            assert_core_equals_real(
                polynomial::bivariate_resultant_eval(
                    eliminate,
                    &left_flat,
                    &right_flat,
                    2,
                    2,
                    retained_value,
                )
                .unwrap(),
                &hyper,
                "bivariate resultant specialization",
            );
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig {
        failure_persistence: Some(Box::new(proptest::test_runner::FileFailurePersistence::WithSource(
            "proptest-regressions",
        ))),
        ..ProptestConfig::with_cases(128)
    })]

    /// Compare bounded integer polynomials and their first four derivative orders with the bridge.
    #[test]
    fn polynomial_evaluation_and_derivative_properties_match(
        coefficients in prop::collection::vec(-50_i64..=50, 1..8),
        x in -8_i64..=8,
        order in 0_u32..=4,
    ) {
        let hyper = eval_i64(&coefficients, x);
        let core = polynomial::eval(&coefficients, x).unwrap();
        prop_assert_eq!(hyper, rational(&core));

        let hyper_derivative = eval_i64(&derivative(coefficients.clone(), order), x);
        let core_derivative = polynomial::derivative_eval(&coefficients, order, x).unwrap();
        prop_assert_eq!(hyper_derivative, rational(&core_derivative));
    }

    /// Compare signed elimination of two generated degree-one inputs, requiring both leading coefficients to be nonzero.
    #[test]
    fn linear_resultants_match_exactcore_argument_orientation(
        a0 in -100_i64..=100,
        a1 in -100_i64..=100,
        b0 in -100_i64..=100,
        b1 in -100_i64..=100,
    ) {
        prop_assume!(a1 != 0 && b1 != 0);
        let left = [a0, a1];
        let right = [b0, b1];
        let hyper = resultant_univariate_polynomials(&reals(&left), &reals(&right), -128)
            .unwrap()
            .resultant;
        let core = polynomial::resultant(&left, &right).unwrap();
        prop_assert_eq!(-hyper, rational(&core));
    }
}

/// Replay x and 1−x from `polynomial.proptest-regressions`. The linear
/// Sylvester determinant is a₁b₀ − a₀b₁. Swapping the rows reverses its sign.
#[test]
fn ordered_linear_resultants_use_the_sylvester_sign() {
    for (left, right, expected) in [
        ([0, 1], [1, -1], 1),
        ([1, -1], [0, 1], -1),
        ([-2, 1], [-5, 1], -3),
    ] {
        let report = resultant_univariate_polynomials(&reals(&left), &reals(&right), -128).unwrap();
        assert_eq!(report.sylvester_dimension, 2);
        assert_eq!(report.resultant, real(expected));
        let core = polynomial::resultant(&left, &right).unwrap();
        assert_core_equals_real(core, &real(-expected), "opposite linear sign");
    }
}

/// The two roots of x²−2 each contribute a factor of 3. The even degree
/// gives the same product when the constant is the first argument.
#[test]
fn constant_resultant_counts_both_quadratic_roots() {
    let quadratic = reals(&[-2, 0, 1]);
    let constant = reals(&[3]);
    for (left, right) in [(&quadratic, &constant), (&constant, &quadratic)] {
        let report = resultant_univariate_polynomials(left, right, -128).unwrap();
        assert_eq!(report.resultant, real(9));
    }
}

/// The repeated zero of x² contributes the constant value of x³+2 twice to the resultant.
#[test]
fn repeated_root_contributes_its_full_multiplicity_to_the_resultant() {
    let report =
        resultant_univariate_polynomials(&reals(&[2, 0, 0, 1]), &reals(&[0, 0, 1]), -128).unwrap();
    assert_eq!(report.resultant, real(4));
}

/// Detect loss of magnitude even after allowing either resultant sign convention.
#[test]
#[ignore = "exactCore returns 2 for Res(x³+2, x²), whose magnitude is 4"]
fn nonconstant_resultant_preserves_multiplicity_after_sign_adaptation() {
    let core = rational(&polynomial::resultant(&[2, 0, 0, 1], &[0, 0, 1]).unwrap());
    assert_eq!(Real::from(core).abs(), real(4));
}

/// Record the bridge’s sign discrepancy on the ordered pair x−2 and x−5.
#[test]
#[ignore = "exactCore res() negates the standard nonconstant resultant orientation"]
fn univariate_resultant_matches_the_standard_sylvester_orientation() {
    let left = [-2, 1];
    let right = [-5, 1];
    let core = polynomial::resultant(&left, &right).unwrap();
    let hyper = resultant_univariate_polynomials(&reals(&left), &reals(&right), -128)
        .unwrap()
        .resultant;
    assert_core_equals_real(core, &hyper, "standard resultant orientation");
}

/// Match the three ordered projected pairs to the independent integer roots 1, 2, and 3.
#[test]
fn exactcore_sturm_counts_three_simple_integer_roots() {
    let coefficients = [-6, 11, -6, 1];
    assert_eq!(polynomial::root_count(&coefficients), Ok(Finite(3)));
    let intervals = polynomial::root_interval_projections(&coefficients).unwrap();
    let roots = [1.0, 2.0, 3.0];
    assert_eq!(intervals.len(), roots.len());
    for ([lower, upper], expected) in intervals.into_iter().zip(roots) {
        assert!(lower.is_finite() && upper.is_finite());
        for root in roots {
            assert_eq!(lower <= root && root <= upper, root == expected);
        }
    }
}

/// Record the bridge’s discrepancy for the resultant of x²−2 and 3, whose exact value is 9.
#[test]
#[ignore = "exactCore returns 3 for Res(x²−2, 3), whose standard value is 9"]
fn constant_polynomial_resultant_uses_the_standard_convention() {
    let left = [-2, 0, 1];
    let right = [3];
    let core = polynomial::resultant(&left, &right).unwrap();
    let hyper = resultant_univariate_polynomials(&reals(&left), &reals(&right), -128)
        .unwrap()
        .resultant;
    assert_core_equals_real(core, &hyper, "constant resultant");
}

/// Record the difference between the bridge’s proxy and the signed, normalized discriminant of x³−2.
#[test]
#[ignore = "exactCore disc() is explicitly a cheap resultant proxy and omits normalization"]
fn polynomial_discriminant_matches_the_standard_definition() {
    // x^3 - 2 has discriminant -108.
    let coefficients = [-2, 0, 0, 1];
    let derivative = [0, 0, 3];
    let resultant =
        resultant_univariate_polynomials(&reals(&coefficients), &reals(&derivative), -128)
            .unwrap()
            .resultant;
    let standard_discriminant = -resultant;
    assert_core_equals_real(
        polynomial::discriminant_proxy(&coefficients).unwrap(),
        &standard_discriminant,
        "cubic discriminant",
    );
}

/// Pin the monic benchmark and distinguish the proxy on two other cubics.
/// The standard discriminants are 4, 64 and −108 respectively.
#[test]
fn native_discriminant_agreement_is_specific_to_the_benchmark_cubic() {
    assert_eq!(
        polynomial::discriminant_proxy(&[-6, 11, -6, 1]).unwrap(),
        "4"
    );
    assert_eq!(
        polynomial::discriminant_proxy(&[-12, 22, -12, 2]).unwrap(),
        "128"
    );
    assert_eq!(
        polynomial::discriminant_proxy(&[-2, 0, 0, 1]).unwrap(),
        "-18"
    );
}

/// Pseudo-division by an all-zero divisor has no quotient/remainder contract.
/// Leading zero padding on a genuine divisor must preserve the remainder.
#[test]
fn pseudo_division_rejects_zero_and_contracts_padded_divisors() {
    let p = [-6, 11, -6, 1];
    for divisor in [&[0][..], &[0, 0, 0][..]] {
        let error = polynomial::binary_eval(Binary::PseudoRemainder, &p, divisor, 7).unwrap_err();
        assert_eq!(error.status, -3);
        assert_eq!(error.operation, "polynomial_binary_eval");
    }
    for divisor in [&[1, 0, 1][..], &[1, 0, 1, 0, 0][..]] {
        assert_eq!(
            polynomial::binary_eval(Binary::PseudoRemainder, &p, divisor, 7).unwrap(),
            "70"
        );
    }
}

/// The old exact factor hides the sign of the first signed remainder.
/// With x²+1 as divisor, p = (x−6)(x²+1) + 10x. The stored row is −10x.
#[test]
fn signed_remainder_needs_a_nonzero_witness() {
    let p = [-6, 11, -6, 1];
    for (q, value) in [([2, -3, 1], 0), ([1, 0, 1], 70)] {
        let chain =
            subresultant_chain_univariate_polynomials(&reals(&p), &reals(&q), -128).unwrap();
        let step = &chain.steps[0];
        assert_eq!(step.zero_remainder, value == 0);
        assert_eq!(Real::eval_poly(&step.remainder, &real(7)), real(-value));
        assert_eq!(
            polynomial::binary_eval(Binary::PseudoRemainder, &p, &q, 7).unwrap(),
            value.to_string()
        );
    }
}

/// For (2x²+1)/(2x), CORE cancels the divisible leading term directly.
/// The fraction-free step scales the dividend by two before cancellation.
#[test]
fn nonmonic_remainders_can_have_different_scales() {
    let (p, q) = ([1, 0, 2], [0, 2]);
    let chain = subresultant_chain_univariate_polynomials(&reals(&p), &reals(&q), -128).unwrap();
    assert_eq!(chain.steps[0].remainder, [real(-2)]);
    assert_eq!(
        polynomial::binary_eval(Binary::PseudoRemainder, &p, &q, 7).unwrap(),
        "1"
    );
}

/// Eliminating u from u−t and u+t−1 yields 2t−1. Specialize at 7
/// to distinguish the linear polynomial from the observed scalar.
#[test]
fn bivariate_elimination_preserves_the_retained_parameter() {
    let p = [0, 1, -1, 0];
    let q = [-1, 1, 1, 0];
    assert_eq!(polynomial::bivariate_eval(&p, 2, 2, 3, 7).unwrap(), "4");
    assert_eq!(
        polynomial::bivariate_resultant_eval(Eliminate::Y, &p, &q, 2, 2, 7).unwrap(),
        "13"
    );
}

/// Eliminate u from ((v−1)u + v+1)² and vu + 6 before specializing v.
/// The determinant (6(v−1) − v(v+1))² has double roots at 2 and 3.
/// Retaining the second axis negates both equations in Hypersolve.
/// Its three Sylvester rows then contribute a minus sign. Check the
/// signed coefficients and the degree drops at v = 0 and v = 1.
#[test]
fn bivariate_resultant_keeps_multiplicity_before_specialization() {
    let linear = [6, 0, 0, 0, 1, 0, 0, 0, 0];
    for (axis, retained, square) in [
        (
            Eliminate::Y,
            CurveResultantParameter::First,
            [1, -2, 1, 2, 0, -2, 1, 2, 1],
        ),
        (
            Eliminate::X,
            CurveResultantParameter::Second,
            [1, 2, 1, -2, 0, 2, 1, -2, 1],
        ),
    ] {
        for (left, right) in [(&square, &linear), (&linear, &square)] {
            let grid = |data: &[i64; 9]| {
                BivariatePolynomial::new(
                    data.as_chunks::<3>()
                        .0
                        .iter()
                        .map(|row| reals(row))
                        .collect(),
                )
            };
            let report = resultant_bivariate_polynomial_system(
                &grid(left),
                &grid(right),
                retained,
                CurveIntersectionResultantConfig::default(),
            );
            assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
            assert_eq!(report.retained_parameter, retained);
            let orientation = match retained {
                CurveResultantParameter::First => 1,
                CurveResultantParameter::Second => -1,
            };
            assert_eq!(
                report.resultant_coefficients,
                [36, -60, 37, -10, 1].map(|c| real(orientation * c))
            );
            for v in [-1_i64, 0, 1, 2, 3, 7] {
                let expected = ((v - 2) * (v - 3)).pow(2);
                assert_eq!(
                    Real::eval_poly(&report.resultant_coefficients, &real(v)),
                    real(orientation * expected)
                );
                assert_eq!(
                    polynomial::bivariate_resultant_eval(axis, left, right, 3, 3, v).unwrap(),
                    expected.to_string()
                );
            }
        }
    }
}

/// For f = v − u² and g = u − 1, eliminating u gives f(1,v) = v − 1
/// in either argument order. Keep the missing linear term and pad both
/// axes with high zeros to distinguish a stride error from a sign error.
#[test]
fn rectangular_elimination_preserves_zero_rows_and_axis_order() {
    for (axis, nx, ny, f, g) in [
        (
            Eliminate::X,
            4,
            3,
            [0, 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 0],
            [-1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0],
        ),
        (
            Eliminate::Y,
            3,
            4,
            [0, 0, -1, 0, 1, 0, 0, 0, 0, 0, 0, 0],
            [-1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        ),
    ] {
        for v in [-3, 1, 7] {
            let (x, y) = match axis {
                Eliminate::X => (2, v),
                Eliminate::Y => (v, 2),
            };
            assert_eq!(
                polynomial::bivariate_eval(&f, nx, ny, x, y).unwrap(),
                (v - 4).to_string()
            );
            for (left, right) in [(&f, &g), (&g, &f)] {
                assert_eq!(
                    polynomial::bivariate_resultant_eval(axis, left, right, nx, ny, v).unwrap(),
                    (v - 1).to_string()
                );
            }
        }
    }
}

/// CORE's sparse pseudo-quotient loses missing powers (upstream R7).
/// Elimination only needs its leading coefficient here. For a monic
/// cubic f with f(0) = 1, Res(f, y) = −f(0) = −1. Reversing the operands
/// multiplies the determinant by (−1)³. Check both coordinate orders.
#[test]
fn sparse_quotient_gaps_preserve_the_resultant() {
    let linear = [0, 1, 0, 0];
    for cubic in [[1, 0, 0, 1], [1, 1, 0, 1], [1, 1, 1, 1]] {
        for (left, right, expected) in [(&cubic, &linear, -1), (&linear, &cubic, 1)] {
            let report = resultant_bivariate_polynomial_system(
                &BivariatePolynomial::new(vec![reals(left)]),
                &BivariatePolynomial::new(vec![reals(right)]),
                CurveResultantParameter::First,
                CurveIntersectionResultantConfig::default(),
            );
            assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
            assert_eq!(report.resultant_coefficients, [real(expected)]);
            for (axis, nx, ny) in [(Eliminate::X, 4, 1), (Eliminate::Y, 1, 4)] {
                assert_eq!(
                    polynomial::bivariate_resultant_eval(axis, left, right, nx, ny, 7).unwrap(),
                    expected.to_string()
                );
            }
        }
    }
}

/// CORE reduces both arguments of resY in place. Without per-call
/// copies, the fixed system returns 13 once and then zero. Cover both
/// successive iterations in a batch and reuse of the same handle.
#[test]
fn retained_bivariate_elimination_restarts_from_both_inputs() {
    let mut fixture =
        exactcore_hyper_comparison::PreparedBenchmark::new("bivariate.eliminate_second_at_7")
            .unwrap();
    fixture.run_iterations(1).unwrap();
    fixture.run_iterations(3).unwrap();
    fixture.run_iterations(1).unwrap();
}

/// A derivative past the stored degree is zero even at the maximum
/// order. The adapter must stop after the polynomial is exhausted.
#[test]
fn derivative_order_above_the_degree_is_bounded() {
    assert_eq!(
        polynomial::derivative_eval(&[1, 2, 3], u32::MAX, 7).unwrap(),
        "0"
    );
    assert_eq!(polynomial::derivative_eval(&[0, 0], 0, 7).unwrap(), "0");
}

/// The singleton root of r−x must survive the full i64 domain, including
/// values where a 32-bit mantissa can move the endpoint by one or more units.
#[test]
fn closed_integer_bounds_preserve_low_bits() {
    for root in [i64::MIN, i64::MIN + 1, -4294967297, 4294967297, i64::MAX] {
        let p = [root, -1];
        for x in [root.saturating_sub(1), root, root.saturating_add(1)] {
            assert_eq!(
                polynomial::root_count_interval(&p, x, x),
                Ok(Finite(usize::from(x == root))),
                "{root}, {x}"
            );
            assert_eq!(
                polynomial::root_count_interval(&p, x.min(root), x.max(root)),
                Ok(Finite(1))
            );
        }
    }
}

/// All reals solve 0=0. Intersecting with a singleton leaves exactly one.
/// A nonzero constant, a repeated root and invalid queries have distinct outcomes.
#[test]
fn sturm_domains_and_multiplicity() {
    for zero in [&[0][..], &[0, 0, 0]] {
        assert_eq!(polynomial::root_count(zero), Ok(Infinite));
        assert_eq!(polynomial::root_count_interval(zero, 6, 7), Ok(Infinite));
        assert_eq!(polynomial::root_count_interval(zero, 7, 7), Ok(Finite(1)));
        assert_eq!(
            polynomial::root_interval_projections(zero)
                .unwrap_err()
                .status,
            -7
        );
    }
    for p in [&[7][..], &[7, 0, 0], &[1, 0, 1]] {
        assert_eq!(polynomial::root_count(p), Ok(Finite(0)));
        assert!(polynomial::root_interval_projections(p).unwrap().is_empty());
    }
    let repeated = [1, -2, 1, 0];
    assert_eq!(polynomial::root_count(&repeated), Ok(Finite(1)));
    assert_eq!(
        polynomial::root_count_interval(&repeated, 1, 1),
        Ok(Finite(1))
    );
    let pairs = polynomial::root_interval_projections(&repeated).unwrap();
    assert_eq!(pairs.len(), 1);
    assert!(pairs[0][0] <= 1.0 && 1.0 <= pairs[0][1]);
    for error in [
        polynomial::root_count(&[]).unwrap_err(),
        polynomial::root_count_interval(&[], 0, 1).unwrap_err(),
        polynomial::root_count_interval(&[0], 1, 0).unwrap_err(),
        polynomial::root_interval_projections(&[]).unwrap_err(),
    ] {
        assert_eq!(error.status, -1);
    }
}

/// For x⁴−2(ax−1)² with a=10⁹ the signs at −∞, 0, 1/a, 2/a, +∞
/// alternate. Degree four forces four distinct roots. The two middle
/// isolators project to the same singleton, so equality cannot deduplicate.
#[test]
fn coincident_projections_preserve_both_roots() {
    let a = 1_000_000_000;
    let p = [-2, 4 * a, -2 * a * a, 0, 1];
    assert_eq!(polynomial::root_count(&p), Ok(Finite(4)));
    let pairs = polynomial::root_interval_projections(&p).unwrap();
    assert_eq!(pairs.len(), 4);
    assert_eq!(pairs[1], [1.0e-9; 2]);
    assert_eq!(pairs[2], pairs[1]);
}

/// On the untrimmed native path, the same extra zeros prevent
/// pseudo-division from advancing and can crash recursive GCD and res.
#[test]
fn trailing_zeros_preserve_polynomial_reduction() {
    let p = [-1, 0, 1, 0, 0];
    let q = [-1, 1, 0, 0, 0];
    for a in [&p[..3], &p[..]] {
        for b in [&q[..2], &q[..]] {
            // x² − 1 = (x − 1)(x + 1).
            assert_eq!(
                polynomial::binary_eval(Binary::PseudoRemainder, a, b, 7).unwrap(),
                "0"
            );
            for (left, right) in [(a, b), (b, a)] {
                assert_eq!(polynomial::gcd_degree(left, right), Ok(Degree::Finite(1)));
                assert_eq!(polynomial::resultant(left, right).unwrap(), "0");
            }
            assert_eq!(polynomial::square_free_degree(b), Ok(Degree::Finite(1)));
            assert_eq!(polynomial::root_count(a), Ok(Finite(2)));
            assert_eq!(polynomial::root_count_interval(b, 1, 1), Ok(Finite(1)));
        }
    }
    // A repeated factor changes the square-free degree. Leading
    // storage zeros must have no effect on either query.
    let repeated = [1, -2, 1, 0, 0];
    assert_eq!(
        polynomial::square_free_degree(&repeated),
        Ok(Degree::Finite(1))
    );
    assert_eq!(polynomial::gcd_degree(&p, &repeated), Ok(Degree::Finite(1)));
    assert_eq!(polynomial::discriminant_proxy(&repeated).unwrap(), "0");
}

/// Malformed coefficient spans are errors even when the algebraic
/// answer would otherwise be known from the other operand.
#[test]
fn empty_coefficients_are_invalid() {
    for answer in [
        polynomial::eval(&[], 0),
        polynomial::derivative_eval(&[], u32::MAX, 1),
        polynomial::binary_eval(Binary::Multiply, &[], &[0], 1),
        polynomial::binary_eval(Binary::PseudoRemainder, &[1], &[], 1),
        polynomial::resultant(&[0], &[]),
        polynomial::resultant(&[], &[0]),
        polynomial::discriminant_proxy(&[]),
    ] {
        assert_eq!(answer.unwrap_err().status, -1);
    }
    for answer in [
        polynomial::gcd_degree(&[1], &[]),
        polynomial::gcd_degree(&[], &[1]),
        polynomial::square_free_degree(&[]),
    ] {
        assert_eq!(answer.unwrap_err().status, -1);
    }
}

/// Degree zero belongs to nonzero constants. The zero polynomial
/// has its own degree result and remains a valid operand.
#[test]
fn zero_polynomial_is_distinct_from_a_constant() {
    for zero in [&[0][..], &[0, 0, 0]] {
        assert_eq!(
            polynomial::gcd_degree(zero, zero),
            Ok(Degree::ZeroPolynomial)
        );
        assert_eq!(
            polynomial::square_free_degree(zero),
            Ok(Degree::ZeroPolynomial)
        );
        for (a, b) in [(zero, &[1, 2, 0][..]), (&[1, 2, 0][..], zero)] {
            assert_eq!(polynomial::gcd_degree(a, b), Ok(Degree::Finite(1)));
            assert_eq!(
                polynomial::binary_eval(Binary::Multiply, a, b, 5).unwrap(),
                "0"
            );
        }
        assert_eq!(
            polynomial::binary_eval(Binary::Compose, &[7, 1], zero, 5).unwrap(),
            "7"
        );
        assert_eq!(
            polynomial::binary_eval(Binary::Compose, zero, &[7, 1], 5).unwrap(),
            "0"
        );
    }
    assert_eq!(
        polynomial::square_free_degree(&[-2, 0]),
        Ok(Degree::Finite(0))
    );
    assert_eq!(polynomial::gcd_degree(&[0], &[2]), Ok(Degree::Finite(0)));
}

/// CORE multiplies two signed degrees even for a parity test.
/// Use short enough buffers to exercise the guard before reduction.
#[test]
fn degree_products_use_the_significant_coefficients() {
    let mut p = vec![0; 46343];
    p[46342] = 1;
    // The ascending pair reaches CORE's overflowing argument swap.
    let mut q = vec![0; p.len()];
    q[46341] = 1;
    for result in [
        polynomial::resultant(&q, &p),
        polynomial::resultant(&p, &p),
        polynomial::discriminant_proxy(&p),
        polynomial::binary_eval(Binary::Compose, &p, &p, 1),
    ] {
        assert_eq!(result.unwrap_err().status, -6);
    }
    for (axis, nx, ny) in [(Eliminate::X, p.len(), 1), (Eliminate::Y, 1, p.len())] {
        assert_eq!(
            polynomial::bivariate_resultant_eval(axis, &q, &p, nx, ny, 1)
                .unwrap_err()
                .status,
            -6
        );
        assert_eq!(
            polynomial::bivariate_resultant_eval(axis, &p, &p, nx, ny, 1)
                .unwrap_err()
                .status,
            -6
        );
    }
    p[46342] = 0;
    p[1] = 1;
    assert_eq!(
        polynomial::bivariate_resultant_eval(Eliminate::X, &p, &p, p.len(), 1, 1).unwrap(),
        "0"
    );
    assert_eq!(polynomial::resultant(&p, &p).unwrap(), "0");
    assert_eq!(
        polynomial::binary_eval(Binary::Compose, &p, &p, 7).unwrap(),
        "7"
    );
}
