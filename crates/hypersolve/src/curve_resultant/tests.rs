//! Exact projection, component and parameter-lift fixtures for curve and tensor equations.

mod budget;
mod coefficient_evidence;
mod component_budget;
mod fixed_budget;
mod lift_budget;

use proptest::prelude::*;

use super::*;

/// Embed a signed integer as an exact scalar for coefficients and sample nodes.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Recover scaled binomial(t,6) from seven nonuniform integer nodes in either order and compare
/// values outside the sample range.
#[test]
fn interpolation_preserves_scaled_integer_valued_polynomials() {
    // Binomial(t,6) has integer values on integer nodes but fractional
    // coefficients. Nonuniform samples omit some zero fibers. Content
    // extraction must preserve the complete polynomial, not just its roots.
    let magnitude = (0..12).fold(real(1), |value, _| value * real(1009));
    for scale in [real(0), real(1), (-magnitude / real(37)).unwrap()] {
        let evaluate = |parameter: &Real| {
            (0..6).fold(scale.clone(), |value, index| {
                value * (parameter - real(index))
            }) / real(720)
        };
        for reversed in [false, true] {
            let mut samples = [0, 1, 2, 4, 5, 8, 11]
                .into_iter()
                .map(|node| {
                    let parameter_value = real(node);
                    let value = evaluate(&parameter_value).unwrap();
                    PolynomialSample {
                        parameter_value,
                        value,
                    }
                })
                .collect::<Vec<_>>();
            if reversed {
                samples.reverse();
            }
            let coefficients = interpolate_samples(&samples, -512).unwrap();
            assert!(coefficients.len() <= 7);
            for node in -4..=16 {
                let node = real(node);
                assert!(eval_univariate(&coefficients, &node) == evaluate(&node).unwrap());
            }
        }
    }
}

/// Recover π, √2 and rational coefficients on four exact nodes. Repeated nodes fail division and
/// an empty sample set trims to zero.
#[test]
fn interpolation_preserves_arbitrary_exact_values_on_nonuniform_nodes() {
    let coefficients = vec![
        Real::pi(),
        real(2).sqrt().unwrap(),
        Real::from(Rational::fraction(-3, 5).unwrap()),
        real(7),
    ];
    let nodes = [
        real(-3),
        Real::from(Rational::fraction(1, 2).unwrap()),
        real(2),
        real(5),
    ];
    for reversed in [false, true] {
        let mut samples = nodes
            .iter()
            .map(|parameter| PolynomialSample {
                parameter_value: parameter.clone(),
                value: eval_univariate(&coefficients, parameter),
            })
            .collect::<Vec<_>>();
        if reversed {
            samples.reverse();
        }
        let interpolated =
            interpolate_samples(&samples, -512).expect("distinct exact nodes interpolate");
        assert_eq!(interpolated.len(), coefficients.len());
        for (actual, expected) in interpolated.iter().zip(&coefficients) {
            assert!(matches!(
                (actual - expected).certified_sign_until(-512),
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                }
            ));
        }
    }
    let duplicate = vec![
        PolynomialSample {
            parameter_value: real(1),
            value: real(2),
        },
        PolynomialSample {
            parameter_value: real(1),
            value: real(3),
        },
    ];
    assert_eq!(
        interpolate_samples(&duplicate, -512),
        Err(InterpolationFailure::Division)
    );
    assert!(interpolate_samples(&[], -512).unwrap() == vec![real(0)]);
}

/// Compare substitution with evaluation of the original ragged grids on a determining grid,
/// including reflections and collapsed axes.
#[test]
fn bivariate_affine_substitution_preserves_ragged_exact_polynomials() {
    let evaluate = |polynomial: &BivariatePolynomial, x: &Real, y: &Real| {
        let rows = polynomial
            .coefficients
            .iter()
            .map(|row| Real::eval_poly(row, y))
            .collect::<Vec<_>>();
        Real::eval_poly(&rows, x)
    };
    let polynomials = [
        BivariatePolynomial::new(vec![]),
        BivariatePolynomial::new(vec![vec![], vec![real(0)], vec![]]),
        BivariatePolynomial::new(vec![vec![real(7)]]),
        BivariatePolynomial::new(vec![
            vec![real(2), real(-3), real(5), real(0)],
            vec![],
            vec![real(-7)],
            vec![real(11), real(13)],
            vec![],
        ]),
    ];
    for polynomial in polynomials {
        for [a, b, c, d] in [
            [1, 0, 1, 0],
            [-2, 3, 4, -5],
            [0, 3, -1, 2],
            [2, -3, 0, 4],
            [0, 2, 0, -1],
        ] {
            let [a, b, c, d] = [a, b, c, d].map(real);
            let transformed = polynomial.substitute_affine(&a, &b, &c, &d).unwrap();
            // A complete interpolation grid independently determines this
            // bounded-degree polynomial, including reversed/exterior maps.
            for x in -2..=3 {
                for y in -2..=2 {
                    let x = (real(x) / real(3)).unwrap();
                    let y = (real(y) / real(5)).unwrap();
                    let expected = evaluate(&polynomial, &(&a * &x + &b), &(&c * &y + &d));
                    assert_eq!(evaluate(&transformed, &x, &y), expected);
                }
            }
        }
    }
}

/// Substitute √2 x + π and −2y + √2 into a mixed-coefficient polynomial and certify the
/// difference from direct evaluation on a grid.
#[test]
fn bivariate_affine_substitution_retains_general_exact_coefficients_and_maps() {
    let root = real(2).sqrt().unwrap();
    let pi = Real::pi();
    // P(x,y) = sqrt(2) + pi*x + x*y + sqrt(2)*y^2.
    let polynomial = BivariatePolynomial::new(vec![
        vec![root.clone(), real(0), root.clone()],
        vec![pi.clone(), real(1)],
    ]);
    let transformed = polynomial
        .substitute_affine(&root, &pi, &real(-2), &root)
        .unwrap();
    assert!(
        transformed
            .coefficients
            .iter()
            .flatten()
            .any(|value| value.exact_rational_ref().is_none())
    );
    for x in -1..=1 {
        for y in -1..=1 {
            let x = real(x);
            let y = real(y);
            let source_x = &root * &x + &pi;
            let source_y = real(-2) * &y + &root;
            let expected =
                &root + &pi * &source_x + &source_x * &source_y + &root * &source_y * &source_y;
            let actual = Real::eval_poly(
                &transformed
                    .coefficients
                    .iter()
                    .map(|row| Real::eval_poly(row, &y))
                    .collect::<Vec<_>>(),
                &x,
            );
            assert!(matches!(
                (actual - expected).certified_sign_until(-512),
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                }
            ));
        }
    }
}

/// Reconstruct the bivariate factor D(t)u−N(t) from a rational component report, placing t on the
/// reported retained axis.
fn reported_rational_component(report: &BivariatePolynomialComponentReport) -> BivariatePolynomial {
    match report.retained_parameter {
        CurveResultantParameter::First => {
            let row_count = report
                .numerator_coefficients
                .len()
                .max(report.denominator_coefficients.len());
            BivariatePolynomial::new(
                (0..row_count)
                    .map(|power| {
                        vec![
                            -report
                                .numerator_coefficients
                                .get(power)
                                .cloned()
                                .unwrap_or_else(Real::zero),
                            report
                                .denominator_coefficients
                                .get(power)
                                .cloned()
                                .unwrap_or_else(Real::zero),
                        ]
                    })
                    .collect(),
            )
        }
        CurveResultantParameter::Second => BivariatePolynomial::new(vec![
            report
                .numerator_coefficients
                .iter()
                .cloned()
                .map(std::ops::Neg::neg)
                .collect(),
            report.denominator_coefficients.clone(),
        ]),
    }
}

/// Parameterize the x-axis as (t,0) for projection and input-admission fixtures.
fn line_x_axis() -> PolynomialParametricCurve2 {
    PolynomialParametricCurve2::new(vec![real(0), real(1)], vec![real(0)])
}

/// Convolve a fixture with one univariate factor per axis and trim exact zero padding for
/// comparison with an authored equation.
fn multiply_axis_factors(
    polynomial: &BivariatePolynomial,
    first_factor: &[Real],
    second_factor: &[Real],
) -> BivariatePolynomial {
    let first_degree_count = polynomial.coefficients.len() + first_factor.len() - 1;
    let second_degree_count = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0)
        + second_factor.len()
        - 1;
    let mut coefficients = vec![vec![Real::zero(); second_degree_count]; first_degree_count];
    for (first_power, row) in polynomial.coefficients.iter().enumerate() {
        for (second_power, coefficient) in row.iter().enumerate() {
            for (first_delta, first_scale) in first_factor.iter().enumerate() {
                for (second_delta, second_scale) in second_factor.iter().enumerate() {
                    coefficients[first_power + first_delta][second_power + second_delta] +=
                        coefficient * first_scale * second_scale;
                }
            }
        }
    }
    finish_bivariate(coefficients).unwrap()
}

/// Convolve two fixture coefficient grids and canonicalize the resulting product for exact factor
/// and residual replay.
fn multiply_bivariate(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
) -> BivariatePolynomial {
    let first_columns = first.coefficients.iter().map(Vec::len).max().unwrap_or(0);
    let second_columns = second.coefficients.iter().map(Vec::len).max().unwrap_or(0);
    let mut coefficients = vec![
        vec![Real::zero(); first_columns + second_columns - 1];
        first.coefficients.len() + second.coefficients.len() - 1
    ];
    for (first_power, first_row) in first.coefficients.iter().enumerate() {
        for (second_power, second_row) in second.coefficients.iter().enumerate() {
            for (first_column, first_coefficient) in first_row.iter().enumerate() {
                for (second_column, second_coefficient) in second_row.iter().enumerate() {
                    coefficients[first_power + second_power][first_column + second_column] +=
                        first_coefficient * second_coefficient;
                }
            }
        }
    }
    finish_bivariate(coefficients).unwrap()
}

/// Compare coefficients with zero padding across both grids. Each difference requires a certified
/// zero sign or a strict equality decision.
fn assert_bivariate_exactly_equal(left: &BivariatePolynomial, right: &BivariatePolynomial) {
    let first_count = left.coefficients.len().max(right.coefficients.len());
    let second_count = left
        .coefficients
        .iter()
        .chain(&right.coefficients)
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    for first_power in 0..first_count {
        for second_power in 0..second_count {
            let left = left
                .coefficients
                .get(first_power)
                .and_then(|row| row.get(second_power))
                .cloned()
                .unwrap_or_else(Real::zero);
            let right = right
                .coefficients
                .get(first_power)
                .and_then(|row| row.get(second_power))
                .cloned()
                .unwrap_or_else(Real::zero);
            let difference = left - right;
            assert!(
                matches!(
                    difference.certified_sign_until(-512),
                    CertifiedRealSign::Known {
                        sign: RealSign::Zero,
                        ..
                    }
                ) || hyperlimit::compare_reals(
                    &difference,
                    &Real::zero(),
                    hyperlimit::PredicatePolicy::STRICT,
                )
                .value()
                    == Some(std::cmp::Ordering::Equal)
            );
        }
    }
}

/// Exchange the two power indices and trim zero padding to exercise the same equation with its
/// retained axis exchanged.
fn swap_bivariate(polynomial: &BivariatePolynomial) -> BivariatePolynomial {
    let second_count = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    let mut coefficients = vec![vec![Real::zero(); polynomial.coefficients.len()]; second_count];
    for (first_power, row) in polynomial.coefficients.iter().enumerate() {
        for (second_power, coefficient) in row.iter().enumerate() {
            coefficients[second_power][first_power] = coefficient.clone();
        }
    }
    finish_bivariate(coefficients).unwrap()
}

/// Project (t,t²) against y=1 and require the full signed polynomial t²−1 with degree bound two.
#[test]
fn curve_resultant_finds_parabola_horizontal_intersections() {
    let parabola =
        PolynomialParametricCurve2::new(vec![real(0), real(1)], vec![real(0), real(0), real(1)]);
    let horizontal = PolynomialParametricCurve2::new(vec![real(0), real(1)], vec![real(1)]);

    let report = resultant_parametric_curve_intersection(
        &parabola,
        &horizontal,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
    assert_eq!(report.degree_bound, 2);
    assert_eq!(
        report.resultant_coefficients,
        vec![real(-1), real(0), real(1)]
    );
}

/// Eliminate the parameter of a horizontal line at height one against the x-axis, obtaining the
/// constant −1.
#[test]
fn curve_resultant_reports_parallel_disjoint_line_constant() {
    let first = line_x_axis();
    let second = PolynomialParametricCurve2::new(vec![real(0), real(1)], vec![real(1)]);

    let report = resultant_parametric_curve_intersection(
        &first,
        &second,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
    assert_eq!(report.resultant_coefficients, vec![real(-1)]);
}

/// Project the vertical line x=2 onto the x-axis parameter and verify the axis labels and signed
/// polynomial u−2.
#[test]
fn curve_resultant_retaining_second_swaps_parameters() {
    let vertical = PolynomialParametricCurve2::new(vec![real(2)], vec![real(0), real(1)]);
    let horizontal = line_x_axis();

    let report = resultant_parametric_curve_intersection(
        &vertical,
        &horizontal,
        CurveResultantParameter::Second,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
    assert_eq!(report.retained_parameter, CurveResultantParameter::Second);
    assert_eq!(report.eliminated_parameter, CurveResultantParameter::First);
    assert_eq!(report.resultant_coefficients, vec![real(-2), real(1)]);
}

/// Project u=t and u+t=1 onto each coordinate. The linear result must vanish at one half.
#[test]
fn bivariate_system_eliminates_either_parameter_with_the_same_root() {
    // `u-t=0` and `u+t-1=0` meet only at `t=u=1/2`.
    let first = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let second = BivariatePolynomial::new(vec![vec![real(-1), real(1)], vec![real(1)]]);

    for retained_parameter in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let report = resultant_bivariate_polynomial_system(
            &first,
            &second,
            retained_parameter,
            CurveIntersectionResultantConfig::default(),
        );
        assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
        assert_eq!(report.degree_bound, 2);
        assert_eq!(report.resultant_coefficients.len(), 2);
        assert_eq!(
            &report.resultant_coefficients[0] * real(2),
            -report.resultant_coefficients[1].clone()
        );
    }
}

/// Two retained-only equations can share t=1 even though the Sylvester matrix on
/// the unused axis has dimension zero. Their univariate GCD retains the solution.
#[test]
fn empty_elimination_determinant_can_coexist_with_a_shared_retained_root() {
    let first = vec![real(-2), real(1), real(1)];
    let second = vec![real(-3), real(2), real(1)];
    let a = BivariatePolynomial::new(vec![first.clone()]);
    let b = BivariatePolynomial::new(vec![second.clone()]);
    for (a, b, retained) in [
        (
            swap_bivariate(&a),
            swap_bivariate(&b),
            CurveResultantParameter::First,
        ),
        (a, b, CurveResultantParameter::Second),
    ] {
        let report = resultant_bivariate_polynomial_system(&a, &b, retained, Default::default());
        assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
        assert_eq!(report.resultant_coefficients, [Real::one()]);
        assert_eq!(report.degree_bound, 0);
    }
    assert_eq!(
        greatest_common_divisor_univariate_polynomials_exact(&first, &second).unwrap(),
        Some(vec![real(-1), real(1)])
    );
}

/// Check the Bézout sign convention against the coefficients of (t−1)² for two quadratic fibers
/// in either axis order.
#[test]
fn equal_degree_bezout_resultant_preserves_exact_orientation_on_either_axis() {
    // Eliminating `u` from `u^2-t` and `u^2-1` gives `(t-1)^2`.
    // Degree two exercises the sign correction between the Bezout
    // determinant convention and `resultant(first, second)`.
    let first = BivariatePolynomial::new(vec![vec![real(0), real(0), real(1)], vec![real(-1)]]);
    let second = BivariatePolynomial::new(vec![vec![real(-1), real(0), real(1)]]);
    let expected = vec![real(1), real(-2), real(1)];

    for (first, second, retained_parameter) in [
        (
            first.clone(),
            second.clone(),
            CurveResultantParameter::First,
        ),
        (
            swap_bivariate(&first),
            swap_bivariate(&second),
            CurveResultantParameter::Second,
        ),
    ] {
        assert_eq!(
            symbolic_bivariate_bezout_resultant(&first, &second, retained_parameter, 2).unwrap(),
            Some(expected.clone())
        );
        let report = resultant_bivariate_polynomial_system(
            &first,
            &second,
            retained_parameter,
            CurveIntersectionResultantConfig::default(),
        );
        assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
        assert_eq!(report.resultant_coefficients, expected);
    }
}

/// Use signed rational equation scales and the binomial coefficients of (t−2)^(32n) as the
/// coefficient oracle for three determinant sizes.
#[test]
fn dense_resultant_preserves_signed_scale_and_repeated_factors() {
    // Res_u(u^n-A(t), u^n-A(t)+Q(t)) = Q(t)^n. Choosing a
    // dense Q=(t-2)^32 exercises packed determinant arithmetic; the
    // binomial theorem independently supplies all output coefficients.
    let binomial_power = |degree: usize| {
        let mut choose = num::BigInt::from(1_u8);
        (0..=degree)
            .map(|power| {
                if power > 0 {
                    choose = choose.clone() * (degree + 1 - power) / power;
                }
                Real::from(Rational::from_bigint(
                    &choose * num::BigInt::from(-2_i8).pow((degree - power) as u32),
                ))
            })
            .collect::<Vec<_>>()
    };
    let first_scale = (real(2) / real(3)).unwrap();
    let second_scale = (real(-3) / real(5)).unwrap();
    for degree in 1..=3 {
        let mut first = vec![vec![Real::zero(); degree + 1]; 34];
        first[0][degree] = first_scale.clone();
        first[33][0] = -first_scale.clone();
        let mut second = vec![vec![Real::zero(); degree + 1]; 34];
        second[0][degree] = second_scale.clone();
        second[33][0] = -second_scale.clone();
        for (power, coefficient) in binomial_power(32).into_iter().enumerate() {
            second[power][0] = coefficient * &second_scale;
        }
        let scale = (0..degree).fold(Real::one(), |value, _| value * &first_scale * &second_scale);
        let expected = binomial_power(32 * degree)
            .into_iter()
            .map(|coefficient| coefficient * &scale)
            .collect::<Vec<_>>();
        let first = BivariatePolynomial::new(first);
        let second = BivariatePolynomial::new(second);
        for (first, second, retained_parameter) in [
            (
                first.clone(),
                second.clone(),
                CurveResultantParameter::First,
            ),
            (
                swap_bivariate(&first),
                swap_bivariate(&second),
                CurveResultantParameter::Second,
            ),
        ] {
            let report = resultant_bivariate_polynomial_system(
                &first,
                &second,
                retained_parameter,
                CurveIntersectionResultantConfig {
                    max_resultant_degree: 66 * degree,
                    ..CurveIntersectionResultantConfig::default()
                },
            );
            assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
            assert_eq!(report.resultant_coefficients, expected);
        }
    }
}

/// Compare signed Bézout and Sylvester determinant polynomials for fibers of degrees one through
/// five in both axis orders.
#[test]
fn equal_degree_bezout_matches_sylvester_through_degree_five() {
    for degree in 1..=5 {
        let coefficients = |salt: usize| {
            (0..=2)
                .map(|retained_power| {
                    (0..=degree)
                        .map(|eliminated_power| {
                            let value = ((retained_power + 2) * (eliminated_power + 3)
                                + salt * (retained_power + eliminated_power + 1))
                                % 11;
                            real(value as i64 - 5)
                        })
                        .collect::<Vec<_>>()
                })
                .collect::<Vec<_>>()
        };
        let mut first = coefficients(1);
        let mut second = coefficients(3);
        first[0][degree] = real(1);
        second[0][degree] = real(-2);
        let first = BivariatePolynomial::new(first);
        let second = BivariatePolynomial::new(second);

        for (first, second, retained_parameter) in [
            (
                first.clone(),
                second.clone(),
                CurveResultantParameter::First,
            ),
            (
                swap_bivariate(&first),
                swap_bivariate(&second),
                CurveResultantParameter::Second,
            ),
        ] {
            assert_eq!(
                symbolic_bivariate_bezout_resultant(&first, &second, retained_parameter, degree,)
                    .unwrap(),
                symbolic_bivariate_sylvester_resultant(
                    &first,
                    &second,
                    retained_parameter,
                    degree,
                    degree,
                )
                .unwrap(),
                "degree {degree}, retained {retained_parameter:?}"
            );
        }
    }
}

/// Strip the common x−2 factor and check both residual equations and the unit factor on the
/// second axis.
#[test]
fn bivariate_axis_factors_extract_first_parameter_content_exactly() {
    let factor = vec![real(-2), real(1)];
    let first_primitive = BivariatePolynomial::new(vec![vec![real(1), real(2)], vec![real(3)]]);
    let second_primitive = BivariatePolynomial::new(vec![vec![real(4)], vec![real(5), real(6)]]);
    let first = multiply_axis_factors(&first_primitive, &factor, &[real(1)]);
    let second = multiply_axis_factors(&second_primitive, &factor, &[real(1)]);

    let report = extract_bivariate_polynomial_system_axis_factors(&first, &second);

    assert_eq!(report.status, BivariatePolynomialAxisFactorStatus::Reduced);
    assert_eq!(report.first_parameter_factor, factor);
    assert_eq!(report.second_parameter_factor, vec![real(1)]);
    assert_eq!(
        report.reduced_equations,
        Some([first_primitive, second_primitive])
    );
}

/// Divide two equations by both x−2 and y+3, recovering the authored pair of primitive equations.
#[test]
fn bivariate_axis_factors_extract_both_axes_sequentially() {
    let first_factor = vec![real(-2), real(1)];
    let second_factor = vec![real(3), real(1)];
    let first_primitive = BivariatePolynomial::new(vec![vec![real(1), real(2)], vec![real(3)]]);
    let second_primitive = BivariatePolynomial::new(vec![vec![real(4)], vec![real(5), real(6)]]);
    let first = multiply_axis_factors(&first_primitive, &first_factor, &second_factor);
    let second = multiply_axis_factors(&second_primitive, &first_factor, &second_factor);

    let report = extract_bivariate_polynomial_system_axis_factors(&first, &second);

    assert_eq!(report.status, BivariatePolynomialAxisFactorStatus::Reduced);
    assert_eq!(report.first_parameter_factor, first_factor);
    assert_eq!(report.second_parameter_factor, second_factor);
    assert_eq!(
        report.reduced_equations,
        Some([first_primitive, second_primitive])
    );
}

/// Recover x+√(1/2) as a shared factor and multiply it into each reported residual to certify
/// both inputs.
#[test]
fn bivariate_axis_factor_preserves_nonrational_coefficient_tower() {
    let first_factor = vec![(real(1) / real(2)).unwrap().sqrt().unwrap(), real(1)];
    let second_factor = vec![real(1)];
    let first_primitive = BivariatePolynomial::new(vec![vec![real(1), real(2)], vec![real(3)]]);
    let second_primitive = BivariatePolynomial::new(vec![vec![real(4)], vec![real(5), real(6)]]);
    let first = multiply_axis_factors(&first_primitive, &first_factor, &second_factor);
    let second = multiply_axis_factors(&second_primitive, &first_factor, &second_factor);

    let report = extract_bivariate_polynomial_system_axis_factors(&first, &second);

    assert_eq!(report.status, BivariatePolynomialAxisFactorStatus::Reduced);
    assert_eq!(report.first_parameter_factor, first_factor);
    assert_eq!(report.second_parameter_factor, second_factor);
    let reduced = report
        .reduced_equations
        .expect("the non-rational axis factor retains authored residuals");
    assert_bivariate_exactly_equal(
        &multiply_axis_factors(&reduced[0], &first_factor, &second_factor),
        &first,
    );
    assert_bivariate_exactly_equal(
        &multiply_axis_factors(&reduced[1], &first_factor, &second_factor),
        &second,
    );
}

/// Scale the two equations by √2 and √3 independently, then reconstruct each original scale from
/// its residual and both reported factors.
#[test]
fn bivariate_axis_factors_remove_independent_nonrational_equation_scales() {
    let first_factor = vec![real(-2), real(1)];
    let second_factor = vec![real(3), real(1)];
    let mut first = multiply_axis_factors(
        &BivariatePolynomial::new(vec![vec![real(1), real(2)], vec![real(3)]]),
        &first_factor,
        &second_factor,
    );
    let mut second = multiply_axis_factors(
        &BivariatePolynomial::new(vec![vec![real(4)], vec![real(5), real(6)]]),
        &first_factor,
        &second_factor,
    );
    scale_bivariate_in_place(&mut first, &real(2).sqrt().unwrap());
    scale_bivariate_in_place(&mut second, &real(3).sqrt().unwrap());

    let report = extract_bivariate_polynomial_system_axis_factors(&first, &second);

    assert_eq!(report.status, BivariatePolynomialAxisFactorStatus::Reduced);
    assert_eq!(report.first_parameter_factor, first_factor);
    assert_eq!(report.second_parameter_factor, second_factor);
    let reduced = report
        .reduced_equations
        .expect("projective scales retain both authored residual equations");
    assert_bivariate_exactly_equal(
        &multiply_axis_factors(&reduced[0], &first_factor, &second_factor),
        &first,
    );
    assert_bivariate_exactly_equal(
        &multiply_axis_factors(&reduced[1], &first_factor, &second_factor),
        &second,
    );
}

/// A primitive pair yields two unit factors and omits replacement equations.
#[test]
fn bivariate_axis_factors_leave_primitive_system_unallocated() {
    let first = BivariatePolynomial::new(vec![vec![real(1), real(2)], vec![real(3)]]);
    let second = BivariatePolynomial::new(vec![vec![real(4)], vec![real(5), real(6)]]);

    let report = extract_bivariate_polynomial_system_axis_factors(&first, &second);

    assert_eq!(
        report.status,
        BivariatePolynomialAxisFactorStatus::Primitive
    );
    assert_eq!(report.first_parameter_factor, vec![real(1)]);
    assert_eq!(report.second_parameter_factor, vec![real(1)]);
    assert!(report.reduced_equations.is_none());
}

/// Factoring the nonzero equation against zero keeps a zero residual in its original position and
/// the other residual equal to five.
#[test]
fn bivariate_axis_factors_reduce_one_zero_equation_without_losing_evidence() {
    let zero = BivariatePolynomial::new(vec![vec![real(0)]]);
    let first_factor = vec![real(-2), real(1)];
    let second_factor = vec![real(3), real(1)];
    let nonzero = multiply_axis_factors(
        &BivariatePolynomial::new(vec![vec![real(5)]]),
        &first_factor,
        &second_factor,
    );

    let report = extract_bivariate_polynomial_system_axis_factors(&zero, &nonzero);

    assert_eq!(report.status, BivariatePolynomialAxisFactorStatus::Reduced);
    assert_eq!(report.first_parameter_factor, first_factor);
    assert_eq!(report.second_parameter_factor, second_factor);
    assert_eq!(
        report.reduced_equations,
        Some([
            BivariatePolynomial::new(vec![vec![real(0)]]),
            BivariatePolynomial::new(vec![vec![real(5)]])
        ])
    );
}

/// Compare a pair of zero equations with (π+y,0), checking the factors and residuals returned in
/// each case.
#[test]
fn bivariate_axis_factors_report_zero_and_reduce_transcendental_content() {
    let zero = BivariatePolynomial::new(vec![vec![real(0)]]);
    let zero_report = extract_bivariate_polynomial_system_axis_factors(&zero, &zero);
    assert_eq!(
        zero_report.status,
        BivariatePolynomialAxisFactorStatus::ZeroSystem
    );
    assert!(zero_report.first_parameter_factor.is_empty());
    assert!(zero_report.second_parameter_factor.is_empty());
    assert!(zero_report.reduced_equations.is_none());

    let transcendental = BivariatePolynomial::new(vec![vec![Real::pi(), real(1)]]);
    let transcendental_report =
        extract_bivariate_polynomial_system_axis_factors(&transcendental, &zero);
    assert_eq!(
        transcendental_report.status,
        BivariatePolynomialAxisFactorStatus::Reduced
    );
    assert_eq!(transcendental_report.first_parameter_factor, vec![real(1)]);
    assert_eq!(
        transcendental_report.second_parameter_factor,
        vec![Real::pi(), real(1)]
    );
    assert_eq!(
        transcendental_report.reduced_equations,
        Some([
            BivariatePolynomial::new(vec![vec![real(1)]]),
            BivariatePolynomial::new(vec![vec![real(0)]])
        ])
    );
}

/// Replay gcd(F,0) against linear and nonlinear F in both operand and axis orders, preserving the
/// zero residual.
#[test]
fn bivariate_component_retains_an_identically_zero_equation() {
    let zero = BivariatePolynomial::new(vec![vec![real(0)]]);
    let line = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let nonlinear = BivariatePolynomial::new(vec![
        vec![real(-1), real(0), real(1)],
        vec![],
        vec![],
        vec![real(-1)],
    ]);
    let with_content = multiply_bivariate(
        &nonlinear,
        &BivariatePolynomial::new(vec![vec![real(2)], vec![real(1)]]),
    );
    for equation in [line, nonlinear, with_content] {
        for zero_index in 0..2 {
            let equations = if zero_index == 0 {
                [&zero, &equation]
            } else {
                [&equation, &zero]
            };
            for axis in [
                CurveResultantParameter::First,
                CurveResultantParameter::Second,
            ] {
                let report = parameter_component_bivariate_polynomial_system(
                    equations[0],
                    equations[1],
                    axis,
                    CurveIntersectionResultantConfig {
                        min_precision: -64,
                        max_resultant_degree: 64,
                    },
                );
                let component = match report.status {
                    BivariatePolynomialComponentStatus::Rational => {
                        reported_rational_component(&report)
                    }
                    BivariatePolynomialComponentStatus::Implicit => {
                        report.implicit_component.clone().unwrap()
                    }
                    status => panic!("gcd(F,0) must retain F's common component: {status:?}"),
                };
                let residual = report.reduced_equations.unwrap();
                assert_eq!(residual[zero_index], zero);
                for index in 0..2 {
                    assert_eq!(
                        multiply_bivariate(&component, &residual[index]),
                        *equations[index]
                    );
                }
            }
        }
    }
}

/// Recover y=x(1+x)/(2+x), recompose both source equations, and retain the separate cofactor
/// contact at (−2,−1).
#[test]
fn bivariate_rational_component_recovers_primitive_nonlinear_map() {
    // F(x,y)=(2+x)y-x(1+x), so y=x(1+x)/(2+x). Multiplying F by
    // independent linear cofactors makes the generic fiber degrees two
    // while preserving exactly one common root.
    let factor = BivariatePolynomial::new(vec![
        vec![real(0), real(2)],
        vec![real(-1), real(1)],
        vec![real(-1)],
    ]);
    let first = multiply_bivariate(
        &factor,
        &BivariatePolynomial::new(vec![vec![real(1), real(1)]]),
    );
    let second = multiply_bivariate(
        &factor,
        &BivariatePolynomial::new(vec![vec![real(3), real(1)], vec![real(1)]]),
    );
    let report = parameter_component_bivariate_polynomial_system(
        &first,
        &second,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig {
            min_precision: -64,
            max_resultant_degree: 16,
        },
    );

    assert_eq!(report.status, BivariatePolynomialComponentStatus::Rational);
    assert_eq!(report.retained_parameter, CurveResultantParameter::First);
    assert_eq!(report.lifted_parameter, CurveResultantParameter::Second);
    assert_eq!(
        eval_univariate(&report.numerator_coefficients, &real(0)),
        real(0)
    );
    let numerator_at_one = eval_univariate(&report.numerator_coefficients, &real(1));
    let denominator_at_one = eval_univariate(&report.denominator_coefficients, &real(1));
    assert_eq!(numerator_at_one * real(3), denominator_at_one * real(2));
    let component = reported_rational_component(&report);
    let reduced = report
        .reduced_equations
        .as_ref()
        .expect("a constructed component retains both residual equations");
    assert_eq!(multiply_bivariate(&component, &reduced[0]), first);
    assert_eq!(multiply_bivariate(&component, &reduced[1]), second);
    assert_eq!(
        eval_univariate(
            &evaluate_bivariate_at_retained_parameter(
                &reduced[0],
                &real(-2),
                CurveResultantParameter::First,
            )
            .unwrap(),
            &real(-1),
        ),
        real(0)
    );
    assert_eq!(
        eval_univariate(
            &evaluate_bivariate_at_retained_parameter(
                &reduced[1],
                &real(-2),
                CurveResultantParameter::First,
            )
            .unwrap(),
            &real(-1),
        ),
        real(0)
    );
}

/// Certify the recovered map y=x√(1/2) at x=1 and use its defining factor to recover both
/// original equations.
#[test]
fn bivariate_rational_component_preserves_nonrational_map_coefficients() {
    let alpha = (real(1) / real(2)).unwrap().sqrt().unwrap();
    let component = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![-alpha.clone()]]);
    let first = multiply_bivariate(
        &component,
        &BivariatePolynomial::new(vec![vec![real(1), real(1)]]),
    );
    let second = multiply_bivariate(
        &component,
        &BivariatePolynomial::new(vec![vec![real(2)], vec![real(1)]]),
    );

    let report = parameter_component_bivariate_polynomial_system(
        &first,
        &second,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig {
            min_precision: -64,
            max_resultant_degree: 16,
        },
    );

    assert_eq!(report.status, BivariatePolynomialComponentStatus::Rational);
    let image_at_one = (eval_univariate(&report.numerator_coefficients, &real(1))
        / eval_univariate(&report.denominator_coefficients, &real(1)))
    .unwrap();
    assert!(matches!(
        (image_at_one - alpha).certified_sign_until(-512),
        CertifiedRealSign::Known {
            sign: RealSign::Zero,
            ..
        }
    ));
    let extracted = reported_rational_component(&report);
    let reduced = report
        .reduced_equations
        .expect("the non-rational component retains both residual equations");
    assert_eq!(multiply_bivariate(&extracted, &reduced[0]), first);
    assert_eq!(multiply_bivariate(&extracted, &reduced[1]), second);
}

/// Recompose two independently scaled equations sharing y−x from the rational component and the
/// scaled residuals.
#[test]
fn bivariate_component_removes_independent_nonrational_equation_scales() {
    let component = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let first = multiply_bivariate(
        &component,
        &BivariatePolynomial::new(vec![vec![real(1), real(1)]]),
    );
    let second = multiply_bivariate(
        &component,
        &BivariatePolynomial::new(vec![vec![real(2)], vec![real(1)]]),
    );
    let first_scale = real(2).sqrt().unwrap();
    let second_scale = real(3).sqrt().unwrap();
    let scaled = |polynomial: &BivariatePolynomial, scale: &Real| {
        BivariatePolynomial::new(
            polynomial
                .coefficients
                .iter()
                .map(|row| row.iter().map(|coefficient| coefficient * scale).collect())
                .collect(),
        )
    };
    let first = scaled(&first, &first_scale);
    let second = scaled(&second, &second_scale);

    let report = parameter_component_bivariate_polynomial_system(
        &first,
        &second,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig {
            min_precision: -64,
            max_resultant_degree: 16,
        },
    );

    assert_eq!(report.status, BivariatePolynomialComponentStatus::Rational);
    let extracted = reported_rational_component(&report);
    let reduced = report
        .reduced_equations
        .expect("projective equation scales retain both authored residuals");
    assert_eq!(multiply_bivariate(&extracted, &reduced[0]), first);
    assert_eq!(multiply_bivariate(&extracted, &reduced[1]), second);
}

/// Retain y²−xy−1 as a normalized implicit factor and reconstruct both equations in either axis
/// order.
#[test]
fn bivariate_component_retains_an_irreducible_quadratic_fiber() {
    let factor = BivariatePolynomial::new(vec![
        vec![real(-1), real(0), real(1)],
        vec![real(0), real(-1)],
    ]);
    let first = multiply_bivariate(
        &factor,
        &BivariatePolynomial::new(vec![vec![real(1), real(1)]]),
    );
    let second = multiply_bivariate(
        &factor,
        &BivariatePolynomial::new(vec![vec![real(2)], vec![real(1)]]),
    );
    for (first, second, retained_parameter) in [
        (
            first.clone(),
            second.clone(),
            CurveResultantParameter::First,
        ),
        (
            swap_bivariate(&first),
            swap_bivariate(&second),
            CurveResultantParameter::Second,
        ),
    ] {
        let report = parameter_component_bivariate_polynomial_system(
            &first,
            &second,
            retained_parameter,
            CurveIntersectionResultantConfig {
                min_precision: -64,
                max_resultant_degree: 16,
            },
        );
        assert_eq!(report.status, BivariatePolynomialComponentStatus::Implicit);
        assert!(report.numerator_coefficients.is_empty());
        assert!(report.denominator_coefficients.is_empty());
        let component = report
            .implicit_component
            .expect("the irreducible quadratic remains an implicit component");
        let reduced = report
            .reduced_equations
            .expect("the implicit component retains both exact residuals");
        assert_eq!(
            leading_bivariate_term(&component.coefficients)
                .expect("the implicit component is nonzero")
                .2,
            real(1)
        );
        assert_eq!(multiply_bivariate(&component, &reduced[0]), first);
        assert_eq!(multiply_bivariate(&component, &reduced[1]), second);
    }
}

/// Check both reported interpolation bounds and recompose the high-degree equations after
/// removing extraneous content from sampled fiber GCDs.
#[test]
fn sampled_fiber_gcd_removes_high_degree_cofactor_scale_exactly() {
    // H(t,u)=(6-3u)(t^2+t)+2u^2-8u is irreducible in either
    // parameter. The unrelated cofactors reproduce the bidegrees of the
    // analytic-parallel fixture that motivated the sampled fast path:
    // (7,6) and (8,12). Scaling each monic specialized GCD by an authored
    // leading coefficient leaves polynomial content, which must be
    // removed before exact two-equation division authorizes H.
    let component = BivariatePolynomial::new(vec![
        vec![real(0), real(-8), real(2)],
        vec![real(6), real(-3)],
        vec![real(6), real(-3)],
    ]);
    let first_cofactor = BivariatePolynomial::new(vec![
        vec![real(1), real(0), real(0), real(0), real(1)],
        vec![],
        vec![],
        vec![],
        vec![],
        vec![real(1)],
    ]);
    let second_cofactor = BivariatePolynomial::new(vec![
        vec![
            real(2),
            real(0),
            real(0),
            real(0),
            real(0),
            real(0),
            real(0),
            real(0),
            real(0),
            real(0),
            real(1),
        ],
        vec![],
        vec![],
        vec![],
        vec![],
        vec![],
        vec![real(1)],
    ]);
    let first = multiply_bivariate(&component, &first_cofactor);
    let second = multiply_bivariate(&component, &second_cofactor);
    let config = CurveIntersectionResultantConfig {
        min_precision: -64,
        max_resultant_degree: 256,
    };

    for (retained_parameter, expected_interpolation_degree) in [
        (CurveResultantParameter::First, 7),
        (CurveResultantParameter::Second, 6),
    ] {
        let report = parameter_component_bivariate_polynomial_system(
            &first,
            &second,
            retained_parameter,
            config,
        );
        assert_eq!(report.status, BivariatePolynomialComponentStatus::Implicit);
        assert_eq!(report.degree_bound, expected_interpolation_degree);
        let extracted = report
            .implicit_component
            .expect("the sampled fiber GCD must publish its exact component");
        let residual = report
            .reduced_equations
            .expect("the sampled component must retain exact residuals");
        assert_eq!(multiply_bivariate(&extracted, &residual[0]), first);
        assert_eq!(multiply_bivariate(&extracted, &residual[1]), second);
    }
}

/// Extract y=x and y=1−x successively from a quadratic fiber, distinguishing the two images at
/// x=1/4.
#[test]
fn bivariate_rational_component_extracts_two_linear_quadratic_factors() {
    // C1(x,y)=y-x and C2(x,y)=y+x-1. Their product is the generic
    // quadratic fiber GCD, while the independent cofactors keep both
    // authored lifted degrees above two so the quadratic subresultant is
    // reconstructed rather than copied from an equation.
    let first_component = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let second_component = BivariatePolynomial::new(vec![vec![real(-1), real(1)], vec![real(1)]]);
    let common = multiply_bivariate(&first_component, &second_component);
    let first = multiply_bivariate(
        &common,
        &BivariatePolynomial::new(vec![vec![real(1), real(1)], vec![real(1)]]),
    );
    let second = multiply_bivariate(
        &common,
        &BivariatePolynomial::new(vec![vec![real(2), real(1)], vec![real(-1)]]),
    );
    let config = CurveIntersectionResultantConfig {
        min_precision: -64,
        max_resultant_degree: 32,
    };

    for (first, second, retained_parameter) in [
        (
            first.clone(),
            second.clone(),
            CurveResultantParameter::First,
        ),
        (
            swap_bivariate(&first),
            swap_bivariate(&second),
            CurveResultantParameter::Second,
        ),
    ] {
        let first_report = parameter_component_bivariate_polynomial_system(
            &first,
            &second,
            retained_parameter,
            config,
        );
        assert_eq!(
            first_report.status,
            BivariatePolynomialComponentStatus::Rational
        );
        let first_factor = reported_rational_component(&first_report);
        let first_reduced = first_report
            .reduced_equations
            .as_ref()
            .expect("the first quadratic factor retains its residual system");
        assert_eq!(multiply_bivariate(&first_factor, &first_reduced[0]), first);
        assert_eq!(multiply_bivariate(&first_factor, &first_reduced[1]), second);

        let second_report = parameter_component_bivariate_polynomial_system(
            &first_reduced[0],
            &first_reduced[1],
            retained_parameter,
            config,
        );
        assert_eq!(
            second_report.status,
            BivariatePolynomialComponentStatus::Rational
        );
        let retained = (real(1) / real(4)).unwrap();
        let image = |report: &BivariatePolynomialComponentReport| {
            (eval_univariate(&report.numerator_coefficients, &retained)
                / eval_univariate(&report.denominator_coefficients, &retained))
            .unwrap()
        };
        let mut images = [image(&first_report), image(&second_report)];
        images.sort_by(|left, right| {
            left.certified_cmp_until(right, Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .expect("rational component images are ordered")
        });
        assert_eq!(images, [retained.clone(), real(1) - retained]);
    }
}

/// Consume the residual of the first extraction and compare both recovered maps by cross
/// multiplication for the repeated (y−x)² factor.
#[test]
fn bivariate_rational_component_extracts_repeated_quadratic_factor() {
    let component = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let repeated = multiply_bivariate(&component, &component);
    let first = multiply_bivariate(
        &repeated,
        &BivariatePolynomial::new(vec![vec![real(1), real(1)]]),
    );
    let second = multiply_bivariate(
        &repeated,
        &BivariatePolynomial::new(vec![vec![real(2)], vec![real(1)]]),
    );
    let config = CurveIntersectionResultantConfig {
        min_precision: -64,
        max_resultant_degree: 32,
    };

    let first_report = parameter_component_bivariate_polynomial_system(
        &first,
        &second,
        CurveResultantParameter::First,
        config,
    );
    assert_eq!(
        first_report.status,
        BivariatePolynomialComponentStatus::Rational
    );
    let first_reduced = first_report.reduced_equations.as_ref().unwrap();
    let second_report = parameter_component_bivariate_polynomial_system(
        &first_reduced[0],
        &first_reduced[1],
        CurveResultantParameter::First,
        config,
    );
    assert_eq!(
        second_report.status,
        BivariatePolynomialComponentStatus::Rational
    );
    assert_eq!(
        multiply_exact_polynomials(
            &first_report.numerator_coefficients,
            &second_report.denominator_coefficients,
        )
        .unwrap(),
        multiply_exact_polynomials(
            &second_report.numerator_coefficients,
            &first_report.denominator_coefficients,
        )
        .unwrap()
    );
}

/// Extract three linear factors in sequence and count two copies of x and one of 1−x at the
/// retained point 1/4 on either axis.
#[test]
fn bivariate_rational_component_extracts_repeated_cubic_factor() {
    let repeated_component = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let distinct_component = BivariatePolynomial::new(vec![vec![real(-1), real(1)], vec![real(1)]]);
    let common = multiply_bivariate(
        &multiply_bivariate(&repeated_component, &repeated_component),
        &distinct_component,
    );
    let first = multiply_bivariate(
        &common,
        &BivariatePolynomial::new(vec![vec![real(1), real(1)], vec![real(1)]]),
    );
    let second = multiply_bivariate(
        &common,
        &BivariatePolynomial::new(vec![vec![real(2), real(1)], vec![real(-1)]]),
    );
    let config = CurveIntersectionResultantConfig {
        min_precision: -64,
        max_resultant_degree: 32,
    };

    for (first, second, retained_parameter) in [
        (
            first.clone(),
            second.clone(),
            CurveResultantParameter::First,
        ),
        (
            swap_bivariate(&first),
            swap_bivariate(&second),
            CurveResultantParameter::Second,
        ),
    ] {
        let mut residual = [first, second];
        let retained = (real(1) / real(4)).unwrap();
        let mut images = Vec::new();
        for _ in 0..3 {
            let report = parameter_component_bivariate_polynomial_system(
                &residual[0],
                &residual[1],
                retained_parameter,
                config,
            );
            assert_eq!(report.status, BivariatePolynomialComponentStatus::Rational);
            images.push(
                (eval_univariate(&report.numerator_coefficients, &retained)
                    / eval_univariate(&report.denominator_coefficients, &retained))
                .unwrap(),
            );
            residual = report
                .reduced_equations
                .expect("each cubic factor retains the exact residual");
        }
        images.sort_by(|left, right| {
            left.certified_cmp_until(right, Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .expect("rational component images are ordered")
        });
        assert_eq!(
            images,
            vec![retained.clone(), retained.clone(), real(1) - retained]
        );
    }
}

/// Consume three successive residuals of (y−x)³ and require the same lifted parameter after every
/// extraction.
#[test]
fn bivariate_rational_component_extracts_triple_cubic_factor() {
    let component = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let common = multiply_bivariate(&multiply_bivariate(&component, &component), &component);
    let first = multiply_bivariate(
        &common,
        &BivariatePolynomial::new(vec![vec![real(1), real(1)], vec![real(1)]]),
    );
    let second = multiply_bivariate(
        &common,
        &BivariatePolynomial::new(vec![vec![real(2), real(1)], vec![real(-1)]]),
    );
    let config = CurveIntersectionResultantConfig {
        min_precision: -64,
        max_resultant_degree: 32,
    };

    for (first, second, retained_parameter) in [
        (
            first.clone(),
            second.clone(),
            CurveResultantParameter::First,
        ),
        (
            swap_bivariate(&first),
            swap_bivariate(&second),
            CurveResultantParameter::Second,
        ),
    ] {
        let mut residual = [first, second];
        let retained = (real(1) / real(4)).unwrap();
        for _ in 0..3 {
            let report = parameter_component_bivariate_polynomial_system(
                &residual[0],
                &residual[1],
                retained_parameter,
                config,
            );
            assert_eq!(report.status, BivariatePolynomialComponentStatus::Rational);
            assert_eq!(
                (eval_univariate(&report.numerator_coefficients, &retained)
                    / eval_univariate(&report.denominator_coefficients, &retained))
                .unwrap(),
                retained
            );
            residual = report
                .reduced_equations
                .expect("each cubic factor retains the exact residual");
        }
    }
}

/// Recompose both equations using the normalized implicit cubic that contains three distinct
/// linear factors.
#[test]
fn bivariate_component_retains_square_free_distinct_cubic_implicitly() {
    let first_component = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let second_component = BivariatePolynomial::new(vec![vec![real(-1), real(1)], vec![real(1)]]);
    let third_component = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-2)]]);
    let common = multiply_bivariate(
        &multiply_bivariate(&first_component, &second_component),
        &third_component,
    );
    let first = multiply_bivariate(
        &common,
        &BivariatePolynomial::new(vec![vec![real(1), real(1)], vec![real(1)]]),
    );
    let second = multiply_bivariate(
        &common,
        &BivariatePolynomial::new(vec![vec![real(2), real(1)], vec![real(-1)]]),
    );
    let report = parameter_component_bivariate_polynomial_system(
        &first,
        &second,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig {
            min_precision: -64,
            max_resultant_degree: 32,
        },
    );

    assert_eq!(report.status, BivariatePolynomialComponentStatus::Implicit);
    let component = report
        .implicit_component
        .expect("the square-free cubic remains an implicit component");
    let reduced = report
        .reduced_equations
        .expect("the implicit component retains both exact residuals");
    assert_eq!(
        leading_bivariate_term(&component.coefficients)
            .expect("the implicit component is nonzero")
            .2,
        real(1)
    );
    assert_eq!(multiply_bivariate(&component, &reduced[0]), first);
    assert_eq!(multiply_bivariate(&component, &reduced[1]), second);
}

/// Recover a degree-four common fiber as an implicit factor and multiply it back into both
/// residuals on either axis.
#[test]
fn bivariate_component_retains_degree_four_common_fiber_implicitly() {
    let components = [
        BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]),
        BivariatePolynomial::new(vec![vec![real(-1), real(1)], vec![real(1)]]),
        BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-2)]]),
        BivariatePolynomial::new(vec![vec![real(-1), real(1)], vec![real(2)]]),
    ];
    let common = components.iter().fold(
        BivariatePolynomial::new(vec![vec![real(1)]]),
        |product, component| multiply_bivariate(&product, component),
    );
    let first = common.clone();
    let second = multiply_bivariate(
        &common,
        &BivariatePolynomial::new(vec![vec![real(2), real(1)], vec![real(1)]]),
    );
    let config = CurveIntersectionResultantConfig {
        min_precision: -64,
        max_resultant_degree: 64,
    };

    for (first, second, retained_parameter) in [
        (
            first.clone(),
            second.clone(),
            CurveResultantParameter::First,
        ),
        (
            swap_bivariate(&first),
            swap_bivariate(&second),
            CurveResultantParameter::Second,
        ),
    ] {
        let report = parameter_component_bivariate_polynomial_system(
            &first,
            &second,
            retained_parameter,
            config,
        );
        assert_eq!(report.status, BivariatePolynomialComponentStatus::Implicit);
        let component = report
            .implicit_component
            .expect("the degree-four common fiber remains implicit");
        let reduced = report
            .reduced_equations
            .expect("the implicit component retains both exact residuals");
        assert_eq!(multiply_bivariate(&component, &reduced[0]), first);
        assert_eq!(multiply_bivariate(&component, &reduced[1]), second);
    }
}

/// Divide ragged rational and radical products, check zero and nondividing cases, and reuse a
/// strict nonzero proof for a deeply scaled divisor.
#[test]
fn exact_bivariate_division_replays_non_monic_ragged_products() {
    let divisor = BivariatePolynomial::new(vec![
        vec![real(2), real(-3), real(1)],
        vec![real(0), real(4)],
    ]);
    let quotient = BivariatePolynomial::new(vec![vec![real(-1), real(2)], vec![], vec![real(3)]]);
    let dividend = multiply_bivariate(&divisor, &quotient);

    assert_eq!(
        dividend.exact_quotient(&divisor),
        Classification::Decided(quotient.clone())
    );
    assert_eq!(
        dividend.exact_quotient(&BivariatePolynomial::new(vec![
            vec![real(1), real(1)],
            vec![real(1)],
        ])),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );

    let zero = BivariatePolynomial::new(vec![vec![real(0)]]);
    assert_eq!(
        zero.exact_quotient(&divisor),
        Classification::Decided(zero.clone())
    );
    assert_eq!(
        dividend.exact_quotient(&zero),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );

    let alpha = real(2).sqrt().unwrap();
    let nonrational_divisor =
        BivariatePolynomial::new(vec![vec![alpha.clone(), real(1)], vec![real(1)]]);
    let nonrational_dividend = multiply_bivariate(&nonrational_divisor, &quotient);
    let Classification::Decided(actual) = nonrational_dividend.exact_quotient(&nonrational_divisor)
    else {
        panic!("the exact Real divisor must replay");
    };
    assert_bivariate_exactly_equal(&actual, &quotient);

    let deep_scale = crate::test_support::exact_normal_positive();
    let half = (Real::from(1) / Real::from(2)).unwrap();
    let deep_divisor = BivariatePolynomial::new(vec![vec![deep_scale.clone(), deep_scale.clone()]]);
    let deep_quotient = BivariatePolynomial::new(vec![vec![half.clone()]]);
    // Keep the product cold: multiply_bivariate canonicalizes its
    // coefficients and retains the shared scale's exact nonzero proof.
    let deep_dividend = BivariatePolynomial::new(vec![vec![&deep_scale * &half; 2]]);
    let Classification::Decided(actual) = deep_dividend.exact_quotient(&deep_divisor) else {
        panic!("the strict nonzero divisor leading term should be reused");
    };
    assert_bivariate_exactly_equal(&actual, &deep_quotient);
    assert_eq!(
        &deep_dividend.coefficients[0][1] / &deep_divisor.coefficients[0][1],
        Ok(half),
        "ordinary division must reuse the leading coefficient's exact nonzero proof"
    );

    let normalized = normalize_bivariate_projective_scale(&deep_divisor)
        .unwrap()
        .expect("the strict projective scale should normalize");
    assert_bivariate_exactly_equal(
        &normalized.0,
        &BivariatePolynomial::new(vec![vec![Real::one(), Real::one()]]),
    );
    assert!(
        normalize_bivariate_projective_scale(&BivariatePolynomial::new(vec![vec![
            crate::test_support::terminal_zero(),
            crate::test_support::terminal_zero(),
        ]]))
        .unwrap()
        .is_none()
    );
}

/// Divide a single x³y² term by a nonzero scaled xy and certify the surviving x²y coefficient for
/// three exact scales.
#[test]
fn exact_bivariate_monomial_division_retains_nonrational_coefficients() {
    let atom = Real::e().sin() + Real::from(2);
    let leading = atom.clone().sqrt().unwrap() + Real::pi();
    let numerator = atom.clone().sqrt().unwrap() + Real::e().cos();
    for scale in [leading, -atom, Real::from(2).sqrt().unwrap()] {
        let divisor = BivariatePolynomial::new(vec![vec![], vec![Real::zero(), scale.clone()]]);
        let dividend = BivariatePolynomial::new(vec![
            vec![],
            vec![],
            vec![],
            vec![Real::zero(), Real::zero(), numerator.clone()],
        ]);
        let Classification::Decided(quotient) = dividend.exact_quotient(&divisor) else {
            panic!("a nonzero exact Real monomial coefficient can be inverted");
        };
        let expected = BivariatePolynomial::new(vec![
            vec![],
            vec![],
            vec![Real::zero(), (&numerator / scale).unwrap()],
        ]);
        assert_bivariate_exactly_equal(&quotient, &expected);
    }
}

/// An explicit zero dividend cannot authorize division by a scalar whose nonzero status is
/// unresolved.
#[test]
fn zero_dividend_still_requires_a_certified_nonzero_divisor() {
    let zero = BivariatePolynomial::new(vec![vec![Real::zero()]]);
    let unresolved = BivariatePolynomial::new(vec![vec![crate::test_support::terminal_zero()]]);
    assert_eq!(
        zero.exact_quotient(&unresolved),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
}

/// Recover 1+x from two rational polynomials and certify each coefficient after long division of
/// a product involving √2 and √3.
#[test]
fn exact_univariate_gcd_and_division_replay_axis_content() {
    let left = vec![real(2), real(3), real(1)];
    let right = vec![real(1), real(1), real(1), real(1)];
    let factor = greatest_common_divisor_univariate_polynomials_exact(&left, &right)
        .unwrap()
        .expect("the exact common axis factor must be recovered");

    assert_eq!(factor, vec![real(1), real(1)]);
    assert_eq!(
        divide_univariate_polynomial_exact(&left, &factor).unwrap(),
        Some(vec![real(2), real(1)])
    );
    assert!(
        divide_univariate_polynomial_exact(&left, &right)
            .unwrap()
            .is_none()
    );

    let sqrt_two = real(2).sqrt().expect("positive square root");
    let exact_real_divisor = vec![Real::one(), sqrt_two.clone()];
    let exact_real_quotient = vec![
        real(3).sqrt().expect("positive square root"),
        sqrt_two + Real::one(),
        Real::one(),
    ];
    let exact_real_dividend =
        multiply_exact_polynomials(&exact_real_divisor, &exact_real_quotient).unwrap();
    let recovered = divide_univariate_polynomial_exact(&exact_real_dividend, &exact_real_divisor)
        .unwrap()
        .expect("exact-real long division should reuse its leading proof");
    assert_eq!(recovered.len(), exact_real_quotient.len());
    for (actual, expected) in recovered.iter().zip(&exact_real_quotient) {
        assert_eq!(
            hyperlimit::compare_reals(actual, expected, hyperlimit::PredicatePolicy::STRICT,)
                .value(),
            Some(std::cmp::Ordering::Equal)
        );
    }
}

/// Recover (x²+3x+1)/(2+x) from unequal fiber degrees in both orientations and recompose both
/// source equations.
#[test]
fn bivariate_rational_component_handles_unequal_degrees_in_both_orientations() {
    // C(x,y)=(2+x)y-(x^2+3x+1). Independent degree-one and degree-two
    // cofactors leave C as the unique generic common fiber factor while
    // exercising rectangular first-subresultant minors.
    let component = BivariatePolynomial::new(vec![
        vec![real(-1), real(2)],
        vec![real(-3), real(1)],
        vec![real(-1)],
    ]);
    let first = multiply_bivariate(
        &component,
        &BivariatePolynomial::new(vec![vec![real(1), real(1)], vec![real(1)]]),
    );
    let second = multiply_bivariate(
        &component,
        &BivariatePolynomial::new(vec![vec![real(1), real(1), real(1)]]),
    );

    for (first, second, retained_parameter) in [
        (
            first.clone(),
            second.clone(),
            CurveResultantParameter::First,
        ),
        (
            swap_bivariate(&first),
            swap_bivariate(&second),
            CurveResultantParameter::Second,
        ),
    ] {
        let report = parameter_component_bivariate_polynomial_system(
            &first,
            &second,
            retained_parameter,
            CurveIntersectionResultantConfig {
                min_precision: -64,
                max_resultant_degree: 32,
            },
        );
        assert_eq!(report.status, BivariatePolynomialComponentStatus::Rational);
        let component = reported_rational_component(&report);
        let reduced = report
            .reduced_equations
            .as_ref()
            .expect("both orientations retain exact residual equations");
        assert_eq!(multiply_bivariate(&component, &reduced[0]), first);
        assert_eq!(multiply_bivariate(&component, &reduced[1]), second);
        for value in [real(0), real(1), real(2), real(3)] {
            let numerator = eval_univariate(&report.numerator_coefficients, &value);
            let denominator = eval_univariate(&report.denominator_coefficients, &value);
            let component_denominator = real(2) + &value;
            let component_numerator = &value * &value + real(3) * &value + real(1);
            assert_eq!(
                numerator * component_denominator,
                denominator * component_numerator
            );
        }
    }
}

/// At t=u=1/2 require an adjugate map with nonzero denominator and the correct lifted coordinate
/// for either projection.
#[test]
fn bivariate_linear_lifts_recover_either_parameter_from_adjugate_ratios() {
    // `u-t=0` and `u+t-1=0` meet only at `t=u=1/2`.
    let first = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let second = BivariatePolynomial::new(vec![vec![real(-1), real(1)], vec![real(1)]]);
    let half = (real(1) / real(2)).unwrap();

    for retained_parameter in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let report = linear_parameter_lifts_bivariate_polynomial_system(
            &first,
            &second,
            retained_parameter,
            CurveIntersectionResultantConfig::default(),
        );
        assert_eq!(
            report.status,
            CurveIntersectionParameterLiftStatus::Constructed
        );
        assert_eq!(report.retained_parameter, retained_parameter);
        assert_eq!(
            report.lifted_parameter,
            opposite_parameter(retained_parameter)
        );
        assert_eq!(report.degree_bound, 1);
        assert!(!report.maps.is_empty());
        assert!(report.maps.iter().any(|map| {
            let denominator = eval_univariate(&map.denominator_coefficients, &half);
            if denominator == real(0) {
                return false;
            }
            let numerator = eval_univariate(&map.numerator_coefficients, &half);
            numerator == &half * denominator
        }));
    }
}

/// At the solution (1/4,1/2) of u²=t and 4u+4t=3 check a defined cofactor ratio in both
/// directions.
#[test]
fn bivariate_linear_lifts_recover_a_nonlinear_common_root() {
    // `u^2-t=0` and `4u+4t-3=0` share `(t,u)=(1/4,1/2)`.
    let first = BivariatePolynomial::new(vec![vec![real(0), real(0), real(1)], vec![real(-1)]]);
    let second = BivariatePolynomial::new(vec![vec![real(-3), real(4)], vec![real(4)]]);
    let quarter = (real(1) / real(4)).unwrap();
    let half = (real(1) / real(2)).unwrap();

    for (retained_parameter, retained, lifted) in [
        (CurveResultantParameter::First, &quarter, &half),
        (CurveResultantParameter::Second, &half, &quarter),
    ] {
        let report = linear_parameter_lifts_bivariate_polynomial_system(
            &first,
            &second,
            retained_parameter,
            CurveIntersectionResultantConfig::default(),
        );
        assert_eq!(
            report.status,
            CurveIntersectionParameterLiftStatus::Constructed
        );
        assert!(report.maps.iter().any(|map| {
            let denominator = eval_univariate(&map.denominator_coefficients, retained);
            if denominator == real(0) {
                return false;
            }
            let numerator = eval_univariate(&map.numerator_coefficients, retained);
            numerator == lifted * denominator
        }));
    }
}

/// Refuse a linear lift when an equation is independent of u and the specialized fiber at t=1/2
/// has two roots.
#[test]
fn bivariate_linear_lifts_report_nonlinear_fibers_explicitly() {
    // The first equation vanishes as a polynomial in `u` at `t=1/2`, so
    // the specialized common-root fiber is not certified by a nullity-one
    // Sylvester lift.
    let first = BivariatePolynomial::new(vec![vec![real(-1)], vec![real(2)]]);
    let second = BivariatePolynomial::new(vec![vec![real(-1), real(0), real(2)]]);
    let report = linear_parameter_lifts_bivariate_polynomial_system(
        &first,
        &second,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(
        report.status,
        CurveIntersectionParameterLiftStatus::UnsupportedEliminatedDegree
    );
    assert!(report.maps.is_empty());
}

/// A zero equation paired with u−t produces the zero projection polynomial.
#[test]
fn bivariate_system_reports_an_identically_degenerate_equation() {
    let zero = BivariatePolynomial::new(vec![vec![real(0)]]);
    let nonzero = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let report = resultant_bivariate_polynomial_system(
        &zero,
        &nonzero,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
    assert_eq!(report.resultant_coefficients, vec![real(0)]);
}

/// Distinguish a missing coordinate polynomial from a valid quadratic projection declined by its
/// degree cap.
#[test]
fn curve_resultant_rejects_empty_inputs_and_degree_over_budget() {
    let invalid = PolynomialParametricCurve2::new(Vec::new(), vec![real(0)]);
    let line = line_x_axis();
    let invalid_report = resultant_parametric_curve_intersection(
        &invalid,
        &line,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );
    assert_eq!(
        invalid_report.status,
        CurveIntersectionResultantStatus::EmptyCoordinatePolynomial
    );

    let quadratic =
        PolynomialParametricCurve2::new(vec![real(0), real(0), real(1)], vec![real(0), real(1)]);
    let limited = resultant_parametric_curve_intersection(
        &quadratic,
        &quadratic,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig {
            max_resultant_degree: 0,
            ..CurveIntersectionResultantConfig::default()
        },
    );
    assert_eq!(
        limited.status,
        CurveIntersectionResultantStatus::DegreeBoundExceeded
    );
}

/// Project the homogeneous curve (t,t²,1+t) against y=1 and check its cross-multiplied equation
/// t²−t−1.
#[test]
fn rational_curve_resultant_cross_multiplies_weighted_parabola() {
    let weighted_parabola = RationalParametricCurve2::new(
        vec![real(0), real(1)],
        vec![real(0), real(0), real(1)],
        vec![real(1), real(1)],
    );
    let horizontal = RationalParametricCurve2::from_polynomial(&PolynomialParametricCurve2::new(
        vec![real(0), real(1)],
        vec![real(1)],
    ));

    let report = resultant_rational_parametric_curve_intersection(
        &weighted_parabola,
        &horizontal,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
    assert_eq!(
        report.resultant_coefficients,
        vec![real(-1), real(-1), real(1)]
    );
}

/// Reject a homogeneous parameterization whose weight vanishes identically.
#[test]
fn rational_curve_resultant_rejects_certified_zero_weight() {
    let invalid =
        RationalParametricCurve2::new(vec![real(0), real(1)], vec![real(1)], vec![real(0)]);
    let line = RationalParametricCurve2::from_polynomial(&line_x_axis());

    let report = resultant_rational_parametric_curve_intersection(
        &invalid,
        &line,
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(
        report.status,
        CurveIntersectionResultantStatus::InvalidHomogeneousWeight
    );
}

/// Check the signed projection 2(t−1)+√2 even at t=1 where the specialized quadratic loses its
/// leading term.
#[test]
fn nonrational_resultant_preserves_specialized_degree_drop_identity() {
    // F(t,u) = (t-1)u^2 + u, G(u) = u-sqrt(2). The generic
    // quadratic/linear resultant is 2(t-1)+sqrt(2). At t=1 the
    // lower-degree resultant has the opposite sign, so interpolating
    // that specialization would produce the wrong polynomial.
    let alpha = real(2).sqrt().unwrap();
    let first = BivariatePolynomial::new(vec![
        vec![real(0), real(1), real(-1)],
        vec![real(0), real(0), real(1)],
    ]);
    let second = BivariatePolynomial::new(vec![vec![-alpha.clone(), real(1)]]);
    for retained in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let (first, second, orientation) = match retained {
            CurveResultantParameter::First => (first.clone(), second.clone(), real(1)),
            CurveResultantParameter::Second => {
                (swap_bivariate(&first), swap_bivariate(&second), real(-1))
            }
        };
        let report = resultant_bivariate_polynomial_system(
            &first,
            &second,
            retained,
            CurveIntersectionResultantConfig::default(),
        );
        assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
        assert_eq!(report.resultant_coefficients.len(), 2);
        // Compare exact values, including the degree-drop point and
        // points not used by reconstruction. This tests the public
        // polynomial contract without exposing interpolation history.
        for parameter in [-3, 0, 1, 2, 5].map(real) {
            let expected = &orientation * (real(2) * (&parameter - real(1)) + &alpha);
            let actual = eval_univariate(&report.resultant_coefficients, &parameter);
            assert!(matches!(
                (actual - expected).certified_sign_until(-512),
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                }
            ));
        }
    }
}

/// The degree bound is thirteen, but the two leading terms cancel.
/// Check the surviving signed coefficient and nineteen exact values,
/// including the two exceptional fibers.
#[test]
fn rational_interpolation_preserves_signed_scale_at_degree_drops_on_either_axis() {
    // F=c(t u^7-(t+2)), G=d((t-1)u^6-(t+3)). Coprime exponents
    // give Res(F,G)=c^6 d^7 ((t-1)^7(t+2)^6-t^6(t+3)^7).
    // Dimension 13 uses interpolation; t=0 and t=1 must be skipped as
    // samples without losing their values in the completed polynomial.
    let c = Real::from(Rational::fraction(2, 3).unwrap());
    let d = Real::from(Rational::fraction(-5, 7).unwrap());
    let mut first = vec![vec![real(0); 8]; 2];
    first[0][0] = -real(2) * &c;
    first[1][0] = -c.clone();
    first[1][7] = c.clone();
    let first = BivariatePolynomial::new(first);
    let mut second = vec![vec![real(0); 7]; 2];
    second[0][0] = -real(3) * &d;
    second[1][0] = -d.clone();
    second[0][6] = -d.clone();
    second[1][6] = d.clone();
    let second = BivariatePolynomial::new(second);
    let pow =
        |value: &Real, exponent: usize| (0..exponent).fold(Real::one(), |result, _| result * value);
    let scale = pow(&c, 6) * pow(&d, 7);
    for retained in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let (first, second, orientation) = match retained {
            CurveResultantParameter::First => (first.clone(), second.clone(), real(1)),
            CurveResultantParameter::Second => {
                (swap_bivariate(&first), swap_bivariate(&second), real(-1))
            }
        };
        let report = resultant_bivariate_polynomial_system(
            &first,
            &second,
            retained,
            CurveIntersectionResultantConfig::default(),
        );
        assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
        assert_eq!(report.degree_bound, 13);
        assert!(report.resultant_coefficients.len() <= 14);
        // The degree-twelve coefficient before scaling is
        // (−7 + 6·2) − 7·3 = −16 in the difference of the products.
        assert_eq!(report.resultant_coefficients.len(), 13);
        assert_eq!(
            report.resultant_coefficients[12],
            &orientation * &scale * real(-16)
        );
        // Nineteen independent values determine the entire polynomial
        // of degree at most 13, including both exceptional fibers.
        for parameter in (-3..=15).map(real) {
            let expected = &orientation
                * &scale
                * (pow(&(&parameter - real(1)), 7) * pow(&(&parameter + real(2)), 6)
                    - pow(&parameter, 6) * pow(&(&parameter + real(3)), 7));
            assert!(eval_univariate(&report.resultant_coefficients, &parameter) == expected);
        }
    }
}

/// Compare all thirteen coefficients of the homogeneous cubic-pair projection against the fixed
/// degree-twelve relation up to scale.
#[test]
fn rational_resultant_preserves_specialized_degree_drop_identity() {
    let first = RationalParametricCurve2::new(
        vec![real(5), real(51), real(-15), real(-18)],
        vec![real(6), real(12), real(-12)],
        vec![real(1), real(3), real(-3)],
    );
    let second = RationalParametricCurve2::new(
        vec![real(28), real(160), real(-252), real(69)],
        vec![real(4), real(84), real(-84)],
        vec![real(1), real(9), real(-9)],
    );
    let report = resultant_rational_parametric_curve_intersection(
        &first,
        &second,
        CurveResultantParameter::Second,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
    let expected = [
        -1, -491, -9495, 66678, 1737203, 1859523, -33269637, 76011300, -71374833, 24098715,
        5240457, -5130702, 771282,
    ]
    .map(real);
    assert_eq!(report.resultant_coefficients.len(), expected.len());
    assert_ne!(report.resultant_coefficients[0], Real::zero());
    for (coefficient, expected_coefficient) in report.resultant_coefficients.iter().zip(&expected) {
        assert_eq!(
            coefficient * &expected[0],
            expected_coefficient * &report.resultant_coefficients[0]
        );
    }
}

/// Eliminate each possible coordinate of a+b+t against x²−2 and compare the full two-axis
/// polynomial with (u+v)²−2.
#[test]
fn trivariate_constraint_resultant_eliminates_every_tensor_axis() {
    // F(a,b,t) = a + b + t and P(x) = x^2 - 2. For any eliminated
    // axis, Res(P,F) is (u+v)^2 - 2 on the two retained axes.
    let polynomial = TrivariatePolynomial::new(vec![
        vec![vec![real(0), real(1)], vec![real(1)]],
        vec![vec![real(1)]],
    ]);
    let expected = BivariatePolynomial::new(vec![
        vec![real(-2), real(0), real(1)],
        vec![real(0), real(2)],
        vec![real(1)],
    ]);
    for axis in [
        TrivariatePolynomialAxis::First,
        TrivariatePolynomialAxis::Second,
        TrivariatePolynomialAxis::Third,
    ] {
        let report = resultant_trivariate_polynomial_univariate_constraint(
            &polynomial,
            &[real(-2), real(0), real(1)],
            axis,
            CurveIntersectionResultantConfig::default(),
        );
        assert_eq!(
            report.status,
            TrivariateConstraintResultantStatus::Constructed
        );
        assert_eq!(report.degree_bounds, [2, 2]);
        assert_eq!(report.resultant, Some(expected.clone()));
    }
}

/// Follow a deep positive coefficient, a provable zero and an unresolved scalar through
/// trailing-zero removal and tensor degrees up to four axes.
#[test]
fn curve_resultant_degree_helpers_complete_strict_exact_boundaries() {
    let positive = crate::test_support::exact_normal_positive();
    let normalized_zero = real(2).powi_i64(-3000).unwrap() - positive.clone();

    assert_eq!(
        certified_nonzero_degree(&[real(1), positive.clone(), normalized_zero.clone()], -64,),
        Ok(Some(1))
    );
    assert_eq!(
        trim_trailing_zeroes(
            vec![real(1), positive.clone(), normalized_zero.clone()],
            -64,
        )
        .unwrap()
        .len(),
        2
    );
    assert_eq!(
        is_zero_polynomial(std::slice::from_ref(&normalized_zero), -64),
        Ok(true)
    );

    let bivariate = BivariatePolynomial::new(vec![
        vec![normalized_zero.clone(), normalized_zero.clone()],
        vec![positive.clone()],
    ]);
    let bivariate_degree = certified_bivariate_degree(&bivariate, -64)
        .unwrap()
        .expect("the strict nonzero coefficient sets both axis degrees");
    assert_eq!(bivariate_degree.first, 1);
    assert_eq!(bivariate_degree.second, 0);
    let trivariate = TrivariatePolynomial::new(vec![
        vec![vec![normalized_zero.clone()]],
        vec![vec![positive.clone()]],
    ]);
    assert_eq!(
        certified_trivariate_degree(&trivariate, -64),
        Ok(Some([1, 0, 0]))
    );
    let quadrivariate = QuadrivariatePolynomial::new(vec![
        vec![vec![vec![normalized_zero]]],
        vec![vec![vec![positive]]],
    ]);
    assert_eq!(
        certified_quadrivariate_degree(&quadrivariate, -64),
        Ok(Some([1, 0, 0, 0]))
    );

    let terminal = crate::test_support::terminal_zero();
    assert_eq!(
        certified_nonzero_degree(std::slice::from_ref(&terminal), -64),
        Err(())
    );
    assert!(matches!(
        certified_bivariate_degree(&BivariatePolynomial::new(vec![vec![terminal.clone()]]), -64,),
        Err(())
    ));
    assert_eq!(
        certified_trivariate_degree(
            &TrivariatePolynomial::new(vec![vec![vec![terminal.clone()]]]),
            -64,
        ),
        Err(())
    );
    assert_eq!(
        certified_quadrivariate_degree(
            &QuadrivariatePolynomial::new(vec![vec![vec![vec![terminal.clone()]]]]),
            -64,
        ),
        Err(())
    );
    assert_eq!(is_zero_polynomial(&[terminal], -64), Err(0));
}

/// Normalize a deeply scaled quadratic constraint and distinguish it from one with an unresolved
/// leading coefficient.
#[test]
fn constrained_trivariate_resultant_uses_strict_constraint_normalization() {
    let positive = crate::test_support::exact_normal_positive();
    let normalized_zero = real(2).powi_i64(-3000).unwrap() - positive.clone();
    let polynomial = TrivariatePolynomial::new(vec![vec![vec![real(1), positive.clone()]]]);
    let report = resultant_trivariate_polynomial_univariate_constraint(
        &polynomial,
        &[
            real(-2) * &positive,
            Real::zero(),
            positive,
            normalized_zero,
        ],
        TrivariatePolynomialAxis::Third,
        CurveIntersectionResultantConfig {
            min_precision: -64,
            ..CurveIntersectionResultantConfig::default()
        },
    );
    assert_eq!(
        report.status,
        TrivariateConstraintResultantStatus::Constructed
    );
    assert_eq!(report.degree_bounds, [0, 0]);
    assert!(report.resultant.is_some());

    let terminal = resultant_trivariate_polynomial_univariate_constraint(
        &TrivariatePolynomial::new(vec![vec![vec![real(1), real(1)]]]),
        &[
            real(-2),
            Real::zero(),
            Real::one(),
            crate::test_support::terminal_zero(),
        ],
        TrivariatePolynomialAxis::Third,
        CurveIntersectionResultantConfig {
            min_precision: -64,
            ..CurveIntersectionResultantConfig::default()
        },
    );
    assert_eq!(
        terminal.status,
        TrivariateConstraintResultantStatus::UndecidedCoefficient
    );
}

/// Check the reported bounds and absence of a polynomial when the two retained degrees exceed the
/// configured cap.
#[test]
fn trivariate_constraint_resultant_obeys_each_retained_degree_budget() {
    let polynomial = TrivariatePolynomial::new(vec![
        vec![vec![real(0), real(1)], vec![real(1)]],
        vec![vec![real(1)]],
    ]);
    let report = resultant_trivariate_polynomial_univariate_constraint(
        &polynomial,
        &[real(-2), real(0), real(1)],
        TrivariatePolynomialAxis::First,
        CurveIntersectionResultantConfig {
            max_resultant_degree: 1,
            ..CurveIntersectionResultantConfig::default()
        },
    );
    assert_eq!(
        report.status,
        TrivariateConstraintResultantStatus::DegreeBoundExceeded
    );
    assert_eq!(report.degree_bounds, [2, 2]);
    assert!(report.resultant.is_none());
}

/// At a=√2 recover a nonzero linear factor of (t−a)² and t²−2 and verify the terminal-order
/// coefficient tensors.
#[test]
fn constrained_trivariate_subresultant_recovers_a_specialized_tangent_gcd() {
    // F(a,b,t)=(t-a)^2 and H(t)=t^2-2. At the selected value a=sqrt(2),
    // their first nonzero subresultant is a nonzero multiple of t-a even
    // though the ordinary resultant has an even zero in a.
    let polynomial = TrivariatePolynomial::new(vec![
        vec![vec![real(0), real(0), real(1)]],
        vec![vec![real(0), real(-2)]],
        vec![vec![real(1)]],
    ]);
    let constraint = [real(-2), real(0), real(1)];
    let report = subresultant_trivariate_polynomial_univariate_constraint(
        &polynomial,
        &constraint,
        TrivariatePolynomialAxis::Third,
        1,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(
        report.status,
        TrivariateConstraintSubresultantStatus::Constructed
    );
    assert_eq!(report.degree_bounds, [2, 0]);
    assert_eq!(report.coefficients.len(), 2);
    let alpha = real(2).sqrt().unwrap();
    let coefficients = report
        .coefficients
        .iter()
        .map(|coefficient| {
            evaluate_bivariate_at_retained_parameter(
                coefficient,
                &alpha,
                CurveResultantParameter::First,
            )
            .unwrap()[0]
                .clone()
        })
        .collect::<Vec<_>>();
    assert_ne!(coefficients[1], Real::zero());
    assert_eq!(&coefficients[0] + &alpha * &coefficients[1], Real::zero());

    let terminal = subresultant_trivariate_polynomial_univariate_constraint(
        &polynomial,
        &constraint,
        TrivariatePolynomialAxis::Third,
        2,
        CurveIntersectionResultantConfig::default(),
    );
    assert_eq!(
        terminal.status,
        TrivariateConstraintSubresultantStatus::Constructed
    );
    assert_eq!(
        terminal.coefficients,
        constraint
            .into_iter()
            .map(|coefficient| BivariatePolynomial::new(vec![vec![coefficient]]))
            .collect::<Vec<_>>()
    );
}

/// Specialize the order-zero and order-one minors of v²−a and (v−u)² at a=u=1 to distinguish
/// vanishing resultant from linear GCD.
#[test]
fn trivariate_system_subresultant_recovers_tangent_selected_pair_gcd() {
    // H(a,u,v)=v^2-a and G(a,u,v)=(v-u)^2. Their resultant in v is
    // (u^2-a)^2, but at a=u=1 the first positive subresultant recovers
    // the simple common factor v-1 despite G's even contact.
    let image = TrivariatePolynomial::new(vec![
        vec![vec![real(0), real(0), real(1)]],
        vec![vec![real(-1)]],
    ]);
    let incidence = TrivariatePolynomial::new(vec![vec![
        vec![real(0), real(0), real(1)],
        vec![real(0), real(-2)],
        vec![real(1)],
    ]]);
    let config = CurveIntersectionResultantConfig::default();
    let evaluate_at_one = |coefficient: &BivariatePolynomial| {
        let fiber = evaluate_bivariate_at_retained_parameter(
            coefficient,
            &real(1),
            CurveResultantParameter::First,
        )
        .unwrap();
        eval_univariate(&fiber, &real(1))
    };

    let resultant = subresultant_trivariate_polynomial_system(
        &image,
        &incidence,
        TrivariatePolynomialAxis::Third,
        0,
        config,
    );
    assert_eq!(
        resultant.status,
        TrivariatePolynomialSystemSubresultantStatus::Constructed
    );
    assert_eq!(resultant.degree_bounds, [2, 4]);
    assert_eq!(resultant.coefficients.len(), 1);
    assert_eq!(evaluate_at_one(&resultant.coefficients[0]), Real::zero());

    let gcd = subresultant_trivariate_polynomial_system(
        &image,
        &incidence,
        TrivariatePolynomialAxis::Third,
        1,
        config,
    );
    assert_eq!(
        gcd.status,
        TrivariatePolynomialSystemSubresultantStatus::Constructed
    );
    assert_eq!(gcd.degree_bounds, [1, 2]);
    assert_eq!(gcd.coefficients.len(), 2);
    let constant = evaluate_at_one(&gcd.coefficients[0]);
    let linear = evaluate_at_one(&gcd.coefficients[1]);
    assert_ne!(linear, Real::zero());
    assert_eq!(constant + linear, Real::zero());
}

/// Keep the nominal Sylvester minor of 1+av and v−u across a=0 and check the coefficients of 1+au
/// up to scale.
#[test]
fn trivariate_system_resultant_preserves_nominal_degree_at_grid_drop() {
    // F(a,u,v)=1+a*v drops from degree one to zero at the first sampling
    // plane a=0. G(a,u,v)=v-u remains linear, and the nominal Sylvester
    // determinant must still reconstruct 1+a*u up to a global sign.
    let first = TrivariatePolynomial::new(vec![vec![vec![real(1)]], vec![vec![real(0), real(1)]]]);
    let second = TrivariatePolynomial::new(vec![vec![vec![real(0), real(1)], vec![real(-1)]]]);
    let report = subresultant_trivariate_polynomial_system(
        &first,
        &second,
        TrivariatePolynomialAxis::Third,
        0,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(
        report.status,
        TrivariatePolynomialSystemSubresultantStatus::Constructed
    );
    assert_eq!(report.degree_bounds, [1, 1]);
    let [resultant] = report.coefficients.as_slice() else {
        panic!("an order-zero subresultant must have one coefficient")
    };
    let expected = BivariatePolynomial::new(vec![vec![real(1), real(0)], vec![real(0), real(1)]]);
    let scale = resultant.coefficients[0][0].clone();
    assert_ne!(scale, Real::zero());
    #[allow(
        clippy::needless_range_loop,
        reason = "Clippy 1.100 extended this lint; the index loop is kept so generated code is unchanged"
    )]
    for first_power in 0..2 {
        for second_power in 0..2 {
            let actual = resultant
                .coefficients
                .get(first_power)
                .and_then(|row| row.get(second_power))
                .cloned()
                .unwrap_or_else(Real::zero);
            assert_eq!(
                actual,
                &scale * &expected.coefficients[first_power][second_power]
            );
        }
    }
}

/// Verify that the v-resultant of 1+a and v−u retains the coefficient polynomial 1+a.
#[test]
fn trivariate_system_resultant_handles_constant_eliminated_operand() {
    // F(a,u,v)=1+a is constant in v while G(a,u,v)=v-u is linear.
    // Their v-resultant is the retained coefficient 1+a.
    let first = TrivariatePolynomial::new(vec![vec![vec![real(1)]], vec![vec![real(1)]]]);
    let second = TrivariatePolynomial::new(vec![vec![vec![real(0), real(1)], vec![real(-1)]]]);
    let report = subresultant_trivariate_polynomial_system(
        &first,
        &second,
        TrivariatePolynomialAxis::Third,
        0,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(
        report.status,
        TrivariatePolynomialSystemSubresultantStatus::Constructed
    );
    assert_eq!(report.degree_bounds, [1, 0]);
    assert_eq!(
        report.coefficients,
        vec![BivariatePolynomial::new(vec![vec![real(1)], vec![real(1)]])]
    );
}

/// Pad 1+v with a zero quadratic coefficient and compare its projection against v−u at u=0 and
/// u=1.
#[test]
fn trivariate_system_resultant_ignores_trailing_zero_storage() {
    // F(v)=1+v is deliberately stored with a zero v^2 coefficient. Its
    // certified degree, rather than ragged tensor capacity, must define
    // the Sylvester matrix against G(u,v)=v-u.
    let first = TrivariatePolynomial::new(vec![vec![vec![real(1), real(1), real(0)]]]);
    let second = TrivariatePolynomial::new(vec![vec![vec![real(0), real(1)], vec![real(-1)]]]);
    let report = subresultant_trivariate_polynomial_system(
        &first,
        &second,
        TrivariatePolynomialAxis::Third,
        0,
        CurveIntersectionResultantConfig::default(),
    );

    assert_eq!(
        report.status,
        TrivariatePolynomialSystemSubresultantStatus::Constructed
    );
    let [resultant] = report.coefficients.as_slice() else {
        panic!("an order-zero subresultant must have one coefficient")
    };
    let fiber = evaluate_bivariate_at_retained_parameter(
        resultant,
        &real(0),
        CurveResultantParameter::First,
    )
    .unwrap();
    let at_zero = eval_univariate(&fiber, &real(0));
    let at_one = eval_univariate(&fiber, &real(1));
    assert_ne!(at_zero, Real::zero());
    assert_eq!(at_one, &real(2) * at_zero);
}

/// Eliminate z from z−x and z−y for all three axis choices, checking the retained order, diagonal
/// zero and antisymmetry.
#[test]
fn trivariate_system_resultant_eliminates_every_tensor_axis() {
    let axes = [
        TrivariatePolynomialAxis::First,
        TrivariatePolynomialAxis::Second,
        TrivariatePolynomialAxis::Third,
    ];
    for eliminated_axis in axes {
        let eliminated = eliminated_axis.index();
        let retained = match eliminated_axis {
            TrivariatePolynomialAxis::First => [1, 2],
            TrivariatePolynomialAxis::Second => [0, 2],
            TrivariatePolynomialAxis::Third => [0, 1],
        };
        let mut first = vec![vec![vec![Real::zero(); 2]; 2]; 2];
        let mut second = first.clone();
        let mut exponents = [0; 3];
        exponents[eliminated] = 1;
        first[exponents[0]][exponents[1]][exponents[2]] = Real::one();
        second[exponents[0]][exponents[1]][exponents[2]] = Real::one();
        exponents = [0; 3];
        exponents[retained[0]] = 1;
        first[exponents[0]][exponents[1]][exponents[2]] = real(-1);
        exponents = [0; 3];
        exponents[retained[1]] = 1;
        second[exponents[0]][exponents[1]][exponents[2]] = real(-1);

        let report = subresultant_trivariate_polynomial_system(
            &TrivariatePolynomial::new(first),
            &TrivariatePolynomial::new(second),
            eliminated_axis,
            0,
            CurveIntersectionResultantConfig::default(),
        );
        assert_eq!(
            report.status,
            TrivariatePolynomialSystemSubresultantStatus::Constructed
        );
        assert_eq!(
            report.retained_axes,
            retained.map(trivariate_axis_from_index)
        );
        let [resultant] = report.coefficients.as_slice() else {
            panic!("an order-zero subresultant must have one coefficient")
        };
        let evaluate = |first: i64, second: i64| {
            let fiber = evaluate_bivariate_at_retained_parameter(
                resultant,
                &real(first),
                CurveResultantParameter::First,
            )
            .unwrap();
            eval_univariate(&fiber, &real(second))
        };
        let forward = evaluate(2, 3);
        let reverse = evaluate(3, 2);
        assert_ne!(forward, Real::zero());
        assert_eq!(&forward + &reverse, Real::zero());
        assert_eq!(evaluate(2, 2), Real::zero());
    }
}

/// Eliminate the fourth coordinate from (t−a)² against t²−2, checking the retained degree bounds
/// and nonzero linear GCD at a=√2.
#[test]
fn constrained_quadrivariate_fourth_axis_recovers_a_specialized_tangent_gcd() {
    // F(a,b,c,t)=(t-a)^2 and H(t)=t^2-2.  The retained b/c axes are
    // deliberately present but inactive: the fourth-axis API must return
    // the same exact tangent GCD while preserving trivariate coefficients.
    let mut coefficients = vec![vec![vec![vec![real(0); 3]; 1]; 1]; 3];
    coefficients[0][0][0][2] = real(1);
    coefficients[1][0][0][1] = real(-2);
    coefficients[2][0][0][0] = real(1);
    let polynomial = QuadrivariatePolynomial::new(coefficients);
    let constraint = [real(-2), real(0), real(1)];
    let resultant = resultant_quadrivariate_polynomial_fourth_axis_constraint(
        &polynomial,
        &constraint,
        CurveIntersectionResultantConfig::default(),
    );
    assert_eq!(
        resultant.status,
        TrivariateConstraintResultantStatus::Constructed
    );
    assert_eq!(resultant.degree_bounds, [4, 0, 0]);

    let report = subresultant_quadrivariate_polynomial_fourth_axis_constraint(
        &polynomial,
        &constraint,
        1,
        CurveIntersectionResultantConfig::default(),
    );
    assert_eq!(
        report.status,
        TrivariateConstraintSubresultantStatus::Constructed
    );
    assert_eq!(report.degree_bounds, [2, 0, 0]);
    assert_eq!(report.coefficients.len(), 2);
    let alpha = real(2).sqrt().unwrap();
    let power = |value: &Real, exponent: usize| {
        (0..exponent).fold(Real::one(), |product, _| product * value)
    };
    let evaluate = |polynomial: &TrivariatePolynomial| {
        polynomial
            .coefficients
            .iter()
            .enumerate()
            .fold(Real::zero(), |sum, (exponent, planes)| {
                sum + planes
                    .first()
                    .and_then(|row| row.first())
                    .cloned()
                    .unwrap_or_else(Real::zero)
                    * power(&alpha, exponent)
            })
    };
    let gcd = report.coefficients.iter().map(evaluate).collect::<Vec<_>>();
    assert_ne!(gcd[1], Real::zero());
    assert_eq!(&gcd[0] + &alpha * &gcd[1], Real::zero());
}

/// Compare every coefficient of the fourth-axis projection with (a+b+c)²−2
/// and replay its value at (1,2,3).
#[test]
fn quadrivariate_fourth_axis_resultant_retains_all_three_source_axes() {
    // F=t-(a+b+c), H=t^2-2, so Res_t(H,F)=(a+b+c)^2-2.
    let mut coefficients = vec![vec![vec![vec![real(0); 2]; 2]; 2]; 2];
    coefficients[0][0][0][1] = real(1);
    coefficients[1][0][0][0] = real(-1);
    coefficients[0][1][0][0] = real(-1);
    coefficients[0][0][1][0] = real(-1);
    let report = resultant_quadrivariate_polynomial_fourth_axis_constraint(
        &QuadrivariatePolynomial::new(coefficients),
        &[real(-2), real(0), real(1)],
        CurveIntersectionResultantConfig::default(),
    );
    assert_eq!(
        report.status,
        TrivariateConstraintResultantStatus::Constructed
    );
    assert_eq!(report.degree_bounds, [2, 2, 2]);
    let resultant = report.resultant.unwrap();
    let expected = TrivariatePolynomial::new(vec![
        vec![
            vec![real(-2), real(0), real(1)],
            vec![real(0), real(2)],
            vec![real(1)],
        ],
        vec![vec![real(0), real(2)], vec![real(2)]],
        vec![vec![real(1)]],
    ]);
    assert_eq!(resultant, expected);
    let values = [real(1), real(2), real(3)];
    let power = |value: &Real, exponent: usize| {
        (0..exponent).fold(Real::one(), |product, _| product * value)
    };
    let mut evaluated = Real::zero();
    for (first, planes) in resultant.coefficients.iter().enumerate() {
        for (second, row) in planes.iter().enumerate() {
            for (third, coefficient) in row.iter().enumerate() {
                evaluated += coefficient
                    * power(&values[0], first)
                    * power(&values[1], second)
                    * power(&values[2], third);
            }
        }
    }
    assert_eq!(evaluated, real(34));
}

/// Check the empty determinant, a mismatched matrix shape, an exact polynomial pivot swap and a
/// repeated row.
#[test]
fn polynomial_determinant_preserves_singular_and_swapped_pivots() {
    assert_eq!(
        determinant_polynomial_matrix(&[], 0).unwrap(),
        Some(vec![real(1)])
    );
    assert_eq!(determinant_polynomial_matrix(&[], 1).unwrap(), None);
    let matrix = vec![
        vec![real(0)],
        vec![real(1), real(1)],
        vec![real(2)],
        vec![real(0), real(1)],
        vec![real(3)],
        vec![real(0)],
        vec![real(2)],
        vec![real(0)],
        vec![real(0), real(1)],
    ];
    assert_eq!(
        determinant_polynomial_matrix(&matrix, 3).unwrap(),
        Some(vec![real(-12), real(0), real(-1), real(-1)])
    );
    let mut singular = matrix;
    for column in 0..3 {
        singular[6 + column] = singular[column].clone();
    }
    assert_eq!(
        determinant_polynomial_matrix(&singular, 3).unwrap(),
        Some(vec![real(0)])
    );
}

/// Scale three rows by fractions involving 2^1024+17 and compare the determinant with the base
/// polynomial times all three scales.
#[test]
fn polynomial_determinant_restores_wide_rational_row_scales() {
    let matrix: Vec<Vec<Real>> = vec![
        vec![],
        vec![real(1), real(1)],
        vec![real(2)],
        vec![real(0), real(1)],
        vec![real(3)],
        vec![],
        vec![real(2)],
        vec![],
        vec![real(0), real(1)],
    ];
    let wide = real(2).powi_i64(1024).unwrap() + real(17);
    let scales = [
        (&wide / real(3)).unwrap(),
        (real(-7) / real(31)).unwrap(),
        (real(11) / (real(5) * &wide)).unwrap(),
    ];
    let determinant_scale = scales
        .iter()
        .fold(Real::one(), |value, scale| value * scale);
    let scaled = matrix
        .iter()
        .enumerate()
        .map(|(index, entry)| {
            entry
                .iter()
                .map(|value| value * &scales[index / 3])
                .collect()
        })
        .collect::<Vec<_>>();
    let expected = [-12, 0, -1, -1]
        .into_iter()
        .map(|value| real(value) * &determinant_scale)
        .collect::<Vec<_>>();
    assert_eq!(
        determinant_polynomial_matrix(&scaled, 3).unwrap(),
        Some(expected)
    );
    assert!(
        determinant_polynomial_matrix(&[vec![Real::pi()]], 1)
            .unwrap()
            .is_none()
    );
}

/// Strip only factors certified rootless on the unit square. Check algebraic interior roots and
/// both included endpoints on each axis.
#[test]
fn axis_saturation_preserves_rootful_fibers_and_closed_boundaries() {
    let expected = [
        BivariatePolynomial::new(vec![vec![real(1), real(1)]]),
        BivariatePolynomial::new(vec![vec![real(2), real(1)]]),
    ];
    let alpha = (real(1) / real(2)).unwrap().sqrt().unwrap();
    for (constant, slope, rootless) in [
        (real(2), real(1), true),
        (alpha.clone(), real(1), true),
        (-alpha, real(1), false),
        (real(-1), real(2), false),
        (real(0), real(1), false),
        (real(-1), real(1), false),
    ] {
        for parameter in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let factor = match parameter {
                CurveResultantParameter::First => {
                    BivariatePolynomial::new(vec![vec![constant.clone()], vec![slope.clone()]])
                }
                CurveResultantParameter::Second => {
                    BivariatePolynomial::new(vec![vec![constant.clone(), slope.clone()]])
                }
            };
            let equations = [
                multiply_bivariate(&factor, &expected[0]),
                multiply_bivariate(&factor, &expected[1]),
            ];
            let result =
                saturate_rootless_bivariate_axis_factors(&equations, [[&real(0), &real(1)]; 2]);
            if rootless {
                let Classification::Decided(Some(result)) = result else {
                    panic!("rootless factors may be removed exactly");
                };
                for (actual, expected) in result.iter().zip(&expected) {
                    assert_bivariate_exactly_equal(actual, expected);
                }
            } else {
                assert!(
                    matches!(result, Classification::Decided(None)),
                    "a factor root belongs to the closed solution set"
                );
            }
        }
    }
    assert_eq!(
        saturate_rootless_bivariate_axis_factors(&expected, [[&real(0), &real(1)]; 2]),
        Classification::Decided(None)
    );
}

/// The factor x−2 can be removed on `[0,1]` or the singleton {1}. A box containing its root or a
/// reversed box yields no reduction.
#[test]
fn axis_saturation_uses_the_requested_exact_rectangle() {
    let common = BivariatePolynomial::new(vec![vec![real(-2)], vec![real(1)]]);
    let equations = [
        multiply_bivariate(
            &common,
            &BivariatePolynomial::new(vec![vec![real(1), real(1)]]),
        ),
        multiply_bivariate(
            &common,
            &BivariatePolynomial::new(vec![vec![real(2), real(1)]]),
        ),
    ];
    assert!(matches!(
        saturate_rootless_bivariate_axis_factors(&equations, [[&real(0), &real(1)]; 2]),
        Classification::Decided(Some(_))
    ));
    assert!(matches!(
        saturate_rootless_bivariate_axis_factors(&equations, [[&real(1), &real(3)]; 2]),
        Classification::Decided(None)
    ));
    assert!(matches!(
        saturate_rootless_bivariate_axis_factors(&equations, [[&real(1), &real(0)]; 2]),
        Classification::Decided(None)
    ));
    assert!(matches!(
        saturate_rootless_bivariate_axis_factors(&equations, [[&real(1), &real(1)]; 2]),
        Classification::Decided(Some(_))
    ));
}

/// Replay the persisted ragged-grid witness as x·(−1)=−x. Perturbing its
/// empty constant row produces 1−x, whose remainder modulo x is one.
#[test]
fn exact_division_distinguishes_an_empty_constant_row_from_a_nonzero_remainder() {
    let divisor = BivariatePolynomial::new(vec![vec![], vec![real(1)]]);
    let dividend = BivariatePolynomial::new(vec![vec![], vec![real(-1)]]);
    assert_eq!(
        dividend.exact_quotient(&divisor),
        Classification::Decided(BivariatePolynomial::new(vec![vec![real(-1)]]))
    );
    let perturbed = BivariatePolynomial::new(vec![vec![real(1)], vec![real(-1)]]);
    assert_eq!(
        perturbed.exact_quotient(&divisor),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
}

proptest! {
    /// Check the degree-eight bound and compare a generated four-by-four polynomial determinant
    /// with the signed permutation sum at nine nodes.
    #[test]
    fn generated_polynomial_determinant_matches_scalar_permutation_expansion(
        coefficients in prop::collection::vec(-3_i8..=3, 48),
    ) {
        let matrix = coefficients.chunks(3).enumerate()
            .map(|(index, entry)| entry.iter().enumerate().map(|(power, value)| {
                (real(i64::from(*value)) / real(2 + ((index + power) % 5) as i64)).unwrap()
            }).collect())
            .collect::<Vec<Vec<Real>>>();
        let determinant = determinant_polynomial_matrix(&matrix, 4).unwrap()
            .expect("a rational polynomial matrix admits exact fraction-free elimination");
        prop_assert!(determinant.len() <= 9);
        // Both determinants have degree at most eight. Nine independent
        // scalar evaluations certify equality as polynomials, including
        // values where the polynomial elimination's pivots vanish.
        for sample in -4..=4 {
            let parameter = real(sample);
            let entries = matrix.iter().map(|entry| Real::eval_poly(entry, &parameter))
                .collect::<Vec<_>>();
            let mut expected = Real::zero();
            for a in 0..4 {
                for b in 0..4 {
                    for c in 0..4 {
                        for d in 0..4 {
                            let columns = [a, b, c, d];
                            if (0..4).any(|i| (i + 1..4).any(|j| columns[i] == columns[j])) {
                                continue;
                            }
                            let inversions = (0..4).map(|i| (i + 1..4)
                                .filter(|j| columns[i] > columns[*j]).count()).sum::<usize>();
                            let term = &entries[a] * &entries[4 + b]
                                * &entries[8 + c] * &entries[12 + d];
                            if inversions % 2 == 0 { expected += term; } else { expected -= term; }
                        }
                    }
                }
            }
            prop_assert_eq!(Real::eval_poly(&determinant, &parameter), expected);
        }
    }

    /// Generate bounded ragged coefficient grids and recover the authored quotient for every
    /// admitted nonzero divisor.
    #[test]
    fn generated_exact_bivariate_division_replays_ragged_products(
        divisor_coefficients in prop::collection::vec(-3_i8..=3, 1..=9),
        quotient_coefficients in prop::collection::vec(-3_i8..=3, 1..=9),
    ) {
        let polynomial = |coefficients: Vec<i8>| {
            finish_bivariate(
                coefficients
                    .chunks(3)
                    .map(|row| row.iter().map(|coefficient| real(i64::from(*coefficient))).collect())
                    .collect(),
            ).unwrap()
        };
        let divisor = polynomial(divisor_coefficients);
        prop_assume!(!exact_bivariate_is_zero(&divisor));
        let quotient = polynomial(quotient_coefficients);
        let dividend = multiply_bivariate(&divisor, &quotient);

        prop_assert_eq!(dividend.certify_multiple_of(&divisor), Classification::Decided(()));
        prop_assert_eq!(
            dividend.exact_quotient(&divisor),
            Classification::Decided(quotient)
        );
    }

    /// Add one to a multiple of a nonconstant divisor and require exact division to reject the
    /// resulting nonzero remainder.
    #[test]
    fn generated_exact_bivariate_division_rejects_a_perturbed_product(
        divisor_coefficients in prop::collection::vec(-3_i8..=3, 2..=9),
        quotient_coefficients in prop::collection::vec(-3_i8..=3, 1..=9),
    ) {
        let polynomial = |coefficients: Vec<i8>| {
            finish_bivariate(
                coefficients
                    .chunks(3)
                    .map(|row| row.iter().map(|coefficient| real(i64::from(*coefficient))).collect())
                    .collect(),
            ).unwrap()
        };
        let divisor = polynomial(divisor_coefficients);
        let Some((first_power, second_power, _)) =
            leading_bivariate_term(&divisor.coefficients)
        else {
            prop_assume!(false);
            unreachable!();
        };
        prop_assume!(first_power != 0 || second_power != 0);
        let quotient = polynomial(quotient_coefficients);
        let mut perturbed = multiply_bivariate(&divisor, &quotient);
        if perturbed.coefficients[0].is_empty() {
            perturbed.coefficients[0].push(Real::zero());
        }
        perturbed.coefficients[0][0] += real(1);

        prop_assert_eq!(
            perturbed.certify_multiple_of(&divisor),
            Classification::Uncertain(UncertaintyReason::Predicate)
        );
        prop_assert_eq!(perturbed.exact_quotient(&divisor),Classification::Uncertain(UncertaintyReason::Predicate));
    }

    /// Project y=t² onto generated horizontal levels h and check the full coefficient sequence of
    /// t²−h.
    #[test]
    fn generated_horizontal_line_intersects_parabola_at_exact_height(
        height in 1_i16..=32,
    ) {
        let height = i64::from(height);
        let parabola = PolynomialParametricCurve2::new(
            vec![real(0), real(1)],
            vec![real(0), real(0), real(1)],
        );
        let horizontal = PolynomialParametricCurve2::new(
            vec![real(0), real(1)],
            vec![real(height)],
        );

        let report = resultant_parametric_curve_intersection(
            &parabola,
            &horizontal,
            CurveResultantParameter::First,
            CurveIntersectionResultantConfig::default(),
        );

        prop_assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
        prop_assert_eq!(
            report.resultant_coefficients,
            vec![real(-height), real(0), real(1)]
        );
    }

    /// For generated heights h project t²/(1+t)=h and require coefficients of t²−ht−h.
    #[test]
    fn generated_rational_weighted_parabola_resultant_cross_multiplies_height(
        height in 1_i16..=32,
    ) {
        let height = i64::from(height);
        let weighted_parabola = RationalParametricCurve2::new(
            vec![real(0), real(1)],
            vec![real(0), real(0), real(1)],
            vec![real(1), real(1)],
        );
        let horizontal = RationalParametricCurve2::from_polynomial(
            &PolynomialParametricCurve2::new(vec![real(0), real(1)], vec![real(height)]),
        );

        let report = resultant_rational_parametric_curve_intersection(
            &weighted_parabola,
            &horizontal,
            CurveResultantParameter::First,
            CurveIntersectionResultantConfig::default(),
        );

        prop_assert_eq!(report.status, CurveIntersectionResultantStatus::Constructed);
        prop_assert_eq!(
            report.resultant_coefficients,
            vec![real(-height), real(-height), real(1)]
        );
    }
}

/// For f = u²−t and g = u²−1 the signed first minor is t−1,
/// independent of u. Neither input has a cubic term.
#[test]
fn padded_subresultant() {
    let p = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1), real(0)],
        vec![real(-1)],
    ]);
    let q = BivariatePolynomial::new(vec![vec![real(-1), real(0), real(1), real(0)]]);
    let (rows, bound) = common_fiber_subresultant_coefficients(
        &p,
        &q,
        CurveResultantParameter::First,
        1,
        2,
        0,
        2,
        1,
        CurveIntersectionResultantConfig::default(),
    )
    .unwrap();
    assert_eq!(bound, 1);
    assert_eq!(rows, [vec![real(-1), real(1)], vec![real(0)]]);
}
