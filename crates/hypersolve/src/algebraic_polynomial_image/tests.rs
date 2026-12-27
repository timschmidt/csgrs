//! Exact point selection, resultant carriers, and bounded refusal for polynomial images.

use hyperlimit::compare_reals;
use proptest::prelude::*;

use super::*;

/// Construct an integer coefficient or endpoint with its exact rational payload.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Construct a rational fixture value from an integer numerator and a positive denominator.
fn fraction(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).unwrap())
}

/// Select the positive root of x²−2 on (1, 2] without supplying a point witness.
fn sqrt_two_positive() -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: crate::SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    }
}

/// Recover the owned source endpoint as a singleton through a cubic map and through decreasing squaring.
#[test]
fn polynomial_images_preserve_closed_and_reversed_endpoint_ownership() {
    for (polynomial, lower, upper, image, expected) in [
        // H=x^2-x^3, P=2*H*(H-1/2). The only source root in (1/2,1] is 1.
        (
            vec![
                real(0),
                real(0),
                real(-1),
                real(1),
                real(2),
                real(-4),
                real(2),
            ],
            fraction(1, 2),
            real(1),
            vec![real(0), real(0), real(1), real(-1)],
            real(0),
        ),
        // Squaring maps the owned -1 to the closed lower bound and the
        // excluded -2 to the open upper bound of [1,4).
        (
            vec![real(2), real(3), real(1)],
            real(-2),
            real(-1),
            vec![real(0), real(0), real(1)],
            real(1),
        ),
    ] {
        let source = AlgebraicRootRepresentation {
            polynomial_coefficients: polynomial,
            interval: IsolatedRootInterval {
                lower,
                upper,
                exact_root: None,
                distinct_root_count: 1,
            },
            ..sqrt_two_positive()
        };
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report = transform_algebraic_root_polynomial_image(&source, &image, policy);
            assert_eq!(
                report.status,
                AlgebraicRootPolynomialImageStatus::Transformed
            );
            let result = report.representation.unwrap();
            assert!(result.exact_point_witness() == Some(&expected));
            assert_eq!(
                validate_algebraic_root_representation(&result, PredicatePolicy::STRICT).status,
                AlgebraicRootValidationStatus::Valid
            );
        }
    }
}

/// Use x²=2 to produce both the linear image equation y−2 and its exact point witness.
#[test]
fn polynomial_image_constructs_square_of_sqrt_two() {
    let report = transform_algebraic_root_polynomial_image(
        &sqrt_two_positive(),
        &[Real::zero(), Real::zero(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootPolynomialImageStatus::Transformed
    );
    let root = report.representation.as_ref().unwrap();
    assert_eq!(root.polynomial_coefficients, vec![real(-2), Real::one()]);
    assert_eq!(root.exact_point_witness(), Some(&real(2)));
    assert_eq!(
        report.image_coefficients,
        vec![Real::zero(), Real::zero(), Real::one()]
    );
    assert!(root.is_valid());
}

/// Strip high zero coefficients after source replay. The zero map and the
/// decreasing affine map retain their selected values and original source identifiers.
#[test]
fn padded_polynomial_images_preserve_selection_and_source() {
    let mut source = sqrt_two_positive();
    source.constraint_index = 11;
    source.symbol = crate::SymbolId(3);
    source.interval_index = 1;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (map, expected) in [
            (vec![real(0)], real(0)),
            (
                vec![real(1), real(-2)],
                real(1) - real(2) * real(2).sqrt().unwrap(),
            ),
        ] {
            let mut padded = map.clone();
            padded.extend([real(0), real(0)]);
            let report = transform_algebraic_root_polynomial_image(&source, &padded, policy);
            assert_eq!(
                report.status,
                AlgebraicRootPolynomialImageStatus::Transformed
            );
            assert_eq!(report.image_coefficients, map);
            let selected = report.representation.unwrap();
            assert_eq!(selected.constraint_index, source.constraint_index);
            assert_eq!(selected.symbol, source.symbol);
            assert_eq!(selected.interval_index, source.interval_index);
            let expected = AlgebraicRootRepresentation::from_exact_value(&expected).unwrap();
            assert_eq!(
                crate::compare_algebraic_root_representations(&selected, &expected, policy)
                    .ordering,
                Some(Ordering::Equal)
            );
        }
    }
}

/// Retain the authored map 3x²−1 while certifying its value 5 at the selected root.
#[test]
fn polynomial_image_detects_a_constant_source_relation() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_polynomial_image(
            &sqrt_two_positive(),
            &[real(-1), Real::zero(), real(3)],
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicRootPolynomialImageStatus::Transformed
        );
        assert_eq!(
            report.representation.unwrap().exact_point_witness(),
            Some(&real(5))
        );
        assert_eq!(
            report.image_coefficients,
            vec![real(-1), Real::zero(), real(3)]
        );
    }
}

/// Reduce (x²−2)⁴ before constructing the singleton 2 and the quadratic carrier for 2+√2.
#[test]
fn polynomial_image_square_frees_an_oversized_repeated_carrier() {
    let repeated = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![
            real(16),
            Real::zero(),
            real(-32),
            Real::zero(),
            real(24),
            Real::zero(),
            real(-8),
            Real::zero(),
            Real::one(),
        ],
        ..sqrt_two_positive()
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let constant = transform_algebraic_root_polynomial_image(
            &repeated,
            &[Real::zero(), Real::zero(), Real::one()],
            policy,
        );
        assert_eq!(
            constant.status,
            AlgebraicRootPolynomialImageStatus::Transformed
        );
        assert_eq!(
            constant.representation.unwrap().exact_point_witness(),
            Some(&real(2))
        );

        let report = transform_algebraic_root_polynomial_image(
            &repeated,
            &[Real::zero(), Real::one(), Real::one()],
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicRootPolynomialImageStatus::Transformed
        );
        let image = report.representation.unwrap();
        assert_eq!(
            image.polynomial_coefficients,
            vec![real(2), real(-4), Real::one()]
        );
        assert_eq!(
            validate_algebraic_root_representation(&image, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid
        );
    }
}

/// Reject the degree-seven square-free carrier and quadratic map whose combined degree exceeds eight.
#[test]
fn polynomial_image_keeps_the_degree_cap_after_square_free_reduction() {
    let square_free = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![
            real(-20),
            Real::zero(),
            real(10),
            Real::zero(),
            Real::zero(),
            real(-2),
            Real::zero(),
            Real::one(),
        ],
        ..sqrt_two_positive()
    };
    let report = transform_algebraic_root_polynomial_image(
        &square_free,
        &[Real::zero(), Real::one(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        report.status,
        AlgebraicRootPolynomialImageStatus::UnsupportedDegree
    );
    assert!(report.representation.is_none());
}

/// Reverse the saved bounds after admission and require live replay to reject the stale selection.
#[test]
fn polynomial_image_replays_cached_source_validation_strictly() {
    let mut stale = sqrt_two_positive();
    stale.interval.lower = real(2);
    stale.interval.upper = real(1);
    assert!(stale.is_valid());

    let map = [Real::zero(), Real::one(), Real::one(), Real::zero()];
    let report =
        transform_algebraic_root_polynomial_image(&stale, &map, PredicatePolicy::APPROXIMATE_512);
    assert_eq!(
        report.status,
        AlgebraicRootPolynomialImageStatus::InvalidEvidence
    );
    assert!(report.representation.is_none());
    assert_eq!(report.image_coefficients, map);
}

/// An empty map is malformed. An exact normal coefficient without rational
/// storage and a valid radical singleton both reach the representation limit.
#[test]
fn polynomial_image_rejects_empty_and_nonrational_authored_storage() {
    let empty = transform_algebraic_root_polynomial_image(
        &sqrt_two_positive(),
        &[],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        empty.status,
        AlgebraicRootPolynomialImageStatus::InvalidImagePolynomial
    );

    let exact_normal_zero =
        real(2).powi_i64(-3000).unwrap() - crate::test_support::exact_normal_positive();
    assert!(exact_normal_zero.exact_rational_ref().is_none());
    let unsupported = transform_algebraic_root_polynomial_image(
        &sqrt_two_positive(),
        &[Real::zero(), Real::one(), exact_normal_zero],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        unsupported.status,
        AlgebraicRootPolynomialImageStatus::UnsupportedScalarRepresentation
    );
    assert!(unsupported.representation.is_none());

    let nonrational_endpoint = real(2).sqrt().unwrap();
    assert!(nonrational_endpoint.exact_rational_ref().is_none());
    let mut nonrational_interval = sqrt_two_positive();
    nonrational_interval.interval = IsolatedRootInterval {
        lower: nonrational_endpoint.clone(),
        upper: nonrational_endpoint,
        exact_root: None,
        distinct_root_count: 1,
    };
    assert_eq!(
        validate_algebraic_root_representation(&nonrational_interval, PredicatePolicy::STRICT)
            .status,
        AlgebraicRootValidationStatus::Valid
    );
    let unsupported = transform_algebraic_root_polynomial_image(
        &nonrational_interval,
        &[Real::zero(), Real::one(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        unsupported.status,
        AlgebraicRootPolynomialImageStatus::UnsupportedScalarRepresentation
    );
    assert!(unsupported.representation.is_none());
}

/// Select 2+√2 by its quadratic equation and the image bounds 2 and 6.
#[test]
fn polynomial_image_constructs_quadratic_expression_of_sqrt_two() {
    let report = transform_algebraic_root_polynomial_image(
        &sqrt_two_positive(),
        &[Real::zero(), Real::one(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootPolynomialImageStatus::Transformed
    );
    let root = report.representation.as_ref().unwrap();
    assert_eq!(
        root.polynomial_coefficients,
        vec![real(2), real(-4), Real::one()]
    );
    assert_eq!(root.interval.lower, real(2));
    assert_eq!(root.interval.upper, real(6));
    assert!(root.is_valid());
}

/// Check the integer carrier for 21/55+√2/7 and the two endpoint images of the authored rational map.
#[test]
fn polynomial_image_clears_disparate_denominators_before_elimination() {
    let represented = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![fraction(-2, 3), Real::zero(), fraction(1, 3)],
        ..sqrt_two_positive()
    };
    let image_polynomial = [fraction(1, 5), fraction(1, 7), fraction(1, 11)];
    let report = transform_algebraic_root_polynomial_image(
        &represented,
        &image_polynomial,
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootPolynomialImageStatus::Transformed
    );
    let image = report.representation.as_ref().unwrap();
    assert!(image.is_valid());
    // At x²=2 the map is y=21/55+x/7, so 49(55y−21)²=2·55².
    assert_eq!(
        image.polynomial_coefficients,
        vec![real(15_559), real(-113_190), real(148_225)]
    );
    assert_eq!(image.interval.lower, fraction(167, 385));
    assert_eq!(image.interval.upper, fraction(327, 385));
    assert_eq!(
        image.interval.lower,
        evaluate_rational_polynomial(&image_polynomial, &real(1)).unwrap()
    );
    assert_eq!(
        image.interval.upper,
        evaluate_rational_polynomial(&image_polynomial, &real(2)).unwrap()
    );
    assert!(image.polynomial_coefficients.iter().all(|coefficient| {
        coefficient
            .exact_rational_ref()
            .is_some_and(Rational::is_integer)
    }));
}

/// Select the negative root 2−3√2 when the derivative 2x−3 changes sign inside the source interval.
#[test]
fn polynomial_image_refines_a_nonmonotone_source_interval() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_polynomial_image(
            &sqrt_two_positive(),
            &[Real::zero(), real(-3), Real::one()],
            policy,
        );

        assert_eq!(
            report.status,
            AlgebraicRootPolynomialImageStatus::Transformed
        );
        let image = report.representation.as_ref().unwrap();
        assert!(image.is_valid());
        assert_eq!(
            image.polynomial_coefficients,
            vec![real(-14), real(-4), Real::one()]
        );
        let expected = AlgebraicRootRepresentation::from_exact_value(
            &(real(2) - real(3) * real(2).sqrt().unwrap()),
        )
        .unwrap();
        assert_eq!(
            crate::compare_algebraic_root_representations(image, &expected, policy).ordering,
            Some(Ordering::Equal)
        );
    }
}

/// Select −4√2 for x³−6x at √2, where the derivative vanishes.
#[test]
fn polynomial_image_represents_a_stationary_algebraic_map() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_polynomial_image(
            &sqrt_two_positive(),
            &[Real::zero(), real(-6), Real::zero(), Real::one()],
            policy,
        );

        assert_eq!(
            report.status,
            AlgebraicRootPolynomialImageStatus::Transformed
        );
        let image = report.representation.as_ref().unwrap();
        assert_eq!(
            image.polynomial_coefficients,
            vec![real(-32), Real::zero(), Real::one()]
        );
        assert!(image.is_valid());
        let expected =
            AlgebraicRootRepresentation::from_exact_value(&(real(-4) * real(2).sqrt().unwrap()))
                .unwrap();
        assert_eq!(
            crate::compare_algebraic_root_representations(image, &expected, policy).ordering,
            Some(Ordering::Equal)
        );
    }
}

/// Exclude the image −3 of the unselected source root 3 while retaining the image of positive √2.
#[test]
fn polynomial_image_refines_away_a_foreign_resultant_root() {
    let mut selected = sqrt_two_positive();
    selected.polynomial_coefficients = vec![real(6), real(-2), real(-3), Real::one()];
    selected.validation =
        validate_algebraic_root_representation(&selected, PredicatePolicy::STRICT);
    assert!(selected.is_valid());

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_polynomial_image(
            &selected,
            &[Real::zero(), real(-4), Real::one()],
            policy,
        );

        assert_eq!(
            report.status,
            AlgebraicRootPolynomialImageStatus::Transformed
        );
        let image = report.representation.as_ref().unwrap();
        assert!(image.is_valid());
        assert_eq!(
            compare_reals(&image.interval.upper, &real(-3), policy).value(),
            Some(Ordering::Less)
        );
    }
}

/// Evaluate 1+2x+3x² at the supplied point 3 and retain the map alongside the singleton 34.
#[test]
fn polynomial_image_preserves_rational_witnesses() {
    let rational = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(-3), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(3),
            upper: real(3),
            exact_root: Some(real(3)),
            distinct_root_count: 1,
        },
        ..sqrt_two_positive()
    };
    let report = transform_algebraic_root_polynomial_image(
        &rational,
        &[real(1), real(2), real(3)],
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootPolynomialImageStatus::Transformed
    );
    let root = report.representation.as_ref().unwrap();
    assert_eq!(root.exact_point_witness(), Some(&real(34)));
    assert_eq!(report.image_coefficients, vec![real(1), real(2), real(3)]);
    assert!(root.is_valid());
}

proptest! {
    /// Require decided containment of independently evaluated endpoint and midpoint values, including zero-width inputs.
    #[test]
    fn generated_interval_horner_contains_endpoint_and_midpoint_values(
        coefficients in prop::collection::vec(-8_i64..=8, 1..8),
        lower in -4_i64..=4,
        width in 0_i64..=4,
    ) {
        let upper = lower + width;
        let polynomial = coefficients.into_iter().map(real).collect::<Vec<_>>();
        let enclosure = evaluate_interval_polynomial(
            &polynomial,
            &RealInterval {
                lower: real(lower),
                upper: real(upper),
            },
        )
        .unwrap();
        let midpoint = (real(lower) + real(upper)) / real(2);
        for point in [real(lower), midpoint.unwrap(), real(upper)] {
            let value = evaluate_rational_polynomial(&polynomial, &point).unwrap();
            let mut power = Real::one();
            let mut expected = Real::zero();
            for coefficient in &polynomial {
                expected += coefficient * &power;
                power = &power * &point;
            }
            prop_assert_eq!(&value, &expected);
            let lower_order = compare_reals(&enclosure.lower, &value, PredicatePolicy::STRICT).value();
            let upper_order = compare_reals(&enclosure.upper, &value, PredicatePolicy::STRICT).value();
            prop_assert!(matches!(lower_order, Some(Ordering::Less | Ordering::Equal)));
            prop_assert!(matches!(upper_order, Some(Ordering::Greater | Ordering::Equal)));
        }
    }

    /// Generate q=kP+c for quadratic P and destroy the relation by changing only the linear coefficient.
    #[test]
    fn generated_constant_source_relations_are_detected_exactly(
        source_constant in -32_i64..=32,
        source_linear in -32_i64..=32,
        source_leading in (-16_i64..=16).prop_filter("nonzero leading coefficient", |value| *value != 0),
        scale in (-16_i64..=16).prop_filter("nonzero relation scale", |value| *value != 0),
        constant in -32_i64..=32,
    ) {
        let source = vec![
            real(source_constant),
            real(source_linear),
            real(source_leading),
        ];
        let image = vec![
            real(scale * source_constant + constant),
            real(scale * source_linear),
            real(scale * source_leading),
        ];
        prop_assert_eq!(
            exact_constant_source_relation(&source, &image),
            Some(real(constant))
        );

        let mut perturbed = image;
        perturbed[1] += Real::one();
        prop_assert_eq!(exact_constant_source_relation(&source, &perturbed), None);
    }

    /// Compare a generated quadratic image at an integer singleton with direct integer arithmetic and check source identity.
    #[test]
    fn generated_rational_witness_polynomial_image_matches_integer_evaluation(
        root in -12_i16..=12,
        constant in -12_i16..=12,
        linear in -12_i16..=12,
        quadratic in 1_i16..=12,
    ) {
        let root = i64::from(root);
        let constant = i64::from(constant);
        let linear = i64::from(linear);
        let quadratic = i64::from(quadratic);
        let represented = AlgebraicRootRepresentation {
            constraint_index: 7,
            symbol: crate::SymbolId(5),
            interval_index: 3,
            polynomial_coefficients: vec![real(-root), Real::one()],
            interval: IsolatedRootInterval {
                lower: real(root),
                upper: real(root),
                exact_root: Some(real(root)),
                distinct_root_count: 1,
            },
            ..sqrt_two_positive()
        };

        let report = transform_algebraic_root_polynomial_image(
            &represented,
            &[real(constant), real(linear), real(quadratic)],
            PredicatePolicy::APPROXIMATE_512,
        );

        prop_assert_eq!(report.status, AlgebraicRootPolynomialImageStatus::Transformed);
        prop_assert_eq!(
            report.image_coefficients,
            vec![real(constant), real(linear), real(quadratic)]
        );
        let expected = constant + linear * root + quadratic * root * root;
        let transformed = report.representation.as_ref().unwrap();
        prop_assert_eq!(transformed.constraint_index, represented.constraint_index);
        prop_assert_eq!(transformed.symbol, represented.symbol);
        prop_assert_eq!(transformed.interval_index, represented.interval_index);
        prop_assert_eq!(transformed.exact_point_witness(), Some(&real(expected)));
        prop_assert!(transformed.is_valid());
    }
}
