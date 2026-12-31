//! Domain, branch selection, reduction, replay and cache behavior of rational images.

use proptest::prelude::*;

use super::*;
use crate::SymbolId;

/// Create an exactly represented integer coefficient or endpoint.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Create an exact rational threshold or endpoint with a positive denominator.
fn fraction(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).unwrap())
}

/// Recover one half from proportional symbolic constants by point evaluation, coefficient recognition and interval transport.
#[test]
fn rational_image_divisions_reuse_policy_nonzero_evidence() {
    let denominator = crate::test_support::exact_normal_positive();
    let half = fraction(1, 2);
    let numerator = denominator.clone() * &half;

    let value = evaluate_rational_polynomial(
        core::slice::from_ref(&numerator),
        core::slice::from_ref(&denominator),
        &real(7),
        PredicatePolicy::STRICT,
    )
    .expect("the policy-certified constant denominator should divide");
    assert_eq!(value.exact_rational_normal_form(), half.exact_rational());
    assert_eq!(
        constant_rational_map_value(
            core::slice::from_ref(&numerator),
            core::slice::from_ref(&denominator),
            PredicatePolicy::STRICT,
        )
        .unwrap()
        .and_then(|value| value.exact_rational_normal_form()),
        half.exact_rational()
    );

    let interval = rational_image_interval(
        &IsolatedRootInterval {
            lower: real(0),
            upper: real(1),
            exact_root: Some(fraction(1, 3)),
            distinct_root_count: 1,
        },
        core::slice::from_ref(&numerator),
        core::slice::from_ref(&denominator),
        PredicatePolicy::STRICT,
    )
    .expect("policy-certified endpoint denominators should construct an image");
    assert_eq!(
        interval.lower.exact_rational_normal_form(),
        half.exact_rational()
    );
    assert_eq!(
        interval.upper.exact_rational_normal_form(),
        half.exact_rational()
    );

    assert!(
        crate::policy_division::reciprocal_with_policy(
            &crate::test_support::terminal_zero(),
            PredicatePolicy::STRICT,
        )
        .is_none()
    );
}

/// Select positive √2 on the interval from one to two without a cached point.
fn sqrt_two_positive() -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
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

/// Map the included source root 1 to the singleton 0 and exclude the foreign resultant root 1/4.
#[test]
fn rational_image_preserves_a_closed_lower_image_root() {
    // N=x^2-x^3, D=1+x; P=N*(4*N-D). The selected source root is 1,
    // whose image is zero, rather than the foreign eliminant root 1/4.
    let source = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![
            real(0),
            real(0),
            real(-1),
            real(0),
            real(5),
            real(-8),
            real(4),
        ],
        interval: IsolatedRootInterval {
            lower: fraction(1, 2),
            upper: real(1),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_two_positive()
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_rational_image(
            &source,
            &[real(0), real(0), real(1), real(-1)],
            &[real(1), real(1)],
            policy,
        );
        assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
        let result = report.representation.unwrap();
        assert!(result.exact_point_witness() == Some(&real(0)));
        assert_eq!(
            validate_algebraic_root_representation(&result, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid
        );
    }
}

/// Transport positive √2 by x/(1+x) and check the increasing endpoint images 1/2 and 2/3.
#[test]
fn rational_image_constructs_linear_fractional_value() {
    let report = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        &[Real::zero(), Real::one()],
        &[Real::one(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    let root = report.representation.as_ref().unwrap();
    assert!(root.is_valid());
    assert_eq!(root.interval.lower, (real(1) / real(2)).unwrap());
    assert_eq!(root.interval.upper, (real(2) / real(3)).unwrap());
}

/// Negate a half-open interval carrying an excluded endpoint root, then negate an included endpoint root.
#[test]
fn rational_image_preserves_partition_ownership_for_reversed_maps() {
    // (x - 1)(x^2 - 2) has an excluded root at the lower endpoint and
    // the selected sqrt(2) root in (1, 2]. Negation would move the
    // excluded -1 image to the included upper endpoint unless the source
    // interval is first refined.
    let mut source = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(2), real(-2), real(-1), Real::one()],
        ..sqrt_two_positive()
    };
    source.validation = validate_algebraic_root_representation(&source, PredicatePolicy::STRICT);
    assert!(source.is_valid());

    let report = transform_algebraic_root_rational_image(
        &source,
        &[Real::zero(), real(-1)],
        &[Real::one()],
        PredicatePolicy::STRICT,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    let image = report.representation.as_ref().unwrap();
    assert!(image.is_valid());
    assert_eq!(
        compare_reals(&image.interval.upper, &real(-1), PredicatePolicy::STRICT).value(),
        Some(Ordering::Less)
    );
    assert!(matches!(
        refine_isolated_univariate_polynomial_interval(
            &image.polynomial_coefficients,
            &image.interval,
            RootIsolationConfig {
                policy: PredicatePolicy::STRICT,
                max_interval_width: None,
                max_refinement_steps: 0,
            },
        )
        .status,
        IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
    ));

    // A selected root authored at the included upper endpoint becomes an
    // exact point before a decreasing map can place it on an excluded
    // image endpoint.
    let mut upper_endpoint = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(-2), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_two_positive()
    };
    upper_endpoint.validation =
        validate_algebraic_root_representation(&upper_endpoint, PredicatePolicy::STRICT);
    let report = transform_algebraic_root_rational_image(
        &upper_endpoint,
        &[Real::zero(), real(-1)],
        &[Real::one()],
        PredicatePolicy::STRICT,
    );
    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    assert_eq!(
        report
            .representation
            .as_ref()
            .unwrap()
            .exact_point_witness(),
        Some(&real(-2))
    );
}

/// Cancel x+3 after establishing it is nonzero on the selected branch of (x+3)(x²−2).
#[test]
fn rational_image_cancels_a_common_factor_outside_the_isolated_root() {
    // The represented root is sqrt(2), while the defining polynomial also
    // carries the root -3. The rational map is x after cancelling x + 3;
    // retaining that harmless common factor makes the direct resultant
    // vanish identically even though the denominator is positive on [1, 2].
    let mut root = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(-6), real(-2), real(3), real(1)],
        ..sqrt_two_positive()
    };
    root.validation = validate_algebraic_root_representation(&root, PredicatePolicy::STRICT);
    assert!(root.is_valid());

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_rational_image(
            &root,
            &[Real::zero(), real(3), Real::one()],
            &[real(3), Real::one()],
            policy,
        );

        assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
        let image = report.representation.as_ref().unwrap();
        assert!(image.is_valid());
        assert_eq!(image.interval.lower, real(1));
        assert_eq!(image.interval.upper, real(2));
    }
}

/// Compare both ordered component reports with separate image constructions on the shared denominator x+3.
#[test]
fn rational_image_batch_matches_independent_shared_denominator_transforms() {
    let root = sqrt_two_positive();
    let denominator = [real(3), Real::one()];
    let numerators = [
        [real(1), real(2), Real::one()],
        [real(-2), Real::one(), Real::one()],
    ];
    let reports = transform_algebraic_root_rational_images(
        &root,
        [&numerators[0], &numerators[1]],
        &denominator,
        PredicatePolicy::APPROXIMATE_512,
    );

    for (report, numerator) in reports.into_iter().zip(numerators) {
        assert_eq!(
            report,
            transform_algebraic_root_rational_image(
                &root,
                &numerator,
                &denominator,
                PredicatePolicy::APPROXIMATE_512,
            )
        );
    }
}

/// Use reversed bounds to check each rejected component and the zero-component return.
#[test]
fn rational_image_batch_preserves_invalid_source_reports_and_empty_noop() {
    let mut stale = sqrt_two_positive();
    stale.interval.upper = Real::zero();
    let denominator = [real(3), Real::one()];
    let numerators = [[real(1), real(2)], [real(-2), Real::one()]];
    let reports = transform_algebraic_root_rational_images(
        &stale,
        [&numerators[0], &numerators[1]],
        &denominator,
        PredicatePolicy::APPROXIMATE_512,
    );

    for (report, numerator) in reports.into_iter().zip(numerators) {
        assert_eq!(
            report,
            transform_algebraic_root_rational_image(
                &stale,
                &numerator,
                &denominator,
                PredicatePolicy::APPROXIMATE_512,
            )
        );
    }
    let empty: [AlgebraicRootRationalImageReport; 0] = transform_algebraic_root_rational_images(
        &stale,
        [],
        &denominator,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert!(empty.is_empty());
}

/// Check both component receipts after denominator refinement and after proving an algebraic pole.
#[test]
fn rational_image_batch_shares_strengthened_domain_evidence_exactly() {
    let numerators = [vec![Real::one()], vec![Real::zero(), Real::one()]];
    for denominator in [
        vec![real(2), real(-2), Real::one()],
        sqrt_two_positive().polynomial_coefficients,
    ] {
        let batch = transform_algebraic_root_rational_images(
            &sqrt_two_positive(),
            [&numerators[0], &numerators[1]],
            &denominator,
            PredicatePolicy::STRICT,
        );

        for (report, numerator) in batch.into_iter().zip(&numerators) {
            assert_eq!(
                report,
                transform_algebraic_root_rational_image(
                    &sqrt_two_positive(),
                    numerator,
                    &denominator,
                    PredicatePolicy::STRICT,
                )
            );
        }
    }
}

/// Apply the same nonlinear map to opposite conjugates and check the initialized derivative, integer coefficient and eliminant caches.
#[test]
fn rational_map_reuses_elimination_across_source_roots() {
    let mut positive = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![Real::zero(), real(-2), Real::zero(), Real::one()],
        ..sqrt_two_positive()
    };
    positive.validation =
        validate_algebraic_root_representation(&positive, PredicatePolicy::STRICT);
    let negative = AlgebraicRootRepresentation {
        interval: IsolatedRootInterval {
            lower: real(-2),
            upper: real(-1),
            exact_root: None,
            distinct_root_count: 1,
        },
        interval_index: 1,
        ..positive.clone()
    };
    let numerator = [Real::zero(), Real::one(), Real::one()];
    let denominator = [Real::one()];
    let map = AlgebraicRootRationalMap::new(
        positive.polynomial_coefficients.clone(),
        numerator.to_vec(),
        denominator.to_vec(),
        PredicatePolicy::APPROXIMATE_512,
    );
    assert!(map.resultant_polynomial.get().is_none());
    assert!(map.direct_map.get().is_none());

    for root in [&positive, &negative] {
        assert_eq!(
            map.transform(root),
            transform_algebraic_root_rational_image(
                root,
                &numerator,
                &denominator,
                PredicatePolicy::APPROXIMATE_512,
            )
        );
        assert!(map.resultant_polynomial.get().is_some());
        let direct_map = map
            .direct_map
            .get()
            .expect("direct map is retained after a transformed root");
        assert!(direct_map.derivative_numerator.get().is_some());
        assert!(direct_map.cleared_coefficients.get().is_some());
    }
}

/// Scale the source equation by two and check that the unmatched map leaves its own caches unused.
#[test]
fn rational_map_falls_back_for_a_distinct_source_polynomial() {
    let mut scaled = sqrt_two_positive();
    scaled.polynomial_coefficients = scaled
        .polynomial_coefficients
        .iter()
        .cloned()
        .map(|value| value * real(2))
        .collect();
    scaled.validation =
        validate_algebraic_root_representation(&scaled, PredicatePolicy::APPROXIMATE_512);
    assert!(scaled.is_valid());
    let numerator = [Real::zero(), Real::one(), Real::one()];
    let denominator = [Real::one()];
    let map = AlgebraicRootRationalMap::new(
        sqrt_two_positive().polynomial_coefficients,
        numerator.to_vec(),
        denominator.to_vec(),
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        map.transform(&scaled),
        transform_algebraic_root_rational_image(
            &scaled,
            &numerator,
            &denominator,
            PredicatePolicy::APPROXIMATE_512,
        )
    );
    assert!(map.direct_map.get().is_none());
    assert!(map.resultant_polynomial.get().is_none());
}

/// Reject the image 2+√2 against the closed unit interval before constructing any image artifacts.
#[test]
fn bounded_rational_image_skips_disjoint_elimination() {
    let report = transform_algebraic_root_rational_image_in_interval(
        &sqrt_two_positive(),
        &[real(2), Real::one()],
        &[Real::one()],
        &AlgebraicPolynomialValueInterval {
            lower: Real::zero(),
            upper: Real::one(),
        },
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootRationalImageStatus::ImageIntervalDisjoint
    );
    assert!(report.representation.is_none());
    assert!(report.numerator_image.is_none());
    assert!(report.denominator_image.is_none());
    assert!(report.quotient.is_none());
}

/// Keep √2−1 when its conservative enclosure meets the target, including a single shared endpoint.
#[test]
fn bounded_rational_image_retains_boundary_touching_enclosures() {
    let expected =
        AlgebraicRootRepresentation::from_exact_value(&(real(2).sqrt().unwrap() - real(1)))
            .unwrap();
    for (lower, upper) in [(0, 1), (-1, 0), (1, 2)] {
        let report = transform_algebraic_root_rational_image_in_interval(
            &sqrt_two_positive(),
            &[real(-1), Real::one()],
            &[Real::one()],
            &AlgebraicPolynomialValueInterval {
                lower: real(lower),
                upper: real(upper),
            },
            PredicatePolicy::APPROXIMATE_512,
        );
        assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
        let image = report.representation.unwrap();
        assert!(image.is_valid());
        assert_eq!(
            crate::compare_algebraic_root_representations(
                &image,
                &expected,
                PredicatePolicy::STRICT
            )
            .ordering,
            Some(Ordering::Equal)
        );
    }
}

/// Check that certified target separation leaves all three map caches empty and that a distant target preserves a pole verdict.
#[test]
fn rational_map_target_rejection_keeps_construction_caches_cold() {
    let root = sqrt_two_positive();
    let map = AlgebraicRootRationalMap::new(
        root.polynomial_coefficients.clone(),
        vec![real(2), Real::one()],
        vec![Real::one()],
        PredicatePolicy::STRICT,
    );
    let report = map.transform_in_interval(
        &root,
        &AlgebraicPolynomialValueInterval {
            lower: Real::zero(),
            upper: Real::one(),
        },
    );

    assert_eq!(
        report.status,
        AlgebraicRootRationalImageStatus::ImageIntervalDisjoint
    );
    assert!(map.direct_map.get().is_none());
    assert!(map.source_polynomial.get().is_none());
    assert!(map.resultant_polynomial.get().is_none());

    let pole = AlgebraicRootRationalMap::new(
        root.polynomial_coefficients.clone(),
        vec![Real::one()],
        root.polynomial_coefficients.clone(),
        PredicatePolicy::STRICT,
    )
    .transform_in_interval(
        &root,
        &AlgebraicPolynomialValueInterval {
            lower: real(100),
            upper: real(101),
        },
    );
    assert_eq!(
        pole.status,
        AlgebraicRootRationalImageStatus::CertifiedZeroDenominator
    );
}

/// Evaluate (1+2x+3x²)/(1+x) at the exact source point 3 and retain the rational point 34/4.
#[test]
fn rational_image_preserves_rational_witnesses() {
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

    let report = transform_algebraic_root_rational_image(
        &rational,
        &[real(1), real(2), real(3)],
        &[real(1), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    let root = report.representation.as_ref().unwrap();
    assert_eq!(
        root.exact_point_witness(),
        Some(&(real(34) / real(4)).unwrap())
    );
    assert!(root.is_valid());
}

/// Map a radical singleton by the identity and retain its exact-real evaluation and coincident bounds.
#[test]
fn rational_image_retains_an_arbitrary_exact_point_witness() {
    let sqrt_two_value = real(2).sqrt().unwrap();
    let source = AlgebraicRootRepresentation {
        interval: IsolatedRootInterval {
            lower: sqrt_two_value.clone(),
            upper: sqrt_two_value.clone(),
            exact_root: Some(sqrt_two_value.clone()),
            distinct_root_count: 1,
        },
        ..sqrt_two_positive()
    };

    let report = transform_algebraic_root_rational_image(
        &source,
        &[Real::zero(), Real::one()],
        &[Real::one()],
        PredicatePolicy::STRICT,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    assert_eq!(
        report.evaluation.status,
        AlgebraicRootRationalEvaluationStatus::EvaluatedExactRealWitness
    );
    let root = report.representation.as_ref().unwrap();
    assert_eq!(root.exact_point_witness(), Some(&sqrt_two_value));
    assert_eq!(root.interval.lower, sqrt_two_value);
    assert_eq!(root.interval.lower, root.interval.upper);
    assert!(root.is_valid());
}

/// Map the root of x−√2 by x/(1+x) and check direct construction of the point witness.
#[test]
fn rational_image_reuses_mobius_support_for_an_exact_real_source() {
    let sqrt_two_value = real(2).sqrt().unwrap();
    let source = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![-sqrt_two_value, Real::one()],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_two_positive()
    };
    let source = AlgebraicRootRepresentation {
        validation: validate_algebraic_root_representation(&source, PredicatePolicy::STRICT),
        ..source
    };
    assert!(source.is_valid());

    let report = transform_algebraic_root_rational_image(
        &source,
        &[Real::zero(), Real::one()],
        &[Real::one(), Real::one()],
        PredicatePolicy::STRICT,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    let image = report.representation.as_ref().unwrap();
    assert!(image.is_valid());
    assert_eq!(image.exact_point_witness(), Some(&image.interval.lower));
    assert!(report.numerator_image.is_none());
    assert!(report.denominator_image.is_none());
}

/// Use √2 as a constant map and as an affine offset without separate component constructions.
#[test]
fn rational_image_reuses_mobius_support_for_exact_real_map_coefficients() {
    let sqrt_two_value = real(2).sqrt().unwrap();
    let constant = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        core::slice::from_ref(&sqrt_two_value),
        &[Real::one()],
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        constant.status,
        AlgebraicRootRationalImageStatus::Transformed
    );
    let constant = constant.representation.as_ref().unwrap();
    assert_eq!(constant.exact_point_witness(), Some(&sqrt_two_value));
    assert_eq!(constant.interval.lower, sqrt_two_value);
    assert_eq!(constant.interval.lower, constant.interval.upper);

    let affine = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        &[sqrt_two_value, Real::one()],
        &[Real::one()],
        PredicatePolicy::STRICT,
    );
    assert_eq!(affine.status, AlgebraicRootRationalImageStatus::Transformed);
    assert!(affine.representation.as_ref().unwrap().is_valid());
    assert!(affine.numerator_image.is_none());
    assert!(affine.denominator_image.is_none());
}

/// A radical quadratic coefficient blocks either component of a nonlinear
/// quotient. Preserve which component failed in the nested image report.
#[test]
fn rational_image_distinguishes_unsupported_nonlinear_map_coefficients() {
    let sqrt_two_value = real(2).sqrt().unwrap();
    let unsupported_numerator = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        &[Real::one(), Real::zero(), sqrt_two_value.clone()],
        &[Real::one()],
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        unsupported_numerator.status,
        AlgebraicRootRationalImageStatus::UnsupportedScalarRepresentation
    );
    assert_eq!(
        unsupported_numerator
            .numerator_image
            .as_ref()
            .map(|report| &report.status),
        Some(&AlgebraicRootPolynomialImageStatus::UnsupportedScalarRepresentation)
    );

    let unsupported_denominator = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        &[Real::one()],
        &[real(10), Real::zero(), sqrt_two_value],
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        unsupported_denominator.status,
        AlgebraicRootRationalImageStatus::UnsupportedScalarRepresentation
    );
    assert_eq!(
        unsupported_denominator
            .denominator_image
            .as_ref()
            .map(|report| &report.status),
        Some(&AlgebraicRootPolynomialImageStatus::UnsupportedScalarRepresentation)
    );
}

/// Use x²+x=1 to recover the linear carrier y−2 and a singleton for 2x+2x².
#[test]
fn rational_image_promotes_a_repeated_rational_image_root() {
    let source = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(-1), Real::one(), Real::one()],
        interval: IsolatedRootInterval {
            lower: Real::zero(),
            upper: Real::one(),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_two_positive()
    };

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_rational_image(
            &source,
            &[Real::zero(), real(2), real(2)],
            &[Real::one()],
            policy,
        );

        assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
        let root = report.representation.as_ref().unwrap();
        assert_eq!(root.exact_point_witness(), Some(&real(2)));
        assert_eq!(root.polynomial_coefficients, vec![real(-2), Real::one()]);
        assert!(root.is_valid());
    }
}

/// Recover the original quadratic carrier for x/(x²−1) at √2 and preserve both authored coefficient vectors.
#[test]
fn rational_image_reduces_both_map_sides_modulo_the_source_relation() {
    let numerator = [Real::zero(), Real::one()];
    let denominator = [real(-1), Real::zero(), Real::one()];
    let report = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        &numerator,
        &denominator,
        PredicatePolicy::STRICT,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    assert_eq!(report.numerator_coefficients, numerator);
    assert_eq!(report.denominator_coefficients, denominator);
    let image = report.representation.as_ref().unwrap();
    assert_eq!(
        image.polynomial_coefficients,
        sqrt_two_positive().polynomial_coefficients
    );
    assert!(image.is_valid());
}

/// Apply the degree-twenty polynomial x¹⁸(x²−2)+x at √2 and check the reduced image carrier.
#[test]
fn rational_image_reduces_an_oversized_map_before_the_degree_budget() {
    let mut source_multiple = vec![Real::zero(); 19];
    source_multiple[18] = Real::one();
    let oversized = polynomial_sub(
        &polynomial_mul(
            &sqrt_two_positive().polynomial_coefficients,
            &source_multiple,
        )
        .unwrap(),
        &[Real::zero(), real(-1)],
    )
    .unwrap();
    assert_eq!(oversized.len(), 21);

    let report = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        &oversized,
        &[Real::one()],
        PredicatePolicy::STRICT,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    let image = report.representation.as_ref().unwrap();
    assert_eq!(
        image.polynomial_coefficients,
        sqrt_two_positive().polynomial_coefficients
    );
    assert!(image.is_valid());
}

/// Squaring √2 caches the reduced constant map and leaves the eliminant cache cold.
#[test]
fn rational_map_caches_a_source_reduced_map_without_forcing_a_resultant() {
    let root = sqrt_two_positive();
    let numerator = [Real::zero(), Real::zero(), Real::one()];
    let map = AlgebraicRootRationalMap::new(
        root.polynomial_coefficients.clone(),
        numerator.to_vec(),
        vec![Real::one()],
        PredicatePolicy::STRICT,
    );

    let report = map.transform(&root);

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    assert_eq!(
        report
            .representation
            .as_ref()
            .and_then(AlgebraicRootRepresentation::exact_point_witness),
        Some(&real(2))
    );
    let direct_map = map
        .direct_map
        .get()
        .expect("the retained direct map was initialized");
    assert!(direct_map.source_reduced_map.get().is_some());
    assert!(map.resultant_polynomial.get().is_none());
}

/// Construct 1/(√2−1) even though the initial source bracket starts at the pole 1.
#[test]
fn rational_image_refines_away_an_excluded_endpoint_pole() {
    let report = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        &[Real::one()],
        &[real(-1), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    assert!(report.representation.as_ref().unwrap().is_valid());
    assert!(report.numerator_image.is_none());
}

/// Certify 1/(x²−2x+2) at √2 when the initial Horner range of the positive denominator touches zero.
#[test]
fn rational_image_refines_a_dependency_broadened_denominator_interval() {
    // x^2 - 2x + 2 is strictly positive, but ordinary interval Horner on
    // [1, 2] produces [0, 2]. Exact coprimality proves sqrt(2) is not a
    // pole, after which bounded source refinement separates the range.
    let report = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        &[Real::one()],
        &[real(2), real(-2), Real::one()],
        PredicatePolicy::STRICT,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    assert_eq!(
        report.evaluation.status,
        AlgebraicRootRationalEvaluationStatus::IntervalEvaluated
    );
    assert!(report.representation.as_ref().unwrap().is_valid());
}

/// Require the authored pole at √2 in both 1/(x²−2) and (x²−2)/(x²−2).
#[test]
fn rational_image_certifies_an_algebraic_pole_before_cancellation() {
    for numerator in [vec![Real::one()], vec![real(-2), Real::zero(), Real::one()]] {
        let report = transform_algebraic_root_rational_image(
            &sqrt_two_positive(),
            &numerator,
            &[real(-2), Real::zero(), Real::one()],
            PredicatePolicy::STRICT,
        );

        assert_eq!(
            report.status,
            AlgebraicRootRationalImageStatus::CertifiedZeroDenominator
        );
        assert_eq!(
            report.evaluation.status,
            AlgebraicRootRationalEvaluationStatus::CertifiedZeroDenominator
        );
        assert!(report.representation.is_none());
        assert!(report.numerator_image.is_none());
    }
}

/// Reducing x³ to 20x−25 introduces a pole at 5/4 inside the original
/// selector. Endpoints on opposite sides cannot bound the selected image.
#[test]
fn reduced_denominator_pole_cannot_select_another_source_roots_image() {
    // P=(x+5)(x²−5x+5). Its root in (1,2] lies strictly below 3/2.
    // There x²−2x−2 < −2 and 0 < x³ < 27/8, so the quotient is below −1/2.
    let source = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(25), real(-20), real(0), real(1)],
        ..sqrt_two_positive()
    };
    let numerator = [real(-2), real(-2), real(1)];
    let denominator = [real(0), real(0), real(0), real(1)];
    let threshold = AlgebraicRootRepresentation::from_exact_value(&fraction(-1, 2)).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = AlgebraicRootRationalMap::new(
            source.polynomial_coefficients.clone(),
            numerator.to_vec(),
            denominator.to_vec(),
            policy,
        );
        let [batched] =
            transform_algebraic_root_rational_images(&source, [&numerator], &denominator, policy);
        for report in [
            transform_algebraic_root_rational_image(&source, &numerator, &denominator, policy),
            map.transform(&source),
            map.transform_in_interval(
                &source,
                &AlgebraicPolynomialValueInterval {
                    lower: real(-2),
                    upper: real(0),
                },
            ),
            batched,
        ] {
            assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
            let image = report.representation.unwrap();
            // Eliminate x using x²−5x+5=0 and y=(3x−7)/(20x−25).
            assert_eq!(
                polynomial_vanishes_at_owned_root(
                    &image.polynomial_coefficients,
                    &[real(-11), real(125), real(125)],
                    &image.interval,
                    policy
                ),
                Ok(true)
            );
            let order = crate::compare_algebraic_root_representations_with_refinement(
                &image,
                &threshold,
                crate::AlgebraicRootRefinementComparisonConfig {
                    policy,
                    ..Default::default()
                },
            );
            assert_eq!(order.comparison.ordering, Some(Ordering::Less), "{image:?}");
        }
    }
}

/// Adding the source factor 2x−1 keeps the quadratic denominator unreduced.
/// The third root 1/2 contributes a foreign image. At the other two roots
/// x²=2 gives (12−3x)y = 1+kx, hence (12y−1)² = 2(3y+k)².
/// Check that the selected image belongs to this factor and lies above
/// the foreign image, which also excludes the negative source conjugate.
fn check_unreduced_denominator(k: i64, policy: PredicatePolicy) {
    let source = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(2), real(-4), real(-1), real(2)],
        ..sqrt_two_positive()
    };
    let map = AlgebraicRootRationalMap::new(
        source.polynomial_coefficients.clone(),
        if k == 0 {
            vec![real(1)]
        } else {
            vec![real(1), real(k)]
        },
        vec![real(10), real(-3), real(1)],
        policy,
    );
    let report = map.transform(&source);
    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    assert!(report.quotient.is_none());
    let image = report.representation.as_ref().unwrap();
    assert_eq!(
        map.resultant_polynomial.get(),
        Some(&image.polynomial_coefficients)
    );
    let factor = [real(1 - 2 * k * k), real(-24 - 12 * k), real(126)];
    assert_eq!(
        polynomial_vanishes_at_owned_root(
            &image.polynomial_coefficients,
            &factor,
            &image.interval,
            policy,
        ),
        Ok(true)
    );
    let foreign = fraction(4 + 2 * k, 35);
    assert!(crate::test_support::real_order(&image.interval.lower, &foreign).is_gt());

    if k == 0 {
        // Initial Horner bounds [1/9,1/6] contain 4/35. Even with a
        // warm eliminant the selected source must be refined.
        use crate::work_budget::{WorkBudget, with_budget};
        let replay = with_budget(WorkBudget::UNLIMITED, || map.transform(&source));
        assert_eq!(replay.result.unwrap(), report);
        assert_eq!(replay.usage.promotions, 0);
        assert!(replay.usage.refinements > 0);
    }
}

/// Construct (1+x)/(10−3x+x²) on the positive branch without separate numerator and denominator images.
#[test]
fn rational_image_direct_resultant_accepts_nonmonotone_denominator_image() {
    let report = transform_algebraic_root_rational_image(
        &sqrt_two_positive(),
        &[Real::one(), Real::one()],
        &[real(10), real(-3), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    assert!(report.numerator_image.is_none());
    assert!(report.denominator_image.is_none());
    assert!(report.representation.as_ref().unwrap().is_valid());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        check_unreduced_denominator(1, policy);
    }
}

/// Construct the cubic-over-quadratic quotient at the positive root of x¹²−64.
#[test]
fn rational_image_supports_degree_twelve_source_with_cubic_map() {
    let mut polynomial_coefficients = vec![Real::zero(); 13];
    polynomial_coefficients[0] = real(-64);
    polynomial_coefficients[12] = Real::one();
    let represented = AlgebraicRootRepresentation {
        polynomial_coefficients,
        ..sqrt_two_positive()
    };
    let report = transform_algebraic_root_rational_image(
        &represented,
        &[Real::zero(), Real::one(), Real::zero(), Real::one()],
        &[real(2), Real::one(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    assert!(report.representation.as_ref().unwrap().is_valid());
}

/// Check endpoint transport and integer carrier coefficients for two linear polynomials with four distinct denominators.
#[test]
fn rational_image_clears_disparate_denominators_before_elimination() {
    let represented = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![fraction(-2, 3), Real::zero(), fraction(1, 3)],
        ..sqrt_two_positive()
    };
    let numerator = [fraction(1, 5), fraction(1, 7)];
    let denominator = [fraction(2, 11), fraction(1, 13)];
    let report = transform_algebraic_root_rational_image(
        &represented,
        &numerator,
        &denominator,
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    let image = report.representation.as_ref().unwrap();
    assert!(image.is_valid());
    assert_eq!(
        image.interval.lower,
        evaluate_rational_polynomial(&numerator, &denominator, &real(1), PredicatePolicy::STRICT,)
            .unwrap()
    );
    assert_eq!(
        image.interval.upper,
        evaluate_rational_polynomial(&numerator, &denominator, &real(2), PredicatePolicy::STRICT,)
            .unwrap()
    );
    assert!(image.polynomial_coefficients.iter().all(|coefficient| {
        coefficient
            .exact_rational_ref()
            .is_some_and(Rational::is_integer)
    }));
}

/// For 2x²−4, source reduction turns (x²+x)/(1+x²) into (2+x)/3.
/// Keep this case alongside the unreduced norm below. Both paths must
/// preserve one scale for all coefficients of the image equation.
#[test]
fn rational_image_norm_keeps_a_shared_scale_when_sample_degree_drops() {
    let represented = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(-4), Real::zero(), real(2)],
        ..sqrt_two_positive()
    };
    let report = transform_algebraic_root_rational_image(
        &represented,
        &[Real::zero(), Real::one(), Real::one()],
        &[Real::one(), Real::zero(), Real::one()],
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
    let image = report.representation.as_ref().unwrap();
    assert_eq!(
        image.polynomial_coefficients,
        vec![real(2), real(-12), real(9)]
    );
    assert!(image.is_valid());
}

/// A quartic source keeps the quadratic map unreduced. The relation
/// x²+x−y(1+x²) loses its leading term at y=1. The two source factors
/// x²−2 and 2x²−5 give image factors 9y²−12y+2 and 49y²−70y+15.
/// Check their product up to one scale and distinguish the two positive source selections.
#[test]
fn rational_map_norm_preserves_scale_across_a_degree_drop() {
    let mut first = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(10), real(0), real(-9), real(0), real(2)],
        interval: IsolatedRootInterval {
            lower: real(1),
            upper: fraction(3, 2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_two_positive()
    };
    first.validation = validate_algebraic_root_representation(&first, PredicatePolicy::STRICT);
    assert!(first.is_valid());
    let mut second = AlgebraicRootRepresentation {
        interval: IsolatedRootInterval {
            lower: fraction(3, 2),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        interval_index: 1,
        ..first.clone()
    };
    second.validation = validate_algebraic_root_representation(&second, PredicatePolicy::STRICT);
    assert!(second.is_valid());
    let expected = [30, -320, 1073, -1218, 441].map(real);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = AlgebraicRootRationalMap::new(
            first.polynomial_coefficients.clone(),
            vec![real(0), real(1), real(1)],
            vec![real(1), real(0), real(1)],
            policy,
        );
        for (source, value) in [
            (
                &first,
                ((real(2) + real(2).sqrt().unwrap()) / real(3)).unwrap(),
            ),
            (
                &second,
                ((real(5) + real(10).sqrt().unwrap()) / real(7)).unwrap(),
            ),
        ] {
            let report = map.transform(source);
            assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
            assert!(report.quotient.is_none());
            let image = report.representation.unwrap();
            let norm = map
                .resultant_polynomial
                .get()
                .expect("a direct norm must be retained");
            assert_eq!(norm, &image.polynomial_coefficients);
            assert_eq!(norm.len(), expected.len());
            assert_ne!(norm[4], Real::zero());
            for i in 0..4 {
                assert_eq!(&norm[i] * &expected[4], &expected[i] * &norm[4]);
            }
            assert_eq!(image.interval_index, source.interval_index);
            assert!(
                crate::test_support::real_order(&image.interval.lower, &value).is_lt()
                    && crate::test_support::real_order(&value, &image.interval.upper).is_lt()
            );
            assert_eq!(
                crate::root_isolation::prove_one_owned_root(
                    &expected,
                    &image.interval.lower,
                    &image.interval.upper,
                    PredicatePolicy::STRICT,
                    false,
                    true
                ),
                Ok(true)
            );
        }
    }
}

/// Build the reciprocal of 10−3x+x² on a bracket containing its stationary point.
#[test]
fn rational_image_refines_a_nonmonotone_source_interval() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_rational_image(
            &sqrt_two_positive(),
            &[Real::one()],
            &[real(10), real(-3), Real::one()],
            policy,
        );

        assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
        assert!(report.numerator_image.is_none());
        assert!(report.denominator_image.is_none());
        assert!(report.representation.as_ref().unwrap().is_valid());
        check_unreduced_denominator(0, policy);
    }
}

/// Locate the negative image −4√2 of x³−6x where its derivative vanishes at √2.
#[test]
fn rational_image_represents_a_stationary_algebraic_map() {
    // At alpha = sqrt(2), q(alpha) = alpha^3 - 6 alpha = -4 alpha and
    // q'(alpha) = 0. Endpoint mapping is therefore insufficient even
    // though the exact image is an ordinary isolated algebraic number.
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_rational_image(
            &sqrt_two_positive(),
            &[Real::zero(), real(-6), Real::zero(), Real::one()],
            &[Real::one()],
            policy,
        );

        assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
        let image = report.representation.as_ref().unwrap();
        assert!(image.is_valid());
        assert_eq!(
            image.polynomial_coefficients,
            vec![real(-32), Real::zero(), Real::one()]
        );
        assert_eq!(
            compare_reals(&image.interval.upper, &Real::zero(), policy).value(),
            Some(Ordering::Less)
        );
        assert_eq!(
            compare_reals(&image.interval.lower, &real(-5), policy).value(),
            Some(Ordering::Less)
        );
    }
}

/// Separate 2−4√2 from −3, the image of a different root of the same cubic.
#[test]
fn rational_image_refines_away_a_foreign_resultant_root() {
    // P also has the root 3. For q(x) = x^2 - 4x, q(3) = -3 lies in the
    // initial endpoint image [-4, -3] of the selected sqrt(2) interval.
    // The selected image may claim unit isolation only after exact source
    // refinement excludes that distinct foreign resultant root.
    let mut selected = sqrt_two_positive();
    selected.polynomial_coefficients = vec![real(6), real(-2), real(-3), Real::one()];
    selected.validation =
        validate_algebraic_root_representation(&selected, PredicatePolicy::STRICT);
    assert!(selected.is_valid());

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_rational_image(
            &selected,
            &[Real::zero(), real(-4), Real::one()],
            &[Real::one()],
            policy,
        );

        assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
        let image = report.representation.as_ref().unwrap();
        assert!(image.is_valid());
        assert_eq!(
            compare_reals(&image.interval.upper, &real(-3), policy).value(),
            Some(Ordering::Less)
        );
    }
}

/// Select the other source root 3 inside (2,4] and recover its exact image −3.
#[test]
fn rational_image_preserves_a_refinement_discovered_rational_root() {
    let mut selected = sqrt_two_positive();
    selected.polynomial_coefficients = vec![real(6), real(-2), real(-3), Real::one()];
    selected.interval = IsolatedRootInterval {
        lower: real(2),
        upper: real(4),
        exact_root: None,
        distinct_root_count: 1,
    };
    selected.validation =
        validate_algebraic_root_representation(&selected, PredicatePolicy::STRICT);
    assert!(selected.is_valid());

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = transform_algebraic_root_rational_image(
            &selected,
            &[Real::zero(), real(-4), Real::one()],
            &[Real::one()],
            policy,
        );

        assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
        assert_eq!(
            report
                .representation
                .as_ref()
                .unwrap()
                .exact_point_witness(),
            Some(&real(-3))
        );
    }
}

proptest! {
    /// Check generated linear-fractional maps at integer singleton roots against directly evaluated fractions.
    #[test]
    fn generated_rational_witness_rational_image_matches_exact_fraction(
        root in -10_i16..=10,
        numerator_constant in -8_i16..=8,
        numerator_linear in -8_i16..=8,
        denominator_constant in -8_i16..=8,
        denominator_linear in -8_i16..=8,
    ) {
        let root = i64::from(root);
        let nc = i64::from(numerator_constant);
        let nl = i64::from(numerator_linear);
        let dc = i64::from(denominator_constant);
        let dl = i64::from(denominator_linear);
        prop_assume!(dc + dl * root != 0);
        let represented = AlgebraicRootRepresentation {
            polynomial_coefficients: vec![real(-root), Real::one()],
            interval: IsolatedRootInterval {
                lower: real(root),
                upper: real(root),
                exact_root: Some(real(root)),
                distinct_root_count: 1,
            },
            ..sqrt_two_positive()
        };

        let report = transform_algebraic_root_rational_image(
            &represented,
            &[real(nc), real(nl)],
            &[real(dc), real(dl)],
            PredicatePolicy::APPROXIMATE_512,
        );

        prop_assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
        let expected = (real(nc + nl * root) / real(dc + dl * root)).unwrap();
        prop_assert_eq!(
            report.representation.as_ref().unwrap().exact_point_witness(),
            Some(&expected)
        );
    }

    /// Multiply both map components by a factor away from √2 and compare the selected values before and after cancellation.
    #[test]
    fn generated_shared_factors_preserve_the_selected_rational_image(
        factor_root in -3_i8..=1,
        numerator_constant in -5_i8..=5,
        numerator_linear in prop::sample::select(vec![-4_i8, -3, -2, -1, 1, 2, 3, 4]),
        denominator_constant in 1_i8..=5,
    ) {
        let factor = [real(-i64::from(factor_root)), Real::one()];
        let reduced_numerator = [
            real(i64::from(numerator_constant)),
            real(i64::from(numerator_linear)),
        ];
        let reduced_denominator = [real(i64::from(denominator_constant))];
        let authored_numerator = polynomial_mul(&factor, &reduced_numerator).unwrap();
        let authored_denominator = polynomial_mul(&factor, &reduced_denominator).unwrap();

        let authored = transform_algebraic_root_rational_image(
            &sqrt_two_positive(),
            &authored_numerator,
            &authored_denominator,
            PredicatePolicy::STRICT,
        );
        let reduced = transform_algebraic_root_rational_image(
            &sqrt_two_positive(),
            &reduced_numerator,
            &reduced_denominator,
            PredicatePolicy::STRICT,
        );
        prop_assert_eq!(
            &authored.status,
            &AlgebraicRootRationalImageStatus::Transformed
        );
        prop_assert_eq!(
            &reduced.status,
            &AlgebraicRootRationalImageStatus::Transformed
        );
        let authored = authored.representation.as_ref().unwrap();
        let reduced = reduced.representation.as_ref().unwrap();
        prop_assert_eq!(
            &authored.polynomial_coefficients,
            &reduced.polynomial_coefficients
        );
        prop_assert!(authored.is_valid());
        prop_assert!(reduced.is_valid());
        let c = i64::from(numerator_constant);
        let k = i64::from(numerator_linear);
        let d = i64::from(denominator_constant);
        let expected = ((real(c) + real(k) * real(2).sqrt().unwrap()) / real(d)).unwrap();
        // (dy−c)²=2k² determines the carrier up to scale. Containment
        // of (c+k√2)/d distinguishes its conjugate even for negative k.
        let independent = [real(c * c - 2 * k * k), real(-2 * c * d), real(d * d)];
        for image in [authored, reduced] {
            let coefficients = &image.polynomial_coefficients;
            prop_assert_eq!(coefficients.len(), 3);
            for i in 0..2 {
                prop_assert_eq!(
                    &coefficients[i] * &independent[2],
                    &independent[i] * &coefficients[2]
                );
            }
            prop_assert_eq!(
                compare_reals(&image.interval.lower, &expected, PredicatePolicy::STRICT).value(),
                Some(Ordering::Less)
            );
            prop_assert_eq!(
                compare_reals(&expected, &image.interval.upper, PredicatePolicy::STRICT).value(),
                Some(Ordering::Less)
            );
        }
    }

    /// Compare three generated numerator reports in order against singleton calls sharing the same positive denominator.
    #[test]
    fn generated_rational_image_batches_match_singleton_order(
        denominator_constant in 1_i8..=5,
        first in (-4_i8..=4, -4_i8..=4),
        second in (-4_i8..=4, -4_i8..=4),
        third in (-4_i8..=4, -4_i8..=4),
    ) {
        let denominator = [real(i64::from(denominator_constant)), Real::one()];
        let numerators = [
            [real(i64::from(first.0)), real(i64::from(first.1))],
            [real(i64::from(second.0)), real(i64::from(second.1))],
            [real(i64::from(third.0)), real(i64::from(third.1))],
        ];
        let batch = transform_algebraic_root_rational_images(
            &sqrt_two_positive(),
            [&numerators[0], &numerators[1], &numerators[2]],
            &denominator,
            PredicatePolicy::STRICT,
        );

        for (report, numerator) in batch.into_iter().zip(numerators) {
            prop_assert_eq!(
                report,
                transform_algebraic_root_rational_image(
                    &sqrt_two_positive(),
                    &numerator,
                    &denominator,
                    PredicatePolicy::STRICT,
                )
            );
        }
    }
}
