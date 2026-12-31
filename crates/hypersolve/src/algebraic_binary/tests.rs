//! Binary resultant construction, interval ownership and signed point-image fixtures.

use proptest::prelude::*;

use super::*;
use crate::SymbolId;
use crate::root_isolation::refine_isolated_univariate_polynomial_interval;

/// Embed a signed fixture coefficient without a floating-point conversion.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Construct the exact signed ratio with a nonzero fixture denominator.
fn fraction(numerator: i64, denominator: u64) -> Real {
    Real::from(hyperreal::Rational::fraction(numerator, denominator).unwrap())
}

/// Attach the supplied equation and fixed nonzero provenance indices to a witnessed
/// singleton.
fn point_root(value: Real, polynomial: Vec<Real>) -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation {
        constraint_index: 7,
        symbol: SymbolId(11),
        interval_index: 3,
        polynomial_coefficients: polynomial,
        interval: IsolatedRootInterval {
            lower: value.clone(),
            upper: value.clone(),
            exact_root: Some(value),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    }
}

/// Check all four operations on a/3 and b/5 against independent rational numerators and
/// denominators, including division by zero and source identity.
#[test]
fn binary_point_images_preserve_rational_witnesses() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for a in -4..=4 {
            for b in -4..=4 {
                let left = point_root(fraction(a, 3), vec![real(-a), real(3)]);
                let right = point_root(fraction(b, 5), vec![real(-b), real(5)]);
                for operation in [
                    AlgebraicRootArithmeticOp::Add,
                    AlgebraicRootArithmeticOp::Subtract,
                    AlgebraicRootArithmeticOp::Multiply,
                    AlgebraicRootArithmeticOp::Divide,
                ] {
                    let report = transform_algebraic_roots_binary(&left, &right, operation, policy);
                    if operation == AlgebraicRootArithmeticOp::Divide && b == 0 {
                        assert_eq!(
                            report.status,
                            AlgebraicRootBinaryTransformStatus::DenominatorMayContainZero
                        );
                        assert!(report.representation.is_none());
                        continue;
                    }
                    let expected = match operation {
                        AlgebraicRootArithmeticOp::Add => fraction(5 * a + 3 * b, 15),
                        AlgebraicRootArithmeticOp::Subtract => fraction(5 * a - 3 * b, 15),
                        AlgebraicRootArithmeticOp::Multiply => fraction(a * b, 15),
                        AlgebraicRootArithmeticOp::Divide => {
                            fraction(5 * a * b.signum(), 3 * b.unsigned_abs())
                        }
                        AlgebraicRootArithmeticOp::Negate => unreachable!(),
                    };
                    assert_eq!(
                        report.status,
                        AlgebraicRootBinaryTransformStatus::Transformed,
                        "{a}, {b}, {operation:?}"
                    );
                    let root = report.representation.unwrap();
                    assert_eq!(root.interval.lower, expected);
                    assert_eq!(root.interval.upper, expected);
                    assert_eq!(root.interval.exact_root, Some(expected));
                    assert_eq!(
                        (root.constraint_index, root.symbol, root.interval_index),
                        (7, SymbolId(11), 3)
                    );
                    assert_eq!(
                        validate_algebraic_root_representation(&root, PredicatePolicy::STRICT)
                            .status,
                        AlgebraicRootValidationStatus::Valid
                    );
                }
            }
        }
    }
}

/// Use the identities for twice √2, its square, its self-difference and its nonzero self-
/// quotient to check the exact witnessed outputs.
#[test]
fn binary_point_images_preserve_nonrational_witnesses() {
    let value = real(2).sqrt().unwrap();
    let left = point_root(value.clone(), vec![real(-2), Real::zero(), Real::one()]);
    let cases = [
        (AlgebraicRootArithmeticOp::Add, &value * real(2)),
        (AlgebraicRootArithmeticOp::Subtract, Real::zero()),
        (AlgebraicRootArithmeticOp::Multiply, real(2)),
        (AlgebraicRootArithmeticOp::Divide, Real::one()),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (operation, expected) in &cases {
            let report = transform_algebraic_roots_binary(&left, &left, *operation, policy);
            assert_eq!(
                report.status,
                AlgebraicRootBinaryTransformStatus::Transformed,
                "{operation:?}"
            );
            let root = report.representation.unwrap();
            assert_eq!(
                compare_reals(
                    root.interval.exact_root.as_ref().unwrap(),
                    expected,
                    PredicatePolicy::STRICT
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                validate_algebraic_root_representation(&root, PredicatePolicy::STRICT).status,
                AlgebraicRootValidationStatus::Valid
            );
        }
    }
}

/// Zero times an irrational selection must produce the exact point zero in either operand
/// position.
#[test]
fn binary_point_images_preserve_zero_products_with_wide_inputs() {
    let zero = point_root(Real::zero(), vec![Real::zero(), Real::one()]);
    let wide = sqrt_root(2, 1, 2);
    for (left, right) in [(&zero, &wide), (&wide, &zero)] {
        let report = transform_algebraic_roots_binary(
            left,
            right,
            AlgebraicRootArithmeticOp::Multiply,
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            report.status,
            AlgebraicRootBinaryTransformStatus::Transformed
        );
        assert_eq!(
            report.representation.unwrap().interval.exact_root,
            Some(Real::zero())
        );
    }
}

/// A positive subterminal width that compares equal to zero only under the terminal policy
/// cannot establish a singleton witness.
#[test]
fn binary_point_images_require_strict_equality_even_under_approximate_policy() {
    let zero = point_root(Real::zero(), vec![Real::zero(), Real::one()]);
    let upper = crate::test_support::terminal_zero() + real(2).powi_i64(-3000).unwrap();
    assert_eq!(
        compare_reals(&Real::zero(), &upper, PredicatePolicy::STRICT).value(),
        None
    );
    assert_eq!(
        compare_reals(&Real::zero(), &upper, PredicatePolicy::APPROXIMATE_512).value(),
        Some(Ordering::Equal)
    );
    let unresolved = IsolatedRootInterval {
        lower: Real::zero(),
        upper,
        exact_root: None,
        distinct_root_count: 1,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let image = binary_image_interval(
            &unresolved,
            &zero.interval,
            AlgebraicRootArithmeticOp::Add,
            policy,
        )
        .unwrap();
        assert!(image.exact_root.is_none());
        assert!(
            certified_binary_point_witness(
                &unresolved,
                &zero.interval,
                &image,
                AlgebraicRootArithmeticOp::Add,
                policy,
            )
            .is_none()
        );
    }
}

/// Adding the zero point to (0,1] retains the upper root and excludes the zero root of the
/// same equation.
#[test]
fn binary_point_images_do_not_change_half_open_ownership() {
    let zero = point_root(Real::zero(), vec![Real::zero(), Real::one()]);
    let interval = IsolatedRootInterval {
        lower: Real::zero(),
        upper: Real::one(),
        exact_root: None,
        distinct_root_count: 1,
    };
    let image = binary_image_interval(
        &interval,
        &zero.interval,
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(image.exact_root.is_none());
    assert!(
        certified_binary_point_witness(
            &interval,
            &zero.interval,
            &image,
            AlgebraicRootArithmeticOp::Add,
            PredicatePolicy::STRICT,
        )
        .is_none()
    );
    // (0, 1] owns only the root 1, even though the closed interval has two roots.
    let report = refine_isolated_univariate_polynomial_interval(
        &[Real::zero(), real(-1), Real::one()],
        &image,
        RootIsolationConfig {
            policy: PredicatePolicy::STRICT,
            max_interval_width: None,
            max_refinement_steps: 2,
        },
    );
    assert_eq!(report.status, IsolatedRootRefinementStatus::ExactRoot);
    assert_eq!(
        report.refined_interval.unwrap().exact_root,
        Some(Real::one())
    );
}

/// A narrow but positive input width cannot authorize an exact point when the image extrema
/// have only terminal equality.
#[test]
fn binary_point_images_do_not_promote_approximately_chosen_extrema() {
    let offset = crate::test_support::terminal_zero();
    let width = real(2).powi_i64(-3000).unwrap();
    let left = IsolatedRootInterval {
        lower: offset.clone(),
        upper: &offset + &width,
        exact_root: None,
        distinct_root_count: 1,
    };
    let right = IsolatedRootInterval {
        lower: -left.upper.clone(),
        upper: -offset,
        exact_root: None,
        distinct_root_count: 1,
    };
    for interval in [&left, &right] {
        assert_eq!(
            compare_reals(&interval.lower, &interval.upper, PredicatePolicy::STRICT).value(),
            Some(Ordering::Less)
        );
    }
    assert!(
        binary_image_interval(
            &left,
            &right,
            AlgebraicRootArithmeticOp::Multiply,
            PredicatePolicy::STRICT
        )
        .is_none()
    );
    let image = binary_image_interval(
        &left,
        &right,
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    // Positive-width inputs do not supply a singleton image. This example
    // leaves even the selected endpoint equality uncertified under STRICT.
    assert!(image.exact_root.is_none());
    assert!(
        certified_binary_point_witness(
            &left,
            &right,
            &image,
            AlgebraicRootArithmeticOp::Multiply,
            PredicatePolicy::APPROXIMATE_512,
        )
        .is_none()
    );
}

/// Check products of symmetric intervals with tiny exact radius. An unresolved extreme
/// comparison must not promote a point witness.
#[test]
fn binary_point_images_require_certified_extrema_for_a_symmetric_product() {
    let radius = crate::test_support::exact_normal_positive();
    let interval = IsolatedRootInterval {
        lower: -radius.clone(),
        upper: radius,
        exact_root: None,
        distinct_root_count: 1,
    };
    assert_eq!(
        compare_reals(&interval.lower, &interval.upper, PredicatePolicy::STRICT).value(),
        Some(Ordering::Less)
    );
    let strict = binary_image_interval(
        &interval,
        &interval,
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::STRICT,
    );
    let approximate = binary_image_interval(
        &interval,
        &interval,
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    let strict_witness = strict.as_ref().and_then(|image| {
        certified_binary_point_witness(
            &interval,
            &interval,
            image,
            AlgebraicRootArithmeticOp::Multiply,
            PredicatePolicy::STRICT,
        )
    });
    let approximate_witness = certified_binary_point_witness(
        &interval,
        &interval,
        &approximate,
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::APPROXIMATE_512,
    );
    println!(
        "symmetric product: strict_interval={}, strict_witness={}, approximate_witness={}",
        strict.is_some(),
        strict_witness.is_some(),
        approximate_witness.is_some()
    );
    assert!(approximate.exact_root.is_none());
    assert!(approximate_witness.is_none());
}

/// Exercise point recovery only after the public refiner rejects an unwitnessed singleton,
/// then reject the recovered candidate against a different equation.
#[test]
fn binary_point_images_still_replay_the_polynomial() {
    let one = point_root(Real::one(), vec![real(-1), Real::one()]);
    let zero = point_root(Real::zero(), vec![Real::zero(), Real::one()]);
    let mut image = binary_image_interval(
        &one.interval,
        &zero.interval,
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(image.exact_root.is_none());
    let rejected = refine_isolated_univariate_polynomial_interval(
        &[real(-1), Real::one()],
        &image,
        RootIsolationConfig {
            policy: PredicatePolicy::STRICT,
            max_interval_width: None,
            max_refinement_steps: 2,
        },
    );
    // The public refiner's contract is unchanged: callers still need an
    // exact witness even when a point is a root of this polynomial.
    assert_eq!(
        rejected.status,
        IsolatedRootRefinementStatus::InvalidInterval
    );
    assert!(rejected.refined_interval.is_none());
    image.exact_root = certified_binary_point_witness(
        &one.interval,
        &zero.interval,
        &image,
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::STRICT,
    );
    assert_eq!(image.exact_root, Some(Real::one()));
    let report = refine_isolated_univariate_polynomial_interval(
        &[real(-2), Real::one()],
        &image,
        RootIsolationConfig {
            policy: PredicatePolicy::STRICT,
            max_interval_width: None,
            max_refinement_steps: 2,
        },
    );
    assert_eq!(
        report.status,
        IsolatedRootRefinementStatus::NonUnitIsolation
    );
    assert!(report.refined_interval.is_none());
}

/// Supply x² minus the radicand and the caller’s unit-root isolator without a point witness.
fn sqrt_root(square: i64, lower: i64, upper: i64) -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation {
        constraint_index: square as usize,
        symbol: SymbolId(square as u32),
        interval_index: 0,
        polynomial_coefficients: vec![-real(square), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: real(lower),
            upper: real(upper),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    }
}

/// Represent the cube root of a positive ratio inside supplied rational bounds, using the
/// denominator to distinguish fixture sources.
fn positive_cubic_root(
    constant_numerator: i64,
    constant_denominator: u64,
    lower_numerator: i64,
    lower_denominator: u64,
    upper_numerator: i64,
    upper_denominator: u64,
) -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation {
        constraint_index: constant_denominator as usize,
        symbol: SymbolId(constant_denominator as u32),
        interval_index: 0,
        polynomial_coefficients: vec![
            -fraction(constant_numerator, constant_denominator),
            Real::zero(),
            Real::zero(),
            Real::one(),
        ],
        interval: IsolatedRootInterval {
            lower: fraction(lower_numerator, lower_denominator),
            upper: fraction(upper_numerator, upper_denominator),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    }
}

/// Construct √2+√3 and check the quartic from eliminating both radicals.
#[test]
fn binary_constructs_sum_of_independent_square_roots() {
    let report = transform_algebraic_roots_binary(
        &sqrt_root(2, 1, 2),
        &sqrt_root(3, 1, 2),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::Transformed
    );
    let root = report.representation.as_ref().unwrap();
    assert_eq!(
        root.polynomial_coefficients,
        vec![
            Real::one(),
            Real::zero(),
            real(-10),
            Real::zero(),
            Real::one()
        ]
    );
    assert!(root.is_valid());
}

/// Use narrow rational isolators for the two radicals and check the quartic of their
/// difference.
#[test]
fn binary_constructs_difference_of_independent_square_roots() {
    let left = AlgebraicRootRepresentation {
        interval: IsolatedRootInterval {
            lower: fraction(7, 5),
            upper: fraction(3, 2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_root(2, 1, 2)
    };
    let right = AlgebraicRootRepresentation {
        interval: IsolatedRootInterval {
            lower: fraction(5, 3),
            upper: fraction(7, 4),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_root(3, 1, 2)
    };
    let report = transform_algebraic_roots_binary(
        &left,
        &right,
        AlgebraicRootArithmeticOp::Subtract,
        PredicatePolicy::STRICT,
    );

    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::Transformed
    );
    let root = report.representation.as_ref().unwrap();
    assert_eq!(
        root.polynomial_coefficients,
        vec![
            Real::one(),
            Real::zero(),
            real(-10),
            Real::zero(),
            Real::one()
        ]
    );
    assert!(root.is_valid());
}

/// Adding repeated quadratic carriers must give the same selected image as their square-free
/// controls.
#[test]
fn binary_reuses_square_free_sources_beyond_the_stored_degree_cap() {
    let left = sqrt_root(2, 1, 2);
    let right = sqrt_root(3, 1, 2);
    let expected = transform_algebraic_roots_binary(
        &left,
        &right,
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        expected.status,
        AlgebraicRootBinaryTransformStatus::Transformed
    );

    let mut repeated_left = left;
    repeated_left.polynomial_coefficients = vec![
        real(-8),
        Real::zero(),
        real(12),
        Real::zero(),
        real(-6),
        Real::zero(),
        Real::one(),
    ];
    let mut repeated_right = right;
    repeated_right.polynomial_coefficients = vec![
        real(-27),
        Real::zero(),
        real(27),
        Real::zero(),
        real(-9),
        Real::zero(),
        Real::one(),
    ];
    assert_eq!(
        transform_algebraic_roots_binary(
            &repeated_left,
            &repeated_right,
            AlgebraicRootArithmeticOp::Add,
            PredicatePolicy::STRICT,
        ),
        expected
    );
}

/// Share a repeated equation while retaining distinct selections on opposite branches.
#[test]
fn binary_reuses_a_shared_square_free_carrier_for_distinct_conjugates() {
    let mut positive = sqrt_root(2, 1, 2);
    positive.polynomial_coefficients = vec![
        real(-8),
        Real::zero(),
        real(12),
        Real::zero(),
        real(-6),
        Real::zero(),
        Real::one(),
    ];
    let mut negative = positive.clone();
    negative.interval_index = 1;
    negative.interval = IsolatedRootInterval {
        lower: real(-2),
        upper: real(-1),
        exact_root: None,
        distinct_root_count: 1,
    };

    let report = transform_algebraic_roots_binary(
        &negative,
        &positive,
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::Transformed
    );
    assert_eq!(
        report.representation.unwrap().interval.exact_root,
        Some(Real::zero())
    );
}

/// A reduced degree product still above the bounded resultant domain must yield an explicit
/// refusal.
#[test]
fn binary_keeps_the_resultant_cap_after_square_free_reduction() {
    let quartic = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![
            real(-2),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
        ],
        ..sqrt_root(2, 1, 2)
    };
    let cubic = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![real(-3), Real::zero(), Real::zero(), Real::one()],
        ..sqrt_root(3, 1, 2)
    };
    let report = transform_algebraic_roots_binary(
        &quartic,
        &cubic,
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::UnsupportedDegree
    );
    assert!(report.representation.is_none());
}

/// Scaling the two quadratic equations by 1/3 and 1/5 must preserve the signed primitive
/// output coefficients.
#[test]
fn binary_resultant_clears_source_denominators_before_elimination() {
    let left = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![fraction(-2, 3), Real::zero(), fraction(1, 3)],
        ..sqrt_root(2, 1, 2)
    };
    let right = AlgebraicRootRepresentation {
        polynomial_coefficients: vec![fraction(-3, 5), Real::zero(), fraction(1, 5)],
        ..sqrt_root(3, 1, 2)
    };
    let report = transform_algebraic_roots_binary(
        &left,
        &right,
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::Transformed
    );
    assert_eq!(
        report.representation.unwrap().polynomial_coefficients,
        vec![
            Real::one(),
            Real::zero(),
            real(-10),
            Real::zero(),
            Real::one()
        ]
    );
}

/// Trim rational trailing zeros, preserve a nonzero lead and decline a leading π with no
/// stored rational payload.
#[test]
fn exact_rational_resultant_trimming_fails_closed() {
    assert_eq!(
        trim_exact_rational_polynomial(vec![real(1), Real::zero(), Real::one()]),
        Some(vec![real(1), Real::zero(), Real::one()])
    );
    assert_eq!(
        trim_exact_rational_polynomial(vec![real(1), Real::one(), Real::zero()]),
        Some(vec![real(1), Real::one()])
    );
    assert!(trim_exact_rational_polynomial(vec![real(1), Real::pi()]).is_none());
}

/// The product of the positive roots of x²−2 and x²−3 satisfies the repeated resultant
/// (y²−6)².
#[test]
fn binary_constructs_product_of_independent_square_roots() {
    let report = transform_algebraic_roots_binary(
        &sqrt_root(2, 1, 2),
        &sqrt_root(3, 1, 2),
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::Transformed
    );
    let root = report.representation.as_ref().unwrap();
    assert_eq!(
        root.polynomial_coefficients,
        vec![real(36), Real::zero(), real(-12), Real::zero(), Real::one()]
    );
    assert!(root.is_valid());
}

/// Compare the selected product with a separately isolated positive cube root of 1/6.
#[test]
fn binary_constructs_product_of_independent_cubic_roots() {
    let report = transform_algebraic_roots_binary(
        &positive_cubic_root(1, 2, 3, 4, 4, 5),
        &positive_cubic_root(1, 3, 2, 3, 3, 4),
        AlgebraicRootArithmeticOp::Multiply,
        PredicatePolicy::STRICT,
    );

    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::Transformed
    );
    let root = report.representation.as_ref().unwrap();
    assert!(root.is_valid());
    let expected = positive_cubic_root(1, 6, 11, 20, 14, 25);
    let comparison = crate::algebraic::compare_algebraic_root_representations_by_difference(
        root,
        &expected,
        crate::algebraic::AlgebraicRootRefinementComparisonConfig {
            policy: PredicatePolicy::STRICT,
            ..crate::algebraic::AlgebraicRootRefinementComparisonConfig::default()
        },
    );
    assert_eq!(
        comparison.comparison.status,
        crate::algebraic::AlgebraicRootComparisonStatus::Compared
    );
    assert_eq!(comparison.comparison.ordering, Some(Ordering::Equal));
}

/// The left source claims one root despite enclosing both signs of √2.
/// A failed recount must leave the sum unselected.
#[test]
fn binary_rejects_nonisolating_image_interval() {
    let wide = AlgebraicRootRepresentation {
        interval: IsolatedRootInterval {
            lower: real(-2),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_root(2, 1, 2)
    };
    let report = transform_algebraic_roots_binary(
        &wide,
        &sqrt_root(3, 1, 2),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::NonIsolatingImageInterval
    );
    assert!(report.representation.is_none());
}

/// Contradict an admitted source interval and require rejection before independent
/// elimination.
#[test]
fn binary_replays_source_validation_instead_of_trusting_stale_status() {
    let mut invalid = sqrt_root(2, 1, 2);
    invalid.interval.lower = real(2);
    invalid.interval.upper = real(1);
    let report = transform_algebraic_roots_binary(
        &invalid,
        &sqrt_root(3, 1, 2),
        AlgebraicRootArithmeticOp::Add,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::InvalidEvidence
    );
    assert!(report.representation.is_none());
}

/// The quotient √2/√3 has the signed primitive resultant (3y²−2)².
#[test]
fn binary_constructs_quotient_of_independent_square_roots() {
    let report = transform_algebraic_roots_binary(
        &sqrt_root(2, 1, 2),
        &sqrt_root(3, 1, 2),
        AlgebraicRootArithmeticOp::Divide,
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::Transformed
    );
    let root = report.representation.as_ref().unwrap();
    assert_eq!(
        root.polynomial_coefficients,
        vec![real(4), Real::zero(), real(-12), Real::zero(), real(9)]
    );
    assert!(root.is_valid());
}

/// Check the reciprocal interval using endpoints whose nonzero status is certified by the
/// policy.
#[test]
fn binary_interval_division_reuses_policy_nonzero_endpoints() {
    let denominator = crate::test_support::exact_normal_positive();
    let half = fraction(1, 2);
    let numerator = denominator.clone() * &half;
    let quotient = interval_div(
        &RealInterval {
            lower: numerator.clone(),
            upper: numerator,
        },
        &RealInterval {
            lower: denominator.clone(),
            upper: denominator * Real::from(2),
        },
        PredicatePolicy::STRICT,
    )
    .expect("policy-certified endpoints should construct a quotient interval");
    assert_eq!(
        quotient.lower.exact_rational_normal_form(),
        fraction(1, 4).exact_rational()
    );
    assert_eq!(
        quotient.upper.exact_rational_normal_form(),
        half.exact_rational()
    );

    assert!(
        interval_div(
            &RealInterval {
                lower: Real::one(),
                upper: Real::one(),
            },
            &RealInterval {
                lower: crate::test_support::terminal_zero(),
                upper: Real::one(),
            },
            PredicatePolicy::STRICT,
        )
        .is_none()
    );
}

/// A divisor enclosure containing both signs of √3 cannot be narrowed to justify division.
#[test]
fn binary_refuses_division_when_denominator_interval_may_contain_zero() {
    let denominator = AlgebraicRootRepresentation {
        interval: IsolatedRootInterval {
            lower: real(-2),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..sqrt_root(3, 1, 2)
    };
    let report = transform_algebraic_roots_binary(
        &sqrt_root(2, 1, 2),
        &denominator,
        AlgebraicRootArithmeticOp::Divide,
        PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status,
        AlgebraicRootBinaryTransformStatus::DenominatorMayContainZero
    );
    assert!(report.representation.is_none());
}

proptest! {
    /// Evaluate each generated substitution at an integer and compare with direct Horner
    /// evaluation at the translated or reflected argument.
    #[test]
    fn generated_signed_unit_linear_compositions_evaluate_exactly(
        coefficients in prop::collection::vec(-5_i16..=5, 1..=6),
        constant in -4_i16..=4,
        argument in -4_i16..=4,
        negative_linear in any::<bool>(),
    ) {
        let polynomial = coefficients
            .into_iter()
            .map(|coefficient| real(i64::from(coefficient)))
            .collect::<Vec<_>>();
        let constant = real(i64::from(constant));
        let argument = real(i64::from(argument));
        let composed = compose_with_signed_unit_linear(
            &polynomial,
            constant.clone(),
            negative_linear,
        ).unwrap();
        let evaluate = |polynomial: &[Real], argument: &Real| {
            polynomial.iter().rev().fold(Real::zero(), |value, coefficient| {
                value * argument.clone() + coefficient.clone()
            })
        };
        let actual = evaluate(&composed, &argument);
        let signed_argument = if negative_linear {
            -argument
        } else {
            argument
        };
        let expected = evaluate(&polynomial, &(constant + signed_argument));
        prop_assert_eq!(
            actual.exact_rational_normal_form(),
            expected.exact_rational_normal_form()
        );
    }

    /// Check every coefficient of (y²−ab)² for the product of generated positive square
    /// roots.
    #[test]
    fn generated_square_root_products_match_expected_resultant_shape(
        left in 2_i16..=9,
        right in 10_i16..=18,
    ) {
        let left = i64::from(left);
        let right = i64::from(right);
        let report = transform_algebraic_roots_binary(
            &sqrt_root(left, 1, 5),
            &sqrt_root(right, 1, 5),
            AlgebraicRootArithmeticOp::Multiply,
            PredicatePolicy::APPROXIMATE_512,
        );

        prop_assert_eq!(report.status, AlgebraicRootBinaryTransformStatus::Transformed);
        let transformed = report.representation.as_ref().unwrap();
        let product = left * right;
        prop_assert_eq!(
            transformed.polynomial_coefficients.as_slice(),
            vec![real(product * product), Real::zero(), real(-2 * product), Real::zero(), Real::one()]
        );
        prop_assert!(transformed.is_valid());
    }
}

/// Only a competing lower root can require a source decision. If that
/// decision fails, neither endpoint can be published as the image.
#[test]
fn closed_image_asks_for_selection_only_on_a_lower_root_tie() {
    let interval = IsolatedRootInterval {
        lower: real(0),
        upper: real(1),
        exact_root: None,
        distinct_root_count: 1,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let refine = |row: &[Real], select: &dyn Fn() -> Option<bool>| {
            refine_interval_with_selection(
                row,
                &interval,
                RootIsolationConfig {
                    policy,
                    ..Default::default()
                },
                IntervalOwnership::Closed,
                Some(select),
            )
        };
        let blocked = refine(&[real(0), real(-1), real(1)], &|| None);
        assert_eq!(blocked.status, IsolatedRootRefinementStatus::Undecided);
        assert!(blocked.refined_interval.is_none());
        for (row, expected) in [
            ([real(0), real(-2), real(1)], real(0)),
            ([real(2), real(-3), real(1)], real(1)),
        ] {
            let report = refine(&row, &|| panic!("unique root already proved"));
            assert_eq!(report.status, IsolatedRootRefinementStatus::ExactRoot);
            assert_eq!(report.refined_interval.unwrap().exact_root, Some(expected));
        }
    }
}
