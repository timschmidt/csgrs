//! Exact point selection, replay, comparison and transport through decreasing maps.

use hyperreal::{Real, ZeroKnowledge};
use hypersolve::{
    AlgebraicRootComparisonStatus, AlgebraicRootRefinementComparisonConfig,
    AlgebraicRootRepresentation, AlgebraicRootValidationStatus, IsolatedRootInterval,
    PredicatePolicy, compare_algebraic_root_representations,
    compare_algebraic_root_representations_by_difference,
    compare_algebraic_root_representations_with_refinement, represented_root_sign,
    validate_algebraic_root_representation,
};
use std::cmp::Ordering;

/// Recover 7±√6 from the squared mixed radical. Both satisfy x²−14x+43,
/// but substituting the conjugate into the original point bounds invalidates replay.
#[test]
fn exact_values_retain_small_polynomials_and_the_selected_quadratic_sheet() {
    let mixed = Real::from(2).sqrt().unwrap() + Real::from(3).sqrt().unwrap();
    let radical = ((&mixed * &mixed - Real::from(5)) / Real::from(2)).unwrap();
    for sign in [-1, 1] {
        let value = Real::from(7) + Real::from(sign) * &radical;
        let root = AlgebraicRootRepresentation::from_exact_value(&value).unwrap();
        assert_eq!(
            root.polynomial_coefficients,
            vec![Real::from(43), Real::from(-14), Real::one()],
        );
        assert_eq!(
            (root.exact_point_witness().unwrap() - &value).zero_status(),
            ZeroKnowledge::Zero,
        );
        assert_eq!(
            validate_algebraic_root_representation(&root, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid,
        );
        let mut wrong_sheet = root.clone();
        wrong_sheet.interval.exact_root = Some(Real::from(14) - root.interval.lower);
        assert_eq!(
            validate_algebraic_root_representation(&wrong_sheet, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::WitnessOutsideInterval,
        );
    }
}

/// A rational integer and two symbolic scalars retain the monic linear relation
/// over their own exact coefficients and replay as singleton points.
#[test]
fn exact_value_roots_keep_the_general_coefficient_field() {
    for value in [Real::from(-3), Real::pi(), Real::e().sin()] {
        let root = AlgebraicRootRepresentation::from_exact_value(&value).unwrap();
        assert_eq!(
            root.polynomial_coefficients,
            vec![-value.clone(), Real::one()]
        );
        assert_eq!(root.exact_point_witness(), Some(&value));
        assert_eq!(
            validate_algebraic_root_representation(&root, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid,
        );
    }
}

/// A stale selection of zero cannot move to π + e by dropping its explicit
/// witness and writing the same new endpoint in two different forms.
#[test]
fn comparison_rejects_a_nonroot_at_equal_commuted_bounds() {
    let mut root = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    root.interval.lower = Real::pi() + Real::e();
    root.interval.upper = Real::e() + Real::pi();
    root.interval.exact_root = None;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            validate_algebraic_root_representation(&root, policy).status,
            AlgebraicRootValidationStatus::WitnessDoesNotSatisfyPolynomial
        );
        assert!(!root.has_valid_local_evidence());
        let report = compare_algebraic_root_representations(&root, &root, policy);
        assert_eq!(
            report.status,
            AlgebraicRootComparisonStatus::InvalidEvidence
        );
        assert_eq!(report.ordering, None);
        assert_eq!(represented_root_sign(&root, policy), None);
    }
}

/// Compare a point without a stored witness against an overlapping
/// selection. Only the positive-width operand needs a refinement report.
#[test]
fn refinement_keeps_an_admitted_singleton_in_either_operand_position() {
    let three_halves = (Real::from(3) / Real::from(2)).unwrap();
    for (lower, upper, coefficients, bounds) in [
        (three_halves.clone(), three_halves, [-2, 0, 1], (1, 2)),
        (
            Real::pi() + Real::e(),
            Real::e() + Real::pi(),
            [-25, 0, 1],
            (4, 7),
        ),
    ] {
        let mut point = AlgebraicRootRepresentation::from_exact_value(&lower).unwrap();
        point.interval.upper = upper;
        point.interval.exact_root = None;
        let interval = AlgebraicRootRepresentation {
            polynomial_coefficients: coefficients.map(Real::from).to_vec(),
            interval: IsolatedRootInterval {
                lower: bounds.0.into(),
                upper: bounds.1.into(),
                exact_root: None,
                distinct_root_count: 1,
            },
            ..point.clone()
        };
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for (left, right, expected, point_first) in [
                (&point, &interval, Ordering::Greater, true),
                (&interval, &point, Ordering::Less, false),
            ] {
                let report = compare_algebraic_root_representations_with_refinement(
                    left,
                    right,
                    AlgebraicRootRefinementComparisonConfig {
                        policy,
                        ..Default::default()
                    },
                );
                assert_eq!(
                    report.comparison.status,
                    AlgebraicRootComparisonStatus::Compared
                );
                assert_eq!(report.comparison.ordering, Some(expected));
                let (retained, point_steps, interval_steps) = if point_first {
                    (
                        report.refined_left.as_ref(),
                        &report.left_refinements,
                        &report.right_refinements,
                    )
                } else {
                    (
                        report.refined_right.as_ref(),
                        &report.right_refinements,
                        &report.left_refinements,
                    )
                };
                assert_eq!(retained, &point);
                assert!(point_steps.is_empty());
                assert!(!interval_steps.is_empty());
                assert_eq!(interval_steps.len(), report.refinement_rounds);
            }
        }
    }
}

/// Different equations select the same 3/2. The point and the positive
/// root of 4x² − 9 agree before any bisection or difference construction.
#[test]
fn difference_comparison_replays_a_singleton_against_another_equation() {
    let mut point =
        AlgebraicRootRepresentation::from_exact_value(&(Real::from(3) / Real::from(2)).unwrap())
            .unwrap();
    point.interval.exact_root = None;
    let interval = AlgebraicRootRepresentation {
        polynomial_coefficients: [-9, 0, 4].map(Real::from).to_vec(),
        interval: IsolatedRootInterval {
            lower: 1.into(),
            upper: 2.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
        ..point.clone()
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (left, right) in [(&point, &interval), (&interval, &point)] {
            let report = compare_algebraic_root_representations_by_difference(
                left,
                right,
                AlgebraicRootRefinementComparisonConfig {
                    policy,
                    max_refinement_rounds: 0,
                    steps_per_round: 1,
                },
            );
            assert_eq!(report.comparison.ordering, Some(Ordering::Equal));
            assert_eq!(report.refinement.comparison.ordering, Some(Ordering::Equal));
            assert_eq!(report.refinement.refinement_rounds, 0);
            assert!(report.difference.is_none());
        }
    }
}

/// A decreasing affine map, reciprocal and negative square root all preserve
/// the closed point at four when its optional witness is absent.
#[test]
fn decreasing_maps_preserve_an_unwitnessed_point() {
    use hypersolve::{
        AlgebraicRootAffineTransformStatus, AlgebraicRootMobiusTransformStatus,
        AlgebraicRootSquareRootStatus, square_root_algebraic_root_representation,
        transform_algebraic_root_affine, transform_algebraic_root_mobius,
    };
    let mut source = AlgebraicRootRepresentation::from_exact_value(&Real::from(4)).unwrap();
    source.interval.exact_root = None;
    source.polynomial_coefficients = [-16, 0, 1].map(Real::from).to_vec();
    source.constraint_index = 17;
    source.interval_index = 1;
    assert!(source.has_valid_local_evidence());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let affine = transform_algebraic_root_affine(&source, (-1).into(), 1.into(), policy);
        let reciprocal = transform_algebraic_root_mobius(
            &source,
            0.into(),
            1.into(),
            1.into(),
            0.into(),
            policy,
        );
        let radical = square_root_algebraic_root_representation(&source, -1);
        assert_eq!(
            (affine.status, reciprocal.status, radical.status),
            (
                AlgebraicRootAffineTransformStatus::Transformed,
                AlgebraicRootMobiusTransformStatus::Transformed,
                AlgebraicRootSquareRootStatus::Transformed,
            )
        );
        for (image, expected) in [
            (affine.representation.unwrap(), Real::from(-3)),
            (
                reciprocal.representation.unwrap(),
                (Real::one() / Real::from(4)).unwrap(),
            ),
            (radical.representation.unwrap(), Real::from(-2)),
        ] {
            assert_eq!(
                (image.constraint_index, image.symbol, image.interval_index),
                (
                    source.constraint_index,
                    source.symbol,
                    source.interval_index
                )
            );
            assert!(image.has_valid_local_evidence());
            let point = AlgebraicRootRepresentation::from_exact_value(&expected).unwrap();
            let comparison = compare_algebraic_root_representations_by_difference(
                &image,
                &point,
                AlgebraicRootRefinementComparisonConfig {
                    policy,
                    max_refinement_rounds: 0,
                    ..Default::default()
                },
            );
            assert_eq!(comparison.comparison.ordering, Some(Ordering::Equal));
            assert_eq!(
                hyperlimit::compare_reals(
                    &Real::eval_poly(&image.polynomial_coefficients, &expected),
                    &Real::zero(),
                    policy.certified_only()
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
    }
}

/// Reflect a point twice when the two endpoint expressions commute but have
/// different structure. The resulting interval must still select π + e.
#[test]
fn reflecting_commuted_endpoints_twice_preserves_the_point() {
    use hypersolve::{AlgebraicRootAffineTransformStatus, transform_algebraic_root_affine};
    let value = Real::pi() + Real::e();
    let mut source = AlgebraicRootRepresentation::from_exact_value(&value).unwrap();
    source.interval.upper = Real::e() + Real::pi();
    source.interval.exact_root = None;
    assert_ne!(source.interval.lower, source.interval.upper);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut selection = source.clone();
        for expected in [-&value, value.clone()] {
            let image = transform_algebraic_root_affine(&selection, (-1).into(), 0.into(), policy);
            assert_eq!(
                image.status,
                AlgebraicRootAffineTransformStatus::Transformed
            );
            selection = image.representation.unwrap();
            assert!(selection.has_valid_local_evidence());
            for bound in [&selection.interval.lower, &selection.interval.upper] {
                assert_eq!(
                    hyperlimit::compare_reals(bound, &expected, PredicatePolicy::STRICT).value(),
                    Some(Ordering::Equal)
                );
            }
        }
    }
}
