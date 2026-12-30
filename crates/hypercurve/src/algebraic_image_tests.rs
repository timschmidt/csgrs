//! Algebraic point and derivative projections for polynomial and rational
//! Bézier sources. Distinguish finite affine evaluation, selected roots and
//! the domain accepted by the public curve.

use crate::test_support::{decided, decided_ok, sqrt_half_parameter, strict_parameter};
use crate::{
    BezierAlgebraicImageStatus, Classification, CubicBezier2, CurveContext, Point2,
    QuadraticBezier2, RationalBezier2, RationalQuadraticBezier2, Real,
};
use proptest::prelude::*;

/// At t = √(1/2), inspect the power coefficients for (t², 2t) and the reduced
/// velocity (2t, 2). Keep the irrational ordinate selected.
#[test]
fn quadratic_point_and_tangent_images_retain_algebraic_coordinate_evidence() {
    let curve = QuadraticBezier2::new(pt!(0, 0), pt!(0, 1), pt!(1, 2));
    let parameter = sqrt_half_parameter();

    let point = decided(
        curve
            .point_at_algebraic_parameter(&parameter, &CurveContext::STRICT)
            .unwrap(),
    );
    let tangent = decided(
        curve
            .tangent_at_algebraic_parameter(&parameter, &CurveContext::STRICT)
            .unwrap(),
    );

    assert_eq!(point.status(), BezierAlgebraicImageStatus::Transformed);
    assert_eq!(
        point.x().unwrap().numerator_coefficients(),
        &[r!(0), r!(0), r!(1)]
    );
    assert!(point.x().unwrap().representation().unwrap().is_valid());
    assert_eq!(
        point.y().unwrap().numerator_coefficients(),
        &[r!(0), r!(2), r!(0)]
    );
    assert!(
        point
            .y()
            .unwrap()
            .representation()
            .unwrap()
            .exact_point_witness()
            .is_none()
    );

    assert_eq!(tangent.status(), BezierAlgebraicImageStatus::Transformed);
    assert_eq!(
        tangent.dx().unwrap().numerator_coefficients(),
        &[r!(0), r!(2)]
    );
    assert_eq!(tangent.dy().unwrap().numerator_coefficients(), &[r!(2)]);
    assert_eq!(
        tangent
            .dy()
            .unwrap()
            .representation()
            .unwrap()
            .exact_point_witness(),
        Some(&r!(2))
    );
}

/// Keep the cubic numerators for (t³, 3t) and reduce 3t² to 3/2 at the selected
/// positive root.
#[test]
fn cubic_point_and_tangent_images_use_power_basis_resultants() {
    let curve = CubicBezier2::new(pt!(0, 0), pt!(0, 1), pt!(0, 2), pt!(1, 3));
    let parameter = sqrt_half_parameter();

    let point = decided(
        curve
            .point_at_algebraic_parameter(&parameter, &CurveContext::STRICT)
            .unwrap(),
    );
    let tangent = decided(
        curve
            .tangent_at_algebraic_parameter(&parameter, &CurveContext::STRICT)
            .unwrap(),
    );

    assert_eq!(point.status(), BezierAlgebraicImageStatus::Transformed);
    assert_eq!(
        point.x().unwrap().numerator_coefficients(),
        &[r!(0), r!(0), r!(0), r!(1)]
    );
    assert_eq!(
        point.y().unwrap().numerator_coefficients(),
        &[r!(0), r!(3), r!(0), r!(0)]
    );
    assert_eq!(tangent.status(), BezierAlgebraicImageStatus::Transformed);
    assert_eq!(tangent.dx().unwrap().numerator_coefficients(), &[r!(3 / 2)]);
    assert!(tangent.dx().unwrap().representation().unwrap().is_valid());
    assert_eq!(tangent.dy().unwrap().numerator_coefficients(), &[r!(3)]);
}

/// The isolator includes the minimum of (t − 3/4)². Require the selected value
/// to lie strictly between zero and 1/16 under both policies.
#[test]
fn nonmonotone_coordinate_image_is_certified_without_sampling() {
    let curve = QuadraticBezier2::new(
        Point2::new(r!(9 / 16), r!(0)),
        Point2::new(r!(-3 / 16), r!(1)),
        Point2::new(r!(1 / 16), r!(2)),
    );
    let parameter = sqrt_half_parameter();

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = decided(
            curve
                .point_at_algebraic_parameter(&parameter, &policy)
                .unwrap(),
        );

        assert_eq!(point.status(), BezierAlgebraicImageStatus::Transformed);
        let x = point.x().unwrap();
        assert_eq!(x.numerator_coefficients(), &[r!(9 / 16), r!(-3 / 2), r!(1)]);
        assert!(x.representation().unwrap().is_valid());
        assert_eq!(
            x.compare_to_real(&Real::zero(), &policy),
            Classification::Decided(std::cmp::Ordering::Greater)
        );
        assert_eq!(
            x.compare_to_real(&r!(1 / 16), &policy),
            Classification::Decided(std::cmp::Ordering::Less)
        );
        assert_eq!(
            point.y().unwrap().numerator_coefficients(),
            &[r!(0), r!(2), r!(0)]
        );
    }
}

/// Check the conic numerators over 1 + 2t and the retained coordinate
/// representations for its first two derivatives. Check handle size separately
/// from value equality.
#[test]
fn rational_quadratic_point_and_tangent_images_retain_quotient_evidence() {
    let conic =
        RationalQuadraticBezier2::try_new(pt!(0, 0), pt!(2, 4), pt!(6, 0), r!(1), r!(2), r!(3))
            .unwrap();
    let parameter = sqrt_half_parameter();

    let point = decided(
        conic
            .point_at_algebraic_parameter(&parameter, &CurveContext::STRICT)
            .unwrap(),
    );
    let tangent = decided(
        conic
            .derivatives_at_algebraic_parameter(&parameter, 1, &CurveContext::STRICT)
            .unwrap()
            .map(|mut images| images.remove(0)),
    );
    let second_derivative = decided(
        conic
            .derivatives_at_algebraic_parameter(&parameter, 2, &CurveContext::STRICT)
            .unwrap()
            .map(|mut images| images.remove(1)),
    );

    assert_eq!(std::mem::size_of_val(&point), std::mem::size_of::<usize>());
    assert_eq!(
        std::mem::size_of_val(&tangent),
        std::mem::size_of::<usize>()
    );
    assert_eq!(point.clone(), point);
    assert_eq!(tangent.clone(), tangent);
    assert_eq!(point.status(), BezierAlgebraicImageStatus::Transformed);
    assert_eq!(
        point.x().unwrap().numerator_coefficients(),
        &[r!(0), r!(8), r!(10)]
    );
    assert_eq!(
        point.y().unwrap().numerator_coefficients(),
        &[r!(0), r!(16), r!(-16)]
    );
    assert_eq!(
        point.x().unwrap().denominator_coefficients(),
        &[r!(1), r!(2), r!(0)]
    );
    assert!(point.x().unwrap().representation().unwrap().is_valid());
    assert!(point.y().unwrap().representation().unwrap().is_valid());

    assert_eq!(tangent.status(), BezierAlgebraicImageStatus::Transformed);
    assert!(tangent.dx().unwrap().representation().unwrap().is_valid());
    assert!(tangent.dy().unwrap().representation().unwrap().is_valid());
    assert_eq!(
        second_derivative.status(),
        BezierAlgebraicImageStatus::Transformed
    );
    assert!(
        second_derivative
            .dx()
            .unwrap()
            .representation()
            .unwrap()
            .is_valid()
    );
    assert!(
        second_derivative
            .dy()
            .unwrap()
            .representation()
            .unwrap()
            .is_valid()
    );
}

/// A linear selector gives 1/π directly. Require singleton coordinate witnesses
/// agreeing with exact evaluation even though the parameter is irrational.
#[test]
fn rational_point_image_transforms_exact_real_linear_root() {
    let conic =
        RationalQuadraticBezier2::try_new(pt!(0, 0), pt!(2, 4), pt!(6, 0), r!(1), r!(2), r!(3))
            .unwrap();
    let parameter = strict_parameter(vec![r!(-1), Real::pi()], r!(1 / 4), r!(1 / 2));

    let point = decided(
        conic
            .point_at_algebraic_parameter(&parameter, &CurveContext::STRICT)
            .unwrap(),
    );

    assert_eq!(point.status(), BezierAlgebraicImageStatus::Transformed);
    assert!(point.parameter().is_valid());
    let exact_parameter = point
        .parameter()
        .exact_point_witness()
        .expect("a linear exact-Real polynomial has an exact point witness");
    assert_eq!(exact_parameter, &(Real::one() / Real::pi()).unwrap());
    assert!(exact_parameter.exact_rational_ref().is_none());
    let Classification::Decided(exact_point) =
        conic.point_at_with_policy(exact_parameter.clone(), &CurveContext::STRICT)
    else {
        panic!("the exact parameter must evaluate to an affine conic point");
    };
    let x = point.x().unwrap().representation().unwrap();
    let y = point.y().unwrap().representation().unwrap();
    assert!(x.exact_point_witness().is_some());
    assert!(y.exact_point_witness().is_some());
    assert_eq!(x.interval.lower, x.interval.upper);
    assert_eq!(y.interval.lower, y.interval.upper);
    for coordinate in [point.x().unwrap(), point.y().unwrap()] {
        let representation = coordinate.representation().unwrap();
        assert_eq!(
            coordinate.compare_to_real(
                representation.exact_point_witness().unwrap(),
                &CurveContext::STRICT,
            ),
            Classification::Decided(std::cmp::Ordering::Equal),
        );
    }
    assert_eq!(
        point
            .x()
            .unwrap()
            .compare_to_real(exact_point.x(), &CurveContext::STRICT),
        Classification::Decided(std::cmp::Ordering::Equal),
    );
    assert_eq!(
        point
            .y()
            .unwrap()
            .compare_to_real(exact_point.y(), &CurveContext::STRICT),
        Classification::Decided(std::cmp::Ordering::Equal),
    );
    assert!(point.retained_parameter().is_none());
}

/// Vary translation, orientation, axes, weights and exact evaluation sites.
/// Require strict equality with both conic and promoted evaluations and strict
/// separation from their unit displacements.
#[test]
fn conic_point_images_reuse_exact_evaluation_across_weight_charts() {
    for translation in [Real::zero(), Real::pi()] {
        for weights in [
            [r!(1), r!(2), r!(3)],
            [r!(2), r!(3), r!(5)],
            [r!(1), r!(-1 / 2), r!(1)],
            [r!(2), Real::pi(), r!(3)],
            [r!(1), Real::pi(), r!(1)],
            [r!(1), r!(1 / 2).sqrt().unwrap(), r!(1)],
        ] {
            for reverse in [false, true] {
                for swap_axes in [false, true] {
                    let mut controls = [
                        Point2::new(translation.clone(), r!(0)),
                        Point2::new(r!(2) + &translation, r!(4)),
                        Point2::new(r!(6) + &translation, r!(0)),
                    ];
                    if swap_axes {
                        controls =
                            controls.map(|point| Point2::new(point.y().clone(), point.x().clone()));
                    }
                    let mut weights = weights.clone();
                    if reverse {
                        controls.reverse();
                        weights.reverse();
                    }
                    let conic = RationalQuadraticBezier2::try_new(
                        controls[0].clone(),
                        controls[1].clone(),
                        controls[2].clone(),
                        weights[0].clone(),
                        weights[1].clone(),
                        weights[2].clone(),
                    )
                    .unwrap();
                    let promoted = RationalBezier2::try_from(&conic).unwrap();
                    for t in [
                        r!(1 / 2),
                        (r!(1) / Real::pi()).unwrap(),
                        (r!(2).sqrt().unwrap() / r!(2)).unwrap(),
                    ] {
                        let parameter = strict_parameter(vec![-t.clone(), r!(1)], r!(0), r!(1));
                        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                            let image = decided(
                                conic
                                    .point_at_algebraic_parameter(&parameter, &policy)
                                    .unwrap(),
                            );
                            assert_eq!(image.status(), BezierAlgebraicImageStatus::Transformed);
                            for point in [
                                decided(conic.point_at_with_policy(t.clone(), &policy)),
                                promoted.point_at_with_policy(&t, &policy).unwrap(),
                            ] {
                                for (coordinate, value) in [
                                    (image.x().unwrap(), point.x()),
                                    (image.y().unwrap(), point.y()),
                                ] {
                                    // Equality must be certified across independently evaluated
                                    // public representations, including a transcendental weight
                                    // and the pole-free mixed-sign chart W = 1 - 3t + 3t^2.
                                    assert_eq!(
                                        coordinate.compare_to_real(value, &CurveContext::STRICT),
                                        Classification::Decided(std::cmp::Ordering::Equal),
                                    );
                                    for (other, expected) in [
                                        (value - r!(1), std::cmp::Ordering::Greater),
                                        (value + r!(1), std::cmp::Ordering::Less),
                                    ] {
                                        assert_eq!(
                                            coordinate
                                                .compare_to_real(&other, &CurveContext::STRICT),
                                            Classification::Decided(expected),
                                        );
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

/// For weights (1, w, 1), W(1/2) = (1+w)/2 and W′(1/2) = 0.
/// Compare each affine coordinate and velocity with these closed forms.
/// The generated controls and weights keep integer intermediates in range.
fn check_midpoint_projection(
    point: &crate::RationalBezierAlgebraicPointImage2,
    tangent: &crate::RationalBezierAlgebraicTangentImage2,
    controls: [[i32; 3]; 2],
    weight: i32,
) -> Result<(), TestCaseError> {
    for ((position, velocity), [a, b, c]) in [(point.x(), tangent.dx()), (point.y(), tangent.dy())]
        .into_iter()
        .zip(controls)
    {
        let axis = (Real::from(a + 2 * weight * b + c) / Real::from(2 * (1 + weight))).unwrap();
        let speed = (Real::from(2 * (c - a)) / Real::from(1 + weight)).unwrap();
        for (coordinate, expected) in [(position, axis), (velocity, speed)] {
            prop_assert_eq!(
                coordinate
                    .unwrap()
                    .compare_to_real(&expected, &CurveContext::STRICT),
                Classification::Decided(std::cmp::Ordering::Equal)
            );
        }
    }
    Ok(())
}

/// The minimized vertical quadratic has x = 0 and y = −t². Both position
/// and tangent must survive the zero coordinate at the selected midpoint.
#[test]
fn saved_vertical_quadratic_midpoint() {
    let curve = QuadraticBezier2::new(pt!(0, 0), pt!(0, 0), pt!(0, -1));
    let parameter = strict_parameter(vec![r!(-1), r!(2)], r!(2 / 5), r!(3 / 5));
    let point = decided_ok(curve.point_at_algebraic_parameter(&parameter, &CurveContext::STRICT));
    let tangent =
        decided_ok(curve.tangent_at_algebraic_parameter(&parameter, &CurveContext::STRICT));
    assert_eq!(point.status(), BezierAlgebraicImageStatus::Transformed);
    assert_eq!(tangent.status(), BezierAlgebraicImageStatus::Transformed);
    check_midpoint_projection(&point, &tangent, [[0, 0, 0], [0, 0, -1]], 1).unwrap();
}

proptest! {
    // Keep the seed file from the former integration test after moving into the library.
    #![proptest_config(ProptestConfig {
        failure_persistence: Some(Box::new(proptest::test_runner::FileFailurePersistence::Direct(
            concat!(env!("CARGO_MANIFEST_DIR"), "/tests/hypercurve_bezier_algebraic_image.proptest-regressions"),
        ))),
        ..ProptestConfig::default()
    })]
    /// Generate small integer control nets. Check the selected midpoint and its
    /// derivative against the quadratic Bernstein formulas, including
    /// stationary cases.
    #[test]
    fn quadratic_images_match_exact_midpoint_values(
        x0 in -8_i32..=8,
        x1 in -8_i32..=8,
        x2 in -8_i32..=8,
        y0 in -8_i32..=8,
        y1 in -8_i32..=8,
        y2 in -8_i32..=8,
    ) {
        let curve = QuadraticBezier2::new(
            pt!(x0, y0),
            pt!(x1, y1),
            pt!(x2, y2),
        );
        let parameter = strict_parameter(vec![r!(-1), r!(2)],r!(2 / 5), r!(3 / 5));

        let point = decided_ok(curve.point_at_algebraic_parameter(&parameter, &CurveContext::STRICT));
        let tangent = decided_ok(curve.tangent_at_algebraic_parameter(&parameter, &CurveContext::STRICT));
        let exact_point = curve.point_at(r!(1 / 2)).unwrap();

        prop_assert_eq!(point.status(), BezierAlgebraicImageStatus::Transformed);
        prop_assert_eq!(
            point.x().unwrap().representation().unwrap().exact_point_witness(),
            Some(exact_point.x())
        );
        prop_assert_eq!(
            point.y().unwrap().representation().unwrap().exact_point_witness(),
            Some(exact_point.y())
        );
        prop_assert_eq!(tangent.status(), BezierAlgebraicImageStatus::Transformed);
        check_midpoint_projection(&point,&tangent,[[x0,x1,x2],[y0,y1,y2]],1_i32)?;
    }

    /// Generate unit end weights and positive integer middle weights. Require
    /// affine and derivative projections at 1/2 to agree with the weighted
    /// Bernstein formulas.
    #[test]
    fn rational_quadratic_images_match_exact_midpoint_values(
        x0 in -8_i32..=8,
        x1 in -8_i32..=8,
        x2 in -8_i32..=8,
        y0 in -8_i32..=8,
        y1 in -8_i32..=8,
        y2 in -8_i32..=8,
        w1 in 1_i32..=8,
    ) {
        let conic = RationalQuadraticBezier2::try_new(
            pt!(x0, y0),
            pt!(x1, y1),
            pt!(x2, y2),
            r!(1),
            Real::from(w1),
            r!(1),
        ).unwrap();
        let parameter = strict_parameter(vec![r!(-1), r!(2)],r!(2 / 5), r!(3 / 5));

        let point = decided_ok(conic.point_at_algebraic_parameter(&parameter, &CurveContext::STRICT));
        let tangent = decided(conic.derivatives_at_algebraic_parameter(&parameter, 1, &CurveContext::STRICT).unwrap().map(|mut images| images.remove(0)));
        let exact_point = match conic.point_at_with_policy(r!(1 / 2), &CurveContext::STRICT) {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => panic!("midpoint unexpectedly uncertain: {reason:?}"),
        };

        prop_assert_eq!(point.status(), BezierAlgebraicImageStatus::Transformed);
        prop_assert_eq!(
            point.x().unwrap().representation().unwrap().exact_point_witness(),
            Some(exact_point.x())
        );
        prop_assert_eq!(
            point.y().unwrap().representation().unwrap().exact_point_witness(),
            Some(exact_point.y())
        );
        prop_assert_eq!(tangent.status(), BezierAlgebraicImageStatus::Transformed);
        check_midpoint_projection(&point,&tangent,[[x0,x1,x2],[y0,y1,y2]],w1)?;
    }
}

/// For 4t² = π, require x = π²/4 and 1 < y < 2 with certified coordinate
/// comparisons under both policies.
#[test]
fn polynomial_point_images_retain_nonrational_source_roots() {
    use crate::{Axis2, CurveCertainty, CurvePoint2};
    use std::cmp::Ordering;

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = strict_parameter(vec![-Real::pi(), r!(0), r!(4)], r!(3 / 4), r!(1));
        let curve = QuadraticBezier2::new(pt!(0, 0), pt!(0, 1), Point2::new(Real::pi(), r!(2)));
        let image = decided_ok(curve.point_at_algebraic_parameter(&root, &policy));
        let point = CurvePoint2::from(image);
        for (axis, coordinate, expected) in [
            (
                Axis2::X,
                Real::pi() * Real::pi() * r!(1 / 4),
                Ordering::Equal,
            ),
            (Axis2::Y, r!(1), Ordering::Greater),
            (Axis2::Y, r!(2), Ordering::Less),
        ] {
            let reference = CurvePoint2::from(Point2::new(coordinate.clone(), coordinate));
            let outcome = point
                .compare_coordinate_with_policy(&reference, axis, &policy)
                .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert_eq!(outcome.value, Classification::Decided(expected));
        }
    }
}

/// Check eight quotient derivatives after multiplication by a common factor. An
/// excluded root elsewhere in the defining polynomial must not block the
/// selected regular root or acquire a finite value itself.
#[test]
fn high_order_derivative_images_preserve_selected_source_domains() {
    use crate::{HomogeneousControl2, UncertaintyReason};
    use std::cmp::Ordering;

    // C(t)=(t/(1+t),1/(1+t)), authored with a common homogeneous factor F.
    // Keep the original domain: roots of F are still excluded even though
    // the affine quotient would have a removable singularity there.
    /// Small binomial coefficients for the independent power-to-Bernstein
    /// conversion. These fixtures use degrees at most 17 and k ≤ n.
    fn choose(n: usize, k: usize) -> u64 {
        (0..k.min(n - k)).fold(1, |value, j| value * (n - j) as u64 / (j + 1) as u64)
    }
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (factor_power, has_pole) in [(0, false), (3, false), (7, false), (3, true)] {
            let degree = 2 * factor_power + if has_pole { 3 } else { 1 };
            let mut factor = vec![Real::zero(); degree];
            for j in 0..=factor_power {
                let coefficient = Real::from(choose(factor_power, j));
                if has_pole {
                    factor[2 * j] = &factor[2 * j] - &coefficient;
                    factor[2 * j + 2] = &factor[2 * j + 2] + r!(3) * coefficient;
                } else {
                    factor[2 * j] = coefficient;
                }
            }
            let controls = (0..=degree)
                .map(|i| {
                    let mut x = Real::zero();
                    let mut y = Real::zero();
                    for (k, coefficient) in factor.iter().enumerate() {
                        if k <= i {
                            y += (coefficient * Real::from(choose(i, k))
                                / Real::from(choose(degree, k)))
                            .unwrap();
                        }
                        if k < i {
                            x += (coefficient * Real::from(choose(i, k + 1))
                                / Real::from(choose(degree, k + 1)))
                            .unwrap();
                        }
                    }
                    let weight = &x + &y;
                    HomogeneousControl2::new(x, y, weight)
                })
                .collect();
            let curve = decided(
                RationalBezier2::from_homogeneous_controls_with_policy(controls, &policy).unwrap(),
            );
            // For the pole case, P=(2t^2-1)(3t^2-1). The denominator is not
            // invertible modulo all of P, but it is nonzero at the selected root.
            let source = if has_pole {
                vec![r!(1), r!(0), r!(-5), r!(0), r!(6)]
            } else {
                vec![r!(-1), r!(0), r!(2)]
            };
            let parameter = strict_parameter(source.clone(), r!(2 / 3), r!(3 / 4));
            let images = decided(
                curve
                    .derivatives_at_algebraic_parameter(&parameter, 8, &policy)
                    .unwrap(),
            );
            assert_eq!(images.len(), 8);
            let t = (r!(2).sqrt().unwrap() / r!(2)).unwrap();
            let denominator = Real::one() + t;
            let mut power = denominator.clone();
            let mut factorial = 1_u64;
            for (index, image) in images.iter().enumerate() {
                let order = index + 1;
                factorial *= order as u64;
                power *= &denominator;
                // d^k(1/(1+t)) = (-1)^k k!/(1+t)^(k+1), and x=1-y.
                let dy = (Real::from(if order % 2 == 0 { 1 } else { -1 }) * Real::from(factorial)
                    / &power)
                    .unwrap();
                for (coordinate, expected) in [
                    (image.dx().unwrap(), -dy.clone()),
                    (image.dy().unwrap(), dy),
                ] {
                    assert_eq!(
                        coordinate.compare_to_real(&expected, &policy),
                        Classification::Decided(Ordering::Equal)
                    );
                }
            }
            if has_pole {
                let pole = strict_parameter(source, r!(1 / 2), r!(3 / 5));
                assert!(matches!(
                    curve.derivatives_at_algebraic_parameter(&pole, 8, &policy),
                    Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                ));
            }
        }
    }
}

/// Compare derivatives at zero with the sparse series of (t, 1)/(1 + tᵈ)
/// through order 2d for d = 8 and 40. Keep the factorial exact beyond machine
/// integer range.
#[test]
fn selected_derivative_jets_preserve_high_order_rational_tails() {
    use crate::HomogeneousControl2;
    use std::cmp::Ordering;

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for degree in [8, 40] {
            // C(t)=(t/(1+t^degree),1/(1+t^degree)). Its Taylor series
            // at zero has only powers m*degree and m*degree+1. This oracle
            // does not use the quotient-derivative recurrence. At order 80,
            // the recurrence also needs binomials larger than u64::MAX.
            let controls = (0..=degree)
                .map(|i| {
                    HomogeneousControl2::new(
                        (Real::from(i) / Real::from(degree)).unwrap(),
                        Real::one(),
                        Real::from(if i == degree { 2 } else { 1 }),
                    )
                })
                .collect();
            let curve = decided(
                RationalBezier2::from_homogeneous_controls_with_policy(controls, &policy).unwrap(),
            );
            let parameter = strict_parameter(vec![r!(0), r!(1)], r!(-1), r!(1));
            let images = decided(
                curve
                    .derivatives_at_algebraic_parameter(&parameter, 2 * degree as usize, &policy)
                    .unwrap(),
            );
            assert_eq!(images.len(), 2 * degree as usize);
            let mut factorial = Real::one();
            for (index, image) in images.iter().enumerate() {
                let order = index as i32 + 1;
                factorial *= Real::from(order);
                for (coordinate, exponent) in [
                    (image.dx().unwrap(), order - 1),
                    (image.dy().unwrap(), order),
                ] {
                    let expected = if exponent % degree == 0 {
                        Real::from(if (exponent / degree) % 2 == 0 { 1 } else { -1 }) * &factorial
                    } else {
                        Real::zero()
                    };
                    assert_eq!(
                        coordinate.compare_to_real(&expected, &policy),
                        Classification::Decided(Ordering::Equal),
                        "degree={degree} derivative_order={order}",
                    );
                }
            }
        }
    }
}

/// Separate evaluation on exterior algebraic parameters from admission to a
/// finite authored curve.
#[cfg(test)]
mod finite_parameter_interval_contract {
    use crate::{
        BezierAlgebraicImageStatus, BezierAlgebraicParameter2, BezierParameter2,
        BezierParameterInterval, BezierParameterPolynomial, Classification, Curve2, CurveContext,
        CurveError, CurveParameter2, ExactCurveError, Point2, QuadraticBezier2, RationalBezier2,
        Real,
    };
    use std::cmp::Ordering;

    use crate::test_support::{decided, decided_ok};

    /// Isolate −√2 for a negative selector and √2 otherwise, using the policy
    /// being exercised.
    fn square_root(sign: i32, policy: &CurveContext) -> BezierAlgebraicParameter2 {
        let (lower, upper) = if sign < 0 { (-2, -1) } else { (1, 2) };
        let interval = decided(
            BezierParameterInterval::try_new_with_policy(
                Real::from(lower),
                Real::from(upper),
                policy,
            )
            .unwrap(),
        );
        let polynomial = decided(
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![Real::from(-2), Real::zero(), Real::one()],
                policy,
            )
            .unwrap(),
        );
        decided(
            BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, policy)
                .unwrap(),
        )
    }

    /// Evaluate both exterior roots on the polynomial support (t, t²). The
    /// native unit segment must reject each parameter.
    #[test]
    fn exterior_root_images_preserve_equations_and_native_curve_domains() {
        let source =
            QuadraticBezier2::new(pt!(0, 0), Point2::new(r!(1 / 2), Real::zero()), pt!(1, 1));
        let native = Curve2::try_from(source.clone()).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for sign in [-1, 1] {
                let root = square_root(sign, &policy);
                let parameter = BezierParameter2::Algebraic(root.clone());
                let value = Real::from(sign) * Real::from(2).sqrt().unwrap();
                assert!(matches!(
                    parameter.cmp_by_refinement_with_policy(
                        &BezierParameter2::Exact(value.clone()),
                        &policy
                    ),
                    Ok(Classification::Decided(Ordering::Equal))
                ));
                // The unrestricted polynomial image of P(t)=(t,t²) is
                // (±sqrt(2),2); the authored segment still owns [0,1].
                let image = decided_ok(source.point_at_algebraic_parameter(&root, &policy));
                assert_eq!(image.status(), BezierAlgebraicImageStatus::Transformed);
                assert_eq!(
                    image.x().unwrap().compare_to_real(&value, &policy),
                    Classification::Decided(Ordering::Equal)
                );
                assert_eq!(
                    image.y().unwrap().compare_to_real(&Real::from(2), &policy),
                    Classification::Decided(Ordering::Equal)
                );
                assert!(matches!(
                    native.point_at_with_policy(&CurveParameter2::from(parameter), &policy),
                    Err(ExactCurveError::Invalid {
                        cause: CurveError::InvalidCurveParameter,
                        ..
                    })
                ));
            }
        }
    }

    /// Check that the positive Bernstein weights on [0, 1] do not license
    /// evaluation at the two roots of 2 − t² outside that interval.
    #[test]
    fn positive_unit_weights_do_not_admit_exterior_algebraic_poles() {
        // W(t)=2-t² has Bernstein weights (2,2,1), all positive on
        // the unit span. At either exterior root, the y numerator is 2,
        // so these are actual affine poles rather than removable factors.
        let source = RationalBezier2::try_new(
            vec![pt!(0, 0), pt!(1, 0), pt!(1, 1)],
            vec![Real::from(2), Real::from(2), Real::one()],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for sign in [-1, 1] {
                let root = square_root(sign, &policy);
                let image = source.point_at_algebraic_parameter(&root, &policy).unwrap();
                assert!(matches!(
                    image,
                    Classification::Uncertain(crate::UncertaintyReason::Boundary)
                ));
            }
        }
    }
}

/// Follow selected resultant roots through point projection and splitting.
mod rational_resultant_projection {
    use super::*;
    use crate::{
        BezierParameter2, Curve2, CurveIntersectionCandidates2, RationalBezierIntersectionContacts2,
    };

    /// Intersect y = x² with y = 1/2 on the unit domain. Both parameters equal
    /// √(1/2). Require exact projections and derivatives, retained contact
    /// coordinates and a complete two-piece split on each side.
    #[test]
    fn rational_resultant_retains_algebraic_parameter_projections() {
        let policy = CurveContext::STRICT;
        let parabola = RationalBezier2::try_new(
            vec![
                Point2::new(r!(0), r!(0)),
                Point2::new(r!(1 / 2), r!(0)),
                pt!(1, 1),
            ],
            vec![r!(1), r!(1), r!(1)],
        )
        .unwrap();
        let horizontal = RationalBezier2::try_new(
            vec![Point2::new(r!(0), r!(1 / 2)), Point2::new(r!(1), r!(1 / 2))],
            vec![r!(1), r!(1)],
        )
        .unwrap();
        let candidates = parabola
            .intersection_candidates(&horizontal, &policy)
            .unwrap();
        let CurveIntersectionCandidates2::Candidates {
            first_parameters,
            second_parameters,
        } = candidates
        else {
            panic!("parabola crossing did not retain resultant candidates");
        };
        assert!(matches!(
            first_parameters.as_slice(),
            [BezierParameter2::Algebraic(_)]
        ));
        assert!(matches!(
            second_parameters.as_slice(),
            [BezierParameter2::Algebraic(_)]
        ));
        let BezierParameter2::Algebraic(first_parameter) = &first_parameters[0] else {
            unreachable!("asserted algebraic parameter")
        };
        let image = decided(
            parabola
                .point_at_algebraic_parameter(first_parameter, &policy)
                .unwrap(),
        );
        assert_eq!(
            image.status(),
            BezierAlgebraicImageStatus::Transformed,
            "{image:?}"
        );
        assert!(
            image
                .x()
                .and_then(|coordinate| coordinate.representation())
                .is_some()
        );
        assert!(
            image
                .y()
                .and_then(|coordinate| coordinate.representation())
                .is_some()
        );
        let derivatives = decided(
            parabola
                .derivatives_at_algebraic_parameter(first_parameter, 3, &policy)
                .unwrap(),
        );
        assert_eq!(derivatives.len(), 3);
        assert!(
            derivatives
                .iter()
                .all(|derivative| derivative.status() == BezierAlgebraicImageStatus::Transformed)
        );
        let represented_coordinate = |order: usize, x_axis: bool| {
            let coordinate = if x_axis {
                derivatives[order - 1].dx()
            } else {
                derivatives[order - 1].dy()
            };
            coordinate
                .and_then(|coordinate| coordinate.representation())
                .and_then(|coordinate| coordinate.exact_point_witness())
                .cloned()
        };
        assert_eq!(represented_coordinate(2, true), Some(r!(0)));
        assert_eq!(represented_coordinate(2, false), Some(r!(2)));
        assert_eq!(represented_coordinate(3, true), Some(r!(0)));
        assert_eq!(represented_coordinate(3, false), Some(r!(0)));
        let contacts = parabola
            .intersection_contacts(&horizontal, &policy)
            .unwrap();
        let RationalBezierIntersectionContacts2::Contacts(contacts) = contacts else {
            panic!("algebraic resultant candidates did not replay completely");
        };
        assert_eq!(contacts.len(), 1);
        assert!(contacts[0].first_parameter().scalar().is_none());
        assert!(contacts[0].second_parameter().scalar().is_none());
        assert!((contacts[0].point()).coordinates().is_none());

        let expected = (r!(2).sqrt().unwrap() / r!(2)).unwrap();
        for parameter in [&first_parameters[0], &second_parameters[0]] {
            assert_eq!(
                parameter
                    .cmp_by_refinement_with_policy(
                        &BezierParameter2::Exact(expected.clone()),
                        &policy
                    )
                    .unwrap(),
                Classification::Decided(std::cmp::Ordering::Equal)
            );
        }
        let topology = Curve2::try_from(parabola)
            .unwrap()
            .intersection_topology_with_policy(&Curve2::try_from(horizontal).unwrap(), &policy)
            .unwrap();
        assert_eq!(topology.certainty, crate::CurveCertainty::Certified);
        let topology = topology.into_value();
        assert!(topology.result().is_complete() && topology.result().overlaps().is_empty());
        assert_eq!(topology.result().contacts().len(), 1);
        assert_eq!(topology.first().len(), 2);
        assert_eq!(topology.second().len(), 2);
    }
}
