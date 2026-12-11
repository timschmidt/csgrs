//! Check affine points and derivatives at selected Bézier parameters through
//! direct evaluation, retained endpoints and chord transforms. The expected
//! coordinates come from the source polynomials and rational functions.

use crate::{
    BezierAlgebraicImageStatus, BezierAlgebraicParameter2, BezierParameterInterval,
    BezierParameterPolynomial, Classification, CurveContext, Point2, QuadraticBezier2,
    RationalQuadraticBezier2, Real,
};
use crate::{CubicBezier2, RationalBezier2};

/// Use strict predicates to construct the shared parameter fixtures.
fn policy() -> CurveContext {
    CurveContext::STRICT
}

use crate::test_support::{decided, decided_ok};

/// Construct the ordered isolator under the fixture policy and require a decided result.
fn interval(start: Real, end: Real) -> BezierParameterInterval {
    decided_ok(BezierParameterInterval::try_new_with_policy(
        start,
        end,
        &policy(),
    ))
}

/// Select the unique source root in the supplied interval before requesting an endpoint image.
fn isolate(
    polynomial: BezierParameterPolynomial,
    interval: BezierParameterInterval,
) -> BezierAlgebraicParameter2 {
    decided(
        BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy())
            .unwrap(),
    )
}

/// Construct a Cartesian control or expected point from exact integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    pt!(x, y)
}

/// Build a parameter polynomial from constant through leading power.
fn polynomial(coefficients: Vec<Real>) -> BezierParameterPolynomial {
    decided(
        BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, &policy())
            .unwrap(),
    )
}

/// Form an exact ratio for fixture controls, polynomial coefficients and isolating bounds.
fn q(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Embed a fixture integer in the exact real domain.
fn r(value: i32) -> Real {
    value.into()
}

/// Select the positive root of 2t²−1 in [1/2, 1].
fn sqrt_half_parameter() -> BezierAlgebraicParameter2 {
    isolate(polynomial(vec![r(-1), r(0), r(2)]), interval(q(1, 2), r(1)))
}

/// Reject the double pole of the rational quadratic under both policies, then compare
/// finite points on either side against exact Cartesian values.
#[test]
fn rational_point_images_require_finite_affine_coordinates() {
    use crate::{BezierAlgebraicEndpointImage2, CurvePoint2, UncertaintyReason};

    // D(t) = (1-2t)^2, with y numerator -1/2 at the pole.
    // There is no affine point to admit, even though the parameter is exact.
    let conic =
        RationalQuadraticBezier2::try_new(p(0, 0), p(1, 1), p(2, 0), r(1), r(-1), r(1)).unwrap();
    let general = RationalBezier2::from(conic.clone());
    let pole = isolate(polynomial(vec![r(-1), r(2)]), interval(q(2, 5), q(3, 5)));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for _ in 0..2 {
            for result in [
                conic.point_at_algebraic_parameter(&pole, &policy),
                general.point_at_algebraic_parameter(&pole, &policy),
            ] {
                assert!(matches!(
                    result,
                    Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                ));
            }
            for result in [
                BezierAlgebraicEndpointImage2::rational_quadratic(&conic, &pole, &policy),
                BezierAlgebraicEndpointImage2::rational(&general, &pole, &policy),
            ] {
                assert!(matches!(
                    result,
                    Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                ));
            }
        }
        for (parameter_value, expected) in [
            (q(1, 4), Point2::new(r(-1), q(-3, 2))),
            (q(3, 4), Point2::new(r(3), q(-3, 2))),
        ] {
            let parameter = isolate(
                polynomial(vec![-parameter_value, r(1)]),
                interval(r(0), r(1)),
            );
            for image in [
                decided(
                    conic
                        .point_at_algebraic_parameter(&parameter, &policy)
                        .unwrap(),
                ),
                decided(
                    general
                        .point_at_algebraic_parameter(&parameter, &policy)
                        .unwrap(),
                ),
            ] {
                let point = CurvePoint2::from(image);
                assert!(matches!(
                    point
                        .coincides_with_with_policy(&CurvePoint2::from(expected.clone()), &policy)
                        .value,
                    Classification::Decided(true)
                ));
            }
        }
    }
}

/// Compare quadratic and cubic point images at t=√(1/2) with their closed-form
/// coordinates for both algebraic and π-valued controls. Require certified equality.
#[test]
fn polynomial_point_images_share_exact_replay_across_coefficient_domains() {
    use crate::{BezierAlgebraicEndpointImage2, CurveCertainty, CurvePoint2};

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = sqrt_half_parameter();
        let sqrt_two = Real::from(2).sqrt().unwrap();
        for coefficient in [sqrt_two.clone(), Real::pi()] {
            let quadratic =
                QuadraticBezier2::new(p(0, 0), p(0, 1), Point2::new(coefficient.clone(), r(2)));
            let cubic = CubicBezier2::new(
                p(0, 0),
                p(0, 1),
                p(0, 2),
                Point2::new(coefficient.clone(), r(3)),
            );
            let quadratic_endpoint = decided(
                BezierAlgebraicEndpointImage2::quadratic(&quadratic, &root, &policy).unwrap(),
            );
            let cubic_endpoint =
                decided_ok(BezierAlgebraicEndpointImage2::cubic(&cubic, &root, &policy));
            for (image, endpoint, expected) in [
                (
                    decided(
                        quadratic
                            .point_at_algebraic_parameter(&root, &policy)
                            .unwrap(),
                    ),
                    &quadratic_endpoint,
                    Point2::new(&coefficient * q(1, 2), sqrt_two.clone()),
                ),
                (
                    decided_ok(cubic.point_at_algebraic_parameter(&root, &policy)),
                    &cubic_endpoint,
                    Point2::new(&coefficient * &sqrt_two * q(1, 4), &sqrt_two * q(3, 2)),
                ),
            ] {
                for point in [image, decided_ok(endpoint.point()).clone()] {
                    let outcome = CurvePoint2::from(point)
                        .coincides_with_with_policy(&CurvePoint2::from(expected.clone()), &policy);
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    assert_eq!(outcome.value, Classification::Decided(true));
                }
            }
        }
    }
}

/// Check each available velocity, acceleration and third derivative against the
/// differentiated polynomials at t=√(1/2), through both image constructors.
#[test]
fn polynomial_endpoint_derivatives_replay_exact_values_in_the_shared_carrier() {
    use crate::BezierAlgebraicEndpointImage2;
    use std::cmp::Ordering;

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = sqrt_half_parameter();
        let sqrt_two = r(2).sqrt().unwrap();
        for coefficient in [sqrt_two.clone(), Real::pi()] {
            let quadratic =
                QuadraticBezier2::new(p(0, 0), p(0, 1), Point2::new(coefficient.clone(), r(2)));
            let cubic = CubicBezier2::new(
                p(0, 0),
                p(0, 1),
                p(0, 2),
                Point2::new(coefficient.clone(), r(3)),
            );
            let quadratic_endpoint = decided(
                BezierAlgebraicEndpointImage2::quadratic(&quadratic, &root, &policy).unwrap(),
            );
            let cubic_endpoint =
                decided_ok(BezierAlgebraicEndpointImage2::cubic(&cubic, &root, &policy));
            assert!(quadratic_endpoint.is_exact());
            assert!(cubic_endpoint.is_exact());
            assert!(quadratic_endpoint.third_derivative().is_none());
            for (direct, retained, dx, dy) in [
                (
                    decided(
                        quadratic
                            .tangent_at_algebraic_parameter(&root, &policy)
                            .unwrap(),
                    ),
                    decided_ok(quadratic_endpoint.tangent()),
                    &coefficient * &sqrt_two,
                    r(2),
                ),
                (
                    decided(
                        quadratic
                            .second_derivative_at_algebraic_parameter(&root, &policy)
                            .unwrap(),
                    ),
                    quadratic_endpoint.second_derivative().unwrap(),
                    &coefficient * r(2),
                    r(0),
                ),
                (
                    decided(
                        cubic
                            .tangent_at_algebraic_parameter(&root, &policy)
                            .unwrap(),
                    ),
                    decided_ok(cubic_endpoint.tangent()),
                    &coefficient * q(3, 2),
                    r(3),
                ),
                (
                    decided(
                        cubic
                            .second_derivative_at_algebraic_parameter(&root, &policy)
                            .unwrap(),
                    ),
                    cubic_endpoint.second_derivative().unwrap(),
                    &coefficient * &sqrt_two * r(3),
                    r(0),
                ),
                (
                    decided(
                        cubic
                            .third_derivative_at_algebraic_parameter(&root, &policy)
                            .unwrap(),
                    ),
                    cubic_endpoint.third_derivative().unwrap(),
                    &coefficient * r(6),
                    r(0),
                ),
            ] {
                for image in [&direct, retained] {
                    assert_eq!(image.status(), BezierAlgebraicImageStatus::Transformed);
                    for (actual, expected) in
                        [(image.dx().unwrap(), &dx), (image.dy().unwrap(), &dy)]
                    {
                        assert_eq!(
                            actual.compare_to_real(expected, &policy),
                            Classification::Decided(Ordering::Equal)
                        );
                    }
                }
            }
        }
    }
}

/// Check an empty order-zero request at the pole, refusal for positive orders,
/// and exact derivatives through order three on each side of the pole.
#[test]
fn rational_derivative_images_require_finite_affine_domain() {
    use crate::{BezierAlgebraicEndpointImage2, UncertaintyReason};
    use std::cmp::Ordering;

    // With d = 2t - 1, this curve is (2t/d, 1/2 - 1/(2d^2)).
    // Its first three derivatives are (-2/d^2, 2/d^3),
    // (8/d^3, -12/d^4), and (-48/d^4, 96/d^5).
    let conic =
        RationalQuadraticBezier2::try_new(p(0, 0), p(1, 1), p(2, 0), r(1), r(-1), r(1)).unwrap();
    let general = RationalBezier2::from(conic.clone());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let pole = isolate(polynomial(vec![r(-1), r(2)]), interval(r(0), r(1)));
        for _ in 0..2 {
            for image in [
                conic
                    .derivatives_at_algebraic_parameter(&pole, 1, &policy)
                    .map(|c| c.map(|mut images| images.remove(0))),
                general
                    .derivatives_at_algebraic_parameter(&pole, 1, &policy)
                    .map(|c| c.map(|mut images| images.remove(0))),
                conic
                    .derivatives_at_algebraic_parameter(&pole, 2, &policy)
                    .map(|c| c.map(|mut images| images.remove(1))),
            ] {
                assert!(matches!(
                    image,
                    Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                ));
            }
            for order in [1, 2, 3] {
                for images in [
                    conic.derivatives_at_algebraic_parameter(&pole, order, &policy),
                    general.derivatives_at_algebraic_parameter(&pole, order, &policy),
                ] {
                    assert!(matches!(
                        images,
                        Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                    ));
                }
            }
        }
        for images in [
            conic.derivatives_at_algebraic_parameter(&pole, 0, &policy),
            general.derivatives_at_algebraic_parameter(&pole, 0, &policy),
        ] {
            assert!(decided_ok(images).is_empty());
        }
        for (value, expected) in [
            (q(1, 4), [(-8, -16), (-64, -192), (-768, -3072)]),
            (q(3, 4), [(-8, 16), (64, -192), (-768, 3072)]),
        ] {
            let parameter = isolate(polynomial(vec![-value, r(1)]), interval(r(0), r(1)));
            let check = |image: &crate::RationalBezierAlgebraicTangentImage2, order: usize| {
                let (dx, dy) = expected[order - 1];
                for (coordinate, value) in [(image.dx().unwrap(), dx), (image.dy().unwrap(), dy)] {
                    assert_eq!(
                        coordinate.compare_to_real(&r(value), &policy),
                        Classification::Decided(Ordering::Equal)
                    );
                }
            };
            for _ in 0..2 {
                for images in [
                    conic.derivatives_at_algebraic_parameter(&parameter, 3, &policy),
                    general.derivatives_at_algebraic_parameter(&parameter, 3, &policy),
                ] {
                    let images = decided_ok(images);
                    assert_eq!(images.len(), 3);
                    for (order, image) in images.iter().enumerate() {
                        check(image, order + 1);
                    }
                }
                for image in [
                    conic
                        .derivatives_at_algebraic_parameter(&parameter, 1, &policy)
                        .map(|c| c.map(|mut images| images.remove(0))),
                    general
                        .derivatives_at_algebraic_parameter(&parameter, 1, &policy)
                        .map(|c| c.map(|mut images| images.remove(0))),
                ] {
                    check(&decided_ok(image), 1);
                }
                check(
                    &decided(
                        conic
                            .derivatives_at_algebraic_parameter(&parameter, 2, &policy)
                            .map(|c| c.map(|mut images| images.remove(1)))
                            .unwrap(),
                    ),
                    2,
                );
                for endpoint in [
                    BezierAlgebraicEndpointImage2::rational_quadratic(&conic, &parameter, &policy),
                    BezierAlgebraicEndpointImage2::rational(&general, &parameter, &policy),
                ] {
                    let endpoint = decided_ok(endpoint);
                    check(decided_ok(endpoint.tangent()), 1);
                    check(endpoint.second_derivative().unwrap(), 2);
                    check(endpoint.third_derivative().unwrap(), 3);
                    assert!(endpoint.is_exact());
                }
            }
        }
    }
}

/// Translate tight radical bounds by √3 or π. Both the projected and the
/// joint-expression paths must preserve the source chart and survive the inverse.
#[test]
fn translated_chord_replays_source_when_coordinate_isolation_declines() {
    use crate::{BezierAlgebraicChord2, CurvePoint2, CurvePointData2};
    use hypersolve::{AlgebraicRootAffineTransformStatus, transform_algebraic_root_affine};
    use num::{BigInt, BigUint};

    for (bits, offset, neighbor) in [
        (1200, Real::pi(), false),
        (1200, r(3).sqrt().unwrap(), false),
        (2048, r(3).sqrt().unwrap(), false),
        (2048, Real::pi(), true),
    ] {
        let epsilon = Real::new(
            hyperreal::Rational::from_bigint_fraction(BigInt::from(1), BigUint::from(1_u8) << bits)
                .unwrap(),
        );
        let half = q(1, 2);
        let coefficients = if neighbor {
            let next = &half + &epsilon * r(2);
            vec![&half * &next, r(0), -(&half + next), r(0), r(1)]
        } else {
            vec![-&half, r(0), r(1)]
        };
        let parameter = isolate(
            polynomial(coefficients),
            interval(
                (&half - &epsilon).sqrt().unwrap(),
                (&half + &epsilon).sqrt().unwrap(),
            ),
        );
        let curve = QuadraticBezier2::new(p(0, 0), Point2::new(half.clone(), r(0)), p(1, 0));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let image = decided_ok(curve.point_at_algebraic_parameter(&parameter, &policy));
            let root = image.x().unwrap().representation().unwrap();
            let report = transform_algebraic_root_affine(
                root,
                r(1),
                offset.clone(),
                policy.predicate_policy(),
            );
            let projected = report.status == AlgebraicRootAffineTransformStatus::Transformed;
            assert_eq!(projected, !neighbor);
            let source = image.parameter().clone();
            let endpoint = CurvePoint2::from(image);
            let chord = decided_ok(BezierAlgebraicChord2::try_new(
                p(0, 0).into(),
                endpoint.clone(),
                &policy,
            ));
            let translate = |chord: &BezierAlgebraicChord2, dx| {
                decided_ok(chord.transform_affine(&r(1), &r(0), &r(0), &r(1), &dx, &r(0), &policy))
            };
            if neighbor {
                use hypersolve::work_budget::{self, WorkBudget, WorkKind};
                let denied = work_budget::with_budget(WorkBudget::ZERO, || {
                    let result = chord
                        .transform_affine(&r(1), &r(0), &r(0), &r(1), &offset, &r(0), &policy)
                        .unwrap();
                    assert!(matches!(
                        result,
                        Classification::Uncertain(crate::UncertaintyReason::BudgetExhausted)
                    ));
                });
                assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            }
            let moved = translate(&chord, offset.clone());
            let CurvePointData2::Algebraic(image) = &moved.end().0 else {
                panic!("expected a retained algebraic endpoint");
            };
            if projected {
                assert!(
                    image
                        .x()
                        .unwrap()
                        .representation()
                        .unwrap()
                        .has_valid_local_evidence()
                );
            } else {
                assert_eq!(
                    image.status(),
                    BezierAlgebraicImageStatus::RetainedRationalExpression
                );
            }
            let (x, y, denominator) = image.retained_coordinate_polynomials().unwrap();
            assert_eq!(&x[..2], &[offset.clone(), r(1)]);
            assert!(
                x[2..]
                    .iter()
                    .chain(y)
                    .all(|coefficient| coefficient == &r(0))
            );
            assert_eq!(denominator[0], r(1));
            assert!(
                denominator[1..]
                    .iter()
                    .all(|coefficient| coefficient == &r(0))
            );
            assert_eq!(
                image.parameter().polynomial_coefficients,
                source.polynomial_coefficients
            );
            assert_eq!(image.parameter().interval, source.interval);
            let restored = translate(&moved, -&offset);
            assert_eq!(
                restored.end().same_point(&endpoint, &policy),
                Classification::Decided(true)
            );
        }
    }
}
