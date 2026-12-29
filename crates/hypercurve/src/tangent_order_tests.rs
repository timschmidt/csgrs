//! Exact derivative fixtures for angular order, curvature and cubic contact at selected parameters.

use crate::bezier_tangent_order::{
    BezierAlgebraicSameTangentOrderStatus, BezierAlgebraicTangentOrderStatus,
    BezierAlgebraicTangentVector2, BezierTangentTurnOrdering2,
    compare_algebraic_same_tangent_second_order, compare_algebraic_same_tangent_third_order,
    compare_algebraic_tangent_turn_from_base,
};
use crate::{
    BezierAlgebraicParameter2, BezierParameterInterval, BezierParameterPolynomial, CurveContext,
    Point2, QuadraticBezier2, RationalQuadraticBezier2, Real,
};

/// Embed an integer fixture coordinate as an exact scalar.
fn r(value: i32) -> Real {
    value.into()
}

/// Form a rational control coordinate or interval bound. All fixture denominators are
/// nonzero.
fn q(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Pair exact Cartesian coordinates for a control point.
fn p(x: Real, y: Real) -> Point2 {
    Point2::new(x, y)
}

/// Build an integer control point with exact coordinates.
fn pi(x: i32, y: i32) -> Point2 {
    p(r(x), r(y))
}

/// Use strict decisions for constructing the common root and curve fixtures.
fn policy() -> CurveContext {
    CurveContext::STRICT
}

use crate::test_support::{decided, decided_ok};

/// Admit ascending power coefficients under the strict construction policy.
fn polynomial(coefficients: Vec<Real>) -> BezierParameterPolynomial {
    decided(
        BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, &policy())
            .unwrap(),
    )
}

/// Require a decided parameter interval with the supplied exact bounds.
fn interval(start: Real, end: Real) -> BezierParameterInterval {
    decided_ok(BezierParameterInterval::try_new_with_policy(
        start,
        end,
        &policy(),
    ))
}

/// Isolate the positive root of 2t²−1 between 7/10 and 18/25.
fn sqrt_half_parameter() -> BezierAlgebraicParameter2 {
    decided(
        BezierAlgebraicParameter2::try_isolate_with_policy(
            polynomial(vec![r(-1), r(0), r(2)]),
            interval(q(7, 10), q(18, 25)),
            &policy(),
        )
        .unwrap(),
    )
}

/// Isolate the positive root of 4t²−3 between 17/20 and 7/8.
fn sqrt_three_quarters_parameter() -> BezierAlgebraicParameter2 {
    decided(
        BezierAlgebraicParameter2::try_isolate_with_policy(
            polynomial(vec![r(-3), r(0), r(4)]),
            interval(q(17, 20), q(7, 8)),
            &policy(),
        )
        .unwrap(),
    )
}

/// Select 1/2 as the root of 2t−1 in the interval from 2/5 to 3/5.
fn algebraic_midpoint_parameter() -> BezierAlgebraicParameter2 {
    decided(
        BezierAlgebraicParameter2::try_isolate_with_policy(
            polynomial(vec![r(-1), r(2)]),
            interval(q(2, 5), q(3, 5)),
            &policy(),
        )
        .unwrap(),
    )
}

/// Retain the quadratic derivative evaluated at the positive square root of 1/2.
fn tangent_vector(curve: &QuadraticBezier2) -> BezierAlgebraicTangentVector2 {
    tangent_vector_at(curve, &sqrt_half_parameter())
}

/// Require a decided derivative image at the selected parameter and preserve it for angular
/// queries.
fn tangent_vector_at(
    curve: &QuadraticBezier2,
    parameter: &BezierAlgebraicParameter2,
) -> BezierAlgebraicTangentVector2 {
    let tangent = decided(
        curve
            .tangent_at_algebraic_parameter(parameter, &policy())
            .unwrap(),
    );
    BezierAlgebraicTangentVector2::from_image(&tangent)
}

/// Construct (t, t²/2), whose tangent (1, t) varies with the selected parameter.
fn rising() -> QuadraticBezier2 {
    QuadraticBezier2::new(pi(0, 0), p(q(1, 2), r(0)), p(r(1), q(1, 2)))
}

/// Preserve the first and second derivative images of a rational quadratic at its midpoint.
fn rational_midpoint_derivatives(
    curve: &RationalQuadraticBezier2,
) -> (BezierAlgebraicTangentVector2, BezierAlgebraicTangentVector2) {
    let derivatives = decided(
        curve
            .derivatives_at_algebraic_parameter(&algebraic_midpoint_parameter(), 2, &policy())
            .unwrap(),
    );
    let [first, second] = derivatives.as_slice() else {
        panic!("the conic midpoint should retain its first two derivative images");
    };
    let tangent = BezierAlgebraicTangentVector2::from_image(first);
    let second_derivative = BezierAlgebraicTangentVector2::from_image(second);
    (tangent, second_derivative)
}

/// Represent (t, 0) as a quadratic with constant rightward tangent.
fn horizontal() -> QuadraticBezier2 {
    QuadraticBezier2::new(p(r(0), r(0)), p(q(1, 2), r(0)), p(r(1), r(0)))
}

/// Represent (0, t) as a quadratic with constant upward tangent.
fn upward() -> QuadraticBezier2 {
    QuadraticBezier2::new(p(r(0), r(0)), p(r(0), q(1, 2)), p(r(0), r(1)))
}

/// Represent (0, −t) as a quadratic with constant downward tangent.
fn downward() -> QuadraticBezier2 {
    QuadraticBezier2::new(p(r(0), r(0)), p(r(0), q(-1, 2)), p(r(0), r(-1)))
}

/// Use unit weights for the graph y = kx² with x = 2t−1. At the midpoint the tangent is
/// horizontal and the second derivative has vertical component 8k.
fn parabola_with_midpoint_vertex(curvature: i32) -> RationalQuadraticBezier2 {
    RationalQuadraticBezier2::try_new(
        Point2::new(r(-1), r(curvature)),
        Point2::new(r(0), r(-curvature)),
        Point2::new(r(1), r(curvature)),
        r(1),
        r(1),
        r(1),
    )
    .unwrap()
}

#[test]
/// Check upper and lower rays against the positive x-axis and inspect both base determinants.
fn algebraic_tangent_order_separates_opposite_half_turns() {
    let base = tangent_vector(&horizontal());
    let first = tangent_vector(&upward());
    let second = tangent_vector(&downward());

    let evidence = decided(compare_algebraic_tangent_turn_from_base(
        &base,
        &first,
        &second,
        &policy(),
    ));

    assert_eq!(evidence.status, BezierAlgebraicTangentOrderStatus::Ordered);
    assert_eq!(
        evidence.ordering,
        Some(BezierTangentTurnOrdering2::FirstBeforeSecond)
    );
    assert!(evidence.base_first_cross.unwrap().sign.unwrap().is_gt());
    assert!(evidence.base_second_cross.unwrap().sign.unwrap().is_lt());
}

#[test]
/// Require a retained negative candidate determinant to order two rays in the upper
/// half-turn.
fn algebraic_tangent_order_uses_represented_cross_product_for_same_half() {
    let base = tangent_vector(&horizontal());
    let first = tangent_vector(&QuadraticBezier2::new(pi(0, 0), pi(0, 0), p(q(1, 2), r(1))));
    let second = tangent_vector(&QuadraticBezier2::new(
        pi(0, 0),
        p(q(1, 2), r(0)),
        p(r(1), q(1, 2)),
    ));

    let evidence = decided(compare_algebraic_tangent_turn_from_base(
        &base,
        &first,
        &second,
        &policy(),
    ));

    assert_eq!(evidence.status, BezierAlgebraicTangentOrderStatus::Ordered);
    assert_eq!(
        evidence.ordering,
        Some(BezierTangentTurnOrdering2::SecondBeforeFirst)
    );
    let cross = evidence.first_second_cross.unwrap();
    assert!(cross.represented_scalar().unwrap().is_valid());
    assert!(cross.sign.unwrap().is_lt());
}

#[test]
/// Order (√(1/2), 1) against (1, √(3/4)) using their negative determinant.
fn algebraic_tangent_order_handles_distinct_generators_with_disjoint_enclosures() {
    let base = tangent_vector(&horizontal());
    let curve = rising();
    let first_source = tangent_vector_at(&curve, &sqrt_half_parameter());
    let second_source = tangent_vector_at(&curve, &sqrt_three_quarters_parameter());
    let first = BezierAlgebraicTangentVector2::new(
        first_source.represented_coordinates().unwrap().1.clone(),
        first_source.represented_coordinates().unwrap().0.clone(),
    )
    .unwrap();
    let second = BezierAlgebraicTangentVector2::new(
        second_source.represented_coordinates().unwrap().0.clone(),
        second_source.represented_coordinates().unwrap().1.clone(),
    )
    .unwrap();

    let evidence = decided(compare_algebraic_tangent_turn_from_base(
        &base,
        &first,
        &second,
        &policy(),
    ));

    assert_eq!(evidence.status, BezierAlgebraicTangentOrderStatus::Ordered);
    assert_eq!(
        evidence.ordering,
        Some(BezierTangentTurnOrdering2::SecondBeforeFirst)
    );
    let cross = evidence.first_second_cross.unwrap();
    assert!(cross.sign.unwrap().is_lt());
}

#[test]
/// Two identical upward candidates yield a directional tie with no traversal choice.
fn algebraic_tangent_order_evidence_same_direction_without_guessing() {
    let base = tangent_vector(&horizontal());
    let first = tangent_vector(&upward());
    let second = tangent_vector(&upward());

    let evidence = decided(compare_algebraic_tangent_turn_from_base(
        &base,
        &first,
        &second,
        &policy(),
    ));

    assert_eq!(
        evidence.status,
        BezierAlgebraicTangentOrderStatus::SameDirection
    );
    assert!(evidence.ordering.is_none());
}

#[test]
/// A constant quadratic has no outgoing direction at the selected parameter.
fn algebraic_tangent_order_rejects_zero_tangent() {
    let base = tangent_vector(&horizontal());
    let zero = tangent_vector(&QuadraticBezier2::new(pi(0, 0), pi(0, 0), pi(0, 0)));
    let second = tangent_vector(&upward());

    let evidence = decided(compare_algebraic_tangent_turn_from_base(
        &base,
        &zero,
        &second,
        &policy(),
    ));

    assert_eq!(
        evidence.status,
        BezierAlgebraicTangentOrderStatus::ZeroTangent
    );
    assert!(evidence.ordering.is_none());
}

#[test]
/// Opposite normal acceleration signs order two jets with a common horizontal tangent.
fn algebraic_same_tangent_order_uses_second_derivative_side_witness() {
    let tangent = tangent_vector(&horizontal());
    let upward_second = BezierAlgebraicTangentVector2::new(
        tangent.represented_coordinates().unwrap().0.clone(),
        tangent_vector(&upward())
            .represented_coordinates()
            .unwrap()
            .1
            .clone(),
    )
    .unwrap();
    let downward_second = BezierAlgebraicTangentVector2::new(
        tangent.represented_coordinates().unwrap().0.clone(),
        tangent_vector(&downward())
            .represented_coordinates()
            .unwrap()
            .1
            .clone(),
    )
    .unwrap();

    let evidence = decided(compare_algebraic_same_tangent_second_order(
        &tangent,
        &upward_second,
        &tangent,
        &downward_second,
        &policy(),
    ));

    assert_eq!(
        evidence.status,
        BezierAlgebraicSameTangentOrderStatus::Ordered
    );
    assert_eq!(
        evidence.ordering,
        Some(BezierTangentTurnOrdering2::FirstBeforeSecond)
    );
    assert!(evidence.first_side_witness.unwrap().sign.unwrap().is_gt());
    assert!(evidence.second_side_witness.unwrap().sign.unwrap().is_lt());
}

#[test]
/// Compare y = x² and y = −x² at their shared vertex and require both signed side witnesses.
fn rational_algebraic_same_tangent_order_uses_second_derivative_side_witness() {
    let upward = parabola_with_midpoint_vertex(1);
    let downward = parabola_with_midpoint_vertex(-1);
    let (upward_tangent, upward_second) = rational_midpoint_derivatives(&upward);
    let (downward_tangent, downward_second) = rational_midpoint_derivatives(&downward);

    let evidence = decided(compare_algebraic_same_tangent_second_order(
        &upward_tangent,
        &upward_second,
        &downward_tangent,
        &downward_second,
        &policy(),
    ));

    assert_eq!(
        evidence.status,
        BezierAlgebraicSameTangentOrderStatus::Ordered
    );
    assert_eq!(
        evidence.ordering,
        Some(BezierTangentTurnOrdering2::FirstBeforeSecond)
    );
    assert!(evidence.first_side_witness.unwrap().sign.unwrap().is_gt());
    assert!(evidence.second_side_witness.unwrap().sign.unwrap().is_lt());
}

#[test]
/// Identical tangent and acceleration witnesses leave the second-order comparison tied.
fn algebraic_same_tangent_order_rejects_equal_second_order_evidence() {
    let tangent = tangent_vector(&horizontal());
    let upward_second = BezierAlgebraicTangentVector2::new(
        tangent.represented_coordinates().unwrap().0.clone(),
        tangent_vector(&upward())
            .represented_coordinates()
            .unwrap()
            .1
            .clone(),
    )
    .unwrap();

    let evidence = decided(compare_algebraic_same_tangent_second_order(
        &tangent,
        &upward_second,
        &tangent,
        &upward_second,
        &policy(),
    ));

    assert_eq!(
        evidence.status,
        BezierAlgebraicSameTangentOrderStatus::SameDirection
    );
    assert!(evidence.ordering.is_none());
}

#[test]
/// Check that zero second derivatives tie, then use opposite signed jerks to order the branches.
fn algebraic_same_tangent_order_uses_third_derivative_after_zero_curvature() {
    let tangent = tangent_vector(&horizontal());
    let zero_second = BezierAlgebraicTangentVector2::new(
        tangent_vector(&upward())
            .represented_coordinates()
            .unwrap()
            .0
            .clone(),
        tangent_vector(&upward())
            .represented_coordinates()
            .unwrap()
            .0
            .clone(),
    )
    .unwrap();
    let upward_third = BezierAlgebraicTangentVector2::new(
        tangent_vector(&upward())
            .represented_coordinates()
            .unwrap()
            .0
            .clone(),
        tangent_vector(&upward())
            .represented_coordinates()
            .unwrap()
            .1
            .clone(),
    )
    .unwrap();
    let downward_third = BezierAlgebraicTangentVector2::new(
        tangent_vector(&downward())
            .represented_coordinates()
            .unwrap()
            .0
            .clone(),
        tangent_vector(&downward())
            .represented_coordinates()
            .unwrap()
            .1
            .clone(),
    )
    .unwrap();

    let second_evidence = decided(compare_algebraic_same_tangent_second_order(
        &tangent,
        &zero_second,
        &tangent,
        &zero_second,
        &policy(),
    ));
    assert_eq!(
        second_evidence.status,
        BezierAlgebraicSameTangentOrderStatus::SameDirection
    );

    let third_evidence = decided(compare_algebraic_same_tangent_third_order(
        &tangent,
        &upward_third,
        &tangent,
        &downward_third,
        &policy(),
    ));

    assert_eq!(
        third_evidence.status,
        BezierAlgebraicSameTangentOrderStatus::Ordered
    );
    assert_eq!(
        third_evidence.ordering,
        Some(BezierTangentTurnOrdering2::FirstBeforeSecond)
    );
    assert!(
        third_evidence
            .first_side_witness
            .unwrap()
            .sign
            .unwrap()
            .is_gt()
    );
    assert!(
        third_evidence
            .second_side_witness
            .unwrap()
            .sign
            .unwrap()
            .is_lt()
    );
}

#[test]
/// Vary both positive parameter speeds on cubic graphs and compare against the order of their
/// coefficients.
fn algebraic_third_order_comparison_is_invariant_under_parameter_speed() {
    let vector = |x: i32, y: i32| {
        BezierAlgebraicTangentVector2::new(
            hypersolve::AlgebraicRootRepresentation::from_exact_value(&r(x)).unwrap(),
            hypersolve::AlgebraicRootRepresentation::from_exact_value(&r(y)).unwrap(),
        )
        .unwrap()
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for first_speed in [1_i32, 2, 3] {
            for second_speed in [1_i32, 2, 3] {
                // C(u)=(s*u,k*(s*u)^3) always has graph y=k*x^3.
                // At x>0, the smaller positive k is encountered first in
                // counter-clockwise order, regardless of either speed.
                for (first_k, second_k, expected) in [
                    (1, 1, None),
                    (1, 2, Some(BezierTangentTurnOrdering2::FirstBeforeSecond)),
                    (2, 1, Some(BezierTangentTurnOrdering2::SecondBeforeFirst)),
                ] {
                    let evidence = decided(compare_algebraic_same_tangent_third_order(
                        &vector(first_speed, 0),
                        &vector(0, 6 * first_k * first_speed.pow(3)),
                        &vector(second_speed, 0),
                        &vector(0, 6 * second_k * second_speed.pow(3)),
                        &policy,
                    ));
                    assert_eq!(evidence.ordering, expected);
                    assert_eq!(
                        evidence.status,
                        if expected.is_some() {
                            BezierAlgebraicSameTangentOrderStatus::Ordered
                        } else {
                            BezierAlgebraicSameTangentOrderStatus::SameDirection
                        }
                    );
                }
            }
        }
    }
}

#[test]
/// Reflect and swap second- and third-order jets. Check both the angular order and the first
/// side witness.
fn algebraic_same_side_derivative_orders_reverse_under_reflection() {
    let vector = |x: i32, y: i32| {
        BezierAlgebraicTangentVector2::new(
            hypersolve::AlgebraicRootRepresentation::from_exact_value(&r(x)).unwrap(),
            hypersolve::AlgebraicRootRepresentation::from_exact_value(&r(y)).unwrap(),
        )
        .unwrap()
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for order in [2, 3] {
            for sign in [1, -1] {
                for swap in [false, true] {
                    let (first_k, second_k) = if swap { (2, 1) } else { (1, 2) };
                    let factor = if order == 2 { 2 } else { 6 };
                    let tangent = vector(1, 0);
                    let first = vector(0, sign * factor * first_k);
                    let second = vector(0, sign * factor * second_k);
                    // Reflection reverses the orientation of the exact rays
                    // (x,k*x^order) at any common positive x.
                    let evidence = decided(if order == 2 {
                        compare_algebraic_same_tangent_second_order(
                            &tangent, &first, &tangent, &second, &policy,
                        )
                    } else {
                        compare_algebraic_same_tangent_third_order(
                            &tangent, &first, &tangent, &second, &policy,
                        )
                    });
                    assert_eq!(
                        evidence.status,
                        BezierAlgebraicSameTangentOrderStatus::Ordered
                    );
                    assert_eq!(
                        evidence.ordering,
                        Some(if (sign == 1) != swap {
                            BezierTangentTurnOrdering2::FirstBeforeSecond
                        } else {
                            BezierTangentTurnOrdering2::SecondBeforeFirst
                        })
                    );
                    assert_eq!(
                        evidence.first_side_witness.unwrap().sign,
                        Some(if sign == 1 {
                            std::cmp::Ordering::Greater
                        } else {
                            std::cmp::Ordering::Less
                        }),
                    );
                }
            }
        }
    }
}
