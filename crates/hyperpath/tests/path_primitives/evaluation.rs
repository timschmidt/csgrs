//! Check exact Bézier values, derivatives and constructor limits on the unit interval.

use super::*;

/// A symmetric arch interpolates its endpoints and passes through (2, 2) at half time.
/// Check the squared chord and rational control facts separately.
#[test]
fn quadratic_bezier_evaluates_exact_rational_parameters() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));

    assert_eq!(curve.eval(BezierParameter::new(0, 1).unwrap()), p(0, 0));
    assert_eq!(curve.eval(BezierParameter::new(1, 1).unwrap()), p(4, 0));
    assert_eq!(curve.eval(BezierParameter::new(1, 2).unwrap()), p(2, 2));
    assert_eq!(curve.facts().chord_length_squared, r(16));
    assert!(curve.facts().control_exact.all_exact_rational);
    assert!(!curve.facts().known_degenerate);
}

/// For x = 4t and y = 8t(1 − t), the vertical derivative changes sign at the midpoint. The
/// horizontal derivative stays four.
#[test]
fn quadratic_bezier_evaluates_exact_hodograph() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));

    assert_eq!(
        curve.derivative(BezierParameter::new(0, 1).unwrap()),
        p(4, 8)
    );
    assert_eq!(
        curve.derivative(BezierParameter::new(1, 2).unwrap()),
        p(4, 0)
    );
    assert_eq!(
        curve.derivative(BezierParameter::new(1, 1).unwrap()),
        p(4, -8)
    );
    assert_eq!(
        curve.speed_squared(BezierParameter::new(1, 2).unwrap()),
        r(16)
    );
}

/// Coincident controls identify a constant curve. Distinguish a zero parameter denominator
/// from a fraction outside the closed unit interval.
#[test]
fn quadratic_bezier_rejects_invalid_parameters_and_detects_degenerate_curve() {
    let curve = QuadraticBezier::new(p(1, 1), p(1, 1), p(1, 1));

    assert!(curve.facts().known_degenerate);
    assert_eq!(
        BezierParameter::new(1, 0).unwrap_err(),
        BezierParameterError::ZeroDenominator
    );
    assert_eq!(
        BezierParameter::new(-1, 2).unwrap_err(),
        BezierParameterError::OutOfRange
    );
    assert_eq!(
        BezierParameter::new(3, 2).unwrap_err(),
        BezierParameterError::OutOfRange
    );
}

/// Weight two retains the two endpoints and lifts the midpoint ordinate from two to 8/3
/// without changing the chord.
#[test]
fn rational_quadratic_bezier_evaluates_exact_conic_parameters() {
    let curve = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(2)).unwrap();

    assert_eq!(
        curve.eval(BezierParameter::new(0, 1).unwrap()).unwrap(),
        p(0, 0)
    );
    assert_eq!(
        curve.eval(BezierParameter::new(1, 1).unwrap()).unwrap(),
        p(4, 0)
    );
    assert_eq!(
        curve.eval(BezierParameter::new(1, 2).unwrap()).unwrap(),
        Point2::new(r(2), Real::new(Rational::fraction(8, 3).unwrap()))
    );
    assert_eq!(curve.facts().chord_length_squared, r(16));
    assert!(curve.facts().exact.all_exact_rational);
}

/// The rational quotient rule doubles both endpoint derivatives at weight two. At the
/// middle it gives horizontal speed 8/3.
#[test]
fn rational_quadratic_bezier_evaluates_exact_hodograph() {
    let curve = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(2)).unwrap();

    assert_eq!(
        curve
            .derivative(BezierParameter::new(0, 1).unwrap())
            .unwrap(),
        p(8, 16)
    );
    assert_eq!(
        curve
            .derivative(BezierParameter::new(1, 2).unwrap())
            .unwrap(),
        Point2::new(Real::new(Rational::fraction(8, 3).unwrap()), Real::zero())
    );
    assert_eq!(
        curve
            .derivative(BezierParameter::new(1, 1).unwrap())
            .unwrap(),
        p(8, -16)
    );
    assert_eq!(
        curve
            .speed_squared(BezierParameter::new(1, 2).unwrap())
            .unwrap(),
        Real::new(Rational::fraction(64, 9).unwrap())
    );
}

/// Reject a negative middle weight at construction under the strict policy.
#[test]
fn rational_quadratic_bezier_rejects_negative_weight() {
    let error = strict_new!(RationalQuadraticBezier; p(0, 0), p(1, 1), p(2, 0), r(-1))
        .expect_err("negative rational Bezier weight must be rejected");

    assert_eq!(error, RationalQuadraticBezierError::NegativeWeight);
}

/// Symmetric ordinates and evenly spaced abscissas give (9/2, 9/2) at the midpoint. Check
/// the endpoints and squared chord independently.
#[test]
fn cubic_bezier_evaluates_exact_rational_parameters() {
    let curve = CubicBezier::new(p(0, 0), p(3, 6), p(6, 6), p(9, 0));

    assert_eq!(curve.eval(BezierParameter::new(0, 1).unwrap()), p(0, 0));
    assert_eq!(curve.eval(BezierParameter::new(1, 1).unwrap()), p(9, 0));
    assert_eq!(
        curve.eval(BezierParameter::new(1, 2).unwrap()),
        Point2::new(
            Real::new(Rational::fraction(9, 2).unwrap()),
            Real::new(Rational::fraction(9, 2).unwrap())
        )
    );
    assert_eq!(curve.facts().chord_length_squared, r(81));
    assert!(curve.facts().control_exact.all_exact_rational);
    assert!(!curve.facts().known_degenerate);
}

/// Three times each outer control difference gives the endpoint derivative. The horizontal
/// midpoint derivative has squared length 81.
#[test]
fn cubic_bezier_evaluates_exact_hodograph() {
    let curve = CubicBezier::new(p(0, 0), p(3, 6), p(6, 6), p(9, 0));

    assert_eq!(
        curve.derivative(BezierParameter::new(0, 1).unwrap()),
        p(9, 18)
    );
    assert_eq!(
        curve.derivative(BezierParameter::new(1, 2).unwrap()),
        p(9, 0)
    );
    assert_eq!(
        curve.derivative(BezierParameter::new(1, 1).unwrap()),
        p(9, -18)
    );
    assert_eq!(
        curve.speed_squared(BezierParameter::new(1, 2).unwrap()),
        r(81)
    );
}

/// Four coincident controls make the cubic constant across the whole parameter domain.
#[test]
fn cubic_bezier_detects_degenerate_curve() {
    let curve = CubicBezier::new(p(1, 1), p(1, 1), p(1, 1), p(1, 1));

    assert!(curve.facts().known_degenerate);
}

/// Uniform horizontal control spacing reproduces linear motion. Check the degree, midpoint
/// and derivative on both supported higher degrees.
#[test]
fn higher_order_bezier_evaluates_quartic_and_quintic_exactly() {
    let quartic = HigherOrderBezier::quartic(p(0, 0), p(4, 0), p(8, 0), p(12, 0), p(16, 0));
    assert_eq!(quartic.facts().degree, 4);
    assert_eq!(quartic.eval(BezierParameter::new(1, 2).unwrap()), p(8, 0));
    assert_eq!(
        quartic.derivative(BezierParameter::new(1, 2).unwrap()),
        p(16, 0)
    );
    assert_eq!(
        quartic.speed_squared(BezierParameter::new(1, 2).unwrap()),
        r(256)
    );

    let quintic = HigherOrderBezier::quintic(p(0, 0), p(2, 0), p(4, 0), p(6, 0), p(8, 0), p(10, 0));
    assert_eq!(quintic.facts().degree, 5);
    assert_eq!(quintic.eval(BezierParameter::new(1, 2).unwrap()), p(5, 0));
    assert_eq!(
        quintic.derivative(BezierParameter::new(1, 2).unwrap()),
        p(10, 0)
    );
}

/// Reject quadratic control count in the higher-order carrier. A constant quartic still
/// has a complete set of exact rational control facts.
#[test]
fn higher_order_bezier_rejects_unsupported_degrees_and_detects_degenerate_curve() {
    assert_eq!(
        HigherOrderBezier::new(vec![p(0, 0), p(1, 1), p(2, 0)]).unwrap_err(),
        HigherOrderBezierError::UnsupportedDegree
    );
    let degenerate = HigherOrderBezier::quartic(p(1, 1), p(1, 1), p(1, 1), p(1, 1), p(1, 1));
    assert!(degenerate.facts().known_degenerate);
    assert!(degenerate.facts().control_exact.all_exact_rational);
}

/// The outer Bernstein basis functions give ((1 − t)ⁿ, tⁿ) when all
/// interior controls vanish. At one third, unequal coordinates expose
/// traversal errors that a midpoint or a straight span could hide.
#[test]
fn higher_order_bezier_retains_curvature_and_traversal() {
    let t = BezierParameter::new(1, 3).unwrap();
    for (degree, point, velocity) in [
        (4, pq(16, 81, 1, 81), pq(-32, 27, 4, 27)),
        (5, pq(32, 243, 1, 243), pq(-80, 81, 5, 81)),
    ] {
        let mut controls = vec![p(0, 0); degree + 1];
        controls[0] = p(1, 0);
        controls[degree] = p(0, 1);
        let curve = HigherOrderBezier::new(controls).unwrap();
        assert_eq!(curve.eval(t), point);
        assert_eq!(curve.derivative(t), velocity);
        let reversed =
            HigherOrderBezier::new(curve.control_points().iter().rev().cloned().collect()).unwrap();
        let back = BezierParameter::new(2, 3).unwrap();
        assert_eq!(reversed.eval(back), point);
        assert_eq!(
            reversed.derivative(back),
            Point2::new(-velocity.x, -velocity.y)
        );
    }
}
