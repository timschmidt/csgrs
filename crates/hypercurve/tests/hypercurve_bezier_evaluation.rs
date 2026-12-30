//! Public polynomial evaluation and exact-scalar subdivision witnesses.

/// Scopes geometry operations to the specified predicate policy.
mod support;
use hypercurve::{
    BezierFlatteningOptions, CubicBezier2, Curve2, Point2, PredicatePolicy, QuadraticBezier2,
    RationalBezier2, Real,
};
use proptest::prelude::*;

/// Embeds an integer as an exact scalar.
fn r(value: i32) -> Real {
    value.into()
}

/// Constructs a rational fixture with nonzero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (r(numerator) / r(denominator)).expect("nonzero denominator")
}

/// Builds an integer control point.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Independent evaluation by two levels of affine interpolation.
fn quadratic_de_casteljau(curve: &QuadraticBezier2, parameter: Real) -> Point2 {
    let left = curve.start().lerp(curve.control(), parameter.clone());
    let right = curve.control().lerp(curve.end(), parameter.clone());
    left.lerp(&right, parameter)
}

/// Independent cubic evaluation by three levels of affine interpolation.
fn cubic_de_casteljau(curve: &CubicBezier2, parameter: Real) -> Point2 {
    let first = curve.start().lerp(curve.control1(), parameter.clone());
    let second = curve.control1().lerp(curve.control2(), parameter.clone());
    let third = curve.control2().lerp(curve.end(), parameter.clone());
    let left = first.lerp(&second, parameter.clone());
    let right = second.lerp(&third, parameter.clone());
    left.lerp(&right, parameter)
}

/// Evaluates the four Bernstein weights directly, retaining symbolic controls.
fn cubic_bernstein(curve: &CubicBezier2, parameter: Real) -> Point2 {
    let one_minus_t = Real::one() - &parameter;
    let one_minus_t_squared = &one_minus_t * &one_minus_t;
    let parameter_squared = &parameter * &parameter;
    let start_weight = &one_minus_t_squared * &one_minus_t;
    let control1_weight = (&one_minus_t_squared * &parameter) * Real::from(3);
    let control2_weight = (&one_minus_t * &parameter_squared) * Real::from(3);
    let end_weight = &parameter_squared * &parameter;
    Point2::new(
        curve.start().x() * &start_weight
            + curve.control1().x() * &control1_weight
            + curve.control2().x() * &control2_weight
            + curve.end().x() * &end_weight,
        curve.start().y() * &start_weight
            + curve.control1().y() * &control1_weight
            + curve.control2().y() * &control2_weight
            + curve.end().y() * &end_weight,
    )
}

#[test]
/// Checks rational and radical parameters, extrapolation and algebraic controls.
fn optimized_polynomial_evaluation_matches_de_casteljau_exactly() {
    let quadratic = QuadraticBezier2::new(p(-3, 2), p(5, 11), p(13, -7));
    let cubic = CubicBezier2::new(p(-3, 2), p(2, 13), p(9, -8), p(15, 4));
    let sqrt_two = r(2).sqrt().expect("positive radicand");
    let symbolic_cubic = CubicBezier2::new(
        Point2::new(sqrt_two.clone(), r(2)),
        Point2::new(r(2), sqrt_two.clone()),
        Point2::new(-sqrt_two.clone(), r(5)),
        Point2::new(r(7), -sqrt_two),
    );
    let root_half = (r(2).sqrt().expect("positive radicand") / r(2)).expect("nonzero denominator");
    let parameters = [
        r(-2),
        q(-1, 2),
        r(0),
        q(1, 4),
        q(1, 2),
        q(3, 4),
        r(1),
        q(3, 2),
        root_half,
    ];

    for parameter in parameters {
        assert_eq!(
            quadratic.point_at(parameter.clone()).unwrap(),
            quadratic_de_casteljau(&quadratic, parameter.clone())
        );
        assert_eq!(
            cubic.point_at(parameter.clone()).unwrap(),
            cubic_de_casteljau(&cubic, parameter.clone())
        );
        let symbolic_expected = if parameter.exact_rational_ref().is_some() {
            cubic_bernstein(&symbolic_cubic, parameter.clone())
        } else {
            cubic_de_casteljau(&symbolic_cubic, parameter.clone())
        };
        assert_eq!(
            symbolic_cubic.point_at(parameter).unwrap(),
            symbolic_expected
        );
    }
}

#[test]
/// Checks ordered endpoints, subdivision and rational output for a weighted cubic and a clamped quadratic spline.
fn certified_exact_scalar_segmentation_covers_rational_bezier_and_nurbs() {
    let policy = PredicatePolicy::STRICT;
    let options =
        crate::support::under_value(&policy, || BezierFlatteningOptions::try_new(q(1, 64), 16))
            .unwrap();
    let rational = Curve2::try_from(
        RationalBezier2::try_new(
            vec![p(0, 0), p(1, 3), p(3, -2), p(5, 0)],
            vec![r(1), r(2), r(3), r(1)],
        )
        .unwrap(),
    )
    .unwrap();
    let nurbs = crate::support::under(&policy, || {
        Curve2::try_nurbs(
            2,
            vec![p(0, 0), p(2, 4), p(4, 0)],
            vec![r(1), r(2), r(1)],
            vec![r(0), r(0), r(0), r(1), r(1), r(1)],
        )
    })
    .unwrap()
    .into_value();

    for curve in [rational, nurbs] {
        let segmented = crate::support::under(&policy, || curve.segment_certified(&options))
            .unwrap()
            .into_value();
        assert_eq!(segmented.points().first(), curve.start().coordinates());
        assert_eq!(segmented.points().last(), curve.end().coordinates());
        assert!(segmented.certificate().segment_count() > 1);
        assert!(
            segmented
                .points()
                .iter()
                .all(|point| point.x().exact_rational_ref().is_some()
                    && point.y().exact_rational_ref().is_some())
        );
    }
}

/// A reached depth cap on a supported arch must allow a deeper exact retry.
#[test]
fn flatten_depth_exhaustion_preserves_the_quadratic_for_retry() {
    let arch = QuadraticBezier2::new(p(0, 0), p(8, 16), p(16, 0));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let flatten = |depth| {
            crate::support::under(&policy, || {
                let options = BezierFlatteningOptions::try_new(q(1, 8), depth)?;
                arch.flatten_certified(&options)
            })
        };
        let denied = flatten(1).unwrap_err();
        assert!(matches!(denied, hypercurve::ExactCurveError::Blocked(b)
            if b.reason() == hypercurve::UncertaintyReason::BudgetExhausted
                && b.operation() == hypercurve::CurveOperation2::Subdivision));
        let polyline = flatten(4).unwrap().into_value();
        assert_eq!(polyline.certificate().max_depth(), 4);
        assert_eq!(
            polyline.certificate().segment_count(),
            polyline.points().len() - 1
        );
        assert_eq!(polyline.points().first(), Some(&p(0, 0)));
        assert!(polyline.points().contains(&p(8, 8)));
        assert_eq!(polyline.points().last(), Some(&p(16, 0)));
    }
}

/// Recover both intersections of the old quarter-parameter fixtures, including
/// the second, irrational parameter. The common x = ax + 6wt forces equal
/// parameters. The signed height differences, up to positive factors, are
/// (4t−1)(9t²+19t−12) and (4t−1)(2t²+2t−1), respectively.
fn check_quarter_contacts(ax: i32, ay: i32, w: i32, h: i32) {
    use support::IntoCertified;
    let point = |x, y| p(ax + w * x, ay + h * y);
    let other = |start, end| {
        Curve2::try_from(CubicBezier2::new(
            point(0, start),
            point(2, 0),
            point(4, 0),
            point(6, end),
        ))
        .unwrap()
    };
    let quadratic = QuadraticBezier2::new(point(0, 0), point(3, 62), point(6, 0));
    let cubic = CubicBezier2::new(point(0, 0), point(2, 4), point(4, 4), point(6, 0));
    for (a, b, height, root) in [
        (
            Curve2::try_from(quadratic).unwrap(),
            other(48, 192),
            124,
            ((r(793).sqrt().unwrap() - r(19)) / r(18)).unwrap(),
        ),
        (
            Curve2::try_from(cubic).unwrap(),
            other(4, 36),
            12,
            ((r(3).sqrt().unwrap() - r(1)) / r(2)).unwrap(),
        ),
    ] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for (first, second) in [(&a, &b), (&b, &a)] {
                let topology = support::under(&policy, || first.intersection_topology(second))
                    .unwrap()
                    .into_certified();
                let result = topology.result();
                assert!(result.is_complete());
                assert!(result.overlaps().is_empty());
                assert_eq!(result.contacts().len(), 2);
                assert_eq!((topology.first().len(), topology.second().len()), (3, 3));
                for t in [q(1, 4), root.clone()] {
                    let expected = Point2::new(
                        r(ax) + r(6 * w) * &t,
                        r(ay) + r(height * h) * &t * (r(1) - &t),
                    )
                    .into();
                    let hits = result
                        .contacts()
                        .iter()
                        .filter(|hit| {
                            support::under(&policy, || hit.point().coincides_with(&expected))
                                .unwrap()
                                .into_certified()
                        })
                        .count();
                    assert_eq!(hits, 1);
                }
            }
        }
    }
}

/// These are the two minimized control grids in `hypercurve_bezier.proptest-regressions`.
#[test]
fn saved_quarter_contact_grids() {
    check_quarter_contacts(0, 0, 1, 1);
    check_quarter_contacts(-9, 1, 1, 6);
}

proptest! {
    // The original integration target shared this file across several properties.
    #![proptest_config(ProptestConfig {
        failure_persistence: Some(Box::new(proptest::test_runner::FileFailurePersistence::Direct(
            concat!(env!("CARGO_MANIFEST_DIR"), "/tests/hypercurve_bezier.proptest-regressions"),
        ))),
        ..ProptestConfig::with_cases(16)
    })]

    /// Preserve the original translation and scale domains when replaying the
    /// two quarter-contact families through the public topology operation.
    #[test]
    fn generated_quarter_contact_grids(
        ax in -16_i32..16,
        ay in -16_i32..16,
        width in 1_i32..16,
        height in 1_i32..16,
    ) {
        check_quarter_contacts(ax,ay,width,height);
    }
}
