//! Selected polynomial points retain incidence in their original source chart.

use hypercurve::{
    Curve2, CurveParameter2, CurvePoint2, CurvePointLocations2, Point2, PolynomialCurveSet2,
    QuadraticBezier2, Real,
};
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
};
use hypersolve::{AlgebraicFiberRootIsolationConfig, BivariatePolynomial};
use std::cmp::Ordering;

/// Build a bivariate power basis with rows indexed by x degree and entries by y degree.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(Real::from).collect())
            .collect(),
    )
}

/// Decompose the fixture on the closed box [-1, 1] × [-2, 2] and retain its selected
/// branches.
fn curves(equation: BivariatePolynomial) -> PolynomialCurveSet2 {
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: [(-2).into(), 2.into()],
        },
        BivariateTopologyConfig::default(),
    )
    .unwrap();
    PolynomialCurveSet2::from_topology(topology, AlgebraicFiberRootIsolationConfig::default())
        .unwrap()
}

/// Construct an exact rational coordinate from fixture integers with nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Require one preimage on span zero, compare its source parameter exactly and evaluate it
/// back to the query point.
fn located(curve: &Curve2, point: &CurvePoint2, expected: &CurveParameter2) -> CurveParameter2 {
    let CurvePointLocations2::Locations(locations) = curve.point_locations(point).unwrap() else {
        panic!("an injective graph has a single preimage");
    };
    assert_eq!(locations.len(), 1);
    assert_eq!(locations[0].span_index(), 0);
    let parameter = locations[0].parameter().unwrap();
    assert_eq!(parameter.compare(expected).unwrap(), Ordering::Equal);
    assert!(
        curve
            .point_at(&parameter)
            .unwrap()
            .coincides_with(point)
            .unwrap()
    );
    parameter
}

/// Require an empty finite preimage for a point excluded by the equation, branch or trim.
fn absent(curve: &Curve2, point: &CurvePoint2) {
    let CurvePointLocations2::Locations(locations) = curve.point_locations(point).unwrap() else {
        panic!("an off-curve point has no preimage");
    };
    assert!(locations.is_empty());
}

/// Recover x = 0 from a quintic fiber through traversal reversal and point-definition
/// replay.
#[test]
fn polynomial_locations_consume_selected_fiber_output() {
    let set = curves(polynomial(&[&[5, 5, 0, 0, 0, 1], &[-1]]));
    assert_eq!(set.curves().len(), 1);
    let curve = &set.curves()[0];
    let x = CurveParameter2::from(Real::zero());
    let point = curve.point_at(&x).unwrap();
    assert!(point.coordinates().is_none());
    located(curve, &point, &x);
    located(&curve.reversed().unwrap(), &point, &x);
    let replay = point.definition().unwrap().into_point().unwrap();
    located(curve, &replay, &x);
}

/// Check exact parabola incidence, both included trim endpoints and points excluded by the
/// chart or trim.
#[test]
fn polynomial_locations_check_native_points_and_closed_trims() {
    let set = curves(polynomial(&[&[0, 1], &[], &[-1]]));
    assert_eq!(set.curves().len(), 1);
    let curve = &set.curves()[0];
    located(
        curve,
        &Point2::new(q(1, 2), q(1, 4)).into(),
        &q(1, 2).into(),
    );
    absent(curve, &Point2::from_values(0, 1).into());
    absent(curve, &Point2::from_values(2, 4).into());
    let trim = curve
        .restrict_source(
            hypercurve::CurveParameterRange2::try_new(q(-1, 2).into(), q(1, 2).into()).unwrap(),
        )
        .unwrap();
    for x in [q(-1, 2), q(1, 2)] {
        located(&trim, &Point2::new(x.clone(), &x * &x).into(), &x.into());
    }
    absent(&trim, &Point2::from_values(1, 1).into());
}

/// Locate a quadratic’s selected intersection point on its quintic counterpart before and
/// after replay.
#[test]
fn polynomial_locations_consume_generated_rational_contact() {
    // C(t)=(t^2,-t), with t^5+t^2+5t-5=0 selecting the only contact.
    let set = curves(polynomial(&[&[5, 5, 0, 0, 0, 1], &[-1]]));
    let curve = &set.curves()[0];
    let rational = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::new(0.into(), q(-1, 2)),
        Point2::from_values(1, -1),
    ))
    .unwrap();
    let result = curve.intersect_curve(&rational).unwrap();
    assert_eq!(result.contacts().len(), 1);
    let contact = &result.contacts()[0];
    let x = contact.first().parameter().unwrap();
    let point = rational
        .point_at(&contact.second().parameter().unwrap())
        .unwrap();
    assert!(point.coordinates().is_none());
    located(curve, &point, &x);
    let replay = point.definition().unwrap().into_point().unwrap();
    located(curve, &replay, &x);
}

/// Evaluate (t², −t) at the unique unit-interval root of t⁵ + t² + 5t − 5.
fn generic_point() -> CurvePoint2 {
    let roots = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [-5, 5, 1, 0, 0, 1].into_iter().map(Real::from).collect(),
    )
    .unwrap()
    .isolate_unit_interval_roots()
    .unwrap();
    assert_eq!(roots.len(), 1);
    Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::new(0.into(), q(-1, 2)),
        Point2::from_values(1, -1),
    ))
    .unwrap()
    .point_at(&roots[0].clone().into())
    .unwrap()
}

/// Distinguish opposite square-root branches, their shared origin and exact displacements
/// of ±2⁻⁸⁰ from a parabola.
#[test]
fn polynomial_locations_distinguish_ordered_branches_and_nearby_points() {
    let set = curves(polynomial(&[&[0, 0, 1], &[-1]]));
    assert_eq!(set.curves().len(), 2);
    let x = CurveParameter2::from(q(1, 2));
    for index in 0..2 {
        let point = set.curves()[index].point_at(&x).unwrap();
        located(&set.curves()[index], &point, &x);
        absent(&set.curves()[1 - index], &point);
        located(
            &set.curves()[index],
            &Point2::from_values(0, 0).into(),
            &Real::zero().into(),
        );
    }
    let parabola = curves(polynomial(&[&[0, 1], &[], &[-1]]));
    let small = q(1, 1 << 20);
    let small = &small * &small;
    let small = &small * &small;
    for y in [small.clone(), -small] {
        absent(&parabola.curves()[0], &Point2::new(0.into(), y).into());
    }
}

/// Reuse a selected abscissa as a closed trim, then locate a vertical cut on both resulting
/// pieces.
#[test]
fn polynomial_locations_keep_selected_boundaries_for_later_operations() {
    let point = generic_point();
    let x = point
        .affine_form(1.into(), 0.into(), 0.into())
        .parameter()
        .unwrap();
    assert!(x.as_bezier_parameter().is_none());
    let set = curves(polynomial(&[&[5, 5, 0, 0, 0, 1], &[-1]]));
    let curve = &set.curves()[0];
    let trim = curve
        .restrict_source(
            hypercurve::CurveParameterRange2::try_new(x.clone(), q(3, 4).into()).unwrap(),
        )
        .unwrap();
    for piece in [trim.clone(), trim.reversed().unwrap()] {
        assert_eq!(located(&piece, &point, &x), x);
        absent(&piece, &curve.point_at(&q(1, 4).into()).unwrap());
        let cut = Curve2::try_from(
            hypercurve::LineSeg2::try_new(
                Point2::new(q(2, 3), (-2).into()),
                Point2::new(q(2, 3), 2.into()),
            )
            .unwrap(),
        )
        .unwrap();
        let topology = piece.intersection_topology(&cut).unwrap();
        assert_eq!(topology.first().len(), 2);
        let contact = piece.intersect_curve(&cut).unwrap();
        assert_eq!(contact.contacts().len(), 1);
        for part in topology.first() {
            located(part, contact.contacts()[0].point(), &q(2, 3).into());
        }
    }
}

/// Check that the point annihilates an independent equation by evaluating it with unit
/// denominator.
fn on(point: &CurvePoint2, equation: BivariatePolynomial) {
    assert_eq!(
        point
            .rational_form(equation, polynomial(&[&[1]]))
            .unwrap()
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Equal,
    );
}

/// Locate transformed points in the original chart after rotation and translation,
/// reflection or scaling by √2.
#[test]
fn polynomial_locations_transport_rational_and_algebraic_similarities() {
    let point = generic_point();
    let x = point
        .affine_form(1.into(), 0.into(), 0.into())
        .parameter()
        .unwrap();
    let set = curves(polynomial(&[&[5, 5, 0, 0, 0, 1], &[-1]]));
    let scale = Real::from(2).sqrt().unwrap();
    let cases = [
        (
            hypercurve::Similarity2::try_from_real_affine(
                0.into(),
                (-1).into(),
                1.into(),
                0.into(),
                3.into(),
                4.into(),
            )
            .unwrap(),
            polynomial(&[&[267, -1], &[-410], &[270], &[-90], &[15], &[-1]]),
        ),
        (
            hypercurve::Similarity2::try_from_real_affine(
                (-1).into(),
                0.into(),
                0.into(),
                1.into(),
                0.into(),
                0.into(),
            )
            .unwrap(),
            polynomial(&[&[5, 5, 0, 0, 0, 1], &[1]]),
        ),
        (
            hypercurve::Similarity2::try_from_real_affine(
                scale.clone(),
                0.into(),
                0.into(),
                scale.clone(),
                0.into(),
                0.into(),
            )
            .unwrap(),
            BivariatePolynomial::new(vec![
                vec![
                    Real::from(20) * scale,
                    20.into(),
                    0.into(),
                    0.into(),
                    0.into(),
                    1.into(),
                ],
                vec![(-4).into()],
            ]),
        ),
    ];
    for (transform, equation) in cases {
        let curve = set.curves()[0]
            .reversed()
            .unwrap()
            .transform_similarity(&transform)
            .unwrap();
        let query = hypercurve::CurvePointDefinition2::Similarity {
            source: point.clone(),
            transform,
        }
        .into_point()
        .unwrap();
        on(&query, equation);
        located(&curve, &query, &x);
        located(
            &curve,
            &query.definition().unwrap().into_point().unwrap(),
            &x,
        );
        absent(&curve, &point);
    }
}

/// Recover the origin on incident cusp and node branches in both traversal directions.
#[test]
fn polynomial_locations_preserve_singular_endpoint_incidence() {
    for equation in [
        polynomial(&[&[0, 0, 1], &[], &[], &[-1]]),
        polynomial(&[&[0, 0, 1], &[], &[-1], &[-1]]),
    ] {
        let set = curves(equation.clone());
        assert!(set.curves().len() >= 2);
        let origin = CurvePoint2::from(Point2::from_values(0, 0));
        on(&origin, equation);
        for curve in set.curves() {
            located(curve, &origin, &Real::zero().into());
            located(&curve.reversed().unwrap(), &origin, &Real::zero().into());
        }
    }
}

/// Deny counted work, then recover the selected preimage on retry and retain certified
/// policy replay.
#[test]
fn polynomial_locations_retry_after_counted_exhaustion() {
    let point = generic_point();
    let x = point
        .affine_form(1.into(), 0.into(), 0.into())
        .parameter()
        .unwrap();
    let set = curves(polynomial(&[&[5, 5, 0, 0, 0, 1], &[-1]]));
    let branch = &set.curves()[0];
    let denied = hypersolve::work_budget::with_budget(
        hypersolve::work_budget::WorkBudget::ZERO,
        || {
            assert!(
                matches!(branch.point_locations(&point), Err(hypercurve::ExactCurveError::Blocked(blocker)) if blocker.reason() == hypercurve::UncertaintyReason::BudgetExhausted)
            );
        },
    );
    let reached = denied.result.unwrap_err();
    assert_eq!((reached.limit(), reached.used()), (0, 0));
    assert!(reached.requested() > 0);
    let retry = hypersolve::work_budget::with_budget(
        hypersolve::work_budget::WorkBudget {
            refinements: 100_000,
            promotions: 100_000,
        },
        || located(branch, &point, &x),
    );
    assert_eq!(retry.result.unwrap().compare(&x).unwrap(), Ordering::Equal);
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || located(branch, &point, &x));
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        outcome.certified().unwrap();
    }
}

/// Swap a selected quintic ordinate into the target chart and reject a vertically shifted
/// graph.
#[test]
fn selected_ordinate_remains_an_abscissa_in_another_polynomial_chart() {
    // The root a of a^5+a=1/2 is not materialized. Swapping the coordinates
    // of its defining fiber (1/2,a) gives (a,1/2) on y=x^5+x.
    let source = curves(polynomial(&[&[0, 1, 0, 0, 0, 1], &[-1]]));
    let selected = source.curves()[0].point_at(&q(1, 2).into()).unwrap();
    let swap = hypercurve::Similarity2::try_from_real_affine(
        0.into(),
        1.into(),
        1.into(),
        0.into(),
        0.into(),
        0.into(),
    )
    .unwrap();
    let point = hypercurve::CurvePointDefinition2::Similarity {
        source: selected,
        transform: swap,
    }
    .into_point()
    .unwrap();
    let target = curves(polynomial(&[&[0, -1], &[1], &[], &[], &[], &[1]]));
    assert_eq!(target.curves().len(), 1);
    let expected = point
        .affine_form(1.into(), 0.into(), 0.into())
        .parameter()
        .unwrap();
    located(&target.curves()[0], &point, &expected);
    located(&target.curves()[0].reversed().unwrap(), &point, &expected);
    let replay = point.definition().unwrap().into_point().unwrap();
    located(&target.curves()[0], &replay, &expected);
    let wrong = curves(polynomial(&[&[1, -1], &[1], &[], &[], &[], &[1]]));
    for curve in wrong.curves() {
        absent(curve, &point);
    }
}

/// Invert an independently constructed point on a mapped parabola, reject it outside a trim
/// and recover a vertical image parameter from the second coordinate.
#[test]
fn nonlinear_images_locate_foreign_selected_points_in_the_original_chart() {
    let polynomial = |rows: Vec<Vec<i32>>| {
        BivariatePolynomial::new(
            rows.into_iter()
                .map(|r| r.into_iter().map(Real::from).collect())
                .collect(),
        )
    };
    let alpha = hypercurve::CurvePointDefinition2::PolynomialFiber {
        equation: polynomial(vec![vec![-1, 1, 0, 0, 0, 1]]),
        parameter: Real::zero().into(),
        root: hypersolve::IsolatedRootInterval {
            lower: 0.into(),
            upper: 1.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap();
    let expected = alpha
        .affine_form(0.into(), 1.into(), 0.into())
        .parameter()
        .unwrap();
    // Independent construction (0,a) -> (a+a²,a²), rather than a point whose
    // graph already contains the curve's (x,y)->(x+x²,y) map.
    let target = alpha
        .rational_image(&hypercurve::RationalMap2::new(
            [
                polynomial(vec![vec![0, 1, 1]]),
                polynomial(vec![vec![0, 0, 1]]),
            ],
            polynomial(vec![vec![1]]),
        ))
        .unwrap();
    let topology = decompose_bivariate_curve(
        &polynomial(vec![vec![0, 1], vec![0], vec![-1]]),
        &BivariateCurveDomain {
            first: [0.into(), 1.into()],
            second: [(-1).into(), 2.into()],
        },
        Default::default(),
    )
    .unwrap();
    let set = PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap();
    let image = set.curves()[0]
        .rational_image(&hypercurve::RationalMap2::new(
            [
                polynomial(vec![vec![0], vec![1], vec![1]]),
                polynomial(vec![vec![0, 1]]),
            ],
            polynomial(vec![vec![1]]),
        ))
        .unwrap();
    for curve in [image.clone(), image.reversed().unwrap()] {
        let hypercurve::CurvePointLocations2::Locations(locations) =
            curve.point_locations(&target).unwrap()
        else {
            panic!("finite inverse");
        };
        assert_eq!(locations.len(), 1);
        let parameter = locations[0].parameter().unwrap();
        assert_eq!(
            parameter.compare(&expected).unwrap(),
            std::cmp::Ordering::Equal
        );
        assert!(
            curve
                .point_at(&parameter)
                .unwrap()
                .coincides_with(&target)
                .unwrap()
        );
    }
    let short = image
        .subcurve(
            Real::zero().into(),
            (Real::one() / Real::from(4)).unwrap().into(),
        )
        .unwrap();
    let hypercurve::CurvePointLocations2::Locations(locations) =
        short.point_locations(&target).unwrap()
    else {
        panic!("finite inverse");
    };
    assert!(locations.is_empty());
    // The first coordinate level contains this entire vertical image. The
    // second level must supply the finite inverse, rather than returning a
    // false empty result from the zero first resultant.
    let vertical_source = curves(polynomial(vec![vec![0, 1]]));
    let vertical = vertical_source.curves()[0]
        .subcurve(Real::zero().into(), Real::one().into())
        .unwrap()
        .rational_image(&hypercurve::RationalMap2::new(
            [
                polynomial(vec![vec![0, 1]]),
                polynomial(vec![vec![0], vec![1], vec![1]]),
            ],
            polynomial(vec![vec![1]]),
        ))
        .unwrap();
    let vertical_target = alpha
        .rational_image(&hypercurve::RationalMap2::new(
            [polynomial(vec![vec![0]]), polynomial(vec![vec![0, 1, 1]])],
            polynomial(vec![vec![1]]),
        ))
        .unwrap();
    let CurvePointLocations2::Locations(locations) =
        vertical.point_locations(&vertical_target).unwrap()
    else {
        panic!("finite vertical inverse");
    };
    assert_eq!(locations.len(), 1);
    assert_eq!(
        locations[0]
            .parameter()
            .unwrap()
            .compare(&expected)
            .unwrap(),
        Ordering::Equal
    );
    assert!(
        vertical
            .point_at(&locations[0].parameter().unwrap())
            .unwrap()
            .coincides_with(&vertical_target)
            .unwrap()
    );
}
