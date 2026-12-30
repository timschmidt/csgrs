//! A probe with unresolved or zero tangent cross cannot omit a boundary event.
use hypercurve::{
    Curve2, CurveParameterRange2, CurvePath2, CurveRegion2, FillRule, LineSeg2, Point2,
    PolynomialCurveSet2, Real, RegionPointLocation,
};
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};

/// Form a rational coordinate with a nonzero integer denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Decompose the equation over x in [−1,1] and the specified closed y range.
/// Admit its selected branches with the default topology and isolation limits.
fn branches(equation: BivariatePolynomial, y: [i32; 2]) -> PolynomialCurveSet2 {
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: [y[0].into(), y[1].into()],
        },
        Default::default(),
    )
    .unwrap();
    PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap()
}

/// Close a selected graph with an oriented segment between distinct endpoints.
fn line(start: Point2, end: Point2) -> Curve2 {
    LineSeg2::try_new(start, end).unwrap().try_into().unwrap()
}

/// Traverse the two branches of y² = x over [0,1/4], joined by the line x = 1/4.
fn parabola_path() -> CurvePath2 {
    let source = branches(
        BivariatePolynomial::new(vec![vec![0.into(), 0.into(), 1.into()], vec![(-1).into()]]),
        [-2, 2],
    );
    assert_eq!(source.curves().len(), 2);
    let range = CurveParameterRange2::try_new(Real::zero().into(), q(1, 4).into()).unwrap();
    CurvePath2::try_new(vec![
        source.curves()[0].restrict_source(range.clone()).unwrap(),
        line(
            Point2::new(q(1, 4), q(-1, 2)),
            Point2::new(q(1, 4), q(1, 2)),
        ),
        source.curves()[1]
            .restrict_source(range)
            .unwrap()
            .reversed()
            .unwrap(),
    ])
    .unwrap()
}

/// Close the graph of y = x³ + 2x on [−1,1] against y = −3. The caller
/// chooses whether the vertical isolation bounds meet the graph endpoints.
fn cubic_path(y: [i32; 2]) -> CurvePath2 {
    // y - x^3 - 2x = 0, traversed from (-1,-3) to (1,3).
    let source = branches(
        BivariatePolynomial::new(vec![
            vec![0.into(), 1.into()],
            vec![(-2).into()],
            vec![],
            vec![(-1).into()],
        ]),
        y,
    );
    assert_eq!(source.curves().len(), 1);
    CurvePath2::try_new(vec![
        source.curves()[0].clone(),
        line(Point2::from_values(1, 3), Point2::from_values(1, -3)),
        line(Point2::from_values(1, -3), Point2::from_values(-1, -3)),
    ])
    .unwrap()
}

/// Check the witness independently under each traversal and fill rule.
fn check_locations(path: CurvePath2, cases: &[(Point2, RegionPointLocation)]) {
    for path in [path.clone(), path.reversed().unwrap()] {
        for fill in [FillRule::NonZero, FillRule::EvenOdd] {
            let region =
                CurveRegion2::try_from_boundary_paths(std::slice::from_ref(&path), fill).unwrap();
            for (point, expected) in cases {
                assert_eq!(
                    region.classify_point(&point.clone().into()).unwrap(),
                    *expected,
                    "{point:?} under {fill:?}"
                );
            }
        }
    }
}

/// Check the original interior witness and both sides of the selected sheet at y = 1/4.
#[test]
fn parabola_interior_survives_unresolved_probe_contact() {
    // Independently: (3/16)^2 = 9/256 < 1/8 < 1/4.
    let epsilon = Real::from(2).powi_i64(-80).unwrap();
    check_locations(
        parabola_path(),
        &[
            (Point2::new(q(1, 8), q(3, 16)), RegionPointLocation::Inside),
            (
                Point2::new(q(1, 16), q(1, 4)),
                RegionPointLocation::Boundary,
            ),
            (
                Point2::new(q(1, 16) - &epsilon, q(1, 4)),
                RegionPointLocation::Outside,
            ),
            (
                Point2::new(q(1, 16) + epsilon, q(1, 4)),
                RegionPointLocation::Inside,
            ),
        ],
    );
}

/// Check the original interior witness and resolve the two sides of the cubic
/// at x = 1/2 with both tight and loose vertical isolation bounds.
#[test]
fn cubic_interior_survives_stationary_probe_crossing() {
    // Independently: -3 < 1 < (1/2)^3 + 2(1/2) = 9/8 and -1 < 1/2 < 1.
    // The line y=2x has an odd-order contact with this graph at the origin.
    let epsilon = Real::from(2).powi_i64(-80).unwrap();
    let cases = [
        (Point2::new(q(1, 2), 1.into()), RegionPointLocation::Inside),
        (Point2::new(q(1, 2), q(9, 8)), RegionPointLocation::Boundary),
        (
            Point2::new(q(1, 2), q(9, 8) - &epsilon),
            RegionPointLocation::Inside,
        ),
        (
            Point2::new(q(1, 2), q(9, 8) + epsilon),
            RegionPointLocation::Outside,
        ),
    ];
    for y in [[-3, 3], [-4, 4]] {
        check_locations(cubic_path(y), &cases);
    }
}

/// For both traversals and fill rules, compare known inside and outside points
/// before and after regularization and require empty symmetric difference on reconstruction.
#[test]
fn polynomial_probe_contacts_survive_regularization_and_reconstruction() {
    for (path, inside) in [
        (parabola_path(), Point2::new(q(1, 8), q(3, 16))),
        (cubic_path([-3, 3]), Point2::new(q(1, 2), 1.into())),
        (cubic_path([-4, 4]), Point2::new(q(1, 2), 1.into())),
    ] {
        for path in [path.clone(), path.reversed().unwrap()] {
            for fill in [FillRule::NonZero, FillRule::EvenOdd] {
                let region =
                    CurveRegion2::try_from_boundary_paths(std::slice::from_ref(&path), fill)
                        .unwrap();
                let regularized = region.regularized_region().unwrap();
                let rebuilt = CurveRegion2::try_from_boundary_paths(
                    &regularized.boundary_paths().unwrap(),
                    fill,
                )
                .unwrap();
                for result in [&region, &regularized, &rebuilt] {
                    assert_eq!(
                        result.classify_point(&inside.clone().into()).unwrap(),
                        RegionPointLocation::Inside
                    );
                    assert_eq!(
                        result
                            .classify_point(&Point2::from_values(2, 0).into())
                            .unwrap(),
                        RegionPointLocation::Outside
                    );
                }
                assert!(
                    rebuilt
                        .boolean_region(&region, hypercurve::BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
            }
        }
    }
}
