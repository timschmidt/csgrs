//! Spatial point incidences and overlap correspondences for native and lifted curve families.
//!
//! Expectations come from the defining geometry stated beside each witness.

use hyperbrep::*;
use std::cmp::Ordering;

/// Construct an exact rational fixture value with a nonzero denominator.
fn q(n: i64, d: i64) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Assemble three represented coordinates into a spatial point.
fn p(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Create a spatial point on the integer grid.
fn pi(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// Construct the finite line segment between two distinct fixture points.
fn line(start: Point3, end: Point3) -> Curve3 {
    Curve3::line(start, end).unwrap()
}

/// Require a strict comparison between a retained parameter and an independent exact value.
fn equal(parameter: &Parameter, expected: Real) -> bool {
    parameter.compare(&Parameter::from(expected)).unwrap() == Ordering::Equal
}

/// Extract isolated contacts and replay each parameter on both spatial curves.
fn points(first: &Curve3, second: &Curve3) -> Vec<CurveCurvePoint> {
    match first.intersect_curve(second).unwrap() {
        CurveCurveIntersection::Points(points) => {
            for point in &points {
                assert!(
                    point
                        .point
                        .coincides_with(&first.point_at(&point.first).unwrap())
                        .unwrap()
                );
                assert!(
                    point
                        .point
                        .coincides_with(&second.point_at(&point.second).unwrap())
                        .unwrap()
                );
            }
            points
        }
        other => panic!("isolated incidences required, found {other:?}"),
    }
}

/// Cubic with x = 4t - 2, y = 3t(1 - t)/2, z = 3t: points of equal y lie on
/// one line of direction (4, 0, 3).
fn bump() -> Curve3 {
    Curve3::rational_bezier(
        vec![
            p((-2).into(), 0.into(), 0.into()),
            p(q(-2, 3), q(1, 2), 1.into()),
            p(q(2, 3), q(1, 2), 2.into()),
            p(2.into(), 0.into(), 3.into()),
        ],
        vec![Real::one(); 4],
    )
    .unwrap()
}

/// Compare crossing, disjoint, collinear and endpoint-touching segments against their exact parameters.
#[test]
fn line_pairs_cross_miss_overlap_and_touch() {
    let crossing = points(
        &line(pi(0, 0, 0), pi(2, 2, 0)),
        &line(pi(0, 2, 0), pi(2, 0, 0)),
    );
    assert_eq!(crossing.len(), 1);
    assert!(equal(&crossing[0].first, q(1, 2)));
    assert!(equal(&crossing[0].second, q(1, 2)));
    assert!(
        crossing[0]
            .point
            .coincides_with(&pi(1, 1, 0).into())
            .unwrap()
    );
    // Skew lines and parallel offset lines miss.
    for second in [
        line(pi(0, 2, 1), pi(2, 0, 1)),
        line(pi(0, 1, 0), pi(2, 3, 0)),
    ] {
        assert!(matches!(
            line(pi(0, 0, 0), pi(2, 2, 0))
                .intersect_curve(&second)
                .unwrap(),
            CurveCurveIntersection::None
        ));
    }
    // Collinear segments [0, 2] and [1, 3] on the x axis share [1, 2].
    let CurveCurveIntersection::Overlap(overlap) = line(pi(0, 0, 0), pi(2, 0, 0))
        .intersect_curve(&line(pi(1, 0, 0), pi(3, 0, 0)))
        .unwrap()
    else {
        panic!("one coincident range required");
    };
    let (first, second) = (overlap.first_range(), overlap.second_range());
    assert!(equal(first.start(), q(1, 2)) && equal(first.end(), Real::one()));
    assert!(equal(second.start(), Real::zero()) && equal(second.end(), q(1, 2)));
    let reversed = line(pi(3, 0, 0), pi(1, 0, 0));
    let forward = line(pi(0, 0, 0), pi(2, 0, 0));
    let CurveCurveIntersection::Overlap(shared) = forward.intersect_curve(&reversed).unwrap()
    else {
        panic!("expected the reversed line overlap");
    };
    check_paired_visit(&shared, &forward, &reversed, q(3, 4), q(3, 4));
    check_paired_visit(&shared, &forward, &reversed, q(1, 2), Real::one());
    assert!(
        shared
            .second_parameter(&Real::zero().into())
            .unwrap()
            .is_none()
    );
    // Collinear segments touching at (2, 0, 0) meet at one point.
    let touching = points(
        &line(pi(0, 0, 0), pi(2, 0, 0)),
        &line(pi(2, 0, 0), pi(3, 0, 0)),
    );
    assert_eq!(touching.len(), 1);
    assert!(equal(&touching[0].first, Real::one()));
    assert!(equal(&touching[0].second, Real::zero()));
}

/// y = 9/32 at t = 1/4 and 3/4, at (-1, 9/32, 3/4) and (1, 9/32, 9/4), both on
/// the line x = -3 + 6τ, z = -3/4 + 9τ/2 at τ = 1/3 and 2/3.
#[test]
fn line_meets_a_cubic_at_rational_points_in_both_orders() {
    let chord = line(
        p((-3).into(), q(9, 32), q(-3, 4)),
        p(3.into(), q(9, 32), q(15, 4)),
    );
    let found = points(&chord, &bump());
    assert_eq!(found.len(), 2);
    for (point, (tau, t)) in found.iter().zip([(q(1, 3), q(1, 4)), (q(2, 3), q(3, 4))]) {
        assert!(equal(&point.first, tau));
        assert!(equal(&point.second, t));
    }
    let swapped = points(&bump(), &chord);
    assert_eq!(swapped.len(), 2);
    assert!(equal(&swapped[0].first, q(1, 4)));
    assert!(equal(&swapped[0].second, q(1, 3)));
}

/// y = 1/4 at t = 1/2 ∓ √3/6: the points (4k, 1/4, 3/2 + 3k), k = ∓√3/6, lie on
/// the line x = -4 + 8τ at τ = 1/2 ∓ √3/12. Both parameters are selected.
#[test]
fn line_meets_a_cubic_at_selected_parameters() {
    let chord = line(
        p((-4).into(), q(1, 4), q(-3, 2)),
        p(4.into(), q(1, 4), q(9, 2)),
    );
    let found = points(&chord, &bump());
    assert_eq!(found.len(), 2);
    let root = Real::from(3).sqrt().unwrap();
    for (point, sign) in found.iter().zip([-1, 1]) {
        let k = (Real::from(sign) * &root / Real::from(6)).unwrap();
        assert!(equal(&point.second, q(1, 2) + &k));
        assert!(equal(
            &point.first,
            q(1, 2) + (k.clone() / Real::from(2)).unwrap()
        ));
        assert!(
            point
                .point
                .coincides_with(
                    &p(Real::from(4) * &k, q(1, 4), q(3, 2) + Real::from(3) * &k).into()
                )
                .unwrap()
        );
    }
}

/// Two quadratic spans on the x axis (knots `[2,2,2,3,4,4,4]`, x = 2u - 6) meet
/// the segment x = 0, y in [-1, 1], at the interior knot u = 3, τ = 1/2.
#[test]
fn line_meets_a_nurbs_curve_at_its_knot() {
    let spline = Curve3::nurbs(
        2,
        vec![pi(-2, 0, 0), pi(-1, 0, 0), pi(1, 0, 0), pi(2, 0, 0)],
        vec![Real::one(); 4],
        [2, 2, 2, 3, 4, 4, 4].map(Real::from).to_vec(),
    )
    .unwrap();
    let found = points(&line(pi(0, -1, 0), pi(0, 1, 0)), &spline);
    assert_eq!(found.len(), 1);
    assert!(equal(&found[0].first, q(1, 2)));
    assert!(equal(&found[0].second, 3.into()));
    // A segment that stops short misses.
    assert!(matches!(
        line(pi(0, 1, 0), pi(0, 2, 0))
            .intersect_curve(&spline)
            .unwrap(),
        CurveCurveIntersection::None
    ));
}

/// Distinguish unsupported line–Bézier and ellipse overlaps from a
/// certified arc miss and the isolated tangency of two distinct ellipses.
#[test]
fn unsupported_pairs_remain_typed() {
    // A rational curve along the line.
    let along = Curve3::rational_bezier(
        vec![pi(0, 0, 0), pi(1, 0, 0), pi(2, 0, 0)],
        vec![Real::one(); 3],
    )
    .unwrap();
    assert!(matches!(
        line(pi(0, 0, 0), pi(2, 0, 0)).intersect_curve(&along),
        Err(GeometryError::UnsupportedIntersection)
    ));
    // The unit arc θ in [0, 1] in z = 0 meets the cubic's plane crossing
    // (-2, 0, 0) nowhere: an exact empty result.
    let circle = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Real::one(),
        Real::zero(),
        Real::one(),
    )
    .unwrap();
    assert!(matches!(
        circle.intersect_curve(&bump()).unwrap(),
        CurveCurveIntersection::None
    ));
    // x^2/4 + y^2 = 1 and x^2/9 + y^2 = 1 on θ in [0, π] touch only at
    // (0, 1), where both angles are π/2.
    let ellipse = |rx: i64| {
        Curve3::ellipse_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            rx.into(),
            1.into(),
            Real::zero(),
            Real::pi(),
        )
        .unwrap()
    };
    let touching = points(&ellipse(2), &ellipse(3));
    assert_eq!(touching.len(), 1);
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    assert!(equal(&touching[0].first, quarter.clone()));
    assert!(equal(&touching[0].second, quarter));
    assert!(
        touching[0]
            .point
            .coincides_with(&pi(0, 1, 0).into())
            .unwrap()
    );
    // An ellipse along itself is an overlap not yet mapped: typed.
    assert!(matches!(
        ellipse(2).intersect_curve(&ellipse(2)),
        Err(GeometryError::UnsupportedIntersection)
    ));
}

/// y = 1 - x^2 (controls (-1,0), (0,2), (1,0)) and y = x^2 (controls (-1,1),
/// (0,-1), (1,1)) in z = 0 meet where x = ±√2/2, at t = s = 1/2 ± √2/4.
#[test]
fn coplanar_rational_curves_meet_at_selected_parameters() {
    let cap = Curve3::rational_bezier(
        vec![pi(-1, 0, 0), pi(0, 2, 0), pi(1, 0, 0)],
        vec![Real::one(); 3],
    )
    .unwrap();
    let cup = Curve3::rational_bezier(
        vec![pi(-1, 1, 0), pi(0, -1, 0), pi(1, 1, 0)],
        vec![Real::one(); 3],
    )
    .unwrap();
    let found = points(&cap, &cup);
    assert_eq!(found.len(), 2);
    let root = Real::from(2).sqrt().unwrap();
    for (point, sign) in found.iter().zip([-1, 1]) {
        let offset = (Real::from(sign) * &root / Real::from(4)).unwrap();
        assert!(equal(&point.first, q(1, 2) + &offset));
        assert!(equal(&point.second, q(1, 2) + &offset));
        assert!(
            point
                .point
                .coincides_with(&p(Real::from(2) * &offset, q(1, 2), Real::zero()).into())
                .unwrap()
        );
    }
    // A sub-arc of the cap overlaps it on [0, 1/2] of the cap's chart.
    let half = cap.subcurve(&Real::zero(), &q(1, 2)).unwrap();
    let CurveCurveIntersection::Overlap(overlap) = cap.intersect_curve(&half).unwrap() else {
        panic!("one coincident range required");
    };
    let (first, second) = (overlap.first_range(), overlap.second_range());
    assert!(equal(first.start(), Real::zero()) && equal(first.end(), q(1, 2)));
    assert!(equal(second.start(), Real::zero()) && equal(second.end(), Real::one()));
}

/// The radius-5 quarter circle from (5, 0) to (0, 5) as a planar image in
/// z = 0: the coplanar line x = y meets it at (5√2/2, 5√2/2, 0), and the
/// vertical line through (3, 4) pierces it there at t = 1/2.
#[test]
fn lines_meet_planar_images_in_and_across_their_plane() {
    let arc = hypercurve::CircularArc2::try_from_center(
        hypercurve::Point2::from_values(5, 0),
        hypercurve::Point2::from_values(0, 5),
        hypercurve::Point2::from_values(0, 0),
        false,
    )
    .unwrap();
    let image = Curve3::planar_image(
        hypercurve::Curve2::try_from(arc).unwrap(),
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let diagonal = line(pi(0, 0, 0), pi(6, 6, 0));
    let found = points(&diagonal, &image);
    assert_eq!(found.len(), 1);
    let coordinate = (Real::from(5) * Real::from(2).sqrt().unwrap() / Real::from(2)).unwrap();
    assert!(
        found[0]
            .point
            .coincides_with(&p(coordinate.clone(), coordinate, Real::zero()).into())
            .unwrap()
    );
    let vertical = line(pi(3, 4, -1), pi(3, 4, 1));
    let found = points(&vertical, &image);
    assert_eq!(found.len(), 1);
    assert!(equal(&found[0].first, q(1, 2)));
    assert!(found[0].point.coincides_with(&pi(3, 4, 0).into()).unwrap());
    let swapped = points(&image, &vertical);
    assert!(equal(&swapped[0].second, q(1, 2)));
    // A vertical line off the arc misses it.
    assert!(matches!(
        line(pi(4, 4, -1), pi(4, 4, 1))
            .intersect_curve(&image)
            .unwrap(),
        CurveCurveIntersection::None
    ));
}

/// The quadratic with controls (1, 1, 0), (0, 3/4, 3/2), (-1, -1, 3) has
/// x = 1 - 2s, z = 3s and y = 1 - s/2 - 3s^2/2. The cubic lies in the plane
/// 4z - 3x = 6, which the quadratic crosses only at s = 1/2, at (0, 3/8, 3/2)
/// = cubic(1/2). The curves are not coplanar.
#[test]
fn noncoplanar_rational_curves_meet_at_their_single_common_point() {
    let quadratic = |shift: i64| {
        Curve3::rational_bezier(
            vec![
                p(1.into(), Real::from(1 + shift), 0.into()),
                p(0.into(), q(3, 4) + Real::from(shift), q(3, 2)),
                p((-1).into(), Real::from(shift - 1), 3.into()),
            ],
            vec![Real::one(); 3],
        )
        .unwrap()
    };
    let found = points(&bump(), &quadratic(0));
    assert_eq!(found.len(), 1);
    assert!(equal(&found[0].first, q(1, 2)));
    assert!(equal(&found[0].second, q(1, 2)));
    assert!(
        found[0]
            .point
            .coincides_with(&p(0.into(), q(3, 8), q(3, 2)).into())
            .unwrap()
    );
    let swapped = points(&quadratic(0), &bump());
    assert_eq!(swapped.len(), 1);
    // Shifted by (0, 1, 0), the plane crossing (0, 11/8, 3/2) is off the cubic.
    assert!(matches!(
        bump().intersect_curve(&quadratic(1)).unwrap(),
        CurveCurveIntersection::None
    ));
    // Shifted by (0, 0, 1), the xy projections still cross at the old pair, but
    // the heights differ there (3/2 versus 5/2); the only plane crossing,
    // s = 5/18, is off the cubic. Exact verification rejects the candidate.
    let lifted = Curve3::rational_bezier(
        vec![pi(1, 1, 1), p(0.into(), q(3, 4), q(5, 2)), pi(-1, -1, 4)],
        vec![Real::one(); 3],
    )
    .unwrap();
    assert!(matches!(
        bump().intersect_curve(&lifted).unwrap(),
        CurveCurveIntersection::None
    ));
    // The collinear x-axis segment never meets the cubic, whose only points
    // with y = 0 are (-2, 0, 0) and (2, 0, 3).
    let along = Curve3::rational_bezier(
        vec![pi(0, 0, 0), pi(1, 0, 0), pi(2, 0, 0)],
        vec![Real::one(); 3],
    )
    .unwrap();
    assert!(matches!(
        bump().intersect_curve(&along).unwrap(),
        CurveCurveIntersection::None
    ));
}

/// The x-axis spline x = 2u - 6 and the quadratic in x = 0 with
/// y = 2s(2s - 1), z = 2s - 1 meet only at the origin: u = 3, s = 1/2.
#[test]
fn nurbs_meets_a_transverse_quadratic_at_its_knot() {
    let spline = Curve3::nurbs(
        2,
        vec![pi(-2, 0, 0), pi(-1, 0, 0), pi(1, 0, 0), pi(2, 0, 0)],
        vec![Real::one(); 4],
        [2, 2, 2, 3, 4, 4, 4].map(Real::from).to_vec(),
    )
    .unwrap();
    let quadratic = Curve3::rational_bezier(
        vec![pi(0, 0, -1), pi(0, -1, 0), pi(0, 2, 1)],
        vec![Real::one(); 3],
    )
    .unwrap();
    let found = points(&spline, &quadratic);
    assert_eq!(found.len(), 1);
    assert!(equal(&found[0].first, 3.into()));
    assert!(equal(&found[0].second, q(1, 2)));
    assert!(
        found[0]
            .point
            .coincides_with(&Point3::origin().into())
            .unwrap()
    );
}

/// The planar image y = x^2 (source controls (0,0), (2,0), (4,16), x = 4σ) in
/// z = 0, and the quadratic (1,0,-1), (1,0,-1), (1,3,2) with x = 1, y = 3s^2,
/// z = 3s^2 - 1 in the plane y - z = 1. It crosses z = 0 only at the exact
/// radical s = √3/3, at (1, 1, 0) = image(σ = 1/4).
#[test]
fn rational_curve_pierces_a_planar_image_at_a_selected_parameter() {
    let parabola = Curve3::planar_image(
        hypercurve::Curve2::try_from(
            hypercurve::RationalBezier2::try_new(
                vec![
                    hypercurve::Point2::from_values(0, 0),
                    hypercurve::Point2::from_values(2, 0),
                    hypercurve::Point2::from_values(4, 16),
                ],
                vec![Real::one(); 3],
            )
            .unwrap(),
        )
        .unwrap(),
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let piercing = |height: i64| {
        Curve3::rational_bezier(
            vec![
                pi(1, 0, -1 + height),
                pi(1, 0, -1 + height),
                pi(1, 3, 2 + height),
            ],
            vec![Real::one(); 3],
        )
        .unwrap()
    };
    let found = points(&parabola, &piercing(0));
    assert_eq!(found.len(), 1);
    assert!(equal(&found[0].first, q(1, 4)));
    assert!(equal(
        &found[0].second,
        (Real::from(3).sqrt().unwrap() / Real::from(3)).unwrap()
    ));
    assert!(found[0].point.coincides_with(&pi(1, 1, 0).into()).unwrap());
    let swapped = points(&piercing(0), &parabola);
    assert!(equal(&swapped[0].second, q(1, 4)));
    // The cubic x = 1, y = 2s^3, z = 2s^3 - 1 crosses z = 0 at the selected
    // s = cbrt(1/2), again at (1, 1, 0); the planar source is matched through
    // its intersection with the cubic's plane projection at that same s.
    let cubic = Curve3::rational_bezier(
        vec![pi(1, 0, -1), pi(1, 0, -1), pi(1, 0, -1), pi(1, 2, 1)],
        vec![Real::one(); 4],
    )
    .unwrap();
    let found = points(&parabola, &cubic);
    assert_eq!(found.len(), 1);
    assert!(equal(&found[0].first, q(1, 4)));
    assert!(found[0].second.try_real().is_none());
    assert_eq!(
        found[0]
            .second
            .compare(&Parameter::from(q(79, 100)))
            .unwrap(),
        Ordering::Greater
    );
    assert_eq!(
        found[0]
            .second
            .compare(&Parameter::from(q(80, 100)))
            .unwrap(),
        Ordering::Less
    );
    assert!(found[0].point.coincides_with(&pi(1, 1, 0).into()).unwrap());
    // Lowered by one, the crossing (1, 2, 0) is off the parabola.
    assert!(matches!(
        parabola.intersect_curve(&piercing(-1)).unwrap(),
        CurveCurveIntersection::None
    ));
}

/// The upper unit semicircle θ in [0, π] in z = 0. The line y = 1/2,
/// x = -2 + 4t meets it at x = ±√3/2 (t = 1/2 ∓ √3/8, θ = 5π/6 and π/6);
/// y = 1 is tangent at (0, 1, 0); y = -1/2 misses the upper half; the vertical
/// line through (0, 1) pierces it at t = 1/2.
#[test]
fn lines_meet_circular_arcs_exactly() {
    let semicircle = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Real::one(),
        Real::zero(),
        Real::pi(),
    )
    .unwrap();
    let secant = line(
        p((-2).into(), q(1, 2), 0.into()),
        p(2.into(), q(1, 2), 0.into()),
    );
    let found = points(&secant, &semicircle);
    assert_eq!(found.len(), 2);
    let offset = (Real::from(3).sqrt().unwrap() / Real::from(8)).unwrap();
    assert!(equal(&found[0].first, q(1, 2) - &offset));
    assert!(equal(&found[1].first, q(1, 2) + &offset));
    let sixth = (Real::pi() / Real::from(6)).unwrap();
    assert!(equal(&found[0].second, Real::from(5) * &sixth));
    assert!(equal(&found[1].second, sixth));
    let tangent = points(&line(pi(-2, 1, 0), pi(2, 1, 0)), &semicircle);
    assert_eq!(tangent.len(), 1);
    assert!(equal(&tangent[0].first, q(1, 2)));
    assert!(
        tangent[0]
            .point
            .coincides_with(&pi(0, 1, 0).into())
            .unwrap()
    );
    assert!(matches!(
        line(
            p((-2).into(), q(-1, 2), 0.into()),
            p(2.into(), q(-1, 2), 0.into())
        )
        .intersect_curve(&semicircle)
        .unwrap(),
        CurveCurveIntersection::None
    ));
    let vertical = points(&line(pi(0, 1, -1), pi(0, 1, 1)), &semicircle);
    assert_eq!(vertical.len(), 1);
    assert!(equal(&vertical[0].first, q(1, 2)));
    let swapped = points(&semicircle, &line(pi(0, 1, -1), pi(0, 1, 1)));
    assert!(equal(&swapped[0].second, q(1, 2)));
}

/// The upper half of x^2/4 + y^2 = 1 meets the vertical segment x = 1,
/// y = -2 + 4t at y = √3/2, t = 1/2 + √3/8.
#[test]
fn line_meets_an_elliptic_arc_exactly() {
    let ellipse = Curve3::ellipse_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        2.into(),
        1.into(),
        Real::zero(),
        Real::pi(),
    )
    .unwrap();
    let found = points(&line(pi(1, -2, 0), pi(1, 2, 0)), &ellipse);
    assert_eq!(found.len(), 1);
    let offset = (Real::from(3).sqrt().unwrap() / Real::from(8)).unwrap();
    assert!(equal(&found[0].first, q(1, 2) + offset));
    assert!(
        found[0]
            .point
            .coincides_with(
                &p(
                    1.into(),
                    (Real::from(3).sqrt().unwrap() / Real::from(2)).unwrap(),
                    0.into()
                )
                .into()
            )
            .unwrap()
    );
}

/// Construct one full angular period on the supplied oriented circle frame.
fn full_circle(center: Point3, x: Vector3, y: Vector3, radius: i64) -> Curve3 {
    Curve3::circle_arc(
        center,
        x,
        y,
        radius.into(),
        Real::zero(),
        Real::from(2) * Real::pi(),
    )
    .unwrap()
}

/// Coplanar circles |p| = 5 and |p - (8, 0, 0)| = 5 meet at (4, ±3, 0); the
/// circle |p - (0, 0, 12)| = 13 in the xz plane meets |p| = 5 in the xy plane
/// only on the x axis, where x^2 = 25 = 169 - 144, at (±5, 0, 0); concentric
/// distinct radii and distant
/// circles miss; a circle against itself is a typed coincidence.
#[test]
fn circles_meet_exactly_in_and_across_planes() {
    let base = full_circle(Point3::origin(), Vector3::x(), Vector3::y(), 5);
    let shifted = full_circle(pi(8, 0, 0), Vector3::x(), Vector3::y(), 5);
    let found = points(&base, &shifted);
    assert_eq!(found.len(), 2);
    for (point, y) in found.iter().zip([3, -3]) {
        assert!(point.point.coincides_with(&pi(4, y, 0).into()).unwrap());
    }
    let upright = full_circle(pi(0, 0, 12), Vector3::x(), Vector3::z(), 13);
    let found = points(&base, &upright);
    // (5, 0, 0) is the full base circle's seam, visited at θ = 0 and θ = 2π.
    assert_eq!(found.len(), 3);
    assert!(equal(&found[0].first, Real::zero()));
    assert!(equal(&found[1].first, Real::pi()));
    assert!(equal(&found[2].first, Real::from(2) * Real::pi()));
    let xs = found
        .iter()
        .map(|point| {
            point
                .point
                .compare_linear_form(&Vector3::x(), &Real::zero())
                .unwrap()
        })
        .collect::<Vec<_>>();
    assert!(xs.contains(&Ordering::Less) && xs.contains(&Ordering::Greater));
    for point in &found {
        assert!(
            point.point.coincides_with(&pi(5, 0, 0).into()).unwrap()
                || point.point.coincides_with(&pi(-5, 0, 0).into()).unwrap()
        );
    }
    for other in [
        full_circle(Point3::origin(), Vector3::x(), Vector3::y(), 3),
        full_circle(pi(20, 0, 0), Vector3::x(), Vector3::y(), 5),
    ] {
        assert!(matches!(
            base.intersect_curve(&other).unwrap(),
            CurveCurveIntersection::None
        ));
    }
    // A circle against itself is its whole coincident range.
    let CurveCurveIntersection::Overlap(overlap) = base.intersect_curve(&base).unwrap() else {
        panic!("one coincident range required");
    };
    let (first, second) = (overlap.first_range(), overlap.second_range());
    let turn = Real::from(2) * Real::pi();
    assert!(equal(first.start(), Real::zero()) && equal(first.end(), turn.clone()));
    assert!(equal(second.start(), Real::zero()) && equal(second.end(), turn));
}

/// Construct a finite unit-circle sweep in the supplied frame at the origin.
fn unit_arc(x: Vector3, y: Vector3, start: Real, end: Real) -> Curve3 {
    Curve3::circle_arc(Point3::origin(), x, y, Real::one(), start, end).unwrap()
}

/// Check both increasing chart bounds of a single coincident component.
fn assert_overlap(result: CurveCurveIntersection, first: [Real; 2], second: [Real; 2]) {
    let CurveCurveIntersection::Overlap(overlap) = result else {
        panic!("one coincident range required, found {result:?}");
    };
    let (a, b) = (overlap.first_range(), overlap.second_range());
    let [a0, a1] = first;
    let [b0, b1] = second;
    assert!(equal(a.start(), a0) && equal(a.end(), a1));
    assert!(equal(b.start(), b0) && equal(b.end(), b1));
}

/// Arcs of the unit circle in z = 0, in the global frame unless stated:
/// [0, π] and [π/2, 3π/2] share [π/2, π]; [0, π/2] and [π/2, π] touch at
/// (0, 1, 0); [0, π/3] and [π/2, π] miss; with the frame rotated by a quarter
/// turn, its [0, π/2] is the global [π/2, π]; with the y axis flipped, its
/// [π/2, π] is the global lower quarter [π, 3π/2], touching [0, π] at (-1, 0, 0).
#[test]
fn arcs_of_one_circle_return_exact_coincident_ranges() {
    let x = Vector3::x;
    let y = Vector3::y;
    let pi = Real::pi;
    let half = |r: Real| (r / Real::from(2)).unwrap();
    let upper = unit_arc(x(), y(), Real::zero(), pi());
    assert_overlap(
        upper
            .intersect_curve(&unit_arc(x(), y(), half(pi()), Real::from(3) * half(pi())))
            .unwrap(),
        [half(pi()), pi()],
        [half(pi()), pi()],
    );
    let touching = points(
        &unit_arc(x(), y(), Real::zero(), half(pi())),
        &unit_arc(x(), y(), half(pi()), pi()),
    );
    assert_eq!(touching.len(), 1);
    assert!(touching[0].point.coincides_with(&pi_point(0, 1)).unwrap());
    assert!(matches!(
        unit_arc(x(), y(), Real::zero(), (pi() / Real::from(3)).unwrap())
            .intersect_curve(&unit_arc(x(), y(), half(pi()), pi()))
            .unwrap(),
        CurveCurveIntersection::None
    ));
    let rotated = unit_arc(y(), -x(), Real::zero(), half(pi()));
    assert_overlap(
        upper.intersect_curve(&rotated).unwrap(),
        [half(pi()), pi()],
        [Real::zero(), half(pi())],
    );
    let flipped = unit_arc(x(), -y(), half(pi()), pi());
    let found = points(&upper, &flipped);
    assert_eq!(found.len(), 1);
    assert!(equal(&found[0].first, pi()));
    assert!(equal(&found[0].second, pi()));
    assert!(found[0].point.coincides_with(&pi_point(-1, 0)).unwrap());
    let full = unit_arc(x(), y(), Real::zero(), Real::from(2) * pi());
    assert_overlap(
        full.intersect_curve(&unit_arc(x(), y(), half(pi()), pi()))
            .unwrap(),
        [half(pi()), pi()],
        [half(pi()), pi()],
    );
}

/// Two full turns with opposite seam locations need two paired ranges even
/// when both half-turns have the same angular length. Check the respective
/// second-chart halves under both possible traversals.
#[test]
fn antipodal_circle_seams_keep_the_corresponding_spatial_half_turns() {
    let a = unit_arc(Vector3::x(), Vector3::y(), Real::zero(), Real::tau());
    for clockwise in [false, true] {
        let y = if clockwise {
            Vector3::y()
        } else {
            -Vector3::y()
        };
        let b = unit_arc(-Vector3::x(), y, Real::zero(), Real::tau());
        let upper = unit_arc(Vector3::x(), Vector3::y(), Real::zero(), Real::pi());
        let upper_on_b = if clockwise {
            [Real::zero(), Real::pi()]
        } else {
            [Real::pi(), Real::tau()]
        };
        assert_overlap(
            upper.intersect_curve(&b).unwrap(),
            [Real::zero(), Real::pi()],
            upper_on_b,
        );
        let result = a.intersect_curve(&b).unwrap();
        let CurveCurveIntersection::Components { points, overlaps } = result else {
            panic!("expected both chart intervals, got {result:?}");
        };
        assert!(points.is_empty());
        assert_eq!(overlaps.len(), 2);
        for (i, overlap) in overlaps.iter().enumerate() {
            let (first, second) = (overlap.first_range(), overlap.second_range());
            let i = i as i32;
            let j = if clockwise { i } else { 1 - i };
            assert!(equal(first.start(), Real::from(i) * Real::pi()));
            assert!(equal(first.end(), Real::from(i + 1) * Real::pi()));
            assert!(equal(second.start(), Real::from(j) * Real::pi()));
            assert!(equal(second.end(), Real::from(j + 1) * Real::pi()));
        }
    }
}

/// In the spatial angular charts, east is visited at zero on the major arc
/// and at a full turn on the lower semicircle. Their shared quarter has the
/// same angular bounds on both inputs, independently of operand order.
#[test]
fn spatial_circle_overlap_keeps_the_isolated_east_endpoint() {
    let south = (Real::from(3) * Real::pi() / Real::from(2)).unwrap();
    let major = unit_arc(Vector3::x(), Vector3::y(), Real::zero(), south.clone());
    let lower = unit_arc(Vector3::x(), Vector3::y(), Real::pi(), Real::tau());
    for (a, b, t, u) in [
        (&major, &lower, Real::zero(), Real::tau()),
        (&lower, &major, Real::tau(), Real::zero()),
    ] {
        let CurveCurveIntersection::Components { points, overlaps } = a.intersect_curve(b).unwrap()
        else {
            panic!("expected the west-to-south arc and the east endpoint");
        };
        let [point] = points.as_slice() else {
            panic!("one isolated point");
        };
        assert!(point.point.coincides_with(&pi_point(1, 0)).unwrap());
        assert!(equal(&point.first, t) && equal(&point.second, u));
        let [overlap] = overlaps.as_slice() else {
            panic!("one common interval");
        };
        for range in [overlap.first_range(), overlap.second_range()] {
            assert!(equal(range.start(), Real::pi()) && equal(range.end(), south.clone()));
        }
    }
}

/// Lift an integer xy point into the z=0 plane as geometric incidence evidence.
fn pi_point(x: i64, y: i64) -> GeometricPoint3 {
    pi(x, y, 0).into()
}

/// The radius-5 circle in z = 0 and the parabola y = x^2/3 + 1 (controls
/// (-3,4,0), (0,-2,0), (3,4,0)): substituting gives u^2 + 15u - 216 = 0 for
/// u = x^2, so they meet only at (±3, 4, 0), the parabola's ends. The
/// quadratic (2,4,-1), (4,4,0), (2,4,1) pierces z = 0 at (3, 4, 0).
#[test]
fn circles_meet_rational_curves_in_and_across_their_plane() {
    let circle = full_circle(Point3::origin(), Vector3::x(), Vector3::y(), 5);
    let parabola = Curve3::rational_bezier(
        vec![pi(-3, 4, 0), pi(0, -2, 0), pi(3, 4, 0)],
        vec![Real::one(); 3],
    )
    .unwrap();
    let found = points(&circle, &parabola);
    assert_eq!(found.len(), 2);
    let ends = found.iter().map(|p| p.second.clone()).collect::<Vec<_>>();
    assert!(ends.iter().any(|s| equal(s, Real::zero())));
    assert!(ends.iter().any(|s| equal(s, Real::one())));
    let swapped = points(&parabola, &circle);
    assert_eq!(swapped.len(), 2);
    let piercing = Curve3::rational_bezier(
        vec![pi(2, 4, -1), pi(4, 4, 0), pi(2, 4, 1)],
        vec![Real::one(); 3],
    )
    .unwrap();
    let found = points(&circle, &piercing);
    assert_eq!(found.len(), 1);
    assert!(equal(&found[0].second, q(1, 2)));
    assert!(found[0].point.coincides_with(&pi(3, 4, 0).into()).unwrap());
    // A cubic crossing z = 0 at the selected s = cbrt(1/2) has no scalar
    // contact point for the arc's angle: a typed refusal, not a guess.
    let cubic = Curve3::rational_bezier(
        vec![pi(3, 4, -1), pi(3, 4, -1), pi(3, 4, -1), pi(3, 4, 1)],
        vec![Real::one(); 4],
    )
    .unwrap();
    assert!(matches!(
        circle.intersect_curve(&cubic),
        Err(GeometryError::UnsupportedIntersection)
    ));
}

/// Construct a full ellipse with the supplied center, axes and positive radii.
fn whole_ellipse(center: Point3, x: Vector3, y: Vector3, rx: Real, ry: Real) -> Curve3 {
    Curve3::ellipse_arc(
        center,
        x,
        y,
        rx,
        ry,
        Real::zero(),
        Real::pi() * Real::from(2),
    )
    .unwrap()
}

/// Concentric aligned conics through (±3, ±4): x^2/(39/5)^2 + y^2/(13/3)^2
/// = 1 (since 5/13 and 12/13 are a Pythagorean pair), x^2/(51/8)^2 +
/// y^2/(68/15)^2 = 1 (8/17, 15/17), and the radius-5 circle. Each pair's
/// equations are linear in (x^2, y^2) with the unique solution (9, 16), so
/// every pair meets exactly at the four points (±3, ±4, 0).
#[test]
fn conic_pairs_meet_at_exact_points() {
    let first = whole_ellipse(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        q(39, 5),
        q(13, 3),
    );
    let second = whole_ellipse(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        q(51, 8),
        q(68, 15),
    );
    let circle = full_circle(Point3::origin(), Vector3::x(), Vector3::y(), 5);
    let expected = [pi(3, 4, 0), pi(-3, 4, 0), pi(-3, -4, 0), pi(3, -4, 0)];
    for (a, b) in [
        (&first, &second),
        (&second, &first),
        (&circle, &first),
        (&first, &circle),
    ] {
        let found = points(a, b);
        assert_eq!(found.len(), 4);
        for point in &expected {
            assert!(
                found
                    .iter()
                    .any(|contact| contact.point.coincides_with(&point.clone().into()).unwrap())
            );
        }
        // Both parameters evaluate to the reported point.
        for contact in &found {
            assert!(
                a.point_at(&contact.first)
                    .unwrap()
                    .coincides_with(&contact.point)
                    .unwrap()
            );
            assert!(
                b.point_at(&contact.second)
                    .unwrap()
                    .coincides_with(&contact.point)
                    .unwrap()
            );
        }
    }
    // A quarter arc keeps only (3, 4, 0).
    let quarter = Curve3::ellipse_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        q(39, 5),
        q(13, 3),
        Real::zero(),
        (Real::pi() / Real::from(2)).unwrap(),
    )
    .unwrap();
    let found = points(&quarter, &second);
    assert_eq!(found.len(), 1);
    assert!(found[0].point.coincides_with(&pi(3, 4, 0).into()).unwrap());
    // The ellipse in the plane x = 3 (radii 4 along y, 2 along z) crosses the
    // circle's plane at (3, ±4, 0), both on the circle. It starts at
    // (3, 4, 0), so that closed-arc seam is visited at θ = 0 and θ = 2π.
    let upright = whole_ellipse(pi(3, 0, 0), Vector3::y(), Vector3::z(), 4.into(), 2.into());
    let found = points(&upright, &circle);
    assert_eq!(found.len(), 3);
    assert!(equal(&found[0].first, Real::zero()));
    assert!(equal(&found[2].first, Real::pi() * Real::from(2)));
    assert!(found[0].point.coincides_with(&pi(3, 4, 0).into()).unwrap());
    assert!(found[2].point.coincides_with(&pi(3, 4, 0).into()).unwrap());
    for point in [pi(3, 4, 0), pi(3, -4, 0)] {
        assert!(
            found
                .iter()
                .any(|contact| contact.point.coincides_with(&point.clone().into()).unwrap())
        );
    }
    assert_eq!(points(&circle, &upright).len(), 3);
}

/// The circle x^2 + y^2 = 4 and the ellipse x^2/9 + y^2 = 1 meet where
/// 8x^2/9 = 3: at (±√(27/8), ±√(5/8)). On a quarter span of either conic
/// the contact parameters solve a biquadratic (for the circle span,
/// -5t^4 + 118t^2 - 5 = 0), so each selected contact is certified as an
/// exact nested-radical parameter before the arc angle is located.
#[test]
fn conic_pairs_meet_at_quartic_root_contacts() {
    let circle = full_circle(Point3::origin(), Vector3::x(), Vector3::y(), 2);
    let ellipse = whole_ellipse(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        3.into(),
        1.into(),
    );
    let x = (Real::from(27) / Real::from(8)).unwrap().sqrt().unwrap();
    let y = (Real::from(5) / Real::from(8)).unwrap().sqrt().unwrap();
    let expected = [
        Point3::new(x.clone(), y.clone(), 0.into()),
        Point3::new(-x.clone(), y.clone(), 0.into()),
        Point3::new(-x.clone(), -y.clone(), 0.into()),
        Point3::new(x, -y, 0.into()),
    ];
    for (a, b) in [(&circle, &ellipse), (&ellipse, &circle)] {
        let found = points(a, b);
        assert_eq!(found.len(), 4);
        for point in &expected {
            assert!(
                found
                    .iter()
                    .any(|contact| contact.point.coincides_with(&point.clone().into()).unwrap())
            );
        }
        for contact in &found {
            assert!(
                a.point_at(&contact.first)
                    .unwrap()
                    .coincides_with(&contact.point)
                    .unwrap()
            );
            assert!(
                b.point_at(&contact.second)
                    .unwrap()
                    .coincides_with(&contact.point)
                    .unwrap()
            );
        }
    }
}

/// The quadratic with controls (1, 0), (1/2, 1), (-5/2, 3/4) is
/// a(s) = 1 - s - 5s^2/2, b(s) = 2s - 5s^2/4, so a^2 + b^2 - 1 =
/// s((125/16)s^3 - 2): it meets the unit circle at its start (1, 0), the
/// circle's seam, and at the pure cube root s = cbrt(32/125), which is
/// certified exactly. The circle and
/// y = x^2 + x meet at x^3 + x^2 + x = 1, whose root has only an undecided
/// Cardano form, so that incidence stays typed rather than failing otherwise.
#[test]
fn circles_meet_rational_curves_at_cube_root_contacts() {
    let circle = full_circle(Point3::origin(), Vector3::x(), Vector3::y(), 1);
    let quadratic = Curve3::rational_bezier(
        vec![
            pi(1, 0, 0),
            Point3::new(q(1, 2), 1.into(), 0.into()),
            Point3::new(q(-5, 2), q(3, 4), 0.into()),
        ],
        vec![Real::one(); 3],
    )
    .unwrap();
    // The circle's evaluation at an atan2 of cube-root coordinates is exact
    // but its comparison with the point is undecided, so the contact is
    // checked through its defining relation instead.
    let CurveCurveIntersection::Points(found) = circle.intersect_curve(&quadratic).unwrap() else {
        panic!("isolated contacts required");
    };
    // The start (1, 0, 0) is the full circle's seam, visited at 0 and 2π.
    assert_eq!(found.len(), 3);
    assert_eq!(
        found
            .iter()
            .filter(|contact| equal(&contact.second, Real::zero()))
            .count(),
        2
    );
    let interior = found
        .iter()
        .find(|contact| !equal(&contact.second, Real::zero()))
        .unwrap();
    let s = interior
        .second
        .try_real()
        .expect("certified scalar parameter")
        .clone();
    assert!(equal(
        &Parameter::from(&s * &s * &s),
        (Real::from(32) / Real::from(125)).unwrap()
    ));
    assert!(
        quadratic
            .point_at(&interior.second)
            .unwrap()
            .coincides_with(&interior.point)
            .unwrap()
    );
    let parabola = Curve3::rational_bezier(
        vec![pi(-1, 0, 0), pi(0, -1, 0), pi(1, 2, 0)],
        vec![Real::one(); 3],
    )
    .unwrap();
    assert!(matches!(
        circle.intersect_curve(&parabola),
        Err(GeometryError::UnsupportedIntersection)
    ));
}

/// The diagonal of this nodal cubic is a full overlap. Two off-diagonal
/// parameter pairs meet at (3, 0, 2) inside the same parameter bounds.
#[test]
fn nodal_planar_image_retains_isolated_spatial_parameter_pairs() {
    use hypercurve::{CubicBezier2, Curve2, Point2 as PlanarPoint};
    let point = PlanarPoint::from_values;
    let curve = Curve3::planar_image(
        Curve2::try_from(CubicBezier2::new(
            point(12, -9),
            point(-4, 13),
            point(-4, -13),
            point(12, 9),
        ))
        .unwrap(),
        pi(0, 0, 2),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    for reversed in [false, true] {
        let other = if reversed {
            curve.reversed().unwrap()
        } else {
            curve.clone()
        };
        let CurveCurveIntersection::Components { points, overlaps } =
            curve.intersect_curve(&other).unwrap()
        else {
            panic!("expected a full parameter correspondence and two isolated pairs");
        };
        assert_eq!(overlaps.len(), 1);
        assert_eq!(points.len(), 2);
        for (point, (t, u)) in points.iter().zip([(q(1, 4), q(3, 4)), (q(3, 4), q(1, 4))]) {
            assert!(equal(&point.first, t));
            assert!(equal(
                &point.second,
                if reversed { Real::one() - u } else { u }
            ));
            assert!(point.point.coincides_with(&pi(3, 0, 2).into()).unwrap());
        }
    }
}

/// Check the two exact parameter maps, then consume their results on both original curves.
fn check_paired_visit(
    overlap: &CurveCurveOverlap,
    first: &Curve3,
    second: &Curve3,
    t: Real,
    u: Real,
) {
    let mapped_u = overlap
        .second_parameter(&t.clone().into())
        .unwrap()
        .unwrap();
    let mapped_t = overlap.first_parameter(&u.clone().into()).unwrap().unwrap();
    assert!(equal(&mapped_u, u) && equal(&mapped_t, t));
    assert!(
        first
            .point_at(&mapped_t)
            .unwrap()
            .coincides_with(&second.point_at(&mapped_u).unwrap())
            .unwrap()
    );
}

/// Equal-control quadratic spans with weights 1,2,4 traverse the unweighted
/// parabola at t=2u/(1+u). The first NURBS knot chart is `[2,5]`.
#[test]
fn spatial_overlap_replays_projective_parameters_on_nonunit_knots() {
    let controls = vec![pi(0, 0, 2), pi(1, 2, 2), pi(2, 0, 2)];
    let a = Curve3::nurbs(
        2,
        controls.clone(),
        vec![Real::one(); 3],
        [2, 2, 2, 5, 5, 5].map(Real::from).to_vec(),
    )
    .unwrap();
    let b = Curve3::rational_bezier(controls, [1, 2, 4].map(Real::from).to_vec()).unwrap();
    // The smaller root of the cubic/line contact fixture is an interior selected
    // parameter t=1/2-sqrt(3)/6. Carry that selection into the nonunit knot chart.
    let chord = line(
        p((-4).into(), q(1, 4), q(-3, 2)),
        p(4.into(), q(1, 4), q(9, 2)),
    );
    let selected = points(&chord, &bump())[0]
        .second
        .affine_image(&Real::from(3), &Real::from(2))
        .unwrap();
    let CurveCurveIntersection::Overlap(component) = a.intersect_curve(&b).unwrap() else {
        panic!("expected the projective overlap");
    };
    let target = component.second_parameter(&selected).unwrap().unwrap();
    let t = q(1, 2) - Real::from(3).sqrt().unwrap() * q(1, 6);
    assert!(equal(&target, (&t / (Real::from(2) - &t)).unwrap()));
    assert_eq!(
        component
            .first_parameter(&target)
            .unwrap()
            .unwrap()
            .compare(&selected)
            .unwrap(),
        Ordering::Equal
    );
    for (first, second, t, u) in [(&a, &b, q(7, 2), q(1, 3)), (&b, &a, q(1, 3), q(7, 2))] {
        let CurveCurveIntersection::Overlap(overlap) = first.intersect_curve(second).unwrap()
        else {
            panic!("one full shared parabola");
        };
        check_paired_visit(&overlap, first, second, t, u);
        assert!(
            overlap
                .second_parameter(&(-Real::one()).into())
                .unwrap()
                .is_none()
        );
        assert!(
            overlap
                .first_parameter(&Real::from(6).into())
                .unwrap()
                .is_none()
        );
    }
}

/// The same UV parabola in two projective charts on z=xy retains its
/// nonlinear correspondence after lifting to a nonplanar surface.
#[test]
fn tensor_overlap_replays_both_source_parameters() {
    let patch = Surface::rational_bezier(
        vec![
            vec![pi(0, 0, 0), pi(1, 0, 0)],
            vec![pi(0, 1, 0), pi(1, 1, 1)],
        ],
        vec![vec![Real::one(); 2]; 2],
    )
    .unwrap();
    let source = |weights| {
        let pts = vec![
            hypercurve::Point2::from_values(0, 0),
            hypercurve::Point2::new(q(1, 2), Real::one()),
            hypercurve::Point2::from_values(1, 0),
        ];
        Curve3::tensor_image(
            patch.clone(),
            hypercurve::Curve2::try_from(
                hypercurve::RationalBezier2::try_new(pts, weights).unwrap(),
            )
            .unwrap(),
        )
        .unwrap()
    };
    let a = source(vec![Real::one(); 3]);
    let b = source([1, 2, 4].map(Real::from).to_vec())
        .reversed()
        .unwrap();
    let CurveCurveIntersection::Overlap(overlap) = a.intersect_curve(&b).unwrap() else {
        panic!("one tensor image correspondence");
    };
    check_paired_visit(&overlap, &a, &b, q(1, 2), q(2, 3));
}

/// A shared circular seam admits both angular lifts. Quarter-turn interiors
/// identify traversal even though the endpoints and half-turn agree.
#[test]
fn same_seam_spatial_overlap_maps_the_oriented_turn() {
    let a = unit_arc(Vector3::x(), Vector3::y(), Real::zero(), Real::tau());
    let reflected = unit_arc(Vector3::x(), -Vector3::y(), Real::zero(), Real::tau());
    for (b, increasing) in [
        (a.clone(), true),
        (a.reversed().unwrap(), false),
        (reflected.clone(), false),
        (reflected.reversed().unwrap(), true),
    ] {
        let CurveCurveIntersection::Overlap(overlap) = a.intersect_curve(&b).unwrap() else {
            panic!("one full turn");
        };
        for t in [Real::zero(), Real::pi() * q(1, 2), Real::tau()] {
            let u = if increasing {
                t.clone()
            } else {
                Real::tau() - &t
            };
            check_paired_visit(&overlap, &a, &b, t, u);
        }
    }
}

/// Refinement can stop while a planar image replays its selected trim in
/// the shared frame. The inner intersection must preserve the transform
/// blocker as well as the enclosing budget's refusal, in either order.
#[test]
fn planar_intersection_preserves_a_refused_source_transform() {
    use hypercurve::{
        BezierParameterPolynomial, Curve2, CurveFamily2, CurveOperation2, CurveParameterRange2,
        ExactCurveError, LineSeg2, Point2 as Uv, UncertaintyReason,
    };

    // Each equation 32t⁵ − 2t = k has one positive root. At t = 5/8
    // the left side is 1845/1024, strictly between 1 and 2.
    let root = |k: i32| {
        let mut roots = BezierParameterPolynomial::try_new_power_basis(
            [-k, -2, 0, 0, 0, 32].map(Real::from).to_vec(),
        )
        .unwrap()
        .isolate_unit_interval_roots()
        .unwrap();
        assert_eq!(roots.len(), 1);
        roots.remove(0).into()
    };
    let source =
        Curve2::try_from(LineSeg2::try_new(Uv::from_values(0, 0), Uv::from_values(8, 0)).unwrap())
            .unwrap()
            .restrict_source(CurveParameterRange2::try_new(root(1), root(2)).unwrap())
            .unwrap();
    let image = Curve3::planar_image(source, Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    assert!(image.domain().start().try_real().is_none());
    assert!(image.domain().end().try_real().is_none());
    let crossing = line(pi(5, -1, 0), pi(5, 1, 0));
    let pairs = [
        (&image, &crossing, q(5, 8), q(1, 2)),
        (&crossing, &image, q(1, 2), q(5, 8)),
    ];
    for (a, b, _, _) in &pairs {
        let mut observed = None;
        let denied = OperationContext::strict(WorkBudget::ZERO)
            .evaluate(|| observed = Some(a.intersect_curve(b).unwrap_err()));
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let Some(GeometryError::PlanarCurve(ExactCurveError::Blocked(blocker))) = observed else {
            panic!("expected the source transform blocker, got {observed:?}");
        };
        assert_eq!(blocker.operation(), CurveOperation2::Transformation);
        assert_eq!(blocker.family(), Some(CurveFamily2::Line));
        assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
    }
    for (a, b, t, s) in pairs {
        let found = points(a, b);
        assert_eq!(found.len(), 1);
        assert!(equal(&found[0].first, t));
        assert!(equal(&found[0].second, s));
        assert!(found[0].point.coincides_with(&pi(5, 0, 0).into()).unwrap());
    }
}

/// The plane projection covers the entire parabola (3t,6t²), with
/// t = 2s/(1+s) from weights 2ⁱ. Only the root 2t³ = 1 lies in z = 0.
/// Keep both parameters through the projected overlap in either operand order.
#[test]
fn projected_overlap_recovers_the_single_spatial_crossing() {
    use hypercurve::{Curve2, Point2 as Uv, RationalBezier2};

    let controls = [(0, 0), (1, 0), (2, 2), (3, 6)];
    let source = Curve2::try_from(
        RationalBezier2::try_new(
            controls.map(|(x, y)| Uv::from_values(x, y)).to_vec(),
            vec![Real::one(); 4],
        )
        .unwrap(),
    )
    .unwrap();
    let image = Curve3::planar_image(source, Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let piercing = Curve3::rational_bezier(
        vec![pi(0, 0, -1), pi(1, 0, -1), pi(2, 2, -1), pi(3, 6, 1)],
        [1, 2, 4, 8].map(Real::from).to_vec(),
    )
    .unwrap();
    let t = q(1, 2).root_n(3).unwrap();
    let s = (&t / (Real::from(2) - &t)).unwrap();
    let expected = p(Real::from(3) * &t, Real::from(6) * &t * &t, Real::zero());
    for (a, b, first, second) in [(&image, &piercing, &t, &s), (&piercing, &image, &s, &t)] {
        let mut observed = None;
        let denied = OperationContext::strict(WorkBudget::ZERO)
            .evaluate(|| observed = Some(a.intersect_curve(b).unwrap_err()));
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let Some(GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(blocker))) =
            observed
        else {
            panic!("expected the planar work refusal, got {observed:?}");
        };
        assert_eq!(
            blocker.reason(),
            hypercurve::UncertaintyReason::BudgetExhausted
        );
        assert_eq!(
            blocker.operation(),
            hypercurve::CurveOperation2::Intersection
        );
        let found = points(a, b);
        assert_eq!(found.len(), 1);
        assert!(equal(&found[0].first, first.clone()));
        assert!(equal(&found[0].second, second.clone()));
        assert!(
            found[0]
                .point
                .coincides_with(&expected.clone().into())
                .unwrap()
        );
    }
}
