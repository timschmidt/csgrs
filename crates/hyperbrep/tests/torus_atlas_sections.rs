//! Native ring torus sections by off-axis spheres, offset tori and cones,
//! through an exact rational atlas of the torus.
//!
//! Every expected point below lies on an atlas seam of the torus
//! (x, y, z) = ((3 + cos φ) cos θ, (3 + cos φ) sin θ, sin φ) at θ = 0, θ = π
//! or φ = 0, and is derived independently from the two defining equations.
//! Seam points are matched with exact linear forms against represented values.

use hyperbrep::*;
use std::cmp::Ordering;

/// Represent a fixture ratio with a nonzero integer denominator.
fn q(n: i64, d: i64) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Construct a nonnegative exact square root for the independently derived seam coordinates.
fn root(n: i64) -> Real {
    Real::from(n).sqrt().unwrap()
}

/// Form a represented point from three integer coordinates.
fn pi(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// R = 3, r = 1 about the z axis through `center`.
fn torus(center: Point3) -> Surface {
    Surface::torus(
        center,
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        3.into(),
        1.into(),
    )
    .unwrap()
}

/// Require tensor-backed curves with unavailable authored pcurves and evaluate both ends of each piece.
fn ends(result: SurfaceSurfaceIntersection) -> Vec<GeometricPoint3> {
    let pieces = match result {
        SurfaceSurfaceIntersection::Curves(curves) => curves,
        SurfaceSurfaceIntersection::Curve(curve) => vec![*curve],
        other => panic!("curve pieces required, found {other:?}"),
    };
    for piece in &pieces {
        assert_eq!(piece.curve().kind(), Curve3Kind::TensorImage);
        assert!(matches!(
            piece.first_pcurve().materialize(),
            Err(GeometryError::UnsupportedIntersection)
        ));
        assert!(matches!(
            piece.second_pcurve().materialize(),
            Err(GeometryError::UnsupportedIntersection)
        ));
    }
    pieces
        .iter()
        .flat_map(|piece| {
            let curve = piece.curve();
            [
                curve.point_at(curve.domain().start()).unwrap(),
                curve.point_at(curve.domain().end()).unwrap(),
            ]
        })
        .collect()
}

/// Number of piece ends at the exact point (x, y, z).
fn count(ends: &[GeometricPoint3], x: &Real, y: &Real, z: &Real) -> usize {
    ends.iter()
        .filter(|point| {
            [(Vector3::x(), x), (Vector3::y(), y), (Vector3::z(), z)]
                .into_iter()
                .all(|(axis, value)| {
                    point.compare_linear_form(&axis, value).unwrap() == Ordering::Equal
                })
        })
        .count()
}

/// Each seam crossing joins exactly two pieces from adjacent patches.
fn assert_junction(ends: &[GeometricPoint3], x: Real, y: Real, z: Real) {
    assert_eq!(count(ends, &x, &y, &z), 2);
}

/// The unit sphere about (4, 0, 0): on θ = 0, (cos φ - 1)^2 + sin^2 φ = 1
/// gives cos φ = 1/2, the points (7/2, 0, ±√3/2); on φ = 0,
/// |4(cos θ, sin θ) - (4, 0)|^2 = 1 gives cos θ = 31/32, (31/8, ±√63/8, 0).
#[test]
fn off_axis_sphere_crosses_known_torus_seams() {
    let sphere = Surface::sphere(
        pi(4, 0, 0),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        1.into(),
    )
    .unwrap();
    let torus = torus(Point3::origin());
    let forward = ends(torus.intersect_surface(&sphere).unwrap());
    let reverse = ends(sphere.intersect_surface(&torus).unwrap());
    assert_eq!(forward.len(), reverse.len());
    for ends in [forward, reverse] {
        let z = (root(3) / Real::from(2)).unwrap();
        assert_junction(&ends, q(7, 2), Real::zero(), z.clone());
        assert_junction(&ends, q(7, 2), Real::zero(), -z);
        let y = (root(63) / Real::from(8)).unwrap();
        assert_junction(&ends, q(31, 8), y.clone(), Real::zero());
        assert_junction(&ends, q(31, 8), -y, Real::zero());
    }
}

/// The (3, 1) torus at the origin and the parallel but off-axis (1, 1/2)
/// torus at (3, 0, 1) are sectioned through the atlas. In the plane y = 0 the
/// tube circle (x - 3)^2 + z^2 = 1 meets the small torus's circles about
/// (4, 1) and (2, 1) (radius 1/2) along x + z = 35/8 and z = x - 13/8, at
/// ((59 ± √7)/16, 0, (11 ∓ √7)/16) and ((37 ± √7)/16, 0, (11 ± √7)/16). Each
/// lies on the y = 0 atlas seam, so two adjacent pieces locate it; a point of
/// the large torus off the small one is located on no piece.
#[test]
fn non_coaxial_torus_pairs_cross_known_seam_points() {
    let small = Surface::torus(
        pi(3, 0, 1),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        1.into(),
        q(1, 2),
    )
    .unwrap();
    let curves = match torus(Point3::origin()).intersect_surface(&small).unwrap() {
        SurfaceSurfaceIntersection::Curves(curves) => curves,
        other => panic!("atlas pieces required, found {other:?}"),
    };
    let located = |point: &Point3| {
        curves
            .iter()
            .map(|piece| match piece.curve().parameters_of(point).unwrap() {
                CurveParameterLocation::Parameters(found) => found.len(),
                CurveParameterLocation::None => 0,
                other => panic!("expected isolated visits on a regular seam: {other:?}"),
            })
            .sum::<usize>()
    };
    let r7 = root(7);
    let sixteenth = |value: Real| (value / Real::from(16)).unwrap();
    for sign in [Real::one(), -Real::one()] {
        let offset = &sign * &r7;
        for point in [
            Point3::new(
                sixteenth(Real::from(59) + &offset),
                0.into(),
                sixteenth(Real::from(11) - &offset),
            ),
            Point3::new(
                sixteenth(Real::from(37) + &offset),
                0.into(),
                sixteenth(Real::from(11) + &offset),
            ),
        ] {
            assert_eq!(located(&point), 2);
        }
    }
    assert_eq!(located(&pi(4, 0, 0)), 0);
}

/// The 45-degree cone (x - 1)^2 + y^2 = (4 - z)^2 opening down from
/// (1, 0, 4), off the torus axis. On θ = π, x = -(3 + c) and z = s give
/// 4 + c = 4 - s, so c = -s: the points (-3 ∓ √2/2, 0, ∓√2/2).
#[test]
fn off_axis_downward_cone_crosses_known_torus_seams() {
    let cone = Surface::cone(
        pi(1, 0, 4),
        Vector3::x(),
        -Vector3::y(),
        -Vector3::z(),
        (Real::pi() / Real::from(4)).unwrap(),
    )
    .unwrap();
    let ends = ends(torus(Point3::origin()).intersect_surface(&cone).unwrap());
    let half = (root(2) / Real::from(2)).unwrap();
    assert_junction(&ends, Real::from(-3) - &half, Real::zero(), -half.clone());
    assert_junction(&ends, Real::from(-3) + &half, Real::zero(), half);
}

/// Separate a unit sphere centered at x = 9 from a torus with maximum x = 4.
#[test]
fn distant_sphere_gives_a_complete_empty_result() {
    let far = Surface::sphere(
        pi(9, 0, 0),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        1.into(),
    )
    .unwrap();
    assert!(matches!(
        torus(Point3::origin()).intersect_surface(&far).unwrap(),
        SurfaceSurfaceIntersection::None
    ));
}

/// Non-coaxial torus pairs with exact disjointness certificates: the
/// (R, r) = (3, 1) torus at the origin and a tilted (1, 1/2) torus whose
/// bounding ball (radius 3/2) is separated from the first ball (radius 4),
/// lies above the first torus's slab |z| <= 1, or lies inside its central
/// hole of radius 2. Each pair returns the exact empty result in both orders.
#[test]
fn certifiably_disjoint_non_coaxial_tori_do_not_meet() {
    let tilted = |center: Point3| {
        Surface::torus(
            center,
            Vector3::new([q(3, 5), 0.into(), q(4, 5)]),
            Vector3::y(),
            Vector3::new([q(-4, 5), 0.into(), q(3, 5)]),
            1.into(),
            q(1, 2),
        )
        .unwrap()
    };
    // Separated balls: |c| = 6 > 4 + 3/2 (and no slab or hole certificate
    // applies at (0, 6, 0)). Above the slab: at (2, 0, 3), |z| = 3 > 1 + 3/2
    // while the centers are only √13 apart and 2 off the axis. In the hole:
    // the center is on the axis and 0 + 3/2 < 3 - 1.
    for center in [pi(0, 6, 0), pi(2, 0, 3), Point3::origin()] {
        let other = tilted(center);
        assert!(matches!(
            torus(Point3::origin()).intersect_surface(&other).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
        assert!(matches!(
            other.intersect_surface(&torus(Point3::origin())).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
    }
    // Touching balls are not a certificate (|c| = 11/2 = 4 + 3/2), so this
    // pair is sectioned through the atlas. The tilted torus reaches toward -x
    // by at most R |(-x)_perp| + r = 3/5 + 1/2, so its points have x >= 22/5
    // > 4 >= every x of the large torus: the atlas returns the empty set.
    assert!(matches!(
        torus(Point3::origin())
            .intersect_surface(&tilted(Point3::new(q(11, 2), 0.into(), 0.into())))
            .unwrap(),
        SurfaceSurfaceIntersection::None
    ));
}

/// The (3, 1) torus at the origin and the equal torus at (1, 0, 1), formerly
/// a typed refusal (and about 150 s before seam merging used the atlas's
/// patch contacts). In y = 0 the tube circles about (3, 0) and (4, 1) meet on
/// x + z = 4 at (3, 0, 1) and (4, 0, 0); those about (-3, 0) and (-2, 1) meet
/// on x + z = -2 at (-2, 0, 0) and (-3, 0, 1). Each lies on some piece.
#[test]
fn non_coaxial_equal_tori_cross_known_points() {
    let off_axis = Surface::torus(
        pi(1, 0, 1),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        3.into(),
        1.into(),
    )
    .unwrap();
    let SurfaceSurfaceIntersection::Curves(pieces) = torus(Point3::origin())
        .intersect_surface(&off_axis)
        .unwrap()
    else {
        panic!("atlas pieces required");
    };
    for point in [pi(3, 0, 1), pi(4, 0, 0), pi(-2, 0, 0), pi(-3, 0, 1)] {
        assert!(pieces.iter().any(|piece| matches!(
            piece.curve().parameters_of(&point).unwrap(),
            CurveParameterLocation::Parameters(visits) if !visits.is_empty()
        )));
    }
}

/// The pole of the sphere is unrelated to its center. In the torus
/// meridian the two centers are (0,4) and (3,0), five units apart.
/// Sphere radii 4 and 6 give external and internal contact at heights
/// ±4/5. At radius 5 the same two equations give two disjoint orbits.
#[test]
fn sphere_poles_do_not_restrict_torus_sections() {
    let ring = torus(Point3::origin());
    for radius in [3, 4, 5, 6, 7] {
        let sphere = Surface::sphere(
            pi(0, 0, 4),
            Vector3::y(),
            Vector3::z(),
            Vector3::x(),
            Real::from(radius),
        )
        .unwrap();
        for result in [
            ring.intersect_surface(&sphere),
            sphere.intersect_surface(&ring),
        ] {
            let circles = match result.unwrap() {
                SurfaceSurfaceIntersection::None if radius == 3 || radius == 7 => continue,
                SurfaceSurfaceIntersection::Circle(c) if radius == 4 || radius == 6 => vec![c],
                SurfaceSurfaceIntersection::Circles(cs) if radius == 5 => {
                    assert_eq!(cs.len(), 2);
                    assert_ne!(cs[0].start().unwrap(), cs[1].start().unwrap());
                    cs
                }
                other => panic!("unexpected section for sphere radius {radius}: {other:?}"),
            };
            for circle in circles {
                assert_eq!(circle.kind(), Curve3Kind::CircleArc);
                assert_eq!(circle.domain().start().try_real(), Some(&Real::zero()));
                assert_eq!(circle.domain().end().try_real(), Some(&Real::tau()));
                let start = circle.start().unwrap();
                assert_eq!(start.y, Real::zero());
                if radius != 5 {
                    let (r, z) = if radius == 4 { (12, 4) } else { (18, -4) };
                    assert_eq!(start, Point3::new(q(r, 5), Real::zero(), q(z, 5)));
                }
                for support in [&ring, &sphere] {
                    assert!(matches!(
                        support.intersect_curve(&circle).unwrap(),
                        CurveSurfaceIntersection::Contained
                    ));
                }
            }
        }
    }
}
