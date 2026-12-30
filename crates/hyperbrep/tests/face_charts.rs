//! Public chart availability and replay of sphere, revolution and extrusion trims.

use hyperbrep::{
    ArchiveLimits, Curve3, GeometryError, Matrix4, Point3, RawModel, Real, SolidPointLocation,
    Vector3,
    boolean::{self, FacePairTrim},
    builder,
};

/// A non-axial spherical circle clipped by a box wall has only the wall
/// chart. Swapping operands must exchange which chart can be materialized.
#[test]
fn plane_only_chart_is_visible_to_callers() {
    let sphere = builder::sphere(2.into()).unwrap();
    let block = builder::cuboid(
        Point3::new(1.into(), 1.into(), (-3).into()),
        Point3::new(3.into(), 3.into(), 3.into()),
    )
    .unwrap();
    for sphere_first in [true, false] {
        let (a, b) = if sphere_first {
            (&sphere, &block)
        } else {
            (&block, &sphere)
        };
        let graph =
            boolean::intersection_graph(a.bodies().next().unwrap(), b.bodies().next().unwrap())
                .unwrap();
        let mut fragments = 0;
        for pair in graph.intersections() {
            if let FacePairTrim::SurfaceCurveFragments(traces) = pair.trim() {
                for trace in traces {
                    let (sphere, plane) = if sphere_first {
                        (trace.first_pcurve(), trace.second_pcurve())
                    } else {
                        (trace.second_pcurve(), trace.first_pcurve())
                    };
                    assert!(plane.is_available());
                    assert!(plane.materialize().is_ok());
                    assert!(!sphere.is_available());
                    assert!(matches!(
                        sphere.materialize(),
                        Err(GeometryError::UnsupportedIntersection)
                    ));
                    fragments += 1;
                }
            }
        }
        assert_eq!(fragments, graph.trimmed_curve_fragments());
        assert!(fragments >= 2);
    }
}

/// Four conical wall sectors meet a sphere with opposite longitude.
/// The joined latitude must still validate after dropping live certificates.
#[test]
fn mirrored_latitude_partition_survives_replay() {
    let frustum = builder::cone_frustum(4.into(), 2.into(), 2.into()).unwrap();
    let sphere = builder::sphere(3.into())
        .unwrap()
        .transformed(&Matrix4::affine_translation([0.into(), 0.into(), 4.into()]))
        .unwrap();
    for sphere_first in [true, false] {
        let (a, b) = if sphere_first {
            (&sphere, &frustum)
        } else {
            (&frustum, &sphere)
        };
        let graph =
            boolean::intersection_graph(a.bodies().next().unwrap(), b.bodies().next().unwrap())
                .unwrap();
        let partition = if sphere_first {
            graph.partition_first_faces()
        } else {
            graph.partition_second_faces()
        }
        .unwrap();
        assert_eq!(partition.partitions().len(), 1);
        let json = partition.model().to_json().unwrap();
        let cold = RawModel::from_json(&json, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(cold.to_json().unwrap(), json);
        assert_eq!(cold.faces().count(), 2);
        let body = cold.solids().next().unwrap();
        assert_eq!(body.volume().unwrap(), Real::from(36) * Real::pi());
        for (z, expected) in [
            (0, SolidPointLocation::Outside),
            (1, SolidPointLocation::Boundary),
            (4, SolidPointLocation::Inside),
            (7, SolidPointLocation::Boundary),
        ] {
            assert_eq!(
                body.classify_point(&Point3::new(0.into(), 0.into(), z.into()))
                    .unwrap(),
                expected
            );
        }
    }
}

/// Tangent balls pick one known point on the radius-five sphere. The two
/// hemispheres share the equator, and the middle band includes both rims.
/// A cut must still select the same closed set after native reconstruction.
#[test]
fn tangent_points_respect_spherical_caps_and_bands() {
    let sphere = builder::sphere(5.into()).unwrap();
    for (lower, upper) in [(0, 6), (-6, 0), (-4, 4)] {
        let slab = builder::cuboid(
            Point3::new((-6).into(), (-6).into(), lower.into()),
            Point3::new(6.into(), 6.into(), upper.into()),
        )
        .unwrap();
        let cut = boolean::intersection(&sphere, &slab).unwrap();
        let json = cut.model().to_json().unwrap();
        let cold = RawModel::from_json(&json, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        for model in [cut.model(), &cold] {
            let mut faces = model
                .faces()
                .filter(|f| f.surface().kind() == hyperbrep::SurfaceKind::Sphere);
            let face = faces.next().unwrap();
            assert!(faces.next().is_none());
            for (x, y, z) in [
                (0, 0, 5),
                (0, 0, -5),
                (5, 0, 0),
                (3, 0, 4),
                (-3, 0, -4),
                (-4, 0, 3),
                (3, 4, 0),
                (0, -4, 3),
            ] {
                let other = sphere
                    .transformed(&Matrix4::affine_translation([
                        Real::from(2 * x),
                        Real::from(2 * y),
                        Real::from(2 * z),
                    ]))
                    .unwrap();
                let ball = other.model().faces().next().unwrap();
                for (a, b) in [(face, ball), (ball, face)] {
                    let pair = boolean::intersect_faces(a, b).unwrap().unwrap();
                    let trim = pair.details().trim();
                    if (lower..=upper).contains(&z) {
                        let FacePairTrim::PointContact(point) = trim else {
                            panic!(
                                "expected contact at ({x}, {y}, {z}) in [{lower}, {upper}], got {trim:?}"
                            );
                        };
                        assert_eq!(point, &Point3::new(x.into(), y.into(), z.into()));
                    } else {
                        assert!(matches!(trim, FacePairTrim::NoContact), "{trim:?}");
                    }
                }
            }
        }
    }
}

/// The subtracted sphere is centered at z = 6 and enters the first
/// sphere below z = 3. Its reversed face keeps the south pole at z = 1.
#[test]
fn reversed_cap_keeps_the_pole_inside_the_minuend() {
    let sphere = builder::sphere(5.into()).unwrap();
    let shifted = |z: i32| {
        sphere
            .transformed(&Matrix4::affine_translation([0.into(), 0.into(), z.into()]))
            .unwrap()
    };
    let cut = boolean::difference(&sphere, &shifted(6)).unwrap();
    let cap = cut
        .model()
        .faces()
        .find(|f| f.orientation() == hyperbrep::Orientation::Reversed)
        .unwrap();
    for z in [-4, 16] {
        let other = shifted(z);
        let ball = other.model().faces().next().unwrap();
        for (a, b) in [(cap, ball), (ball, cap)] {
            let pair = boolean::intersect_faces(a, b).unwrap().unwrap();
            match pair.details().trim() {
                FacePairTrim::PointContact(point) if z == -4 => {
                    assert_eq!(point, &Point3::new(0.into(), 0.into(), 1.into()));
                }
                FacePairTrim::NoContact if z == 16 => {}
                trim => panic!("unexpected trim for center at z = {z}: {trim:?}"),
            }
        }
    }
}

/// A counterclockwise square for plane containment and hole trimming.
fn chart_square(lo: i32, hi: i32) -> hypercurve::CurvePath2 {
    use hypercurve::{Curve2, CurvePath2, LineSeg2, Point2};
    let square = [(lo, lo), (hi, lo), (hi, hi), (lo, hi)].map(|(x, y)| Point2::from_values(x, y));
    CurvePath2::try_new(
        (0..4)
            .map(|i| {
                Curve2::try_from(
                    LineSeg2::try_new(square[i].clone(), square[(i + 1) % 4].clone()).unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap()
}

#[path = "face_charts/folds.rs"]
mod folds;

/// Trace a sector counterclockwise along the outer circle, returning
/// clockwise along the inner circle. The two straight sides are rays.
fn sector_boundary([a, b, c, d]: [hypercurve::Point2; 4]) -> hypercurve::CurvePath2 {
    use hypercurve::{CircularArc2, CurvePath2, LineSeg2, Point2};
    let origin = Point2::from_values(0, 0);
    CurvePath2::try_new(vec![
        LineSeg2::try_new(a.clone(), b.clone())
            .unwrap()
            .try_into()
            .unwrap(),
        CircularArc2::try_from_center(b, c.clone(), origin.clone(), false)
            .unwrap()
            .try_into()
            .unwrap(),
        LineSeg2::try_new(c, d.clone()).unwrap().try_into().unwrap(),
        CircularArc2::try_from_center(d, a, origin, true)
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap()
}

/// Build the expected first-quadrant annulus directly from two rays and
/// two concentric quarter circles. The square lies at 72 ≤ r² ≤ 98.
fn clipped_quarter_annulus(inner: Real) -> hypercurve::CurveRegion2 {
    use hypercurve::{CurveRegion2, CurveRegionLoopRole, FillRule, Point2};
    let a = Point2::new(inner.clone(), Real::zero());
    let b = Point2::from_values(10, 0);
    let c = Point2::from_values(0, 10);
    let d = Point2::new(Real::zero(), inner);
    let perimeter = sector_boundary([a, b, c, d]);
    CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[perimeter, chart_square(6, 7)],
        &[CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole],
        &[FillRule::NonZero; 2],
    )
    .unwrap()
}

/// Require the same regularized image from either operand order after
/// native replay. Compare with an independently authored region by
/// symmetric difference to check every retained piece and the hole.
fn check_radial_turns(profile: Curve3, inner: Real) {
    use hyperbrep::SurfaceIntersectionOperand::{First, Second};

    let expected = clipped_quarter_annulus(inner);
    let plane = builder::planar_face(
        &chart_square(-12, 12),
        &[chart_square(6, 7)],
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let plane = plane.faces().next().unwrap();
    // The cubic turns need solver work. Linear spline spans can finish
    // with no charged refinements or promotions.
    let cubic = profile.rational_bezier_geometry().is_some();
    for profile in [profile.reversed().unwrap(), profile] {
        let patch = builder::revolution_patch(
            profile,
            Point3::origin(),
            Vector3::z(),
            Real::zero(),
            (Real::pi() / Real::from(2)).unwrap(),
        )
        .unwrap();
        let json = patch.model().to_json().unwrap();
        let replay = RawModel::from_json(&json, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(replay.to_json().unwrap(), json);
        let face = replay.faces().next().unwrap();
        if cubic {
            let denied = hyperbrep::OperationContext::strict(hyperbrep::WorkBudget::ZERO)
                .evaluate(|| boolean::intersect_faces(face, plane));
            assert_eq!(denied.result.unwrap_err().limit(), 0);
        }
        for (a, b, plane_side) in [(face, plane, Second), (plane, face, First)] {
            let pair = boolean::intersect_faces(a, b).unwrap().unwrap();
            let FacePairTrim::SurfaceRegion {
                parameterized_on,
                region,
                covers_contained_face: false,
            } = pair.details().trim()
            else {
                panic!("expected the perforated quarter annulus")
            };
            assert_eq!(*parameterized_on, plane_side);
            assert_eq!(region.boundary_loops().len(), 2);
            assert!(
                region
                    .boolean_region(&expected, hypercurve::BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
        }
    }
}

/// The radius 8 + 2t(4t−3)² covers `[8,10]` three times, turning at
/// 1/4 and 3/4. A spline with nonuniform knot spacing has the same image.
#[test]
fn repeated_radial_sheets_keep_one_hole() {
    let point = |x: i32| Point3::new(x.into(), 0.into(), 0.into());
    let cubic =
        Curve3::rational_bezier([8, 14, 4, 10].map(point).to_vec(), vec![Real::one(); 4]).unwrap();
    let spline = Curve3::nurbs(
        1,
        [8, 10, 8, 10].map(point).to_vec(),
        vec![Real::one(); 4],
        [2, 2, 3, 5, 9, 9].map(Real::from).to_vec(),
    )
    .unwrap();
    for profile in [cubic, spline] {
        check_radial_turns(profile, Real::from(8));
    }
}

/// The radius 8 + 18t − 54t² + 38t³ turns at (9 ± 2√6)/19.
/// The minimum is (3050 − 192√6)/361, below both endpoints.
/// Weights 2^i substitute 2t/(1+t), preserving the image.
#[test]
fn repeated_radial_sheets_keep_the_algebraic_minimum() {
    let points = [8, 14, 2, 10].map(|x| Point3::new(Real::from(x), 0.into(), 0.into()));
    let inner = ((Real::from(3050) - Real::from(192) * Real::from(6).sqrt().unwrap())
        / Real::from(361))
    .unwrap();
    for weights in [[1, 1, 1, 1], [1, 2, 4, 8]] {
        let profile =
            Curve3::rational_bezier(points.to_vec(), weights.map(Real::from).to_vec()).unwrap();
        check_radial_turns(profile, inner.clone());
    }
}

/// The line (1, t, 0), −1 ≤ t ≤ 1, sweeps a quarter turn. Both halves
/// contain (3/4, 3/4), at t = ±sqrt(1/8). Reversal and an interior knot
/// must preserve this overlap, even after native reconstruction.
#[test]
fn folded_quarter_turn_survives_native_replay() {
    use hyperbrep::WorkBudget;
    use hypercurve::{Point2, RegionPointLocation};
    use hypersolve::work_budget::{CancellationToken, WorkKind, with_cancellable_budget};
    let path = chart_square(-4, 4);
    let plane =
        builder::planar_face(&path, &[], Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let plane = plane.faces().next().unwrap();
    let point = |y: i32| Point3::new(1.into(), y.into(), 0.into());
    let line = Curve3::line(point(-1), point(1)).unwrap();
    let bezier =
        Curve3::rational_bezier(vec![point(-1), point(0), point(1)], vec![Real::one(); 3]).unwrap();
    let spline = Curve3::nurbs(
        1,
        vec![point(-1), point(0), point(1)],
        vec![Real::one(); 3],
        [2, 2, 5, 9, 9].map(Real::from).to_vec(),
    )
    .unwrap();
    for profile in [line.reversed().unwrap(), line, bezier, spline] {
        let patch = builder::revolution_patch(
            profile,
            Point3::origin(),
            Vector3::z(),
            0.into(),
            (Real::pi() / Real::from(2)).unwrap(),
        )
        .unwrap();
        let json = patch.model().to_json().unwrap();
        let cold = RawModel::from_json(&json, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        let face = cold.faces().next().unwrap();
        let token = CancellationToken::new();
        token.cancel();
        let denied = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            boolean::intersect_faces(plane, face)
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
        for (a, b) in [(plane, face), (face, plane)] {
            let pair = boolean::intersect_faces(a, b).unwrap().unwrap();
            let FacePairTrim::SurfaceRegion {
                region,
                covers_contained_face: true,
                ..
            } = pair.details().trim()
            else {
                panic!("expected complete quarter turn")
            };
            for (n, expected) in [
                (2, RegionPointLocation::Outside),
                (3, RegionPointLocation::Inside),
                (4, RegionPointLocation::Boundary),
            ] {
                let x = (Real::from(n) / Real::from(4)).unwrap();
                assert_eq!(
                    region
                        .classify_point(&Point2::new(x.clone(), x).into())
                        .unwrap(),
                    expected
                );
            }
        }
    }
}

/// Cut a two-visit extrusion by x = 0. The profile satisfies
/// x = 3(4t − 1)(4t − 3), y = x(2t − 1), z = 3d(4t − 1).
/// Thus both visits have y = 0, with anchor heights 0 and 6d.
fn crossing_profile(d: i32) -> Curve3 {
    let controls = [(9, -9, -3), (-7, 13, 1), (-7, -13, 5), (9, 9, 9)]
        .map(|(x, y, z)| Point3::new(x.into(), y.into(), (z * d).into()));
    Curve3::rational_bezier(controls.to_vec(), vec![Real::one(); 4]).unwrap()
}

/// The cutter keeps heights `[1,11]` and the displacement is 2v,
/// −1 ≤ v ≤ 4. Each surviving interval needs its own profile value.
/// Check the ordered (parameter, anchor height) pairs before and after
/// native replay, including both operand orders.
fn check_generator_visits(profile: Curve3, visits: [(Real, i32); 2]) {
    use hyperbrep::{SurfaceSurfaceIntersection, boolean::FacePairRelation};
    use hypercurve::{Curve2, CurvePath2, LineSeg2, Point2};
    let corners = [(-2, 1), (2, 1), (2, 11), (-2, 11)].map(|(y, z)| Point2::from_values(y, z));
    let path = CurvePath2::try_new(
        (0..4)
            .map(|i| {
                Curve2::try_from(
                    LineSeg2::try_new(corners[i].clone(), corners[(i + 1) % 4].clone()).unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap();
    let plane =
        builder::planar_face(&path, &[], Point3::origin(), Vector3::y(), Vector3::z()).unwrap();
    let plane = plane.faces().next().unwrap();
    let sheet =
        builder::extrusion_patch(profile, Vector3::z() * Real::from(2), (-1).into(), 4.into())
            .unwrap();
    let json = sheet.model().to_json().unwrap();
    let cold = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    for face in [sheet.faces().next().unwrap(), cold.faces().next().unwrap()] {
        for (first, second, plane_first) in [(plane, face, true), (face, plane, false)] {
            let result = boolean::intersect_faces(first, second).unwrap().unwrap();
            let pair = result.details();
            let FacePairRelation::Exact(SurfaceSurfaceIntersection::Lines(lines)) = pair.relation()
            else {
                panic!("two generator visits expected")
            };
            assert_eq!(lines.len(), 2);
            let FacePairTrim::SurfaceCurveFragments(traces) = pair.trim() else {
                panic!("missing generator charts {:?}", pair.trim())
            };
            assert_eq!(traces.len(), 2);
            for ((trace, line), (u, anchor)) in traces.iter().zip(lines).zip(visits.clone()) {
                let lo = 1.max(anchor - 2);
                let hi = 11.min(anchor + 8);
                assert_eq!(trace.curve().kind(), hyperbrep::Curve3Kind::Line);
                let (wall, map) = if plane_first {
                    (trace.second_pcurve(), trace.first_pcurve())
                } else {
                    (trace.first_pcurve(), trace.second_pcurve())
                };
                assert_eq!(line.point, Point3::new(0.into(), 0.into(), anchor.into()));
                assert_eq!(line.direction, Vector3::z() * Real::from(2));
                for i in 0..=2 {
                    let t = (Real::from(i) / Real::from(2)).unwrap();
                    let z = Real::from(lo) + t.clone() * Real::from(hi - lo);
                    let v = ((&z - Real::from(anchor)) / Real::from(2)).unwrap();
                    let t = t.into();
                    let spatial = trace.curve().point_at(&t).unwrap();
                    assert!(
                        spatial
                            .coincides_with(&Point3::new(0.into(), 0.into(), z.clone()).into())
                            .unwrap()
                    );
                    for (chart, surface, expected) in [
                        (wall, face.surface(), Point2::new(u.clone(), v)),
                        (map, plane.surface(), Point2::new(Real::zero(), z)),
                    ] {
                        let uv = chart.point_at(&t).unwrap();
                        assert!(uv.coincides_with(&expected.into()).unwrap());
                        assert!(
                            surface
                                .geometry()
                                .point_at(&uv)
                                .unwrap()
                                .coincides_with(&spatial)
                                .unwrap()
                        );
                    }
                }
            }
        }
    }
}

/// A transverse self-intersection gives the same anchor twice. Both
/// parameter traces must survive even though their spatial images agree.
#[test]
fn repeated_generator_anchor_preserves_both_charts() {
    check_generator_visits(
        crossing_profile(0),
        [
            ((Real::one() / Real::from(4)).unwrap(), 0),
            ((Real::from(3) / Real::from(4)).unwrap(), 0),
        ],
    );
}

/// Moving the second visit along the ruling changes its displacement
/// interval. The common spatial subsegment must keep both lifts.
#[test]
fn shifted_generator_anchors_preserve_each_displacement() {
    check_generator_visits(
        crossing_profile(1),
        [
            ((Real::one() / Real::from(4)).unwrap(), 0),
            ((Real::from(3) / Real::from(4)).unwrap(), 6),
        ],
    );
}

/// Each shared knot has two incident spans but one profile parameter.
/// Reversing the authored `[2,15]` chart sends 5 and 11 to 12 and 6.
#[test]
fn generator_anchor_keeps_one_visit_per_nurbs_knot() {
    let points = [(-1, -1), (0, 0), (1, 1), (1, -1), (0, 0), (-1, 1)]
        .map(|(x, y)| Point3::new(x.into(), y.into(), 0.into()));
    let profile = Curve3::nurbs(
        1,
        points.to_vec(),
        vec![Real::one(); 6],
        [2, 2, 5, 7, 8, 11, 15, 15].map(Real::from).to_vec(),
    )
    .unwrap();
    check_generator_visits(profile.reversed().unwrap(), [(6.into(), 0), (12.into(), 0)]);
    check_generator_visits(profile, [(5.into(), 0), (11.into(), 0)]);
}

/// The lower cutter edge is (0, 2t³ − 1, 3t). The generator at
/// u = 1/2 meets it at height 3 / cbrt(2) and exits at height 5.
/// Both chart images must evaluate at the selected lower endpoint.
#[test]
fn generator_anchor_keeps_selected_cutter_endpoint() {
    use hypercurve::{Curve2, CurvePath2, LineSeg2, Point2, RationalBezier2};
    let edge = RationalBezier2::try_new(
        [(-1, 0), (-1, 1), (-1, 2), (1, 3)]
            .map(|(x, y)| Point2::from_values(x, y))
            .to_vec(),
        vec![Real::one(); 4],
    )
    .unwrap();
    let mut curves = vec![Curve2::try_from(edge).unwrap()];
    for [(a, b), (c, d)] in [[(1, 3), (1, 5)], [(1, 5), (-1, 5)], [(-1, 5), (-1, 0)]] {
        curves.push(
            LineSeg2::try_new(Point2::from_values(a, b), Point2::from_values(c, d))
                .unwrap()
                .try_into()
                .unwrap(),
        );
    }
    let path = CurvePath2::try_new(curves).unwrap();
    let plane =
        builder::planar_face(&path, &[], Point3::origin(), Vector3::y(), Vector3::z()).unwrap();
    let cutter = plane.faces().next().unwrap();
    let profile = Curve3::line(
        Point3::new((-1).into(), 0.into(), 0.into()),
        Point3::new(1.into(), 0.into(), 0.into()),
    )
    .unwrap();
    let wall = builder::extrusion_patch(profile, Vector3::z(), 0.into(), 6.into()).unwrap();
    let face = wall.faces().next().unwrap();
    // In the segment's unit chart z = 6s, so 16s³ − 1 = 0.
    let polynomial = Curve3::rational_bezier(
        [-1, -1, -1, 15]
            .map(|x| Point3::new(x.into(), 0.into(), 0.into()))
            .to_vec(),
        vec![Real::one(); 4],
    )
    .unwrap();
    let hyperbrep::CurveParameterLocation::Parameters(roots) =
        polynomial.parameters_of(Point3::origin()).unwrap()
    else {
        panic!("expected an isolated root")
    };
    assert_eq!(roots.len(), 1);
    let denied = hyperbrep::OperationContext::strict(hyperbrep::WorkBudget::ZERO)
        .evaluate(|| boolean::intersect_faces(face, cutter));
    assert_eq!(denied.result.unwrap_err().limit(), 0);
    for (a, b) in [(face, cutter), (cutter, face)] {
        let pair = boolean::intersect_faces(a, b).unwrap().unwrap();
        let FacePairTrim::SurfaceCurveFragments(traces) = pair.details().trim() else {
            panic!("missing generator segment {:?}", pair.details().trim())
        };
        let [trace] = traces.as_slice() else {
            panic!("expected a single interval")
        };
        let domain = trace.curve().domain();
        assert!(domain.start().try_real().is_none());
        assert_eq!(
            domain.start().compare(&roots[0]).unwrap(),
            std::cmp::Ordering::Equal
        );
        let start = trace.curve().point_at(domain.start()).unwrap();
        let end = trace.curve().point_at(domain.end()).unwrap();
        assert!(
            end.coincides_with(&Point3::new(0.into(), 0.into(), 5.into()).into())
                .unwrap()
        );
        let reverse = trace.reversed().unwrap();
        assert!(
            reverse
                .curve()
                .point_at(reverse.curve().domain().end())
                .unwrap()
                .coincides_with(&start)
                .unwrap()
        );
        for (n, order) in [
            (2, std::cmp::Ordering::Greater),
            (3, std::cmp::Ordering::Less),
        ] {
            assert_eq!(
                start
                    .compare_linear_form(&Vector3::z(), &Real::from(n))
                    .unwrap(),
                order
            );
        }
        for (chart, operand) in [(trace.first_pcurve(), a), (trace.second_pcurve(), b)] {
            let uv = chart.point_at(domain.start()).unwrap();
            let image = chart.materialize().unwrap();
            let cut = image.curve().parameter_domain().start();
            assert_eq!(
                image
                    .spatial_parameter_at(cut)
                    .unwrap()
                    .compare(domain.start())
                    .unwrap(),
                std::cmp::Ordering::Equal
            );
            assert!(
                image
                    .curve()
                    .point_at(cut)
                    .unwrap()
                    .coincides_with(&uv)
                    .unwrap()
            );
            assert!(
                operand
                    .surface()
                    .geometry()
                    .point_at(&uv)
                    .unwrap()
                    .coincides_with(&start)
                    .unwrap()
            );
        }
    }
}

/// Diagonal cuts turn the corners of an interior square into boundary
/// junctions. Each side must split its own triangular descendant. After
/// replay each original triangle has areas four and twelve on its two sides.
#[test]
fn prior_diagonals_separate_the_sides_of_a_closed_square() {
    use hyperbrep::{Surface, SurfaceIntersectionOperand, SurfaceSurfaceIntersection};
    let sheet = builder::planar_face(
        &chart_square(0, 8),
        &[],
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let source = sheet.faces().next().unwrap();
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let point = |(x, y): (i32, i32)| Point3::new(x.into(), y.into(), Real::zero());
    let sections = [
        ((2, 2), (6, 2)),
        ((6, 2), (6, 6)),
        ((6, 6), (2, 6)),
        ((2, 6), (2, 2)),
        ((0, 0), (8, 8)),
        ((0, 8), (8, 0)),
    ]
    .map(|(a, b)| {
        let wall =
            Surface::extrusion(Curve3::line(point(a), point(b)).unwrap(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Curve(section) = plane.intersect_surface(&wall).unwrap()
        else {
            panic!("one bounded section per wall")
        };
        *section
    });
    let cut = source
        .split_by_surface_curves(&sections, SurfaceIntersectionOperand::First)
        .unwrap();
    assert_eq!(cut.details().traces().len(), 6);
    let mut sides = 0;
    for trace in cut.details().traces().filter(|t| t.source_index() < 4) {
        assert_eq!(trace.splits().len(), 1);
        let step = trace.splits().next().unwrap();
        assert!(step.open().is_some());
        assert_eq!(
            step.model().faces().count(),
            step.source_model().faces().count() + 1
        );
        sides += 1;
    }
    assert_eq!(sides, 4);
    let json = cut.model().to_json().unwrap();
    let replay = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replay.to_json().unwrap(), json);
    let mut small = 0;
    assert_eq!(replay.faces().len(), 8);
    for face in replay.faces() {
        assert_eq!(face.inner().len(), 0);
        let area = face.area().unwrap();
        if area == Real::from(4) {
            small += 1;
        } else {
            assert_eq!(area, Real::from(12));
        }
    }
    assert_eq!(small, 4);
}
