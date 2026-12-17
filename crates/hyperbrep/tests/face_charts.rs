//! Public chart availability and native replay of sphere and revolution trims.

use hyperbrep::{
    ArchiveLimits, GeometryError, Matrix4, Point3, RawModel, Real, SolidPointLocation,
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

/// The line (1, t, 0), −1 ≤ t ≤ 1, sweeps a quarter turn. Both halves
/// contain (3/4, 3/4), at t = ±sqrt(1/8). Reversal and an interior knot
/// must preserve this overlap, even after native reconstruction.
#[test]
fn folded_quarter_turn_survives_native_replay() {
    use hyperbrep::{Curve3, Vector3, WorkBudget};
    use hypercurve::{Curve2, CurvePath2, LineSeg2, Point2, RegionPointLocation};
    use hypersolve::work_budget::{CancellationToken, WorkKind, with_cancellable_budget};
    let square = [(-4, -4), (4, -4), (4, 4), (-4, 4)].map(|(x, y)| Point2::from_values(x, y));
    let path = CurvePath2::try_new(
        (0..4)
            .map(|i| {
                Curve2::from(
                    LineSeg2::try_new(square[i].clone(), square[(i + 1) % 4].clone()).unwrap(),
                )
            })
            .collect(),
    )
    .unwrap();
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
