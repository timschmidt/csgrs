//! Public chart availability and native replay of partitioned spherical faces.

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
