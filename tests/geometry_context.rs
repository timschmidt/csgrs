//! Explicit policy propagation, local certainty and strict reuse across modeling boundaries.

#[path = "support/uncertainty.rs"]
/// Shared terminal fixture retaining unresolved equality for policy-sensitive tests.
mod uncertainty;

use csgrs::{GeometryCertainty, GeometryContext, Real, TriangleMesh, solid};
use hyperlattice::{Matrix4, Point3, Vector3};

/// Explicit strict decision context used before and after qualified operations.
const STRICT: GeometryContext = GeometryContext::STRICT;
/// Context permitting the terminal interpretation, without assuming every result consumes it.
const APPROXIMATE: GeometryContext = GeometryContext::APPROXIMATE_512;

/// Keeps the trigonometric zero identity unresolved using the shared finite-terminal fixture.
fn unresolved_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one())
}

/// Makes two unreferenced positions whose X/Z ordering depends on unresolved zero.
/// This is a bounds/query fixture, not a closed triangle solid.
fn uncertain_bounds() -> TriangleMesh {
    let a = Real::e().sin();
    let b = &a + unresolved_zero();
    TriangleMesh::new(
        vec![
            Point3::new(a.clone(), Real::zero(), a),
            Point3::new(b.clone(), Real::one(), b),
        ],
        Vec::new(),
    )
}

#[test]
/// Requires bounds/centering/floating and adapter paths to retain consumed terminal certainty.
/// A later strict bounds query must still fail rather than reuse inadmissible evidence.
fn bounds_and_positioning_propagate_policy_and_certainty() {
    let mesh = uncertain_bounds();
    assert!(solid::bounding_box(&mesh).is_err());
    assert!(solid::center(&mesh).is_err());
    assert!(solid::float(&mesh).is_err());
    let bounds = solid::bounding_box_with_context(&mesh, APPROXIMATE).unwrap();
    assert_eq!(bounds.certainty, GeometryCertainty::Approximate512Consumed);
    for positioned in [
        solid::center_with_context(&mesh, APPROXIMATE).unwrap(),
        solid::float_with_context(&mesh, APPROXIMATE).unwrap(),
    ] {
        assert_eq!(
            positioned.certainty,
            GeometryCertainty::Approximate512Consumed
        );
        assert_eq!(positioned.value.positions.len(), 2);
    }
    assert!(solid::bounding_box_with_context(&mesh, STRICT).is_err());

    let adapted = csgrs::adapter::RawTriangleMesh::from_native(mesh);
    assert!(adapted.bounding_box().is_err());
    assert_eq!(
        adapted
            .bounding_box_with_context(APPROXIMATE)
            .unwrap()
            .certainty,
        GeometryCertainty::Approximate512Consumed
    );
    assert_eq!(
        adapted.center_with_context(APPROXIMATE).unwrap().certainty,
        GeometryCertainty::Approximate512Consumed
    );
}

#[test]
/// Rejects unresolved/terminal-zero scales while preserving certified valid reflections/rotation.
/// Checks geometric closure separately from each operation's local certainty.
fn transformation_policy_does_not_allow_collapsed_geometry() {
    let mesh = solid::cube(Real::one()).expect("valid primitive fixture");
    let zero = unresolved_zero();
    assert!(
        solid::scale_with_context(&mesh, zero.clone(), Real::one(), Real::one(), STRICT)
            .is_err()
    );
    assert!(matches!(
        solid::scale_with_context(&mesh, zero, Real::one(), Real::one(), APPROXIMATE),
        Err(csgrs::errors::ValidationError::InvalidArguments)
    ));
    let mirror = hypermesh::Plane::axis_aligned(0, Real::zero());
    for context in [STRICT, APPROXIMATE] {
        for outcome in [
            solid::transform_with_context(
                &mesh,
                &Matrix4::affine_nonuniform_scale([-Real::one(), Real::one(), Real::one()]),
                context,
            )
            .unwrap(),
            solid::scale_with_context(&mesh, -Real::one(), Real::one(), Real::one(), context)
                .unwrap(),
            solid::mirror_with_context(&mesh, &mirror, context).unwrap(),
            solid::rotate_with_context(
                &mesh,
                Real::zero(),
                Real::zero(),
                Real::from(90),
                context,
            )
            .unwrap(),
        ] {
            assert_eq!(outcome.certainty, GeometryCertainty::Certified);
            assert!(
                outcome
                    .value
                    .has_paired_geometric_edges(&context.mesh_context())
                    .unwrap()
                    .value
            );
        }
    }
}

#[test]
/// Distinguishes point-set hull terminal equality from represented-set Minkowski behavior.
/// Also checks boundary membership and polyline hit-count qualification; these
/// assertions do not independently establish complete hull/sum set equality.
fn hulls_and_queries_accept_terminal_equality() {
    let cube = solid::cube(Real::one()).expect("valid primitive fixture");
    let mut positions = cube.positions.to_vec();
    positions.push(Point3::new(unresolved_zero(), Real::zero(), Real::zero()));
    let mesh = TriangleMesh::new(positions, cube.triangles.to_vec());
    assert!(solid::convex_hull(&mesh).is_err());
    let hull = solid::convex_hull_with_context(&mesh, APPROXIMATE).unwrap();
    assert_eq!(hull.certainty, GeometryCertainty::Approximate512Consumed);
    assert!(hull.value.has_paired_indexed_edges().unwrap());
    assert!(solid::minkowski_hull_with_context(&mesh, &cube, STRICT).is_err());
    let sum = solid::minkowski_hull_with_context(&mesh, &cube, APPROXIMATE).unwrap();
    assert_eq!(sum.certainty, GeometryCertainty::Approximate512Consumed);
    assert!(sum.value.has_paired_indexed_edges().unwrap());

    // The represented-set sum ignores this same unreferenced symbolic position.
    // Retain the old point-set fixture above under its explicit operation name.
    for context in [STRICT, APPROXIMATE, STRICT] {
        let sum = solid::minkowski_sum_with_context(&mesh, &cube, context).unwrap();
        assert_eq!(sum.certainty, GeometryCertainty::Certified);
        assert!(
            sum.value
                .has_paired_geometric_edges(&context.mesh_context())
                .unwrap()
                .value
        );
    }

    let half = (Real::one() / Real::from(2)).unwrap();
    let point = Point3::new(unresolved_zero(), half.clone(), half.clone());
    assert!(solid::contains_point(&cube, &point).is_err());
    let inside = solid::contains_point_with_context(&cube, &point, APPROXIMATE).unwrap();
    assert_eq!(
        inside.value,
        solid::contains_point(&cube, &Point3::new(Real::zero(), half.clone(), half.clone()))
            .unwrap()
    );
    assert_eq!(inside.certainty, GeometryCertainty::Approximate512Consumed);
    let line = [
        Point3::new(Real::from(-1), half.clone(), half.clone()),
        point,
        Point3::new(Real::from(2), half.clone(), half),
    ];
    assert!(solid::polyline_intersections(&cube, &line).is_err());
    let hits = solid::polyline_intersections_with_context(&cube, &line, APPROXIMATE).unwrap();
    assert_eq!(hits.certainty, GeometryCertainty::Approximate512Consumed);
    assert_eq!(hits.value.len(), 2);
}

#[test]
/// Checks qualified distribution reuse cannot satisfy strict calls and retains arc output counts.
fn distributions_do_not_reuse_approximate_results_for_strict_calls() {
    let cube = solid::cube(Real::one()).expect("valid primitive fixture");
    let step = Real::one() + unresolved_zero();
    assert!(
        solid::distribute_grid_with_context(&cube, 1, 2, step.clone(), Real::one(), STRICT)
            .is_err()
    );
    for outcome in [
        solid::distribute_grid_with_context(
            &cube,
            1,
            2,
            step.clone(),
            Real::one(),
            APPROXIMATE,
        )
        .unwrap(),
        solid::distribute_linear_with_context(
            &cube,
            2,
            Vector3::x(),
            step.clone(),
            APPROXIMATE,
        )
        .unwrap(),
    ] {
        assert_eq!(outcome.certainty, GeometryCertainty::Approximate512Consumed);
        assert!(outcome.value.has_paired_indexed_edges().unwrap());
    }
    let replay = solid::distribute_grid_with_context(
        &cube,
        1,
        2,
        step.clone(),
        Real::one(),
        APPROXIMATE,
    )
    .unwrap();
    assert_eq!(replay.certainty, GeometryCertainty::Approximate512Consumed);
    assert!(
        solid::distribute_grid_with_context(&cube, 1, 2, step, Real::one(), STRICT).is_err()
    );
    let arc = solid::distribute_arc_with_context(
        &cube,
        4,
        Real::from(4),
        Real::zero(),
        Real::from(270),
        APPROXIMATE,
    )
    .unwrap();
    assert_eq!(arc.value.triangles.len(), 48);
}

#[test]
/// Checks a scalar-adapter drilled block's certified Boolean result, closure and selected membership.
fn scalar_mesh_booleans_expose_context_without_losing_certainty() {
    use csgrs::adapter::TriangleMeshF64;
    let body = TriangleMeshF64::cuboid(12.0, 12.0, 4.0).unwrap();
    let drill = TriangleMeshF64::cylinder(2.0, 6.0, 16)
        .unwrap()
        .translate(6.0, 6.0, -1.0)
        .unwrap();
    assert!(
        body.difference(&drill)
            .unwrap()
            .native()
            .has_paired_indexed_edges()
            .unwrap()
    );
    for context in [STRICT, APPROXIMATE] {
        let result = body.difference_with_context(&drill, context).unwrap();
        assert_eq!(result.certainty, GeometryCertainty::Certified);
        let topology = result
            .value
            .native()
            .has_paired_geometric_edges(&STRICT.mesh_context())
            .unwrap();
        assert_eq!(topology.certainty, hypermesh::MeshCertainty::Certified);
        assert!(topology.value);
        for (coordinates, expected) in
            [([1, 1, 2], true), ([6, 6, 2], false), ([-1, 6, 2], false)]
        {
            let [x, y, z] = coordinates.map(Real::from);
            let membership = solid::contains_point_with_context(
                result.value.native(),
                &Point3::new(x, y, z),
                STRICT,
            )
            .unwrap();
            assert_eq!(membership.certainty, GeometryCertainty::Certified);
            assert_eq!(membership.value, expected);
        }
    }
}

#[test]
/// Requires strict/terminal/strict Boolean calls to preserve the unresolved source distinction.
/// The terminal difference is canonical empty, but cannot authorize a later strict result.
fn scalar_mesh_terminal_evidence_does_not_satisfy_a_later_strict_boolean() {
    use csgrs::{adapter::TriangleMeshF64, solid::SolidExt};
    let cube = solid::cube(Real::one()).unwrap();
    let translated = cube
        .translated(unresolved_zero(), Real::zero(), Real::zero())
        .unwrap();
    let a = TriangleMeshF64::from_native(cube);
    let b = TriangleMeshF64::from_native(translated);
    assert!(a.difference_with_context(&b, STRICT).is_err());
    let approximate = a.difference_with_context(&b, APPROXIMATE).unwrap();
    assert_eq!(
        approximate.certainty,
        GeometryCertainty::Approximate512Consumed
    );
    assert!(approximate.value.native().positions.is_empty());
    assert!(approximate.value.native().triangles.is_empty());
    assert!(a.difference_with_context(&b, STRICT).is_err());
}

#[cfg(feature = "curve")]
#[test]
/// Checks uncertain slicing remains qualified/retry-sensitive and malformed flattening never succeeds empty.
fn slices_and_flattening_report_uncertainty_instead_of_empty_success() {
    let cube = solid::cube(Real::one()).expect("valid primitive fixture");
    let z = unresolved_zero();
    assert!(solid::slice_z_with_context(&cube, z.clone(), STRICT).is_err());
    let sliced = solid::slice_z_with_context(&cube, z.clone(), APPROXIMATE).unwrap();
    assert_eq!(sliced.certainty, GeometryCertainty::Approximate512Consumed);
    assert!(!sliced.value.0.is_empty());
    assert_eq!(
        solid::slice_z_with_context(&cube, z.clone(), APPROXIMATE)
            .unwrap()
            .certainty,
        GeometryCertainty::Approximate512Consumed
    );
    assert!(solid::slice_z_with_context(&cube, z, STRICT).is_err());
    let invalid = TriangleMesh::new(Vec::new(), vec![hypermesh::Triangle::new(0, 1, 2)]);
    assert!(solid::flatten_with_context(&invalid, APPROXIMATE).is_err());
    let projected = solid::flatten_with_context(&cube, APPROXIMATE).unwrap();
    assert_eq!(projected.certainty, GeometryCertainty::Certified);
    assert!(!projected.value.is_empty());
}

#[cfg(feature = "curve")]
#[test]
/// Distinguishes a terminal-qualified boundary result from certified interior membership in both policies.
fn curve_queries_preserve_boundary_and_uncertainty_distinctions() {
    let square = csgrs::curve::square(Real::one(), GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid planar fixture");
    let half = (Real::one() / Real::from(2)).unwrap();
    assert!(
        csgrs::curve::classify_xy(&square, unresolved_zero(), half.clone(), STRICT).is_err()
    );
    let boundary =
        csgrs::curve::classify_xy(&square, unresolved_zero(), half.clone(), APPROXIMATE)
            .unwrap();
    assert_eq!(boundary.value, csgrs::curve::RegionPointLocation::Boundary);
    assert_eq!(boundary.certainty, GeometryCertainty::Approximate512Consumed);
    for context in [STRICT, APPROXIMATE] {
        let inside =
            csgrs::curve::classify_xy(&square, half.clone(), half.clone(), context).unwrap();
        assert_eq!(inside.value, csgrs::curve::RegionPointLocation::Inside);
        assert_eq!(inside.certainty, GeometryCertainty::Certified);
    }
}

#[cfg(feature = "curve")]
#[test]
/// Ensures enclosing display-preview policy cannot override an explicitly selected query policy.
fn explicit_geometry_context_is_independent_of_enclosing_display_preview() {
    let square = csgrs::curve::square(Real::one(), GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid planar fixture");
    let half = (Real::one() / Real::from(2)).unwrap();
    for preview in [
        hypercurve::CurvePreviewOptions::try_strict(0.01, 0.01).unwrap(),
        hypercurve::CurvePreviewOptions::try_approximate_512(0.01, 0.01).unwrap(),
    ] {
        let strict = preview.evaluate(|| {
            csgrs::curve::classify_xy(&square, unresolved_zero(), half.clone(), STRICT)
        });
        assert!(
            strict.is_err(),
            "display preview cannot decide a STRICT query: {strict:?}"
        );
        let approximate = preview
            .evaluate(|| {
                csgrs::curve::classify_xy(
                    &square,
                    unresolved_zero(),
                    half.clone(),
                    APPROXIMATE,
                )
            })
            .unwrap();
        assert_eq!(approximate.value, csgrs::curve::RegionPointLocation::Boundary);
        assert_eq!(
            approximate.certainty,
            GeometryCertainty::Approximate512Consumed
        );
    }
}

/// The modeling wrappers retain the input index failure and carry exact
/// normal angles from a subdivided mesh into a second operation.
#[test]
fn subdivision_uses_only_source_indices_and_preserves_planar_angles() {
    use hypermesh::{HypermeshError, Triangle};
    use std::num::NonZeroU32;
    let points = vec![
        Point3::origin(),
        Point3::new(2.into(), 0.into(), 0.into()),
        Point3::new(0.into(), 2.into(), 0.into()),
    ];
    let triangle = Triangle::new(0, 1, 2);
    let malformed = TriangleMesh::new(points.clone(), vec![triangle, Triangle::new(2, 3, 0)]);
    assert_eq!(
        solid::subdivide(&malformed, NonZeroU32::MIN).unwrap_err(),
        HypermeshError::VertexIndexOutOfBounds {
            index: 3,
            vertex_count: 3
        }
    );
    let source = TriangleMesh::new(points, vec![triangle]);
    let mesh = solid::subdivide(&source, NonZeroU32::MIN).unwrap();
    assert_eq!((mesh.positions.len(), mesh.triangles.len()), (6, 4));
    for context in [STRICT, APPROXIMATE] {
        for face in mesh.triangles.iter() {
            let result =
                solid::dihedral_angle_with_context(&mesh, triangle, *face, context).unwrap();
            assert_eq!(result.value, Real::zero());
            assert_eq!(result.certainty, GeometryCertainty::Certified);
        }
    }
}

#[cfg(feature = "sdf")]
#[test]
/// A terminal sign can select a candidate without proving that the raw
/// zero lies on the edge. Preserve the two different refusal stages, then
/// require a nonempty qualified mesh for an independent interior crossing.
fn sdf_meshing_consumes_the_selected_policy() {
    use csgrs::errors::{ValidationError, ValidationErrorKind};
    use hypermesh::SurfaceNetsError;
    let point = |v| Point3::new(Real::from(v), Real::from(v), Real::from(v));
    let field = |p: &Point3| p.x.clone() + unresolved_zero();
    let sample = |field: &dyn Fn(&Point3) -> Real, context| {
        solid::sdf_with_context(
            field,
            (3, 3, 3),
            point(-1),
            point(1),
            Real::zero(),
            context,
            csgrs::solid::SampleOptions::default(),
        )
    };
    for (context, expected) in [
        (
            STRICT,
            SurfaceNetsError::UnknownSampleSign { sample_index: 1 },
        ),
        (
            APPROXIMATE,
            SurfaceNetsError::PredicateUndecided {
                operation: "closed edge parameter",
            },
        ),
    ] {
        let error = sample(&field, context).unwrap_err();
        assert_eq!(error.kind(), ValidationErrorKind::Undecided);
        assert!(matches!(error, ValidationError::SurfaceNets(source) if source == expected));
    }

    // At x = -1 and 0 the exact values straddle zero. The affine zero is
    // -2^-150, far enough from the grid vertex for a closed-edge proof.
    let scale = Real::from(2).powi_i64(-450).unwrap();
    let offset = Real::from(2).powi_i64(-600).unwrap() + unresolved_zero();
    let interior = |p: &Point3| &p.x * &scale + &offset;
    assert!(matches!(
        sample(&interior, STRICT),
        Err(ValidationError::SurfaceNets(
            SurfaceNetsError::UnknownSampleSign { sample_index: 1 }
        ))
    ));
    let result = sample(&interior, APPROXIMATE).unwrap();
    assert_eq!(result.certainty, GeometryCertainty::Approximate512Consumed);
    assert!(!result.value.mesh.triangles.is_empty());
    let mesh = result.value.mesh;
    assert!(mesh.construction_evidence().source_sampled());
    assert_eq!((mesh.positions.len(), mesh.triangles.len()), (4, 2));
    let exact = -Real::from(2).powi_i64(-150).unwrap();
    let expected = exact.exact_rational_ref().unwrap();
    for point in mesh.positions.iter() {
        let [lo, hi] = point.x.certified_rational_interval(-200).unwrap();
        assert!(lo <= *expected && *expected <= hi && hi < hyperreal::Rational::zero());
    }
}

#[test]
/// Tracks terminal decisions from face planarity, triangulation equality and loft cap construction.
/// Checks triangle counts and loft closure without replacing certainty assertions with topology checks.
fn polyhedron_and_loft_use_context_for_planarity_and_caps() {
    let points = [
        [Real::zero(), Real::zero(), Real::zero()],
        [Real::one(), Real::zero(), Real::zero()],
        [Real::one(), Real::one(), Real::zero()],
        [Real::zero(), Real::one(), unresolved_zero()],
    ];
    assert!(solid::polyhedron_with_context(&points, &[&[0, 1, 2, 3]], STRICT).is_err());
    let face = solid::polyhedron_with_context(&points, &[&[0, 1, 2, 3]], APPROXIMATE).unwrap();
    assert_eq!(face.certainty, GeometryCertainty::Approximate512Consumed);
    assert_eq!(face.value.triangles.len(), 2);

    // Planarity is certified here; the undecided equality is inside Hypertri.
    let left = Real::from(3) + unresolved_zero();
    let triangulated_points = [
        [left.clone(), Real::zero(), Real::zero()],
        [&left + Real::one(), Real::zero(), Real::zero()],
        [&left + Real::one(), Real::one(), Real::zero()],
        [left, Real::one(), Real::zero()],
        [Real::from(3), Real::zero(), Real::zero()],
    ];
    assert!(
        solid::polyhedron_with_context(&triangulated_points, &[&[0, 1, 2, 3, 4]], STRICT)
            .is_err()
    );
    let triangulated =
        solid::polyhedron_with_context(&triangulated_points, &[&[0, 1, 2, 3, 4]], APPROXIMATE)
            .unwrap();
    assert_eq!(
        triangulated.certainty,
        GeometryCertainty::Approximate512Consumed
    );
    assert_eq!(triangulated.value.triangles.len(), 2);
    let bottom = points
        .into_iter()
        .map(|[x, y, z]| Point3::new(x, y, z))
        .collect::<Vec<_>>();
    let top = bottom
        .iter()
        .map(|point| Point3::new(point.x.clone(), point.y.clone(), &point.z + Real::one()))
        .collect::<Vec<_>>();
    let sections = [bottom, top];
    assert!(solid::loft_with_context(&sections, STRICT).is_err());
    let loft = solid::loft_with_context(&sections, APPROXIMATE).unwrap();
    assert_eq!(loft.certainty, GeometryCertainty::Approximate512Consumed);
    assert_eq!(loft.value.triangles.len(), 12);
    assert!(
        loft.value
            .has_paired_geometric_edges(&APPROXIMATE.mesh_context())
            .unwrap()
            .value
    );
}

#[cfg(feature = "curve")]
#[test]
/// Retains nested terminal certainty in clipped-circle and rounded-rectangle construction.
/// Clipped bounds are checked through selected finite views, not an independent exact-set oracle.
fn composite_curve_constructors_preserve_nested_predicate_certainty() {
    let distance = unresolved_zero();
    assert!(csgrs::curve::circle_with_flat(Real::one(), 8, distance.clone(), STRICT).is_err());
    let clipped =
        csgrs::curve::circle_with_flat(Real::one(), 8, distance, APPROXIMATE).unwrap();
    assert_eq!(clipped.certainty, GeometryCertainty::Approximate512Consumed);
    assert!(!clipped.value.is_empty());
    let bounds = csgrs::curve::bounding_box(&clipped.value, APPROXIMATE).unwrap();
    assert_eq!(
        bounds.value.as_ref().unwrap().mins.y.to_f64_lossy().unwrap(),
        0.0
    );
    assert_eq!(
        bounds.value.as_ref().unwrap().maxs.y.to_f64_lossy().unwrap(),
        1.0
    );

    let rounded = csgrs::curve::rounded_rectangle(
        Real::from(2),
        Real::one(),
        unresolved_zero(),
        8,
        APPROXIMATE,
    )
    .unwrap();
    assert_eq!(rounded.certainty, GeometryCertainty::Approximate512Consumed);
    assert!(!rounded.value.is_empty());
}

#[cfg(feature = "wasm")]
#[test]
/// Checks JS-facing Boolean/query/bounds wrappers expose their consumed certainty and query status.
/// Runs the Rust wrapper APIs; it is not a browser or external JavaScript integration test.
fn javascript_mesh_results_expose_the_consumed_certainty() {
    use csgrs::solid::SolidExt;
    use csgrs::wasm::{
        context_js::{GeometryCertaintyJs, GeometryQueryStatusJs},
        mesh_js::MeshJs,
        point_js::Point3Js,
    };
    let body = MeshJs::from(
        solid::cuboid(Real::from(12), Real::from(12), Real::from(4))
            .expect("valid primitive fixture"),
    );
    let drill = MeshJs::from(
        solid::cylinder(Real::from(2), Real::from(6), 16)
            .expect("valid primitive fixture")
            .translated(Real::from(6), Real::from(6), Real::from(-1))
            .expect("valid transform fixture"),
    );
    for approximate in [false, true] {
        let result = body.difference_with_context(&drill, approximate).unwrap();
        assert_eq!(result.certainty(), GeometryCertaintyJs::Certified);
        assert!(!result.approximate_512_consumed());
        let mesh = result.into_mesh();
        // Block and hole corners only: two 20-vertex faces with one hole,
        // four sides and sixteen walls.
        assert_eq!(mesh.triangle_count(), 80);
        for (coordinates, expected) in [
            ([1.0, 1.0, 2.0], true),
            ([6.0, 6.0, 2.0], false),
            ([-1.0, 6.0, 2.0], false),
        ] {
            let [x, y, z] = coordinates;
            let point = Point3Js::new(x, y, z).unwrap();
            let membership = mesh.contains_point_with_context(&point, false).unwrap();
            assert_eq!(membership.status(), GeometryQueryStatusJs::Decided);
            assert_eq!(membership.certainty(), Some(GeometryCertaintyJs::Certified));
            assert_eq!(membership.value(), Some(expected));
        }
    }
    let bounds = MeshJs::from(uncertain_bounds())
        .bounding_box_with_context(true)
        .unwrap();
    assert_eq!(
        bounds.certainty(),
        GeometryCertaintyJs::Approximate512Consumed
    );
    assert!(bounds.approximate_512_consumed());
}

#[cfg(feature = "obj-io")]
#[test]
/// Checks certified concave OBJ triangle counts, malformed references and optional attributed certainty.
fn obj_context_preserves_certified_concave_triangulation_and_parse_errors() {
    let source = b"v 0 0 0\nv 2 0 0\nv 2 2 0\nv 1 1 0\nv 0 2 0\nf 1 2 3 4 5\n";
    for context in [STRICT, APPROXIMATE] {
        let imported = csgrs::io::obj::from_obj_with_context(&source[..], context).unwrap();
        assert_eq!(imported.certainty, GeometryCertainty::Certified);
        assert_eq!(imported.value.triangles.len(), 3);
        assert!(
            csgrs::io::obj::from_obj_with_context(&b"v 0 0 0\nf 1 2 3\n"[..], context)
                .is_err()
        );
        #[cfg(feature = "attributed")]
        assert_eq!(
            csgrs::io::obj::from_obj_attributed_with_context(&source[..], context)
                .unwrap()
                .certainty,
            GeometryCertainty::Certified
        );
    }
}

#[cfg(feature = "dxf-io")]
#[test]
/// Checks certified local DXF import and twelve cube triangles in both policies.
/// The witness does not compare source-coordinate fidelity despite its historical name.
fn dxf_context_preserves_exact_imports() {
    let source =
        csgrs::io::dxf::to_dxf(&solid::cube(Real::one()).expect("valid primitive fixture"))
            .unwrap();
    for context in [STRICT, APPROXIMATE] {
        let imported = csgrs::io::dxf::from_dxf_with_context(&source, context).unwrap();
        assert_eq!(imported.certainty, GeometryCertainty::Certified);
        assert_eq!(imported.value.triangles.len(), 12);
    }
}

#[cfg(feature = "vrml-io")]
#[test]
/// Checks transformed concave VRML triangulation, omission counts and certified local certainty.
/// Independently bounds total triangle area within 1e-12 of the pre-rotation area;
/// area alone does not prove complete coverage or absence of overlaps.
fn vrml_context_reaches_transformed_polygon_triangulation() {
    let source = br"#VRML V2.0 utf8
Transform {
  rotation 1 2 3 0.37
  children [ Shape { geometry IndexedFaceSet {
    coord Coordinate { point [ 0 0 0, 2 0 0, 2 2 0, 1 1 0, 0 2 0 ] }
    coordIndex [ 0 1 2 3 4 -1 ]
  } } ]
}";
    assert_eq!(
        csgrs::io::vrml::from_vrml(source)
            .unwrap()
            .mesh
            .triangles
            .len(),
        3
    );
    for context in [STRICT, APPROXIMATE] {
        let imported = csgrs::io::vrml::from_vrml_with_context(source, context).unwrap();
        assert_eq!(imported.certainty, GeometryCertainty::Certified);
        assert_eq!(imported.value.mesh.triangles.len(), 3);
        assert_eq!(imported.value.ignored_degenerate_polygon_count, 0);
        assert_eq!(imported.value.ignored_degenerate_triangle_count, 0);
        let mesh = &imported.value.mesh;
        let twice_area = mesh.triangles.iter().fold(Real::zero(), |sum, triangle| {
            let [a, b, c] = triangle.indices().map(|i| &mesh.positions[i]);
            sum + (b - a)
                .cross(&(c - a))
                .magnitude()
                .expect("triangle area fixture")
        });
        // Shoelace gives area 3 before the rigid rotation. Certify a narrow
        // enclosure independently of the triangulation and its receipt.
        let error = (twice_area / Real::from(2)).unwrap() - Real::from(3);
        let radius = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
        for positive in [&radius + &error, &radius - &error] {
            assert_eq!(
                positive.certified_sign_until(-512).sign(),
                Some(hyperreal::RealSign::Positive),
            );
        }
    }
}

#[cfg(feature = "gerber-io")]
#[test]
/// Exercises aperture composition, projected Gerber replay and malformed input under explicit policy.
/// Checks nonempty continuation and import certainty, not exact source/replay set equality.
fn gerber_context_reaches_aperture_composition_and_projection() {
    use csgrs::io::gerber::{self, GerberExportOptions};
    let source =
        b"%FSLAX46Y46*%\n%MOMM*%\n%ADD10C,2*%\nD10*\nX0Y0D03*\nX1000000Y0D03*\nM02*\n";
    let imported = gerber::import_gerber_with_context(source, APPROXIMATE).unwrap();
    assert_eq!(imported.certainty, GeometryCertainty::Certified);
    assert!(!gerber::import_gerber(source).unwrap().0.is_empty());
    assert!(!imported.value.0.is_empty());
    let exported = gerber::export_gerber_with_options_and_context(
        &imported.value.0,
        GerberExportOptions::default(),
        APPROXIMATE,
    )
    .unwrap();
    assert!(!exported.value.is_empty());
    assert!(
        !gerber::import_gerber_with_context(&exported.value, APPROXIMATE)
            .unwrap()
            .value
            .0
            .is_empty()
    );
    assert!(gerber::import_gerber_with_context(b"invalid", APPROXIMATE).is_err());
}

#[cfg(feature = "gerber-io")]
#[test]
/// Checks nested Gerber contour parity and selected inside/outside/boundary points before/after replay.
/// The point witnesses and local certainty are not a universal exact-interchange proof.
fn gerber_boundary_contours_preserve_nested_parity_and_roundtrip() {
    use csgrs::io::gerber;
    use hypercurve::{Point2, RegionPointLocation};
    let source = b"%FSLAX46Y46*%\n%MOMM*%\n%ADD10C,0.1*%\nD10*\nG36*\nX0Y0D02*\nX10000000Y0D01*\nX10000000Y10000000D01*\nX0Y10000000D01*\nX0Y0D01*\nX2000000Y2000000D02*\nX8000000Y2000000D01*\nX8000000Y8000000D01*\nX2000000Y8000000D01*\nX2000000Y2000000D01*\nG37*\nM02*\n";
    for context in [GeometryContext::STRICT, APPROXIMATE] {
        let imported = gerber::import_gerber_with_context(source, context).unwrap();
        assert_eq!(imported.certainty, GeometryCertainty::Certified);
        let exported = gerber::export_gerber(&imported.value.0).unwrap();
        let restored = gerber::import_gerber_with_context(&exported, context).unwrap();
        for region in [&imported.value.0, &restored.value.0] {
            for (x, y, expected) in [
                (1, 1, RegionPointLocation::Inside),
                (5, 5, RegionPointLocation::Outside),
                (2, 5, RegionPointLocation::Boundary),
                (11, 5, RegionPointLocation::Outside),
            ] {
                assert_eq!(
                    region
                        .classify_point(&Point2::from_values(x, y).into())
                        .unwrap(),
                    expected
                );
            }
        }
    }
}
