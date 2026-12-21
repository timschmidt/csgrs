//! Modeling categories and cause chains for projection, triangulation and mesh storage failures.
//! One-shot allocation refusals exercise public operations before retry on the same inputs.

use csgrs::errors::{ValidationError, ValidationErrorKind};
use hypercurve::{CurveError, UncertaintyReason};
#[path = "../crates/hypermesh/src/test_allocation.rs"]
mod test_allocation;
use test_allocation::refuse;

#[test]
/// Distinguishes unavailable storage, exhausted budget, undecided predicate and
/// unsupported representation, retaining source text and the storage category's stable string.
fn unavailable_storage_is_distinct_from_limits_invalid_input_and_undecided_predicates() {
    for (reason, expected) in [
        (
            UncertaintyReason::StorageUnavailable,
            ValidationErrorKind::ResourceUnavailable,
        ),
        (
            UncertaintyReason::BudgetExhausted,
            ValidationErrorKind::ResourceExhausted,
        ),
        (UncertaintyReason::Predicate, ValidationErrorKind::Undecided),
        (
            UncertaintyReason::Unsupported,
            ValidationErrorKind::Unsupported,
        ),
    ] {
        let source = CurveError::UncertainFiniteCurveProjection { reason };
        let error = ValidationError::from(source.clone());
        assert_eq!(error.kind(), expected);
        assert_eq!(
            std::error::Error::source(&error).unwrap().to_string(),
            source.to_string()
        );
    }
    let projected = ValidationError::from(CurveError::UncertainFiniteCurveProjection {
        reason: UncertaintyReason::StorageUnavailable,
    });
    assert_eq!(projected.kind(), ValidationErrorKind::ResourceUnavailable);
    assert_eq!(projected.kind().as_str(), "resource_unavailable");
}

/// Preserve the counter limit and its resource category at the modeling boundary.
#[test]
fn triangulation_count_limits_retain_their_native_causes() {
    for cause in [
        hypertri::Error::EarcutCounterOverflow,
        hypertri::Error::CollinearLineCountOverflow,
    ] {
        let error = ValidationError::from(cause.clone());
        assert_eq!(error.kind(), ValidationErrorKind::ResourceExhausted);
        assert_eq!(
            std::error::Error::source(&error).and_then(|source| source.downcast_ref()),
            Some(&cause),
        );
    }
}

/// Refuse the membership append and the operation-local copy independently.
/// Retry both with the same facts and verify the exact constrained triangles.
#[test]
fn collinear_reservations_preserve_the_cause_and_retry() {
    use hypertri::cdt::CollinearPointFacts;
    use hypertri::cdt::constrained_triangulation_convex_hull_with_collinear_facts as triangulate;
    use hypertri::{
        Constraint, Point2, PredicatePolicy, TriangulationCertainty, TriangulationContext,
    };

    let points =
        [(0, 0), (1, 0), (2, 0), (1, 1)].map(|(x, y)| Point2::new(x.into(), y.into()));
    let constraints = [[0, 1], [1, 2]].map(|[a, b]| Constraint::new(a, b));
    let context = TriangulationContext::new(PredicatePolicy::STRICT);
    let mut facts = CollinearPointFacts::new(TriangulationCertainty::Certified);
    let append = refuse(None, 0, || facts.push_line(&[0, 1, 2])).unwrap_err();
    assert!(facts.is_empty());
    facts.push_line(&[0, 1, 2]).unwrap();
    let copy = refuse(None, 0, || {
        triangulate(&context, &points, &constraints, &facts)
    })
    .unwrap_err();
    for (error, stage) in [
        (append, "append collinear memberships"),
        (copy, "index collinear memberships"),
    ] {
        let hypertri::Error::ReservationFailed {
            operation,
            ref source,
        } = error
        else {
            panic!("unexpected reservation error: {error}");
        };
        assert_eq!(operation, stage);
        let mesh = hypermesh::HypermeshError::ReservationFailed {
            operation,
            source: source.clone(),
        };
        for wrapper in [ValidationError::from(error), ValidationError::from(mesh)] {
            assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
            assert!(
                std::error::Error::source(&wrapper)
                    .unwrap()
                    .source()
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
        }
    }
    let outcome = triangulate(&context, &points, &constraints, &facts).unwrap();
    assert_eq!(outcome.certainty, TriangulationCertainty::Certified);
    let mut triangles = outcome.value;
    for triangle in &mut triangles {
        triangle.sort_unstable();
    }
    triangles.sort_unstable();
    assert_eq!(triangles, [[0, 1, 3], [1, 2, 3]]);
}

/// Refuse storage during convex certification, numeric point interning, vertex
/// sums and concatenation. Retry each operation on the original tetrahedron.
#[test]
fn addressable_mesh_reservations_keep_the_operation_and_retry() {
    use hypermesh::{
        MeshContext, Point3, PredicatePolicy, Triangle, TriangleMesh, certify_convex_mesh,
    };

    let positions = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)]
        .map(|(x, y, z)| Point3::new(x.into(), y.into(), z.into()));
    let triangles =
        [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]].map(|[a, b, c]| Triangle::new(a, b, c));
    let tetrahedron = TriangleMesh::new(positions.to_vec(), triangles.to_vec());
    let zero = TriangleMesh::new(vec![Point3::origin()], vec![]);
    let context = MeshContext::new(PredicatePolicy::STRICT);

    let compact = refuse(None, 0, || {
        certify_convex_mesh(&context, tetrahedron.as_ref())
    })
    .unwrap_err();
    let links = std::alloc::Layout::array::<Option<usize>>(positions.len()).unwrap();
    let intern = refuse(Some(links), 0, || {
        hypermesh::convex_hull(&context, &positions)
    })
    .unwrap_err();
    let hull =
        refuse(None, 0, || csgrs::solid::minkowski_hull(&tetrahedron, &zero)).unwrap_err();
    let joined = refuse(None, 0, || {
        TriangleMesh::try_concatenate(std::slice::from_ref(&tetrahedron))
    })
    .unwrap_err();
    for (error, stage) in [
        (ValidationError::from(compact), "surface position indices"),
        (ValidationError::from(intern), "point interning"),
        (hull, "Minkowski vertex sums"),
        (
            ValidationError::from(joined),
            "mesh concatenation position reservation",
        ),
    ] {
        assert_eq!(
            error.kind(),
            ValidationErrorKind::ResourceUnavailable,
            "{stage}: {error}"
        );
        let ValidationError::Mesh(hypermesh::HypermeshError::ReservationFailed {
            operation,
            ..
        }) = &error
        else {
            panic!("missing mesh reservation: {error}");
        };
        assert_eq!(*operation, stage);
        assert!(
            std::error::Error::source(&error)
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
    }
    certify_convex_mesh(&context, tetrahedron.as_ref()).unwrap();
    let retry = hypermesh::convex_hull(&context, &positions).unwrap();
    assert_eq!(retry.certainty, hypermesh::MeshCertainty::Certified);
    assert_eq!(retry.value.positions.len(), 4);
    assert!(
        positions
            .iter()
            .all(|point| retry.value.positions.contains(point))
    );
    assert_eq!(retry.value.triangles.len(), 4);
    assert!(retry.value.has_paired_indexed_edges().unwrap());
    certify_convex_mesh(&context, retry.value.as_ref()).unwrap();
    let hull = csgrs::solid::minkowski_hull(&tetrahedron, &zero).unwrap();
    hull.validate_closed_pwn(&context).unwrap();
    assert_eq!(hull.positions.len(), 4);
    assert_eq!(hull.triangles.len(), 4);
    assert!(positions.iter().all(|p| hull.positions.contains(p)));
    let joined = TriangleMesh::try_concatenate(std::slice::from_ref(&tetrahedron)).unwrap();
    assert_eq!(&*joined.positions, &positions[..]);
    assert_eq!(&*joined.triangles, &triangles[..]);
}

/// Refuse the first polygon box reservation, inspect the original cause,
/// then retry the same hierarchy build and query its original mesh.
#[test]
fn polygon_hierarchy_reservation_can_be_retried() {
    use hypermesh::{
        ApproxBounds, ExactBvh, HypermeshError, MeshCertainty, MeshContext, Point3,
        PredicatePolicy, convex_triangle,
    };
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let point = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let polygons = [
        convex_triangle(&strict, &point(0, 0), &point(1, 0), &point(0, 1), 0, 0)
            .unwrap()
            .value,
    ];
    let failure = refuse(None, 0, || ExactBvh::build(&strict, &polygons)).unwrap_err();
    assert!(matches!(
        failure,
        HypermeshError::ReservationFailed {
            operation: "polygon hierarchy primitive boxes",
            ..
        }
    ));
    assert!(std::error::Error::source(&failure).is_some());
    assert_eq!(
        ValidationError::from(failure).kind(),
        ValidationErrorKind::ResourceUnavailable
    );
    let tree = ExactBvh::build(&strict, &polygons).unwrap().value;
    let mut hits = Vec::new();
    let result = tree
        .query_bounds(&strict, &ApproxBounds::new(point(0, 0), point(0, 0)), |i| {
            hits.push(i)
        })
        .unwrap();
    assert_eq!(hits, [0]);
    assert_eq!(result.certainty, MeshCertainty::Certified);
}

/// Refuse the classification table and each half of a split independently.
/// The unchanged polygon must still yield both exact closed halves on retry.
#[test]
fn polygon_clip_reservations_return_the_native_cause_and_retry() {
    use hypermesh::{
        MeshCertainty, MeshContext, Plane, Point3, PredicatePolicy,
        clip::{ClipSide, clip_polygon},
        convex_quad,
    };
    use std::alloc::Layout;
    let ctx = MeshContext::new(PredicatePolicy::STRICT);
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let mut polygon = convex_quad(&ctx, &p(0, 0), &p(4, 0), &p(4, 4), &p(0, 4), 7, 11)
        .unwrap()
        .value;
    polygon.delta_w = vec![-2; 17];
    let split = Plane::axis_aligned(0, 2.into());
    let clip = || clip_polygon(&ctx, &polygon, &split);
    let edges = Some(Layout::array::<Plane>(4).unwrap());
    let winding = Some(Layout::array::<i32>(polygon.delta_w.len()).unwrap());
    for (layout, skip, stage) in [
        (None, 0, "polygon clip classifications"),
        (edges, 0, "polygon clip negative edges"),
        (edges, 1, "polygon clip positive edges"),
        (winding, 0, "polygon clip winding transition"),
        (winding, 1, "polygon clip winding transition"),
    ] {
        let failure = refuse(layout, skip, clip).unwrap_err();
        let wrapper = ValidationError::from(failure);
        assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
        assert!(matches!(
            &wrapper,
            ValidationError::Mesh(hypermesh::HypermeshError::ReservationFailed {
                operation, ..
            }) if *operation == stage
        ));
        assert!(
            std::error::Error::source(&wrapper)
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
        let result = clip().unwrap();
        assert_eq!(
            (result.value.side, result.certainty),
            (ClipSide::Both, MeshCertainty::Certified)
        );
        for (piece, x0, x1) in [(result.value.left, 0, 2), (result.value.right, 2, 4)] {
            assert_eq!((piece.mesh_index, piece.polygon_index), (7, 11));
            assert_eq!(piece.delta_w, polygon.delta_w);
            let corners = piece.vertices(&ctx).unwrap();
            assert_eq!(corners.certainty, MeshCertainty::Certified);
            assert_eq!(corners.value.len(), 4);
            assert!(
                [p(x0, 0), p(x1, 0), p(x0, 4), p(x1, 4)]
                    .iter()
                    .all(|p| corners.value.contains(p))
            );
        }
    }
}

/// A refused affine output allocation exposes its native cause for authored
/// and plane-only cycles. Both retain all four exact positions on retry.
#[test]
fn polygon_vertex_table_refusal_leaves_both_carriers_reusable() {
    use hypermesh::{
        MeshCertainty, MeshContext, Plane, Point3, PredicatePolicy, clip::clip_polygon,
        convex_quad,
    };
    let ctx = MeshContext::new(PredicatePolicy::STRICT);
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let polygon = convex_quad(&ctx, &p(0, 0), &p(4, 0), &p(4, 4), &p(0, 4), 0, 0)
        .unwrap()
        .value;
    let split = clip_polygon(&ctx, &polygon, &Plane::axis_aligned(0, 2.into()))
        .unwrap()
        .value;
    for (cycle, x1) in [(&polygon, 4), (&split.left, 2)] {
        let error = refuse(None, 0, || cycle.vertices(&ctx)).unwrap_err();
        assert!(matches!(
            &error,
            hypermesh::HypermeshError::ReservationFailed {
                operation: "polygon affine vertices",
                ..
            }
        ));
        assert!(
            std::error::Error::source(&error)
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
        let vertices = cycle.vertices(&ctx).unwrap();
        assert_eq!(vertices.certainty, MeshCertainty::Certified);
        assert_eq!(vertices.value.len(), 4);
        assert!(
            [p(0, 0), p(x1, 0), p(x1, 4), p(0, 4)]
                .iter()
                .all(|p| vertices.value.contains(p))
        );
    }
}

/// A public multi-root Boolean preserves a refused classification matrix. Its
/// bounded output can be retried through both fallible conversion tables.
#[test]
fn boolean_output_reservations_reach_the_modeling_error_chain() {
    use hypermesh::{
        BooleanExpression, BooleanProgram, MeshCertainty, MeshContext, Point3,
        PredicatePolicy, Triangle, TriangleMesh,
    };
    use std::alloc::Layout;
    let mesh = TriangleMesh::new(
        [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]
            .map(|[x, y, z]: [i64; 3]| Point3::new(x.into(), y.into(), z.into()))
            .to_vec(),
        [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]
            .map(|[a, b, c]| Triangle::new(a, b, c))
            .to_vec(),
    );
    let ctx = MeshContext::new(PredicatePolicy::STRICT);
    let views = [mesh.as_ref()];
    let nodes = [BooleanExpression::Operand(0)];
    let roots = [0; 109];
    let run = || {
        hypermesh::boolean(
            &ctx,
            &views,
            BooleanProgram::Expressions {
                nodes: &nodes,
                roots: &roots,
            },
        )
    };
    let check = |err, stage: &str| {
        let wrapper = ValidationError::from(err);
        assert!(
            matches!(&wrapper, ValidationError::Mesh(hypermesh::HypermeshError::ReservationFailed { operation, .. }) if *operation == stage),
            "{wrapper}"
        );
        assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
        assert!(
            std::error::Error::source(&wrapper)
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
    };
    let layout = Layout::array::<i8>(4 * roots.len()).unwrap();
    check(
        refuse(Some(layout), 0, run).unwrap_err(),
        "surface facet expression classifications",
    );
    let result = run().unwrap();
    assert_eq!(result.certainty, MeshCertainty::Certified);
    for (skip, stage) in [
        "Boolean triangle mesh results",
        "Boolean triangle mesh indices",
    ]
    .into_iter()
    .enumerate()
    {
        let copy = result.value.clone();
        check(
            refuse(None, skip, || copy.into_triangle_meshes()).unwrap_err(),
            stage,
        );
    }
    let meshes = result.value.into_triangle_meshes().unwrap();
    assert_eq!(meshes.len(), roots.len());
    for output in meshes {
        assert_eq!(output.triangles.len(), 4);
        assert_eq!(output.positions.len(), 4);
        assert!(
            mesh.positions
                .iter()
                .all(|point| output.positions.contains(point))
        );
        assert!(output.has_paired_geometric_edges(&ctx).unwrap().value);
    }
}

/// Refuse exact and projected GPU buffers at their actual output layouts.
/// The public error keeps the allocator cause and retries with the original rows.
#[test]
fn gpu_buffer_reservations_keep_the_stage_and_retry() {
    use hypermesh::{ExactGpuMeshBuffers, ExactGpuVertex, GpuMeshError, HypermeshError, Real};
    use std::alloc::Layout;
    use std::error::Error;

    let vertex: ExactGpuVertex = ([1, 2, 3].map(Real::from), [0, 0, 1].map(Real::from));
    let triangle: [_; 3] = std::array::from_fn(|_| vertex.clone());
    let exact = ExactGpuMeshBuffers::from_triangles([triangle.clone()]).unwrap();
    let project = || exact.try_approximate_f32();
    let layout = Layout::array::<[f32; 3]>(3).unwrap();
    let index_layout = Layout::array::<u32>(3).unwrap();
    let build = || ExactGpuMeshBuffers::from_triangles(std::iter::once(triangle.clone()));
    let unknown_length = || {
        ExactGpuMeshBuffers::from_triangles(std::iter::once(triangle.clone()).filter(|_| true))
    };
    let mut growth_probe = Vec::<ExactGpuVertex>::new();
    growth_probe.try_reserve(3).unwrap();
    let growth_layout = Layout::array::<ExactGpuVertex>(growth_probe.capacity()).unwrap();
    for (error, stage) in [
        (
            refuse(Some(Layout::array::<ExactGpuVertex>(3).unwrap()), 0, build).unwrap_err(),
            "exact GPU vertices",
        ),
        (
            refuse(Some(index_layout), 0, build).unwrap_err(),
            "exact GPU indices",
        ),
        (
            refuse(Some(growth_layout), 0, unknown_length).unwrap_err(),
            "exact GPU vertices",
        ),
        (refuse(Some(layout), 0, project).unwrap_err(), "GPU positions"),
        (refuse(Some(layout), 1, project).unwrap_err(), "GPU normals"),
        (
            refuse(Some(index_layout), 0, project).unwrap_err(),
            "GPU indices",
        ),
        (
            refuse(
                Some(Layout::array::<([f64; 3], [f64; 3])>(3).unwrap()),
                0,
                || {
                    hypermesh::approximate_interleaved_gpu_mesh_f64(
                        &exact.vertices,
                        &exact.indices,
                    )
                },
            )
            .unwrap_err(),
            "interleaved GPU vertices",
        ),
    ] {
        let wrapper = ValidationError::from(error);
        assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
        assert!(
            matches!(&wrapper, ValidationError::Gpu(GpuMeshError::BufferStorage(
            HypermeshError::ReservationFailed {operation, ..}
        )) if *operation == stage)
        );
        assert!(
            wrapper
                .source()
                .unwrap()
                .source()
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
    }
    assert_eq!(build().unwrap(), exact);
    assert_eq!(unknown_length().unwrap(), exact);
    let gpu = project().unwrap();
    assert_eq!(gpu.positions, [[1., 2., 3.]; 3]);
    assert_eq!(gpu.normals, [[0., 0., 1.]; 3]);
    assert_eq!(gpu.indices, [0, 1, 2]);

    // A speculative hint can be refused even if the actual triangle fits.
    let hinted = refuse(Some(Layout::array::<ExactGpuVertex>(6).unwrap()), 0, || {
        ExactGpuMeshBuffers::from_triangles_with_capacity(
            2,
            [Some(triangle.clone()), None].into_iter().flatten(),
        )
    });
    assert_eq!(hinted.unwrap(), exact);
}

/// Refuse the aggregate face table, per-input facts, vertex marks and one face's
/// winding vector. Reusing a mesh in seven operand slots must preserve seven
/// independent winding components and the original oriented triangle cycles.
#[test]
fn polygon_soup_reservations_keep_the_stage_and_retry() {
    use hypermesh::{
        ConvexPolygon, HypermeshError, MeshCertainty, MeshContext, Point3, PredicatePolicy,
        Triangle, TriangleMesh, polygon_soup,
    };
    use std::alloc::Layout;
    use std::error::Error;

    let mesh = TriangleMesh::new(
        [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]
            .map(|[x, y, z]| Point3::new(x.into(), y.into(), z.into()))
            .to_vec(),
        [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]
            .map(|[a, b, c]| Triangle::new(a, b, c))
            .to_vec(),
    );
    let views = [mesh.as_ref(); 7];
    let rows = views.len() * mesh.triangles.len();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = MeshContext::new(policy);
        let run = || polygon_soup(&ctx, &views);
        let marks = Layout::array::<bool>(mesh.positions.len()).unwrap();
        let classes = Layout::array::<usize>(views.len()).unwrap();
        let winding = Layout::array::<i32>(views.len()).unwrap();
        // On 32-bit targets the earlier plane-class table can match the
        // winding allocation. Refuse the actual winding row on either ABI.
        let winding_skip = usize::from(classes == winding);
        for (layout, skip, stage) in [
            (
                Layout::array::<ConvexPolygon>(rows).unwrap(),
                0,
                "source polygons",
            ),
            (
                Layout::array::<bool>(views.len()).unwrap(),
                0,
                "source embedded-complex facts",
            ),
            (classes, 0, "source plane-class facts"),
            (marks, 0, "source vertex usage"),
            (marks, 1, "source vertex usage"), // first operand already assembled
            (winding, winding_skip, "source polygon winding transition"),
        ] {
            let failure = refuse(Some(layout), skip, run).unwrap_err();
            let error = ValidationError::from(failure);
            assert!(
                matches!(&error, ValidationError::Mesh(HypermeshError::ReservationFailed {
                operation, ..
            }) if *operation == stage),
                "{stage}: {error}"
            );
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            assert!(
                error
                    .source()
                    .unwrap()
                    .source()
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );

            let soup = run().unwrap();
            assert_eq!(soup.certainty, MeshCertainty::Certified);
            assert_eq!(soup.value.num_meshes, views.len());
            assert_eq!(soup.value.polygons.len(), rows);
            for (index, face) in soup.value.polygons.iter().enumerate() {
                let operand = index / mesh.triangles.len();
                let source = mesh.triangles[index % mesh.triangles.len()];
                assert_eq!(
                    (face.mesh_index, face.polygon_index),
                    (operand as isize, index as isize)
                );
                let winding: [_; 7] = std::array::from_fn(|slot| i32::from(slot == operand));
                assert_eq!(face.delta_w, winding);
                let vertices = face.vertices(&ctx).unwrap();
                assert_eq!(vertices.certainty, MeshCertainty::Certified);
                assert_eq!(
                    vertices.value,
                    source.indices().map(|i| mesh.positions[i].clone())
                );
            }
        }
    }
}

/// Refuse a coplanar face-list resize and the known-length endpoint table.
/// Native retry preserves every input face ordinal or repeated directed edge.
#[test]
fn section_table_failures_preserve_faces_and_segments_on_retry() {
    use hypermesh::{
        HypermeshError, MeshCertainty, MeshContext, Point3, PredicatePolicy, Real, Triangle,
        TriangleMesh,
    };
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let z = Real::zero();
    for (height, count, layout, skip, table) in [
        (
            0,
            128,
            std::alloc::Layout::array::<usize>(128).unwrap(),
            0,
            "coplanar section triangles",
        ),
        (
            1,
            37,
            std::alloc::Layout::array::<[usize; 2]>(37).unwrap(),
            1, // The point interner reserves its equally sized fingerprint links first.
            "section endpoint indices",
        ),
    ] {
        let mesh = TriangleMesh::new(
            vec![
                Point3::origin(),
                Point3::new(1.into(), 0.into(), 0.into()),
                Point3::new(0.into(), 1.into(), height.into()),
            ],
            vec![Triangle::new(0, 1, 2); count],
        );
        let error = refuse(Some(layout), skip, || mesh.slice_z(&context, &z)).unwrap_err();
        assert!(
            matches!(error, HypermeshError::ReservationFailed { operation, .. } if operation == table),
            "{error:?}"
        );
        let error = ValidationError::from(error);
        assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
        use std::error::Error;
        assert!(
            error
                .source()
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
        let retry = mesh.slice_z(&context, &z).unwrap();
        assert_eq!(retry.certainty, MeshCertainty::Certified);
        let section = retry.value;
        assert!(section.above.is_empty() && section.below.is_empty());
        if height == 0 {
            assert!(section.coplanar_triangles.into_iter().eq(0..count));
            assert!(section.wires.is_empty() && section.segments.is_empty());
        } else {
            assert!(section.coplanar_triangles.is_empty());
            assert!(
                section
                    .segments
                    .iter()
                    .map(|segment| segment.triangle)
                    .eq(0..count)
            );
            assert_eq!(section.wires.len(), count);
            for (i, wire) in section.wires.iter().enumerate() {
                assert!(!wire.closed);
                assert_eq!(wire.segments, [count - 1 - i]);
            }
        }
    }
}

/// Refuse the native sign table after the modeling API has sampled the field.
/// Retry on the same bounds and require a qualified sampled-source record.
#[cfg(feature = "sdf")]
#[test]
fn sampled_field_storage_cause_survives_modeling_and_retry() {
    use csgrs::{GeometryContext, Real, solid};
    use hypermesh::{HypermeshError, Point3, SurfaceNetsError};
    use std::error::Error;
    let run = || {
        solid::sdf_with_context(
            |_| Real::one(),
            (4, 5, 7),
            Point3::origin(),
            Point3::new(3.into(), 4.into(), 6.into()),
            Real::zero(),
            GeometryContext::STRICT,
            Default::default(),
        )
    };
    let error =
        refuse(Some(std::alloc::Layout::array::<bool>(140).unwrap()), 0, run).unwrap_err();
    assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
    let surface = error
        .source()
        .unwrap()
        .downcast_ref::<SurfaceNetsError>()
        .unwrap();
    let cause = surface
        .source()
        .unwrap()
        .downcast_ref::<HypermeshError>()
        .unwrap();
    assert!(matches!(
        cause,
        HypermeshError::ReservationFailed {
            operation: "Surface Nets sample signs",
            ..
        }
    ));
    assert!(
        cause
            .source()
            .unwrap()
            .is::<std::collections::TryReserveError>()
    );
    let result = run().unwrap();
    assert_eq!(result.certainty, csgrs::GeometryCertainty::Certified);
    let mesh = result.value.mesh;
    assert!(mesh.construction_evidence().source_sampled());
    assert!(mesh.positions.is_empty() && mesh.triangles.is_empty());
}

/// A shared source arena with interior holes needs both filter rows and an ID map.
/// Refuse each table after validation, then replay the soup with the same source IDs.
#[test]
fn source_query_tables_preserve_modeling_storage_causes() {
    use hypermesh::{
        HypermeshError, MeshCertainty, MeshContext, Point3, PredicatePolicy, Triangle,
        TriangleMesh, polygon_soup,
    };
    use std::{alloc::Layout, error::Error};

    let mut positions = vec![Point3::origin(); 27];
    positions[1] = Point3::new(1.into(), 0.into(), 0.into());
    positions[2] = Point3::new(0.into(), 1.into(), 0.into());
    positions[26] = Point3::new(0.into(), 0.into(), 1.into());
    let faces = [[0, 2, 1], [0, 1, 26], [0, 26, 2], [1, 2, 26]];
    let mesh = TriangleMesh::new(
        positions,
        faces.map(|[a, b, c]| Triangle::new(a, b, c)).to_vec(),
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        mesh.validate_closed_pwn(&context).unwrap();
        let run = || polygon_soup(&context, &[mesh.as_ref()]);
        for (layout, expected) in [
            (
                Layout::array::<hyperreal::RationalLinearForm4Query>(4).unwrap(),
                "retained source point predicate queries",
            ),
            (
                Layout::array::<u32>(27).unwrap(),
                "retained source point predicate query indices",
            ),
        ] {
            let error = ValidationError::from(refuse(Some(layout), 0, run).unwrap_err());
            assert_eq!(
                error.kind(),
                ValidationErrorKind::ResourceUnavailable,
                "{error}"
            );
            assert!(
                matches!(&error, ValidationError::Mesh(HypermeshError::ReservationFailed { operation,.. }) if *operation==expected),
                "{error}"
            );
            assert!(
                error
                    .source()
                    .unwrap()
                    .source()
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
            let result = run().unwrap();
            assert_eq!(result.certainty, MeshCertainty::Certified);
            assert_eq!(result.value.polygons.len(), faces.len());
            for (index, polygon) in result.value.polygons.iter().enumerate() {
                assert_eq!(polygon.polygon_index, index as isize);
                assert_eq!(
                    polygon.vertices(&context).unwrap().value,
                    faces[index].map(|i| mesh.positions[i].clone())
                );
            }
        }
    }
}

/// Refuse the geometric face key table inside both public queries. Discover
/// its initial allocation on this ABI and check the modeling cause and retry.
#[test]
fn geometric_face_index_refusal_reaches_both_public_queries() {
    use hypermesh::{
        HypermeshError, MeshCertainty, MeshContext, Point3, PredicatePolicy, Triangle,
        TriangleMesh,
    };
    use std::{collections::HashMap, error::Error};
    let (reservation, layout) = test_allocation::try_refuse(None, 0, || {
        HashMap::<[usize; 3], ()>::new().try_reserve(1)
    });
    assert!(reservation.is_err());
    let layout = layout.expect("initial face table allocation");
    let mesh = TriangleMesh::new(
        vec![
            Point3::origin(),
            Point3::new(1.into(), 0.into(), 0.into()),
            Point3::new(0.into(), 1.into(), 0.into()),
        ],
        vec![Triangle::new(0, 1, 2)],
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        let queries = [
            TriangleMesh::has_unique_nondegenerate_triangles,
            TriangleMesh::has_paired_geometric_edges,
        ];
        for (query, expected) in queries.into_iter().zip([true, false]) {
            let error = ValidationError::from(
                refuse(Some(layout), 0, || query(&mesh, &context)).unwrap_err(),
            );
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            assert!(
                matches!(
                    &error,
                    ValidationError::Mesh(HypermeshError::ReservationFailed {
                        operation: "geometric mesh face index",
                        ..
                    })
                ),
                "{error}"
            );
            assert!(
                error
                    .source()
                    .unwrap()
                    .source()
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
            let retry = query(&mesh, &context).unwrap();
            assert_eq!(
                (retry.value, retry.certainty),
                (expected, MeshCertainty::Certified)
            );
        }
    }
}

/// Allocation refusal is retryable even when reported by a nested font or
/// sampled-grid builder. An impossible inline buffer size remains a capacity error.
#[test]
fn modeling_buffer_failures_distinguish_reservation_from_capacity() {
    use hypercurve::MarchingSquaresError;
    let cases = [
        (
            ValidationError::AllocationFailed { elements: 17 },
            ValidationError::CapacityOverflow,
        ),
        (
            MarchingSquaresError::AllocationFailed { elements: 17 }.into(),
            MarchingSquaresError::CapacityOverflow.into(),
        ),
        #[cfg(feature = "hershey-text")]
        {
            use hypercurve::hershey::{HersheyError, TextError};
            (
                TextError::Font(HersheyError::AllocationFailed { elements: 17 }).into(),
                TextError::Font(HersheyError::CapacityOverflow).into(),
            )
        },
    ];
    for (refused, overflow) in cases {
        assert_eq!(
            refused.kind(),
            ValidationErrorKind::ResourceUnavailable,
            "{refused}"
        );
        assert_eq!(refused.kind().as_str(), "resource_unavailable");
        assert_eq!(overflow.kind(), ValidationErrorKind::ResourceExhausted);
        assert_eq!(overflow.kind().as_str(), "resource_exhausted");
    }
}

/// Both angular lattices need sixteen pairs. Refuse just that table and
/// retry the original profile, retaining its start vertex and closed surface.
#[cfg(feature = "curve")]
#[test]
fn revolution_angular_table_refusal_preserves_count_and_retry() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use std::alloc::Layout;

    let square = curve::square(2).unwrap();
    let layout = Layout::array::<(Real, Real)>(16).unwrap();
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for revolve in [curve::revolve, curve::revolve_solid] {
            for (angle, segments) in [(360, 16), (-225, 15)] {
                let run = || revolve(&square, Real::from(angle), segments, policy);
                let error = refuse(Some(layout), 0, run).unwrap_err();
                assert!(matches!(
                    error,
                    ValidationError::AllocationFailed { elements: 16 }
                ));
                assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
                let result = run().unwrap();
                assert_eq!(result.certainty, GeometryCertainty::Certified);
                assert!(result.value.has_paired_indexed_edges().unwrap());
                assert!(result.value.positions.contains(&hyperlattice::Point3::new(
                    2.into(),
                    2.into(),
                    0.into()
                )));
            }
        }
    }
}

/// A canonical empty input has no angular rows. Keep angle, segment and
/// platform checks ahead of the shortcut and the original construction history.
#[cfg(feature = "curve")]
#[test]
fn empty_revolution_validates_without_allocating_angular_samples() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use std::alloc::Layout;

    let empty = curve::empty();
    let layout = Layout::array::<(Real, Real)>(16).unwrap();
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for revolve in [curve::revolve, curve::revolve_solid] {
            let run = |angle, segments| revolve(&empty, Real::from(angle), segments, policy);
            for (angle, segments) in [(720, 16), (-225, 15)] {
                let (result, refused) =
                    test_allocation::try_refuse(Some(layout), 0, || run(angle, segments));
                assert_eq!(refused, None);
                let result = result.unwrap();
                assert_eq!(result.certainty, GeometryCertainty::Certified);
                assert!(
                    result.value.positions.is_empty() && result.value.triangles.is_empty()
                );
                assert_eq!(
                    result.value.construction_evidence(),
                    hypermesh::ConstructionEvidence::UNTRACKED
                );
            }
            assert!(matches!(run(0, 16), Err(ValidationError::InvalidArguments)));
            assert!(matches!(run(450, 16), Err(ValidationError::InvalidArguments)));
            assert!(matches!(
                run(360, 2),
                Err(ValidationError::FieldLessThan {
                    name: "segments",
                    min: 3
                })
            ));
            assert!(matches!(
                run(90, usize::MAX),
                Err(ValidationError::InvalidArguments)
            ));
            assert!(matches!(
                run(360, usize::MAX),
                Err(ValidationError::CapacityOverflow)
            ));
        }
    }
}

/// Only the two angle predicates should run for a rational partial turn.
/// Even when sampling would use many distinct expressions, none are needed.
#[cfg(all(feature = "curve", feature = "dispatch-trace"))]
#[test]
fn empty_revolution_dispatch_stops_after_angle_validation() {
    use csgrs::{GeometryContext, Real, curve};
    use hyperreal::dispatch_trace as trace;

    let empty = curve::empty();
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for revolve in [curve::revolve, curve::revolve_solid] {
            trace::reset();
            trace::with_recording(|| revolve(&empty, Real::from(270), 128, policy)).unwrap();
            let rows = trace::take_trace();
            assert_eq!(rows.operation_count("hyperlimit", "compare_reals"), 1);
            assert_eq!(
                rows.operation_count("hyperlimit", "resolve_real_sign_direct"),
                1
            );
            assert_eq!(rows.operation_count("computable", "constructor"), 0);
        }
    }
}
