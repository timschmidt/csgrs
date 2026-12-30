//! Typed native failures and exact graphics-row witnesses at scalar/attribute boundaries.
//! Fixtures separate geometric normal construction, scalar projection, authored attributes,
//! reusable success buffers and stronger scalar proofs; export success alone is not solid validity.

use csgrs::adapter::{AdapterError, F32, F64, I128, RawReal, ScalarAdapter, ScalarMesh};
#[path = "support/uncertainty.rs"]
/// Shared proved-zero control and independently unresolved zero for degenerate/domain fixtures.
mod uncertainty;

use csgrs::errors::{ValidationError, ValidationErrorKind};
use csgrs::{GeometryContext, Real, TriangleMesh, solid};
use hyperlattice::{Matrix4, Point3};
use hypermesh::{BooleanMeshResult, GpuMeshError, Triangle};
use hyperreal::Problem;
use std::error::Error;

/// Checks the Pythagorean control and obtains the shared strictly unresolved sine-addition zero.
fn unresolved_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one())
}

/// Builds one XY triangle with origin, unit-X vertex and supplied Y height, without validating it.
/// Zero and unresolved heights deliberately challenge exact normal construction.
fn triangle(height: Real) -> TriangleMesh {
    TriangleMesh::new(
        vec![
            Point3::origin(),
            Point3::new(1.into(), 0.into(), 0.into()),
            Point3::new(0.into(), height, 0.into()),
        ],
        vec![Triangle::new(0, 1, 2)],
    )
}

/// A unit cube has eight shared source positions and 36 flat-shaded corners.
/// Each emitted row must address its source corner and carry the outward normal
/// of the unique constant-coordinate face containing that triangle.
#[test]
fn shared_cube_positions_expand_to_oriented_gpu_corners() {
    let mesh = solid::cube(1).unwrap();
    let buffers = mesh.to_exact_gpu_mesh_buffers().unwrap();
    assert_eq!(mesh.positions.len(), 8);
    assert_eq!(mesh.triangles.len(), 12);
    assert_eq!(buffers.vertices.len(), 36);
    assert_eq!(buffers.indices, (0..36).collect::<Vec<_>>());
    for (rows, triangle) in buffers
        .vertices
        .as_chunks::<3>()
        .0
        .iter()
        .zip(mesh.triangles.iter())
    {
        let points = triangle.indices().map(|index| {
            let p = &mesh.positions[index];
            [p.x.clone(), p.y.clone(), p.z.clone()]
        });
        let axis = (0..3)
            .find(|&axis| {
                points[0][axis] == points[1][axis] && points[1][axis] == points[2][axis]
            })
            .unwrap();
        let mut expected = [0, 0, 0].map(Real::from);
        expected[axis] = if points[0][axis] == Real::zero() {
            Real::from(-1)
        } else {
            Real::one()
        };
        for ((position, normal), source) in rows.iter().zip(points) {
            assert_eq!(position, &source);
            assert_eq!(normal, &expected);
        }
    }
}

/// A cylinder of zero height exports no corners and remains a valid Boolean
/// operand. The lower-level polygon-soup constructor requires a nonempty face list.
#[test]
fn zero_height_cylinder_preserves_empty_handoff_contracts() {
    let mesh = solid::cylinder(1, 0, 3).unwrap();
    let buffers = mesh.to_exact_gpu_mesh_buffers().unwrap();
    assert!(buffers.vertices.is_empty() && buffers.indices.is_empty());
    assert!(matches!(
        hypermesh::polygon_soup(
            &hypermesh::MeshContext::new(hyperlimit::PredicatePolicy::STRICT),
            &[mesh.as_ref()]
        ),
        Err(hypermesh::HypermeshError::EmptyMesh { mesh_index: 0 })
    ));
    let result = solid::boolean(&mesh, &mesh, hypermesh::BooleanOp::Union).unwrap();
    assert!(result.positions.is_empty() && result.triangles.is_empty());
}

/// Requires native category/text, exact adapter construction-error equality and a downcastable source.
fn assert_validation(error: AdapterError, native: ValidationError, kind: ValidationErrorKind) {
    assert_eq!(native.kind(), kind);
    assert_eq!(error.to_string(), native.to_string());
    assert_eq!(error, AdapterError::Construction(native.clone()));
    assert_eq!(
        error.source().unwrap().downcast_ref::<ValidationError>(),
        Some(&native)
    );
}

/// Converts a self-crossing integer face through one scalar family and compares native invalid-input errors.
/// Covers the ordinary strict constructor and both explicit policies.
fn polyhedron_failure<A: ScalarAdapter>() {
    let native_points =
        [[0, 0, 0], [3, 3, 0], [0, 2, 0], [2, 0, 0]].map(|row| row.map(Real::from));
    let points = native_points
        .clone()
        .map(|row| row.map(|value| A::from_real(&value).unwrap()));
    let faces: &[&[usize]] = &[&[0, 1, 2, 3]];
    assert_validation(
        ScalarMesh::<A>::polyhedron(&points, faces).err().unwrap(),
        solid::polyhedron(&native_points, faces).unwrap_err(),
        ValidationErrorKind::InvalidInput,
    );
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        assert_validation(
            ScalarMesh::<A>::polyhedron_with_context(&points, faces, context)
                .err()
                .unwrap(),
            solid::polyhedron_with_context(&native_points, faces, context).unwrap_err(),
            ValidationErrorKind::InvalidInput,
        );
    }
}

#[test]
/// Runs the invalid-face matrix across four scalar families, then checks an unresolved raw-Real face.
/// Ordinary strict uncertainty must be undecided; contextual cases preserve whichever native category occurs.
fn polyhedron_failures_keep_native_causes_and_policy() {
    polyhedron_failure::<RawReal>();
    polyhedron_failure::<F32>();
    polyhedron_failure::<F64>();
    polyhedron_failure::<I128>();
    let points = [
        [0, 0, 0].map(Real::from),
        [1, 0, 0].map(Real::from),
        [2.into(), unresolved_zero(), 0.into()],
    ];
    let faces: &[&[usize]] = &[&[0, 1, 2]];
    assert_validation(
        ScalarMesh::<RawReal>::polyhedron(&points, faces)
            .err()
            .unwrap(),
        solid::polyhedron(&points, faces).unwrap_err(),
        ValidationErrorKind::Undecided,
    );
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let native = solid::polyhedron_with_context(&points, faces, context).unwrap_err();
        let kind = native.kind();
        assert_validation(
            ScalarMesh::<RawReal>::polyhedron_with_context(&points, faces, context)
                .err()
                .unwrap(),
            native,
            kind,
        );
    }
}

/// Requires exact scalar causes for zero/unresolved homogeneous weights through one adapter family.
/// A finite translation control must map `(1,2,3)` exactly to `(5,7,9)`.
fn point_failures<A: ScalarAdapter>() {
    let point = [1, 2, 3].map(|v| A::from_real(&v.into()).unwrap());
    for (w, expected) in [
        (Real::zero(), Problem::DivideByZero),
        (unresolved_zero(), Problem::UnknownZero),
    ] {
        let matrix = Matrix4::new([
            [1.into(), 0.into(), 0.into(), 0.into()],
            [0.into(), 1.into(), 0.into(), 0.into()],
            [0.into(), 0.into(), 1.into(), 0.into()],
            [0.into(), 0.into(), 0.into(), w],
        ]);
        assert_eq!(
            matrix.transform_point3(&Point3::new(1.into(), 2.into(), 3.into())),
            Err(expected)
        );
        let error =
            ScalarMesh::<A>::transform_adapter_points(std::slice::from_ref(&point), &matrix)
                .unwrap_err();
        assert_eq!(error, AdapterError::Hyperreal(expected));
        assert_eq!(
            error.source().unwrap().downcast_ref::<Problem>(),
            Some(&expected)
        );
    }
    let matrix = Matrix4::new([
        [1.into(), 0.into(), 0.into(), 4.into()],
        [0.into(), 1.into(), 0.into(), 5.into()],
        [0.into(), 0.into(), 1.into(), 6.into()],
        [0.into(), 0.into(), 0.into(), 1.into()],
    ]);
    assert_eq!(
        ScalarMesh::<A>::transform_adapter_points(&[point], &matrix).unwrap(),
        vec![[5, 7, 9].map(|v| A::from_real(&v.into()).unwrap())]
    );
}

#[test]
/// Exercises homogeneous domain failures, source downcasts and successful translation in all four scalar families.
fn point_transforms_keep_scalar_domain_and_undecided_causes() {
    point_failures::<RawReal>();
    point_failures::<F32>();
    point_failures::<F64>();
    point_failures::<I128>();
}

/// Repeats invalid-index, degenerate and unresolved-normal exports and checks nested native causes.
/// Empty buffers and a positive-height triangle supply repeatable success controls with unit-Z normals.
fn graphics_failures<A: ScalarAdapter>() {
    for (mesh, kind) in [
        (
            TriangleMesh::new(vec![], vec![Triangle::new(0, 1, 2)]),
            ValidationErrorKind::InvalidInput,
        ),
        (triangle(Real::zero()), ValidationErrorKind::InvalidInput),
        (triangle(unresolved_zero()), ValidationErrorKind::Undecided),
    ] {
        let native = mesh.to_exact_gpu_mesh_buffers().unwrap_err();
        let adapter = ScalarMesh::<A>::from_native(mesh);
        for _ in 0..2 {
            let error = adapter.graphics_mesh().err().unwrap();
            assert_eq!(error.to_string(), native.to_string());
            let cause = error.source().expect("graphics source survives adapter");
            let validation = cause.downcast_ref::<ValidationError>().unwrap();
            assert_eq!(validation.kind(), kind);
            assert_eq!(
                cause.source().unwrap().downcast_ref::<GpuMeshError>(),
                Some(&native)
            );
        }
    }
    let empty = ScalarMesh::<A>::from_native(TriangleMesh::new(vec![], vec![]));
    for _ in 0..2 {
        let graphics = empty.graphics_mesh().unwrap();
        assert!(graphics.vertices.is_empty() && graphics.indices.is_empty());
    }
    let good = ScalarMesh::<A>::from_native(triangle(2.into()));
    let expected = [0, 0, 1].map(|v| A::from_real(&v.into()).unwrap());
    for _ in 0..2 {
        let graphics = good.graphics_mesh().unwrap();
        assert_eq!(&graphics.indices[..], [0, 1, 2]);
        for (_, normal) in graphics.vertices.iter() {
            assert_eq!(normal, &expected);
        }
    }
}

#[test]
/// Requires the graphics failure/control matrix to hold for raw Real, binary32, binary64 and integer adapters.
fn graphics_failures_keep_native_categories_in_every_scalar_family() {
    graphics_failures::<RawReal>();
    graphics_failures::<F32>();
    graphics_failures::<F64>();
    graphics_failures::<I128>();
}

#[test]
/// Distinguishes proved-degenerate and unresolved normals, then requires identical errors from a Boolean result view.
fn native_export_distinguishes_zero_from_unproved_zero_in_both_carriers() {
    let degenerate = triangle(Real::zero());
    let undecided = triangle(unresolved_zero());
    let zero = degenerate.to_exact_gpu_mesh_buffers().unwrap_err();
    let unknown = undecided.to_exact_gpu_mesh_buffers().unwrap_err();
    assert_ne!(zero, unknown, "lack of a proof is not degeneracy");
    let result = BooleanMeshResult {
        triangles: vec![[0, 1, 2]],
        sources: vec![],
        exterior_inside: false,
    };
    assert_eq!(
        result
            .to_exact_gpu_mesh_buffers(&degenerate.positions)
            .unwrap_err(),
        zero
    );
    assert_eq!(
        result
            .to_exact_gpu_mesh_buffers(&undecided.positions)
            .unwrap_err(),
        unknown
    );
}

#[test]
/// Checks exact source coordinates and the independently derived normal `(0,-4/5,3/5)` in raw graphics rows.
/// The integer adapter must reject the nonintegral normal with `NotAnInteger` rather than round it.
fn exact_normal_values_and_integer_projection_contract_survive() {
    let mesh = TriangleMesh::new(
        vec![
            Point3::origin(),
            Point3::new(1.into(), 0.into(), 0.into()),
            Point3::new(0.into(), 3.into(), 4.into()),
        ],
        vec![Triangle::new(0, 1, 2)],
    );
    let graphics = ScalarMesh::<RawReal>::from_native(mesh.clone())
        .graphics_mesh()
        .unwrap();
    let expected = [
        Real::zero(),
        (Real::from(-4) / Real::from(5)).unwrap(),
        (Real::from(3) / Real::from(5)).unwrap(),
    ];
    assert_eq!(&graphics.indices[..], [0, 1, 2]);
    for (index, (position, normal)) in graphics.vertices.iter().enumerate() {
        let point = &mesh.positions[index];
        assert_eq!(position, &[point.x.clone(), point.y.clone(), point.z.clone()]);
        assert_eq!(normal, &expected);
    }
    assert_eq!(
        ScalarMesh::<I128>::from_native(mesh)
            .graphics_mesh()
            .unwrap_err(),
        AdapterError::Hyperreal(Problem::NotAnInteger)
    );
}

#[test]
#[cfg(feature = "attributed")]
/// Strengthens a tiny positive Pi-minus-rational width proof after an initial export attempt.
/// Requires original and metadata-mapped sidecars to share the successful exact buffers; the initial
/// attempt may already succeed, so this does not require a reproducible cold failure.
fn stronger_proof_recovers_attributed_exports_and_shared_metadata_cache() {
    use csgrs::AttributedMesh;
    use hyperreal::RealSign;
    let pi = Real::pi();
    let lower = pi.certified_rational_interval(-1024).unwrap()[0].clone();
    let width = &pi - Real::from(lower);
    let mesh = triangle(width.clone());
    let attributed = AttributedMesh::from_uniform(mesh.clone(), "source");
    let mapped = attributed.clone().map_metadata(|_| "mapped");
    // A prior strict proof may already permit cold success. A cold failure may
    // not survive a stronger proof that makes the same native mesh consumable.
    let _ = attributed.exact_gpu_mesh_buffers();
    assert_eq!(
        width.certified_sign_until(-1100).sign(),
        Some(RealSign::Positive)
    );
    let expected = mesh.to_exact_gpu_mesh_buffers().unwrap();
    assert_eq!(attributed.exact_gpu_mesh_buffers().unwrap(), &expected);
    assert_eq!(mapped.exact_gpu_mesh_buffers().unwrap(), &expected);
    assert!(std::ptr::eq(
        attributed.exact_gpu_mesh_buffers().unwrap(),
        mapped.exact_gpu_mesh_buffers().unwrap()
    ));
    assert_eq!(attributed.geometry(), &mesh);
}

#[test]
/// Mutates returned rows and cloned source buffers independently, checking cache isolation and new normals/errors.
/// Nine further source identities exceed the eight-entry cache, after which the original export must agree again.
fn graphics_cache_keeps_source_and_returned_buffer_mutations_isolated() {
    use std::sync::Arc;
    let mut mesh = triangle(2.into());
    let original = ScalarMesh::<RawReal>::from_native(mesh.clone());
    let expected = original.graphics_mesh().unwrap();
    let mut returned = expected.clone();
    triomphe::Arc::make_mut(&mut returned.vertices)[0].1 = [9, 9, 9].map(Real::from);
    assert_eq!(original.graphics_mesh().unwrap(), expected);

    Arc::make_mut(&mut mesh.positions)[2] = Point3::new(0.into(), 3.into(), 4.into());
    let changed = ScalarMesh::<RawReal>::from_native(mesh.clone())
        .graphics_mesh()
        .unwrap();
    assert_eq!(changed.vertices[2].0, [0, 3, 4].map(Real::from));
    assert_eq!(
        changed.vertices[0].1,
        [
            Real::zero(),
            (Real::from(-4) / Real::from(5)).unwrap(),
            (Real::from(3) / Real::from(5)).unwrap()
        ]
    );
    Arc::make_mut(&mut mesh.triangles)[0] = Triangle::new(0, 1, 7);
    assert!(matches!(
        ScalarMesh::<RawReal>::from_native(mesh).graphics_mesh(),
        Err(AdapterError::Construction(ValidationError::Gpu(
            GpuMeshError::SourceTriangleIndexOutOfBounds { index: 7, .. }
        )))
    ));
    // The scalar adapter cache retains at most eight distinct source identities.
    for height in 10..19 {
        ScalarMesh::<RawReal>::from_native(triangle(height.into()))
            .graphics_mesh()
            .unwrap();
    }
    assert_eq!(original.graphics_mesh().unwrap(), expected);
}

#[test]
#[cfg(feature = "attributed")]
/// Synchronizes four callers at a barrier and requires one shared successful buffer address and exact rows.
/// A separately mutated source sidecar gets new coordinates while the original sidecar stays unchanged.
fn attributed_cache_shares_concurrent_success_without_stale_geometry() {
    use csgrs::AttributedMesh;
    use std::sync::{Arc, Barrier};
    let mut geometry = triangle(2.into());
    let sidecar = AttributedMesh::from_uniform(geometry.clone(), ());
    let barrier = Barrier::new(4);
    let addresses = std::thread::scope(|scope| {
        (0..4)
            .map(|_| {
                scope.spawn(|| {
                    barrier.wait();
                    let rows = sidecar.exact_gpu_mesh_buffers().unwrap();
                    assert_eq!(rows.vertices[2].0, [0, 2, 0].map(Real::from));
                    assert_eq!(rows.vertices[0].1, [0, 0, 1].map(Real::from));
                    std::ptr::from_ref(rows) as usize
                })
            })
            .collect::<Vec<_>>()
            .into_iter()
            .map(|handle| handle.join().unwrap())
            .collect::<Vec<_>>()
    });
    assert!(addresses.iter().all(|address| address == &addresses[0]));
    Arc::make_mut(&mut geometry.positions)[2].y = 7.into();
    let changed = AttributedMesh::from_uniform(geometry, ());
    assert_eq!(
        changed.exact_gpu_mesh_buffers().unwrap().vertices[2].0,
        [0, 7, 0].map(Real::from)
    );
    assert_eq!(
        sidecar.exact_gpu_mesh_buffers().unwrap().vertices[2].0,
        [0, 2, 0].map(Real::from)
    );
}

#[test]
#[cfg(feature = "attributed")]
/// Exports authored nonunit normals unchanged even for a degenerate triangle, preserving its source geometry.
/// The corresponding derived-normal export still fails; authored attributes do not certify geometry validity.
fn authored_normal_rows_remain_explicit_boundary_attributes() {
    use csgrs::AttributedMesh;
    use hyperlattice::Vector3;
    let geometry = triangle(Real::zero());
    let normal = Vector3::from_xyz(2.into(), 3.into(), 4.into());
    let sidecar = AttributedMesh::with_authored_normals(
        geometry.clone(),
        vec![()],
        Some(vec![normal; 3]),
    )
    .unwrap();
    for _ in 0..2 {
        let rows = sidecar.exact_gpu_mesh_buffers().unwrap();
        for (_, normal) in &rows.vertices {
            assert_eq!(normal, &[2, 3, 4].map(Real::from));
        }
    }
    assert_eq!(sidecar.geometry(), &geometry);
    assert!(matches!(
        sidecar.geometry().to_exact_gpu_mesh_buffers(),
        Err(GpuMeshError::TriangleNormalUnavailable { .. })
    ));
}

/// Conversion policy may change without changing the adapter's type or
/// the native rows. Neither a built-in hit nor an earlier custom success
/// can stand in for calling the user's conversion.
#[test]
fn graphics_cache_does_not_replay_custom_conversions() {
    use csgrs::adapter::AdapterResult;
    use std::cell::Cell;

    /// Host binary64 strategy with an application-controlled refusal.
    struct Local;
    thread_local! {
        /// Reject exports only during the middle request.
        static DENY: Cell<bool> = const { Cell::new(false) };
    }
    impl ScalarAdapter for Local {
        /// Use the same host type as a cacheable adapter.
        type Scalar = f64;
        /// Use the same name too. Neither coincidence grants cache access.
        const NAME: &'static str = F64::NAME;
        /// Preserve the binary input exactly.
        fn into_real(value: f64) -> AdapterResult<Real> {
            F64::into_real(value)
        }
        /// Delegate to the built-in projection only when enabled.
        fn from_real(value: &Real) -> AdapterResult<f64> {
            if DENY.get() {
                Err(AdapterError::NotFiniteApproximation)
            } else {
                F64::from_real(value)
            }
        }
    }

    let source = triangle(2.into());
    let standard = ScalarMesh::<F64>::from_native(source.clone());
    let custom = ScalarMesh::<Local>::from_native(source);
    let expected = standard.graphics_mesh().unwrap();
    assert_eq!(custom.graphics_mesh().unwrap(), expected);
    DENY.set(true);
    assert_eq!(
        custom.graphics_mesh(),
        Err(AdapterError::NotFiniteApproximation)
    );
    let reused = standard.graphics_mesh().unwrap();
    assert!(triomphe::Arc::ptr_eq(&expected.vertices, &reused.vertices));
    DENY.set(false);
    assert_eq!(custom.graphics_mesh().unwrap(), expected);
}

/// A cancelled coordinate used to project every corner to x=0 and cache
/// the wrong plane. Check the original value, orientation, retry and a
/// second stop after a clear-signal success on the same owners.
#[test]
fn interrupted_graphics_never_become_cached_geometry() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering::Relaxed},
    };

    let stop = Arc::new(AtomicBool::new(true));
    let mut x = Real::from(9).sin();
    x.abort(stop.clone());
    assert!(x.is_aborted());
    let source = TriangleMesh::new(
        vec![
            Point3::new(x.clone(), 0.into(), 0.into()),
            Point3::new(x.clone(), 1.into(), 0.into()),
            Point3::new(x.clone(), 0.into(), 1.into()),
        ],
        vec![Triangle::new(0, 1, 2)],
    );
    let mesh = ScalarMesh::<F64>::from_native(source.clone());
    for _ in 0..2 {
        let cause = GpuMeshError::TriangleNormalFailed {
            triangle: 0,
            source: Problem::Cancelled,
        };
        assert_eq!(source.to_exact_gpu_mesh_buffers(), Err(cause.clone()));
        assert_validation(
            mesh.graphics_mesh().unwrap_err(),
            ValidationError::Gpu(cause),
            ValidationErrorKind::ResourceExhausted,
        );
        assert_eq!(
            F32::from_real(&x),
            Err(AdapterError::Hyperreal(Problem::Cancelled))
        );
        assert_eq!(
            F64::from_real(&x),
            Err(AdapterError::Hyperreal(Problem::Cancelled))
        );
        stop.store(false, Relaxed);
        assert!(!x.is_aborted());
        let rows = mesh.graphics_mesh().unwrap();
        assert_eq!(&rows.indices[..], [0, 1, 2]);
        // Nearest binary64 for sin(9), independently resolved by the
        // directed MPFR test in Hyperreal's conversion suite.
        for ((p, n), [y, z]) in rows.vertices.iter().zip([[0., 0.], [1., 0.], [0., 1.]]) {
            assert_eq!(*p, [0.412_118_485_241_756_6, y, z]);
            assert_eq!(*n, [1., 0., 0.]);
        }
        stop.store(true, Relaxed);
    }
}

/// Exactly eight successful built-in keys fit. Reading the oldest entry
/// does not refresh it. An evicted owner held by the caller stays valid.
#[test]
fn graphics_eviction_uses_insertion_order() {
    use triomphe::Arc;
    let meshes = (1..=9)
        .map(|h| ScalarMesh::<F32>::from_native(triangle(h.into())))
        .collect::<Vec<_>>();
    let first = meshes[0].graphics_mesh().unwrap();
    let second = meshes[1].graphics_mesh().unwrap();
    for m in &meshes[2..8] {
        m.graphics_mesh().unwrap();
    }
    assert!(Arc::ptr_eq(
        &first.vertices,
        &meshes[0].graphics_mesh().unwrap().vertices
    ));
    meshes[8].graphics_mesh().unwrap();
    assert!(Arc::ptr_eq(
        &second.vertices,
        &meshes[1].graphics_mesh().unwrap().vertices
    ));
    let again = meshes[0].graphics_mesh().unwrap();
    assert_eq!(again, first);
    assert!(!Arc::ptr_eq(&first.vertices, &again.vertices));
    assert!(!Arc::ptr_eq(&first.indices, &again.indices));
}
