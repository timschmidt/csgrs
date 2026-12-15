//! Feed successful primitive meshes through exact flat-shaded GPU export and
//! strict polygon-soup admission or canonical empty union. Check source-corner order, buffer addressing
//! and directed index pairing. Rejected modeling parameters skip the handoff.

#![no_main]

#[path = "support/sampled_field.rs"]
/// Shared cyclic binary64 fixture decoder and native mesh row checks.
mod sampled_field;

use sampled_field::{assert_mesh_rows, decode_real, real};
use std::collections::BTreeSet;

use csgrs::solid;
use hyperlattice::{Point3, Real, Vector3};
use hyperlimit::PredicatePolicy;
use hypermesh::{MeshContext, TriangleMesh};
use libfuzzer_sys::fuzz_target;

/// Recheck the emitted polygons under the strict kernel policy.
const MESH_CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::STRICT);

/// Smallest generated positive dimension for primitives requiring one.
fn tolerance() -> Real {
    real(1.0e-9)
}

/// Clamp a decoded rational dimension against the exact binary value of the fixture floor.
fn at_least_tolerance(value: Real) -> Real {
    let tolerance = tolerance();
    hyperlimit::real_max(&value, &tolerance, PredicatePolicy::STRICT)
        .value()
        .cloned()
        .expect("decoded rationals have decidable order")
}

/// Choose one of eight solid constructors using three finite cyclic scalars and
/// 3–18 angular segments. The constructor owns dimension and axis validation.
fn decode_mesh(
    bytes: &[u8],
    idx: &mut usize,
) -> Result<TriangleMesh, csgrs::errors::ValidationError> {
    let tag = bytes[*idx % bytes.len()] % 8;
    *idx += 1;
    let a = decode_real(bytes, idx);
    let b = decode_real(bytes, idx);
    let c = decode_real(bytes, idx);
    let segments = (bytes[*idx % bytes.len()] as usize % 16) + 3;
    *idx += 1;

    match tag {
        0 => solid::cube(at_least_tolerance(a.abs())),
        1 => solid::cuboid(
            at_least_tolerance(a.abs()),
            at_least_tolerance(b.abs()),
            at_least_tolerance(c.abs()),
        ),
        2 => solid::sphere(at_least_tolerance(a.abs()), segments, segments),
        3 => solid::cylinder(at_least_tolerance(a.abs()), b, segments),
        4 => solid::frustum(a.abs(), b.abs(), c, segments),
        5 => solid::frustum_between(
            Point3::origin(),
            Point3::new(a.clone(), b.clone(), c.clone()),
            a.abs(),
            b.abs(),
            segments,
        ),
        6 => solid::ellipsoid(
            at_least_tolerance(a.abs()),
            at_least_tolerance(b.abs()),
            at_least_tolerance(c.abs()),
            segments,
            segments,
        ),
        _ => solid::arrow(Point3::origin(), Vector3::from_xyz(a, b, c), segments, false),
    }
}

/// A nonempty indexed surface must use every directed edge once and include
/// its reverse. This independent oracle checks neither vertex links nor geometry.
fn has_paired_directed_edges(
    vertex_count: usize,
    triangles: impl IntoIterator<Item = [usize; 3]>,
) -> bool {
    let mut directed = BTreeSet::new();
    for [a, b, c] in triangles {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            if u >= vertex_count || v >= vertex_count || u == v || !directed.insert((u, v)) {
                return false;
            }
        }
    }
    !directed.is_empty() && directed.iter().all(|&(u, v)| directed.contains(&(v, u)))
}

fuzz_target!(|bytes: &[u8]| {
    if bytes.len() < 4 {
        return;
    }

    let mut idx = 0usize;
    let Ok(mut mesh) = decode_mesh(bytes, &mut idx) else {
        return;
    };
    assert_mesh_rows(&mesh);
    let buffers = mesh
        .to_exact_gpu_mesh_buffers()
        .expect("admitted primitive triangles have certifiable flat normals");

    assert_eq!(buffers.vertices.len(), 3 * mesh.triangles.len());
    assert_eq!(buffers.indices.len(), buffers.vertices.len());
    for (corner, (&index, (position, normal))) in
        buffers.indices.iter().zip(&buffers.vertices).enumerate()
    {
        assert_eq!(index as usize, corner);
        let source = &mesh.positions[mesh.triangles[corner / 3].indices()[corner % 3]];
        assert_eq!(position.each_ref(), [&source.x, &source.y, &source.z]);
        assert!(position.iter().all(Real::is_finite));
        assert!(normal.iter().all(Real::is_finite));
    }
    let soup = hypermesh::polygon_soup(&MESH_CONTEXT, &[mesh.as_ref()]);
    if mesh.triangles.is_empty() {
        assert!(mesh.positions.is_empty());
        assert!(matches!(
            soup,
            Err(hypermesh::HypermeshError::EmptyMesh { mesh_index: 0 })
        ));
        let result = solid::boolean(&mesh, &mesh, hypermesh::BooleanOp::Union).unwrap();
        assert!(result.positions.is_empty() && result.triangles.is_empty());
    } else {
        soup.expect("nonempty primitives are valid reusable Hypermesh input");
    }
    let paired = |mesh: &TriangleMesh| {
        has_paired_directed_edges(
            mesh.positions.len(),
            mesh.triangles.iter().map(|t| t.indices()),
        )
    };
    let closed = mesh.is_closed_manifold();
    assert_eq!(closed, paired(&mesh));
    if closed {
        let first = &mut std::sync::Arc::make_mut(&mut mesh.triangles)[0];
        let [a, b, c] = first.indices();
        *first = hypermesh::Triangle::new(a, c, b);
        assert!(!paired(&mesh));
        assert!(!mesh.is_closed_manifold());
    }
});
