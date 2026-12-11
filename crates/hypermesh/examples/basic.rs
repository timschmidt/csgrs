//! Union two disjoint tetrahedra and report the decisions consumed by the Boolean.

use hypermesh::{
    BooleanOp, BooleanProgram, MeshContext, Point3, PredicatePolicy, Real, Triangle, TriangleMesh,
    boolean,
};

/// Permit the 512-bit fallback when an exact predicate remains undecided.
const CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::APPROXIMATE_512);

/// Translate an outward-oriented tetrahedron along x. Each of its three
/// axis edges has length two, including at the ends of the integer offset range.
fn tetrahedron(offset: i64) -> TriangleMesh {
    let origin = Real::from(offset);
    let p = |x: i64, y, z| Point3::new(&origin + Real::from(x), Real::from(y), Real::from(z));
    TriangleMesh::new(
        vec![p(0, 0, 0), p(2, 0, 0), p(0, 2, 0), p(0, 0, 2)],
        vec![
            Triangle::new(0, 2, 1),
            Triangle::new(0, 1, 3),
            Triangle::new(1, 2, 3),
            Triangle::new(2, 0, 3),
        ],
    )
}

/// The solids are separated along x, so all eight triangles survive. Report
/// the operation-local certainty with the count and propagate any Boolean error.
fn main() -> hypermesh::HypermeshResult<()> {
    let first = tetrahedron(0);
    let second = tetrahedron(3);
    let result = boolean(
        &CONTEXT,
        &[first.as_ref(), second.as_ref()],
        BooleanProgram::Operation(BooleanOp::Union),
    )?;
    println!(
        "{} output triangles ({:?})",
        result.value.results[0].triangles.len(),
        result.certainty
    );
    Ok(())
}

/// Translating a corner past the largest i64 preserves its exact distance.
#[test]
fn translated_edge_has_length_two_at_the_integer_limit() {
    let mesh = tetrahedron(i64::MAX);
    assert_eq!(&mesh.positions[1].x - &mesh.positions[0].x, Real::from(2));
}
