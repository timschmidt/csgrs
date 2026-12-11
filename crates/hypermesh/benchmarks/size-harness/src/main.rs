//! Binary-size fixture for a single regularized Boolean on two overlapping tetrahedra.

use std::hint::black_box;

use hypermesh::{
    BooleanOp, BooleanProgram, MeshContext, Point3, PredicatePolicy, Real, Triangle, TriangleMesh,
    boolean,
};

/// Four outward triangles at the translated origin and its three axis intercepts
/// at distance three. The fixture uses offsets zero and one for overlapping interiors.
fn tetrahedron(x_offset: i64) -> TriangleMesh {
    let point = |x, y, z| Point3::new(Real::from(x + x_offset), Real::from(y), Real::from(z));
    TriangleMesh::new(
        vec![
            point(0, 0, 0),
            point(3, 0, 0),
            point(0, 3, 0),
            point(0, 0, 3),
        ],
        vec![
            Triangle::new(0, 2, 1),
            Triangle::new(0, 1, 3),
            Triangle::new(1, 2, 3),
            Triangle::new(2, 0, 3),
        ],
    )
}

/// Map the first CLI argument to an intersection, difference or symmetric
/// difference. Absent and unrecognized values select union.
fn selected_operation() -> BooleanOp {
    match std::env::args().nth(1).as_deref() {
        Some("intersection") => BooleanOp::Intersection,
        Some("difference") => BooleanOp::Difference,
        Some("symmetric-difference") => BooleanOp::SymmetricDifference,
        _ => BooleanOp::Union,
    }
}

/// Run the selected operation under the 512-bit fallback policy and print the
/// root, vertex and first boundary triangle counts. The counts omit the local
/// certainty receipt. Propagate a geometry error to the process entry point.
fn main() -> hypermesh::HypermeshResult<()> {
    let context = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let first = tetrahedron(0);
    let second = tetrahedron(1);
    let result = boolean(
        black_box(&context),
        black_box(&[first.as_ref(), second.as_ref()]),
        BooleanProgram::Operation(black_box(selected_operation())),
    )?
    .into_value();
    println!(
        "{} outputs, {} vertices, {} triangles",
        result.results.len(),
        result.vertices.len(),
        result.results[0].triangles.len()
    );
    Ok(())
}
