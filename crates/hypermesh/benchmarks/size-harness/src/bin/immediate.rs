//! Measure a single materialized Boolean on two overlapping axis-aligned cubes.

use std::hint::black_box;

/// Exact indexed box used by the single-call and repeated-call workloads.
#[path = "../cube.rs"]
mod cube_fixture;

use hypermesh::{BooleanOp, BooleanProgram, MeshContext, PredicatePolicy, boolean};

use cube_fixture::cube;

/// Select intersection, difference or symmetric difference by the first argument,
/// defaulting to union. A second argument of `strict` selects certified-only
/// decisions. Print the actual certainty, shared vertex count and first boundary
/// triangle count, or propagate the Boolean error.
fn main() -> hypermesh::HypermeshResult<()> {
    let operation = match std::env::args().nth(1).as_deref() {
        Some("intersection") => BooleanOp::Intersection,
        Some("difference") => BooleanOp::Difference,
        Some("symmetric-difference") => BooleanOp::SymmetricDifference,
        _ => BooleanOp::Union,
    };
    let policy = match std::env::args().nth(2).as_deref() {
        Some("strict") => PredicatePolicy::STRICT,
        _ => PredicatePolicy::APPROXIMATE_512,
    };
    let context = MeshContext::new(policy);
    let left = cube(0, 2);
    let right = cube(1, 3);
    let result = boolean(
        black_box(&context),
        black_box(&[left.as_ref(), right.as_ref()]),
        BooleanProgram::Operation(black_box(operation)),
    )?;
    println!(
        "{:?}: {} vertices, {} triangles",
        result.certainty,
        result.value.vertices.len(),
        result.value.results[0].triangles.len()
    );
    Ok(())
}
