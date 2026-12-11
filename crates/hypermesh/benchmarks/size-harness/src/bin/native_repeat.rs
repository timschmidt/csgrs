//! Repeated cube unions on native mesh views for external heap profiling.

use std::hint::black_box;

/// Exact indexed box used by the single-call and repeated-call workloads.
#[path = "../cube.rs"]
mod cube_fixture;

use cube_fixture::cube;
use hypermesh::{BooleanOp, BooleanProgram, MeshContext, PredicatePolicy, boolean};

/// Reuse views of the same two owners, so available mesh facts can carry
/// across calls. Only the last triangle count survives each batch. A missing
/// or invalid iteration count defaults to 512. Zero skips all unions.
/// A Boolean error stops the loop.
fn main() -> hypermesh::HypermeshResult<()> {
    let iterations = std::env::args()
        .nth(1)
        .and_then(|value| value.parse::<usize>().ok())
        .unwrap_or(512);
    let context = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let left = cube(0, 2);
    let right = cube(1, 3);
    let meshes = [left.as_ref(), right.as_ref()];
    let mut polygons = 0;
    for _ in 0..iterations {
        polygons = black_box(boolean(
            black_box(&context),
            black_box(&meshes),
            BooleanProgram::Operation(BooleanOp::Union),
        )?)
        .value
        .results[0]
            .triangles
            .len();
    }
    println!("{iterations} operations, {polygons} final triangles");
    Ok(())
}
