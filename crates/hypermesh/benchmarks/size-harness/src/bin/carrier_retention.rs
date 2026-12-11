//! Hold empty mesh owners together so external tools can measure their aggregate storage.

use std::hint::black_box;

use hypermesh::TriangleMesh;

/// Allocate the requested number of empty native meshes, retain them together
/// through the observation and print their count. A missing or invalid count
/// defaults to 100,000. Vector allocation follows the process allocator.
fn main() {
    let mesh_count = std::env::args()
        .nth(1)
        .and_then(|value| value.parse::<usize>().ok())
        .unwrap_or(100_000);
    let mut meshes = Vec::with_capacity(mesh_count);
    for _ in 0..mesh_count {
        meshes.push(TriangleMesh::new(Vec::new(), Vec::new()));
    }
    println!("{} cold mesh carriers", black_box(meshes).len());
}
