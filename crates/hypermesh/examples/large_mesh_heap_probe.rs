//! Run one prepared Boolean for external heap and process profilers. Fixture
//! construction and optional cache priming also take place in this process.

/// Shared corpus generators and conversion from finite binary64 fixture coordinates.
#[path = "../competitive/support.rs"]
#[allow(dead_code)]
mod competitive_support;
/// Operand preparation shared with the other heap probe.
#[path = "support/large_mesh_probe.rs"]
mod large_mesh_probe;
/// Exact midpoint subdivision used for an externally supplied OBJ.
#[path = "../benches/common/mod.rs"]
#[allow(dead_code)]
mod mesh_common;

use std::hint::black_box;

use hypermesh::{BooleanProgram, MeshContext, PredicatePolicy, boolean};
use large_mesh_probe::{FIXTURE_HELP, input_views, prepare_large_fixture, prime_input};

/// Accept a fixture selector and either `strict` or `approximate-512`.
/// Prepare its two views, execute the requested Boolean and print its local
/// certainty and materialized row counts. Invalid arguments or a failed
/// operation terminate the probe.
fn main() {
    let mut args = std::env::args().skip(1);
    let fixture = args.next().expect(FIXTURE_HELP);
    let (policy_name, policy) = match args.next().as_deref() {
        Some("strict") => ("STRICT", PredicatePolicy::STRICT),
        Some("approximate-512") => ("APPROXIMATE_512", PredicatePolicy::APPROXIMATE_512),
        _ => panic!("expected strict or approximate-512"),
    };
    assert!(
        args.next().is_none(),
        "expected exactly one fixture and one policy"
    );
    let prepared = prepare_large_fixture(&fixture);
    let name = prepared.name;
    let meshes = prepared.meshes;
    let input_triangles = meshes[0].triangles.len() + meshes[1].triangles.len();
    let context = MeshContext::new(policy);
    prime_input(&context, &meshes, prepared.input_path);
    let views = input_views(&meshes, prepared.input_path);

    let result = boolean(
        &context,
        black_box(&views),
        BooleanProgram::Operation(prepared.operation),
    )
    .expect("large fixture Boolean must complete under the selected policy");
    println!(
        "{name}: policy={policy_name}, certainty={:?}, input_triangles={input_triangles}, \
         output_vertices={}, output_triangles={}",
        result.certainty,
        result.value.vertices.len(),
        result.value.results[0].triangles.len()
    );
}
