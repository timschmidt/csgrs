//! Repeat the same two-octahedron union for external cache and heap profiling.
//! Print the total triangle count across completed certified unions.

/// Exact rational meshes shared with the Boolean benchmarks.
#[path = "../benches/common/mod.rs"]
#[allow(dead_code)]
mod common;

use std::hint::black_box;
use std::num::ParseIntError;

use hypermesh::{
    BooleanMeshBatch, BooleanOp, BooleanProgram, MeshCertainty, MeshContext, MeshOutcome,
    PredicatePolicy, boolean,
};

/// Permit the 512-bit terminal during dispatch. The fixture requires certified completion.
const CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::APPROXIMATE_512);

/// Parse the optional number of complete unions. Zero performs no union.
fn repetitions(argument: Option<&str>) -> Result<usize, ParseIntError> {
    argument.map_or(Ok(256), str::parse)
}

/// Read the sole requested root after checking its operation-local receipt.
fn certified_triangle_count(outcome: &MeshOutcome<BooleanMeshBatch>) -> usize {
    assert_eq!(
        outcome.certainty,
        MeshCertainty::Certified,
        "octahedron union must remain certified"
    );
    outcome.value.results[0].triangles.len()
}

/// Reuse the original mesh buffers for every union. The sum fits in u128
/// because both the repetition count and each triangle count fit in usize.
fn main() {
    let repetitions = repetitions(std::env::args().nth(1).as_deref())
        .expect("expected a nonnegative repetition count representable as usize");
    let meshes = common::octahedron_pair();
    let mut triangles = 0_u128;
    for _ in 0..repetitions {
        let result = boolean(
            &CONTEXT,
            black_box(&[meshes[0].as_ref(), meshes[1].as_ref()]),
            BooleanProgram::Operation(BooleanOp::Union),
        )
        .expect("octahedron union must complete");
        triangles += black_box(certified_triangle_count(&result)) as u128;
    }
    println!("{triangles}");
}

#[cfg(test)]
mod tests {
    //! CLI range and qualification regressions for the profiling fixture.
    use super::*;

    /// A negative argument previously executed an empty loop and printed zero.
    #[test]
    fn repetition_counts_distinguish_zero_from_invalid_input() {
        assert_eq!(repetitions(None), Ok(256));
        assert_eq!(repetitions(Some("0")), Ok(0));
        assert_eq!(repetitions(Some("2")), Ok(2));
        assert!(repetitions(Some("-1")).is_err());
        assert!(repetitions(Some("1.5")).is_err());
    }

    /// A successful but qualified batch must fail before its triangles are counted.
    #[test]
    #[should_panic(expected = "octahedron union must remain certified")]
    fn approximate_completion_cannot_enter_the_measurement() {
        certified_triangle_count(&MeshOutcome {
            value: BooleanMeshBatch::default(),
            certainty: MeshCertainty::Approximate512Consumed,
        });
    }
}
