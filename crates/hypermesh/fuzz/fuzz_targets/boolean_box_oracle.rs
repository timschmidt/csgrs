//! Compare regularized Booleans of one to four outward integer boxes against
//! the signed volume of occupied grid cells. Check every requested root,
//! including empty outputs, under the campaign’s terminal-permitting policy.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 32]) -> ()`")]
#![no_main]

mod support;

use hypermesh::{
    BooleanExpression, BooleanOp, BooleanProgram, MeshCertainty, TriangleMeshRef, boolean,
};
use libfuzzer_sys::fuzz_target;
use support::{Bytes, CONTEXT, box_mesh, operation, r, signed_volume_numerator, validate_batch};

/// Sum cells using strict midpoint inclusion in each box. Box faces form the
/// grid, so no midpoint lies on a boundary. Generated minima are in −6..=6
/// and side lengths in 1..=5, keeping all doubled coordinates and volumes in i64.
fn oracle_volume(boxes: &[([i64; 3], [i64; 3])], operation: BooleanOp) -> i64 {
    let mut axes = [Vec::new(), Vec::new(), Vec::new()];
    for (min, max) in boxes {
        for axis in 0..3 {
            axes[axis].extend([min[axis], max[axis]]);
        }
    }
    for coordinates in &mut axes {
        coordinates.sort_unstable();
        coordinates.dedup();
    }

    let mut volume = 0;
    for x in axes[0].windows(2) {
        for y in axes[1].windows(2) {
            for z in axes[2].windows(2) {
                let doubled_sample = [x[0] + x[1], y[0] + y[1], z[0] + z[1]];
                let includes_midpoint = |(min, max): &([i64; 3], [i64; 3])| {
                    (0..3).all(|axis| {
                        2 * min[axis] < doubled_sample[axis] && doubled_sample[axis] < 2 * max[axis]
                    })
                };
                let count = boxes
                    .iter()
                    .filter(|bounds| includes_midpoint(bounds))
                    .count();
                let occupied = match operation {
                    BooleanOp::Union => count > 0,
                    BooleanOp::Intersection => count == boxes.len(),
                    BooleanOp::Difference => count == 1 && includes_midpoint(&boxes[0]),
                    BooleanOp::SymmetricDifference => count % 2 == 1,
                };
                if occupied {
                    volume += (x[1] - x[0]) * (y[1] - y[0]) * (z[1] - z[0]);
                }
            }
        }
    }
    volume
}

fuzz_target!(|data: [u8; 32]| {
    let mut bytes = Bytes::new(&data);
    let mesh_count = 1 + usize::from(bytes.next() % 4);
    let op = operation(bytes.next());
    let api = bytes.next() % 3;
    let mut bounds = Vec::with_capacity(mesh_count);
    for _ in 0..mesh_count {
        let min = [
            bytes.bounded_i64(6),
            bytes.bounded_i64(6),
            bytes.bounded_i64(6),
        ];
        let max = [
            min[0] + bytes.positive_i64(5),
            min[1] + bytes.positive_i64(5),
            min[2] + bytes.positive_i64(5),
        ];
        bounds.push((min, max));
    }
    let meshes = bounds
        .iter()
        .map(|(min, max)| box_mesh(*min, *max))
        .collect::<Vec<_>>();
    let refs = meshes.iter().map(|mesh| mesh.as_ref()).collect::<Vec<_>>();
    let raw_refs = meshes
        .iter()
        .map(|mesh| TriangleMeshRef::new(&mesh.positions, &mesh.triangles))
        .collect::<Vec<_>>();

    let operations = [
        BooleanOp::Union,
        BooleanOp::Intersection,
        BooleanOp::Difference,
        BooleanOp::SymmetricDifference,
    ];
    let nodes = operations.map(BooleanExpression::Operation);
    let roots = [0, 1, 2, 3];
    let (views, program, expected) = match api {
        0 => (
            raw_refs.as_slice(),
            BooleanProgram::Operation(op),
            std::slice::from_ref(&op),
        ),
        1 => (
            refs.as_slice(),
            BooleanProgram::Operation(op),
            std::slice::from_ref(&op),
        ),
        _ => (
            refs.as_slice(),
            BooleanProgram::Expressions {
                nodes: &nodes,
                roots: &roots,
            },
            operations.as_slice(),
        ),
    };
    let outcome = boolean(&CONTEXT, views, program)
        .unwrap_or_else(|error| panic!("integer-box Boolean failed: {error:?}"));
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    let batch = outcome.value;
    validate_batch(&batch);
    assert_eq!(batch.results.len(), expected.len());
    for (result, &operation) in batch.results.iter().zip(expected) {
        assert_eq!(
            signed_volume_numerator(&batch.vertices, result),
            r(6 * oracle_volume(&bounds, operation)),
            "oriented boundary disagrees with the {operation:?} box-cell volume",
        );
    }
});
