//! Compare regularized Booleans of one to four outward integer boxes against
//! exact oriented boundaries and, independently, occupied grid-cell volumes.
//! Require certified completion even under the terminal-permitting policy.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 32]) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

#[path = "support/planar_edges.rs"]
mod planar_edges;
/// Integer boxes, program selection and structural mesh checks.
mod support;
#[path = "support/translated_box_boundary.rs"]
mod translated_box_boundary;

use hypermesh::{
    BooleanExpression, BooleanMeshBatch, BooleanOp, BooleanProgram, MeshCertainty, TriangleMeshRef,
    boolean,
};
use support::{Bytes, CONTEXT, box_mesh, operation, r, signed_volume_numerator, validate_batch};
use translated_box_boundary::{Bounds, local_vertices, matches};

/// Sum cells using strict midpoint inclusion in each box. Box faces form the
/// grid, so no midpoint lies on a boundary. Generated minima are in −6..=6
/// and side lengths in 1..=5, keeping all doubled coordinates and volumes in i64.
fn oracle_volume(boxes: &[Bounds], operation: BooleanOp) -> i64 {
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

/// Decode one to four positive boxes and select raw, retained or shared
/// four-root evaluation. Check every result and return the verified batch.
fn check_boxes(data: [u8; 32]) -> BooleanMeshBatch {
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
    assert!(!batch.construction_evidence().approximate_512_consumed());
    validate_batch(&batch);
    assert_eq!(batch.results.len(), expected.len());
    let vertices = local_vertices(&batch.vertices, &r(0)).expect("rational box vertices");
    for (result, &operation) in batch.results.iter().zip(expected) {
        let volume = oracle_volume(&bounds, operation);
        assert_eq!(
            signed_volume_numerator(&batch.vertices, result),
            r(6 * volume),
            "oriented boundary disagrees with the {operation:?} box-cell volume",
        );
        assert_eq!(result.triangles.is_empty(), volume == 0);
        assert!(
            matches(&vertices, result, operation, &bounds),
            "wrong oriented boundary or exterior for {operation:?} on {bounds:?}",
        );
    }
    batch
}

#[cfg(not(test))]
libfuzzer_sys::fuzz_target!(|data: [u8; 32]| {
    check_boxes(data);
});

/// Replaying signed volumes alone cannot distinguish a translated result.
/// Two coincident inner cubes cancel in parity and leave the shared
/// intersection intact. Every root is nonempty, including the hollow shell.
#[test]
fn translated_nested_roots_keep_volume_but_change_the_set() {
    let mut data = [0; 32];
    data[..27].copy_from_slice(&[
        3, 0, 2, 6, 6, 6, 4, 4, 4, 7, 7, 7, 2, 2, 2, 8, 8, 8, 0, 0, 0, 8, 8, 8, 0, 0, 0,
    ]);
    let bounds = [
        ([0; 3], [5; 3]),
        ([1; 3], [4; 3]),
        ([2; 3], [3; 3]),
        ([2; 3], [3; 3]),
    ];
    let mut batch = check_boxes(data);
    for point in std::sync::Arc::make_mut(&mut batch.vertices).iter_mut() {
        point.x += r(6);
    }
    validate_batch(&batch);
    let vertices = local_vertices(&batch.vertices, &r(0)).unwrap();
    for (index, volume) in [125, 1, 98, 98].into_iter().enumerate() {
        let row = &batch.results[index];
        let op = operation(index as u8);
        assert_eq!(oracle_volume(&bounds, op), volume);
        assert_eq!(signed_volume_numerator(&batch.vertices, row), r(6 * volume));
        assert!(!matches(&vertices, row, op, &bounds));
    }
}

/// For one through four coincident boxes all results except repeated
/// difference and even parity are the original box. Exercise both single
/// views and the shared program, including boundaryless bounded results.
#[test]
fn coincident_boxes_preserve_multiplicity_and_exterior() {
    for count in 1..=4 {
        for api in 0..3 {
            for selector in 0..if api == 2 { 1 } else { 4 } {
                let mut data = [0; 32];
                data[..3].copy_from_slice(&[count - 1, selector, api]);
                let batch = check_boxes(data);
                let vertices = local_vertices(&batch.vertices, &r(0)).unwrap();
                let boxes = [([-6; 3], [-5; 3]); 4];
                for (index, row) in batch.results.iter().enumerate() {
                    let op = operation(selector + index as u8);
                    let empty = match op {
                        BooleanOp::Union | BooleanOp::Intersection => false,
                        BooleanOp::Difference => count > 1,
                        BooleanOp::SymmetricDifference => count % 2 == 0,
                    };
                    assert_eq!(row.triangles.is_empty(), empty);
                    let mut wrong = row.clone();
                    wrong.exterior_inside = true;
                    assert!(!matches(
                        &vertices,
                        &wrong,
                        op,
                        &boxes[..usize::from(count)]
                    ));
                }
            }
        }
    }
}
