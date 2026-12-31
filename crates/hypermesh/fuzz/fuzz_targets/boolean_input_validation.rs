//! Exercise typed Boolean input and program failures on a rational cube.
//! Four bytes select the defect, operation, triangle and invalid index.
//! Removing a face exposes three boundary edges. Reversing one keeps the
//! edge incidences and unbalances the three directed edge counts.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 4]) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

/// Shared byte decoding, cube construction and campaign context.
mod support;

use hypermesh::error::BooleanProgramError;
use hypermesh::{
    BooleanExpression, BooleanOp, BooleanProgram, HypermeshError, Triangle, TriangleMesh, boolean,
};
use support::{Bytes, CONTEXT, box_mesh, operation};

/// Evaluate a single malformed operand and return its exact error payload.
/// A successful Boolean result fails the fixture.
fn rejection(mesh: &TriangleMesh, operation: BooleanOp) -> HypermeshError {
    boolean(
        &CONTEXT,
        &[mesh.as_ref()],
        BooleanProgram::Operation(operation),
    )
    .unwrap_err()
}

/// Check one of eleven malformed mesh or program cases on a side-four cube.
fn check_rejection(data: [u8; 4]) {
    let mut bytes = Bytes::new(&data);
    let mutation = bytes.next() % 11;
    let op = operation(bytes.next());
    let mesh = box_mesh([-2, -2, -2], [2, 2, 2]);

    match mutation {
        0 => {
            let error = boolean(&CONTEXT, &[], BooleanProgram::Operation(op)).unwrap_err();
            assert_eq!(error, HypermeshError::EmptyInput);
        }
        1 => {
            let invalid = if bytes.next() & 1 == 0 {
                TriangleMesh::new(Vec::new(), mesh.triangles.to_vec())
            } else {
                TriangleMesh::new(mesh.positions.to_vec(), Vec::new())
            };
            assert_eq!(
                rejection(&invalid, op),
                HypermeshError::EmptyMesh { mesh_index: 0 },
            );
        }
        2 => {
            let triangle = usize::from(bytes.next()) % mesh.triangles.len();
            let invalid = mesh.positions.len() + usize::from(bytes.next() % 8);
            let mut triangles = mesh.triangles.to_vec();
            triangles[triangle].v0 = invalid;
            let invalid_mesh = TriangleMesh::new(mesh.positions.to_vec(), triangles);
            assert_eq!(
                rejection(&invalid_mesh, op),
                HypermeshError::VertexIndexOutOfBounds {
                    index: invalid,
                    vertex_count: mesh.positions.len(),
                },
            );
        }
        3 => {
            let triangle = usize::from(bytes.next()) % mesh.triangles.len();
            let mut triangles = mesh.triangles.to_vec();
            triangles[triangle].v1 = triangles[triangle].v0;
            let invalid_mesh = TriangleMesh::new(mesh.positions.to_vec(), triangles);
            assert!(matches!(
                rejection(&invalid_mesh, op),
                HypermeshError::DegenerateTriangle {
                    mesh_index: 0,
                    triangle_index
                } if triangle_index == triangle
            ));
        }
        4 => {
            let triangle = usize::from(bytes.next()) % mesh.triangles.len();
            let mut triangles = mesh.triangles.to_vec();
            triangles.remove(triangle);
            let invalid_mesh = TriangleMesh::new(mesh.positions.to_vec(), triangles);
            assert!(matches!(
                rejection(&invalid_mesh, op),
                HypermeshError::OpenInput {
                    mesh_index: 0,
                    boundary_edges: 3,
                }
            ));
        }
        5 => {
            let triangle = usize::from(bytes.next()) % mesh.triangles.len();
            let mut triangles = mesh.triangles.to_vec();
            let [a, b, c] = triangles[triangle].indices();
            triangles[triangle] = Triangle::new(a, c, b);
            let invalid_mesh = TriangleMesh::new(mesh.positions.to_vec(), triangles);
            assert!(matches!(
                rejection(&invalid_mesh, op),
                HypermeshError::NonPwnInput {
                    mesh_index: 0,
                    unbalanced_edges: 3,
                }
            ));
        }
        6 => {
            let mut triangles = mesh.triangles.to_vec();
            triangles.pop();
            let invalid_mesh = TriangleMesh::new(mesh.positions.to_vec(), triangles);
            let error = rejection(&invalid_mesh, op);
            assert!(
                matches!(
                    &error,
                    HypermeshError::OpenInput {
                        mesh_index: 0,
                        boundary_edges: 3,
                    }
                ),
                "{error:?}"
            );
        }
        invalid_program => {
            let operand = [BooleanExpression::Operand(1)];
            let forward = [BooleanExpression::Not(0)];
            let valid = [BooleanExpression::Operand(0)];
            let (nodes, roots, reason): (&[_], &[_], _) = match invalid_program {
                7 => (&valid, &[], BooleanProgramError::EmptyRoots),
                8 => (
                    &operand,
                    &[0],
                    BooleanProgramError::OperandOutOfBounds {
                        node: 0,
                        operand: 1,
                        operand_count: 1,
                    },
                ),
                9 => (
                    &forward,
                    &[0],
                    BooleanProgramError::NonEarlierDependency {
                        node: 0,
                        dependency: 0,
                    },
                ),
                _ => (
                    &valid,
                    &[1],
                    BooleanProgramError::RootOutOfBounds {
                        output: 0,
                        root: 1,
                        node_count: 1,
                    },
                ),
            };
            assert_eq!(
                boolean(
                    &CONTEXT,
                    &[mesh.as_ref()],
                    BooleanProgram::Expressions { nodes, roots },
                )
                .unwrap_err(),
                HypermeshError::InvalidBooleanProgram { reason }
            );
        }
    }
}

#[cfg(not(test))]
libfuzzer_sys::fuzz_target!(|data: [u8; 4]| check_rejection(data));

/// Cover all decoded choices, including both missing buffers, all twelve
/// triangle positions and each of the eight out-of-range vertex indices.
#[test]
fn cube_defects_and_program_errors_keep_their_diagnostics() {
    for mutation in 0..11 {
        let faces = match mutation {
            1 => 2,
            2..=5 => 12,
            _ => 1,
        };
        let offsets = if mutation == 2 { 8 } else { 1 };
        for op in 0..4 {
            for face in 0..faces {
                for offset in 0..offsets {
                    check_rejection([mutation, op, face, offset]);
                }
            }
        }
    }
}
