//! Exercise Boolean operations on two or three rational polyhedra. Optional
//! subdivision and an additional shell on the first operand stress source
//! reconstruction. Each mode checks the claims of one public call pattern.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 48]) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

#[path = "support/planar_edges.rs"]
mod planar_edges;
#[path = "support/rational_boundary.rs"]
mod rational_boundary;
/// Byte decoder, polyhedron generators and structural checks shared by the fuzz targets.
mod support;

use hypermesh::{
    BooleanExpression, BooleanMeshBatch, BooleanOp, BooleanProgram, HypermeshError, MeshCertainty,
    TriangleMeshRef, boolean,
};
use support::{
    Bytes, CONTEXT, combine_meshes, convex_mesh, operation, signed_volume_numerator,
    subdivide_once, validate_batch,
};

/// Root order for the shared variadic truth program.
const OPS: [BooleanOp; 4] = [
    BooleanOp::Union,
    BooleanOp::Intersection,
    BooleanOp::Difference,
    BooleanOp::SymmetricDifference,
];

/// Require certified geometry and the requested root count. For this rational
/// fixture, a nonempty bounded solid has positive signed volume and the
/// oriented boundary of its complement has the opposite sign.
fn require_program(
    meshes: &[TriangleMeshRef<'_>],
    program: BooleanProgram<'_>,
) -> BooleanMeshBatch {
    let count = match program {
        BooleanProgram::Operation(_) => 1,
        BooleanProgram::Expressions { roots, .. } => roots.len(),
    };
    let outcome = boolean(&CONTEXT, meshes, program)
        .unwrap_or_else(|error| panic!("supported exact Boolean input failed: {error:?}"));
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    let batch = outcome.value;
    assert!(!batch.construction_evidence().approximate_512_consumed());
    assert_eq!(batch.results.len(), count);
    validate_batch(&batch);
    for row in batch.results.iter() {
        let volume = signed_volume_numerator(&batch.vertices, row)
            .exact_rational()
            .expect("rational signed volume");
        assert_eq!(volume.is_zero(), row.triangles.is_empty());
        if !row.triangles.is_empty() {
            assert_eq!(volume.is_negative(), row.exterior_inside);
        }
    }
    batch
}

/// Evaluate a bounded variadic operation. The unbounded cell lies outside
/// every generated operand, including when the selected boundary is empty.
fn require_operation(meshes: &[TriangleMeshRef<'_>], operation: BooleanOp) -> BooleanMeshBatch {
    let batch = require_program(meshes, BooleanProgram::Operation(operation));
    assert!(!batch.results[0].exterior_inside);
    batch
}

/// Compare a program root against a separate bounded operation, including
/// exact oriented multiplicities, exterior truth and signed determinant sums.
fn check_against_operation(
    batch: &BooleanMeshBatch,
    root: usize,
    meshes: &[TriangleMeshRef<'_>],
    op: BooleanOp,
) {
    let single = require_operation(meshes, op);
    assert!(
        rational_boundary::matches(batch, root, &single, 0, false),
        "root {root} disagrees with {op:?}"
    );
    assert_eq!(
        signed_volume_numerator(&batch.vertices, &batch.results[root]),
        signed_volume_numerator(&single.vertices, &single.results[0]),
    );
}

/// Decode the generator and one of nine checks for operations, shared roots,
/// raw views, operand reordering, duplicate operands or bounded materialization.
fn check_pipeline(data: [u8; 48]) {
    let mut bytes = Bytes::new(&data);
    let mode = bytes.next() % 9;
    let op = operation(bytes.next());
    let mesh_count = 2 + usize::from(bytes.next() % 2);
    let mut meshes = (0..mesh_count)
        .map(|_| convex_mesh(&mut bytes))
        .collect::<Vec<_>>();

    if bytes.next() & 3 == 0 {
        meshes[0] = subdivide_once(meshes[0].clone());
    }
    if bytes.next() & 7 == 0 {
        let component = convex_mesh(&mut bytes);
        meshes[0] = combine_meshes(&[meshes[0].clone(), component]);
    }

    let refs = meshes.iter().map(|mesh| mesh.as_ref()).collect::<Vec<_>>();
    match mode {
        0 => {
            require_operation(&refs, op);
        }
        1 => {
            let nodes = OPS.map(BooleanExpression::Operation);
            let roots = [0, 1, 2, 3];
            let batch = require_program(
                &refs,
                BooleanProgram::Expressions {
                    nodes: &nodes,
                    roots: &roots,
                },
            );
            for (root, op) in OPS.into_iter().enumerate() {
                check_against_operation(&batch, root, &refs, op);
            }
        }
        2 => {
            let raw_refs = meshes
                .iter()
                .map(|mesh| TriangleMeshRef::new(&mesh.positions, &mesh.triangles))
                .collect::<Vec<_>>();
            check_against_operation(&require_operation(&refs, op), 0, &raw_refs, op);
        }
        3 => {
            let pair = [convex_mesh(&mut bytes), convex_mesh(&mut bytes)];
            let retained = [pair[0].as_ref(), pair[1].as_ref()];
            let raw = [
                TriangleMeshRef::new(&pair[0].positions, &pair[0].triangles),
                TriangleMeshRef::new(&pair[1].positions, &pair[1].triangles),
            ];
            check_against_operation(&require_operation(&retained, op), 0, &raw, op);
        }
        4 => {
            let commutative = match bytes.next() % 3 {
                0 => BooleanOp::Union,
                1 => BooleanOp::Intersection,
                _ => BooleanOp::SymmetricDifference,
            };
            let reversed = refs.iter().rev().copied().collect::<Vec<_>>();
            check_against_operation(
                &require_operation(&refs, commutative),
                0,
                &reversed,
                commutative,
            );
        }
        5 => {
            let repeated = [refs[0], refs[0]];
            let result = require_operation(&repeated, op);
            match op {
                BooleanOp::Union | BooleanOp::Intersection => {
                    check_against_operation(&result, 0, &[refs[0]], BooleanOp::Union)
                }
                BooleanOp::Difference | BooleanOp::SymmetricDifference => {
                    let source = require_operation(&[refs[0]], BooleanOp::Union);
                    assert!(!source.results[0].triangles.is_empty());
                    assert!(result.results[0].triangles.is_empty());
                    assert!(result.vertices.is_empty());
                }
            }
        }
        6 => {
            let nodes = [
                BooleanExpression::Operand(0),
                BooleanExpression::Operand(1),
                BooleanExpression::Not(0),
                BooleanExpression::Not(1),
                BooleanExpression::And([0, 3]),
                BooleanExpression::And([1, 2]),
                BooleanExpression::Or([0, 1]),
                BooleanExpression::Not(6),
            ];
            let roots = [4, 5, 7];
            let batch = require_program(
                &refs[..2],
                BooleanProgram::Expressions {
                    nodes: &nodes,
                    roots: &roots,
                },
            );
            let reversed = [refs[1], refs[0]];
            check_against_operation(&batch, 0, &refs[..2], BooleanOp::Difference);
            check_against_operation(&batch, 1, &reversed, BooleanOp::Difference);
            let union = require_operation(&refs[..2], BooleanOp::Union);
            assert!(rational_boundary::matches(&batch, 2, &union, 0, true));
            assert_eq!(
                batch.into_triangle_meshes().unwrap_err(),
                HypermeshError::UnboundedBooleanOutput { output: 2 }
            );
        }
        7 => {
            let single = require_operation(&refs, op);
            let meshes = single.clone().into_triangle_meshes().unwrap();
            assert_eq!(meshes.len(), 1);
            let mesh = &meshes[0];
            assert_eq!(mesh.construction_evidence(), single.construction_evidence());
            assert!(
                mesh.triangles
                    .iter()
                    .map(|t| t.indices())
                    .eq(single.results[0]
                        .triangles
                        .iter()
                        .map(|t| t.map(|i| i as usize)))
            );
            if mesh.triangles.is_empty() {
                assert!(mesh.positions.is_empty());
            } else {
                assert!(std::sync::Arc::ptr_eq(&mesh.positions, &single.vertices));
                check_against_operation(&single, 0, &[mesh.as_ref()], BooleanOp::Union);
            }
        }
        _ => {
            for candidate in OPS {
                require_operation(&refs, candidate);
            }
        }
    }
}

#[cfg(not(test))]
libfuzzer_sys::fuzz_target!(|data: [u8; 48]| check_pipeline(data));

/// Regressions for orientation, placement and exterior truth lost by the former volume comparison.
#[cfg(test)]
mod tests {
    use super::*;
    use support::tetrahedron;

    /// Obtain a bounded, oblique-sided solid of volume four at a known origin.
    fn tetrahedron_batch(origin: [i64; 3]) -> BooleanMeshBatch {
        let mesh = tetrahedron(origin, [2, 3, 4]);
        require_operation(&[mesh.as_ref()], BooleanOp::Union)
    }

    /// Use the supplied authored faces directly as the expected oriented
    /// boundary. These fixtures need no Boolean operation to define the answer.
    fn authored_boundary(mesh: &hypermesh::TriangleMesh) -> BooleanMeshBatch {
        let row = hypermesh::BooleanMeshResult {
            triangles: mesh
                .triangles
                .iter()
                .map(|t| t.indices().map(|i| u32::try_from(i).unwrap()))
                .collect(),
            sources: (0..mesh.triangles.len())
                .map(|i| hypermesh::TriangleSource {
                    mesh: 0,
                    triangle: isize::try_from(i).unwrap(),
                    orientation: 1,
                })
                .collect(),
            exterior_inside: false,
        };
        BooleanMeshBatch::new(mesh.positions.to_vec(), vec![row])
    }

    /// The plane x = 2 clips x + y + z ≤ 4 into a
    /// translated side-two tetrahedron. Its subdivided sloping face must
    /// still agree after materialization and a subsequent unary union.
    #[test]
    fn clipped_tetrahedron_matches_subdivided_authored_boundary() {
        let solid = tetrahedron([0; 3], [4; 3]);
        let clip = support::box_mesh([2, -1, -1], [5, 5, 5]);
        let expected = authored_boundary(&subdivide_once(tetrahedron([2, 0, 0], [2; 3])));
        let intersection =
            require_operation(&[solid.as_ref(), clip.as_ref()], BooleanOp::Intersection);
        assert!(rational_boundary::matches(
            &intersection,
            0,
            &expected,
            0,
            false
        ));
        let materialized = hypermesh::TriangleMesh::try_from(intersection).unwrap();
        check_against_operation(&expected, 0, &[materialized.as_ref()], BooleanOp::Union);
    }

    /// Replay every mode on a tetrahedron, box and octahedron with ordered
    /// integer bounds. Subdivide the first operand and keep one shell per operand.
    #[test]
    fn nine_pipeline_modes_accept_mixed_polyhedra() {
        let mut data = [1; 48];
        data[2] = 1;
        for (i, kind) in [1, 0, 2].into_iter().enumerate() {
            data[3 + 8 * i..11 + 8 * i].copy_from_slice(&[kind, 5 + i as u8, 5, 5, 2, 2, 2, 0]);
        }
        data[27] = 0;
        for mode in 0..9 {
            data[0] = mode;
            check_pipeline(data);
        }
    }

    /// Translating the selected tetrahedron preserves its volume and changes its set.
    #[test]
    fn translated_equal_volume_is_detected() {
        let left = tetrahedron_batch([0; 3]);
        let right = tetrahedron_batch([1, 0, 0]);
        assert!(!rational_boundary::matches(&left, 0, &right, 0, false));
    }

    /// Reversing all triangle cycles preserves absolute volume and indexed closure.
    #[test]
    fn reversed_winding_is_detected() {
        let batch = tetrahedron_batch([0; 3]);
        let mut reversed = batch.clone();
        for triangle in &mut std::sync::Arc::make_mut(&mut reversed.results)[0].triangles {
            triangle.swap(0, 2);
        }
        validate_batch(&reversed);
        assert!(!rational_boundary::matches(&batch, 0, &reversed, 0, false));
    }

    /// A boundaryless universe and an empty bounded set share every triangle row.
    #[test]
    fn exterior_change_is_detected() {
        let universe = hypermesh::BooleanMeshResult {
            exterior_inside: true,
            ..Default::default()
        };
        let batch = BooleanMeshBatch::new(vec![], vec![Default::default(), universe]);
        assert!(!rational_boundary::matches(&batch, 0, &batch, 1, false));
    }
}
