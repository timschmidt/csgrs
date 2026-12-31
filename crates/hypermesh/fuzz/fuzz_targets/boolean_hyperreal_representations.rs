//! Check Boolean roots of two translated cubes against independent box
//! indicators. The shared translation ranges over all eight structural kinds.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 8]) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

#[path = "support/planar_edges.rs"]
mod planar_edges;

/// Shared scalar representatives, byte decoder and mesh checks.
mod support;
#[path = "support/translated_box_boundary.rs"]
mod translated_box_boundary;

use hypermesh::{
    BooleanExpression, BooleanMeshBatch, BooleanOp, BooleanProgram, MeshCertainty, Real,
    TriangleMesh, TriangleMeshRef, boolean, certify_convex_mesh,
};
use hyperreal::{Rational, StructuralKind};
use support::{
    Bytes, CONTEXT, operation, r, representative_hyperreal_values, signed_volume_numerator,
    validate_batch,
};

/// Root order of the shared four-operation Boolean program.
const OPS: [BooleanOp; 4] = [
    BooleanOp::Union,
    BooleanOp::Intersection,
    BooleanOp::Difference,
    BooleanOp::SymmetricDifference,
];

/// Build the outward faces with each coordinate expressed as the symbolic base
/// plus an integer. The fixture uses offsets in -4..=4 and side length three.
fn translated_box(base: &Real, offset: [i64; 3], extent: i64) -> TriangleMesh {
    let coordinate =
        |axis: usize, high: bool| base + r(offset[axis] + if high { extent } else { 0 });
    support::box_from_coordinates(coordinate)
}

/// Bound both side-three cubes after removing the shared scalar translation.
fn local_boxes(shift: [i64; 3]) -> [translated_box_boundary::Bounds; 2] {
    [([0; 3], [3; 3]), (shift, shift.map(|x| x + 3))]
}

/// Compute material volume from the three overlap lengths, independently of
/// the output mesh. Face, edge and point contacts have zero overlap volume.
fn expected_volume(op: hypermesh::BooleanOp, shift: [i64; 3]) -> i64 {
    let overlap = shift
        .into_iter()
        .map(|value| (3 - value.abs()).max(0))
        .product::<i64>();
    match op {
        hypermesh::BooleanOp::Union => 54 - overlap,
        hypermesh::BooleanOp::Intersection => overlap,
        hypermesh::BooleanOp::Difference => 27 - overlap,
        hypermesh::BooleanOp::SymmetricDifference => 54 - 2 * overlap,
    }
}

/// Independent checks that can prevent the box oracle from confirming a batch.
#[derive(Debug, Eq, PartialEq)]
enum BoxCheckError {
    /// The checker could not prove rational coordinates after removing the known translation.
    UnverifiedLocalChart,
    /// This root's exterior, emptiness or oriented planar boundary differs from the expected set.
    Boundary(
        /// Zero-based index in the requested program roots.
        usize,
    ),
    /// The signed determinant sum for this root contradicts the independent box volume.
    Volume(
        /// Zero-based index whose world-coordinate sum failed.
        usize,
    ),
}

/// Require an exact local chart and compare every oriented boundary. Also
/// check the original world-coordinate determinant sum: a rational sum must
/// equal six times the expected volume, and a symbolic sum must enclose it.
fn check_roots(
    batch: &BooleanMeshBatch,
    base: &Real,
    shift: [i64; 3],
    ops: &[BooleanOp],
) -> Result<(), BoxCheckError> {
    assert_eq!(
        batch.results.len(),
        ops.len(),
        "one boundary per program root"
    );
    let vertices = translated_box_boundary::local_vertices(&batch.vertices, base)
        .ok_or(BoxCheckError::UnverifiedLocalChart)?;
    let boxes = local_boxes(shift);
    for (root, (row, &op)) in batch.results.iter().zip(ops).enumerate() {
        let expected = expected_volume(op, shift);
        if row.exterior_inside
            || row.triangles.is_empty() != (expected == 0)
            || !translated_box_boundary::matches(&vertices, row, op, &boxes)
        {
            return Err(BoxCheckError::Boundary(root));
        }
        let actual = signed_volume_numerator(&batch.vertices, row);
        let expected = Rational::new(6 * expected);
        let compatible = if let Some(value) = actual.exact_rational() {
            value == expected
        } else {
            let [lower, upper] = actual
                .certified_rational_interval(-96)
                .expect("non-rational Boolean volume should have a certified enclosure");
            lower <= expected && expected <= upper
        };
        if !compatible {
            return Err(BoxCheckError::Volume(root));
        }
    }
    Ok(())
}

/// Decode a scalar family, operation, input view and relative translation.
/// The opaque fixture stays disjoint. Compare every requested result in root
/// order and require certified convex and Boolean receipts throughout this fixture.
fn check_boxes(data: [u8; 8]) {
    let mut bytes = Bytes::new(&data);
    let values = representative_hyperreal_values();
    let base = &values[usize::from(bytes.next() % values.len() as u8)];
    let kind = base.detailed_facts().symbolic.kind;
    let op = operation(bytes.next());
    let api = bytes.next() % 3;
    let shift = if kind == StructuralKind::ComputableOpaque {
        // Overlapping opaque-computable shells can intentionally exhaust the
        // exact reference search. Keep this representation in every Boolean
        // API without making the baseline fuzz target a known timeout.
        [4, 4, 4]
    } else {
        [
            bytes.bounded_i64(4),
            bytes.bounded_i64(4),
            bytes.bounded_i64(4),
        ]
    };
    let meshes = [
        translated_box(base, [0, 0, 0], 3),
        translated_box(base, shift, 3),
    ];
    for mesh in &meshes {
        let outcome = certify_convex_mesh(&CONTEXT, mesh.as_ref())
            .unwrap_or_else(|error| panic!("convex box for {kind:?}, shift {shift:?}: {error:?}"));
        assert_eq!(outcome.certainty, MeshCertainty::Certified);
    }
    let refs = [meshes[0].as_ref(), meshes[1].as_ref()];
    let raw_refs = [
        TriangleMeshRef::new(&meshes[0].positions, &meshes[0].triangles),
        TriangleMeshRef::new(&meshes[1].positions, &meshes[1].triangles),
    ];

    let nodes = OPS.map(BooleanExpression::Operation);
    let roots = [0, 1, 2, 3];
    let (views, program, ops) = match api {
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
            OPS.as_slice(),
        ),
    };
    let outcome = boolean(&CONTEXT, views, program).unwrap_or_else(|error| {
        panic!("Boolean boxes for {kind:?}, shift {shift:?}, operations {ops:?}: {error:?}")
    });
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    assert!(
        !outcome
            .value
            .construction_evidence()
            .approximate_512_consumed()
    );
    validate_batch(&outcome.value);
    assert_eq!(
        check_roots(&outcome.value, base, shift, ops),
        Ok(()),
        "box oracle for {kind:?}, shift {shift:?}, operations {ops:?}"
    );
}

#[cfg(not(test))]
libfuzzer_sys::fuzz_target!(|data: [u8; 8]| {
    check_boxes(data);
});

/// Positive replays and corrupted closed boundaries for the box oracle.
#[cfg(test)]
mod tests {
    use super::*;

    /// Actual disjoint-box Boolean results in union, intersection, difference
    /// and symmetric-difference order. Both operands have volume 27.
    fn disjoint_batch() -> BooleanMeshBatch {
        let base = r(0);
        let left = translated_box(&base, [0; 3], 3);
        let right = translated_box(&base, [4, 0, 0], 3);
        let nodes = OPS.map(BooleanExpression::Operation);
        let batch = boolean(
            &CONTEXT,
            &[left.as_ref(), right.as_ref()],
            BooleanProgram::Expressions {
                nodes: &nodes,
                roots: &[0, 1, 2, 3],
            },
        )
        .unwrap();
        assert_eq!(batch.certainty, hypermesh::MeshCertainty::Certified);
        batch.value
    }

    /// Exercise every scalar representative with separated cubes and the four
    /// shared roots. Additionally check rational partial overlap and coincidence.
    #[test]
    fn shared_roots_cover_all_scalar_kinds_and_contact_dimensions() {
        for kind in 0..8 {
            check_boxes([kind, 0, 2, 8, 8, 8, 0, 0]);
        }
        for shift in [[5, 5, 5], [4, 4, 4], [7, 4, 4], [7, 7, 4], [7, 7, 7]] {
            check_boxes([0, 0, 2, shift[0], shift[1], shift[2], 0, 0]);
        }
    }

    /// Check each scalar family at this decoded x selector. Only the opaque
    /// representative fixes all three selectors at eight (shift +4).
    fn check_x_column(x: u8) {
        for kind in 0..8 {
            if kind == 7 && x != 8 {
                continue;
            }
            let shifts = if kind == 7 { 8..=8 } else { 0..=8 };
            for y in shifts.clone() {
                for z in shifts.clone() {
                    for op in 0..4 {
                        for api in 0..2 {
                            check_boxes([kind, op, api, x, y, z, 0, 0]);
                        }
                    }
                    // One selection suffices for the shared four-root program.
                    check_boxes([kind, 0, 2, x, y, z, 0, 0]);
                }
            }
        }
    }

    /// Split the exhaustive fixture by relative x shift so the Rust test
    /// runner can schedule columns independently and replay a single column.
    macro_rules! translation_columns {
        ($($name:ident => $selector:literal),+ $(,)?) => {
            $(
                #[doc = concat!("Replay the translated-box column for x selector ", stringify!($selector), ".")]
                #[test]
                #[ignore = "exhaustive translated-box qualification, run in release mode"]
                fn $name() {
                    check_x_column($selector);
                }
            )+
        };
    }

    translation_columns! {
        shift_x_minus_four => 0, shift_x_minus_three => 1, shift_x_minus_two => 2,
        shift_x_minus_one => 3, shift_x_zero => 4, shift_x_plus_one => 5,
        shift_x_plus_two => 6, shift_x_plus_three => 7, shift_x_plus_four => 8,
    }

    /// Moving the whole batch by an unrelated irrational preserves all signed
    /// volumes. An unavailable chart must surface as missing oracle evidence.
    #[test]
    fn unproved_chart_cannot_pass_by_volume() {
        let mut batch = disjoint_batch();
        for p in std::sync::Arc::make_mut(&mut batch.vertices).iter_mut() {
            p.x += Real::pi();
        }
        assert_eq!(
            check_roots(&batch, &r(0), [4, 0, 0], &OPS),
            Err(BoxCheckError::UnverifiedLocalChart)
        );
    }

    /// Subdividing one triangle's coplanar diagonal at a rational midpoint
    /// leaves the oriented face unchanged, even with a single edge opposite
    /// the two subedges. This tests face equivalence apart from indexed closure.
    #[test]
    fn planar_chain_ignores_diagonal_subdivision() {
        let mut row = hypermesh::BooleanMeshResult::default();
        let mesh = translated_box(&Real::pi(), [0; 3], 3);
        let mut vertices =
            translated_box_boundary::local_vertices(&mesh.positions, &Real::pi()).unwrap();
        row.triangles = mesh
            .triangles
            .iter()
            .map(|t| t.indices().map(|i| i as u32))
            .collect();
        let [a, b, c] = row.triangles[0];
        let m = vertices.len() as u32;
        vertices.push(std::array::from_fn(|axis| {
            (&vertices[a as usize][axis] + &vertices[c as usize][axis])
                .checked_div(&Rational::new(2))
                .unwrap()
        }));
        row.triangles[0] = [a, b, m];
        row.triangles.push([m, b, c]);
        assert!(translated_box_boundary::matches(
            &vertices,
            &row,
            BooleanOp::Difference,
            &local_boxes([4, 0, 0])
        ));
        // Moving the midpoint off the cube face keeps the IDs but changes the geometry.
        vertices[m as usize][2] = Rational::new(4);
        assert!(!translated_box_boundary::matches(
            &vertices,
            &row,
            BooleanOp::Difference,
            &local_boxes([4, 0, 0])
        ));
    }

    /// Global reversal preserves absolute volume and edge balance.
    #[test]
    fn reversed_union_is_detected() {
        let mut batch = disjoint_batch();
        let rows = std::sync::Arc::make_mut(&mut batch.results);
        for triangle in &mut rows[0].triangles {
            triangle.swap(1, 2);
        }
        validate_batch(&batch);
        assert_eq!(
            check_roots(&batch, &r(0), [4, 0, 0], &OPS),
            Err(BoxCheckError::Boundary(0))
        );
    }

    /// A missing difference leaves the first valid root untouched.
    #[test]
    fn later_wrong_root_is_detected() {
        let mut batch = disjoint_batch();
        std::sync::Arc::make_mut(&mut batch.results)[2] = Default::default();
        validate_batch(&batch);
        assert_eq!(
            check_roots(&batch, &r(0), [4, 0, 0], &OPS),
            Err(BoxCheckError::Boundary(2))
        );
    }

    /// A translated difference has the right signed volume and wrong boundary.
    #[test]
    fn equal_volume_wrong_operand_is_detected() {
        let right = translated_box(&r(0), [4, 0, 0], 3);
        let batch = boolean(
            &CONTEXT,
            &[right.as_ref()],
            BooleanProgram::Operation(BooleanOp::Union),
        )
        .unwrap()
        .value;
        validate_batch(&batch);
        assert_eq!(
            check_roots(&batch, &r(0), [4, 0, 0], &[BooleanOp::Difference]),
            Err(BoxCheckError::Boundary(0))
        );
    }
}
