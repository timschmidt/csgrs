//! Exercise transformed convex operands through the surface Boolean. Rational
//! cases compare oriented boundaries, exterior truth and signed volume across
//! two call paths. Symbolic cases check the selected operation and its
//! reported qualifications when construction succeeds.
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
/// Byte decoding, finite convex source generators and boundary checks.
mod support;

use hyperlattice::{Matrix4, Matrix4TransformKind};
use hypermesh::{
    BooleanExpression, BooleanMeshBatch, BooleanOp, BooleanProgram, HypermeshError, MeshCertainty,
    Real, Triangle, TriangleMesh, TriangleMeshRef, boolean, certify_convex_mesh,
};
use hyperreal::StructuralKind;
use support::{
    Bytes, CONTEXT, convex_mesh, operation, r, representative_hyperreal_values,
    signed_volume_numerator, validate_batch,
};

/// Matrix sequence applied to every source vertex before rebuilding the mesh.
struct TransformPlan {
    /// Exact maps in application order, including a translation when the first
    /// matrix has no free entry for the selected scalar representation.
    stages: Vec<Matrix4>,
    /// Swap two triangle indices when the generated map reverses handedness.
    reverses_orientation: bool,
}

/// Embed a small integer coefficient array in an exact homogeneous matrix.
fn matrix(values: [[i64; 4]; 4]) -> Matrix4 {
    Matrix4::new(values.map(|row| row.map(r)))
}

/// Check that the generated matrix actually enters the intended structural class.
fn assert_transform_kind(matrix: &Matrix4, expected: Matrix4TransformKind) {
    assert_eq!(matrix.structural_facts().transform_kind, expected);
}

/// Make the selected real the x displacement of a classified translation.
fn value_translation(value: Real) -> Matrix4 {
    let translation = Matrix4::affine_translation([value, Real::zero(), Real::zero()]);
    assert_transform_kind(&translation, Matrix4TransformKind::AffineTranslation);
    translation
}

/// Select one of six matrix classes and place the chosen scalar in a known entry.
/// Supply one of the eight nonzero fixture values. The last family has
/// weight z + 32 in [23, 41] and determinant ±32. Its General tag alone
/// implies neither fact. Only families 1, 3, 4 and 5 can reflect.
fn transform_plan(family: u8, control: u8, value: &Real) -> TransformPlan {
    let family = family % 6;
    let reverses_orientation = matches!(family, 1 | 3..=5) && control & 1 != 0;
    let (matrix, expected, value_entry): (Matrix4, Matrix4TransformKind, Option<(usize, usize)>) =
        match family {
            0 => (Matrix4::identity(), Matrix4TransformKind::Identity, None),
            1 => {
                let matrix = if reverses_orientation {
                    matrix([[0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
                } else {
                    matrix([[0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
                };
                (matrix, Matrix4TransformKind::SignedPermutation, None)
            }
            2 => (
                Matrix4::affine_translation([
                    value.clone(),
                    r(i64::from(control % 5) - 2),
                    r(i64::from((control / 5) % 5) - 2),
                ]),
                Matrix4TransformKind::AffineTranslation,
                Some((0, 3)),
            ),
            3 => {
                let sx = if reverses_orientation { -2 } else { 2 };
                (
                    Matrix4::new([
                        [r(sx), Real::zero(), Real::zero(), value.clone()],
                        [Real::zero(), r(2), Real::zero(), Real::zero()],
                        [Real::zero(), Real::zero(), r(3), Real::zero()],
                        [Real::zero(), Real::zero(), Real::zero(), Real::one()],
                    ]),
                    Matrix4TransformKind::AffineDiagonalLinear,
                    Some((0, 3)),
                )
            }
            4 => {
                let sx = if reverses_orientation { -1 } else { 1 };
                (
                    Matrix4::new([
                        [r(sx), value.clone(), Real::zero(), Real::zero()],
                        [Real::zero(), r(2), Real::one(), Real::zero()],
                        [Real::zero(), Real::zero(), Real::one(), Real::zero()],
                        [Real::zero(), Real::zero(), Real::zero(), Real::one()],
                    ]),
                    Matrix4TransformKind::Affine,
                    Some((0, 1)),
                )
            }
            _ => {
                let sx = if reverses_orientation { -1 } else { 1 };
                (
                    Matrix4::new([
                        [r(sx), value.clone(), Real::zero(), Real::zero()],
                        [Real::zero(), Real::one(), Real::zero(), Real::zero()],
                        [Real::zero(), Real::zero(), Real::one(), Real::zero()],
                        [Real::zero(), Real::zero(), Real::one(), r(32)],
                    ]),
                    Matrix4TransformKind::General,
                    Some((0, 1)),
                )
            }
        };
    assert_transform_kind(&matrix, expected);

    let kind = value.detailed_facts().symbolic.kind;
    let mut stages = vec![matrix];
    if let Some((row, column)) = value_entry {
        assert_eq!(
            stages[0].0[row][column].detailed_facts().symbolic.kind,
            kind,
        );
    } else {
        // Identity and signed permutations have no free coefficients. Pair
        // them with a value-bearing translation so every transform class is
        // still exercised with every public Hyperreal representation.
        stages.push(value_translation(value.clone()));
        assert_eq!(stages[1].0[0][3].detailed_facts().symbolic.kind, kind,);
    }

    TransformPlan {
        stages,
        reverses_orientation,
    }
}

/// Compare batch and scalar point images stage by stage, repair winding for
/// a reversing map, and construct a fresh mesh with those indices and positions.
fn transform_mesh(mesh: TriangleMesh, plan: &TransformPlan) -> TriangleMesh {
    let mut positions = mesh.positions.to_vec();
    for matrix in &plan.stages {
        let batch = matrix
            .transform_point3_batch(&positions)
            .expect("bounded transform must produce finite points");
        for (source, transformed) in positions.iter().zip(&batch) {
            assert_eq!(
                matrix
                    .transform_point3(source)
                    .expect("single-point transform must produce a finite point"),
                *transformed,
            );
        }
        positions = batch;
    }
    let mut triangles = mesh.triangles.to_vec();
    if plan.reverses_orientation {
        for triangle in &mut triangles {
            *triangle = Triangle::new(triangle.v0, triangle.v2, triangle.v1);
        }
    }
    TriangleMesh::new(positions, triangles)
}

/// Only undecided predicates can end a symbolic replay without geometry.
/// The transformed compact operands stay in the positive-weight chart.
fn accept_certification_boundary(error: HypermeshError) {
    assert!(
        matches!(
            error,
            HypermeshError::PredicateUndecided { .. } | HypermeshError::UnknownClassification
        ),
        "symbolic-transform Boolean returned a non-certification error: {error:?}",
    );
}

/// Input view and expression shape used for one rational Boolean evaluation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BooleanPath {
    /// Borrow the two buffers of each operand directly for a single root.
    Raw,
    /// Request the same root through views associated with the mesh owners.
    Native,
    /// Evaluate all four operations together on native views and select one row.
    NativeFourRoots,
}

/// Select adjacent entries in the three-path cycle. Reduce the byte before
/// advancing so that byte 255 has the same successor as byte zero.
fn comparison_paths(selector: u8) -> [BooleanPath; 2] {
    let paths = [
        BooleanPath::Raw,
        BooleanPath::Native,
        BooleanPath::NativeFourRoots,
    ];
    let first = usize::from(selector) % paths.len();
    [paths[first], paths[(first + 1) % paths.len()]]
}

/// Check the certified rational result through raw views, native views, or four
/// native program roots. Return the batch and the row for the chosen operation.
fn run_boolean(
    meshes: &[TriangleMesh; 2],
    op: BooleanOp,
    path: BooleanPath,
) -> Result<(BooleanMeshBatch, usize), HypermeshError> {
    let refs = [meshes[0].as_ref(), meshes[1].as_ref()];
    let raw_refs = [
        TriangleMeshRef::new(&meshes[0].positions, &meshes[0].triangles),
        TriangleMeshRef::new(&meshes[1].positions, &meshes[1].triangles),
    ];
    let nodes = [
        BooleanExpression::Operation(BooleanOp::Union),
        BooleanExpression::Operation(BooleanOp::Intersection),
        BooleanExpression::Operation(BooleanOp::Difference),
        BooleanExpression::Operation(BooleanOp::SymmetricDifference),
    ];
    let roots = [0, 1, 2, 3];
    let (views, program, output) = match path {
        BooleanPath::Raw => (raw_refs.as_slice(), BooleanProgram::Operation(op), 0),
        BooleanPath::Native => (refs.as_slice(), BooleanProgram::Operation(op), 0),
        BooleanPath::NativeFourRoots => (
            refs.as_slice(),
            BooleanProgram::Expressions {
                nodes: &nodes,
                roots: &roots,
            },
            match op {
                BooleanOp::Union => 0,
                BooleanOp::Intersection => 1,
                BooleanOp::Difference => 2,
                BooleanOp::SymmetricDifference => 3,
            },
        ),
    };
    let outcome = boolean(&CONTEXT, views, program)?;
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    assert!(
        !outcome
            .value
            .construction_evidence()
            .approximate_512_consumed()
    );
    assert!(outcome.value.results.iter().all(|row| !row.exterior_inside));
    assert_eq!(
        outcome.value.results.len(),
        if path == BooleanPath::NativeFourRoots {
            4
        } else {
            1
        }
    );
    validate_batch(&outcome.value);
    Ok((outcome.value, output))
}

/// Evaluate one native root and check that its local terminal use is recorded
/// on the output. These rebuilt source meshes carry no earlier terminal use.
fn run_symbolic_boolean(meshes: &[TriangleMesh; 2], op: BooleanOp) -> Result<(), HypermeshError> {
    let refs = [meshes[0].as_ref(), meshes[1].as_ref()];
    let outcome = boolean(&CONTEXT, &refs, BooleanProgram::Operation(op))?;
    assert_eq!(
        outcome
            .value
            .construction_evidence()
            .approximate_512_consumed(),
        outcome.certainty == MeshCertainty::Approximate512Consumed,
    );
    validate_batch(&outcome.value);
    Ok(())
}

/// Decode one fixed-width input. Only an applied nonrational coefficient
/// selects the symbolic case. Rational operands exercise two paths.
/// Boundary comparison tolerates subdivision and reindexing. It does
/// not compare source identifiers or prove either path independently.
fn check_transformed_boolean(data: [u8; 48]) {
    let mut bytes = Bytes::new(&data);
    let application = bytes.next() % 4;
    let op = operation(bytes.next());
    let [path, alternate_path] = comparison_paths(bytes.next());
    let values = representative_hyperreal_values();
    let left_value = &values[usize::from(bytes.next() % values.len() as u8)];
    let right_value = &values[usize::from(bytes.next() % values.len() as u8)];
    let left_kind = left_value.detailed_facts().symbolic.kind;
    let right_kind = right_value.detailed_facts().symbolic.kind;
    let plans = [
        transform_plan(bytes.next(), bytes.next(), left_value),
        transform_plan(bytes.next(), bytes.next(), right_value),
    ];
    let mut meshes = [convex_mesh(&mut bytes), convex_mesh(&mut bytes)];
    if application & 1 != 0 {
        meshes[0] = transform_mesh(meshes[0].clone(), &plans[0]);
    }
    if application & 2 != 0 {
        meshes[1] = transform_mesh(meshes[1].clone(), &plans[1]);
    }
    let symbolic_transform = application & 1 != 0 && left_kind != StructuralKind::ExactRational
        || application & 2 != 0 && right_kind != StructuralKind::ExactRational;

    for mesh in &meshes {
        match certify_convex_mesh(&CONTEXT, mesh.as_ref()) {
            Ok(outcome) if !symbolic_transform => {
                assert_eq!(outcome.certainty, MeshCertainty::Certified)
            }
            Ok(_) => {}
            Err(error) if symbolic_transform => {
                accept_certification_boundary(error);
                return;
            }
            Err(error) => panic!("exact transformed convex mesh failed certification: {error:?}"),
        }
    }

    if symbolic_transform {
        if let Err(error) = run_symbolic_boolean(&meshes, op) {
            accept_certification_boundary(error);
        }
        return;
    }

    let result = run_boolean(&meshes, op, path);
    match result {
        Ok((soup, output)) => {
            let alternate = run_boolean(&meshes, op, alternate_path)
                .unwrap_or_else(|error| panic!("alternate exact Boolean API failed: {error:?}"));
            assert!(
                rational_boundary::matches(&soup, output, &alternate.0, alternate.1, false),
                "oriented boundaries differ for {op:?} on {path:?} and {alternate_path:?}"
            );
            assert_eq!(
                signed_volume_numerator(&soup.vertices, &soup.results[output]),
                signed_volume_numerator(&alternate.0.vertices, &alternate.0.results[alternate.1]),
            );
        }
        Err(error) => panic!("exact transformed Boolean failed: {error:?}"),
    }
}

#[cfg(not(test))]
libfuzzer_sys::fuzz_target!(|data: [u8; 48]| check_transformed_boolean(data));

/// Replay the original 48-byte input that previously selected raw
/// views for both Boolean evaluations after the selector wrapped around.
#[test]
fn largest_selector_compares_distinct_boolean_paths() {
    let seed = *include_bytes!("../seeds/boolean_transformations/max_api_selector");
    assert_eq!(seed[2], u8::MAX);
    assert_eq!(
        comparison_paths(seed[2]),
        [BooleanPath::Raw, BooleanPath::Native]
    );
    for selector in u8::MIN..=u8::MAX {
        let [first, next] = comparison_paths(selector);
        assert_ne!(first, next, "selector {selector}");
    }
    check_transformed_boolean(seed);
}

/// A reflected box sheared by sqrt(2) stays inside the finite chart. Its z
/// coordinates range from zero to 1/33, below the second box's lower face.
#[test]
fn disjoint_symbolic_projective_boxes_have_an_empty_intersection() {
    let plan = transform_plan(5, 1, &r(2).sqrt().unwrap());
    let left = transform_mesh(support::box_mesh([0; 3], [1; 3]), &plan);
    let right = support::box_mesh([2; 3], [3; 3]);
    for mesh in [&left, &right] {
        let result = certify_convex_mesh(&CONTEXT, mesh.as_ref()).unwrap();
        assert_eq!(result.certainty, MeshCertainty::Certified);
    }
    let outcome = boolean(
        &CONTEXT,
        &[left.as_ref(), right.as_ref()],
        BooleanProgram::Operation(BooleanOp::Intersection),
    )
    .unwrap();
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    assert_eq!(outcome.value.results.len(), 1);
    let intersection = &outcome.value.results[0];
    assert!(intersection.triangles.is_empty());
    assert!(intersection.sources.is_empty());
    assert!(!intersection.exterior_inside);
    assert!(outcome.value.vertices.is_empty());
    validate_batch(&outcome.value);
}

/// Two unit cubes four units apart have disjoint images under
/// (x,y,z) ↦ (−x + 3y/2, y, z)/(z+32). Moving the source by four in x
/// sends the image coordinate X to X − (1−Z)/8. This shear and translation
/// preserves volume. The containing box keeps each intersection unchanged.
#[test]
fn equal_volume_projective_images_have_distinct_boundaries() {
    let plan = transform_plan(5, 1, &(&r(3) / &r(2)).unwrap());
    let images = [0, 4].map(|x| {
        let cube = support::box_mesh([x, 0, 0], [x + 1, 1, 1]);
        let image = transform_mesh(cube, &plan);
        let operands = [image, support::box_mesh([-1; 3], [1; 3])];
        let (single, i) =
            run_boolean(&operands, BooleanOp::Intersection, BooleanPath::Raw).unwrap();
        let (many, j) = run_boolean(
            &operands,
            BooleanOp::Intersection,
            BooleanPath::NativeFourRoots,
        )
        .unwrap();
        assert!(!single.results[i].triangles.is_empty());
        assert!(rational_boundary::matches(&single, i, &many, j, false));
        single
    });
    let volumes = images
        .each_ref()
        .map(|b| signed_volume_numerator(&b.vertices, &b.results[0]));
    assert_eq!(volumes[0], volumes[1]);
    assert!(!rational_boundary::matches(
        &images[0], 0, &images[1], 0, false
    ));
}

/// Check every family on both signs and all retained scalar fixtures.
/// With z in [−9,9] the generated last row yields positive point weights.
/// A reflection flips the determinant sign regardless of the shear.
#[test]
fn generated_transform_winding_follows_the_authored_determinant() {
    for value in representative_hyperreal_values() {
        for family in 0..6 {
            for control in [0, 1] {
                let plan = transform_plan(family, control, &value);
                let determinant = plan.stages.iter().fold(r(1), |d, m| d * m.determinant());
                let exact = determinant.exact_rational().unwrap();
                assert!(!exact.is_zero());
                assert_eq!(plan.reverses_orientation, exact.is_negative());
                if family == 5 {
                    assert_eq!(determinant, r(if control == 0 { 32 } else { -32 }));
                }
            }
        }
    }
}
