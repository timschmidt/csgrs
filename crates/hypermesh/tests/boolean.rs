//! Public Boolean regressions for exact boundary selection, policy receipts
//! and replay of retained surfaces. Box-cell tests constrain every boundary
//! plane before checking membership in each open unit cell.

#[path = "../fuzz/fuzz_targets/support/planar_edges.rs"]
mod planar_edges;
#[path = "../fuzz/fuzz_targets/support/translated_box_boundary.rs"]
mod translated_box_boundary;

/// Shared exact-zero controls for terminal-policy tests.
#[path = "../src/test_uncertainty.rs"]
mod test_uncertainty;

use std::collections::BTreeMap;
use std::num::NonZeroU32;

use hypermesh::error::BooleanProgramError;
use hypermesh::{
    BooleanExpression, BooleanMeshBatch, BooleanMeshResult, BooleanOp, BooleanProgram,
    HypermeshError, MeshCertainty, MeshContext, Point3, PredicatePolicy, Real, Triangle,
    TriangleMesh,
};

/// Embed a fixture integer as an exact scalar.
fn r(value: i32) -> Real {
    Real::from(value)
}

/// Check the admitted sine-squared plus cosine-squared identity, then use a
/// separate trigonometric zero that the current strict comparison cannot decide.
fn terminally_unresolved_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one())
}

/// Emit two outward triangles per face in the vertex order used by `exact_box`.
fn standard_box_triangles() -> Vec<Triangle> {
    vec![
        Triangle::new(4, 5, 6),
        Triangle::new(4, 6, 7),
        Triangle::new(0, 3, 2),
        Triangle::new(0, 2, 1),
        Triangle::new(1, 2, 6),
        Triangle::new(1, 6, 5),
        Triangle::new(0, 4, 7),
        Triangle::new(0, 7, 3),
        Triangle::new(3, 7, 6),
        Triangle::new(3, 6, 2),
        Triangle::new(0, 1, 5),
        Triangle::new(0, 5, 4),
    ]
}

/// Form an indexed cuboid from exact low and high coordinates. The caller
/// supplies strictly ordered endpoints on every axis.
fn exact_box(min: [Real; 3], max: [Real; 3]) -> TriangleMesh {
    TriangleMesh::new(
        vec![
            Point3::new(min[0].clone(), min[1].clone(), min[2].clone()),
            Point3::new(max[0].clone(), min[1].clone(), min[2].clone()),
            Point3::new(max[0].clone(), max[1].clone(), min[2].clone()),
            Point3::new(min[0].clone(), max[1].clone(), min[2].clone()),
            Point3::new(min[0].clone(), min[1].clone(), max[2].clone()),
            Point3::new(max[0].clone(), min[1].clone(), max[2].clone()),
            Point3::new(max[0].clone(), max[1].clone(), max[2].clone()),
            Point3::new(min[0].clone(), max[1].clone(), max[2].clone()),
        ],
        standard_box_triangles(),
    )
}

/// Construct an exact cuboid from integer corners with positive extents.
fn integer_box(min: [i32; 3], max: [i32; 3]) -> TriangleMesh {
    exact_box(min.map(r), max.map(r))
}

/// Connect six axial tips around an integer center. Radii are positive and
/// all center-plus-or-minus-radius coordinates must fit in i32.
fn integer_octahedron(center: [i32; 3], radius: [i32; 3]) -> TriangleMesh {
    let [x, y, z] = center;
    TriangleMesh::new(
        vec![
            Point3::new(r(x + radius[0]), r(y), r(z)),
            Point3::new(r(x - radius[0]), r(y), r(z)),
            Point3::new(r(x), r(y + radius[1]), r(z)),
            Point3::new(r(x), r(y - radius[1]), r(z)),
            Point3::new(r(x), r(y), r(z + radius[2])),
            Point3::new(r(x), r(y), r(z - radius[2])),
        ],
        vec![
            Triangle::new(0, 2, 4),
            Triangle::new(2, 1, 4),
            Triangle::new(1, 3, 4),
            Triangle::new(3, 0, 4),
            Triangle::new(2, 0, 5),
            Triangle::new(1, 2, 5),
            Triangle::new(3, 1, 5),
            Triangle::new(0, 3, 5),
        ],
    )
}

/// Build the outward faces of the positive axial simplex at the given origin.
/// The three origin-plus-extent coordinates must fit in i32.
fn integer_tetrahedron(origin: [i32; 3], extent: [i32; 3]) -> TriangleMesh {
    let [x, y, z] = origin;
    TriangleMesh::new(
        vec![
            Point3::new(r(x), r(y), r(z)),
            Point3::new(r(x + extent[0]), r(y), r(z)),
            Point3::new(r(x), r(y + extent[1]), r(z)),
            Point3::new(r(x), r(y), r(z + extent[2])),
        ],
        vec![
            Triangle::new(0, 2, 1),
            Triangle::new(0, 1, 3),
            Triangle::new(0, 3, 2),
            Triangle::new(1, 2, 3),
        ],
    )
}

/// Rotate a nonempty triangle table while preserving each face’s vertex cycle.
fn with_rotated_triangle_order(mesh: TriangleMesh, amount: usize) -> TriangleMesh {
    let mut triangles = mesh.triangles.to_vec();
    let count = triangles.len();
    triangles.rotate_left(amount % count);
    TriangleMesh::new(mesh.positions.to_vec(), triangles)
}

/// Advance each oriented triangle cycle by one vertex, preserving its image and winding.
fn with_cycled_triangle_vertices(mesh: TriangleMesh) -> TriangleMesh {
    TriangleMesh::new(
        mesh.positions.to_vec(),
        mesh.triangles
            .iter()
            .map(|triangle| Triangle::new(triangle.v1, triangle.v2, triangle.v0))
            .collect(),
    )
}

/// Copy several shells into one operand, rebasing triangle indices without
/// merging coincident positions or resolving overlaps.
fn combine_meshes(meshes: &[TriangleMesh]) -> TriangleMesh {
    let position_count = meshes.iter().map(|mesh| mesh.positions.len()).sum();
    let triangle_count = meshes.iter().map(|mesh| mesh.triangles.len()).sum();
    let mut positions = Vec::with_capacity(position_count);
    let mut triangles = Vec::with_capacity(triangle_count);
    for mesh in meshes {
        let base = positions.len();
        positions.extend(mesh.positions.iter().cloned());
        triangles.extend(mesh.triangles.iter().map(|triangle| {
            Triangle::new(base + triangle.v0, base + triangle.v1, base + triangle.v2)
        }));
    }
    TriangleMesh::new(positions, triangles)
}

/// Pass native mesh views to the public Boolean entry point in supplied order
/// and return its operation-local certainty or typed error.
fn run(
    context: &MeshContext,
    meshes: &[&TriangleMesh],
    program: BooleanProgram<'_>,
) -> Result<hypermesh::MeshOutcome<BooleanMeshBatch>, HypermeshError> {
    let views = meshes.iter().map(|mesh| mesh.as_ref()).collect::<Vec<_>>();
    hypermesh::boolean(context, &views, program)
}

/// Sum the signed tetrahedral determinants of this result’s oriented triangles.
/// Indices address the shared vertices. A bounded outward boundary yields six times its volume.
fn signed_six_volume(vertices: &[Point3], result: &BooleanMeshResult) -> Real {
    let mut volume = Real::zero();
    for &[a, b, c] in &result.triangles {
        let a = &vertices[a as usize];
        let b = &vertices[b as usize];
        let c = &vertices[c as usize];
        volume += &a.x * &(&b.y * &c.z - &b.z * &c.y)
            + &a.y * &(&b.z * &c.x - &b.x * &c.z)
            + &a.z * &(&b.x * &c.y - &b.y * &c.x);
    }
    volume
}

/// Check compact index bounds, distinct IDs per triangle, paired directed edge
/// counts and source orientation signs. Callers check numerical certainty separately.
fn assert_balanced_boundary_indices(batch: &BooleanMeshBatch, result: &BooleanMeshResult) {
    assert_eq!(result.triangles.len(), result.sources.len());
    let mut directed = BTreeMap::<[u32; 2], [usize; 2]>::new();
    for triangle in &result.triangles {
        assert!(
            triangle
                .iter()
                .all(|&vertex| (vertex as usize) < batch.vertices.len())
        );
        assert!(triangle[0] != triangle[1]);
        assert!(triangle[1] != triangle[2]);
        assert!(triangle[0] != triangle[2]);
        for [start, end] in [
            [triangle[0], triangle[1]],
            [triangle[1], triangle[2]],
            [triangle[2], triangle[0]],
        ] {
            let edge = if start < end {
                [start, end]
            } else {
                [end, start]
            };
            directed.entry(edge).or_default()[usize::from(start > end)] += 1;
        }
    }
    assert!(directed.values().all(|uses| uses[0] == uses[1]));
    assert!(
        result
            .sources
            .iter()
            .all(|source| matches!(source.orientation, -1 | 1))
    );
}

/// Check all four bounded roots for two cubes sharing one unit of volume.
/// Both policies must certify the independent signed-volume expectations.
#[test]
fn overlapping_boxes_materialize_every_operation_under_both_policies() {
    let left = integer_box([0, 0, 0], [2, 2, 2]);
    let right = integer_box([1, 1, 1], [3, 3, 3]);
    let expected = [
        (BooleanOp::Union, 90),
        (BooleanOp::Intersection, 6),
        (BooleanOp::Difference, 42),
        (BooleanOp::SymmetricDifference, 84),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        for (operation, volume) in expected {
            let outcome = run(
                &context,
                &[&left, &right],
                BooleanProgram::Operation(operation),
            )
            .unwrap();
            assert_eq!(outcome.certainty, MeshCertainty::Certified);
            assert_eq!(outcome.value.results.len(), 1);
            let result = &outcome.value.results[0];
            assert!(!result.exterior_inside);
            assert_balanced_boundary_indices(&outcome.value, result);
            assert_eq!(
                signed_six_volume(&outcome.value.vertices, result),
                r(volume)
            );
        }
    }
}

/// Check each built-in root and require every shared vertex to be referenced
/// by at least one triangle across the four output rows.
#[test]
fn four_builtin_results_share_one_compact_vertex_arena() {
    let left = integer_box([0, 0, 0], [2, 2, 2]);
    let right = integer_box([1, 1, 1], [3, 3, 3]);
    let nodes = [
        BooleanExpression::Operation(BooleanOp::Union),
        BooleanExpression::Operation(BooleanOp::Intersection),
        BooleanExpression::Operation(BooleanOp::Difference),
        BooleanExpression::Operation(BooleanOp::SymmetricDifference),
    ];
    let roots = [0, 1, 2, 3];
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let outcome = run(
        &context,
        &[&left, &right],
        BooleanProgram::Expressions {
            nodes: &nodes,
            roots: &roots,
        },
    )
    .unwrap();
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    assert_eq!(outcome.value.results.len(), 4);
    for (result, expected) in outcome.value.results.iter().zip([90, 6, 42, 84]) {
        assert_balanced_boundary_indices(&outcome.value, result);
        assert_eq!(
            signed_six_volume(&outcome.value.vertices, result),
            r(expected)
        );
    }
    let mut globally_used = vec![false; outcome.value.vertices.len()];
    for result in outcome.value.results.iter() {
        for &vertex in result.triangles.iter().flatten() {
            globally_used[vertex as usize] = true;
        }
    }
    assert!(globally_used.into_iter().all(|used| used));
}

/// A cold four-root program must visit the same candidate polygon pairs as
/// one built-in operation on fresh copies of the overlapping cubes.
#[cfg(feature = "dispatch-trace")]
#[test]
fn additional_roots_share_pairwise_intersections() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let nodes = [
        BooleanOp::Union,
        BooleanOp::Intersection,
        BooleanOp::Difference,
        BooleanOp::SymmetricDifference,
    ]
    .map(BooleanExpression::Operation);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let counts = [
            BooleanProgram::Operation(BooleanOp::Union),
            BooleanProgram::Expressions {
                nodes: &nodes,
                roots: &[0, 1, 2, 3],
            },
        ]
        .map(|program| {
            let left = integer_box([0; 3], [2; 3]);
            let right = integer_box([1; 3], [3; 3]);
            reset();
            let outcome = with_recording(|| {
                run(&MeshContext::new(policy), &[&left, &right], program).unwrap()
            });
            assert_eq!(outcome.certainty, MeshCertainty::Certified);
            let trace = take_trace();
            assert_eq!(
                trace.path_count("hypermesh", "boolean", "surface-arranged"),
                1
            );
            trace.path_count("hypermesh", "pairwise-intersection", "bvh-candidate")
        });
        assert_eq!(counts, [132, 132]);
    }
}

/// Resolve both operand differences and the complement of their union.
/// Distinguish equal-volume differences by their oriented boundaries.
/// Check signed volumes and require materialization to name the unbounded root.
#[test]
fn arbitrary_truth_dag_handles_reverse_difference_and_unbounded_complement() {
    let left = integer_box([0, 0, 0], [2, 2, 2]);
    let right = integer_box([1, 1, 1], [3, 3, 3]);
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
    let context = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let outcome = run(
        &context,
        &[&left, &right],
        BooleanProgram::Expressions {
            nodes: &nodes,
            roots: &roots,
        },
    )
    .unwrap();
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    assert_eq!(outcome.value.results.len(), 3);
    let vertices = translated_box_boundary::local_vertices(&outcome.value.vertices, &r(0)).unwrap();
    let a = ([0; 3], [2; 3]);
    let b = ([1; 3], [3; 3]);
    for (row, boxes) in outcome.value.results.iter().zip([[a, b], [b, a]]) {
        assert_balanced_boundary_indices(&outcome.value, row);
        assert!(translated_box_boundary::matches(
            &vertices,
            row,
            BooleanOp::Difference,
            &boxes
        ));
    }
    assert_eq!(
        signed_six_volume(&outcome.value.vertices, &outcome.value.results[0]),
        r(42)
    );
    assert_eq!(
        signed_six_volume(&outcome.value.vertices, &outcome.value.results[1]),
        r(42)
    );
    assert_eq!(
        signed_six_volume(&outcome.value.vertices, &outcome.value.results[2]),
        r(-90)
    );
    assert!(!outcome.value.results[0].exterior_inside);
    assert!(!outcome.value.results[1].exterior_inside);
    assert!(outcome.value.results[2].exterior_inside);
    assert_eq!(
        outcome.value.into_triangle_meshes().unwrap_err(),
        HypermeshError::UnboundedBooleanOutput { output: 2 }
    );
}

/// Exercise strict unary union and four binary operations on contained,
/// disjoint and face-touching boxes, checking signed volumes and edge counts.
#[test]
fn unary_disjoint_containment_and_contact_paths_are_total() {
    let outer = integer_box([0, 0, 0], [4, 4, 4]);
    let inner = integer_box([1, 1, 1], [2, 2, 2]);
    let disjoint = integer_box([6, 0, 0], [7, 1, 1]);
    let touching = integer_box([4, 1, 1], [5, 2, 2]);
    let context = MeshContext::new(PredicatePolicy::STRICT);

    let unary = run(
        &context,
        &[&outer],
        BooleanProgram::Operation(BooleanOp::Union),
    )
    .unwrap();
    assert_eq!(
        signed_six_volume(&unary.value.vertices, &unary.value.results[0]),
        r(384)
    );

    for (right, expected) in [
        (&inner, [384, 6, 378, 378]),
        (&disjoint, [390, 0, 384, 390]),
        (&touching, [390, 0, 384, 390]),
    ] {
        for (operation, volume) in [
            BooleanOp::Union,
            BooleanOp::Intersection,
            BooleanOp::Difference,
            BooleanOp::SymmetricDifference,
        ]
        .into_iter()
        .zip(expected)
        {
            let outcome = run(
                &context,
                &[&outer, right],
                BooleanProgram::Operation(operation),
            )
            .unwrap();
            let result = &outcome.value.results[0];
            assert_balanced_boundary_indices(&outcome.value, result);
            assert_eq!(
                signed_six_volume(&outcome.value.vertices, result),
                r(volume)
            );
        }
    }
}

/// An unrequested instruction is still validated before any root or
/// mesh. Each binary operator checks both references in argument order.
#[test]
fn program_errors_locate_the_first_invalid_reference() {
    use BooleanExpression::{And, False, Not, Operand, Or, True, Xor};
    use BooleanProgramError::{NonEarlierDependency, OperandOutOfBounds, RootOutOfBounds};

    let empty = TriangleMesh::new(Vec::new(), Vec::new());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        let reject = |instruction, reason| {
            let nodes = [True, False, instruction];
            let roots = [0, 0, u32::MAX];
            let err = run(
                &context,
                &[&empty],
                BooleanProgram::Expressions {
                    nodes: &nodes,
                    roots: &roots,
                },
            )
            .unwrap_err();
            assert_eq!(err, HypermeshError::InvalidBooleanProgram { reason });
        };
        reject(
            Operand(u32::MAX),
            OperandOutOfBounds {
                node: 2,
                operand: u32::MAX,
                operand_count: 1,
            },
        );
        reject(
            Not(3),
            NonEarlierDependency {
                node: 2,
                dependency: 3,
            },
        );
        for binary in [And, Or, Xor] {
            reject(
                binary([7, 9]),
                NonEarlierDependency {
                    node: 2,
                    dependency: 7,
                },
            );
            reject(
                binary([1, 2]),
                NonEarlierDependency {
                    node: 2,
                    dependency: 2,
                },
            );
            reject(
                binary([1, 0]),
                RootOutOfBounds {
                    output: 2,
                    root: u32::MAX,
                    node_count: 3,
                },
            );
        }
    }
}

/// Check rejection of absent operands, invalid node or root references, and
/// empty or open meshes. Error priority depends on whether an operand is present.
#[test]
fn public_boolean_rejects_invalid_programs_and_meshes_in_order() {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let valid = integer_box([0, 0, 0], [1, 1, 1]);
    assert_eq!(
        hypermesh::boolean(&context, &[], BooleanProgram::Operation(BooleanOp::Union)).unwrap_err(),
        HypermeshError::EmptyInput
    );
    assert!(matches!(
        run(
            &context,
            &[&valid],
            BooleanProgram::Expressions {
                nodes: &[BooleanExpression::Operand(0)],
                roots: &[],
            },
        ),
        Err(HypermeshError::InvalidBooleanProgram {
            reason: BooleanProgramError::EmptyRoots
        })
    ));
    assert!(matches!(
        run(
            &context,
            &[&valid],
            BooleanProgram::Expressions {
                nodes: &[BooleanExpression::Operand(1)],
                roots: &[0],
            },
        ),
        Err(HypermeshError::InvalidBooleanProgram {
            reason: BooleanProgramError::OperandOutOfBounds {
                node: 0,
                operand: 1,
                operand_count: 1
            }
        })
    ));
    assert!(matches!(
        run(
            &context,
            &[&valid],
            BooleanProgram::Expressions {
                nodes: &[BooleanExpression::Not(0)],
                roots: &[0],
            },
        ),
        Err(HypermeshError::InvalidBooleanProgram {
            reason: BooleanProgramError::NonEarlierDependency {
                node: 0,
                dependency: 0
            }
        })
    ));
    assert!(matches!(
        run(
            &context,
            &[&valid],
            BooleanProgram::Expressions {
                nodes: &[BooleanExpression::Operand(0)],
                roots: &[1],
            },
        ),
        Err(HypermeshError::InvalidBooleanProgram {
            reason: BooleanProgramError::RootOutOfBounds {
                output: 0,
                root: 1,
                node_count: 1
            }
        })
    ));

    let empty = TriangleMesh::new(Vec::new(), Vec::new());
    let invalid = BooleanProgram::Expressions {
        nodes: &[],
        roots: &[0],
    };
    assert_eq!(
        run(&context, &[], invalid).unwrap_err(),
        HypermeshError::EmptyInput,
    );
    assert!(matches!(
        run(&context, &[&empty], invalid),
        Err(HypermeshError::InvalidBooleanProgram {
            reason: BooleanProgramError::RootOutOfBounds {
                output: 0,
                root: 0,
                node_count: 0
            }
        })
    ));
    assert_eq!(
        run(
            &context,
            &[&empty],
            BooleanProgram::Operation(BooleanOp::Union),
        )
        .unwrap_err(),
        HypermeshError::EmptyMesh { mesh_index: 0 }
    );
    let open = TriangleMesh::new(
        vec![
            Point3::new(r(0), r(0), r(0)),
            Point3::new(r(1), r(0), r(0)),
            Point3::new(r(0), r(1), r(0)),
        ],
        vec![Triangle::new(0, 1, 2)],
    );
    assert_eq!(
        run(
            &context,
            &[&open],
            BooleanProgram::Operation(BooleanOp::Union),
        )
        .unwrap_err(),
        HypermeshError::OpenInput {
            mesh_index: 0,
            boundary_edges: 3,
        }
    );
}

/// Join boxes across a symbolically equal face. Strict must decline the
/// required predicate and the 512-bit terminal must report its use.
#[test]
fn boolean_terminal_equality_obeys_strict_and_approximate_512() {
    let left_boundary = Real::e().sin();
    let right_boundary = left_boundary.clone() + terminally_unresolved_zero();
    let left = exact_box(
        [&left_boundary - &Real::one(), Real::zero(), Real::zero()],
        [left_boundary, Real::one(), Real::one()],
    );
    let right = exact_box(
        [right_boundary.clone(), Real::zero(), Real::zero()],
        [&right_boundary + &Real::one(), Real::one(), Real::one()],
    );

    let strict = MeshContext::new(PredicatePolicy::STRICT);
    assert!(matches!(
        run(
            &strict,
            &[&left, &right],
            BooleanProgram::Operation(BooleanOp::Union),
        ),
        Err(HypermeshError::PredicateUndecided { .. })
    ));

    let approximate = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let outcome = run(
        &approximate,
        &[&left, &right],
        BooleanProgram::Operation(BooleanOp::Union),
    )
    .unwrap();
    assert_eq!(outcome.certainty, MeshCertainty::Approximate512Consumed);
    assert_balanced_boundary_indices(&outcome.value, &outcome.value.results[0]);
}

/// Use a near-coincident cut to produce qualified geometry. Replaying the
/// retained mesh and rebuilt rows under strict policy must expose the unresolved
/// decision, and using the retained result under approximate policy must qualify the union.
#[test]
fn approximate_results_do_not_certify_their_structure_for_later_operations() {
    // A slot through a block, with its front face 2^-600 behind the block's
    // face x = 0. The offset is u + 2^-600, where u is an exact zero
    // unresolved by this policy. Strict cannot separate the faces, so it
    // cannot build the difference; APPROXIMATE_512 builds it by consuming
    // its terminal. That result's claim that its triangles meet only in
    // shared vertices or edges rests on the consumed decision. A later strict
    // Boolean must decide the retained result as it decides the same rows
    // rebuilt, and an approximate Boolean that uses the claim must report the
    // consumed terminal.
    let tiny = (0..15).fold(Real::one(), |tiny, _| {
        (tiny / Real::from(1_i64 << 40)).unwrap()
    });
    let offset = &tiny + &terminally_unresolved_zero();
    let block = integer_box([0, 0, 0], [8, 8, 4]);
    let slot = integer_box([0, 2, -1], [5, 6, 5]);
    let slot = TriangleMesh::new(
        slot.positions
            .iter()
            .map(|point| Point3::new(&point.x + &offset, point.y.clone(), point.z.clone()))
            .collect(),
        slot.triangles.to_vec(),
    );
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let approximate = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let difference = BooleanProgram::Operation(BooleanOp::Difference);
    assert!(matches!(
        run(&strict, &[&block, &slot], difference),
        Err(HypermeshError::PredicateUndecided { .. })
    ));
    let outcome = run(&approximate, &[&block, &slot], difference).unwrap();
    assert_eq!(outcome.certainty, MeshCertainty::Approximate512Consumed);
    let slotted = outcome.value.into_triangle_meshes().unwrap().pop().unwrap();
    let rebuilt = TriangleMesh::new(slotted.positions.to_vec(), slotted.triangles.to_vec());
    let far = integer_box([20, 20, 20], [21, 21, 21]);
    let union = BooleanProgram::Operation(BooleanOp::Union);
    for body in [&slotted, &rebuilt] {
        assert!(matches!(
            run(&strict, &[body, &far], union),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
    }
    let outcome = run(&approximate, &[&slotted, &far], union).unwrap();
    assert_eq!(outcome.certainty, MeshCertainty::Approximate512Consumed);
    assert_eq!(
        outcome.value.results[0].triangles.len(),
        slotted.triangles.len() + 12
    );
}

/// Check both operand orders against the signed volume derived by
/// inclusion-exclusion for two overlapping boxes and an octahedron.
#[test]
fn same_operand_coplanar_shell_overlap_is_order_invariant() {
    let first = with_rotated_triangle_order(integer_box([-5, -4, -3], [-3, -1, -1]), 4);
    let second = with_rotated_triangle_order(integer_box([-5, -5, -5], [-3, -2, -1]), 8);
    let overlapping_shells = combine_meshes(&[first, second]);
    let octahedron = integer_octahedron([-2, -1, 0], [3, 3, 4]);
    // Inclusion-exclusion gives 76 - 125/288: the second box/octahedron
    // intersection and the three-way intersection are the same 1/288
    // tetrahedron. `signed_six_volume` is six times geometric volume.
    let expected_signed_six_volume =
        (r(21_763) / r(48)).expect("the exact volume denominator is nonzero");

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        let forward = run(
            &context,
            &[&overlapping_shells, &octahedron],
            BooleanProgram::Operation(BooleanOp::Union),
        )
        .unwrap();
        let reverse = run(
            &context,
            &[&octahedron, &overlapping_shells],
            BooleanProgram::Operation(BooleanOp::Union),
        )
        .unwrap();

        assert_eq!(forward.certainty, MeshCertainty::Certified);
        assert_eq!(reverse.certainty, MeshCertainty::Certified);
        assert_balanced_boundary_indices(&forward.value, &forward.value.results[0]);
        assert_balanced_boundary_indices(&reverse.value, &reverse.value.results[0]);
        assert_eq!(
            signed_six_volume(&forward.value.vertices, &forward.value.results[0]),
            expected_signed_six_volume,
        );
        assert_eq!(
            signed_six_volume(&reverse.value.vertices, &reverse.value.results[0]),
            expected_signed_six_volume,
        );
    }
}

/// Build the 26 overlapping boxes in the original cavity regression, skipping
/// the central box in a three-by-three-by-three placement grid.
fn batch_box_cells() -> Vec<([i32; 3], [i32; 3])> {
    let mut cells = Vec::new();
    for (x, a) in [(0, 2), (1, 3), (3, 2)] {
        for (y, b) in [(0, 2), (1, 3), (3, 2)] {
            for (z, c) in [(0, 2), (1, 3), (3, 2)] {
                if (x, y, z) != (1, 1, 1) {
                    cells.push(([x, y, z], [x + a, y + b, z + c]));
                }
            }
        }
    }
    cells
}

/// Borrow x, y or z for an axis index in 0..3.
fn point_axis(point: &Point3, axis: usize) -> &Real {
    match axis {
        0 => &point.x,
        1 => &point.y,
        2 => &point.z,
        _ => unreachable!(),
    }
}

/// Check the selected union, sibling empty rows, signed volume and exact bounds.
/// All faces must lie in integer grid planes, so the 125 half-integer cell
/// centers determine the occupied open cells within the verified bounds.
/// Return the materialized mesh for further Boolean operations.
fn assert_batch_box_union(
    context: &MeshContext,
    batch: BooleanMeshBatch,
    cells: &[([i32; 3], [i32; 3])],
    volume: i32,
) -> TriangleMesh {
    assert_balanced_boundary_indices(&batch, &batch.results[0]);
    assert_eq!(
        signed_six_volume(&batch.vertices, &batch.results[0]),
        r(6 * volume)
    );
    assert!(
        batch
            .results
            .iter()
            .skip(1)
            .all(|result| result.triangles.is_empty())
    );
    // All boundary faces lie on the integer coordinate planes. Together with
    // closed topology and exact bounds, one witness in every open unit cell
    // determines this regularized set; no triangle count is a semantic oracle.
    for triangle in &batch.results[0].triangles {
        assert!((0..3).any(|axis| (0..=5).any(|value| {
            triangle
                .iter()
                .all(|&vertex| point_axis(&batch.vertices[vertex as usize], axis) == &r(value))
        })));
    }
    let mut meshes = batch.into_triangle_meshes().unwrap();
    let mesh = meshes.remove(0);
    assert_eq!(
        mesh.validate_closed_pwn(context).unwrap().certainty,
        MeshCertainty::Certified
    );
    let bounds = mesh.exact_bounds(context).unwrap();
    assert_eq!(bounds.certainty, MeshCertainty::Certified);
    let bounds = bounds.value.unwrap();
    for axis in 0..3 {
        let min = cells.iter().map(|(min, _)| min[axis]).min().unwrap();
        let max = cells.iter().map(|(_, max)| max[axis]).max().unwrap();
        assert_eq!(point_axis(&bounds.mins, axis), &r(min));
        assert_eq!(point_axis(&bounds.maxs, axis), &r(max));
    }
    let mut occupied = 0;
    for x in 0..5 {
        for y in 0..5 {
            for z in 0..5 {
                let cell = [x, y, z];
                let expected = cells.iter().any(|(min, max)| {
                    (0..3).all(|axis| min[axis] <= cell[axis] && cell[axis] < max[axis])
                });
                occupied += i32::from(expected);
                let [x, y, z] = cell.map(|value| (r(2 * value + 1) / r(2)).unwrap());
                let outcome = mesh.contains_point(context, &Point3::new(x, y, z)).unwrap();
                assert_eq!(outcome.certainty, MeshCertainty::Certified);
                assert_eq!(outcome.value, expected, "unit cell {cell:?}");
            }
        }
    }
    assert_eq!(occupied, volume);
    mesh
}

/// Exercise selected cavity boxes in original, permuted and reversed-winding
/// order as either separate inputs or one concatenated operand. Reuse the
/// original separate-input result for intersection and self-difference.
fn check_batch_box_common_cells(indices: &[usize], volume: i32) {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let all_cells = batch_box_cells();
    let cells = indices
        .iter()
        .map(|&index| all_cells[index])
        .collect::<Vec<_>>();
    let original = cells
        .iter()
        .map(|&(min, max)| {
            let mesh = integer_box(min, max);
            // Retain the original CSGRS cuboid face order used by the full failure.
            let triangles = [2, 3, 0, 1, 10, 11, 8, 9, 6, 7, 4, 5]
                .map(|index| mesh.triangles[index])
                .to_vec();
            TriangleMesh::new(mesh.positions.to_vec(), triangles)
        })
        .collect::<Vec<_>>();
    for variant in 0..3 {
        let mut inputs = original.clone();
        if variant == 1 {
            inputs.reverse();
            inputs = inputs
                .into_iter()
                .enumerate()
                .map(|(index, mesh)| with_rotated_triangle_order(mesh, index + 1))
                .collect();
        } else if variant == 2 {
            inputs = inputs.iter().map(TriangleMesh::reversed_winding).collect();
        }
        for merged in [false, true] {
            let operands = if merged {
                vec![TriangleMesh::try_concatenate(&inputs).unwrap()]
            } else {
                inputs.clone()
            };
            for operand in &operands {
                assert_eq!(
                    operand.validate_closed_pwn(&context).unwrap().certainty,
                    MeshCertainty::Certified
                );
            }
            let nodes = [
                BooleanExpression::Operation(BooleanOp::Union),
                BooleanExpression::Operation(BooleanOp::Intersection),
                BooleanExpression::False,
            ];
            let roots: &[u32] = if merged { &[0, 2] } else { &[0, 1, 2] };
            let references = operands.iter().collect::<Vec<_>>();
            let outcome = run(
                &context,
                &references,
                BooleanProgram::Expressions {
                    nodes: &nodes,
                    roots,
                },
            )
            .unwrap_or_else(|error| {
                panic!("indices={indices:?} variant={variant} merged={merged}: {error:?}")
            });
            assert_eq!(outcome.certainty, MeshCertainty::Certified);
            let result = assert_batch_box_union(&context, outcome.value, &cells, volume);
            if variant == 0 && !merged {
                let enclosing = integer_box([0, 0, 0], [5, 5, 5]);
                let retained = run(
                    &context,
                    &[&result, &enclosing],
                    BooleanProgram::Operation(BooleanOp::Intersection),
                )
                .unwrap();
                assert_eq!(retained.certainty, MeshCertainty::Certified);
                assert_batch_box_union(&context, retained.value, &cells, volume);
                let removed = run(
                    &context,
                    &[&result, &result],
                    BooleanProgram::Operation(BooleanOp::Difference),
                )
                .unwrap();
                assert_eq!(removed.certainty, MeshCertainty::Certified);
                assert!(removed.value.results[0].triangles.is_empty());
            }
        }
    }
}

/// Retain the five-box reproducer with independent volume 46.
#[test]
fn batch_box_common_cells_complete_the_minimized_five_box_union() {
    // Independently, horizontal areas are 14, 16 and 8 over heights 1, 1 and 2.
    check_batch_box_common_cells(&[12, 17, 20, 21, 24], 46);
}

/// Retain the original 26-box union enclosing a unit cavity of missing material.
#[test]
fn batch_box_common_cells_complete_the_original_twenty_six_box_cavity() {
    // [0,5]^3 minus the open unit cavity (2,3)^3, with regularized boundaries.
    check_batch_box_common_cells(&(0..26).collect::<Vec<_>>(), 124);
}

/// A disjoint octahedron intersects neither overlapping box shell, even after
/// subdivision. Both operand orders and policies must certify an empty result.
#[test]
fn subdivided_same_operand_overlap_has_empty_disjoint_intersection() {
    let first = with_rotated_triangle_order(integer_box([-5, -4, -3], [-3, -1, -1]), 4)
        .subdivide_triangles(NonZeroU32::MIN)
        .unwrap();
    let second = with_rotated_triangle_order(integer_box([-5, -4, -3], [-2, 0, -2]), 9);
    let overlapping_shells = combine_meshes(&[first, second]);
    let disjoint_octahedron = integer_octahedron([-2, -1, 0], [1, 1, 1]);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        for operands in [
            [&overlapping_shells, &disjoint_octahedron],
            [&disjoint_octahedron, &overlapping_shells],
        ] {
            let outcome = run(
                &context,
                &operands,
                BooleanProgram::Operation(BooleanOp::Intersection),
            )
            .unwrap();
            assert_eq!(outcome.certainty, MeshCertainty::Certified);
            assert!(outcome.value.results[0].triangles.is_empty());
            assert_eq!(
                signed_six_volume(&outcome.value.vertices, &outcome.value.results[0]),
                Real::zero(),
            );
        }
    }
}

/// Cut a box and tetrahedron that share a corner. Preserve the four expected
/// volumes across shell order, rotated face cycles, operand order and policy.
#[test]
fn corner_coincident_same_operand_shells_have_consistent_surface_cells() {
    let box_shell = integer_box([3, 4, 5], [7, 6, 6]);
    let tetrahedron = integer_tetrahedron([3, 4, 5], [3, 2, 3]);
    let overlapping_shell_orders = [
        combine_meshes(&[
            box_shell.clone(),
            with_rotated_triangle_order(tetrahedron.clone(), 3),
        ]),
        combine_meshes(&[
            with_rotated_triangle_order(tetrahedron.clone(), 1),
            with_rotated_triangle_order(box_shell.clone(), 7),
        ]),
        combine_meshes(&[
            with_cycled_triangle_vertices(with_rotated_triangle_order(box_shell, 5)),
            with_cycled_triangle_vertices(with_rotated_triangle_order(tetrahedron, 2)),
        ]),
    ];
    let cutter = with_rotated_triangle_order(integer_box([2, 3, 4], [4, 6, 8]), 4);
    let exact_fraction = |numerator, denominator| {
        (r(numerator) / r(denominator)).expect("the exact volume denominator is nonzero")
    };

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        for (shell_order, overlapping_shells) in overlapping_shell_orders.iter().enumerate() {
            for (reverse, operands) in [
                (false, [overlapping_shells, &cutter]),
                (true, [&cutter, overlapping_shells]),
            ] {
                for (operation, expected_signed_six_volume) in [
                    (BooleanOp::Union, exact_fraction(542, 3)),
                    (BooleanOp::Intersection, exact_fraction(50, 3)),
                    (
                        BooleanOp::Difference,
                        exact_fraction(if reverse { 382 } else { 110 }, 3),
                    ),
                    (BooleanOp::SymmetricDifference, r(164)),
                ] {
                    let outcome = run(&context, &operands, BooleanProgram::Operation(operation))
                        .unwrap_or_else(|error| {
                            panic!(
                                "{policy:?} shell_order={shell_order} reverse={reverse} \
                                 operation={operation:?} failed: {error:?}"
                            )
                        });
                    assert_eq!(outcome.certainty, MeshCertainty::Certified);
                    assert_balanced_boundary_indices(&outcome.value, &outcome.value.results[0]);
                    assert_eq!(
                        signed_six_volume(&outcome.value.vertices, &outcome.value.results[0]),
                        expected_signed_six_volume,
                    );
                }
            }
        }
    }
}

/// A unit box lies in the adjoining shell of a subdivided stack. Check the
/// zero reverse difference and the other volumes across order and policy changes.
#[test]
fn subdivided_face_coincident_shell_stack_has_consistent_surface_cells() {
    let wide = integer_box([-4, -5, -5], [0, -1, -4])
        .subdivide_triangles(NonZeroU32::MIN)
        .unwrap();
    let adjoining = with_rotated_triangle_order(integer_box([-5, -5, -5], [-4, -2, -4]), 4);
    let stacked_shell_orders = [
        combine_meshes(&[wide.clone(), adjoining.clone()]),
        combine_meshes(&[
            with_cycled_triangle_vertices(adjoining),
            with_cycled_triangle_vertices(with_rotated_triangle_order(wide, 17)),
        ]),
    ];
    let coincident_subset = with_rotated_triangle_order(integer_box([-5, -5, -5], [-4, -4, -4]), 7);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        for (shell_order, stacked_shells) in stacked_shell_orders.iter().enumerate() {
            for (reverse, operands) in [
                (false, [stacked_shells, &coincident_subset]),
                (true, [&coincident_subset, stacked_shells]),
            ] {
                for (operation, expected_signed_six_volume) in [
                    (BooleanOp::Union, r(114)),
                    (BooleanOp::Intersection, r(6)),
                    (BooleanOp::Difference, r(if reverse { 0 } else { 108 })),
                    (BooleanOp::SymmetricDifference, r(108)),
                ] {
                    let outcome = run(&context, &operands, BooleanProgram::Operation(operation))
                        .unwrap_or_else(|error| {
                            panic!(
                                "{policy:?} shell_order={shell_order} reverse={reverse} \
                             operation={operation:?} failed: {error:?}"
                            )
                        });
                    assert_eq!(outcome.certainty, MeshCertainty::Certified);
                    assert_balanced_boundary_indices(&outcome.value, &outcome.value.results[0]);
                    assert_eq!(
                        signed_six_volume(&outcome.value.vertices, &outcome.value.results[0]),
                        expected_signed_six_volume,
                    );
                }
            }
        }
    }
}

/// A square prism `[|x| + |y| <= 8] x [0, 40]` with the triangles of csgrs's
/// `cylinder(8, 40, 4)`, its four samples counterclockwise from `(0, -8)`.
fn square_prism(transform: impl Fn([i32; 3]) -> Point3) -> TriangleMesh {
    let mut positions = vec![transform([0, 0, 0]), transform([0, 0, 40])];
    for z in [0, 40] {
        for [x, y] in [[0, -8], [8, 0], [0, 8], [-8, 0]] {
            positions.push(transform([x, y, z]));
        }
    }
    let mut triangles = Vec::new();
    for index in 0..4 {
        let next = (index + 1) % 4;
        triangles.push(Triangle::new(0, 2 + next, 2 + index));
        triangles.push(Triangle::new(1, 6 + index, 6 + next));
        triangles.push(Triangle::new(2 + index, 2 + next, 6 + next));
        triangles.push(Triangle::new(2 + index, 6 + next, 6 + index));
    }
    TriangleMesh::new(positions, triangles)
}

/// Rotate an exact prism by 1/10000 degree. Strict difference, union and
/// intersection must complete with balanced indices and certified volume orderings.
#[test]
fn construction_incidences_decide_a_near_coincident_rotated_prism() {
    // The prism minus itself rotated by 1/10000 degree about y. A side face of
    // the first meets the rotated top cap's two triangles along one line, and
    // the arrangement puts three points on it: two built on those triangles'
    // planes and one on their shared edge. The cap triangles were decided
    // coplanar, so the points are collinear by construction, but the zero is
    // beyond every proof the scalar layer has. Strict policy used to stop at
    // `surface arrangement point on segment`.
    let angle = (Real::pi() / Real::from(1_800_000)).unwrap();
    let (sine, cosine) = (angle.clone().sin(), angle.cos());
    let prism = square_prism(|[x, y, z]| Point3::new(r(x), r(y), r(z)));
    let rotated = square_prism(|[x, y, z]| {
        Point3::new(
            &cosine * &r(x) + &sine * &r(z),
            r(y),
            &cosine * &r(z) - &sine * &r(x),
        )
    });
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    // Six times the prism's volume, 128 * 40; the rotated prism's is equal.
    let full = r(30720);
    for operation in [
        BooleanOp::Difference,
        BooleanOp::Union,
        BooleanOp::Intersection,
    ] {
        let outcome = run(
            &strict,
            &[&prism, &rotated],
            BooleanProgram::Operation(operation),
        )
        .unwrap_or_else(|error| panic!("{operation:?}: {error:?}"));
        assert_eq!(outcome.certainty, MeshCertainty::Certified, "{operation:?}");
        let result = &outcome.value.results[0];
        assert_balanced_boundary_indices(&outcome.value, result);
        let volume = signed_six_volume(&outcome.value.vertices, result);
        let ordering = |value: &Real| {
            hyperlimit::compare_reals(value, &full, PredicatePolicy::STRICT)
                .value()
                .expect("volume comparison decides")
        };
        let positive = hyperlimit::classify_real_sign(&volume, PredicatePolicy::STRICT)
            .value()
            .expect("volume sign decides");
        assert_eq!(positive, hyperlimit::Sign::Positive, "{operation:?}");
        let expected = match operation {
            BooleanOp::Union => std::cmp::Ordering::Greater,
            _ => std::cmp::Ordering::Less,
        };
        assert_eq!(ordering(&volume), expected, "{operation:?}");
    }
}

/// On 32-bit systems, shared operand slices can describe a soup whose face
/// table exceeds the byte limit or whose aggregate face count exceeds usize.
/// Both errors must reach polygon-soup and Boolean callers before construction.
#[cfg(target_pointer_width = "32")]
#[test]
fn shared_operands_report_unaddressable_polygon_storage() {
    use hypermesh::{ConvexPolygon, TriangleMeshRef, boolean, polygon_soup};

    let tetra = integer_tetrahedron([0; 3], [1; 3]);
    let triangles = tetra.triangles.repeat(1 << 14);
    let view = TriangleMeshRef::new(&tetra.positions, &triangles);
    let ctx = MeshContext::new(PredicatePolicy::STRICT);
    let byte_limit = isize::MAX as usize / std::mem::size_of::<ConvexPolygon>();
    for copies in [
        byte_limit / triangles.len() + 1,
        usize::MAX / triangles.len() + 1,
    ] {
        let views = vec![view; copies];
        let expected = HypermeshError::CapacityOverflow {
            operation: "source polygons",
        };
        assert_eq!(polygon_soup(&ctx, &views).unwrap_err(), expected);
        assert_eq!(
            boolean(&ctx, &views, BooleanProgram::Operation(BooleanOp::Union)).unwrap_err(),
            expected
        );
    }
}

/// Two outward triangles tile a rectangular face exactly when the corners
/// they omit are opposite in its boundary cycle. Check all ordered pairs
/// on every face, including repeated triangles and both valid diagonals.
#[test]
fn box_recognition_requires_complementary_face_triangles() {
    let cube = integer_box([0; 3], [1; 3]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        for face in (0..12).step_by(2) {
            let [a, b, c] = cube.triangles[face].indices();
            let cycle = [a, b, c, cube.triangles[face + 1].v2];
            let omit = |i: usize| {
                Triangle::new(cycle[(i + 1) % 4], cycle[(i + 2) % 4], cycle[(i + 3) % 4])
            };
            for first in 0..4 {
                for second in 0..4 {
                    let mut triangles = cube.triangles.to_vec();
                    triangles[face] = omit(first);
                    triangles[face + 1] = omit(second);
                    let mesh = TriangleMesh::new(cube.positions.to_vec(), triangles);
                    let tiled = (first + 2) % 4 == second;
                    let recognized = mesh.axis_aligned_box_bounds(&context).unwrap();
                    assert_eq!(recognized.certainty, MeshCertainty::Certified);
                    assert_eq!(
                        recognized.value.is_some(),
                        tiled,
                        "face {face}, omissions {first}, {second}"
                    );
                    let validated = mesh.validate_closed_pwn(&context);
                    if tiled {
                        assert_eq!(validated.unwrap().certainty, MeshCertainty::Certified);
                    } else {
                        assert!(
                            matches!(
                                validated,
                                Err(HypermeshError::OpenInput { mesh_index: 0, .. })
                            ),
                            "{validated:?}"
                        );
                    }
                }
            }
        }
    }
}
