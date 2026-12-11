//! Public Minkowski and convexity contracts for bounded tetrahedral solids.
use hypermesh::{
    HypermeshError, MeshCertainty, MeshContext, MinkowskiOptions, Point3, PredicatePolicy, Real,
    Triangle, TriangleMesh, minkowski_hull, minkowski_sum, minkowski_sum_with_options,
};

/// Lift a signed fixture coordinate exactly.
fn r(n: i32) -> Real {
    n.into()
}
/// Build a Cartesian point for the tetrahedron or its independent membership probes.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}
/// Return an outward tetrahedron bounded by the coordinate planes and x + y + z = 2.
fn tetrahedron() -> TriangleMesh {
    TriangleMesh::new(
        vec![p(0, 0, 0), p(2, 0, 0), p(0, 2, 0), p(0, 0, 2)],
        vec![
            Triangle::new(0, 2, 1),
            Triangle::new(0, 1, 3),
            Triangle::new(0, 3, 2),
            Triangle::new(1, 2, 3),
        ],
    )
}
/// Check the signed sum of triangle determinants against six times the expected filled volume.
fn volume(mesh: &TriangleMesh, six_expected: i32) {
    let six = mesh.triangles.iter().fold(r(0), |s, t| {
        let [a, b, c] = t.indices().map(|i| mesh.positions[i].to_vector());
        s + a.dot(&b.cross(&c))
    });
    assert_eq!(
        six.exact_rational_normal_form(),
        r(six_expected).exact_rational_normal_form()
    );
}

#[test]
/// Exercise canonical emptiness, invalid geometry, unused positions, point budgets and both predicate policies.
fn native_entry_points_certify_sums_and_reject_invalid_sources() {
    let tetra = tetrahedron();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        // 2T is a tetrahedron of intercept four: volume 4³/6.
        let sum = minkowski_sum(&context, &tetra, &tetra).unwrap();
        assert_eq!(sum.certainty, MeshCertainty::Certified);
        volume(&sum.value, 64);
        sum.value.validate_closed_pwn(&context).unwrap();
        let inverted = minkowski_sum(&context, &tetra.reversed_winding(), &tetra).unwrap();
        volume(&inverted.value, 64);
        let mut unused = tetra.positions.to_vec();
        unused.push(p(50, 50, 50));
        let unused = TriangleMesh::new(unused, tetra.triangles.to_vec());
        volume(&minkowski_sum(&context, &unused, &tetra).unwrap().value, 64);
        let empty = TriangleMesh::new(vec![], vec![]);
        let invalid = TriangleMesh::new(vec![], vec![Triangle::new(0, 1, 2)]);
        assert!(matches!(
            minkowski_sum(&context, &empty, &invalid),
            Err(HypermeshError::VertexIndexOutOfBounds { .. })
        ));
        assert!(matches!(
            minkowski_sum_with_options(
                &context,
                &tetra,
                &tetra,
                &MinkowskiOptions {
                    max_pair_points: 15,
                    ..Default::default()
                }
            ),
            Err(HypermeshError::ResourceLimitExceeded { required: 16, .. })
        ));
        volume(
            &minkowski_hull(&context, &tetra.positions, &tetra.positions)
                .unwrap()
                .value,
            64,
        );
    }
}

#[test]
/// Regularization removes cancelling opposite shells and flat double-sided boundaries.
fn closed_zero_winding_and_lower_dimensional_boundaries_regularize_to_empty() {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let tetra = tetrahedron();
    let cancelled =
        TriangleMesh::try_concatenate(&[tetra.clone(), tetra.reversed_winding()]).unwrap();
    let flat = TriangleMesh::new(
        vec![p(0, 0, 0), p(2, 0, 0), p(0, 2, 0)],
        vec![Triangle::new(0, 1, 2), Triangle::new(0, 2, 1)],
    );
    for source in [cancelled, flat] {
        source.validate_closed_pwn(&context).unwrap();
        let sum = minkowski_sum(&context, &source, &tetra).unwrap();
        assert_eq!(sum.certainty, MeshCertainty::Certified);
        assert!(sum.value.positions.is_empty() && sum.value.triangles.is_empty());
    }
}

/// Each bounded Boolean root has its own convex surface within the shared position allocation.
#[test]
fn convex_certification_of_independent_boolean_roots_uses_each_surface() {
    use hypermesh::{
        BooleanExpression, BooleanProgram, TriangleMeshRef, boolean, certify_convex_mesh,
    };

    let left = tetrahedron();
    let right = TriangleMesh::new(
        left.positions
            .iter()
            .map(|p| Point3::new(&p.x + r(5), p.y.clone(), p.z.clone()))
            .collect(),
        left.triangles.to_vec(),
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        let batch = boolean(
            &context,
            &[left.as_ref(), right.as_ref()],
            BooleanProgram::Expressions {
                nodes: &[BooleanExpression::Operand(0), BooleanExpression::Operand(1)],
                roots: &[0, 1],
            },
        )
        .unwrap();
        let rows = batch.value.into_triangle_meshes().unwrap();
        assert_eq!(rows.len(), 2);
        assert!(std::sync::Arc::ptr_eq(
            &rows[0].positions,
            &rows[1].positions
        ));
        for (index, row) in rows.iter().enumerate() {
            assert_eq!(row.positions.len(), 8);
            assert_eq!(row.triangles.len(), 4);
            for view in [
                row.as_ref(),
                TriangleMeshRef::new(&row.positions, &row.triangles),
            ] {
                assert_eq!(
                    certify_convex_mesh(&context, view).unwrap().certainty,
                    MeshCertainty::Certified
                );
            }
            let sum = minkowski_sum(&context, row, &left).unwrap().value;
            volume(&sum, 64);
            for (expected_root, probe) in [p(1, 1, 1), p(6, 1, 1)].iter().enumerate() {
                assert_eq!(
                    sum.contains_point(&context, probe).unwrap().value,
                    expected_root == index
                );
            }
        }
        let separated = TriangleMesh::try_concatenate(&[left.clone(), right.clone()]).unwrap();
        assert_eq!(
            certify_convex_mesh(&context, separated.as_ref()).unwrap_err(),
            HypermeshError::NonConvexInput
        );
    }
}

/// Report the original operand index even when the other operand is empty.
#[test]
fn invalid_sum_boundaries_identify_the_failing_operand() {
    let tetra = tetrahedron();
    let empty = TriangleMesh::new(Vec::new(), Vec::new());
    let open = TriangleMesh::new(tetra.positions.to_vec(), vec![Triangle::new(0, 1, 2)]);
    let degenerate = TriangleMesh::new(tetra.positions.to_vec(), vec![Triangle::new(1, 1, 0)]);
    let mut flipped = tetra.triangles.to_vec();
    flipped[0] = Triangle::new(0, 1, 2);
    let unbalanced = TriangleMesh::new(tetra.positions.to_vec(), flipped);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        for mesh_index in [0, 1] {
            for (mesh, expected) in [
                (
                    &open,
                    HypermeshError::OpenInput {
                        mesh_index,
                        boundary_edges: 3,
                    },
                ),
                (
                    &degenerate,
                    HypermeshError::DegenerateTriangle {
                        mesh_index,
                        triangle_index: 0,
                    },
                ),
                (
                    &unbalanced,
                    HypermeshError::NonPwnInput {
                        mesh_index,
                        unbalanced_edges: 3,
                    },
                ),
            ] {
                let (left, right) = if mesh_index == 0 {
                    (mesh, &empty)
                } else {
                    (&empty, mesh)
                };
                assert_eq!(minkowski_sum(&context, left, right).unwrap_err(), expected);
            }
        }
    }
}

/// On wasm32 a modest pair of point buffers can have an addressable pair
/// count whose Point3 array exceeds Vec's signed byte limit.
#[cfg(target_pointer_width = "32")]
#[test]
fn addressable_pair_count_can_still_exceed_the_vertex_buffer_byte_limit() {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let side = 1 + ((isize::MAX as usize) / size_of::<Point3>()).isqrt();
    let points = vec![Point3::origin(); side];
    assert!(side.checked_mul(side).is_some());
    assert_eq!(
        minkowski_hull(&context, &points, &points).unwrap_err(),
        HypermeshError::CapacityOverflow {
            operation: "Minkowski vertex sums"
        }
    );
}
