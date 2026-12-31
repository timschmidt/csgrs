//! Compare strict decisions and terminal receipts at native mesh entry points.
//! The fixtures cover plane signs, bounds, contacts, transforms and edit failures.

#[path = "../src/test_uncertainty.rs"]
mod test_uncertainty;

use std::num::NonZeroU32;

use hyperlattice::Matrix4;
use hypermesh::{
    Aabb, Classification, HypermeshError, MeshCertainty, MeshContext, PairwiseIntersection, Plane,
    Point3, PredicatePolicy, Real, Triangle, TriangleMesh, classify_point, convex_triangle,
    intersect_polygons,
};

/// Require an exact decision for every consumed predicate.
const STRICT: MeshContext = MeshContext::new(PredicatePolicy::STRICT);
/// Allow the 512-bit terminal and inspect its use in the returned receipt.
const APPROXIMATE: MeshContext = MeshContext::new(PredicatePolicy::APPROXIMATE_512);

/// Return equal scalar values whose difference has no admitted strict zero proof.
fn terminal_equality() -> (Real, Real) {
    let left = Real::e().sin();
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let unresolved_zero =
        test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
    let right = left.clone() + unresolved_zero;
    (left, right)
}

#[test]
/// The unresolved affine sign yields On only with a qualified receipt.
fn point_classification_reports_terminal_policy_consumption() {
    let (left, right) = terminal_equality();
    let plane = Plane::axis_aligned(0, left);
    let point = Point3::new(right, Real::zero(), Real::zero());

    let error = classify_point(&STRICT, &point, &plane).unwrap_err();
    assert!(matches!(error, HypermeshError::PredicateUndecided { .. }));
    assert_eq!(
        std::error::Error::source(&error).unwrap().downcast_ref(),
        Some(&hyperlimit::PredicateRefinement {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        })
    );

    let outcome = classify_point(&APPROXIMATE, &point, &plane).unwrap();
    assert_eq!(outcome.value, Classification::On);
    assert_eq!(outcome.certainty, MeshCertainty::Approximate512Consumed);
}

/// Distinct position rows on two reversed faces need the terminal comparison
/// to establish their shared first corner. Rejection carries that receipt.
#[test]
fn geometric_duplicate_faces_keep_their_equality_receipt() {
    let (left, right) = terminal_equality();
    let mesh = TriangleMesh::new(
        vec![
            Point3::new(left, 0.into(), 0.into()),
            Point3::new(0.into(), 1.into(), 0.into()),
            Point3::new(0.into(), 0.into(), 1.into()),
            Point3::new(right, 0.into(), 0.into()),
        ],
        vec![Triangle::new(0, 1, 2), Triangle::new(2, 1, 3)],
    );
    for query in [
        TriangleMesh::has_unique_nondegenerate_triangles,
        TriangleMesh::has_paired_geometric_edges,
    ] {
        assert!(matches!(
            query(&mesh, &STRICT),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        let result = query(&mesh, &APPROXIMATE).unwrap();
        assert!(!result.value);
        assert_eq!(result.certainty, MeshCertainty::Approximate512Consumed);
        assert!(matches!(
            query(&mesh, &STRICT),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
    }
}

#[test]
/// Membership preserves the terminal comparison at the closed lower endpoint.
fn multi_comparison_geometry_aggregates_terminal_certainty() {
    let (left, right) = terminal_equality();
    let bounds = Aabb::new(
        Point3::new(left.clone(), Real::zero(), Real::zero()),
        Point3::new(&left + &Real::one(), Real::one(), Real::one()),
    );
    let point = Point3::new(right, Real::one(), Real::one());

    assert!(matches!(
        bounds.contains_point(&STRICT, &point),
        Err(HypermeshError::PredicateUndecided { .. })
    ));

    let outcome = bounds.contains_point(&APPROXIMATE, &point).unwrap();
    assert!(outcome.value);
    assert_eq!(outcome.certainty, MeshCertainty::Approximate512Consumed);
}

#[test]
/// Two triangles meet at one unresolved-equality point under the terminal policy.
fn pairwise_contact_classification_obeys_terminal_equality_policy() {
    let (left, right) = terminal_equality();
    let zero = Real::zero();
    let host_contact = &left + &Real::from(2);
    let other_contact = &right + &Real::from(2);
    let host = convex_triangle(
        &APPROXIMATE,
        &Point3::new(left.clone(), zero.clone(), zero.clone()),
        &Point3::new(host_contact, zero.clone(), zero.clone()),
        &Point3::new(left, Real::from(2), zero.clone()),
        0,
        0,
    )
    .unwrap()
    .into_value();
    let other = convex_triangle(
        &APPROXIMATE,
        &Point3::new(other_contact.clone(), zero.clone(), zero.clone()),
        &Point3::new(&other_contact + &Real::one(), Real::from(-1), zero.clone()),
        &Point3::new(&other_contact + &Real::one(), zero.clone(), zero),
        1,
        0,
    )
    .unwrap()
    .into_value();

    assert!(matches!(
        intersect_polygons(&STRICT, &host, &other, 1),
        Err(HypermeshError::PredicateUndecided { .. })
    ));

    let outcome = intersect_polygons(&APPROXIMATE, &host, &other, 1).unwrap();
    assert!(matches!(
        outcome.value,
        PairwiseIntersection::CoplanarPoint(_)
    ));
    assert_eq!(outcome.certainty, MeshCertainty::Approximate512Consumed);
}

#[test]
/// An integer point on an axial plane has a certified zero under both policies.
fn exact_rational_work_stays_certified_under_both_policies() {
    let plane = Plane::axis_aligned(0, Real::from(2));
    let point = Point3::new(Real::from(2), Real::from(3), Real::from(5));

    for context in [STRICT, APPROXIMATE] {
        let outcome = classify_point(&context, &point, &plane).unwrap();
        assert_eq!(outcome.value, Classification::On);
        assert_eq!(outcome.certainty, MeshCertainty::Certified);
    }
}

#[test]
/// Position extrema on an unreferenced vertex pair consume their ordering decision.
fn native_bounds_do_not_bypass_the_selected_policy() {
    let (left, right) = terminal_equality();
    let mesh = TriangleMesh::new(
        vec![
            Point3::new(left, Real::zero(), Real::zero()),
            Point3::new(right, Real::one(), Real::one()),
        ],
        Vec::new(),
    );

    assert!(matches!(
        mesh.exact_bounds(&STRICT),
        Err(HypermeshError::PredicateUndecided { .. })
    ));

    let outcome = mesh.exact_bounds(&APPROXIMATE).unwrap();
    assert!(outcome.value.is_some());
    assert_eq!(outcome.certainty, MeshCertainty::Approximate512Consumed);
}

#[test]
/// Neither a strict refusal nor a terminal zero proves the plane degenerate.
fn reflection_normal_domain_obeys_the_selected_policy() {
    let (left, right) = terminal_equality();
    let plane = Plane::from_coefficients(left - right, Real::zero(), Real::zero(), Real::zero());

    assert!(matches!(
        plane.reflection_matrix(&STRICT),
        Err(HypermeshError::PredicateUndecided {
            predicate: "plane normal nonzero",
            refinement: Some(hyperlimit::PredicateRefinement {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided,
            })
        })
    ));
    assert_eq!(
        plane.reflection_matrix(&APPROXIMATE),
        Err(HypermeshError::PredicateUndecided {
            predicate: "plane normal nonzero",
            refinement: None,
        })
    );
}

#[test]
/// The sign of the homogeneous output weight controls rejection before affine conversion.
fn projective_transform_finiteness_obeys_the_selected_policy() {
    let (left, right) = terminal_equality();
    let delta = left - right;
    let zero = Real::zero();
    let matrix = Matrix4::from_row_major([
        Real::one(),
        zero.clone(),
        zero.clone(),
        zero.clone(),
        zero.clone(),
        Real::one(),
        zero.clone(),
        zero.clone(),
        zero.clone(),
        zero.clone(),
        Real::one(),
        zero.clone(),
        zero.clone(),
        zero.clone(),
        zero,
        delta,
    ]);
    let mesh = TriangleMesh::new(vec![Point3::origin()], Vec::new());

    assert!(matches!(
        mesh.try_transformed(&STRICT, &matrix),
        Err(HypermeshError::PredicateUndecided { .. })
    ));
    assert_eq!(
        mesh.try_transformed(&APPROXIMATE, &matrix),
        Err(HypermeshError::PredicateUndecided {
            predicate: "nonzero homogeneous weight",
            refinement: None
        })
    );
}

#[test]
/// Each topology or edit entry point retains the index and size of a malformed triangle.
fn native_edit_operations_reject_invalid_indices() {
    let mesh = TriangleMesh::new(vec![Point3::origin()], vec![Triangle::new(0, 1, 0)]);
    let expected = HypermeshError::VertexIndexOutOfBounds {
        index: 1,
        vertex_count: 1,
    };

    assert_eq!(mesh.adjacency().unwrap_err(), expected);
    assert_eq!(mesh.connectivity_counts().unwrap_err(), expected);
    assert_eq!(
        mesh.subdivide_triangles(NonZeroU32::MIN).unwrap_err(),
        expected
    );
    assert_eq!(
        mesh.laplacian_smooth(&Real::one(), 1).unwrap_err(),
        expected
    );
    assert_eq!(
        mesh.taubin_smooth(&Real::one(), &-Real::one(), 1)
            .unwrap_err(),
        expected
    );
    assert_eq!(
        mesh.dihedral_angle(&STRICT, Triangle::new(0, 1, 0), Triangle::new(0, 0, 0))
            .unwrap_err(),
        expected
    );
}

#[test]
/// An earlier triangle's three new midpoints cannot make a missing source
/// vertex valid. The reported count belongs to the original position table.
fn subdivision_rejects_indices_that_would_alias_generated_midpoints() {
    let points = vec![
        Point3::origin(),
        Point3::new(2.into(), 0.into(), 0.into()),
        Point3::new(0.into(), 2.into(), 0.into()),
    ];
    let valid = Triangle::new(0, 1, 2);
    for index in 3..=6 {
        let invalid = Triangle::new(0, 2, index);
        for faces in [[valid, invalid], [invalid, valid]] {
            let mesh = TriangleMesh::new(points.clone(), faces.to_vec());
            let result = mesh.subdivide_triangles(NonZeroU32::MIN);
            assert_eq!(
                result.err(),
                Some(HypermeshError::VertexIndexOutOfBounds {
                    index,
                    vertex_count: 3
                })
            );
        }
    }
}

#[test]
/// A triangle with a mathematically zero normal cannot supply a dihedral angle.
fn dihedral_normal_domain_obeys_the_selected_policy() {
    let (left, right) = terminal_equality();
    let mesh = TriangleMesh::new(
        vec![
            Point3::origin(),
            Point3::new(left - right, Real::zero(), Real::zero()),
            Point3::new(Real::zero(), Real::one(), Real::zero()),
        ],
        vec![Triangle::new(0, 1, 2)],
    );
    let triangle = mesh.triangles[0];

    assert!(matches!(
        mesh.dihedral_angle(&STRICT, triangle, triangle),
        Err(HypermeshError::PredicateUndecided { .. })
    ));
    assert_eq!(
        mesh.dihedral_angle(&APPROXIMATE, triangle, triangle),
        Err(HypermeshError::PredicateUndecided {
            predicate: "dihedral normal nonzero",
            refinement: None,
        })
    );
}

/// A certified zero normal is invalid even when a terminal is allowed.
#[test]
fn certified_normal_zero_proves_degeneracy() {
    let plane = Plane::from_coefficients(Real::zero(), Real::zero(), Real::zero(), Real::one());
    let mesh = TriangleMesh::new(vec![Point3::origin()], Vec::new());
    let triangle = Triangle::new(0, 0, 0);
    for context in [&STRICT, &APPROXIMATE] {
        assert_eq!(
            plane.reflection_matrix(context),
            Err(HypermeshError::DegeneratePointSet)
        );
        assert_eq!(
            mesh.dihedral_angle(context, triangle, triangle),
            Err(HypermeshError::DegeneratePointSet)
        );
    }
}

/// Closed and relative-interior membership use the affine point represented
/// by every nonzero scale. The raw homogeneous plane form retains its own sign.
#[test]
fn polygon_membership_is_invariant_under_nonzero_homogeneous_scale() {
    use hyperlattice::HomogeneousPoint3;
    use hypermesh::classify_homogeneous_plane_form;
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    for context in [STRICT, APPROXIMATE] {
        let triangle = convex_triangle(&context, &p(0, 0), &p(4, 0), &p(0, 4), 0, 0)
            .unwrap()
            .value;
        for polygon in [&triangle, &triangle.inverted()] {
            for (xyz, closed, interior) in [
                ([1, 1, 0], true, true),
                ([2, 0, 0], true, false),
                ([0, 0, 0], true, false),
                ([4, 4, 0], false, false),
                ([1, 1, 1], false, false),
            ] {
                for scale in [
                    Real::from(2),
                    Real::from(-3),
                    -Real::from(2).sqrt().unwrap(),
                ] {
                    let [x, y, z] = xyz.map(|n| &scale * Real::from(n));
                    let point = HomogeneousPoint3::new(x, y, z, scale);
                    let boundary = polygon.contains_point(&context, &point).unwrap();
                    let strict = polygon.contains_point_strictly(&context, &point).unwrap();
                    assert_eq!((boundary.value, strict.value), (closed, interior));
                    assert_eq!(
                        (boundary.certainty, strict.certainty),
                        (MeshCertainty::Certified, MeshCertainty::Certified)
                    );
                }
            }
        }
        let plane = Plane::axis_aligned(0, Real::zero());
        for (weight, expected) in [
            (1, Classification::Positive),
            (-1, Classification::Negative),
        ] {
            let point =
                HomogeneousPoint3::new(weight.into(), weight.into(), 0.into(), weight.into());
            let form = classify_homogeneous_plane_form(&context, &point, &plane).unwrap();
            assert_eq!(form.value, expected);
            assert_eq!(form.certainty, MeshCertainty::Certified);
        }
    }
}

/// Check weight validity before empty or off-plane shortcuts, preserve typed
/// refusal on an unresolved weight and retry on a finite representative.
#[test]
fn empty_and_invalid_projective_polygon_queries_remain_distinct() {
    use hyperlattice::HomogeneousPoint3;
    use hypermesh::ConvexPolygon;
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let triangle = convex_triangle(&STRICT, &p(0, 0), &p(4, 0), &p(0, 4), 0, 0)
        .unwrap()
        .value;
    let clipped =
        hypermesh::clip::clip_polygon(&STRICT, &triangle, &Plane::axis_aligned(0, 10.into()))
            .unwrap();
    let empty = ConvexPolygon::empty();
    for polygon in [&empty, &clipped.value.right, &triangle] {
        for query in [
            ConvexPolygon::contains_point,
            ConvexPolygon::contains_point_strictly,
        ] {
            for context in [STRICT, APPROXIMATE] {
                for z in [0, 1] {
                    let point = HomogeneousPoint3::new(0.into(), 0.into(), z.into(), 0.into());
                    assert_eq!(
                        query(polygon, &context, &point),
                        Err(if z == 0 {
                            HypermeshError::InvalidHomogeneousPoint
                        } else {
                            HypermeshError::PointAtInfinity
                        })
                    );
                }
            }
            let (a, b) = terminal_equality();
            let invalid = HomogeneousPoint3::new(0.into(), 0.into(), 1.into(), a - b);
            assert!(matches!(
                query(polygon, &STRICT, &invalid),
                Err(HypermeshError::PredicateUndecided { .. })
            ));
            assert_eq!(
                query(polygon, &APPROXIMATE, &invalid),
                Err(HypermeshError::PredicateUndecided {
                    predicate: "nonzero homogeneous weight",
                    refinement: None
                })
            );
            let finite = HomogeneousPoint3::new(1.into(), 1.into(), 0.into(), 1.into());
            assert_eq!(
                query(polygon, &STRICT, &finite).unwrap().value,
                polygon.vertex_count() != 0
            );
        }
    }
}

/// An unresolved boundary sign qualifies closed inclusion and strict exclusion
/// for both signs of a finite weight.
#[test]
fn symbolic_boundary_preserves_membership_certainty_under_rescaling() {
    use hyperlattice::HomogeneousPoint3;
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let triangle = convex_triangle(&STRICT, &p(0, 0), &p(4, 0), &p(0, 4), 0, 0)
        .unwrap()
        .value;
    let zero = test_uncertainty::terminal_zero(Real::zero());
    for weight in [Real::one(), -Real::one()] {
        let point = HomogeneousPoint3::new(&weight * &zero, weight.clone(), Real::zero(), weight);
        for (query, expected) in [
            hypermesh::ConvexPolygon::contains_point,
            hypermesh::ConvexPolygon::contains_point_strictly,
        ]
        .into_iter()
        .zip([true, false])
        {
            assert!(matches!(
                query(&triangle, &STRICT, &point),
                Err(HypermeshError::PredicateUndecided { .. })
            ));
            let outcome = query(&triangle, &APPROXIMATE, &point).unwrap();
            assert_eq!(outcome.value, expected);
            assert_eq!(outcome.certainty, MeshCertainty::Approximate512Consumed);
        }
    }
}

/// Stored rational weights need no extra sign predicate. Both signs still
/// classify the support and all three edges of this interior query.
#[cfg(feature = "dispatch-trace")]
#[test]
fn signed_rational_membership_dispatch() {
    use hyperlattice::HomogeneousPoint3;
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    for context in [STRICT, APPROXIMATE] {
        let triangle = convex_triangle(&context, &p(0, 0), &p(4, 0), &p(0, 4), 0, 0)
            .unwrap()
            .value;
        for weight in [1, -1, 2, -2] {
            let point =
                HomogeneousPoint3::new(weight.into(), weight.into(), 0.into(), weight.into());
            reset();
            let outcome = with_recording(|| triangle.contains_point(&context, &point)).unwrap();
            assert!(outcome.value);
            assert_eq!(outcome.certainty, MeshCertainty::Certified);
            let trace = take_trace();
            assert_eq!(
                trace.path_count("hypermesh", "classify-point", "projective-exact-rational"),
                4
            );
            assert_eq!(
                trace.path_count("hypermesh", "classify-real", "exact-rational"),
                0
            );
            assert_eq!(
                trace.path_count("hypermesh", "classify-real", "hyperlimit"),
                0
            );
        }
    }
}

/// Adding 2^-1536 to an opaque trigonometric zero gives a finite nonzero
/// weight even when its terminal enclosure straddles zero.
#[test]
fn unresolved_finite_weight_is_not_certified_infinity() {
    let hidden = test_uncertainty::terminal_zero(Real::zero());
    let tiny = Real::from(2).powi_i64(-1536).unwrap();
    let weight = hidden + &tiny;
    let mut matrix = Matrix4::identity();
    matrix.0[3][3] = weight.clone();
    let mesh = TriangleMesh::new(vec![Point3::new(1.into(), 0.into(), 0.into())], vec![]);
    let point = hyperlattice::HomogeneousPoint3::new(1.into(), 0.into(), 0.into(), weight);
    let polygon = hypermesh::ConvexPolygon::empty();
    for context in [STRICT, APPROXIMATE, STRICT] {
        assert!(matches!(
            mesh.try_transformed(&context, &matrix),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        assert!(matches!(
            polygon.contains_point(&context, &point),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
    }
    matrix.0[3][3] = tiny;
    let expected = Real::from(2).powi_i64(1536).unwrap();
    for context in [STRICT, APPROXIMATE] {
        let recovered = mesh.try_transformed(&context, &matrix).unwrap();
        assert_eq!(recovered.certainty, MeshCertainty::Certified);
        assert_eq!(
            recovered.value.positions[0],
            Point3::new(expected.clone(), 0.into(), 0.into())
        );
    }
}

/// A zero homogeneous tuple represents no projective point. If the only
/// possibly nonzero numerator is unresolved, neither infinity nor a null
/// tuple is established. A later nonzero numerator is sufficient on its own.
#[test]
fn zero_weight_requires_a_nonzero_homogeneous_direction() {
    use hyperlattice::HomogeneousPoint3;
    let hidden = test_uncertainty::terminal_zero(Real::zero());
    for context in [STRICT, APPROXIMATE] {
        let query = |x, y, z| {
            hypermesh::ConvexPolygon::empty()
                .contains_point(&context, &HomogeneousPoint3::new(x, y, z, 0.into()))
        };
        assert!(matches!(
            query(hidden.clone(), 0.into(), 0.into()),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        assert_eq!(
            query(hidden.clone(), 0.into(), 1.into()),
            Err(HypermeshError::PointAtInfinity)
        );
    }
}

/// A small positive separation in a monotone interval gives a nonzero
/// normal even though a structural zero test alone cannot establish it.
#[test]
fn dihedral_certified_normal_reaches_angle_construction() {
    let step = Real::from(2).powi_i64(-60).unwrap();
    let length = (Real::one() + step).sin() - Real::one().sin();
    let triangle = Triangle::new(0, 1, 2);
    let mesh = TriangleMesh::new(
        vec![
            Point3::origin(),
            Point3::new(length, Real::zero(), Real::zero()),
            Point3::new(Real::zero(), Real::one(), Real::zero()),
            Point3::new(Real::zero(), Real::zero(), Real::one()),
        ],
        vec![triangle],
    );
    for context in [&STRICT, &APPROXIMATE] {
        let angle = mesh
            .dihedral_angle(context, triangle, Triangle::new(0, 2, 3))
            .unwrap();
        assert_eq!(angle.certainty, MeshCertainty::Certified);
        assert_eq!(angle.value, Real::zero().acos().unwrap());
        for (other, expected) in [
            (triangle, Real::zero()),
            (Triangle::new(0, 2, 1), Real::pi()),
        ] {
            let measured = mesh.dihedral_angle(context, triangle, other).unwrap();
            assert_eq!(measured.certainty, MeshCertainty::Certified);
            assert_eq!(measured.value, expected);
        }
    }
}

/// Doubling one triangle edge scales its oriented normal by two.
/// Unit normalization must not obscure the exact same-plane relation.
#[test]
fn dihedral_angles_preserve_scaled_symbolic_normals() {
    let triangle = Triangle::new(0, 1, 2);
    let mesh = TriangleMesh::new(
        vec![
            Point3::origin(),
            Point3::new(1.into(), 0.into(), 0.into()),
            Point3::new(0.into(), 1.into(), Real::one().sin()),
            Point3::new(2.into(), 0.into(), 0.into()),
        ],
        vec![triangle],
    );
    for context in [&STRICT, &APPROXIMATE] {
        for (other, expected) in [
            (Triangle::new(0, 3, 2), Real::zero()),
            (Triangle::new(0, 2, 3), Real::pi()),
        ] {
            let result = mesh.dihedral_angle(context, triangle, other).unwrap();
            assert_eq!(result.value, expected);
            assert_eq!(result.certainty, MeshCertainty::Certified);
        }
    }
}

/// The addition formula cancels the symbolic residual. The remaining
/// component is 2^-1024, so the normal cannot be certified degenerate.
#[test]
fn qualified_normal_zero_does_not_prove_degeneracy() {
    let (left, right) = terminal_equality();
    let length = left - right + Real::from(2).powi_i64(-1024).unwrap();
    let plane = Plane::from_coefficients(length.clone(), Real::zero(), Real::zero(), Real::zero());
    let triangle = Triangle::new(0, 1, 2);
    let mesh = TriangleMesh::new(
        vec![
            Point3::origin(),
            Point3::new(length, Real::zero(), Real::zero()),
            Point3::new(Real::zero(), Real::one(), Real::zero()),
        ],
        vec![triangle],
    );
    for error in [
        plane.reflection_matrix(&APPROXIMATE).unwrap_err(),
        mesh.dihedral_angle(&APPROXIMATE, triangle, triangle)
            .unwrap_err(),
    ] {
        assert!(
            matches!(
                error,
                HypermeshError::PredicateUndecided {
                    refinement: None,
                    ..
                }
            ),
            "{error:?}"
        );
    }
}

/// A symbolic zero can prove axis alignment without being stored as a
/// zero rational. Exercise either sign of the surviving normal.
#[test]
fn axis_split_recognizes_proved_symbolic_zero() {
    let zero = Real::e().sin() * Real::e().sin() + Real::e().cos() * Real::e().cos() - Real::one();
    assert!(!zero.definitely_zero());
    for context in [STRICT, APPROXIMATE] {
        for axis in 0..3 {
            for scale in [-2, 2] {
                let mut normal = [zero.clone(), zero.clone(), zero.clone()];
                normal[axis] = Real::from(scale);
                let [x, y, z] = normal;
                let plane = Plane::from_coefficients(x, y, z, Real::from(-3 * scale));
                let split = plane.axis_split_value(&context).unwrap();
                assert_eq!(split.certainty, MeshCertainty::Certified);
                assert_eq!(split.value, Some((axis, 3.into())));
            }
        }
    }
}

/// An unresolved component matters only while exactly one nonzero
/// coefficient remains possible. A terminal zero carries its receipt.
#[test]
fn axis_split_distinguishes_undecided_and_oblique() {
    let hidden = test_uncertainty::terminal_zero(Real::zero());
    for y in [0, 2] {
        let plane = Plane::from_coefficients(hidden.clone(), y.into(), 0.into(), (-6).into());
        for _ in 0..2 {
            assert!(matches!(
                plane.axis_split_value(&STRICT),
                Err(HypermeshError::PredicateUndecided {
                    refinement: Some(hyperlimit::PredicateRefinement {
                        needed: hyperlimit::RefinementNeed::RealRefinement,
                        stage: hyperlimit::Escalation::Undecided
                    }),
                    ..
                })
            ));
            let split = plane.axis_split_value(&APPROXIMATE).unwrap();
            assert_eq!(split.certainty, MeshCertainty::Approximate512Consumed);
            assert_eq!(split.value, (y != 0).then(|| (1, Real::from(3))));
        }
    }
    let oblique = Plane::from_coefficients(hidden, 1.into(), 1.into(), 0.into());
    let no_split = oblique.axis_split_value(&STRICT).unwrap();
    assert_eq!(no_split.value, None);
    assert_eq!(no_split.certainty, MeshCertainty::Certified);
}

/// Rationalizing the difference of two positive roots gives their sum.
/// Hyperlimit proves the small denominator positive even when the direct
/// scalar quotient cannot admit it at the comparison floor.
#[test]
fn axis_split_uses_the_certified_denominator() {
    let small = Real::from(2).powi_i64(-2100).unwrap();
    let root = Real::from(2).sqrt().unwrap();
    let a = (&root + &small).sqrt().unwrap();
    let b = root.sqrt().unwrap();
    let normal = &a - &b;
    assert_eq!(&small / &normal, Err(hyperreal::Problem::UnknownZero));
    let plane = Plane::from_coefficients(normal, 0.into(), 0.into(), -&small);
    for context in [STRICT, APPROXIMATE] {
        let result = plane.axis_split_value(&context).unwrap();
        assert_eq!(result.certainty, MeshCertainty::Certified);
        let (axis, split) = result.value.unwrap();
        assert_eq!(axis, 0);
        let check = hypermesh::geometry::compare_real(&STRICT, &split, &(&a + &b)).unwrap();
        assert_eq!(check.value, std::cmp::Ordering::Equal);
        assert_eq!(check.certainty, MeshCertainty::Certified);
        let point = Point3::new(split, 0.into(), 0.into());
        let sign = classify_point(&STRICT, &point, &plane).unwrap();
        assert_eq!(sign.value, Classification::On);
        assert_eq!(sign.certainty, MeshCertainty::Certified);
    }
}
