//! Reuse of bounds, plane and closure facts across native meshes, clones,
//! public buffer edits and borrowed views. Fresh builds provide the replay
//! comparison. Indexed closure also has independent edge and dispatch checks.

use super::*;

/// Require certified predicate decisions in cache replay fixtures.
const STRICT: MeshContext = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);

/// Construct an outward-oriented unit cube with eight shared vertices.
fn cube() -> TriangleMesh {
    let positions = [
        [0, 0, 0],
        [1, 0, 0],
        [1, 1, 0],
        [0, 1, 0],
        [0, 0, 1],
        [1, 0, 1],
        [1, 1, 1],
        [0, 1, 1],
    ]
    .map(|p| Point3::new(p[0].into(), p[1].into(), p[2].into()))
    .to_vec();
    let triangles = [
        [0, 3, 2],
        [0, 2, 1],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [3, 7, 6],
        [3, 6, 2],
        [0, 4, 7],
        [0, 7, 3],
        [1, 2, 6],
        [1, 6, 5],
    ]
    .map(|p| Triangle::new(p[0], p[1], p[2]))
    .to_vec();
    TriangleMesh::new(positions, triangles)
}

/// Copy both source buffers into a mesh with fresh fact storage.
fn fresh(mesh: &TriangleMesh) -> TriangleMesh {
    TriangleMesh::new(mesh.positions.to_vec(), mesh.triangles.to_vec())
}

/// Move all x coordinates by ten through copy-on-write or by replacing
/// the entire position buffer, preserving triangle connectivity.
fn translate_positions(mesh: &mut TriangleMesh, copy_on_write: bool) {
    if copy_on_write {
        for point in Arc::make_mut(&mut mesh.positions).iter_mut() {
            point.x = &point.x + Real::from(10);
        }
    } else {
        mesh.positions = MeshRows::share(
            mesh.positions
                .iter()
                .cloned()
                .map(|mut point| {
                    point.x = &point.x + Real::from(10);
                    point
                })
                .collect::<Vec<_>>(),
        );
    }
}

/// Require certified bounds with the supplied integer x extrema and unit y and z ranges.
fn assert_bounds(mesh: &TriangleMesh, minimum: i32, maximum: i32) {
    let result = mesh.exact_bounds(&STRICT).unwrap();
    assert_eq!(result.certainty, MeshCertainty::Certified);
    let bounds = result.value.unwrap();
    assert_eq!(bounds.mins, Point3::new(minimum.into(), 0.into(), 0.into()));
    assert_eq!(bounds.maxs, Point3::new(maximum.into(), 1.into(), 1.into()));
}

/// Run the certified axis-aligned box query on an intact cube to populate reusable facts.
fn warm_validity(mesh: &TriangleMesh) {
    let result = mesh.axis_aligned_box_bounds(&STRICT).unwrap();
    assert_eq!(result.certainty, MeshCertainty::Certified);
    assert!(result.value.is_some());
}

/// Require strict polygon soup construction to reject a mesh with a missing face.
fn assert_open(mesh: &TriangleMesh) {
    assert!(matches!(
        polygon_soup(&STRICT, &[mesh.as_ref()]),
        Err(HypermeshError::OpenInput { .. })
    ));
}

/// Translate a cube after warming its bounds and compare the updated extrema
/// with a fresh build for both ways of editing positions.
#[test]
fn bounds_follow_replaced_and_copy_on_write_positions() {
    for copy_on_write in [false, true] {
        let mut mesh = cube();
        assert_bounds(&mesh, 0, 1);
        translate_positions(&mut mesh, copy_on_write);
        assert_bounds(&mesh, 10, 11);
        assert_eq!(
            mesh.exact_bounds(&STRICT),
            fresh(&mesh).exact_bounds(&STRICT)
        );
    }
}

/// Check both evaluation orders for bounds on the original and translated
/// clone, including an additional clone of the original.
#[test]
fn edited_clones_neither_read_nor_publish_original_bounds() {
    for warm_first in [false, true] {
        let original = cube();
        if warm_first {
            assert_bounds(&original, 0, 1);
        }
        let mut edited = original.clone();
        translate_positions(&mut edited, false);
        assert_bounds(&edited, 10, 11);
        assert_bounds(&original, 0, 1);
        assert_bounds(&original.clone(), 0, 1);
    }
}

/// Replace both buffers of a previously empty clone and independently
/// check the cube extrema and the original empty result.
#[test]
fn cached_empty_bounds_do_not_hide_replacement_geometry() {
    let empty = TriangleMesh::new(Vec::new(), Vec::new());
    assert_eq!(empty.exact_bounds(&STRICT).unwrap().value, None);
    let mut edited = empty.clone();
    let source = cube();
    edited.positions = source.positions;
    edited.triangles = source.triangles;
    assert_bounds(&edited, 0, 1);
    assert_eq!(empty.exact_bounds(&STRICT).unwrap().value, None);
}

/// Remove one triangle from a validated cube. Reversal, subdivision,
/// translation and rotation must all preserve the detectable opening.
#[test]
fn edited_topology_is_revalidated_through_derived_meshes() {
    let mut mesh = cube();
    warm_validity(&mesh);
    mesh.triangles = MeshRows::share(mesh.triangles[1..].to_vec());
    assert_open(&fresh(&mesh));
    assert_open(&mesh);
    assert_open(&mesh.reversed_winding());
    assert_open(
        &mesh
            .subdivide_triangles(NonZeroU32::new(1).unwrap())
            .unwrap(),
    );
    let matrix =
        Matrix4::from_row_major([1, 0, 0, 10, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1].map(Real::from));
    assert_open(&mesh.try_transformed(&STRICT, &matrix).unwrap().value);
    assert_open(
        &mesh
            .try_rotated_xyz_degrees(&STRICT, 0.into(), 0.into(), 90.into())
            .unwrap()
            .value,
    );
}

/// Reverse one face in a warmed cube. Cached and fresh soup builds must
/// both report non-PWN input.
#[test]
fn copy_on_write_triangle_edits_recheck_winding_balance() {
    let mut mesh = cube();
    warm_validity(&mesh);
    let face = &mut Arc::make_mut(&mut mesh.triangles)[0];
    std::mem::swap(&mut face.v1, &mut face.v2);
    for value in [&mesh, &fresh(&mesh)] {
        assert!(matches!(
            polygon_soup(&STRICT, &[value.as_ref()]),
            Err(HypermeshError::NonPwnInput { .. })
        ));
    }
}

/// Translate source positions or reverse the order of the face rows, then
/// compare the rebuilt soup and its receipt with a fresh build.
#[test]
fn source_planes_follow_replaced_positions_and_reindexed_triangles() {
    for reindex in [false, true] {
        let mut mesh = cube();
        polygon_soup(&STRICT, &[mesh.as_ref()]).unwrap();
        if reindex {
            Arc::make_mut(&mut mesh.triangles).reverse();
        } else {
            translate_positions(&mut mesh, false);
        }
        let actual = polygon_soup(&STRICT, &[mesh.as_ref()]).unwrap();
        let expected = polygon_soup(&STRICT, &[fresh(&mesh).as_ref()]).unwrap();
        assert_eq!(actual.certainty, MeshCertainty::Certified);
        assert_eq!(actual, expected);
    }
}

/// Substitute one borrowed slice in a native view and check both soups
/// against their own geometry, with and without a prewarmed cache.
#[test]
fn borrowed_view_slices_neither_reuse_nor_publish_original_geometry_facts() {
    for warm_first in [false, true] {
        for reindex in [false, true] {
            let original = cube();
            if warm_first {
                polygon_soup(&STRICT, &[original.as_ref()]).unwrap();
            }
            let mut edited = fresh(&original);
            let mut view = original.as_ref();
            if reindex {
                Arc::make_mut(&mut edited.triangles).reverse();
                view.triangles = &edited.triangles;
            } else {
                translate_positions(&mut edited, false);
                view.positions = &edited.positions;
            }
            let expected = polygon_soup(&STRICT, &[edited.as_ref()]).unwrap();
            assert_eq!(polygon_soup(&STRICT, &[view]).unwrap(), expected);
            assert_eq!(
                polygon_soup(&STRICT, &[original.as_ref()]).unwrap(),
                polygon_soup(&STRICT, &[fresh(&original).as_ref()]).unwrap()
            );
        }
    }
}

/// Shorten the triangle slice at the same starting address. The previously
/// validated cube must now report its open boundary.
#[test]
fn borrowed_view_prefix_length_is_part_of_cache_identity() {
    let mesh = cube();
    warm_validity(&mesh);
    let mut view = mesh.as_ref();
    view.triangles = &mesh.triangles[..mesh.triangles.len() - 1];
    assert!(matches!(
        polygon_soup(&STRICT, &[view]),
        Err(HypermeshError::OpenInput { .. })
    ));
}

/// Replace both borrowed slices with a subdivided cube and compare the
/// soup to that of a fresh mesh built from the larger buffers.
#[test]
fn borrowed_view_can_use_a_larger_position_buffer_than_its_origin() {
    let mesh = cube();
    warm_validity(&mesh);
    let larger = mesh
        .subdivide_triangles(NonZeroU32::new(1).unwrap())
        .unwrap();
    assert!(larger.positions.len() > mesh.positions.len());
    let mut view = mesh.as_ref();
    view.positions = &larger.positions;
    view.triangles = &larger.triangles;
    assert_eq!(
        polygon_soup(&STRICT, &[view]).unwrap(),
        polygon_soup(&STRICT, &[fresh(&larger).as_ref()]).unwrap()
    );
}

/// Move one corner of a clone. Check the loss of box recognition, the new
/// x minimum and the original cube’s bounds.
#[test]
fn changed_vertices_invalidate_box_facts_without_polluting_original() {
    let original = cube();
    warm_validity(&original);
    let mut edited = original.clone();
    Arc::make_mut(&mut edited.positions)[0].x = Real::from(-1);
    let result = edited.axis_aligned_box_bounds(&STRICT).unwrap();
    assert_eq!(result.certainty, MeshCertainty::Certified);
    assert_eq!(result.value, None);
    assert_bounds(&edited, -1, 1);
    warm_validity(&original);
    assert_bounds(&original, 0, 1);
}

/// Scale the warmed cube by one plus two to the power −2048. Check that
/// wide dyadic plane normalization is required and soup replay stays certified.
#[test]
fn wide_plane_schedule_is_recomputed_for_changed_coordinates() {
    use hyperreal::Rational;
    let mut mesh = cube();
    polygon_soup(&STRICT, &[mesh.as_ref()]).unwrap();
    let denominator = Rational::new(2).powi(2048_i64.into()).unwrap();
    let scale = Real::from((&denominator + Rational::one()) / &denominator);
    for point in Arc::make_mut(&mut mesh.positions).iter_mut() {
        point.x = &point.x * &scale;
        point.y = &point.y * &scale;
        point.z = &point.z * &scale;
    }
    assert!(points_require_wide_dyadic_plane_normalization(
        mesh.positions.iter()
    ));
    let actual = polygon_soup(&STRICT, &[mesh.as_ref()]).unwrap();
    let expected = polygon_soup(&STRICT, &[fresh(&mesh).as_ref()]).unwrap();
    assert_eq!(actual.certainty, MeshCertainty::Certified);
    assert_eq!(actual, expected);
}

/// Check bounds allocation reuse after a triangle edit, reject the open
/// soup and verify that retained facts let the last strong position owner drop.
#[test]
fn cache_guards_preserve_unchanged_facts_without_owning_source_buffers() {
    let mesh = cube();
    warm_validity(&mesh);
    let clone = mesh.clone();
    let cached_bounds = Arc::clone(mesh.facts.exact_bounds.get().unwrap().as_ref().unwrap());
    let mut edited = mesh.clone();
    edited.triangles = MeshRows::share(edited.triangles[1..].to_vec());
    assert_bounds(&edited, 0, 1);
    assert!(Arc::ptr_eq(
        edited.facts.exact_bounds.get().unwrap().as_ref().unwrap(),
        &cached_bounds
    ));
    assert_open(&edited);
    warm_validity(&clone);
    let source = Arc::downgrade(&mesh.positions);
    let facts = Arc::clone(&mesh.facts);
    drop(edited);
    drop(clone);
    drop(mesh);
    assert!(source.upgrade().is_none());
    // A weak identity keeps the allocation/control block until its last weak
    // owner drops, but does not hold a strong reference to the source slice.
    assert!(facts.source_positions.upgrade().is_none());
    println!(
        "mesh-fact-layout mesh={} facts={} weak_positions={} weak_triangles={}",
        std::mem::size_of::<TriangleMesh>(),
        std::mem::size_of::<TriangleMeshFacts>(),
        std::mem::size_of::<Weak<MeshRows<Point3>>>(),
        std::mem::size_of::<Weak<MeshRows<Triangle>>>()
    );
}

/// Certify two index-closed cubes under both policies when the displacement
/// between them is an opaque representation of zero.
#[test]
fn indexed_closed_components_do_not_require_deciding_geometric_coincidence() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let translation =
        crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
    let first = cube();
    let mut positions = first.positions.to_vec();
    positions.extend(
        first
            .positions
            .iter()
            .map(|point| Point3::new(&point.x + &translation, point.y.clone(), point.z.clone())),
    );
    let mut triangles = first.triangles.to_vec();
    triangles.extend(first.triangles.iter().map(|triangle| {
        let [a, b, c] = triangle.indices();
        Triangle::new(a + 8, b + 8, c + 8)
    }));
    for context in [STRICT, crate::test_support::APPROXIMATE_CONTEXT] {
        let mesh = TriangleMesh::new(positions.clone(), triangles.clone());
        assert!(
            mesh.has_paired_indexed_edges().unwrap(),
            "indexed closure witness"
        );
        let result = mesh
            .validate_closed_pwn(&context)
            .expect("closed indexed boundary needs no coincidence decision");
        assert_eq!(result.certainty, MeshCertainty::Certified);
    }
}

/// Accept a doubled oriented shell under both policies. Verify that an invalid
/// index, a collapsed triangle and a flipped face produce distinct typed errors.
#[test]
fn indexed_closure_keeps_triangle_validation_and_pwn_multiplicity() {
    for context in [STRICT, crate::test_support::APPROXIMATE_CONTEXT] {
        let mesh = cube();
        let twice = TriangleMesh::new(
            mesh.positions.to_vec(),
            mesh.triangles.iter().copied().cycle().take(24).collect(),
        );
        assert!(!twice.has_paired_indexed_edges().unwrap());
        assert_eq!(
            twice.validate_closed_pwn(&context).unwrap().certainty,
            MeshCertainty::Certified
        );

        let mut invalid = fresh(&mesh);
        invalid.triangles = MeshRows::share(vec![Triangle::new(0, 1, 8), Triangle::new(0, 8, 1)]);
        assert!(matches!(
            invalid.validate_closed_pwn(&context),
            Err(HypermeshError::VertexIndexOutOfBounds {
                index: 8,
                vertex_count: 8
            })
        ));

        let mut degenerate = fresh(&mesh);
        degenerate.positions =
            MeshRows::share(vec![
                Point3::new(Real::zero(), Real::zero(), Real::zero());
                8
            ]);
        assert!(degenerate.has_paired_indexed_edges().unwrap());
        assert!(matches!(
            degenerate.validate_closed_pwn(&context),
            Err(HypermeshError::DegenerateTriangle { .. })
        ));

        let mut reversed_face = fresh(&mesh);
        Arc::make_mut(&mut reversed_face.triangles)[0] = Triangle::new(0, 2, 3);
        assert!(matches!(
            reversed_face.validate_closed_pwn(&context),
            Err(HypermeshError::NonPwnInput { .. })
        ));
    }
}

/// For shared and per-face indices under both policies, require one closure
/// pass on the expected path across two calls. The second call consumes the fact.
#[cfg(feature = "dispatch-trace")]
#[test]
fn indexed_closure_and_geometric_fallback_have_explicit_dispatch_counts() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for context in [STRICT, crate::test_support::APPROXIMATE_CONTEXT] {
        for separately_indexed in [false, true] {
            let mesh = cube();
            let mesh = if separately_indexed {
                let positions = mesh
                    .triangles
                    .iter()
                    .flat_map(|triangle| {
                        triangle
                            .indices()
                            .map(|index| mesh.positions[index].clone())
                    })
                    .collect();
                let triangles = (0..12)
                    .map(|i| Triangle::new(3 * i, 3 * i + 1, 3 * i + 2))
                    .collect();
                TriangleMesh::new(positions, triangles)
            } else {
                mesh
            };
            reset();
            with_recording(|| {
                assert_eq!(
                    mesh.validate_closed_pwn(&context).unwrap().certainty,
                    MeshCertainty::Certified
                );
                // The second validation consumes the retained proof.
                mesh.validate_closed_pwn(&context).unwrap();
            });
            let trace = take_trace();
            assert_eq!(
                trace.path_count("hypermesh", "pwn-closure", "indexed"),
                u64::from(!separately_indexed)
            );
            assert_eq!(
                trace.path_count("hypermesh", "pwn-closure", "geometric"),
                u64::from(separately_indexed)
            );
        }
    }
}

/// Two closed cubes share just one indexed corner. All edge uses pair,
/// but the link at that corner consists of two disjoint cycles.
#[test]
fn paired_edges_admit_a_pinched_vertex() {
    let first = cube();
    let mut positions = first.positions.to_vec();
    positions.extend(
        first.positions[1..]
            .iter()
            .map(|p| Point3::new(&p.x + Real::one(), &p.y + Real::one(), &p.z + Real::one())),
    );
    let mut triangles = first.triangles.to_vec();
    triangles.extend(first.triangles.iter().map(|face| {
        let [a, b, c] = face.indices().map(|i| if i == 0 { 6 } else { i + 7 });
        Triangle::new(a, b, c)
    }));
    let pinch = TriangleMesh::new(positions, triangles);
    assert!(pinch.has_paired_indexed_edges().unwrap());
    for context in [STRICT, crate::test_support::APPROXIMATE_CONTEXT] {
        let paired = pinch.has_paired_geometric_edges(&context).unwrap();
        assert_eq!(
            (paired.value, paired.certainty),
            (true, MeshCertainty::Certified)
        );
        assert_eq!(
            pinch.validate_closed_pwn(&context).unwrap().certainty,
            MeshCertainty::Certified
        );
    }
}

/// Indexed pairing diagnoses missing references and storage refusal separately
/// from a negative answer. A retry reads the original, unchanged buffers.
#[test]
fn indexed_pairing_reports_invalid_indices_and_failed_growth() {
    let mesh = cube();
    for skip in [0, 1] {
        crate::test_support::assert_refusal(
            crate::test_allocation::refuse(None, skip, || mesh.has_paired_indexed_edges()),
            "directed mesh edge uses",
        );
        assert!(mesh.has_paired_indexed_edges().unwrap());
    }
    let mut invalid = fresh(&mesh);
    invalid.triangles = MeshRows::share(vec![Triangle::new(0, 8, 1)]);
    assert_eq!(
        invalid.has_paired_indexed_edges(),
        Err(HypermeshError::VertexIndexOutOfBounds {
            index: 8,
            vertex_count: 8
        })
    );
    for triangles in [
        vec![],
        vec![Triangle::new(0, 1, 2)],
        vec![Triangle::new(0, 0, 1)],
    ] {
        let input = TriangleMesh::new(mesh.positions.to_vec(), triangles);
        assert!(!input.has_paired_indexed_edges().unwrap());
    }
}

/// The two orientations of one face balance by index, but geometric pairing
/// rejects the duplicate face.
#[test]
fn opposite_faces_only_pair_by_index() {
    let mesh = TriangleMesh::new(
        cube().positions[..3].to_vec(),
        vec![Triangle::new(0, 1, 2), Triangle::new(2, 1, 0)],
    );
    assert!(mesh.has_paired_indexed_edges().unwrap());
    for context in [STRICT, crate::test_support::APPROXIMATE_CONTEXT] {
        let paired = mesh.has_paired_geometric_edges(&context).unwrap();
        assert_eq!(
            (paired.value, paired.certainty),
            (false, MeshCertainty::Certified)
        );
    }
}

/// Each exact-capacity table used to be copied into a second allocation
/// with the Arc counters. Refuse the two measured layouts separately and
/// require ownership transfer, even for open or repeated triangle rows.
#[test]
fn publishing_full_vectors_adopts_both_allocations() {
    use std::alloc::Layout;
    let positions = Layout::array::<Point3>(31).unwrap();
    let triangles = Layout::array::<Triangle>(79).unwrap();
    for table in [positions, triangles] {
        let duplicate = Layout::new::<[usize; 2]>()
            .extend(table)
            .unwrap()
            .0
            .pad_to_align();
        let points = vec![Point3::origin(); 31];
        let faces = vec![Triangle::new(0, 0, 0); 79];
        let before = (points.as_ptr(), faces.as_ptr());
        let (mesh, refused) = crate::test_allocation::try_refuse(Some(duplicate), 0, || {
            TriangleMesh::new(points, faces)
        });
        assert_eq!(refused, None);
        assert_eq!(mesh.positions.as_ptr(), before.0);
        assert_eq!(mesh.triangles.as_ptr(), before.1);
        assert_eq!(mesh.positions.len(), 31);
        assert_eq!(mesh.triangles.len(), 79);
        assert_eq!(
            mesh.construction_evidence(),
            ConstructionEvidence::UNTRACKED
        );
    }
}

/// Two independent empty slices must remain distinguishable. Replacing
/// either side of a borrowed view loses its native source qualification,
/// while borrowing the same rows through a clone preserves it.
#[test]
fn empty_borrowed_rows_keep_individual_source_identity() {
    let evidence = ConstructionEvidence::DECLARED_COORDINATES.with_sampling();
    let make = || TriangleMesh::from_construction(Vec::new(), Vec::new(), evidence);
    let source = make();
    let clone = source.clone();
    let other = make();
    let mut view = source.as_ref();
    view.positions = &clone.positions;
    view.triangles = &clone.triangles;
    assert_eq!(view.construction_evidence(), evidence);
    view.positions = &other.positions;
    assert_eq!(
        view.construction_evidence(),
        evidence.after_buffer_mutation()
    );
    assert!(view.position_owner().is_none());
    view.positions = &source.positions;
    view.triangles = &other.triangles;
    assert_eq!(
        view.construction_evidence(),
        evidence.after_buffer_mutation()
    );
    assert!(view.geometry_facts().is_none());
}

/// With a single strong owner, copy-on-write can keep the point allocation
/// when it detaches the weak cache key. An identical data address must never
/// reinstate the old bounds, construction receipt or topology facts.
#[test]
fn weak_detachment_invalidates_evidence_without_moving_rows() {
    let mut mesh = cube();
    assert_bounds(&mesh, 0, 1);
    warm_validity(&mesh);
    let original = mesh.positions.as_ptr();
    translate_positions(&mut mesh, true);
    assert_eq!(original, mesh.positions.as_ptr());
    assert!(mesh.position_facts().is_none());
    assert!(mesh.geometry_facts().is_none());
    assert!(mesh.construction_evidence().buffers_changed());
    assert_bounds(&mesh, 10, 11);
}
