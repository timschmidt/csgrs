//! Exact occupancy, sparse query and surface extraction regressions.

use hyperlimit::Aabb3Intersection;
use hyperreal::{Rational, Real};
use hypervoxel::{
    BoundaryPolicy, ExactAabb3, ExactBox, ExactConvexHalfSpaceSet, ExactHalfSpace, GridFrame,
    HypervoxelError, MaterialRegionId, OccupancyState, QuantizationPolicy, QueryRegion,
    SparseVoxelGrid, VoxelAddress, VoxelCell, VoxelPayload, VoxelizationPolicy,
    classify_cell_against_convex_halfspace_set, classify_cell_against_halfspace,
    exact_voxel_surface_triangle_mesh_from_faces, extract_exposed_faces, greedy_face_patches,
    lossy_obj_from_quad_mesh, lossy_quad_mesh_from_faces, voxel_neighbors6, voxelize_exact_box,
    voxelize_exact_convex_halfspace_set, voxelize_exact_halfspace,
};

/// Convert a small fixture integer to its exact scalar value.
fn r(n: i32) -> Real {
    n.into()
}

/// Construct an exact fixture fraction with positive denominator.
fn rf(n: i64, d: u64) -> Real {
    Rational::fraction(n, d).unwrap().into()
}

/// Construct the unit-pitch frame used by these address fixtures.
fn frame() -> GridFrame {
    GridFrame::unit(2).unwrap()
}

/// Check inside, outside and boundary accounting for the off-grid box and its occupancy interval.
#[test]
fn conservative_cover_preserves_boundary_cells_for_exact_box() {
    let exact_box = ExactBox::new(
        [rf(1, 2), rf(1, 2), rf(1, 2)],
        [rf(5, 2), rf(5, 2), rf(5, 2)],
    );
    let (grid, report) = voxelize_exact_box(
        frame(),
        &exact_box,
        MaterialRegionId(7),
        VoxelizationPolicy::conservative_cover(),
    )
    .unwrap();

    assert_eq!(grid.len(), 27);
    assert_eq!(report.unknown_cells, 0);
    assert_eq!(report.boundary_cells, 26);
    assert_eq!(report.predicate_certificates.inside_cells, 1);
    assert_eq!(report.predicate_certificates.outside_cells, 37);
    assert_eq!(report.predicate_certificates.certified_cells(), 64);
    assert!(report.exact_topology_ready());
    assert_eq!(report.aggregate.occupancy_interval.lower, rf(1, 64));
    assert_eq!(report.aggregate.occupancy_interval.upper, rf(27, 64));
    assert_eq!(
        grid.get(VoxelAddress::new(2, [1, 1, 1]).unwrap())
            .unwrap()
            .occupancy,
        OccupancyState::Filled
    );
}

/// Reject inverted bounds, zero extent, a zero normal and a convex set without planes.
#[test]
fn exact_primitives_reject_degenerate_geometry() {
    let inverted = ExactBox::new([r(2), r(0), r(0)], [r(1), r(1), r(1)]);
    assert_eq!(
        voxelize_exact_box(
            frame(),
            &inverted,
            MaterialRegionId(1),
            VoxelizationPolicy::conservative_cover(),
        ),
        Err(HypervoxelError::InvalidSourceGeometry {
            reason: "box minimum exceeds maximum",
        })
    );

    let zero_extent = ExactBox::new([r(1), r(0), r(0)], [r(1), r(1), r(1)]);
    assert!(
        voxelize_exact_box(
            frame(),
            &zero_extent,
            MaterialRegionId(1),
            VoxelizationPolicy::conservative_cover(),
        )
        .is_err()
    );

    let zero_normal = ExactHalfSpace::new([r(0), r(0), r(0)], r(1));
    assert!(
        voxelize_exact_halfspace(
            frame(),
            &zero_normal,
            MaterialRegionId(1),
            VoxelizationPolicy::conservative_cover(),
        )
        .is_err()
    );

    let empty_solid = ExactConvexHalfSpaceSet::new(Vec::new());
    assert!(
        voxelize_exact_convex_halfspace_set(
            frame(),
            &empty_solid,
            MaterialRegionId(1),
            VoxelizationPolicy::conservative_cover(),
        )
        .is_err()
    );
}

/// A positive offset cannot turn a zero normal into a valid containing plane.
#[test]
fn single_cell_halfspace_rejects_zero_normal() {
    let source = ExactHalfSpace::new([r(0), r(0), r(0)], r(1));
    assert_eq!(
        classify_cell_against_halfspace(VoxelAddress::new(2, [0; 3]).unwrap(), &frame(), &source),
        Err(HypervoxelError::InvalidSourceGeometry {
            reason: "half-space normal is zero"
        })
    );
}

/// Check all source planes before taking an outside shortcut on the first one.
#[test]
fn single_cell_convex_set_checks_every_plane() {
    let outside = ExactHalfSpace::new([r(1), r(0), r(0)], r(-1));
    let invalid = ExactHalfSpace::new([r(0), r(0), r(0)], r(1));
    for (set, reason) in [
        (vec![], "convex half-space set has no predicates"),
        (
            vec![outside, invalid],
            "convex half-space set contains a zero normal",
        ),
    ] {
        assert_eq!(
            classify_cell_against_convex_halfspace_set(
                VoxelAddress::new(2, [0; 3]).unwrap(),
                &frame(),
                &ExactConvexHalfSpaceSet::new(set)
            ),
            Err(HypervoxelError::InvalidSourceGeometry { reason })
        );
    }
}

/// Count a proved zero vector separately from an undecided normal.
#[test]
fn convex_normal_report_separates_zero_from_unknown() {
    let solid = ExactConvexHalfSpaceSet::new(vec![ExactHalfSpace::new([r(0), r(0), r(0)], r(1))]);
    let report = solid.report();
    assert_eq!(report.zero_normal_halfspaces, 1);
    assert_eq!(report.unknown_normal_halfspaces, 0);
}

/// Exact sine-addition identity whose zero sign remains unresolved under strict comparison.
fn unresolved_zero() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// An outside first axis cannot certify a voxelization when another extent may be zero.
#[test]
fn unproved_source_extent_withholds_whole_box_topology() {
    let mut source = ExactBox::new([r(3), r(0), r(0)], [r(4), unresolved_zero(), r(1)]);
    assert_eq!(source.report().unknown_axes, vec![1]);
    let frame = GridFrame::unit(0).unwrap();
    let policy = VoxelizationPolicy::conservative_cover();
    let (grid, report) =
        voxelize_exact_box(frame.clone(), &source, MaterialRegionId(1), policy.clone()).unwrap();
    assert_eq!(
        grid.get(VoxelAddress::root()).unwrap().occupancy,
        OccupancyState::Unknown
    );
    assert_eq!(report.predicate_certificates.unknown_cells, 1);
    assert!(!report.exact_topology_ready());
    source.max[2] = r(-1);
    assert!(matches!(
        voxelize_exact_box(frame, &source, MaterialRegionId(1), policy),
        Err(HypervoxelError::InvalidSourceGeometry { .. })
    ));
}

/// A trig identity can leave the only possible normal component undecided.
#[test]
fn unresolved_normal_withholds_occupancy_and_preserves_proved_invalidity() {
    let zero = unresolved_zero();
    let uncertain = ExactHalfSpace::new([zero.clone(), r(0), r(0)], r(5));
    let mixed = ExactHalfSpace::new([zero, r(1), r(0)], r(5));
    let solid = ExactConvexHalfSpaceSet::new(vec![mixed, uncertain.clone()]);
    assert_eq!(solid.report().unknown_normal_halfspaces, 1);
    let frame = GridFrame::unit(0).unwrap();
    let address = VoxelAddress::root();
    assert_eq!(
        classify_cell_against_halfspace(address, &frame, &uncertain).unwrap(),
        hypervoxel::VoxelHalfSpaceClassification::Unknown
    );
    assert_eq!(
        classify_cell_against_convex_halfspace_set(address, &frame, &solid).unwrap(),
        hypervoxel::VoxelConvexClassification::Unknown
    );
    let material = MaterialRegionId(3);
    let policy = VoxelizationPolicy::conservative_cover();
    for (grid, report) in [
        voxelize_exact_halfspace(frame.clone(), &uncertain, material, policy.clone()).unwrap(),
        voxelize_exact_convex_halfspace_set(frame.clone(), &solid, material, policy).unwrap(),
    ] {
        assert_eq!(
            grid.get(address).unwrap().occupancy,
            OccupancyState::Unknown
        );
        assert_eq!(report.predicate_certificates.unknown_cells, 1);
        assert!(!report.exact_topology_ready());
    }
    let invalid = ExactHalfSpace::new([r(0), r(0), r(0)], r(1));
    let solid = ExactConvexHalfSpaceSet::new(vec![uncertain, invalid]);
    assert!(matches!(
        classify_cell_against_convex_halfspace_set(address, &frame, &solid),
        Err(HypervoxelError::InvalidSourceGeometry { .. })
    ));
}

/// Count classified cells for a plane and a closed axis-aligned six-plane solid.
#[test]
fn exact_halfspace_and_convex_set_classify_without_float_tolerances() {
    let halfspace = ExactHalfSpace::new([r(1), r(0), r(0)], r(2));
    let (grid, report) = voxelize_exact_halfspace(
        frame(),
        &halfspace,
        MaterialRegionId(8),
        VoxelizationPolicy::conservative_cover(),
    )
    .unwrap();
    assert_eq!(report.boundary_cells, 16);
    assert_eq!(grid.len(), 48);

    let solid = ExactConvexHalfSpaceSet::new(vec![
        ExactHalfSpace::new([r(-1), r(0), r(0)], r(-1)),
        ExactHalfSpace::new([r(1), r(0), r(0)], r(3)),
        ExactHalfSpace::new([r(0), r(-1), r(0)], r(-1)),
        ExactHalfSpace::new([r(0), r(1), r(0)], r(3)),
        ExactHalfSpace::new([r(0), r(0), r(-1)], r(-1)),
        ExactHalfSpace::new([r(0), r(0), r(1)], r(3)),
    ]);
    let (grid, report) = voxelize_exact_convex_halfspace_set(
        frame(),
        &solid,
        MaterialRegionId(9),
        VoxelizationPolicy::conservative_cover(),
    )
    .unwrap();
    assert_eq!(grid.len(), 64);
    assert_eq!(report.boundary_cells, 56);
    assert_eq!(report.predicate_certificates.inside_cells, 8);
    assert_eq!(report.unknown_cells, 0);
    assert!(report.exact_topology_ready());
}

/// Mark overlapping boundary cells unknown and withhold the exact-topology claim.
#[test]
fn boundary_as_unknown_keeps_uncertainty_explicit() {
    let exact_box = ExactBox::new(
        [rf(1, 2), rf(1, 2), rf(1, 2)],
        [rf(5, 2), rf(5, 2), rf(5, 2)],
    );
    let (grid, report) = voxelize_exact_box(
        frame(),
        &exact_box,
        MaterialRegionId(3),
        VoxelizationPolicy {
            quantization: QuantizationPolicy::ConservativeCover,
            boundary: BoundaryPolicy::BoundaryAsUnknown,
        },
    )
    .unwrap();

    assert_eq!(report.unknown_cells, 26);
    assert!(!report.exact_topology_ready());
    assert_eq!(grid.len(), 27);
    assert!(
        grid.iter()
            .any(|(_, cell)| cell.occupancy == OccupancyState::Unknown)
    );
}

/// Construct an aligned two-cell-wide solid box carrying material region four.
fn voxelized_box() -> SparseVoxelGrid {
    let exact_box = ExactBox::new([r(1), r(1), r(1)], [r(3), r(3), r(3)]);
    let (grid, _) = voxelize_exact_box(
        frame(),
        &exact_box,
        MaterialRegionId(4),
        VoxelizationPolicy::conservative_cover(),
    )
    .unwrap();
    grid
}

/// Check the filled aggregate and distinguish one touching AABB from seven disjoint cells.
#[test]
fn grid_queries_use_direct_evidence() {
    let grid = voxelized_box();
    let region = QueryRegion {
        min: [1, 1, 1],
        max: [2, 2, 2],
        depth: 2,
    };
    let aggregate = grid.query_region_aggregate(&region);
    assert_eq!(aggregate.child_count, 8);
    assert!(aggregate.all_filled);

    let broad_phase = grid
        .query_aabb_broad_phase(&ExactAabb3 {
            min: [r(0), r(0), r(0)],
            max: [r(1), r(1), r(1)],
        })
        .unwrap();
    assert_eq!(broad_phase.tested_cells, 8);
    assert_eq!(broad_phase.candidates.len(), 1);
    assert_eq!(broad_phase.rejected_addresses.len(), 7);
    assert_eq!(
        broad_phase.candidates[0].relation,
        Aabb3Intersection::Touching
    );
}

/// Check extreme lattice corners and the exact half-integer center of a unit cell.
#[test]
fn exact_cell_center_and_corners_remain_rational() {
    let bounds = VoxelAddress::new(2, [1, 2, 3])
        .unwrap()
        .bounds(&frame())
        .unwrap();
    assert_eq!(bounds.center(), [rf(3, 2), rf(5, 2), rf(7, 2)]);
    assert_eq!(bounds.corners()[0], [r(1), r(2), r(3)]);
    assert_eq!(bounds.corners()[7], [r(2), r(3), r(4)]);
}

/// Trace the solid box through exact faces, greedy patches, preview, OBJ and indexed triangles.
#[test]
fn exposed_faces_feed_direct_lossy_and_exact_mesh_paths() {
    let grid = voxelized_box();
    let faces = extract_exposed_faces(&grid).unwrap();
    assert_eq!(faces.len(), 24);
    assert!(faces.iter().all(|face| face.cell_bounds.extent(0) == r(1)));

    let preview = lossy_quad_mesh_from_faces(&faces).unwrap();
    assert_eq!(preview.vertices.len(), 96);
    assert_eq!(preview.triangles.len(), 48);
    let obj = lossy_obj_from_quad_mesh(&preview).unwrap();
    assert!(obj.text.lines().any(|line| line == "f 1 3 2"));
    assert_eq!(obj.vertex_records, preview.vertices.len());
    assert_eq!(obj.face_records, preview.triangles.len());

    let patches = greedy_face_patches(&faces).unwrap();
    assert!(patches.len() < faces.len());

    let exact = exact_voxel_surface_triangle_mesh_from_faces(&faces).unwrap();
    assert_eq!(exact.triangles.len(), 48);
    assert!(!exact.vertices.is_empty());

    let mut uncertain = grid.clone();
    uncertain
        .set(
            VoxelAddress::new(2, [1, 1, 1]).unwrap(),
            VoxelCell::unknown(),
        )
        .unwrap();
    assert!(extract_exposed_faces(&uncertain).is_err());
}

/// Check six-neighbor connectivity and the one-step band on the aligned box.
#[test]
fn grid_connectivity_stays_in_integer_grid_space() {
    let grid = voxelized_box();
    let seed = VoxelAddress::new(2, [1, 1, 1]).unwrap();

    assert_eq!(
        voxel_neighbors6(VoxelAddress::new(2, [0, 0, 0]).unwrap())
            .unwrap()
            .len(),
        3
    );
    assert_eq!(grid.query_neighbors6(seed).unwrap().neighbors.len(), 6);
    let component = grid.query_connected_component(seed).unwrap();
    assert_eq!(component.addresses.len(), 8);
    assert!(component.exact_component_ready);
    let band = grid.query_manhattan_band(seed, 1).unwrap();
    assert_eq!(band.distances.len(), 4);
    assert_eq!(band.distances[&seed], 0);
}

/// Verify writing an empty cell removes explicit storage.
#[test]
fn sparse_empty_cells_are_absent() {
    let mut grid = SparseVoxelGrid::new(frame());
    let address = VoxelAddress::new(2, [1, 1, 1]).unwrap();
    grid.set(
        address,
        VoxelCell::boundary(VoxelPayload::MaterialRegion(MaterialRegionId(1))),
    )
    .unwrap();
    assert_eq!(grid.len(), 1);
    grid.set(address, VoxelCell::empty()).unwrap();
    assert!(grid.is_empty());
}

/// Two cubes can have two incident faces per edge while their shared vertex
/// has two disjoint neighborhoods. Separated components remain valid.
#[test]
fn surface_mesh_requires_one_face_cycle_per_vertex() {
    let mut grid = SparseVoxelGrid::new(frame());
    let origin = VoxelAddress::new(2, [0; 3]).unwrap();
    let material = VoxelCell::material(MaterialRegionId(1));
    grid.set(origin, material).unwrap();
    let other = VoxelAddress::new(2, [2; 3]).unwrap();
    grid.set(other, material).unwrap();
    let separated = hypervoxel::sparse_exact_surface_triangle_mesh(&grid).unwrap();
    assert_eq!(
        (separated.vertices.len(), separated.triangles.len()),
        (16, 24)
    );
    grid.set(other, VoxelCell::empty()).unwrap();
    grid.set(VoxelAddress::new(2, [1; 3]).unwrap(), material)
        .unwrap();
    assert!(matches!(
        hypervoxel::sparse_exact_surface_triangle_mesh(&grid),
        Err(hypervoxel::HypervoxelError::InvalidSourceGeometry { .. })
    ));
}

/// Check the cross product of each indexed triangle against its source side.
/// Unit cube corners also have an exactly representable binary64 preview.
#[test]
fn triangle_winding_agrees_with_each_source_face() {
    let mut grid = SparseVoxelGrid::new(GridFrame::unit(1).unwrap());
    grid.set(
        VoxelAddress::new(1, [0; 3]).unwrap(),
        VoxelCell::material(MaterialRegionId(1)),
    )
    .unwrap();
    let faces = extract_exposed_faces(&grid).unwrap();
    let exact = exact_voxel_surface_triangle_mesh_from_faces(&faces).unwrap();
    let preview = lossy_quad_mesh_from_faces(&faces).unwrap();
    assert_eq!(exact.triangles.len(), 12);
    assert_eq!(preview.triangles.len(), 12);
    for (i, triangle) in exact.triangles.iter().enumerate() {
        let [a, b, c] = triangle
            .vertices
            .map(|index| exact.vertices[index as usize].xyz.map(|x| x as i64));
        let normal = triangle.source_face.side.integer_normal().map(i64::from);
        for (axis, expected) in normal.into_iter().enumerate() {
            let u = (axis + 1) % 3;
            let v = (axis + 2) % 3;
            assert_eq!(
                (b[u] - a[u]) * (c[v] - a[v]) - (c[u] - a[u]) * (b[v] - a[v]),
                expected
            );
        }
        let preview_points = preview.triangles[i].map(|v| preview.vertices[v as usize]);
        assert_eq!(preview_points, [a, b, c].map(|p| p.map(|n| n as f64)));
    }
}

/// A hollow 3-by-3-by-3 block has two closed boundary components. Cavity
/// faces point into the empty center. Both sets retain their source keys.
#[test]
fn cavity_faces_survive_manifold_validation_and_storage_replay() {
    let mut grid = SparseVoxelGrid::new(frame());
    let cell = VoxelCell::material(MaterialRegionId(1));
    for x in 0..3 {
        for y in 0..3 {
            for z in 0..3 {
                if [x, y, z] != [1; 3] {
                    grid.set(VoxelAddress::new(2, [x, y, z]).unwrap(), cell)
                        .unwrap();
                }
            }
        }
    }
    let mut mesh = hypervoxel::sparse_exact_surface_triangle_mesh(&grid).unwrap();
    let mut cavity_faces = std::collections::BTreeSet::new();
    for triangle in &mesh.triangles {
        let source = triangle.source_face;
        let inward = source.side.integer_normal();
        if (0..3).all(|i| source.address.xyz[i] as i64 + i64::from(inward[i]) == 1) {
            cavity_faces.insert(source);
        }
    }
    assert_eq!(cavity_faces.len(), 6);
    assert_eq!(mesh.triangles.len(), 2 * (54 + 6));
    let svo = hypervoxel::SvoVoxelGrid::from_sparse_grid(&grid).unwrap();
    assert_eq!(
        hypervoxel::svo_exact_surface_triangle_mesh(&svo).unwrap(),
        mesh
    );
    let paged = hypervoxel::ChunkPagedSparseGrid::from_sparse_grid(
        &grid,
        hypervoxel::ChunkShape::new(1).unwrap(),
    )
    .unwrap();
    let mut paged_mesh = hypervoxel::chunk_paged_exact_surface_triangle_mesh(&paged).unwrap();
    // Page iteration groups faces by chunk. Compare every oriented triangle and
    // its provenance in a common face order, retaining the original vertex indices.
    for output in [&mut mesh, &mut paged_mesh] {
        output.triangles.sort_by_key(|t| (t.source_face, t.split));
    }
    assert_eq!(paged_mesh, mesh);
}

/// An oppositely owned face on the same plane preserves all undirected
/// edge counts but reverses the oriented boundary along four edges.
#[test]
fn surface_mesh_rejects_a_reversed_boundary_face() {
    let mut grid = SparseVoxelGrid::new(frame());
    grid.set(
        VoxelAddress::new(2, [0; 3]).unwrap(),
        VoxelCell::material(MaterialRegionId(1)),
    )
    .unwrap();
    let mut faces = extract_exposed_faces(&grid).unwrap();
    let face = faces
        .iter_mut()
        .find(|f| f.side == hypervoxel::VoxelFaceSide::XPos)
        .unwrap();
    face.address = VoxelAddress::new(2, [1, 0, 0]).unwrap();
    face.side = hypervoxel::VoxelFaceSide::XNeg;
    face.cell_bounds = face.address.bounds(grid.frame()).unwrap();
    assert!(matches!(
        exact_voxel_surface_triangle_mesh_from_faces(&faces),
        Err(HypervoxelError::InvalidSourceGeometry { .. })
    ));
}

/// Readiness requires classifier and aggregate populations covering the same complete frame.
#[test]
fn a_partial_classifier_packet_cannot_certify_a_whole_frame() {
    let (_, mut report) = voxelize_exact_box(
        frame(),
        &ExactBox::new([r(1), r(1), r(1)], [r(3), r(3), r(3)]),
        MaterialRegionId(7),
        VoxelizationPolicy::conservative_cover(),
    )
    .unwrap();
    assert!(report.exact_topology_ready());
    let original = report.predicate_certificates.clone();
    report.predicate_certificates.outside_cells -= 1;
    assert!(!report.exact_topology_ready());
    report.predicate_certificates = original;
    report.aggregate.child_count -= 1;
    assert!(!report.exact_topology_ready());
}

/// Four independent native counters can sum beyond the host's index range.
#[test]
fn classifier_totals_preserve_every_native_count() {
    let counts = hypervoxel::VoxelPredicateCertificateReport::from_counts(
        usize::MAX,
        usize::MAX,
        usize::MAX,
        usize::MAX,
    );
    assert_eq!(counts.certified_cells(), 3 * usize::MAX as u128);
    assert_eq!(counts.classified_cells(), 4 * usize::MAX as u128);
    assert!(!counts.is_fully_certified());
}

/// Check source positions for invalid references and every nonfinite floating-point category.
#[test]
fn obj_preview_rejects_invalid_input_before_publishing_text() {
    let mut mesh = hypervoxel::LossyQuadMesh {
        vertices: vec![[0.0; 3]; 3],
        triangles: vec![[0, 1, 2], [0, 2, u32::MAX]],
    };
    assert_eq!(
        lossy_obj_from_quad_mesh(&mesh),
        Err(HypervoxelError::InvalidPreviewIndex {
            triangle_index: 1,
            vertex_index: u32::MAX,
            vertex_count: 3
        })
    );
    mesh.triangles.pop();
    for value in [f64::NAN, f64::NEG_INFINITY, f64::INFINITY] {
        mesh.vertices[2][1] = value;
        assert_eq!(
            lossy_obj_from_quad_mesh(&mesh),
            Err(HypervoxelError::NonFinitePreviewVertex {
                vertex_index: 2,
                axis: 1
            })
        );
    }
}

/// A fabricated address on a positive face must fail before computing its plane coordinate.
#[test]
fn greedy_patches_reject_invalid_address_arithmetic() {
    let face = hypervoxel::ExactVoxelFace {
        address: VoxelAddress {
            depth: 1,
            xyz: [u64::MAX, 0, 0],
        },
        side: hypervoxel::VoxelFaceSide::XPos,
        cell_bounds: VoxelAddress::root().bounds(&frame()).unwrap(),
    };
    assert_eq!(
        greedy_face_patches(&[face]),
        Err(HypervoxelError::AddressOverflow)
    );
}
