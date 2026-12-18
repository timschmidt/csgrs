//! Conflicting public cell tags must survive storage and qualify every occupancy decision.

use hypervoxel::{
    AggregateCertainty, ChunkPagedSparseGrid, ChunkShape, GridFrame, MaterialRegionId,
    OccupancyState, QueryRegion, SparseVoxelGrid, SupportDirection, SvoVoxelGrid, VoxelAddress,
    VoxelAggregateFacts, VoxelCell, VoxelPayload, VoxelSpatialAggregateFacts,
    classify_chunk_paged_support_mask, classify_support_mask, extract_chunk_paged_exposed_faces,
    extract_exposed_faces, sample_manhattan_distance_field,
};

/// Exercise contradictions, uncertainty from either tag and both qualifications together.
#[test]
fn conflicting_cells_have_unit_width_occupancy_bounds_in_every_aggregate() {
    use OccupancyState::{Empty, Filled, LossyAdapterValue, Unknown};
    for (occupancy, payload, unknown, lossy) in [
        (Filled, VoxelPayload::Occupancy(Empty), true, false),
        (
            Empty,
            VoxelPayload::MaterialRegion(MaterialRegionId(9)),
            true,
            false,
        ),
        (Filled, VoxelPayload::Occupancy(Unknown), true, false),
        (
            Filled,
            VoxelPayload::Occupancy(LossyAdapterValue),
            false,
            true,
        ),
        (Unknown, VoxelPayload::LossyAdapterValue(87), true, true),
    ] {
        let cell = VoxelCell { occupancy, payload };
        let mut tree = SvoVoxelGrid::new(GridFrame::unit(1).unwrap());
        tree.set(VoxelAddress::root(), cell).unwrap();
        let replay = tree.to_sparse_grid().unwrap();
        assert_eq!(replay.len(), 8);
        assert_eq!(
            replay.get(VoxelAddress::root().child(7).unwrap()).unwrap(),
            cell
        );
        assert!(extract_exposed_faces(&replay).is_err());
        let mask =
            classify_support_mask(&replay, &replay, SupportDirection::new(2, 1).unwrap()).unwrap();
        assert_eq!(mask.lossy_cells, if lossy { 8 } else { 0 });
        assert_eq!(mask.unknown_cells, if lossy { 0 } else { 8 });
        let cells = [cell; 8];
        let expected = if lossy {
            AggregateCertainty::Lossy
        } else {
            AggregateCertainty::Unknown
        };
        for facts in [
            VoxelAggregateFacts::from_cells(&cells),
            VoxelAggregateFacts::from_explicit_cells_in_frame(8, &cells).unwrap(),
            VoxelAggregateFacts::from_uniform_cell(8, &cell),
            tree.aggregate().clone(),
            replay.stored_aggregate(),
        ] {
            assert_eq!(facts.certainty, expected, "{cell:?}");
            assert_eq!(facts.occupancy_interval.certainty, expected);
            assert_eq!((facts.has_unknown, facts.has_lossy), (unknown, lossy));
            assert!(!facts.all_filled && !facts.all_empty);
            assert_eq!(facts.occupancy_interval.total_cells, 8);
            assert_eq!(facts.occupancy_interval.definite_filled_cells, 0);
            assert_eq!(facts.occupancy_interval.possible_occupied_cells, 8);
            if let VoxelPayload::MaterialRegion(id) = payload {
                assert!(facts.material_regions.contains(&id));
            }
        }
    }
}

/// Preserve raw IDs across partitioning and compression while refusing a geometric shell or support proof.
#[test]
fn a_conflicting_empty_edit_retains_its_payload_until_a_canonical_erase() {
    let frame = GridFrame::unit(1).unwrap();
    let address = VoxelAddress::new(1, [0; 3]).unwrap();
    let other = VoxelAddress::new(1, [1, 0, 0]).unwrap();
    let cell = VoxelCell {
        occupancy: OccupancyState::Empty,
        payload: VoxelPayload::MaterialRegion(MaterialRegionId(17)),
    };
    let mut grid = SparseVoxelGrid::new(frame.clone());
    grid.set(address, cell).unwrap();
    assert_eq!(grid.get(address).unwrap(), cell);
    let tree = SvoVoxelGrid::from_sparse_grid(&grid).unwrap();
    assert_eq!(tree.get(address).unwrap(), cell);
    assert_eq!(
        tree.aggregate().occupancy_interval.possible_occupied_cells,
        1
    );
    assert_eq!(tree.to_sparse_grid().unwrap(), grid);
    assert!(extract_exposed_faces(&grid).is_err());
    let shape = ChunkShape::new(0).unwrap();
    let paged = ChunkPagedSparseGrid::from_sparse_grid(&grid, shape).unwrap();
    assert_eq!(paged.get(address).unwrap(), cell);
    assert!(extract_chunk_paged_exposed_faces(&paged).is_err());
    assert!(!paged.report().exact_payload_replay_ready);
    assert!(hypervoxel::sparse_exact_surface_triangle_mesh(&grid).is_err());
    assert!(hypervoxel::svo_exact_surface_triangle_mesh(&tree).is_err());
    assert!(hypervoxel::chunk_paged_exact_surface_triangle_mesh(&paged).is_err());
    let paged_component = paged.query_connected_component(address).unwrap();
    assert_eq!(paged_component.addresses, vec![address]);
    assert!(!paged_component.exact_component_ready);
    let component = grid.query_connected_component(address).unwrap();
    assert_eq!(component.addresses, vec![address]);
    assert!(!component.exact_component_ready);
    assert_eq!(
        VoxelSpatialAggregateFacts::from_grid(&grid)
            .unwrap()
            .stored_cells,
        1
    );
    let distance = sample_manhattan_distance_field(
        &grid,
        QueryRegion {
            depth: 1,
            min: [0; 3],
            max: [0; 3],
        },
    )
    .unwrap();
    assert_eq!(distance.samples[0].manhattan_distance, Some(0));
    assert!(!distance.exact_address_distance_ready);

    let mut target = SparseVoxelGrid::new(frame);
    target
        .set(other, VoxelCell::material(MaterialRegionId(3)))
        .unwrap();
    let paged_target = ChunkPagedSparseGrid::from_sparse_grid(&target, shape).unwrap();
    let direction = SupportDirection::new(0, -1).unwrap();
    for report in [
        classify_support_mask(&target, &grid, direction).unwrap(),
        classify_support_mask(&grid, &target, direction).unwrap(),
        classify_chunk_paged_support_mask(&paged_target, &paged, direction)
            .unwrap()
            .support,
        classify_chunk_paged_support_mask(&paged, &paged_target, direction)
            .unwrap()
            .support,
    ] {
        assert_eq!(report.unknown_cells, 1);
        assert!(!report.exact_support_mask_ready);
    }
    grid.set(address, VoxelCell::empty()).unwrap();
    assert!(grid.is_empty());
}

/// Distance sites and their qualification both belong to the level being sampled.
#[test]
fn off_level_sources_cannot_create_or_invalidate_distance_evidence() {
    let mut grid = SparseVoxelGrid::new(GridFrame::unit(1).unwrap());
    let coarse = VoxelAddress::root();
    let fine = coarse.child(0).unwrap();
    let material = VoxelCell::material(MaterialRegionId(7));
    grid.set(coarse, material).unwrap();
    let region = QueryRegion {
        depth: 1,
        min: [0; 3],
        max: [0; 3],
    };
    let absent = sample_manhattan_distance_field(&grid, region.clone()).unwrap();
    assert_eq!(absent.source_cells, 0);
    assert!(!absent.has_distance_source && !absent.exact_address_distance_ready);
    assert_eq!(absent.samples[0].manhattan_distance, None);
    grid.set(coarse, VoxelCell::unknown()).unwrap();
    grid.set(fine, material).unwrap();
    let present = sample_manhattan_distance_field(&grid, region).unwrap();
    assert_eq!(present.source_cells, 1);
    assert!(present.exact_address_distance_ready);
    assert_eq!(present.samples[0].manhattan_distance, Some(0));
}

/// Even empty grids must validate a raw support direction before reporting any classification.
#[test]
fn invalid_support_directions_are_rejected_before_both_traversals() {
    let grid = SparseVoxelGrid::new(GridFrame::unit(0).unwrap());
    let page = ChunkPagedSparseGrid::from_sparse_grid(&grid, ChunkShape::new(0).unwrap()).unwrap();
    for direction in [
        SupportDirection { axis: 3, sign: -1 },
        SupportDirection { axis: 0, sign: 0 },
    ] {
        assert_eq!(
            classify_support_mask(&grid, &grid, direction).unwrap_err(),
            hypervoxel::HypervoxelError::InvalidSupportDirection
        );
        assert_eq!(
            classify_chunk_paged_support_mask(&page, &page, direction).unwrap_err(),
            hypervoxel::HypervoxelError::InvalidSupportDirection
        );
    }
}

/// A mathematically valid depth-21 cube exceeds the host's dense vector capacity.
#[test]
fn unaddressable_dense_distance_field_returns_an_error() {
    let grid = SparseVoxelGrid::new(GridFrame::unit(21).unwrap());
    let error = sample_manhattan_distance_field(
        &grid,
        QueryRegion {
            depth: 21,
            min: [0; 3],
            max: [(1 << 21) - 1; 3],
        },
    )
    .unwrap_err();
    let expected = match usize::try_from(1_u64 << 63) {
        Ok(samples) => hypervoxel::HypervoxelError::DistanceFieldAllocation { samples },
        Err(_) => hypervoxel::HypervoxelError::AddressOverflow,
    };
    assert_eq!(error, expected);
}

/// Raw adjacency inputs must be validated before arithmetic or a frame-qualified report.
#[test]
fn neighbors_validate_depth_coordinates_and_the_owning_frame() {
    let grid = SparseVoxelGrid::new(GridFrame::unit(1).unwrap());
    let outside = VoxelAddress::new(2, [0; 3]).unwrap();
    use hypervoxel::{HypervoxelError, voxel_neighbors6};
    assert_eq!(
        grid.query_neighbors6(outside),
        Err(HypervoxelError::DepthOutsideFrame {
            depth: 2,
            frame_depth: 1
        })
    );
    assert_eq!(
        voxel_neighbors6(VoxelAddress {
            depth: 65,
            xyz: [0; 3]
        }),
        Err(HypervoxelError::DepthTooLarge {
            depth: 65,
            max_supported: 21
        })
    );
    assert_eq!(
        voxel_neighbors6(VoxelAddress {
            depth: 1,
            xyz: [u64::MAX; 3]
        }),
        Err(HypervoxelError::AddressOverflow)
    );
    assert!(voxel_neighbors6(VoxelAddress::root()).unwrap().is_empty());
    let last = VoxelAddress::new(21, [(1 << 21) - 1; 3]).unwrap();
    let adjacent = voxel_neighbors6(last).unwrap();
    assert_eq!(adjacent.len(), 3);
    for (axis, neighbor) in adjacent.iter().enumerate() {
        let mut expected = last;
        expected.xyz[axis] -= 1;
        assert_eq!(*neighbor, expected);
    }
}

/// Page visitation may permute target keys. Compare semantic rows in address
/// order and measure crossed boundaries on the lookup grid when chunk widths differ.
#[test]
fn support_rows_and_crossings_are_independent_of_target_chunk_width() {
    let mut target = SparseVoxelGrid::new(GridFrame::unit(2).unwrap());
    let support = SparseVoxelGrid::new(target.frame().clone());
    let material = VoxelCell::material(MaterialRegionId(2));
    for xyz in [[1, 0, 0], [0, 2, 0], [3, 2, 0]] {
        target
            .set(VoxelAddress::new(2, xyz).unwrap(), material)
            .unwrap();
    }
    let direction = SupportDirection::new(0, -1).unwrap();
    let expected = classify_support_mask(&target, &support, direction).unwrap();
    let lookup =
        ChunkPagedSparseGrid::from_sparse_grid(&support, ChunkShape::new(1).unwrap()).unwrap();
    for width in [0, 1, 2] {
        let paged =
            ChunkPagedSparseGrid::from_sparse_grid(&target, ChunkShape::new(width).unwrap())
                .unwrap();
        let report = classify_chunk_paged_support_mask(&paged, &lookup, direction).unwrap();
        assert_eq!(report.cross_page_support_probes, 0);
        assert_eq!(report.support, expected);
    }
}

/// The center of a filled 3×3×3 block is a site even though it has no exposed face.
/// An additional qualified site limits evidence even outside the query box.
#[test]
fn signed_storage_uses_site_distance_even_in_the_interior() {
    let mut grid = SparseVoxelGrid::new(GridFrame::unit(3).unwrap());
    let region = QueryRegion {
        depth: 3,
        min: [1, 1, 1],
        max: [4, 1, 1],
    };
    let sample = |grid: &SparseVoxelGrid| {
        hypervoxel::sample_signed_manhattan_distance_field(grid, region.clone()).unwrap()
    };
    grid.set(VoxelAddress::root(), VoxelCell::unknown())
        .unwrap();
    let empty = sample(&grid);
    assert_eq!(empty.samples.len(), 4);
    assert!(!empty.has_distance_source && !empty.exact_address_distance_ready);
    assert!(
        empty
            .samples
            .iter()
            .all(|s| s.signed_manhattan_distance.is_none() && !s.occupied)
    );
    for x in 0..3 {
        for y in 0..3 {
            for z in 0..3 {
                grid.set(
                    VoxelAddress::new(3, [x, y, z]).unwrap(),
                    VoxelCell::material(MaterialRegionId(7)),
                )
                .unwrap();
            }
        }
    }
    let block = sample(&grid);
    assert_eq!(block.source_cells, 27);
    assert!(block.exact_address_distance_ready && !block.continuous_sdf_ready);
    assert_eq!(block.samples.len(), 4);
    for (row, (x, distance)) in block.samples.iter().zip([(1, 0), (2, 0), (3, 1), (4, 2)]) {
        assert_eq!(row.address, VoxelAddress::new(3, [x, 1, 1]).unwrap());
        assert_eq!(row.signed_manhattan_distance, Some(distance));
        assert_eq!(row.occupied, x <= 2);
    }
    grid.set(
        VoxelAddress::new(3, [5, 1, 1]).unwrap(),
        VoxelCell::unknown(),
    )
    .unwrap();
    let qualified = sample(&grid);
    assert_eq!(qualified.source_cells, 28);
    assert!(!qualified.exact_address_distance_ready && !qualified.continuous_sdf_ready);
    assert_eq!(qualified.samples[3].signed_manhattan_distance, Some(1));
}
