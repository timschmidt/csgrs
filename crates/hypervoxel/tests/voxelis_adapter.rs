//! Voxelis byte cells as exact material IDs on a caller-supplied frame.
#![cfg(feature = "voxelis-adapter")]

use glam::IVec3;
use hypervoxel::{
    ChunkPagedSparseGrid, ChunkShape, GridFrame, HypervoxelError, LengthUnit, MaterialRegionId,
    VoxelAddress, VoxelCell, chunk_paged_exact_surface_triangle_mesh,
};
use proptest::prelude::*;
use voxelis::{
    MaxDepth, VoxInterner,
    spatial::{VoxOpsBulkWrite, VoxOpsWrite, VoxTree},
};

/// Recover three distinct byte values at their input integer coordinates.
#[test]
fn voxelis_storage_materializes_directly_into_chunk_pages() {
    let frame = GridFrame::unit(3).unwrap();
    let shape = ChunkShape::new(1).unwrap();
    let mut interner = VoxInterner::<u8>::with_memory_budget(16_384);
    let mut tree = VoxTree::<u8>::new(MaxDepth::new(3));
    let cells = [([0, 0, 0], 1_u8), ([2, 3, 4], 9_u8), ([7, 7, 7], 255_u8)];

    for (xyz, value) in cells {
        assert!(tree.set(&mut interner, IVec3::new(xyz[0], xyz[1], xyz[2]), value,));
    }

    let paged = ChunkPagedSparseGrid::from_voxelis_u8(&tree, &interner, frame, shape).unwrap();
    assert_eq!(paged.len(), cells.len());
    for (xyz, value) in cells {
        let address = VoxelAddress::new(3, xyz.map(|coordinate| coordinate as u64)).unwrap();
        assert_eq!(
            paged.get(address).unwrap(),
            VoxelCell::material(MaterialRegionId(u32::from(value)))
        );
    }
}

/// Reject an empty tree before traversal when the target depth differs.
#[test]
fn voxelis_storage_rejects_depth_mismatch() {
    let frame = GridFrame::unit(3).unwrap();
    let interner = VoxInterner::<u8>::with_memory_budget(4096);
    let tree = VoxTree::<u8>::new(MaxDepth::new(2));
    assert_eq!(
        ChunkPagedSparseGrid::from_voxelis_u8(&tree, &interner, frame, ChunkShape::new(2).unwrap()),
        Err(HypervoxelError::InvalidSourceGeometry {
            reason: "Voxelis tree depth does not match the target frame",
        })
    );
}

/// One material cell has eight lattice vertices and twelve indexed triangles.
#[test]
fn voxelis_storage_builds_a_direct_exact_surface_mesh() {
    let frame = GridFrame::unit(2).unwrap();
    let mut interner = VoxInterner::<u8>::with_memory_budget(4096);
    let mut tree = VoxTree::<u8>::new(MaxDepth::new(2));
    assert!(tree.set(&mut interner, IVec3::new(1, 1, 1), 4));

    let paged =
        ChunkPagedSparseGrid::from_voxelis_u8(&tree, &interner, frame, ChunkShape::new(1).unwrap())
            .unwrap();
    assert_eq!(paged.len(), 1);
    let surface = chunk_paged_exact_surface_triangle_mesh(&paged).unwrap();
    let source = VoxelAddress::new(2, [1, 1, 1]).unwrap();
    assert!(
        surface
            .triangles
            .iter()
            .all(|tri| tri.source_face.address == source)
    );
    assert_eq!(surface.vertices.len(), 8);
    assert_eq!(surface.triangles.len(), 12);
}

/// Successful empty storage is still usable when there are no faces to triangulate.
#[test]
fn empty_voxelis_storage_has_no_surface_mesh() {
    let frame = GridFrame::unit(2).unwrap();
    let interner = VoxInterner::<u8>::with_memory_budget(4096);
    let tree = VoxTree::<u8>::new(MaxDepth::new(2));
    let paged =
        ChunkPagedSparseGrid::from_voxelis_u8(&tree, &interner, frame, ChunkShape::new(1).unwrap())
            .unwrap();
    assert!(paged.is_empty());
    assert_eq!(
        chunk_paged_exact_surface_triangle_mesh(&paged),
        Err(HypervoxelError::InvalidSourceGeometry {
            reason: "surface contains no faces"
        })
    );
    assert_eq!(
        paged.get(VoxelAddress::new(2, [1, 1, 1]).unwrap()).unwrap(),
        VoxelCell::empty()
    );
}

/// One uniform root covers the entire finest lattice, including at depth
/// zero. Page edges do not create internal faces in the exterior mesh.
#[test]
fn uniform_root_expands_across_pages() {
    for depth in [0, 2] {
        let mut interner = VoxInterner::<u8>::with_memory_budget(4096);
        let mut tree = VoxTree::new(MaxDepth::new(depth));
        tree.fill(&mut interner, 17);
        let frame = GridFrame::new(
            [1.into(), 2.into(), 3.into()],
            [2.into(), 3.into(), 5.into()],
            depth,
            LengthUnit::Millimeter,
        )
        .unwrap();
        let shape = ChunkShape::new(1).unwrap();
        let grid =
            ChunkPagedSparseGrid::from_voxelis_u8(&tree, &interner, frame.clone(), shape).unwrap();
        assert_eq!(grid.frame(), &frame);
        assert_eq!(grid.shape(), shape);
        assert_eq!(grid.page_count(), if depth == 0 { 1 } else { 8 });
        let side = 1_u64 << depth;
        assert_eq!(grid.len() as u64, side.pow(3));
        for z in 0..side {
            for y in 0..side {
                for x in 0..side {
                    let key = VoxelAddress::new(depth, [x, y, z]).unwrap();
                    assert_eq!(
                        grid.get(key).unwrap(),
                        VoxelCell::material(MaterialRegionId(17))
                    );
                }
            }
        }
        let mesh = chunk_paged_exact_surface_triangle_mesh(&grid).unwrap();
        assert_eq!(mesh.triangles.len() as u64, 12 * side.pow(2));
        for triangle in mesh.triangles {
            let address = triangle.source_face.address;
            assert_eq!(address.depth, depth);
            assert!(address.xyz.iter().any(|&i| i == 0 || i == side - 1));
        }
    }
}

proptest! {
    /// Read a generated nonzero byte at a generated level-two coordinate.
    #[test]
    fn generated_leaf_values_round_trip_through_direct_materialization(
        x in 0_i32..4,
        y in 0_i32..4,
        z in 0_i32..4,
        value in 1_u8..=u8::MAX,
    ) {
        let frame = GridFrame::unit(2).unwrap();
        let mut interner = VoxInterner::<u8>::with_memory_budget(4096);
        let mut tree = VoxTree::<u8>::new(MaxDepth::new(2));
        prop_assert!(tree.set(&mut interner, IVec3::new(x, y, z), value));

        let paged = ChunkPagedSparseGrid::from_voxelis_u8(
            &tree,
            &interner,
            frame,
            ChunkShape::new(1).unwrap(),
        ).unwrap();
        let address = VoxelAddress::new(2, [x as u64, y as u64, z as u64]).unwrap();
        prop_assert_eq!(
            paged.get(address).unwrap(),
            VoxelCell::material(MaterialRegionId(u32::from(value)))
        );
    }
}
