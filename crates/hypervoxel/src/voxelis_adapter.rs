//! Import the finest cells of a Voxelis byte tree into a caller-supplied grid.

use glam::IVec3;
use voxelis::{
    Lod, VoxInterner,
    spatial::{VoxOpsConfig, VoxOpsRead, VoxTree},
};

use crate::{
    ChunkPagedSparseGrid, ChunkShape, GridFrame, HypervoxelError, HypervoxelResult,
    MaterialRegionId, SparseVoxelGrid, VoxelAddress, VoxelCell,
};

impl ChunkPagedSparseGrid {
    /// Import a Voxelis byte tree using its owning interner.
    ///
    /// The frame assigns coordinates to the imported cells. A depth mismatch
    /// returns [`HypervoxelError::InvalidSourceGeometry`] before traversal.
    /// Zero bytes stay implicit and each nonzero byte becomes a material ID
    /// at its finest-level address. An empty tree yields an empty grid.
    ///
    /// This scans all `8^depth` positions, including compressed leaves, then
    /// builds pages from a temporary sparse grid. Exactness applies to the
    /// imported cells. The grid retains no source or sampling history.
    /// Use [`crate::chunk_paged_exact_surface_triangle_mesh`] to validate and
    /// triangulate the exposed lattice surface separately.
    pub fn from_voxelis_u8(
        tree: &VoxTree<u8>,
        interner: &VoxInterner<u8>,
        frame: GridFrame,
        shape: ChunkShape,
    ) -> HypervoxelResult<Self> {
        let frame_depth = frame.depth();
        if tree.max_depth(Lod::new(0)).max() != frame_depth {
            return Err(HypervoxelError::InvalidSourceGeometry {
                reason: "Voxelis tree depth does not match the target frame",
            });
        }

        let cells_per_axis = checked_cells_per_axis(frame_depth)?;
        let mut sparse = SparseVoxelGrid::new(frame);
        for z in 0..cells_per_axis {
            for y in 0..cells_per_axis {
                for x in 0..cells_per_axis {
                    let value = tree
                        .get(interner, ivec3_from_xyz([x, y, z])?)
                        .unwrap_or_default();
                    if value != 0 {
                        sparse.set(
                            VoxelAddress::new(frame_depth, [x, y, z])?,
                            VoxelCell::material(MaterialRegionId(u32::from(value))),
                        )?;
                    }
                }
            }
        }

        Self::from_sparse_grid(&sparse, shape)
    }
}

/// Compute the finest-level width with a checked unsigned shift.
fn checked_cells_per_axis(depth: u8) -> HypervoxelResult<u64> {
    1_u64
        .checked_shl(u32::from(depth))
        .ok_or(HypervoxelError::AddressOverflow)
}

/// Check representability in the signed Voxelis index type before issuing a lookup.
fn ivec3_from_xyz(xyz: [u64; 3]) -> HypervoxelResult<IVec3> {
    Ok(IVec3::new(
        i32::try_from(xyz[0]).map_err(|_| HypervoxelError::AddressOverflow)?,
        i32::try_from(xyz[1]).map_err(|_| HypervoxelError::AddressOverflow)?,
        i32::try_from(xyz[2]).map_err(|_| HypervoxelError::AddressOverflow)?,
    ))
}
