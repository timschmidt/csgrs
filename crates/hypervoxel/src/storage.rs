//! Minimal exact sparse-grid storage wrapper.
//!
//! This is intentionally the simple semantic map backend; the SVO-DAG backend
//! lives in `svo` behind the same exact cell/address contract.

use std::collections::BTreeMap;

use crate::{
    GridFrame, HypervoxelResult, OccupancyState, VoxelAddress, VoxelAggregateFacts, VoxelCell,
};

/// Sparse semantic grid over exact voxel addresses.
#[derive(Clone, Debug, PartialEq)]
pub struct SparseVoxelGrid {
    /// Geometry and maximum admissible level for all address keys.
    frame: GridFrame,
    /// Explicit nonempty cells ordered by depth and coordinates.
    cells: BTreeMap<VoxelAddress, VoxelCell>,
}

impl SparseVoxelGrid {
    /// Creates an empty grid.
    pub fn new(frame: GridFrame) -> Self {
        Self {
            frame,
            cells: BTreeMap::new(),
        }
    }

    /// Returns the grid frame.
    pub fn frame(&self) -> &GridFrame {
        &self.frame
    }

    /// Look up the exact address key. Absent entries return empty even if an
    /// ancestor at another depth has an explicit value.
    pub fn get(&self, address: VoxelAddress) -> HypervoxelResult<VoxelCell> {
        address.validate_in_frame(&self.frame)?;
        Ok(*self.cells.get(&address).unwrap_or(&VoxelCell::empty()))
    }

    /// Validate the address, then replace its value. Empty occupancy removes
    /// the key regardless of payload. Other cells are retained verbatim.
    pub fn set(&mut self, address: VoxelAddress, cell: VoxelCell) -> HypervoxelResult<()> {
        address.validate_in_frame(&self.frame)?;
        if cell.occupancy == OccupancyState::Empty {
            self.cells.remove(&address)
        } else {
            self.cells.insert(address, cell)
        };
        Ok(())
    }

    /// Returns aggregate facts over explicitly stored cells.
    ///
    /// Empty absent cells are not expanded; callers that need whole-grid facts
    /// should use finite-frame aggregate reports or an SVO-DAG aggregate.
    pub fn stored_aggregate(&self) -> VoxelAggregateFacts {
        VoxelAggregateFacts::from_cells(self.cells.values())
    }

    /// Iterates over explicitly stored non-empty cells in deterministic order.
    pub fn iter(&self) -> impl Iterator<Item = (&VoxelAddress, &VoxelCell)> {
        self.cells.iter()
    }

    /// Returns the number of explicitly stored non-empty cells.
    pub fn len(&self) -> usize {
        self.cells.len()
    }

    /// Returns whether no non-empty cells are stored.
    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }
}
