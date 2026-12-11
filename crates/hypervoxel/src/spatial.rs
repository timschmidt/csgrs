//! Spatial aggregate facts for sparse voxel grids.
//!
//! Occupancy aggregates say what is known about cell values. Spatial aggregate
//! facts say where those values live: exact enclosing bounds, root child
//! presence, and stored-cell counts. These facts remain structured object data
//! instead of being inferred later from a lossy mesh, preview, or
//! floating-point bounding box.

use hyperreal::{CertifiedRealOrdering, Real};

use crate::{ExactAabb3, HypervoxelError, HypervoxelResult, SparseVoxelGrid, VoxelAddress};

/// Exact spatial facts for a sparse grid or aggregate region.
#[derive(Clone, Debug, PartialEq)]
pub struct VoxelSpatialAggregateFacts {
    /// Number of explicitly stored non-empty cells.
    pub stored_cells: usize,
    /// Whether at least one non-empty cell contributed spatial evidence.
    ///
    /// Empty sparse grids can be represented exactly as empty aggregates, but
    /// they do not provide an enclosing object bound. Callers must not infer
    /// exact spatial support from the absence of stored cells.
    pub has_spatial_evidence: bool,
    /// Root-octant child presence mask.
    pub child_presence_mask: u8,
    /// Exact enclosing AABB of stored non-empty cells, if any.
    pub exact_bounds: Option<ExactAabb3>,
    /// Whether the spatial bounds packet is exact and complete.
    ///
    /// Empty sparse grids have no enclosing AABB and are not bounds-ready;
    /// their absence is represented by [`Self::has_spatial_evidence`] instead
    /// of by a vacuous bounding box convention.
    pub exact_bounds_ready: bool,
}

impl VoxelSpatialAggregateFacts {
    /// Enclose all retained address boxes, including cells with unknown or
    /// contradictory contents. An undecided extremum comparison fails the bound.
    pub fn from_grid(grid: &SparseVoxelGrid) -> HypervoxelResult<Self> {
        let mut stored_cells = 0_usize;
        let mut child_presence_mask = 0_u8;
        let mut exact_bounds: Option<ExactAabb3> = None;

        for (address, _) in grid.iter() {
            stored_cells += 1;
            child_presence_mask |= root_child_bit(*address);
            let bounds: ExactAabb3 = address.bounds(grid.frame())?.into();
            exact_bounds = Some(match exact_bounds {
                Some(current) => union_aabb(&current, &bounds)?,
                None => bounds,
            });
        }

        let has_spatial_evidence = stored_cells > 0;
        let exact_bounds_ready = has_spatial_evidence && exact_bounds.is_some();

        Ok(Self {
            stored_cells,
            has_spatial_evidence,
            child_presence_mask,
            exact_bounds,
            exact_bounds_ready,
        })
    }

    /// Returns whether the root octant is present in this aggregate.
    pub fn has_child(&self, child_index: u8) -> bool {
        child_index < 8 && (self.child_presence_mask & (1 << child_index)) != 0
    }
}

/// Select the first octant from the high coordinate bits. The root spans all eight.
fn root_child_bit(address: VoxelAddress) -> u8 {
    if address.depth == 0 {
        return 0b1111_1111;
    }
    let level = address.depth - 1;
    let x = ((address.xyz[0] >> level) & 1) as u8;
    let y = ((address.xyz[1] >> level) & 1) as u8;
    let z = ((address.xyz[2] >> level) & 1) as u8;
    1 << (x | (y << 1) | (z << 2))
}

/// Combine coordinate extrema in axis order, propagating the first undecided comparison.
fn union_aabb(left: &ExactAabb3, right: &ExactAabb3) -> HypervoxelResult<ExactAabb3> {
    let mut min = left.min.clone();
    let mut max = left.max.clone();
    for axis in 0..3 {
        if certified_cmp(&right.min[axis], &min[axis])? == std::cmp::Ordering::Less {
            min[axis] = right.min[axis].clone();
        }
        if certified_cmp(&right.max[axis], &max[axis])? == std::cmp::Ordering::Greater {
            max[axis] = right.max[axis].clone();
        }
    }
    Ok(ExactAabb3 { min, max })
}

/// Limit scalar refinement to exponent −128 and identify a refused spatial bound.
fn certified_cmp(left: &Real, right: &Real) -> HypervoxelResult<std::cmp::Ordering> {
    match left.certified_cmp_until(right, -128) {
        CertifiedRealOrdering::Known { ordering, .. } => Ok(ordering),
        CertifiedRealOrdering::Unknown { .. } => Err(HypervoxelError::UnknownScalarOrdering {
            field: "spatial aggregate bounds",
        }),
    }
}
