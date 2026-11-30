//! Hyper-owned sparse voxel octree DAG storage.
//!
//! `voxelis` remains the performance seed for a production SVO-DAG backend.
//! This module establishes the exact semantic contract first: nodes are
//! interned by value, edits path-copy through integer addresses, and every
//! branch carries conservative aggregate facts. Geometric objects preserve
//! facts rather than reducing every decision to scalar approximation.

use rustc_hash::FxHashMap;

use crate::{
    AggregateCertainty, GridFrame, HypervoxelError, HypervoxelResult, MaterialRegionId,
    OccupancyState, SparseVoxelGrid, VoxelAddress, VoxelAggregateFacts, VoxelCell,
    VoxelOccupancyInterval, VoxelPayload,
};

/// Interned SVO node identifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SvoNodeId(
    /// Slot in the owning grid's node array.
    pub u32,
);

impl SvoNodeId {
    /// Maps an allocated slot to its compact ID, reporting exhaustion before an ID can alias.
    fn from_slot(slot: usize) -> HypervoxelResult<Self> {
        u32::try_from(slot)
            .map(Self)
            .map_err(|_| HypervoxelError::SvoNodeLimit)
    }
}

/// Structural interning key scoped to one grid. Leaf depth determines its logical volume.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
enum SvoNodeKey {
    /// Uniform subtree identified by its complete cell and height.
    Leaf {
        /// Occupancy and payload shared by the whole subtree.
        cell: VoxelCell,
        /// Number of subdivisions down to finest cells.
        remaining_depth: u8,
    },
    /// Eight ordered children determine the branch and its height.
    Branch(
        /// Child identifiers in octant order.
        [SvoNodeId; 8],
    ),
}

/// Subtree flag recording a boundary cell.
const AGGREGATE_HAS_BOUNDARY: u8 = 1 << 0;
/// Subtree flag recording mixed occupancy.
const AGGREGATE_HAS_MIXED: u8 = 1 << 1;
/// Subtree flag recording unknown occupancy.
const AGGREGATE_HAS_UNKNOWN: u8 = 1 << 2;
/// Subtree flag recording a lossy occupancy or payload.
const AGGREGATE_HAS_LOSSY: u8 = 1 << 3;

/// Sorted material-region summary optimized for the overwhelmingly common
/// zero- and one-material cases. A full set is allocated only when a subtree
/// actually crosses material regions.
#[derive(Clone, Debug, PartialEq, Eq)]
enum SvoMaterialRegions {
    /// No material-region payloads occur below this node.
    None,
    /// One distinct identifier fits inline.
    One(
        /// Sole material-region identifier.
        MaterialRegionId,
    ),
    /// Two or more distinct identifiers in ascending order.
    Many(
        /// Deduplicated material list shared by every reference to the node.
        Box<[MaterialRegionId]>,
    ),
}

impl SvoMaterialRegions {
    /// Count distinct material identifiers in the summary.
    fn len(&self) -> usize {
        match self {
            Self::None => 0,
            Self::One(_) => 1,
            Self::Many(regions) => regions.len(),
        }
    }

    /// Merge identifiers into an already sorted unique list, preserving its ordering.
    fn insert_into(&self, regions: &mut Vec<MaterialRegionId>) {
        let source: &[MaterialRegionId] = match self {
            Self::None => &[],
            Self::One(region) => std::slice::from_ref(region),
            Self::Many(regions) => regions,
        };
        for region in source {
            if let Err(index) = regions.binary_search(region) {
                regions.insert(index, *region);
            }
        }
    }

    /// Choose inline or boxed storage for a sorted, duplicate-free list.
    fn from_sorted(regions: Vec<MaterialRegionId>) -> Self {
        match regions.as_slice() {
            [] => Self::None,
            [region] => Self::One(*region),
            _ => Self::Many(regions.into_boxed_slice()),
        }
    }

    /// Materialize the public ordered set of all retained material identifiers.
    fn to_set(&self) -> std::collections::BTreeSet<MaterialRegionId> {
        match self {
            Self::None => std::collections::BTreeSet::new(),
            Self::One(region) => std::iter::once(*region).collect(),
            Self::Many(regions) => regions.iter().copied().collect(),
        }
    }
}

/// Compact exact aggregate stored beside each physical DAG node.
///
/// Public aggregate packets contain two materialized [`hyperreal::Real`]
/// bounds and a `BTreeSet`. Those are appropriate at API boundaries, but
/// storing them on every node dominates the octree payload. The SVO keeps the
/// sufficient integer statistics and flags instead and materializes the rich
/// packet once for the current root.
#[derive(Clone, Debug, PartialEq, Eq)]
struct SvoAggregate {
    /// Lower count of occupied finest cells.
    definite_filled_cells: u64,
    /// Upper count including boundary, mixed, unknown and lossy cells.
    possible_occupied_cells: u64,
    /// Distinct material identifiers observed in payloads.
    material_regions: SvoMaterialRegions,
    /// Union of boundary, mixed, unknown and lossy evidence.
    flags: u8,
    /// Height determining the total represented finest-cell count.
    remaining_depth: u8,
}

impl SvoAggregate {
    /// Scale one occupancy classification to every finest cell covered by the leaf.
    fn from_uniform_cell(remaining_depth: u8, cell: &VoxelCell) -> Self {
        let total_cells = logical_leaf_cells(remaining_depth);
        let mut flags = 0;
        flags |= u8::from(cell.occupancy == OccupancyState::Boundary) * AGGREGATE_HAS_BOUNDARY;
        flags |= u8::from(cell.occupancy == OccupancyState::Mixed) * AGGREGATE_HAS_MIXED;
        flags |= u8::from(cell.occupancy == OccupancyState::Unknown) * AGGREGATE_HAS_UNKNOWN;
        flags |= u8::from(
            cell.occupancy == OccupancyState::LossyAdapterValue
                || matches!(cell.payload, VoxelPayload::LossyAdapterValue(_)),
        ) * AGGREGATE_HAS_LOSSY;
        let material_regions = match cell.payload {
            VoxelPayload::MaterialRegion(region) => SvoMaterialRegions::One(region),
            _ => SvoMaterialRegions::None,
        };
        let definite_filled_cells =
            u64::from(cell.occupancy == OccupancyState::Filled) * total_cells;
        let possible_occupied_cells = u64::from(matches!(
            cell.occupancy,
            OccupancyState::Filled
                | OccupancyState::Boundary
                | OccupancyState::Mixed
                | OccupancyState::Unknown
                | OccupancyState::LossyAdapterValue
        )) * total_cells;
        Self {
            definite_filled_cells,
            possible_occupied_cells,
            material_regions,
            flags,
            remaining_depth,
        }
    }

    /// Sum child occupancies with spatial multiplicity and union their material and uncertainty flags.
    fn from_aggregates<'a>(facts: impl IntoIterator<Item = &'a Self>, remaining_depth: u8) -> Self {
        let mut definite_filled_cells = 0;
        let mut possible_occupied_cells = 0;
        let mut material_regions = Vec::new();
        let mut flags = 0;

        for fact in facts {
            debug_assert_eq!(fact.remaining_depth + 1, remaining_depth);
            definite_filled_cells += fact.definite_filled_cells;
            possible_occupied_cells += fact.possible_occupied_cells;
            fact.material_regions.insert_into(&mut material_regions);
            flags |= fact.flags;
            if fact.has_mixed() || !(fact.all_empty() || fact.all_filled()) {
                flags |= AGGREGATE_HAS_MIXED;
            }
        }

        Self {
            definite_filled_cells,
            possible_occupied_cells,
            material_regions: SvoMaterialRegions::from_sorted(material_regions),
            flags,
            remaining_depth,
        }
    }

    /// Count the finest cells represented by this subtree height.
    fn child_count(&self) -> u64 {
        logical_leaf_cells(self.remaining_depth)
    }

    /// Test whether the upper occupied-cell count is zero.
    fn all_empty(&self) -> bool {
        self.possible_occupied_cells == 0
    }

    /// Test whether every represented finest cell is definitely filled.
    fn all_filled(&self) -> bool {
        self.definite_filled_cells == self.child_count()
    }

    /// Read the retained mixed-state flag propagated from child evidence.
    fn has_mixed(&self) -> bool {
        self.flags & AGGREGATE_HAS_MIXED != 0
    }

    /// Classify a branch query from its aggregate, preserving lossy and unknown outcomes first.
    fn conservative_occupancy(&self) -> OccupancyState {
        if self.flags & AGGREGATE_HAS_LOSSY != 0 {
            OccupancyState::LossyAdapterValue
        } else if self.flags & AGGREGATE_HAS_UNKNOWN != 0 {
            OccupancyState::Unknown
        } else if self.all_empty() {
            OccupancyState::Empty
        } else if self.all_filled() && self.material_regions.len() <= 1 {
            OccupancyState::Filled
        } else if self.flags & AGGREGATE_HAS_BOUNDARY != 0 {
            OccupancyState::Boundary
        } else {
            OccupancyState::Mixed
        }
    }

    /// Materialize exact occupancy bounds, material identifiers and the inherited certainty.
    fn to_public(&self) -> VoxelAggregateFacts {
        let child_count = self.child_count();
        let certainty = aggregate_certainty(child_count, self.flags);
        VoxelAggregateFacts {
            child_count,
            all_empty: self.all_empty(),
            all_filled: self.all_filled(),
            has_boundary: self.flags & AGGREGATE_HAS_BOUNDARY != 0,
            has_mixed: self.has_mixed(),
            has_unknown: self.flags & AGGREGATE_HAS_UNKNOWN != 0,
            has_lossy: self.flags & AGGREGATE_HAS_LOSSY != 0,
            material_regions: self.material_regions.to_set(),
            occupancy_interval: VoxelOccupancyInterval::from_logical_counts(
                child_count,
                self.definite_filled_cells,
                self.possible_occupied_cells,
                certainty,
            )
            .expect("SVO subtree counts partition the frame"),
            certainty,
        }
    }
}

/// Classify a nonempty count by loss, uncertainty, boundary or mixed evidence before exact occupancy.
fn aggregate_certainty(child_count: u64, flags: u8) -> AggregateCertainty {
    if child_count == 0 {
        AggregateCertainty::Unknown
    } else if flags & AGGREGATE_HAS_LOSSY != 0 {
        AggregateCertainty::Lossy
    } else if flags & AGGREGATE_HAS_UNKNOWN != 0 {
        AggregateCertainty::Unknown
    } else if flags & (AGGREGATE_HAS_BOUNDARY | AGGREGATE_HAS_MIXED) != 0 {
        AggregateCertainty::Certified
    } else {
        AggregateCertainty::Exact
    }
}

/// Interned physical node and its compact occupancy summary.
#[derive(Clone, Debug, PartialEq, Eq)]
enum SvoNode {
    /// Uniform payload over the entire subtree.
    Leaf {
        /// Value returned at any finer address covered by this node.
        cell: VoxelCell,
        /// Integer occupancy and material facts for this complete subtree.
        aggregate: SvoAggregate,
    },
    /// Subdivision into eight ordered octants.
    Branch {
        /// Possibly shared descendants in octant order.
        children: [SvoNodeId; 8],
        /// Integer occupancy and material facts for this complete subtree.
        aggregate: SvoAggregate,
    },
}

impl SvoNode {
    /// Borrow this node’s stored summary without expanding its children.
    fn aggregate(&self) -> &SvoAggregate {
        match self {
            Self::Leaf { aggregate, .. } | Self::Branch { aggregate, .. } => aggregate,
        }
    }
}

/// Storage statistics for the semantic SVO-DAG backend.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SvoDagStats {
    /// Number of unique interned nodes.
    pub nodes: usize,
    /// Number of unique leaves.
    pub leaves: usize,
    /// Number of unique branches.
    pub branches: usize,
}

/// Exact semantic sparse voxel octree with DAG interning.
#[derive(Clone, Debug, PartialEq)]
pub struct SvoVoxelGrid {
    /// Metric frame and finest supported address depth.
    frame: GridFrame,
    /// Append-only physical node array including nodes retained from earlier root versions.
    nodes: Vec<SvoNode>,
    /// Structural keys mapped to stable slots within this grid.
    interned: FxHashMap<SvoNodeKey, SvoNodeId>,
    /// Current reachable subtree.
    root: SvoNodeId,
    /// Public facts materialized for the current root.
    root_aggregate: VoxelAggregateFacts,
}

impl SvoVoxelGrid {
    /// Create an empty grid with one uniform leaf at any admitted frame depth.
    pub fn new(frame: GridFrame) -> Self {
        let frame_depth = frame.depth();
        let empty_cell = VoxelCell::empty();
        let mut grid = Self {
            frame,
            nodes: Vec::new(),
            interned: FxHashMap::default(),
            root: SvoNodeId(0),
            root_aggregate: SvoAggregate::from_uniform_cell(frame_depth, &empty_cell).to_public(),
        };
        let root = grid
            .intern_leaf(empty_cell, frame_depth)
            .expect("first node occupies slot zero");
        grid.root = root;
        grid
    }

    /// Compacts a sparse grid, building Morton-sorted finest cells in one pass or
    /// replaying mixed-depth edits in iteration order. Returns [`HypervoxelError::SvoNodeLimit`]
    /// if the distinct physical nodes exceed the compact ID space.
    pub fn from_sparse_grid(source: &SparseVoxelGrid) -> HypervoxelResult<Self> {
        let mut grid = Self::new(source.frame().clone());
        let mut non_finest_depth_cells = 0_usize;
        let mut entries = Vec::with_capacity(source.len());

        for (address, cell) in source.iter() {
            entries.push((*address, *cell));
            if address.depth != source.frame().depth() {
                non_finest_depth_cells += 1;
            }
        }

        if non_finest_depth_cells == 0 {
            entries.sort_unstable_by_key(|(address, _)| address.morton_code());
            grid.root = grid.build_finest_sparse_subtree(&entries, 0)?;
            grid.refresh_root_aggregate();
        } else {
            for (address, cell) in entries {
                grid.set(address, cell)?;
            }
        }
        Ok(grid)
    }

    /// Returns the grid frame.
    pub fn frame(&self) -> &GridFrame {
        &self.frame
    }

    /// Returns the root node id.
    pub fn root(&self) -> SvoNodeId {
        self.root
    }

    /// Returns root aggregate facts.
    pub fn aggregate(&self) -> &VoxelAggregateFacts {
        &self.root_aggregate
    }

    /// Bytes occupied by each node in the contiguous SVO node array, excluding
    /// the interning table and rare multi-material side allocations.
    pub const fn node_storage_stride_bytes() -> usize {
        std::mem::size_of::<SvoNode>()
    }

    /// Bytes occupied by the live contiguous SVO node array, excluding spare
    /// vector capacity, the interning table, and rare multi-material side
    /// allocations.
    pub fn node_storage_bytes(&self) -> usize {
        self.nodes.len() * Self::node_storage_stride_bytes()
    }

    /// Count all allocated interned nodes, including nodes superseded by edits.
    pub fn stats(&self) -> SvoDagStats {
        let mut stats = SvoDagStats {
            nodes: self.nodes.len(),
            ..SvoDagStats::default()
        };
        for node in &self.nodes {
            match node {
                SvoNode::Leaf { .. } => stats.leaves += 1,
                SvoNode::Branch { .. } => stats.branches += 1,
            }
        }
        stats
    }

    /// Materialize every nonempty finest-level cell. Returns [`HypervoxelError::AddressOverflow`]
    /// if the output count exceeds `usize::MAX`. A representable count can still require
    /// storage proportional to the full frame, even for a single uniform leaf.
    pub fn to_sparse_grid(&self) -> HypervoxelResult<SparseVoxelGrid> {
        usize::try_from(
            self.root_aggregate
                .occupancy_interval
                .possible_occupied_cells,
        )
        .map_err(|_| HypervoxelError::AddressOverflow)?;
        let mut sparse = SparseVoxelGrid::new(self.frame.clone());
        self.replay_node_to_sparse(self.root, [0, 0, 0], self.frame.depth(), &mut sparse)?;
        Ok(sparse)
    }

    /// Reads a cell from the SVO, returning exact empty for collapsed empty
    /// subtrees.
    pub fn get(&self, address: VoxelAddress) -> HypervoxelResult<VoxelCell> {
        address.validate_in_frame(&self.frame)?;
        let mut node_id = self.root;
        let mut current_depth = 0;
        loop {
            match self.node(node_id) {
                SvoNode::Leaf { cell, .. } => return Ok(*cell),
                SvoNode::Branch { children, .. } => {
                    if current_depth == address.depth {
                        let occupancy = self.node(node_id).aggregate().conservative_occupancy();
                        return Ok(VoxelCell {
                            occupancy,
                            payload: crate::VoxelPayload::Occupancy(occupancy),
                        });
                    }
                    let child = child_index(address, current_depth);
                    node_id = children[child as usize];
                    current_depth += 1;
                }
            }
        }
    }

    /// Replaces the addressed subtree by path-copying and interning changed nodes.
    /// An invalid address or exhausted physical node IDs leave the original grid intact.
    pub fn set(&mut self, address: VoxelAddress, cell: VoxelCell) -> HypervoxelResult<()> {
        address.validate_in_frame(&self.frame)?;
        let original_len = self.nodes.len();
        self.root = match self.set_recursive(self.root, address, 0, cell) {
            Ok(root) => root,
            Err(error) => {
                self.interned.retain(|_, id| (id.0 as usize) < original_len);
                self.nodes.truncate(original_len);
                return Err(error);
            }
        };
        self.refresh_root_aggregate();
        Ok(())
    }

    /// Resolve a node ID allocated by this grid.
    fn node(&self, id: SvoNodeId) -> &SvoNode {
        &self.nodes[id.0 as usize]
    }

    /// Materialize the public occupancy packet after replacing the root.
    fn refresh_root_aggregate(&mut self) {
        self.root_aggregate = self.node(self.root).aggregate().to_public();
    }

    /// Reuse an identical leaf of the same height or append its value and count summary.
    fn intern_leaf(&mut self, cell: VoxelCell, remaining_depth: u8) -> HypervoxelResult<SvoNodeId> {
        let key = SvoNodeKey::Leaf {
            cell,
            remaining_depth,
        };
        if let Some(id) = self.interned.get(&key) {
            return Ok(*id);
        }
        let id = SvoNodeId::from_slot(self.nodes.len())?;
        let aggregate = SvoAggregate::from_uniform_cell(remaining_depth, &cell);
        self.nodes.push(SvoNode::Leaf { cell, aggregate });
        self.interned.insert(key, id);
        Ok(id)
    }

    /// Collapse eight equal uniform children, otherwise reuse or append the ordered branch.
    fn intern_branch(
        &mut self,
        children: [SvoNodeId; 8],
        remaining_depth: u8,
    ) -> HypervoxelResult<SvoNodeId> {
        if children.iter().all(|child| *child == children[0])
            && let SvoNode::Leaf { cell, .. } = self.node(children[0])
        {
            return self.intern_leaf(*cell, remaining_depth);
        }

        let key = SvoNodeKey::Branch(children);
        if let Some(id) = self.interned.get(&key) {
            return Ok(*id);
        }
        let id = SvoNodeId::from_slot(self.nodes.len())?;
        let aggregate = SvoAggregate::from_aggregates(
            children.iter().map(|child| self.node(*child).aggregate()),
            remaining_depth,
        );
        self.nodes.push(SvoNode::Branch {
            children,
            aggregate,
        });
        self.interned.insert(key, id);
        Ok(id)
    }

    /// Partition a Morton-sorted finest-level slice at octant boundaries and intern its subtree.
    fn build_finest_sparse_subtree(
        &mut self,
        entries: &[(VoxelAddress, VoxelCell)],
        current_depth: u8,
    ) -> HypervoxelResult<SvoNodeId> {
        let remaining_depth = self.frame.depth() - current_depth;
        if entries.is_empty() {
            return self.intern_leaf(VoxelCell::empty(), remaining_depth);
        }
        if remaining_depth == 0 {
            debug_assert_eq!(entries.len(), 1);
            return self.intern_leaf(entries[0].1, 0);
        }

        let mut boundaries = [0_usize; 9];
        let mut cursor = 0_usize;
        for child in 0..8_u8 {
            boundaries[usize::from(child)] = cursor;
            while cursor < entries.len() && child_index(entries[cursor].0, current_depth) == child {
                cursor += 1;
            }
        }
        boundaries[8] = cursor;
        debug_assert_eq!(cursor, entries.len());
        let mut children = [SvoNodeId(0); 8];
        for child in 0..8 {
            children[child] = self.build_finest_sparse_subtree(
                &entries[boundaries[child]..boundaries[child + 1]],
                current_depth + 1,
            )?;
        }
        self.intern_branch(children, remaining_depth)
    }

    /// Copy the path to a replacement cell, expanding uniform leaves one level where needed.
    fn set_recursive(
        &mut self,
        node_id: SvoNodeId,
        address: VoxelAddress,
        current_depth: u8,
        cell: VoxelCell,
    ) -> HypervoxelResult<SvoNodeId> {
        if current_depth == address.depth {
            return self.intern_leaf(cell, self.frame.depth() - current_depth);
        }

        let remaining_child_depth = self.frame.depth() - current_depth - 1;
        let mut children = match self.node(node_id) {
            SvoNode::Leaf { cell, .. } => {
                let cell = *cell;
                [self.intern_leaf(cell, remaining_child_depth)?; 8]
            }
            SvoNode::Branch { children, .. } => *children,
        };
        let child = child_index(address, current_depth);
        children[child as usize] =
            self.set_recursive(children[child as usize], address, current_depth + 1, cell)?;
        self.intern_branch(children, self.frame.depth() - current_depth)
    }

    /// Skip empty leaves and expand nonempty descendants at their finest-level origins.
    fn replay_node_to_sparse(
        &self,
        node_id: SvoNodeId,
        origin: [u64; 3],
        remaining_depth: u8,
        sparse: &mut SparseVoxelGrid,
    ) -> HypervoxelResult<()> {
        match self.node(node_id) {
            SvoNode::Leaf { cell, .. } => {
                if cell.occupancy == OccupancyState::Empty {
                    return Ok(());
                }
                replay_leaf_block(sparse, self.frame.depth(), origin, remaining_depth, *cell)
            }
            SvoNode::Branch { children, .. } => {
                let child_remaining = remaining_depth - 1;
                let child_extent = 1_u64 << child_remaining;
                for child in 0..8_u8 {
                    let child_origin = [
                        origin[0] + child_extent * u64::from(child & 0b001),
                        origin[1] + child_extent * u64::from((child & 0b010) >> 1),
                        origin[2] + child_extent * u64::from((child & 0b100) >> 2),
                    ];
                    self.replay_node_to_sparse(
                        children[child as usize],
                        child_origin,
                        child_remaining,
                        sparse,
                    )?;
                }
                Ok(())
            }
        }
    }
}

/// Write the common cell at every finest-level coordinate in this aligned leaf block.
fn replay_leaf_block(
    sparse: &mut SparseVoxelGrid,
    frame_depth: u8,
    origin: [u64; 3],
    remaining_depth: u8,
    cell: VoxelCell,
) -> HypervoxelResult<()> {
    let extent = 1_u64 << remaining_depth;
    for z in origin[2]..origin[2] + extent {
        for y in origin[1]..origin[1] + extent {
            for x in origin[0]..origin[0] + extent {
                sparse.set(VoxelAddress::new(frame_depth, [x, y, z])?, cell)?;
            }
        }
    }
    Ok(())
}

/// Count logical finest cells. Valid subtree heights 0 through 21 require at most 2^63 cells.
fn logical_leaf_cells(remaining_depth: u8) -> u64 {
    1_u64 << (3 * remaining_depth)
}

/// Extract the next octant from an address deeper than the current level.
fn child_index(address: VoxelAddress, current_depth: u8) -> u8 {
    let shift = address.depth - current_depth - 1;
    let x = ((address.xyz[0] >> shift) & 1) as u8;
    let y = ((address.xyz[1] >> shift) & 1) as u8;
    let z = ((address.xyz[2] >> shift) & 1) as u8;
    x | (y << 1) | (z << 2)
}

/// Boundary of the physical node index, independent of the represented logical volume.
#[cfg(test)]
mod tests {
    use super::*;

    /// The first unrepresentable slot cannot alias the root's identifier.
    #[test]
    fn compact_id_preserves_the_last_slot_and_rejects_its_successor() {
        assert_eq!(
            SvoNodeId::from_slot(u32::MAX as usize),
            Ok(SvoNodeId(u32::MAX))
        );
        if let Some(next) = (u32::MAX as usize).checked_add(1) {
            assert_eq!(
                SvoNodeId::from_slot(next),
                Err(HypervoxelError::SvoNodeLimit)
            );
        }
    }
}
