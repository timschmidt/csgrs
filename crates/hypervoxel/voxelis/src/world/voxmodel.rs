//! Positioned chunk sets with a shared node store and VTM payload interchange.

use std::{
    collections::HashMap,
    io::{self, Write},
    sync::Arc,
};

use super::bounds_volume;
use byteorder::{BigEndian, WriteBytesExt};
use glam::{IVec3, UVec3};
use parking_lot::RwLock;

use rustc_hash::{FxHashMap, FxHashSet};

#[cfg(feature = "memory_stats")]
use crate::interner::InternerStats;

use crate::{
    Lod, MaxDepth, VoxInterner, VoxelTrait,
    io::varint::encode_varint_u32,
    spatial::{
        VoxOpsBulkWrite, VoxOpsChunkConfig, VoxOpsChunkLocalContainer, VoxOpsConfig,
        VoxOpsSpatial3D,
    },
    world::{VoxChunk, voxchunk::serialize_chunk},
};

/// Signed chunk positions sharing one interner. Positions in the representable
/// nonnegative frame also belong to a local grid with exclusive upper bounds. Chunk roots carry one
/// reference apiece. Clear populated chunks before removing them directly
/// or dropping the model if another owner will continue using its interner.
pub struct VoxModel<T: VoxelTrait> {
    /// Finest subdivision level used when creating and replaying chunks.
    pub max_depth: MaxDepth,
    /// World-space edge length used to place newly created chunks.
    pub chunk_world_size: f32,
    /// Exclusive upper bounds of the nonnegative local grid, in chunks.
    pub world_bounds: IVec3,
    /// Map from signed chunk-grid coordinates to chunks placed at those coordinates.
    pub chunks: HashMap<IVec3, VoxChunk<T>>,
    /// Shared owner of the live node slots referred to by every chunk in this map.
    pub interner: Arc<RwLock<VoxInterner<T>>>,
}

/// Extend the local frame for sites whose exclusive upper corner fits in its
/// signed dimension fields. Other signed sites remain addressable by chunk key.
pub(super) fn including_position(bounds: IVec3, position: IVec3) -> IVec3 {
    if position.min_element() < 0 || position.max_element() == i32::MAX {
        return bounds;
    }
    bounds.max(position + IVec3::ONE)
}

/// Populate every site in the nonnegative half-open box with an empty chunk.
fn initialize_chunks<T: VoxelTrait>(
    max_depth: MaxDepth,
    chunk_world_size: f32,
    bounds: IVec3,
) -> HashMap<IVec3, VoxChunk<T>> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("initialize_chunks");

    let estimated_capacity = bounds_volume(bounds);
    if estimated_capacity == 0 {
        return HashMap::new();
    }

    let mut chunks = HashMap::with_capacity(estimated_capacity);

    for y in 0..bounds.y {
        for z in 0..bounds.z {
            for x in 0..bounds.x {
                chunks.insert(
                    IVec3::new(x, y, z),
                    VoxChunk::with_position(chunk_world_size, max_depth, x, y, z),
                );
            }
        }
    }

    chunks
}

impl<T: VoxelTrait> VoxModel<T> {
    /// Create an empty sparse model and allocate a node pool from the byte budget.
    /// See [`VoxInterner::with_memory_budget`] for slot limits and panics.
    /// Edits target a chunk in local coordinates. Drop the write guard
    /// before [clearing the model](Self::clear), which locks the same store.
    ///
    /// ```
    /// # #[cfg(feature = "numeric_voxel_impls")]
    /// # {
    /// use glam::IVec3;
    /// use voxelis::{MaxDepth, spatial::{VoxOpsRead, VoxOpsWrite}, world::VoxModel};
    ///
    /// let mut model = VoxModel::<u8>::empty(MaxDepth::new(2), 1.0, 4096);
    /// let store = model.get_interner();
    /// let chunk = model.get_or_create_chunk(IVec3::new(-1, 0, 0));
    /// let cell = IVec3::new(3, 0, 1);
    /// assert!(chunk.set(&mut store.write(), cell, 7));
    /// assert_eq!(chunk.get(&store.read(), cell), Some(7));
    /// model.clear();
    /// assert!(model.chunks.is_empty());
    /// # }
    /// ```
    pub fn empty(max_depth: MaxDepth, chunk_world_size: f32, memory_budget: usize) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::empty");

        let interner = Arc::new(RwLock::new(VoxInterner::with_memory_budget(memory_budget)));

        Self {
            max_depth,
            chunk_world_size,
            world_bounds: IVec3::ZERO,
            chunks: HashMap::default(),
            interner,
        }
    }

    /// Populate a 32 by 32 by 32 local grid with empty chunks in a new store.
    pub fn new(max_depth: MaxDepth, chunk_world_size: f32, memory_budget: usize) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::new");

        let interner = Arc::new(RwLock::new(VoxInterner::with_memory_budget(memory_budget)));
        let world_bounds = IVec3::new(32, 32, 32);
        let chunks = initialize_chunks(max_depth, chunk_world_size, world_bounds);

        Self {
            max_depth,
            chunk_world_size,
            world_bounds,
            chunks,
            interner,
        }
    }

    /// Populate the specified nonnegative half-open local box. A negative dimension or an
    /// unrepresentable dense volume panics.
    pub fn with_dimensions(
        max_depth: MaxDepth,
        chunk_world_size: f32,
        world_bounds: IVec3,
        memory_budget: usize,
    ) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::with_dimensions");

        println!(
            "Creating model with bounds {world_bounds:?}, chunk: {chunk_world_size}m depth: {max_depth}"
        );
        let interner = Arc::new(RwLock::new(VoxInterner::with_memory_budget(memory_budget)));
        let chunks = initialize_chunks(max_depth, chunk_world_size, world_bounds);

        Self {
            max_depth,
            chunk_world_size,
            world_bounds,
            chunks,
            interner,
        }
    }

    /// Access or insert a signed site. Sites with all axes in `0..i32::MAX`
    /// enlarge the local frame. Other positions remain signed sparse keys.
    pub fn get_or_create_chunk(&mut self, position: IVec3) -> &mut VoxChunk<T> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::get_or_create_chunk");

        self.world_bounds = including_position(self.world_bounds, position);
        self.chunks.entry(position).or_insert_with(|| {
            VoxChunk::with_position(
                self.chunk_world_size,
                self.max_depth,
                position.x,
                position.y,
                position.z,
            )
        })
    }

    /// Clone the shared lock handle used for inspecting and editing this model’s nodes.
    pub fn get_interner(&self) -> Arc<RwLock<VoxInterner<T>>> {
        self.interner.clone()
    }

    /// Release one reference per chunk root and reset local dimensions to zero. The caller must
    /// release any guard held on this interner before calling.
    pub fn clear(&mut self) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::clear");

        let mut store = self.interner.write();
        for chunk in self.chunks.values_mut() {
            chunk.clear(&mut store);
        }
        self.chunks.clear();
        self.world_bounds = IVec3::ZERO;
    }

    /// Replace the grid with empty chunks after validating and allocating its new dimensions.
    /// Acquires the interner write lock while releasing old roots.
    pub fn resize(&mut self, bounds: IVec3) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::resize");

        let chunks = initialize_chunks(self.max_depth, self.chunk_world_size, bounds);
        self.clear();
        self.world_bounds = bounds;
        self.chunks = chunks;
    }

    /// Return the local bounding-box volume, including absent sites. Panics on invalid
    /// dimensions or host-sized overflow.
    pub fn get_bounds_size(&self) -> usize {
        bounds_volume(self.world_bounds)
    }

    /// Test membership in the half-open nonnegative local grid, independently of occupancy.
    pub fn is_position_in_bounds(&self, position: IVec3) -> bool {
        position.x >= 0
            && position.x < self.world_bounds.x
            && position.y >= 0
            && position.y < self.world_bounds.y
            && position.z >= 0
            && position.z < self.world_bounds.z
    }

    #[cfg(feature = "memory_stats")]
    /// Snapshot the shared store’s instrumentation under its read lock.
    pub fn interner_stats(&self) -> InternerStats {
        self.interner.read().stats()
    }

    /// Append a VTM payload for the nodes reachable from these chunks. Leaves precede branches
    /// in slot order and chunks follow lexicographic coordinate order. File IDs are local to
    /// this payload. Duplicate chunk placements panic before appending bytes. Scratch
    /// space grows with the reachable graph and chunk count.
    pub fn serialize(&self, data: &mut Vec<u8>) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::serialize");

        let interner = self.interner.read();
        let mut chunks = self.chunks.values().collect::<Vec<_>>();
        chunks.sort_unstable_by_key(|chunk| chunk.position_3d().to_array());
        assert!(
            chunks
                .windows(2)
                .all(|pair| pair[0].position_3d() != pair[1].position_3d()),
            "duplicate VTM chunk position"
        );
        let chunk_count = u32::try_from(chunks.len()).expect("VTM chunk count exceeds u32");
        let mut pending: Vec<_> = chunks.iter().map(|chunk| chunk.get_root_id()).collect();
        let mut seen = FxHashSet::default();
        let mut leaf_patterns = Vec::new();
        let mut branch_patterns = Vec::new();
        while let Some(id) = pending.pop() {
            if id.is_empty() || !seen.insert(id) {
                continue;
            }
            if id.is_leaf() {
                leaf_patterns.push(id);
            } else {
                branch_patterns.push(id);
                pending.extend(
                    interner
                        .get_children_ref(&id)
                        .iter()
                        .copied()
                        .filter(|c| !c.is_empty()),
                );
            }
        }
        leaf_patterns.sort_unstable_by_key(|id| id.index());
        branch_patterns.sort_unstable_by_key(|id| id.index());
        let mut id_map = FxHashMap::default();
        id_map.insert(0, 0);
        for (i, id) in leaf_patterns.iter().chain(&branch_patterns).enumerate() {
            id_map.insert(
                id.index(),
                u32::try_from(i + 1).expect("VTM pattern count exceeds u32"),
            );
        }
        let mut writer = std::io::BufWriter::new(data);

        writer
            .write_u32::<BigEndian>(leaf_patterns.len() as u32)
            .unwrap();
        for id in leaf_patterns.iter() {
            let new_id = *id_map.get(&id.index()).unwrap();
            let new_id_bytes = encode_varint_u32(new_id);
            writer.write_all(&new_id_bytes).unwrap();
            let value = interner.get_value(id);
            value.write_as_be(&mut writer).unwrap();
        }

        writer
            .write_u32::<BigEndian>(branch_patterns.len() as u32)
            .unwrap();
        for id in branch_patterns.iter() {
            let new_id = *id_map.get(&id.index()).unwrap();
            let new_id_bytes = encode_varint_u32(new_id);
            writer.write_all(&new_id_bytes).unwrap();
            writer.write_u8(id.mask()).unwrap();
            let branch = interner.get_children_ref(id);
            for child in branch.iter() {
                if child.is_empty() {
                    continue;
                }
                let new_id = *id_map.get(&child.index()).unwrap();
                let new_id_bytes = encode_varint_u32(new_id);
                writer.write_all(&new_id_bytes).unwrap();
            }
            let branch_lod_value = interner.get_value(id);
            branch_lod_value.write_as_be(&mut writer).unwrap();
        }

        writer.write_u32::<BigEndian>(chunk_count).unwrap();
        for chunk in chunks {
            serialize_chunk(chunk, &id_map, &mut writer);
        }
    }

    /// Merge a complete VTM payload, panicking on decoding or node-pool errors.
    /// Use [`Self::read_payload`] to handle those outcomes.
    pub fn deserialize(&mut self, data: &[u8]) {
        self.read_payload(data).unwrap();
    }

    /// Validate a complete payload and merge its chunks into this model's interner.
    /// Incoming positions replace their prior roots. Other positions survive.
    /// Invalid graphs, depth or aggregate disagreements and incomplete records
    /// fail before installation. A full node pool returns `OutOfMemory` after
    /// releasing staged roots. A saturated u32 reference count returns `Other`.
    /// These errors preserve the live chunk roots. Allocation statistics and recycled
    /// generations can advance during rollback. Parsing tables and chunk maps use
    /// additional heap storage. The caller must release guards on the destination store.
    pub fn read_payload(&mut self, data: &[u8]) -> io::Result<()> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::read_payload");
        super::payload::Payload::read(data)?.install(self)
    }
}

impl<T: VoxelTrait> VoxOpsConfig for VoxModel<T> {
    /// Reduce the finest depth by the requested LOD, saturating at zero.
    fn max_depth(&self, lod: Lod) -> MaxDepth {
        self.max_depth.for_lod(lod)
    }

    /// Return the power-of-two cell count on a reduced chunk edge.
    fn voxels_per_axis(&self, lod: Lod) -> u32 {
        1 << self.max_depth.for_lod(lod).max()
    }
}

impl<T: VoxelTrait> VoxOpsChunkConfig for VoxModel<T> {
    /// Return exclusive local axis lengths in chunks.
    fn chunk_dimensions(&self) -> UVec3 {
        self.world_bounds.as_uvec3()
    }

    /// Return the stored edge length in world units.
    fn chunk_size(&self) -> f32 {
        self.chunk_world_size
    }

    /// Scale the chunk edge length by the reciprocal cell count at this LOD.
    fn voxel_size(&self, lod: Lod) -> f32 {
        1.0 / self.voxels_per_axis(lod) as f32 * self.chunk_world_size
    }
}

impl<T: VoxelTrait> VoxOpsChunkLocalContainer<T> for VoxModel<T> {
    /// Test whether an unsigned coordinate has a corresponding signed chunk key.
    fn has_local_chunk(&self, position: UVec3) -> bool {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::has_local_chunk");

        if position.max_element() > i32::MAX as u32 {
            return false;
        }
        let position = position.as_ivec3();
        self.chunks.contains_key(&position)
    }

    /// Borrow the chunk at a representable unsigned position, if present.
    fn local_chunk(&self, position: UVec3) -> Option<&VoxChunk<T>> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::chunk");

        if position.max_element() > i32::MAX as u32 {
            return None;
        }
        let position = position.as_ivec3();
        self.chunks.get(&position)
    }

    /// Borrow the chunk mutably at a representable unsigned position, if present.
    fn local_chunk_mut(&mut self, position: UVec3) -> Option<&mut VoxChunk<T>> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("VoxModel::chunk_mut");

        if position.max_element() > i32::MAX as u32 {
            return None;
        }
        let position = position.as_ivec3();
        self.chunks.get_mut(&position)
    }
}
