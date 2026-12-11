//! VTM payload validation and installation into an existing model interner.

use std::io::{self, BufReader, Read};

use byteorder::{BigEndian, ReadBytesExt};
use glam::IVec3;
use rustc_hash::FxHashSet;

use super::{VoxChunk, VoxModel};
use crate::{
    BlockId, VoxInterner, VoxelTrait,
    interner::{InternError, MAX_ALLOWED_DEPTH},
    io::{consts::VTC_MAGIC, varint::decode_varint_u32_from_reader},
    spatial::VoxOpsBulkWrite,
};

/// File-local tables. Slot zero is empty, followed by leaves and then branches.
pub(super) struct Payload<T> {
    /// Serialized material for each slot, including the branch reduction to verify.
    values: Vec<T>,
    /// First ID with an octant table.
    first_branch: usize,
    /// Child IDs in octant order, with zero in each absent slot.
    branches: Vec<[u32; 8]>,
    /// Distinct chunk positions and their file-local roots.
    chunks: Vec<(IVec3, u32)>,
}

/// Report an inconsistency in the serialized model record.
fn invalid(reason: &'static str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, reason)
}

/// Read one bounded file-local pattern ID from the current stream position.
fn pattern_id(reader: &mut BufReader<&[u8]>) -> io::Result<u32> {
    decode_varint_u32_from_reader(reader).ok_or_else(|| invalid("invalid VTM pattern ID"))
}

impl<T: VoxelTrait> Payload<T> {
    /// Parse records incrementally. Declared counts alone never reserve model-sized tables.
    pub(super) fn read(bytes: &[u8]) -> io::Result<Self> {
        let mut reader = BufReader::new(bytes);
        let mut values = vec![T::default()];
        for _ in 0..reader.read_u32::<BigEndian>()? {
            if pattern_id(&mut reader)? as usize != values.len() {
                return Err(invalid("unexpected VTM leaf ID"));
            }
            let value = T::read_from_be(&mut reader)?;
            if value == T::default() {
                return Err(invalid("VTM leaf contains the empty material"));
            }
            values.push(value);
        }
        let first_branch = values.len();
        let mut branches = Vec::new();
        for _ in 0..reader.read_u32::<BigEndian>()? {
            if pattern_id(&mut reader)? as usize != values.len() {
                return Err(invalid("unexpected VTM branch ID"));
            }
            let mask = reader.read_u8()?;
            if mask == 0 {
                return Err(invalid("empty VTM branch has a nonzero ID"));
            }
            let mut children = [0; 8];
            for (octant, child) in children.iter_mut().enumerate() {
                if mask & (1 << octant) != 0 {
                    *child = pattern_id(&mut reader)?;
                    if *child == 0 {
                        return Err(invalid("occupied VTM octant refers to empty space"));
                    }
                }
            }
            values.push(T::read_from_be(&mut reader)?);
            branches.push(children);
        }
        let mut chunks = Vec::new();
        let mut positions = FxHashSet::default();
        for _ in 0..reader.read_u32::<BigEndian>()? {
            let mut magic = [0; VTC_MAGIC.len()];
            reader.read_exact(&mut magic)?;
            if magic != VTC_MAGIC {
                return Err(invalid("invalid VTM chunk marker"));
            }
            let position = IVec3::new(
                reader.read_i32::<BigEndian>()?,
                reader.read_i32::<BigEndian>()?,
                reader.read_i32::<BigEndian>()?,
            );
            if !positions.insert(position) {
                return Err(invalid("duplicate VTM chunk position"));
            }
            chunks.push((position, pattern_id(&mut reader)?));
        }
        if !reader.buffer().is_empty() || !reader.get_ref().is_empty() {
            return Err(invalid("trailing bytes in VTM payload"));
        }
        Ok(Self {
            values,
            first_branch,
            branches,
            chunks,
        })
    }

    /// Check the subtree against its remaining depth, memoize its height, and
    /// emit each nonempty node after its children. Even a cycle exhausts the
    /// small tree-depth limit before the call stack can grow past it.
    fn visit(
        &self,
        slot: usize,
        remaining: u8,
        heights: &mut [Option<u8>],
        order: &mut Vec<usize>,
    ) -> io::Result<u8> {
        let known = heights
            .get(slot)
            .ok_or_else(|| invalid("unknown VTM pattern reference"))?;
        if let Some(height) = *known {
            return if height <= remaining {
                Ok(height)
            } else {
                Err(invalid("VTM subtree exceeds available depth"))
            };
        }
        let mut height = 0;
        if slot >= self.first_branch {
            let next = remaining
                .checked_sub(1)
                .ok_or_else(|| invalid("cyclic or over-depth VTM branch"))?;
            let children = &self.branches[slot - self.first_branch];
            for &child in children {
                height = height.max(1 + self.visit(child as usize, next, heights, order)?);
            }
            if T::average(&children.map(|child| self.values[child as usize])) != self.values[slot] {
                return Err(invalid("incorrect VTM branch material"));
            }
        }
        heights[slot] = Some(height);
        order.push(slot);
        Ok(height)
    }

    /// Check all records, including unused patterns from older writers that
    /// serialized the entire shared store. Only reachable nodes need live slots.
    fn reachable_order(&self, depth: u8) -> io::Result<Vec<usize>> {
        let mut heights = vec![None; self.values.len()];
        heights[0] = Some(0);
        let mut order = Vec::new();
        for &(_, root) in &self.chunks {
            self.visit(root as usize, depth, &mut heights, &mut order)?;
        }
        let reachable = order.len();
        for slot in 1..self.values.len() {
            self.visit(
                slot,
                (MAX_ALLOWED_DEPTH - 1) as u8,
                &mut heights,
                &mut order,
            )?;
        }
        order.truncate(reachable);
        Ok(order)
    }

    /// Acquire one temporary reference to a live equivalent of the wire node.
    /// Child slots have already been interned and each has a temporary owner.
    fn intern(
        &self,
        slot: usize,
        handles: &[BlockId],
        store: &mut VoxInterner<T>,
    ) -> Result<BlockId, InternError> {
        if slot < self.first_branch {
            return store.intern_leaf(self.values[slot]);
        }
        let children = self.branches[slot - self.first_branch].map(|child| handles[child as usize]);
        let mut mask = 0;
        let mut types = 0;
        for (octant, child) in children.iter().enumerate() {
            mask |= u8::from(!child.is_empty()) << octant;
            types |= u8::from(child.is_leaf()) << octant;
        }
        for (i, child) in children.iter().enumerate() {
            if child.is_empty() {
                continue;
            }
            if let Err(error) = store.retain(child, 1) {
                for previous in children[..i].iter().filter(|id| !id.is_empty()) {
                    store.dec_ref(previous);
                }
                return Err(error);
            }
        }
        let result = store.intern_branch(children, types, mask);
        if result.is_err() {
            store.dec_child_refs(&children);
        }
        result
    }

    /// Merge chunk positions after all referenced nodes fit. Retire temporary
    /// references in reverse construction order on success or pool exhaustion.
    pub(super) fn install(self, model: &mut VoxModel<T>) -> io::Result<()> {
        let order = self.reachable_order(model.max_depth.max())?;
        if model.world_bounds.min_element() < 0 {
            return Err(invalid("negative VTM model dimensions"));
        }
        let bounds = self
            .chunks
            .iter()
            .fold(model.world_bounds, |bounds, &(p, _)| {
                super::voxmodel::including_position(bounds, p)
            });
        let additional = self
            .chunks
            .iter()
            .filter(|(p, _)| !model.chunks.contains_key(p))
            .count();
        model
            .chunks
            .try_reserve(additional)
            .map_err(|err| io::Error::new(io::ErrorKind::OutOfMemory, err))?;
        let mut handles = vec![BlockId::EMPTY; self.values.len()];
        let mut store = model.interner.write();
        let mut acquired = 0;
        let mut staged = Vec::with_capacity(self.chunks.len());
        let result = (|| {
            for &slot in &order {
                handles[slot] = self.intern(slot, &handles, &mut store)?;
                acquired += 1;
            }
            for &(position, root) in &self.chunks {
                let id = handles[root as usize];
                if !id.is_empty() && store.get_ref(&id) == u32::MAX {
                    return Err(InternError::ReferenceOverflow);
                }
                let mut chunk = VoxChunk::with_position(
                    model.chunk_world_size,
                    model.max_depth,
                    position.x,
                    position.y,
                    position.z,
                );
                chunk.install_root(&mut store, id);
                staged.push((position, chunk));
            }
            Ok(())
        })();
        for &slot in order[..acquired].iter().rev() {
            store.dec_ref_recursive(&handles[slot]);
        }
        if let Err(error) = result {
            for (_, mut chunk) in staged {
                chunk.clear(&mut store);
            }
            let kind = match error {
                InternError::PoolFull => io::ErrorKind::OutOfMemory,
                InternError::ReferenceOverflow => io::ErrorKind::Other,
            };
            return Err(io::Error::new(kind, error));
        }
        for (position, chunk) in staged {
            if let Some(mut previous) = model.chunks.insert(position, chunk) {
                previous.clear(&mut store);
            }
        }
        model.world_bounds = bounds;
        Ok(())
    }
}
