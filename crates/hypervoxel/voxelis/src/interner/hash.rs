//! Store-local fingerprints and identity hashing for the two pattern tables.

use std::{
    collections::HashMap,
    hash::{BuildHasher, Hash, Hasher},
};

use rustc_hash::FxHasher;

use crate::{BlockId, VoxelTrait};

use super::{
    Children,
    consts::{CHILD_ABSENT, EMPTY_CHILD, NODE_TYPE_BRANCH, NODE_TYPE_LEAF},
};

/// Hasher for a key that is already a 64-bit fingerprint. Each write replaces the last.
pub struct IdentityHasher(
    /// Native-endian word from the last eight-byte write, initially zero.
    u64,
);

impl Hasher for IdentityHasher {
    /// Return the last word written.
    fn finish(&self) -> u64 {
        self.0
    }

    /// Accept exactly eight bytes in native byte order. Other lengths panic.
    fn write(&mut self, bytes: &[u8]) {
        self.0 = u64::from_ne_bytes(bytes.try_into().unwrap());
    }
}

/// Construct identity hashers for prehashed u64 pattern keys.
#[derive(Default)]
pub struct IdentityHasherBuilder;

impl BuildHasher for IdentityHasherBuilder {
    /// Use one native word as the complete hashing state.
    type Hasher = IdentityHasher;

    /// Start with a zero word before the key is hashed.
    fn build_hasher(&self) -> IdentityHasher {
        IdentityHasher(0)
    }
}

/// Map a fingerprint or displaced probe key to its store-local block handle.
pub type PatternsHashmap = HashMap<u64, BlockId, IdentityHasherBuilder>;

/// Fingerprint the permanent sentinel using a branch prefix and eight absent octants.
pub fn compute_empty_branch_hash() -> u64 {
    let mut hasher = FxHasher::default();

    hasher.write_u8(NODE_TYPE_BRANCH);
    for _ in EMPTY_CHILD.iter() {
        hasher.write_u8(CHILD_ABSENT);
    }

    hasher.finish()
}

/// Hash the nonempty voxel value with the leaf prefix. Equality is checked on lookup.
#[inline(always)]
pub fn compute_leaf_hash_for_value<T: VoxelTrait>(value: &T) -> u64 {
    assert_ne!(*value, T::default(), "Leaf value should not be default");

    let mut hasher = FxHasher::default();

    hasher.write_u8(NODE_TYPE_LEAF);
    value.hash(&mut hasher);

    hasher.finish()
}

/// Hash the nonempty branch masks and all eight packed child handles in octant order.
/// This fingerprint depends on the issuing store and its slot generations.
#[inline(always)]
pub fn compute_branch_hash_for_children(children: &Children, types: u8, mask: u8) -> u64 {
    debug_assert!(children != &EMPTY_CHILD, "Empty children array");

    let mut hasher = FxHasher::default();

    hasher.write_u8(NODE_TYPE_BRANCH);
    hasher.write_u16(((types as u16) << 8) | mask as u16);

    for child_id in children.iter() {
        child_id.raw().hash(&mut hasher);
    }

    hasher.finish()
}
