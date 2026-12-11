//! Exercise the public edit and byte interfaces with an application-defined voxel.
//! This target also builds with the primitive integer implementations disabled.

use glam::IVec3;
use std::fmt;
use voxelis::{
    MaxDepth, VoxInterner, VoxelTrait,
    core::ByteConversion,
    spatial::{VoxOpsBatch, VoxOpsBulkWrite, VoxOpsRead, VoxTree},
};

/// A one-byte material palette with a configurable index reserved for empty space.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
struct Material<const EMPTY: u8 = 0>(
    /// Exact palette index on disk and in the model.
    u8,
);

impl<const EMPTY: u8> Default for Material<EMPTY> {
    /// Select the application-defined empty palette index.
    fn default() -> Self {
        Self(EMPTY)
    }
}

impl<const EMPTY: u8> ByteConversion for Material<EMPTY> {
    /// One palette entry consumes one byte in either byte order.
    type ByteArray = [u8; 1];

    /// Emit the stored palette index.
    fn to_be_bytes(&self) -> [u8; 1] {
        [self.0]
    }
    /// Emit the same single byte for a little-endian stream.
    fn to_le_bytes(&self) -> [u8; 1] {
        [self.0]
    }
    /// Recover a palette index from a big-endian stream.
    fn from_be_bytes([index]: [u8; 1]) -> Self {
        Self(index)
    }
    /// Recover a palette index from a little-endian stream.
    fn from_le_bytes([index]: [u8; 1]) -> Self {
        Self(index)
    }
}

impl<const EMPTY: u8> fmt::Display for Material<EMPTY> {
    /// Print the palette index in decimal.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(f)
    }
}

impl<const EMPTY: u8> VoxelTrait for Material<EMPTY> {
    /// Use the palette index directly in mesh attributes.
    fn material_id(&self) -> usize {
        usize::from(self.0)
    }
}

/// Applying and releasing a custom material requires only its public trait implementations.
#[test]
fn downstream_material_round_trips_through_a_batch() {
    let mut tree = VoxTree::new(MaxDepth::new(1));
    let mut store = VoxInterner::with_memory_budget(4096);
    let mut batch = tree.create_batch();
    let material = Material::<0>::read_from_le(&mut &[217][..]).unwrap();
    batch.just_fill(material);
    batch.just_set(IVec3::Z, Material::default());
    assert!(tree.apply_batch(&mut store, &batch));
    assert_eq!(tree.get(&store, IVec3::Z), None);
    let stored = tree.get(&store, IVec3::ZERO).unwrap();
    assert_eq!(stored.material_id(), 217);
    let mut bytes = Vec::new();
    stored.write_as_be(&mut bytes).unwrap();
    assert_eq!(bytes, [217]);
    tree.clear(&mut store);
    assert!(store.patterns_empty());
}

/// Fresh and recycled construction branches carry the caller's empty material.
#[test]
fn fresh_slots_use_the_material_default() {
    use voxelis::BlockId;
    let mut store = VoxInterner::<Material<255>>::with_memory_budget(4096);
    let leaf = store.get_or_create_leaf(Material(0));
    assert_eq!(*store.get_value(&leaf), Material(0));
    let empty = store.create_empty_branch();
    assert_eq!(*store.get_value(&empty), Material(255));
    let mut children = [BlockId::EMPTY; 8];
    children[1] = leaf;
    let partial = store.create_branch(children, 2, 2);
    let reserved = store.preallocate_branch_id(4, 2, 2);
    assert_eq!(*store.get_value(&partial), Material(255));
    assert_eq!(*store.get_value(&reserved), Material(255));
    store.deserialize_branch(reserved, children, 2, 2, Material(255));
    store.inc_ref(&reserved);
    store.dec_ref_recursive(&reserved);
    store.dec_ref_recursive(&partial);
    store.dec_ref_recursive(&empty);
    let reused = store.create_empty_branch();
    assert_eq!(*store.get_value(&reused), Material(255));
    store.dec_ref_recursive(&reused);
    assert!(store.patterns_empty());
}
