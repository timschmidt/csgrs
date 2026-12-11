//! Exercise the public edit and byte interfaces with an application-defined voxel.
//! This target also builds with the primitive integer implementations disabled.

use glam::IVec3;
use std::fmt;
use voxelis::{
    MaxDepth, VoxInterner, VoxelTrait,
    core::ByteConversion,
    spatial::{VoxOpsBatch, VoxOpsBulkWrite, VoxOpsRead, VoxTree},
};

/// A one-byte material palette with zero reserved for empty space.
#[derive(Clone, Copy, Debug, Default, Eq, Hash, Ord, PartialEq, PartialOrd)]
struct Material(
    /// Exact palette index on disk and in the model.
    u8,
);

impl ByteConversion for Material {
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

impl fmt::Display for Material {
    /// Print the palette index in decimal.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(f)
    }
}

impl VoxelTrait for Material {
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
    let material = Material::read_from_le(&mut &[217][..]).unwrap();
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
