//! Operation-local hash tables for exact construction and storage identities.

use std::collections::HashMap;
use std::hash::{BuildHasher, BuildHasherDefault, Hash, Hasher};

use crate::error::{HypermeshError, HypermeshResult, add_capacity};

/// Resolve hash collisions by key equality. A storage key can identify
/// a shared allocation without deciding equality of distinct geometric inputs.
/// The native-endian hash is local to the table and unsuitable for interchange.
pub(crate) type StorageHashMap<K, V> = HashMap<K, V, BuildHasherDefault<StorageIdentityHasher>>;

/// Reserve additional entries, preserving the native table refusal unless
/// the logical count or the inline key/value bytes alone prove overflow.
/// Bucket layout and control-byte limits belong to the standard library.
pub(crate) fn reserve_entries<K: Eq + Hash, V>(
    table: &mut HashMap<K, V, impl BuildHasher>,
    additional: usize,
    operation: &'static str,
) -> HypermeshResult<()> {
    table.try_reserve(additional).map_err(|source| {
        match add_capacity::<(K, V)>(table.len(), additional, operation) {
            Err(error) => error,
            Ok(_) => HypermeshError::ReservationFailed { operation, source },
        }
    })
}

/// Mix integer IDs and short byte sequences into a noncryptographic table hash.
#[derive(Default)]
pub(crate) struct StorageIdentityHasher(
    /// Running state, initialized to zero.
    u64,
);

impl StorageIdentityHasher {
    /// Scramble a full word before combining it with the previous state.
    #[inline]
    fn mix(&mut self, value: u64) {
        let mut mixed = value.wrapping_add(0x9e37_79b9_7f4a_7c15);
        mixed = (mixed ^ (mixed >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        mixed = (mixed ^ (mixed >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        mixed ^= mixed >> 31;
        self.0 = self
            .0
            .rotate_left(23)
            .wrapping_add(mixed)
            .wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }
}

impl Hasher for StorageIdentityHasher {
    /// Return the accumulated hash.
    #[inline]
    fn finish(&self) -> u64 {
        self.0
    }

    /// Mix native-endian words, a zero-padded tail and the original byte length.
    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let (chunks, remainder) = bytes.as_chunks::<8>();
        for chunk in chunks {
            self.mix(u64::from_ne_bytes(*chunk));
        }
        if !remainder.is_empty() {
            let mut tail = [0_u8; 8];
            tail[..remainder.len()].copy_from_slice(remainder);
            self.mix(u64::from_ne_bytes(tail));
        }
        self.mix(bytes.len() as u64);
    }

    /// Mix a native-width index as one word.
    #[inline]
    fn write_usize(&mut self, value: usize) {
        self.mix(value as u64);
    }

    /// Mix all 64 bits in one step.
    #[inline]
    fn write_u64(&mut self, value: u64) {
        self.mix(value);
    }
}

/// Regression checks for word mixing and fallible table growth.
#[cfg(test)]
mod tests {
    use super::StorageIdentityHasher;

    /// Two aligned indices with equal low bits remain distinct in this fixture.
    #[test]
    fn identity_hash_preserves_full_word() {
        use std::hash::Hasher;

        let mut first = StorageIdentityHasher::default();
        first.write_usize(0x1000);
        let mut second = StorageIdentityHasher::default();
        second.write_usize(0x2000);
        assert_ne!(first.finish(), second.finish());
    }

    /// Retain populated rows on impossible growth and a native allocator refusal.
    #[test]
    fn table_reservation_distinguishes_count_and_storage() {
        use super::{StorageHashMap, reserve_entries};
        use crate::{HypermeshError, test_allocation::refuse};
        let mut table = StorageHashMap::<u64, u64>::default();
        table.insert(7, 19);
        for count in [usize::MAX, isize::MAX as usize / size_of::<(u64, u64)>()] {
            assert_eq!(
                reserve_entries(&mut table, count, "test identity index"),
                Err(HypermeshError::CapacityOverflow {
                    operation: "test identity index"
                })
            );
        }
        let additional = table.capacity();
        assert!(matches!(
            refuse(None, 0, || reserve_entries(
                &mut table,
                additional,
                "test identity index"
            )),
            Err(HypermeshError::ReservationFailed {
                operation: "test identity index",
                ..
            })
        ));
        assert_eq!(table.get(&7), Some(&19));
        reserve_entries(&mut table, additional, "test identity index").unwrap();
        table.insert(8, 21);
        assert_eq!(table.get(&8), Some(&21));
    }
}
