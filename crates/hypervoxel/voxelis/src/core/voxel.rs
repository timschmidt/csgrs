//! Voxel storage values, endian-aware I/O and coarse material selection.

use std::fmt::{Debug, Display};
use std::hash::Hash;

use crate::interner::MAX_CHILDREN;

/// A fixed-width voxel representation in both byte orders. Implementors supply
/// a default buffer of the same length as either encoded value.
pub trait ByteConversion: Sized {
    /// Storage for one complete encoded value, including any leading zero bytes.
    type ByteArray: AsRef<[u8]> + AsMut<[u8]> + Default;

    /// Encode one value most significant byte first.
    fn to_be_bytes(&self) -> Self::ByteArray;
    /// Encode one value least significant byte first.
    fn to_le_bytes(&self) -> Self::ByteArray;
    /// Decode the complete big-endian representation.
    fn from_be_bytes(bytes: Self::ByteArray) -> Self;
    /// Decode the complete little-endian representation.
    fn from_le_bytes(bytes: Self::ByteArray) -> Self;

    /// Read exactly one big-endian value, propagating short reads and I/O errors.
    fn read_from_be<R: std::io::Read>(reader: &mut R) -> std::io::Result<Self> {
        let mut bytes = Self::ByteArray::default();
        reader.read_exact(bytes.as_mut())?;
        Ok(Self::from_be_bytes(bytes))
    }

    /// Read exactly one little-endian value, propagating short reads and I/O errors.
    fn read_from_le<R: std::io::Read>(reader: &mut R) -> std::io::Result<Self> {
        let mut bytes = Self::ByteArray::default();
        reader.read_exact(bytes.as_mut())?;
        Ok(Self::from_le_bytes(bytes))
    }

    /// Write the entire big-endian value or return the writer’s error.
    fn write_as_be<W: std::io::Write>(&self, writer: &mut W) -> std::io::Result<()> {
        writer.write_all(self.to_be_bytes().as_ref())
    }

    /// Write the entire little-endian value or return the writer’s error.
    fn write_as_le<W: std::io::Write>(&self, writer: &mut W) -> std::io::Result<()> {
        writer.write_all(self.to_le_bytes().as_ref())
    }
}

/// Material stored at a voxel. The default value denotes empty space.
/// Interned branches cache the result of reducing their eight child values.
pub trait VoxelTrait:
    Default + Copy + Clone + Hash + PartialEq + Eq + PartialOrd + Ord + Display + Debug + ByteConversion
{
    /// Select a representative value for a coarser cell. The default selects the
    /// mode, preferring a nonempty value on ties and then the earliest occurrence.
    /// An empty slice yields the default. Implementors may override this rule.
    #[inline(always)]
    fn average(children: &[Self]) -> Self {
        calc_average(children)
    }

    /// Return the material index used when constructing mesh attribute groups.
    /// Built-in integers use Rust’s cast to `usize`, including for negative values.
    fn material_id(&self) -> usize;
}

/// Forward endian encoding and decoding to the enabled primitive integer types.
macro_rules! impl_byte_conversion {
    ($($t:ty),+) => {
        $(
            #[cfg(feature = "numeric_voxel_impls")]
            impl ByteConversion for $t {
                /// Exactly one primitive value in bytes.
                type ByteArray = [u8; std::mem::size_of::<Self>()];

                /// Emit the primitive’s fixed-width big-endian encoding.
                #[inline(always)]
                fn to_be_bytes(&self) -> Self::ByteArray {
                    <$t>::to_be_bytes(*self)
                }

                /// Emit the primitive’s fixed-width little-endian encoding.
                #[inline(always)]
                fn to_le_bytes(&self) -> Self::ByteArray {
                    <$t>::to_le_bytes(*self)
                }

                /// Reconstruct the primitive from its big-endian bytes.
                #[inline(always)]
                fn from_be_bytes(bytes: Self::ByteArray) -> Self {
                    <$t>::from_be_bytes(bytes)
                }

                /// Reconstruct the primitive from its little-endian bytes.
                #[inline(always)]
                fn from_le_bytes(bytes: Self::ByteArray) -> Self {
                    <$t>::from_le_bytes(bytes)
                }
            }
        )+
    };
}

impl_byte_conversion!(u8, i8, u16, i16, u32, i32, u64, i64);

/// Expose each enabled integer as a voxel material using its native-index cast.
macro_rules! impl_voxel_trait_for_numerics {
    ($($t:ty),+) => {
        $(
            #[cfg(feature = "numeric_voxel_impls")]
            impl VoxelTrait for $t {
                /// Cast this material to the target’s native unsigned index width.
                #[inline(always)]
                fn material_id(&self) -> usize {
                    *self as usize
                }
            }
        )+
    };
}

impl_voxel_trait_for_numerics!(u8, i8, u16, i16, u32, i32, u64, i64);

/// Count occurrences in first-seen order. The octree’s eight children fit
/// on the stack. More distinct inputs use one map entry per material.
#[inline(always)]
pub fn calc_average<T>(children: &[T]) -> T
where
    T: VoxelTrait,
{
    let mut values: [T; MAX_CHILDREN] = [T::default(); MAX_CHILDREN];
    let mut counts: [usize; MAX_CHILDREN] = [0; MAX_CHILDREN];
    let mut unique = 0;

    for &c in children {
        let mut i = 0;
        while i < unique {
            if values[i] == c {
                counts[i] += 1;
                break;
            }
            i += 1;
        }

        if i == unique {
            if unique == MAX_CHILDREN {
                return mode_many_materials(children);
            }
            values[unique] = c;
            counts[unique] = 1;
            unique += 1;
        }
    }

    if unique == 0 {
        return T::default();
    }

    let default = T::default();
    let mut max_i = 0;
    let mut max_cnt = counts[0];

    for i in 1..unique {
        let cnt = counts[i];
        let is_default_i = values[i] == default;
        let is_default_max = values[max_i] == default;

        if cnt > max_cnt || (cnt == max_cnt && is_default_max && !is_default_i) {
            max_cnt = cnt;
            max_i = i;
        }
    }

    values[max_i]
}

/// Break frequency ties in favor of material and then the earliest input index.
fn mode_many_materials<T: VoxelTrait>(children: &[T]) -> T {
    use std::{cmp::Reverse, collections::BTreeMap};

    let mut counts = BTreeMap::new();
    for (index, &value) in children.iter().enumerate() {
        counts.entry(value).or_insert((0_usize, Reverse(index))).0 += 1;
    }
    let empty = T::default();
    counts
        .into_iter()
        .max_by_key(|&(value, (count, first))| (count, value != empty, first))
        .map_or(empty, |(value, _)| value)
}

/// Independent expectations for the default categorical reduction.
#[cfg(all(test, feature = "numeric_voxel_impls"))]
mod tests {
    use super::*;

    /// Endian readers consume precisely one encoded voxel and surface truncation.
    #[test]
    fn byte_io_preserves_signed_voxels_and_reports_short_input() {
        let mut bytes = Vec::new();
        (-259_i16).write_as_be(&mut bytes).unwrap();
        0x1234_u16.write_as_le(&mut bytes).unwrap();
        assert_eq!(bytes, [0xfe, 0xfd, 0x34, 0x12]);
        let mut reader = bytes.as_slice();
        assert_eq!(i16::read_from_be(&mut reader).unwrap(), -259);
        assert_eq!(u16::read_from_le(&mut reader).unwrap(), 0x1234);
        assert!(reader.is_empty());
        assert_eq!(
            u16::read_from_be(&mut &[1][..]).unwrap_err().kind(),
            std::io::ErrorKind::UnexpectedEof
        );
        assert!((256_u16).write_as_le(&mut &mut [0_u8][..]).is_err());
    }

    /// More than eight distinct materials can occur in a caller-supplied slice.
    #[test]
    fn mode_preserves_frequency_and_input_order_across_many_materials() {
        let mut values = vec![0_u16, 9, 3, 1, 4, 2, 5, 7, 6, 8];
        assert_eq!(u16::average(&values), 9);
        values.extend([8, 9, 0]);
        assert_eq!(u16::average(&values), 9);
        values.push(8);
        assert_eq!(u16::average(&values), 8);
        assert_eq!(u16::average(&[]), 0);
        assert_eq!(u16::average(&[0, 0, 9]), 0);
    }
}
