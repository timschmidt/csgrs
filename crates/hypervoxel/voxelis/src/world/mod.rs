//! Positioned voxel chunks, dense world containers and optional VTM models.

#[cfg(feature = "vtm")]
mod payload;
mod voxchunk;
mod voxworld;

/// A positioned chunk backed by an external voxel interner.
pub use voxchunk::VoxChunk;
/// A reserved vector of chunks with caller-managed placement and node ownership.
pub use voxworld::VoxWorld;

#[cfg(feature = "vtm")]
mod voxmodel;

/// A chunk map with its shared node store and VTM replay operations.
#[cfg(feature = "vtm")]
pub use voxmodel::VoxModel;

/// Compute a dense volume, rejecting negative axes and host-width overflow.
/// Any zero axis makes a nonnegative box empty before multiplication.
fn bounds_volume(bounds: glam::IVec3) -> usize {
    assert!(bounds.min_element() >= 0, "negative chunk dimension");
    if bounds.min_element() == 0 {
        return 0;
    }
    (bounds.x as usize)
        .checked_mul(bounds.y as usize)
        .and_then(|xy| xy.checked_mul(bounds.z as usize))
        .expect("chunk volume exceeds usize")
}
