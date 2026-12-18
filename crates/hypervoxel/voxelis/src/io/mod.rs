//! Triangle OBJ input and feature-gated VTM model interchange.

pub mod obj_reader;

/// Position-only triangle input used by the surface voxelizer.
pub use obj_reader::Obj;

#[cfg(feature = "vtm")]
pub mod consts;
#[cfg(feature = "vtm")]
pub mod flags;
#[cfg(feature = "vtm")]
pub mod varint;
/// Payload encoding options for version 1.0 model headers.
#[cfg(feature = "vtm")]
pub use flags::Flags;
#[cfg(feature = "vtm")]
pub mod export;
#[cfg(feature = "vtm")]
pub mod import;

/// Report an inconsistency in a VTM header or decoded model record.
#[cfg(feature = "vtm")]
pub(crate) fn invalid(reason: &'static str) -> std::io::Error {
    std::io::Error::new(std::io::ErrorKind::InvalidData, reason)
}

/// Check the physical scale and signed local extents shared by VTM readers
/// and writers. Individual chunk keys may still be negative.
#[cfg(feature = "vtm")]
fn validate_placement(size: f32, bounds: glam::IVec3) -> std::io::Result<()> {
    if !size.is_finite() || size <= 0.0 {
        return Err(invalid("invalid VTM chunk size"));
    }
    if bounds.min_element() < 0 {
        return Err(invalid("negative VTM model dimensions"));
    }
    Ok(())
}
