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
