//! Fixed markers and header values of the VTM 1.0 interchange format.

/// Big-endian version word written and accepted by the model adapters.
pub const VTM_VERSION: u16 = 0x0100;
/// Twelve bytes opening a model file before its version.
pub const VTM_MAGIC: [u8; 12] = *b"VoxTreeModel";
/// Twelve bytes opening each positioned chunk record inside the payload.
pub const VTC_MAGIC: [u8; 12] = *b"VoxTreeChunk";

/// Value emitted for the first reserved header word. The reader skips it.
pub const RESERVED_1: u32 = 0;
/// Value emitted for the second reserved header word. The reader skips it.
pub const RESERVED_2: u32 = 0;
