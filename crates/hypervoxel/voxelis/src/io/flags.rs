//! VTM header options accepted by the file reader.

use bitflags::bitflags;

bitflags! {
  /// Sixteen-bit VTM payload encoding flags, stored big-endian in the model header.
  #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
  pub struct Flags: u16 {
    /// Store the payload bytes directly.
    const NONE = 0b00000000;
    /// The stored payload is a Zstandard stream.
    const COMPRESSED = 0b00000001;
    /// Encoding selected by the current exporter.
    const DEFAULT = Self::COMPRESSED.bits();
  }
}
