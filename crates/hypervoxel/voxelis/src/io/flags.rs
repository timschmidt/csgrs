//! VTM header options accepted by the file reader.

use bitflags::bitflags;

bitflags! {
  /// Sixteen-bit VTM 1.0 payload encoding, stored big-endian in the header.
  ///
  /// The reader checks the entire word with [`Self::from_bits`]. Only zero
  /// (plain bytes) and one (Zstandard) are valid. An unknown bit makes
  /// [`Self::from_bits`] return `None`. [`super::import::read_vtm`] reports `InvalidData`.
  /// The exporter writes [`Self::DEFAULT`], an alias of [`Self::COMPRESSED`].
  ///
  /// # Generated representation and operations
  ///
  /// The private tuple field `0` is the macro’s `Internal` storage. Its
  /// `Primitive` and the [`bitflags::Flags`] trait’s `Bits` are both `u16`.
  /// [`Self::bits`] returns the complete word. [`Self::from_bits_retain`]
  /// preserves even unknown bits, so it cannot validate file input.
  /// The `fmt` implementations for binary, octal and lower and upper
  /// hexadecimal format the entire numeric word.
  ///
  /// The `Output` of `|`, `&`, `^`, `-` and `!` is always `Flags`. The first
  /// three operators combine all bits. Subtraction clears the bits in
  /// the right operand and leaves other bits intact. Complement keeps
  /// only the known bit after inversion.
  ///
  /// The trait’s `FLAGS` table lists all three names in declaration order.
  /// [`IntoIterator::into_iter`] uses `bitflags::iter::Iter<Flags>` as its
  /// `IntoIter` and yields a `Flags` value per `Item`. The empty value yields
  /// nothing. Bit zero yields `COMPRESSED` once. Any remaining unknown
  /// bits are grouped into a final value. [`Self::iter_names`] skips them.
  ///
  /// ```
  /// use voxelis::io::Flags;
  ///
  /// assert_eq!(Flags::from_bits(u16::from_be_bytes([0, 1])), Some(Flags::COMPRESSED));
  /// assert_eq!(Flags::from_bits(2), None);
  /// let raw = Flags::from_bits_retain(3);
  /// assert_eq!((raw - Flags::COMPRESSED).bits(), 2);
  /// assert_eq!((!raw).bits(), 0);
  /// ```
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
