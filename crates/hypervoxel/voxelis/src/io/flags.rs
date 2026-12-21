//! VTM header options accepted by the file reader.

use bitflags::bitflags;

bitflags! {
  /// Sixteen-bit VTM 1.0 payload encoding, stored big-endian in the header.
  ///
  /// [Reading a record](super::import::read_vtm) accepts only `00 00` for
  /// plain bytes or `00 01` for Zstandard. Any other word gives
  /// [`InvalidData`](std::io::ErrorKind::InvalidData) before the reader
  /// consumes the depth byte. [Writing a record](super::export::write_vtm)
  /// uses [`Self::DEFAULT`], an alias for [`Self::COMPRESSED`].
  ///
  /// Validate a header with [`Self::from_bits`] before testing its encoding.
  /// Compare the result to [`Self::NONE`] to identify plain bytes. Every
  /// value contains the empty set, including a compressed header.
  ///
  /// ```
  /// use voxelis::io::Flags;
  ///
  /// let flags = Flags::from_bits(u16::from_be_bytes([0, 1])).unwrap();
  /// assert_eq!(flags, Flags::COMPRESSED);
  /// assert!(flags.contains(Flags::NONE));
  /// assert_ne!(flags, Flags::NONE);
  /// assert_eq!(Flags::from_bits(2), None);
  ///
  /// // Preserve a malformed word for diagnostics.
  /// let raw = Flags::from_bits_retain(3);
  /// assert_eq!((raw - Flags::COMPRESSED).bits(), 2);
  /// assert_eq!((!raw).bits(), 0);
  /// assert_eq!(format!("{raw:#06x}"), "0x0003");
  /// ```
  ///
  /// # Header storage and names
  ///
  /// The [`bitflags::Flags`] implementation exposes the word and its names.
  /// The macro's private storage is an implementation detail. Use
  /// `flags.bits().to_be_bytes()` for the wire representation.
  ///
  /// | Member | VTM meaning |
  /// | --- | --- |
  /// | `Flags.0` | Private tuple field holding the complete word, including any retained unknown bits. |
  /// | [`PublicFlags::Internal`](#associatedtype.Internal) | The macro's `InternalBitFlags` wrapper stored in field zero. |
  /// | [`PublicFlags::Primitive`](#associatedtype.Primitive) | The wrapper stores one `u16` in host order. |
  /// | [`Flags::Bits`](#associatedtype.Bits) | Generic flag operations accept and return a `u16`. |
  /// | [`Flags::bits`](#method.bits-1) | Returns all sixteen bits without checking the VTM version or encoding. |
  /// | [`Flags::from_bits_retain`](#method.from_bits_retain-1) | Keeps any word verbatim, even one the file reader rejects. |
  /// | [`Flags::FLAGS`](#associatedconstant.FLAGS) | Lists `NONE`, `COMPRESSED` and `DEFAULT` in order. Both nonzero names denote bit zero. |
  ///
  /// # Iteration
  ///
  /// | Member | What a loop sees |
  /// | --- | --- |
  /// | [`IntoIterator::Item`](#associatedtype.Item) | Each element is a `Flags` value. A zero word yields no elements. |
  /// | [`IntoIterator::IntoIter`](#associatedtype.IntoIter) | `bitflags::iter::Iter<Flags>` scans the declared names, then any remaining bits. |
  /// | [`IntoIterator::into_iter`](#method.into_iter) | Yields `COMPRESSED` once if set, then one value grouping any unknown bits. [`Self::iter_names`] omits the unknown bits. |
  ///
  /// # Operations on retained words
  ///
  /// All five operators return `Flags`. Only complement automatically
  /// restricts its result to known bits.
  ///
  /// | Member | Result |
  /// | --- | --- |
  /// | [`BitAnd::Output`](#impl-BitAnd-for-Flags) | Keeps bits present in both words. |
  /// | [`BitOr::Output`](#impl-BitOr-for-Flags) | Keeps bits present in either word. Adding `NONE` changes nothing. |
  /// | [`BitXor::Output`](#impl-BitXor-for-Flags) | Keeps bits present in exactly one word. |
  /// | [`Not::Output`](#impl-Not-for-Flags) | Flips bit zero and discards all unknown bits. |
  /// | [`Sub::Output`](#impl-Sub-for-Flags) | Clears the right operand's bits from the left, including any matching unknown bits. |
  ///
  /// # Numeric diagnostics
  ///
  /// These format the complete `u16` and propagate formatter failures.
  /// For example, a retained word with bytes `00 0F` prints as follows.
  ///
  /// | Member | Format and output |
  /// | --- | --- |
  /// | [`Binary::fmt`](#impl-Binary-for-Flags) | `{:b}` gives `1111`. |
  /// | [`Octal::fmt`](#impl-Octal-for-Flags) | `{:o}` gives `17`. |
  /// | [`LowerHex::fmt`](#impl-LowerHex-for-Flags) | `{:x}` gives `f`. |
  /// | [`UpperHex::fmt`](#impl-UpperHex-for-Flags) | `{:X}` gives `F`. |
  #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
  pub struct Flags: u16 {
    /// Plain payload, represented by the empty set. Test by equality.
    const NONE = 0b00000000;
    /// The stored payload is a Zstandard stream.
    const COMPRESSED = 0b00000001;
    /// Encoding selected by the current exporter.
    const DEFAULT = Self::COMPRESSED.bits();
  }
}
