//! VTM header options accepted by the file reader.

use bitflags::Flags as _;
use std::{fmt, ops};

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
/// use bitflags::Flags as _;
/// use voxelis::io::Flags;
///
/// let flags = Flags::from_bits(u16::from_be_bytes([0, 1])).unwrap();
/// assert_eq!(flags, Flags::COMPRESSED);
/// assert_eq!(Flags::from_name("DEFAULT"), Some(flags));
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
/// Import `bitflags::Flags as _` for name lookup, iteration and set
/// operations. Use `flags.bits().to_be_bytes()` for the wire representation.
///
/// | Member | VTM meaning |
/// | --- | --- |
/// | `Flags.0` | Private tuple field holding the complete word, including any retained unknown bits. |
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
/// | [`IntoIterator::into_iter`](#method.into_iter) | Yields `COMPRESSED` once if set, then one value grouping any unknown bits. [`bitflags::Flags::iter_names`] omits the unknown bits. |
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
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Flags(
    /// Host-order header word. Only bit zero has a meaning in VTM 1.0.
    /// A diagnostic value may also carry any of the fifteen reserved bits.
    u16,
);

impl Flags {
    /// Plain payload, represented by the empty set. Test by equality.
    pub const NONE: Self = Self(0);
    /// The stored payload is a Zstandard stream.
    pub const COMPRESSED: Self = Self(1);
    /// Encoding selected by the current exporter.
    pub const DEFAULT: Self = Self::COMPRESSED;

    /// Return the host-order word, including any reserved bits.
    pub const fn bits(&self) -> u16 {
        self.0
    }

    /// Decode a host-order VTM 1.0 word. Any reserved bit gives `None`.
    pub const fn from_bits(bits: u16) -> Option<Self> {
        if Self::from_bits_truncate(bits).0 == bits {
            Some(Self(bits))
        } else {
            None
        }
    }

    /// Keep only the compression bit. This loses evidence of a malformed header.
    pub const fn from_bits_truncate(bits: u16) -> Self {
        Self(bits & Self::COMPRESSED.0)
    }

    /// Keep the complete word for inspection, without validating it for input.
    pub const fn from_bits_retain(bits: u16) -> Self {
        Self(bits)
    }

    /// Test every bit in the mask, including reserved bits. An empty mask always matches.
    pub const fn contains(&self, mask: Self) -> bool {
        self.0 & mask.0 == mask.0
    }
}

impl bitflags::Flags for Flags {
    /// The two header bytes after conversion from big-endian order.
    type Bits = u16;

    /// Declaration order selects `COMPRESSED` over its alias during iteration.
    const FLAGS: &'static [bitflags::Flag<Self>] = &[
        bitflags::Flag::new("NONE", Self::NONE),
        bitflags::Flag::new("COMPRESSED", Self::COMPRESSED),
        bitflags::Flag::new("DEFAULT", Self::DEFAULT),
    ];

    /// Expose all sixteen bits to generic operations, including diagnostic bits.
    fn bits(&self) -> u16 {
        self.0
    }

    /// Accept even a reserved word so generic set operations preserve unknown bits.
    fn from_bits_retain(bits: u16) -> Self {
        Self(bits)
    }
}

impl IntoIterator for Flags {
    /// One set encoding flag or the group of remaining reserved bits.
    type Item = Self;
    /// Walk the declared names in order, consuming each bit at most once.
    type IntoIter = bitflags::iter::Iter<Self>;

    /// Yield compression if set, then any reserved bits together. Plain input yields nothing.
    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

impl Extend<Self> for Flags {
    /// Accumulate all supplied bits, retaining previous and unknown bits.
    fn extend<T: IntoIterator<Item = Self>>(&mut self, values: T) {
        for value in values {
            *self |= value;
        }
    }
}

impl FromIterator<Self> for Flags {
    /// Combine words by union. An empty iterator specifies an uncompressed payload.
    fn from_iter<T: IntoIterator<Item = Self>>(values: T) -> Self {
        let mut flags = Self::NONE;
        flags.extend(values);
        flags
    }
}

/// Apply the same full-word set operation to both the value and assignment forms.
macro_rules! word_operator {
    ($op:ident, $method:ident, $assign:ident, $update:ident, $operation:ident, $rule:literal) => {
        impl ops::$op for Flags {
            /// A header word that may still contain reserved bits.
            type Output = Self;

            #[doc = $rule]
            fn $method(self, other: Self) -> Self {
                self.$operation(other)
            }
        }

        impl ops::$assign for Flags {
            #[doc = concat!("Update the entire word in place. ", $rule)]
            fn $update(&mut self, other: Self) {
                *self = self.$operation(other);
            }
        }
    };
}

word_operator!(
    BitOr,
    bitor,
    BitOrAssign,
    bitor_assign,
    union,
    "Set bits present in either word."
);
word_operator!(
    BitAnd,
    bitand,
    BitAndAssign,
    bitand_assign,
    intersection,
    "Keep bits present in both words."
);
word_operator!(
    BitXor,
    bitxor,
    BitXorAssign,
    bitxor_assign,
    symmetric_difference,
    "Keep bits present in exactly one word."
);
word_operator!(
    Sub,
    sub,
    SubAssign,
    sub_assign,
    difference,
    "Clear all bits set in the right word, including matching reserved bits."
);

impl ops::Not for Flags {
    /// A valid VTM 1.0 word, even for diagnostic input.
    type Output = Self;

    /// Flip the compression bit and discard reserved bits.
    fn not(self) -> Self {
        self.complement()
    }
}

/// Render the contents of the debug tuple without allocating an intermediate string.
struct FlagNames(
    /// Name the compression bit once and show unrecognized bits in hexadecimal.
    Flags,
);

impl fmt::Debug for FlagNames {
    /// Supply an explicit zero for the nameless empty word and propagate writer errors.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.0 == Flags::NONE {
            f.write_str("0x0")
        } else {
            bitflags::parser::to_writer(&self.0, f)
        }
    }
}

impl fmt::Debug for Flags {
    /// Show the word as a tuple of names and residual bits, forwarding formatter errors.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Flags").field(&FlagNames(*self)).finish()
    }
}

/// Preserve the caller's numeric formatting options for the complete diagnostic word.
macro_rules! word_format {
    ($format:ident, $digits:literal) => {
        impl fmt::$format for Flags {
            #[doc = concat!("Write all bits in ", $digits, " with the requested padding and prefix. Propagate writer errors.")]
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                fmt::$format::fmt(&self.0, f)
            }
        }
    };
}

word_format!(Binary, "binary");
word_format!(Octal, "octal");
word_format!(LowerHex, "lowercase hexadecimal");
word_format!(UpperHex, "uppercase hexadecimal");
