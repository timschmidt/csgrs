//! Unsigned, least-significant-group-first base-128 integers for VTM records.
//! Bit seven requests another byte. Writers emit the shortest form. Readers
//! also accept redundant high zero groups within the destination width.

use std::io::{BufReader, Read};

/// Encode one VTM pattern identifier in one to five bytes.
pub fn encode_varint_u32(value: u32) -> Vec<u8> {
    encode_unsigned(u64::from(value), 5)
}

/// Encode a host-sized unsigned integer in up to `ceil(usize::BITS / 7)` bytes.
pub fn encode_varint(value: usize) -> Vec<u8> {
    encode_unsigned(value as u64, usize::BITS.div_ceil(7) as usize)
}

/// Emit low seven-bit groups with a continuation bit until only the terminal group remains.
fn encode_unsigned(mut value: u64, capacity: usize) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(capacity);
    while value >= 0x80 {
        bytes.push((value as u8 & 0x7f) | 0x80);
        value >>= 7;
    }
    bytes.push(value as u8);
    bytes
}

/// Read one unsigned value bounded by `max`, a low-bit mask for the destination
/// type. Stop at its final possible group even if the continuation bit is set.
fn decode_unsigned(mut next: impl FnMut() -> Option<u8>, max: u64) -> Option<u64> {
    let mut value = 0;
    let mut shift = 0;
    loop {
        let byte = next()?;
        let payload = u64::from(byte & 0x7f);
        let remaining = max >> shift;
        if payload > remaining {
            return None;
        }
        value |= payload << shift;
        if byte < 0x80 {
            return Some(value);
        }
        if remaining <= 0x7f {
            return None;
        }
        shift += 7;
    }
}

/// Consume one u32, returning `None` on truncation, high-bit overflow or a
/// fifth continuation byte. Bytes through the offending group are consumed.
pub fn decode_varint_u32(iter: &mut std::slice::Iter<u8>) -> Option<u32> {
    decode_unsigned(|| iter.next().copied(), u64::from(u32::MAX)).map(|n| n as u32)
}

/// Decode one u32 at the reader's logical position using the same width and
/// consumption rules as [`decode_varint_u32`]. An input error also yields `None`.
pub fn decode_varint_u32_from_reader(reader: &mut BufReader<&[u8]>) -> Option<u32> {
    decode_unsigned(
        || {
            let mut byte = [0];
            reader.read_exact(&mut byte).ok()?;
            Some(byte[0])
        },
        u64::from(u32::MAX),
    )
    .map(|n| n as u32)
}

/// Consume one host-sized unsigned integer. Return `None` for a truncated
/// field or an impossible group and leave any following bytes unread.
pub fn decode_varint(iter: &mut std::slice::Iter<u8>) -> Option<usize> {
    decode_unsigned(|| iter.next().copied(), usize::MAX as u64).map(|n| n as usize)
}
