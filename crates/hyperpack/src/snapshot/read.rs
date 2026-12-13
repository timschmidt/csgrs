//! Decode the two version-one framing schemes into the same exact packing carriers.

use std::borrow::Cow;

use hyperreal::{Rational, Real};

use crate::{
    AxisBox3, Bin3, Item3, ItemId, PackError, PackResult, Placement3, Rect2, SheetBin2, SheetItem2,
    SheetPlacement2, StockBin1, StockItem1, StockPlacement1,
};

/// Exact model inputs recovered from a packing fixture, in original record order.
///
/// Decoding validates field structure, IDs and scalar encodings. Geometry validation
/// belongs to the verifier, so duplicate placements, out-of-bin origins and invalid
/// dimensions can be replayed as regression fixtures. Both readers report malformed
/// framing as [`PackError::InvalidSnapshot`], empty IDs as [`PackError::EmptyIdentifier`],
/// and scalar admission failures as [`PackError::SnapshotScalar`].
#[derive(Clone, Debug, PartialEq)]
pub enum PackingSnapshot {
    /// One-dimensional stock and translated segments.
    Stock {
        /// Source stock length.
        bin: StockBin1,
        /// Quantity-one inventory in declaration order.
        items: Vec<StockItem1>,
        /// Proposed starts, including repeated or unresolved references.
        placements: Vec<StockPlacement1>,
    },
    /// Two-dimensional sheet and fixed-orientation rectangles.
    Sheet {
        /// Source sheet extents.
        bin: SheetBin2,
        /// Rectangles in declaration order.
        items: Vec<SheetItem2>,
        /// Proposed lower-left corners.
        placements: Vec<SheetPlacement2>,
    },
    /// Three-dimensional bin and fixed-orientation cuboids.
    Cuboid {
        /// Source bin extents.
        bin: Bin3,
        /// Cuboids in declaration order.
        items: Vec<Item3>,
        /// Proposed lower corners.
        placements: Vec<Placement3>,
    },
}

impl PackingSnapshot {
    /// Read a complete tab-separated v1 fixture. Accept LF or CRLF and an optional final newline.
    /// Each record must have the declared kind's arity, with all items preceding placements.
    pub fn from_text(text: &str) -> PackResult<Self> {
        let mut lines = text.lines();
        if lines.next() != Some("hyperpack-snapshot-v1") {
            return Err(PackError::InvalidSnapshot("text version"));
        }
        let kind = lines
            .next()
            .and_then(|line| line.strip_prefix("kind\t"))
            .ok_or(PackError::InvalidSnapshot("kind record"))?;
        let mut bin = lines
            .next()
            .ok_or(PackError::InvalidSnapshot("missing bin"))?
            .split('\t');
        if bin.next() != Some("bin") {
            return Err(PackError::InvalidSnapshot("bin record"));
        }
        let mut snapshot = Self::container(kind, &mut || text_field(&mut bin))?;
        finish_row(bin)?;
        let mut in_placements = false;
        for line in lines {
            let mut fields = line.split('\t');
            let placement = match fields.next() {
                Some("item") if !in_placements => false,
                Some("placement") => true,
                _ => return Err(PackError::InvalidSnapshot("record kind or order")),
            };
            in_placements = placement;
            let id = ItemId::new(unescape(text_field(&mut fields)?)?.into_owned())?;
            snapshot.record(placement, id, &mut || text_field(&mut fields))?;
            finish_row(fields)?;
        }
        Ok(snapshot)
    }

    /// Read one complete HPB1 frame, checking its magic, counts, lengths, UTF-8 and end.
    ///
    /// Inventory grows only as records are decoded. The input field count and record counts
    /// never reserve memory on their own. Scalar reconstruction retains Hyperreal's own
    /// certificate errors and has no total-work limit.
    pub fn from_binary(bytes: &[u8]) -> PackResult<Self> {
        let mut bytes = bytes
            .strip_prefix(b"HPB1")
            .ok_or(PackError::InvalidSnapshot("binary magic"))?;
        let mut remaining = word(&mut bytes)?;
        let mut field = || {
            remaining = remaining
                .checked_sub(1)
                .ok_or(PackError::InvalidSnapshot("missing binary field"))?;
            let len = word(&mut bytes)? as usize;
            let (value, rest) = bytes
                .split_at_checked(len)
                .ok_or(PackError::InvalidSnapshot("truncated binary field"))?;
            bytes = rest;
            std::str::from_utf8(value).map_err(|_| PackError::InvalidSnapshot("field is not UTF-8"))
        };
        if field()? != "hyperpack-snapshot-bin-v1" {
            return Err(PackError::InvalidSnapshot("binary version"));
        }
        let mut snapshot = Self::container(field()?, &mut field)?;
        for placement in [false, true] {
            let count = field()?;
            if count.is_empty() || !count.bytes().all(|b| b.is_ascii_digit()) {
                return Err(PackError::InvalidSnapshot("record count"));
            }
            let count = count
                .parse::<u32>()
                .map_err(|_| PackError::InvalidSnapshot("record count"))?;
            for _ in 0..count {
                let id = ItemId::new(field()?)?;
                snapshot.record(placement, id, &mut field)?;
            }
        }
        if remaining != 0 || !bytes.is_empty() {
            return Err(PackError::InvalidSnapshot(
                "unexpected binary fields or trailing bytes",
            ));
        }
        Ok(snapshot)
    }

    /// Consume the bin extents for the declared kind. Preserve the original values for later replay.
    fn container<'a>(
        kind: &str,
        field: &mut impl FnMut() -> PackResult<&'a str>,
    ) -> PackResult<Self> {
        Ok(match kind {
            "stock-1d" => Self::Stock {
                bin: StockBin1 {
                    length: scalar(field()?)?,
                },
                items: Vec::new(),
                placements: Vec::new(),
            },
            "sheet-2d" => Self::Sheet {
                bin: SheetBin2 { size: rect(field)? },
                items: Vec::new(),
                placements: Vec::new(),
            },
            "packing-3d" => Self::Cuboid {
                bin: Bin3 {
                    size: cuboid(field)?,
                },
                items: Vec::new(),
                placements: Vec::new(),
            },
            _ => return Err(PackError::InvalidSnapshot("unsupported packing kind")),
        })
    }

    /// Consume the dimensions or origin for one named record in the current layout.
    fn record<'a>(
        &mut self,
        placement: bool,
        id: ItemId,
        field: &mut impl FnMut() -> PackResult<&'a str>,
    ) -> PackResult<()> {
        match (self, placement) {
            (Self::Stock { items, .. }, false) => items.push(StockItem1 {
                id,
                length: scalar(field()?)?,
            }),
            (Self::Sheet { items, .. }, false) => items.push(SheetItem2 {
                id,
                size: rect(field)?,
            }),
            (Self::Cuboid { items, .. }, false) => items.push(Item3 {
                id,
                size: cuboid(field)?,
            }),
            (Self::Stock { placements, .. }, true) => placements.push(StockPlacement1 {
                item: id,
                start: scalar(field()?)?,
            }),
            (Self::Sheet { placements, .. }, true) => placements.push(SheetPlacement2 {
                item: id,
                x: scalar(field()?)?,
                y: scalar(field()?)?,
            }),
            (Self::Cuboid { placements, .. }, true) => placements.push(Placement3 {
                item: id,
                x: scalar(field()?)?,
                y: scalar(field()?)?,
                z: scalar(field()?)?,
            }),
        }
        Ok(())
    }
}

/// Consume one mandatory tab-separated field without joining adjacent records.
fn text_field<'a>(fields: &mut std::str::Split<'a, char>) -> PackResult<&'a str> {
    fields
        .next()
        .ok_or(PackError::InvalidSnapshot("missing text field"))
}

/// Require the record to end after its last expected coordinate.
fn finish_row(mut fields: std::str::Split<'_, char>) -> PackResult<()> {
    if fields.next().is_some() {
        return Err(PackError::InvalidSnapshot("extra text field"));
    }
    Ok(())
}

/// Consume one unsigned little-endian 32-bit frame header or byte length.
fn word(bytes: &mut &[u8]) -> PackResult<u32> {
    let (prefix, rest) = bytes
        .split_first_chunk::<4>()
        .ok_or(PackError::InvalidSnapshot("truncated binary prefix"))?;
    *bytes = rest;
    Ok(u32::from_le_bytes(*prefix))
}

/// Decode x and y in frame order without imposing extent preconditions.
fn rect<'a>(field: &mut impl FnMut() -> PackResult<&'a str>) -> PackResult<Rect2> {
    Ok(Rect2 {
        x: scalar(field()?)?,
        y: scalar(field()?)?,
    })
}

/// Decode x, y and z in frame order without imposing extent preconditions.
fn cuboid<'a>(field: &mut impl FnMut() -> PackResult<&'a str>) -> PackResult<AxisBox3> {
    Ok(AxisBox3 {
        x: scalar(field()?)?,
        y: scalar(field()?)?,
        z: scalar(field()?)?,
    })
}

/// Admit a structural JSON definition or reconstruct the signed rational field exactly.
fn scalar(text: &str) -> PackResult<Real> {
    let result = if text.starts_with('{') {
        Real::from_json(&unescape(text)?)
    } else if text.contains(' ') {
        Rational::from_mixed_fraction(text).map(Real::from)
    } else {
        text.parse::<Rational>().map(Real::from)
    };
    result.map_err(PackError::SnapshotScalar)
}

/// Invert v1 field escaping. Ordinary text borrows the source, while unknown or unfinished escapes fail.
fn unescape(text: &str) -> PackResult<Cow<'_, str>> {
    if !text.contains('\\') {
        return Ok(Cow::Borrowed(text));
    }
    let mut result = String::with_capacity(text.len());
    let mut chars = text.chars();
    while let Some(c) = chars.next() {
        result.push(if c == '\\' {
            match chars.next() {
                Some('\\') => '\\',
                Some('r') => '\r',
                Some('n') => '\n',
                Some('t') => '\t',
                _ => return Err(PackError::InvalidSnapshot("invalid field escape")),
            }
        } else {
            c
        });
    }
    Ok(Cow::Owned(result))
}
