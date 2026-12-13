//! Version-one fixture writers and readers for stock, sheet and fixed-orientation cuboid layouts.
//!
//! Text records contain tab-separated fields in source order. Backslash, tab,
//! carriage return and newline are escaped in identifiers. Rational fields use
//! Hyperreal's exact default display, including signed mixed fractions. Other scalars
//! carry escaped structural JSON. Binary frames carry the same scalar fields and raw
//! UTF-8 identifiers. After the HPB1 magic and little-endian u32 field count,
//! each field has a little-endian u32 byte length. Payload order is version,
//! kind, bin extents, decimal item count, item records, decimal placement count,
//! then placement records. Each record carries its ID followed by extents or
//! origin coordinates in axis order. Writing captures rejected proposals too.
//!
//! Reading re-admits scalar definitions without restoring caches or graph sharing.
//! Call the dimensional packing verifier to check the reconstructed proposal.
//! Neither format has a total-work or memory budget for scalar serialization or admission.

mod read;
/// A decoded layout that can be supplied to the corresponding packing verifier.
pub use read::PackingSnapshot;

use hyperreal::Real;

use crate::{
    AxisBox3, Bin3, Item3, PackError, PackResult, Placement3, Rect2, SheetBin2, SheetItem2,
    SheetPlacement2, StockBin1, StockItem1, StockPlacement1,
};

/// Deterministic text fixture for one 1D stock-packing instance.
pub fn snapshot_stock_1d_text(
    bin: &StockBin1,
    items: &[StockItem1],
    placements: &[StockPlacement1],
) -> String {
    let mut lines = vec![
        "hyperpack-snapshot-v1".to_string(),
        "kind\tstock-1d".to_string(),
        format!("bin\t{}", scalar_text(&bin.length)),
    ];
    for item in items {
        lines.push(format!(
            "item\t{}\t{}",
            escape_field(item.id.as_str()),
            scalar_text(&item.length)
        ));
    }
    for placement in placements {
        lines.push(format!(
            "placement\t{}\t{}",
            escape_field(placement.item.as_str()),
            scalar_text(&placement.start)
        ));
    }
    lines.join("\n")
}

/// Deterministic text fixture for one 2D sheet-packing instance.
pub fn snapshot_sheet_2d_text(
    bin: &SheetBin2,
    items: &[SheetItem2],
    placements: &[SheetPlacement2],
) -> String {
    let mut lines = vec![
        "hyperpack-snapshot-v1".to_string(),
        "kind\tsheet-2d".to_string(),
        format!("bin\t{}", rect_text(&bin.size)),
    ];
    for item in items {
        lines.push(format!(
            "item\t{}\t{}",
            escape_field(item.id.as_str()),
            rect_text(&item.size)
        ));
    }
    for placement in placements {
        lines.push(format!(
            "placement\t{}\t{}\t{}",
            escape_field(placement.item.as_str()),
            scalar_text(&placement.x),
            scalar_text(&placement.y)
        ));
    }
    lines.join("\n")
}

/// Deterministic text fixture for one 3D cuboid-packing instance.
pub fn snapshot_packing_3d_text(bin: &Bin3, items: &[Item3], placements: &[Placement3]) -> String {
    let mut lines = vec![
        "hyperpack-snapshot-v1".to_string(),
        "kind\tpacking-3d".to_string(),
        format!("bin\t{}", box_text(&bin.size)),
    ];
    for item in items {
        lines.push(format!(
            "item\t{}\t{}",
            escape_field(item.id.as_str()),
            box_text(&item.size)
        ));
    }
    for placement in placements {
        lines.push(format!(
            "placement\t{}\t{}\t{}\t{}",
            escape_field(placement.item.as_str()),
            scalar_text(&placement.x),
            scalar_text(&placement.y),
            scalar_text(&placement.z)
        ));
    }
    lines.join("\n")
}

/// Deterministic binary fixture for one 1D stock-packing instance.
///
/// Fields are length-prefixed UTF-8 strings. Exact scalar payloads are the same
/// rational or structural strings used by [`snapshot_stock_1d_text`] so fixture
/// serialization cannot introduce primitive-float decisions into later replay.
/// Returns [`PackError::SnapshotFrameLimit`] if a field count or byte length exceeds the v1 prefix.
pub fn snapshot_stock_1d_binary(
    bin: &StockBin1,
    items: &[StockItem1],
    placements: &[StockPlacement1],
) -> PackResult<Vec<u8>> {
    let mut frame = BinaryFrame::new(1, items.len(), placements.len())?;
    frame.field("hyperpack-snapshot-bin-v1")?;
    frame.field("stock-1d")?;
    frame.field(&scalar_text(&bin.length))?;
    frame.field(&items.len().to_string())?;
    for item in items {
        frame.field(item.id.as_str())?;
        frame.field(&scalar_text(&item.length))?;
    }
    frame.field(&placements.len().to_string())?;
    for placement in placements {
        frame.field(placement.item.as_str())?;
        frame.field(&scalar_text(&placement.start))?;
    }
    Ok(frame.bytes)
}

/// Deterministic binary fixture for one 2D sheet-packing instance.
///
/// The binary frame preserves exact scalar strings and raw UTF-8 ids through
/// length prefixes, so ids containing tabs or newlines do not require escaping.
/// Returns [`PackError::SnapshotFrameLimit`] if a field count or byte length exceeds the v1 prefix.
pub fn snapshot_sheet_2d_binary(
    bin: &SheetBin2,
    items: &[SheetItem2],
    placements: &[SheetPlacement2],
) -> PackResult<Vec<u8>> {
    let mut frame = BinaryFrame::new(2, items.len(), placements.len())?;
    frame.field("hyperpack-snapshot-bin-v1")?;
    frame.field("sheet-2d")?;
    frame.field(&scalar_text(&bin.size.x))?;
    frame.field(&scalar_text(&bin.size.y))?;
    frame.field(&items.len().to_string())?;
    for item in items {
        frame.field(item.id.as_str())?;
        frame.field(&scalar_text(&item.size.x))?;
        frame.field(&scalar_text(&item.size.y))?;
    }
    frame.field(&placements.len().to_string())?;
    for placement in placements {
        frame.field(placement.item.as_str())?;
        frame.field(&scalar_text(&placement.x))?;
        frame.field(&scalar_text(&placement.y))?;
    }
    Ok(frame.bytes)
}

/// Deterministic binary fixture for one 3D cuboid-packing instance.
///
/// This is a binary frame, not a lossy binary scalar format: all coordinates
/// and dimensions remain exact scalar strings that must be parsed by the scalar
/// layer before replay.
/// Returns [`PackError::SnapshotFrameLimit`] if a field count or byte length exceeds the v1 prefix.
pub fn snapshot_packing_3d_binary(
    bin: &Bin3,
    items: &[Item3],
    placements: &[Placement3],
) -> PackResult<Vec<u8>> {
    let mut frame = BinaryFrame::new(3, items.len(), placements.len())?;
    frame.field("hyperpack-snapshot-bin-v1")?;
    frame.field("packing-3d")?;
    frame.field(&scalar_text(&bin.size.x))?;
    frame.field(&scalar_text(&bin.size.y))?;
    frame.field(&scalar_text(&bin.size.z))?;
    frame.field(&items.len().to_string())?;
    for item in items {
        frame.field(item.id.as_str())?;
        frame.field(&scalar_text(&item.size.x))?;
        frame.field(&scalar_text(&item.size.y))?;
        frame.field(&scalar_text(&item.size.z))?;
    }
    frame.field(&placements.len().to_string())?;
    for placement in placements {
        frame.field(placement.item.as_str())?;
        frame.field(&scalar_text(&placement.x))?;
        frame.field(&scalar_text(&placement.y))?;
        frame.field(&scalar_text(&placement.z))?;
    }
    Ok(frame.bytes)
}

/// Write the two extent fields in x, y order.
fn rect_text(size: &Rect2) -> String {
    format!("{}\t{}", scalar_text(&size.x), scalar_text(&size.y))
}

/// Write the three extent fields in x, y, z order.
fn box_text(size: &AxisBox3) -> String {
    format!(
        "{}\t{}\t{}",
        scalar_text(&size.x),
        scalar_text(&size.y),
        scalar_text(&size.z)
    )
}

/// Preserve the v1 rational spelling or escape the retained scalar definition for one field.
fn scalar_text(value: &Real) -> String {
    value
        .exact_rational()
        .map(|rational| rational.to_string())
        .unwrap_or_else(|| escape_field(&value.to_json()))
}

/// Encode literal backslashes before record and column delimiters so the mapping is reversible.
fn escape_field(value: &str) -> String {
    let mut escaped = String::new();
    for character in value.chars() {
        match character {
            '\\' => escaped.push_str("\\\\"),
            '\n' => escaped.push_str("\\n"),
            '\r' => escaped.push_str("\\r"),
            '\t' => escaped.push_str("\\t"),
            _ => escaped.push(character),
        }
    }
    escaped
}

/// Version-one length-prefixed frame, built one field at a time.
struct BinaryFrame {
    /// Magic, declared field count and encoded field prefixes and payloads so far.
    bytes: Vec<u8>,
}

impl BinaryFrame {
    /// Check the complete field count before reading the inventory or allocating its payload.
    fn new(dimension: usize, items: usize, placements: usize) -> PackResult<Self> {
        // Version, kind, bin extents and two counts precede the variable-length records.
        let count = items
            .checked_add(placements)
            .and_then(|n| n.checked_mul(1 + dimension))
            .and_then(|n| n.checked_add(4 + dimension))
            .ok_or(PackError::SnapshotFrameLimit)?;
        let count = frame_length(count)?;
        let mut bytes = b"HPB1".to_vec();
        bytes.extend_from_slice(&count.to_le_bytes());
        Ok(Self { bytes })
    }

    /// Append a checked UTF-8 byte length followed by the entire field.
    fn field(&mut self, text: &str) -> PackResult<()> {
        let len = frame_length(text.len())?;
        self.bytes.extend_from_slice(&len.to_le_bytes());
        self.bytes.extend_from_slice(text.as_bytes());
        Ok(())
    }
}

/// Convert a field count or byte length without truncating it to the v1 prefix.
fn frame_length(value: usize) -> PackResult<u32> {
    u32::try_from(value).map_err(|_| PackError::SnapshotFrameLimit)
}

/// Exercise the wire format's size boundary without allocating multi-gigabyte buffers.
#[cfg(test)]
mod tests {
    use super::*;

    /// The last representable prefix survives and overflow is typed before any records are visited.
    #[test]
    fn framing_limits_precede_payload_construction() {
        assert_eq!(frame_length(u32::MAX as usize), Ok(u32::MAX));
        if let Some(too_long) = (u32::MAX as usize).checked_add(1) {
            assert_eq!(frame_length(too_long), Err(PackError::SnapshotFrameLimit));
        }
        assert!(matches!(
            BinaryFrame::new(1, usize::MAX, 1),
            Err(PackError::SnapshotFrameLimit)
        ));
        let largest_stock = (u32::MAX as usize - 5) / 2;
        assert_eq!(
            &BinaryFrame::new(1, largest_stock, 0).unwrap().bytes[4..],
            &u32::MAX.to_le_bytes()
        );
        assert!(matches!(
            BinaryFrame::new(1, largest_stock, 1),
            Err(PackError::SnapshotFrameLimit)
        ));
    }
}
