//! Snapshot regressions for scalar definitions, deterministic ordering and format boundaries.

use hyperreal::{Rational, Real};
use hypervoxel::{
    DeterministicSnapshot, FieldSampleId, FieldSampleRecord, GridFrame, MaterialRegionId,
    MaterialRegionRecord, SparseVoxelGrid, VoxelSideTables,
};

/// Projecting the stored scalars may populate their caches without changing a record.
#[test]
fn warming_side_table_scalars_preserves_snapshot_bytes() {
    let grid = SparseVoxelGrid::new(GridFrame::unit(0).unwrap());
    let material = MaterialRegionId(9);
    let sample = FieldSampleId(2);
    let density = Real::from(Rational::fraction(13, 8).unwrap());
    let mut tables = VoxelSideTables::default();
    tables.insert_material(
        material,
        MaterialRegionRecord {
            label: "material".into(),
            density: Some(density),
        },
    );
    tables.insert_field_sample(
        sample,
        FieldSampleRecord {
            label: "values".into(),
            lower: Some(Real::one().sin()),
            upper: Some(Real::e()),
        },
    );

    let before = DeterministicSnapshot::text_v1(&grid, &tables);
    assert_eq!(
        tables
            .material(material)
            .unwrap()
            .density
            .as_ref()
            .unwrap()
            .to_f64_exact_dyadic(),
        Some(1.625)
    );
    let sample = tables.field_sample(sample).unwrap();
    assert!(sample.lower.as_ref().unwrap().to_f64_lossy().is_some());
    assert!(sample.upper.as_ref().unwrap().to_f64_lossy().is_some());
    let after = DeterministicSnapshot::text_v1(&grid, &tables);
    assert_eq!(
        String::from_utf8(before.bytes).unwrap(),
        String::from_utf8(after.bytes).unwrap()
    );
}

/// Distinct sine recipes survive as loadable definitions with disjoint exact rational enclosures.
#[test]
fn text_preserves_opaque_definitions_and_absent_fields() {
    let grid = SparseVoxelGrid::new(GridFrame::unit(0).unwrap());
    let mut tables = VoxelSideTables::default();
    let first = Real::one().sin();
    let second = Real::from(2).sin();
    tables.insert_material(
        MaterialRegionId(11),
        MaterialRegionRecord {
            label: "absent".into(),
            density: None,
        },
    );
    tables.insert_field_sample(
        FieldSampleId(2),
        FieldSampleRecord {
            label: "line\nnext".into(),
            lower: Some(first),
            upper: Some(second),
        },
    );
    let snapshot = DeterministicSnapshot::text_v1(&grid, &tables);
    assert_eq!(snapshot.format, hypervoxel::SnapshotFormat::TextV1);
    let text = String::from_utf8(snapshot.bytes).unwrap();
    assert!(
        text.lines()
            .any(|s| s == "material 11 label=\"absent\" density=None")
    );
    let fields = text
        .lines()
        .last()
        .unwrap()
        .strip_prefix("field_sample 2 label=\"line\\nnext\" lower=Some(")
        .unwrap()
        .strip_suffix(')')
        .unwrap();
    let (lower, upper) = fields.split_once(") upper=Some(").unwrap();
    for (wire, lo, hi) in [(lower, 84, 85), (upper, 90, 91)] {
        let scalar = Real::from_json(wire).unwrap();
        for (bound, order) in [
            (lo, std::cmp::Ordering::Greater),
            (hi, std::cmp::Ordering::Less),
        ] {
            let bound = Real::from(Rational::fraction(bound, 100).unwrap());
            assert_eq!(
                hyperlimit::compare_reals(&scalar, &bound, hyperlimit::PredicatePolicy::STRICT)
                    .value(),
                Some(order)
            );
        }
    }
}

/// Adjacent Morton codes with equal payload form one run even across a coordinate carry.
#[test]
fn run_length_records_preserve_depth_and_payload() {
    use hypervoxel::{VoxelAddress, VoxelCell};
    let mut grid = SparseVoxelGrid::new(GridFrame::unit(1).unwrap());
    for (depth, code, material) in [(1, 5, 8), (1, 4, 7), (0, 0, 7), (1, 3, 7)] {
        grid.set(
            VoxelAddress::from_morton_code(depth, code).unwrap(),
            VoxelCell::material(MaterialRegionId(material)),
        )
        .unwrap();
    }
    let snapshot = DeterministicSnapshot::run_length_binary_v1(&grid);
    assert_eq!(
        snapshot.format,
        hypervoxel::SnapshotFormat::RunLengthBinaryV1
    );
    let mut expected = b"HYPERVOXEL-RLE-V1\0\x01".to_vec();
    expected.extend(3_u64.to_le_bytes());
    for (depth, first, len, material) in [(0, 0_u64, 1_u64, 7_u32), (1, 3, 2, 7), (1, 5, 1, 8)] {
        expected.push(depth);
        expected.extend(first.to_le_bytes());
        expected.extend(len.to_le_bytes());
        expected.extend([1, 1]);
        expected.extend(material.to_le_bytes());
    }
    assert_eq!(snapshot.bytes, expected);
}

/// Check the version-one byte lengths, presence tags and UTF-8 labels independently.
#[test]
fn binary_snapshot_keeps_display_scalars_and_optional_record_layout() {
    let grid = SparseVoxelGrid::new(GridFrame::unit(0).unwrap());
    let mut tables = VoxelSideTables::default();
    tables.insert_material(
        MaterialRegionId(4),
        MaterialRegionRecord {
            label: "µ".into(),
            density: Some(Real::from(12)),
        },
    );
    tables.insert_field_sample(
        FieldSampleId(3),
        FieldSampleRecord {
            label: String::new(),
            lower: None,
            upper: Some(Real::one()),
        },
    );
    let mut expected = b"HYPERVOXEL-BIN-V1\0".to_vec();
    expected.extend([0, 0]); // Root depth and unitless coordinates.
    expected.extend(1_u64.to_le_bytes());
    for digit in b"010101" {
        expected.extend(1_u64.to_le_bytes());
        expected.push(*digit);
    }
    expected.extend(0_u64.to_le_bytes()); // Explicit cell count.
    expected.extend(1_u64.to_le_bytes());
    expected.extend(4_u32.to_le_bytes());
    expected.extend(2_u64.to_le_bytes());
    expected.extend("µ".as_bytes());
    expected.push(1);
    expected.extend(2_u64.to_le_bytes());
    expected.extend(b"12");
    expected.extend(1_u64.to_le_bytes());
    expected.extend(3_u32.to_le_bytes());
    expected.extend(0_u64.to_le_bytes());
    expected.extend([0, 1]);
    expected.extend(1_u64.to_le_bytes());
    expected.push(b'1');
    expected.extend(0_u64.to_le_bytes()); // Process-state count.
    let snapshot = DeterministicSnapshot::binary_v1(&grid, &tables);
    assert_eq!(snapshot.format, hypervoxel::SnapshotFormat::BinaryV1);
    assert_eq!(snapshot.bytes, expected);
}
