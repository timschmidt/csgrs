//! Exact count, composition and compressed-grid regressions on native and WASI hosts.

use hyperreal::{Rational, Real};
use hypervoxel::{
    AggregateCertainty, GridFrame, HypervoxelError, MaterialRegionId, SvoVoxelGrid, VoxelAddress,
    VoxelAggregateFacts, VoxelCell, VoxelOccupancyInterval,
};

/// Counts above the signed range still divide to exact unity.
#[test]
fn full_unsigned_occupancy_is_exactly_one() {
    for total in [1_u64 << 63, u64::MAX] {
        let interval = VoxelOccupancyInterval::from_logical_counts(
            total,
            total,
            total,
            AggregateCertainty::Exact,
        )
        .unwrap();
        assert_eq!(interval.lower, Real::from(1));
        assert_eq!(interval.upper, Real::from(1));
    }
}

/// Multiplying each rational endpoint by the logical volume recovers its unsigned numerator.
#[test]
fn high_partial_occupancy_preserves_unsigned_numerators() {
    let total = u64::MAX;
    let definite = 1_u64 << 63;
    let possible = total - 1;
    let interval = VoxelOccupancyInterval::from_logical_counts(
        total,
        definite,
        possible,
        AggregateCertainty::Certified,
    )
    .unwrap();
    assert_eq!(&interval.lower * Real::from(total), Real::from(definite));
    assert_eq!(&interval.upper * Real::from(total), Real::from(possible));
}

/// Depths 11 and 21 exceed a 32-bit addressable allocation but need only
/// a single uniform leaf each. Query and edit the finest cell without expanding.
#[test]
fn compressed_depth_twenty_one_reports_full_occupancy() {
    for depth in [11, 21] {
        let total = 1_u64 << (3 * depth);
        let mut grid = SvoVoxelGrid::new(GridFrame::unit(depth).unwrap());
        let aggregate = grid.aggregate();
        assert_eq!(aggregate.child_count, total);
        assert_eq!(aggregate.occupancy_interval.total_cells, total);
        assert!(aggregate.all_empty);
        assert_eq!(aggregate.occupancy_interval.upper, Real::zero());

        let material = VoxelCell::material(MaterialRegionId(7));
        grid.set(VoxelAddress::root(), material).unwrap();
        let full = grid.aggregate().clone();
        assert!(full.all_filled);
        assert_eq!(full.child_count, total);
        assert_eq!(full.occupancy_interval.definite_filled_cells, total);
        assert_eq!(full.occupancy_interval.lower, Real::one());
        assert_eq!(full.occupancy_interval.upper, Real::one());
        assert_eq!(grid.stats().branches, 0);

        let last = VoxelAddress::new(depth, [(1_u64 << depth) - 1; 3]).unwrap();
        assert_eq!(grid.get(last).unwrap(), material);
        grid.set(last, VoxelCell::empty()).unwrap();
        let partial = grid.aggregate();
        assert_eq!(partial.child_count, total);
        assert_eq!(
            partial.occupancy_interval.possible_occupied_cells,
            total - 1
        );
        assert_eq!(
            &partial.occupancy_interval.lower * Real::from(total),
            Real::from(total - 1)
        );
        assert_eq!(
            partial.occupancy_interval.lower,
            partial.occupancy_interval.upper
        );
        assert_eq!(VoxelAggregateFacts::from_aggregates([partial]), *partial);
        grid.set(last, material).unwrap();
        assert_eq!(grid.aggregate(), &full);
    }
}

/// Compare native count construction against independent rational bounds for every small ordered triple.
#[test]
fn small_count_oracle_preserves_metadata_and_certainty() {
    let mut cases = 0;
    for total in 1..=32_usize {
        for definite in 0..=total {
            for possible in definite..=total {
                for certainty in [
                    AggregateCertainty::Exact,
                    AggregateCertainty::Certified,
                    AggregateCertainty::Unknown,
                    AggregateCertainty::Lossy,
                ] {
                    let actual =
                        VoxelOccupancyInterval::from_counts(total, definite, possible, certainty);
                    let lower: Real = Rational::fraction(definite as i64, total as u64)
                        .unwrap()
                        .into();
                    let upper: Real = Rational::fraction(possible as i64, total as u64)
                        .unwrap()
                        .into();
                    assert_eq!(actual.lower, lower);
                    assert_eq!(actual.upper, upper);
                    assert_eq!(actual.total_cells, total as u64);
                    assert_eq!(actual.definite_filled_cells, definite as u64);
                    assert_eq!(actual.possible_occupied_cells, possible as u64);
                    assert_eq!(actual.certainty, certainty);
                    assert_eq!(actual.is_point_interval(), definite == possible);
                    cases += 1;
                }
            }
        }
    }
    assert_eq!(cases, 26176);
}

/// Exercise both sides of the native signed boundary and the largest native collection count.
#[test]
fn unsigned_boundary_ratios_satisfy_exact_count_relations() {
    let mut values = vec![
        0,
        1,
        2,
        usize::MAX / 2,
        usize::MAX / 2 + 1,
        usize::MAX - 1,
        usize::MAX,
    ];
    values.sort_unstable();
    values.dedup();
    for &total in values.iter().filter(|&&n| n != 0) {
        for &definite in values.iter().filter(|&&n| n <= total) {
            for &possible in values.iter().filter(|&&n| definite <= n && n <= total) {
                let actual = VoxelOccupancyInterval::from_counts(
                    total,
                    definite,
                    possible,
                    AggregateCertainty::Certified,
                );
                let divisor = Real::from(total as u64);
                assert_eq!(&actual.lower * &divisor, Real::from(definite as u64));
                assert_eq!(&actual.upper * &divisor, Real::from(possible as u64));
                assert_eq!(actual.certainty, AggregateCertainty::Certified);
                assert_eq!(actual.is_point_interval(), definite == possible);
            }
        }
    }
}

/// Every requested certainty grade yields unknown unit bounds on an empty sample.
#[test]
fn absent_counts_remain_unknown_unit_interval() {
    for certainty in [
        AggregateCertainty::Exact,
        AggregateCertainty::Certified,
        AggregateCertainty::Unknown,
        AggregateCertainty::Lossy,
    ] {
        let actual = VoxelOccupancyInterval::from_counts(0, 0, 0, certainty);
        assert_eq!(actual.lower, Real::zero());
        assert_eq!(actual.upper, Real::one());
        assert_eq!(actual.certainty, AggregateCertainty::Unknown);
        assert!(!actual.is_point_interval());
    }
}

/// Removing one octant from a filled compressed root gives exactly seven eighths occupancy.
#[test]
fn compressed_occupancy_survives_parent_composition_and_edits() {
    let depth = ((usize::BITS - 1) / 3).min(21) as u8;
    let total = 1_u64 << (3 * u32::from(depth));
    let cell = VoxelCell::material(MaterialRegionId(7));
    let mut grid = SvoVoxelGrid::new(GridFrame::unit(depth).unwrap());
    grid.set(VoxelAddress::root(), cell).unwrap();
    let original = grid.aggregate().clone();
    let parent = VoxelAggregateFacts::from_aggregates([&original]);
    assert_eq!(parent, original);
    assert_eq!(parent.child_count, total);
    assert_eq!(parent.occupancy_interval.lower, Real::one());
    let child = VoxelAddress::root().child(0).unwrap();
    grid.set(child, VoxelCell::empty()).unwrap();
    let partial = grid.aggregate();
    let seven_eighths: Real = Rational::fraction(7, 8).unwrap().into();
    assert_eq!(partial.occupancy_interval.lower, seven_eighths);
    assert_eq!(partial.occupancy_interval.upper, seven_eighths);
    assert_eq!(
        partial.occupancy_interval.definite_filled_cells,
        total / 8 * 7
    );
    grid.set(child, cell).unwrap();
    assert_eq!(grid.aggregate(), &original);
}

/// A summary over zero cells contributes neither occupancy nor a denominator.
#[test]
fn composing_empty_evidence_preserves_the_represented_cells() {
    let absent = VoxelAggregateFacts::from_cells([]);
    let filled = VoxelAggregateFacts::from_cells([&VoxelCell::material(MaterialRegionId(3))]);
    assert_eq!(VoxelAggregateFacts::from_aggregates([&absent]), absent);
    assert_eq!(
        VoxelAggregateFacts::from_aggregates([&absent, &filled, &absent]),
        filled
    );
}

/// Two maximum-depth frames require 2^64 cells; either frame remains usable on its own.
#[test]
fn cross_frame_count_overflow_is_explicit() {
    let grid = SvoVoxelGrid::new(GridFrame::unit(21).unwrap());
    let root = grid.aggregate();
    assert_eq!(
        VoxelAggregateFacts::combine([root, root]),
        Err(HypervoxelError::AggregateCountOverflow)
    );
    assert_eq!(VoxelAggregateFacts::combine([root]).unwrap(), *root);
}

/// Reject impossible lower/upper counts and denominators inconsistent with child packets.
#[test]
fn malformed_counts_do_not_produce_occupancy_bounds() {
    for (total, definite, possible) in [(4, 3, 2), (4, 0, 5), (0, 1, 1)] {
        let error = HypervoxelError::InvalidOccupancyCounts {
            total_cells: total,
            definite_filled_cells: definite,
            possible_occupied_cells: possible,
        };
        assert_eq!(
            VoxelOccupancyInterval::from_logical_counts(
                total,
                definite,
                possible,
                AggregateCertainty::Exact
            ),
            Err(error.clone())
        );
        let mut packet = VoxelAggregateFacts::from_cells([]);
        packet.child_count = total;
        packet.occupancy_interval.total_cells = total;
        packet.occupancy_interval.definite_filled_cells = definite;
        packet.occupancy_interval.possible_occupied_cells = possible;
        assert_eq!(VoxelAggregateFacts::combine([&packet]), Err(error));
    }
    let mut packet = VoxelAggregateFacts::from_cells([]);
    packet.child_count = 1;
    assert_eq!(
        VoxelAggregateFacts::combine([&packet]),
        Err(HypervoxelError::InconsistentAggregateCount {
            child_count: 1,
            total_cells: 0
        })
    );
}

/// A parent retains inherited evidence grades even when every child's occupancy is uniform.
#[test]
fn composition_retains_inherited_certainty() {
    let mut packet = VoxelAggregateFacts::from_cells([&VoxelCell::empty()]);
    packet.certainty = AggregateCertainty::Certified;
    packet.occupancy_interval.certainty = AggregateCertainty::Unknown;
    let parent = VoxelAggregateFacts::combine([&packet]).unwrap();
    assert_eq!(parent.certainty, AggregateCertainty::Certified);
    assert_eq!(
        parent.occupancy_interval.certainty,
        AggregateCertainty::Unknown
    );
}

/// A full scan must reject unrepresentable native report counts before visiting the first cell.
#[test]
#[cfg(target_pointer_width = "32")]
fn dense_box_scan_preflights_its_visit_count() {
    use hypervoxel::{ExactBox, VoxelizationPolicy, voxelize_exact_box};
    let source = ExactBox::new(
        [0.into(), 0.into(), 0.into()],
        [1.into(), 1.into(), 1.into()],
    );
    let outcome = voxelize_exact_box(
        GridFrame::unit(11).unwrap(),
        &source,
        MaterialRegionId(3),
        VoxelizationPolicy::conservative_cover(),
    );
    assert!(matches!(outcome, Err(HypervoxelError::AddressOverflow)));
}

/// Only nonempty output cells consume native sparse entries when replaying a deep SVO.
#[test]
#[cfg(target_pointer_width = "32")]
fn deep_sparse_replay_checks_output_multiplicity() {
    let mut grid = SvoVoxelGrid::new(GridFrame::unit(21).unwrap());
    assert!(grid.to_sparse_grid().unwrap().is_empty());
    let corner = VoxelAddress::new(21, [0; 3]).unwrap();
    let material = VoxelCell::material(MaterialRegionId(1));
    grid.set(corner, material).unwrap();
    let replay = grid.to_sparse_grid().unwrap();
    assert_eq!(replay.len(), 1);
    assert_eq!(replay.get(corner).unwrap(), material);
    grid.set(VoxelAddress::root(), material).unwrap();
    assert!(matches!(
        grid.to_sparse_grid(),
        Err(HypervoxelError::AddressOverflow)
    ));
}
