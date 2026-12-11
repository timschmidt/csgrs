//! Complete finest-level covers and rejection of incompatible field evidence.

use hypervoxel::{
    ContinuousFieldVoxelBatch, ContinuousFieldVoxelCell, GridFrame, HypervoxelError,
    MaterialRegionId, VoxelAddress, VoxelCell, continuous_field_address,
};
use proptest::prelude::*;

/// Build a unit-pitch cube at the requested test depth.
fn frame(depth: u8) -> GridFrame {
    GridFrame::unit(depth).unwrap()
}

/// Enumerate every finest-level address exactly once with material seven.
fn full_rows(frame: &GridFrame) -> Vec<ContinuousFieldVoxelCell> {
    let cells_per_axis = frame.cells_per_axis();
    let mut rows = Vec::new();
    for z in 0..cells_per_axis {
        for y in 0..cells_per_axis {
            for x in 0..cells_per_axis {
                rows.push(ContinuousFieldVoxelCell::new(
                    continuous_field_address(frame, [x, y, z]).unwrap(),
                    VoxelCell::material(MaterialRegionId(7)),
                ));
            }
        }
    }
    rows
}

/// Pair fixture rows with their destination frame without prevalidating them.
fn batch(frame: GridFrame, cells: Vec<ContinuousFieldVoxelCell>) -> ContinuousFieldVoxelBatch {
    ContinuousFieldVoxelBatch { frame, cells }
}

/// A depth-two material cube retains all 64 explicitly supplied cells.
#[test]
fn exact_continuous_field_rows_materialize_a_complete_cover() {
    let frame = frame(2);
    let grid = batch(frame.clone(), full_rows(&frame))
        .materialize_exact_sparse_grid()
        .unwrap();

    assert_eq!(grid.frame(), &frame);
    assert_eq!(grid.len(), 64);
}

/// Distinguish repeated addresses, missing rows and qualified evidence.
#[test]
fn strict_materialization_rejects_duplicate_incomplete_unknown_and_lossy_rows() {
    let frame = frame(1);
    let rows = full_rows(&frame);

    let mut duplicate_rows = rows.clone();
    duplicate_rows[1] = duplicate_rows[0];
    assert_eq!(
        batch(frame.clone(), duplicate_rows).materialize_exact_sparse_grid(),
        Err(HypervoxelError::InvalidContinuousFieldMaterialization {
            reason: "supplied cells contain duplicate addresses",
        })
    );

    assert_eq!(
        batch(frame.clone(), rows[..rows.len() - 1].to_vec()).materialize_exact_sparse_grid(),
        Err(HypervoxelError::InvalidContinuousFieldMaterialization {
            reason: "supplied cells do not cover the complete frame",
        })
    );

    let mut unknown_rows = rows.clone();
    unknown_rows[0].cell = VoxelCell::unknown();
    assert_eq!(
        batch(frame.clone(), unknown_rows).materialize_exact_sparse_grid(),
        Err(HypervoxelError::InvalidContinuousFieldMaterialization {
            reason: "supplied cell contains unknown or lossy evidence",
        })
    );

    let mut lossy_rows = rows;
    lossy_rows[0].cell = VoxelCell::lossy_adapter_value(99);
    assert_eq!(
        batch(frame, lossy_rows).materialize_exact_sparse_grid(),
        Err(HypervoxelError::InvalidContinuousFieldMaterialization {
            reason: "supplied cell contains unknown or lossy evidence",
        })
    );
}

/// A parent row cannot replace a missing finest-depth classification.
#[test]
fn strict_materialization_rejects_parent_depth_rows() {
    let frame = frame(2);
    let mut rows = full_rows(&frame);
    rows[0] = ContinuousFieldVoxelCell::new(
        VoxelAddress::new(1, [0, 0, 0]).unwrap(),
        VoxelCell::material(MaterialRegionId(1)),
    );

    assert_eq!(
        batch(frame, rows).materialize_exact_sparse_grid(),
        Err(HypervoxelError::InvalidContinuousFieldMaterialization {
            reason: "supplied cell is not at the frame depth",
        })
    );
}

proptest! {
    /// Perturb a dense cover by deletion, duplication and unknown evidence independently.
    #[test]
    fn generated_strict_materialization_requires_full_unique_exact_finest_cover(
        depth in 1_u8..4,
        drop_last in any::<bool>(),
        duplicate_first in any::<bool>(),
        unknown_first in any::<bool>(),
    ) {
        let frame = frame(depth);
        let mut rows = full_rows(&frame);
        if drop_last {
            rows.pop();
        }
        if duplicate_first && rows.len() > 1 {
            rows[1] = rows[0];
        }
        if unknown_first && !rows.is_empty() {
            rows[0].cell = VoxelCell::unknown();
        }

        let should_admit = !drop_last && !duplicate_first && !unknown_first;
        prop_assert_eq!(
            batch(frame, rows).materialize_exact_sparse_grid().is_ok(),
            should_admit
        );
    }
}

/// A complete one-cell cover must retain both the occupancy and its qualification.
#[test]
fn strict_intake_checks_the_payload_before_sparse_empty_elision() {
    use hypervoxel::{OccupancyState, VoxelPayload};

    for (occupancy, payload, expected_reason) in [
        (
            OccupancyState::Empty,
            VoxelPayload::MaterialRegion(MaterialRegionId(7)),
            "supplied cell payload disagrees with its occupancy",
        ),
        (
            OccupancyState::Filled,
            VoxelPayload::Occupancy(OccupancyState::Unknown),
            "supplied cell contains unknown or lossy evidence",
        ),
        (
            OccupancyState::Filled,
            VoxelPayload::Occupancy(OccupancyState::LossyAdapterValue),
            "supplied cell contains unknown or lossy evidence",
        ),
        (
            OccupancyState::Boundary,
            VoxelPayload::LossyAdapterValue(99),
            "supplied cell contains unknown or lossy evidence",
        ),
    ] {
        let row =
            ContinuousFieldVoxelCell::new(VoxelAddress::root(), VoxelCell { occupancy, payload });
        assert_eq!(
            batch(frame(0), vec![row]).materialize_exact_sparse_grid(),
            Err(HypervoxelError::InvalidContinuousFieldMaterialization {
                reason: expected_reason
            })
        );
    }
}
