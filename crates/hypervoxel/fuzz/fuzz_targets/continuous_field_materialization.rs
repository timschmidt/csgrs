//! Exercise exact batch intake on unit grids of depth one through three.
//! The third input byte is reserved so existing corpus tuples retain their meaning.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    doc,
    doc = "\n\n`fn __libfuzzer_sys_run(data: (u8, u8, bool, bool, bool, bool)) -> ()`"
)]
#![no_main]

use hypervoxel::{
    ContinuousFieldVoxelBatch, ContinuousFieldVoxelCell, GridFrame, HypervoxelError,
    MaterialRegionId, VoxelCell, continuous_field_address,
};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: (u8, u8, bool, bool, bool, bool)| {
    let (depth_raw, mutate_index, _stale, drop_last, duplicate_first, non_exact_first) = data;
    let depth = (depth_raw % 3) + 1;
    let frame = GridFrame::unit(depth).unwrap();
    let cells_per_axis = frame.cells_per_axis();
    let mut rows = Vec::new();
    for z in 0..cells_per_axis {
        for y in 0..cells_per_axis {
            for x in 0..cells_per_axis {
                rows.push(ContinuousFieldVoxelCell::new(
                    continuous_field_address(&frame, [x, y, z]).unwrap(),
                    VoxelCell::material(MaterialRegionId(1)),
                ));
            }
        }
    }
    if drop_last {
        rows.pop();
    }
    let index = usize::from(mutate_index) % rows.len();
    if duplicate_first {
        rows[index] = rows[0];
    }
    if non_exact_first && !rows.is_empty() {
        rows[0].cell = VoxelCell::unknown();
    }

    let batch = ContinuousFieldVoxelBatch { frame, cells: rows };
    let result = batch.materialize_exact_sparse_grid();
    if drop_last || (duplicate_first && index != 0) || non_exact_first {
        assert!(matches!(
            result,
            Err(HypervoxelError::InvalidContinuousFieldMaterialization { .. })
        ));
    } else {
        let grid = result.expect("complete material batch");
        assert_eq!(grid.len(), batch.cells.len());
        for row in &batch.cells {
            assert_eq!(grid.get(row.address).unwrap(), row.cell);
        }
    }
});
