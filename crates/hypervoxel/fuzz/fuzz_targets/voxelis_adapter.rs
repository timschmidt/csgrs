//! Compare the imported cells and exposed faces of an edited depth-two tree
//! with a dense byte array. The first two bytes select the initial material
//! and page size. Each subsequent pair edits one of the 64 cells. Only the
//! first 64 complete edits count, with the last write to each cell winning.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use std::collections::BTreeSet;

use glam::IVec3;
use hypervoxel::{
    ChunkPagedSparseGrid, ChunkShape, GridFrame, MaterialRegionId, VoxelAddress, VoxelCell,
    extract_chunk_paged_exposed_faces,
};
use libfuzzer_sys::fuzz_target;
use voxelis::{
    MaxDepth, VoxInterner,
    spatial::{VoxOpsBulkWrite, VoxOpsWrite, VoxTree},
};

/// Decode the X-fastest index in the dense reference cube.
fn coordinates(index: usize) -> [u64; 3] {
    [index % 4, index / 4 % 4, index / 16].map(|i| i as u64)
}

fuzz_target!(|data: &[u8]| {
    let &[base, page, ref edits @ ..] = data else {
        return;
    };
    let mut interner = VoxInterner::with_memory_budget(65_536);
    let mut tree = VoxTree::new(MaxDepth::new(2));
    tree.fill(&mut interner, base);
    let mut cells = [base; 64];
    let (pairs, _) = edits.as_chunks::<2>();
    for &[slot, value] in pairs.iter().take(64) {
        let index = usize::from(slot % 64);
        let point = IVec3::from_array(coordinates(index).map(|i| i as i32));
        tree.set(&mut interner, point, value);
        cells[index] = value;
    }

    let frame = GridFrame::unit(2).unwrap();
    let shape = ChunkShape::new(page % 3).unwrap();
    let grid = ChunkPagedSparseGrid::from_voxelis_u8(&tree, &interner, frame, shape).unwrap();
    assert_eq!(grid.len(), cells.iter().filter(|&&v| v != 0).count());
    let mut faces = BTreeSet::new();
    for (index, &value) in cells.iter().enumerate() {
        let xyz = coordinates(index);
        let address = VoxelAddress::new(2, xyz).unwrap();
        let cell = grid.get(address).unwrap();
        if value == 0 {
            assert_eq!(cell, VoxelCell::empty());
            continue;
        }
        assert_eq!(
            cell,
            VoxelCell::material(MaterialRegionId(u32::from(value)))
        );
        for (axis, stride) in [1, 4, 16].into_iter().enumerate() {
            for sign in [-1, 1] {
                let boundary = if sign < 0 { 0 } else { 3 };
                if xyz[axis] == boundary
                    || cells[index.checked_add_signed(sign * stride).unwrap()] == 0
                {
                    let mut normal = [0; 3];
                    normal[axis] = sign as i8;
                    faces.insert((address, normal));
                }
            }
        }
    }
    for face in extract_chunk_paged_exposed_faces(&grid).unwrap() {
        assert!(faces.remove(&(face.address, face.side.integer_normal())));
    }
    assert!(faces.is_empty());
});
