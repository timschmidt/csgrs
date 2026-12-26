//! Check one integer triangle in a closed unit grid of depth one through three.
//! The trailing Boolean is reserved to preserve existing corpus tuples.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    doc,
    doc = "\n\n`fn __libfuzzer_sys_run(data: (u8, [u8; 9], bool)) -> ()`"
)]
#![no_main]

use hyperreal::Real;
use hypervoxel::{
    ExactTriangle3, ExactTriangleSurfaceMesh, GridFrame, HypervoxelError, MaterialRegionId,
    VoxelizationPolicy, voxelize_exact_triangle_surface_mesh,
};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: (u8, [u8; 9], bool)| {
    let (depth_raw, coords, _source_replay) = data;
    let depth = (depth_raw % 3) + 1;
    let frame = GridFrame::unit(depth).unwrap();
    let cells = 1_u64 << depth;
    let vertices: [[i32; 3]; 3] = std::array::from_fn(|i| {
        std::array::from_fn(|j| (u64::from(coords[3 * i + j]) % (cells + 1)) as i32)
    });
    // Each coordinate is in 0..=8, so the integer minors fit in i32.
    let [a, b, c] = vertices;
    let collinear = (0..3).all(|i| {
        let j = (i + 1) % 3;
        (b[i] - a[i]) * (c[j] - a[j]) == (b[j] - a[j]) * (c[i] - a[i])
    });
    let mesh = ExactTriangleSurfaceMesh::new(vec![ExactTriangle3::new(
        vertices.map(|point| point.map(Real::from)),
        Some(0),
    )]);
    assert_eq!(mesh.report().exact_triangle_source_ready, !collinear);
    let result = voxelize_exact_triangle_surface_mesh(
        frame,
        &mesh,
        MaterialRegionId(1),
        VoxelizationPolicy::conservative_cover(),
    );
    if collinear {
        assert!(matches!(
            result,
            Err(HypervoxelError::InvalidSourceGeometry { .. })
        ));
    } else {
        let (grid, report) = result.expect("nondegenerate bounded integer triangle");
        assert!(!grid.is_empty());
        assert_eq!(report.unknown_cells, 0);
        assert_eq!(report.boundary_cells, grid.len());
        assert!(report.predicate_certificates.is_fully_certified());
    }
});
