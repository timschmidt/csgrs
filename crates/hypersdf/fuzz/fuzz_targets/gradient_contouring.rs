//! Check finite-difference gradients, projected points and sampled connectivity
//! blockers for integer grids carrying primitive, polynomial or tangent fields.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use hyperlimit::Point3;
use hypersdf::{
    Sdf, SdfExpr, SdfGradientContourBlocker, SdfGradientContourReport, SdfPreviewGrid,
    SdfSamplingPrecision,
};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    if data.len() < 9 {
        return;
    }
    let mode = data[0] % 5;
    let origin_x = i32::from(data[1] % 31) - 15;
    let origin_y = i32::from(data[2] % 9) - 4;
    let origin_z = i32::from(data[3] % 9) - 4;
    let step_x = i32::from(data[4] % 6) + 1;
    let step_y = i32::from(data[5] % 4) + 1;
    let step_z = i32::from(data[6] % 4) + 1;
    let nx = u32::from(data[7] % 4) + 2;
    let ny = u32::from(data[8] % 4) + 2;

    let sdf = match mode {
        0 => Sdf::new(SdfExpr::x().sub_expr(SdfExpr::constant((origin_x + step_x).into()))),
        1 => Sdf::new(SdfExpr::x()),
        2 => Sdf::new(SdfExpr::sphere(Point3::origin(), 25.into())),
        3 => Sdf::new(SdfExpr::x().tan()),
        _ => Sdf::new(
            SdfExpr::x()
                .mul_expr(SdfExpr::x())
                .sub_expr(SdfExpr::constant(4.into())),
        ),
    };
    let grid = SdfPreviewGrid::new(
        Point3::new(origin_x.into(), origin_y.into(), origin_z.into()),
        Point3::new(step_x.into(), step_y.into(), step_z.into()),
        [nx, ny, 2],
    );
    let report = sdf
        .gradient_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
        .expect("positive fuzz grid");
    assert!(report.is_self_consistent());
    assert!(!report.is_validation_ready());
    assert!(
        report
            .blockers
            .contains(&SdfGradientContourBlocker::LossyGradientApproximation)
    );
    assert!(report.kept_projection_count() <= report.active_cell_count());
    assert_eq!(
        report.rejected_projection_count(),
        report
            .active_cell_count()
            .saturating_sub(report.kept_projection_count())
    );
    if mode <= 1 {
        assert_eq!(report.gradients.len(), (nx * ny * 2) as usize);
        for row in &report.gradients {
            assert_eq!(row.gradient, Some([1., 0., 0.]));
        }
    }
    for projection in &report.projections {
        if projection.is_kept() {
            let point = projection.projected_point.expect("kept projection point");
            if mode == 1 {
                assert_eq!(point, [0., projection.center[1], projection.center[2]]);
            }
            for (axis, coordinate) in point.into_iter().enumerate() {
                assert!(coordinate >= projection.cell_bounds[0][axis]);
                assert!(coordinate <= projection.cell_bounds[1][axis]);
            }
        }
    }

    let sampled = SdfGradientContourReport::from_signed_grid_samples(report.grid_samples.clone());
    assert!(sampled.is_self_consistent());
    assert!(!sampled.is_validation_ready());
    assert!(
        sampled
            .blockers
            .contains(&SdfGradientContourBlocker::LossyGradientApproximation)
    );
});
