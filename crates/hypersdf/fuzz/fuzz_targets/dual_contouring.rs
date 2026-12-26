//! Replay endpoint, normal and sampled-only evidence on bounded integer grids.
//! The shifted plane meets every X edge incident to its second sample layer.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use hyperlimit::Point3;
use hyperreal::Real;
use hypersdf::{
    Sdf, SdfDualContouringBlocker, SdfDualContouringReport, SdfExpr, SdfPreviewGrid,
    SdfSamplingPrecision,
};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    if data.len() < 8 {
        return;
    }
    let mode = data[0] % 4;
    let origin_x = i32::from(data[1] % 25) - 12;
    let origin_y = i32::from(data[2] % 7) - 3;
    let origin_z = i32::from(data[3] % 7) - 3;
    let step_x = i32::from(data[4] % 6) + 1;
    let step_y = i32::from(data[5] % 4) + 1;
    let step_z = i32::from(data[6] % 4) + 1;
    let dim = u32::from(data[7] % 4) + 2;

    let sdf = match mode {
        0 => Sdf::new(SdfExpr::x().sub_expr(SdfExpr::constant((origin_x + step_x).into()))),
        1 => Sdf::new(
            SdfExpr::x()
                .mul_expr(SdfExpr::x())
                .sub_expr(SdfExpr::constant(((origin_x + step_x).abs() + 1).into())),
        ),
        2 => Sdf::new(SdfExpr::sphere(Point3::origin(), 16.into())),
        _ => Sdf::new(SdfExpr::x()),
    };
    let grid = SdfPreviewGrid::new(
        Point3::new(origin_x.into(), origin_y.into(), origin_z.into()),
        Point3::new(step_x.into(), step_y.into(), step_z.into()),
        [dim, 2, 2],
    );
    let report = sdf
        .dual_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
        .expect("positive fuzz grid");
    assert!(report.is_self_consistent());
    assert_eq!(report.is_validation_ready(), report.blockers.is_empty());
    if report.is_validation_ready() {
        assert_eq!(report.unknown_sample_count(), 0);
        assert_eq!(report.sampled_edge_root_count(), 0);
        assert!(
            report
                .crossings
                .iter()
                .all(|crossing| crossing.exact_hermite_ready())
        );
    }

    if mode == 0 {
        // Four X edges per incident layer end or begin on the plane. Four
        // transverse edges lie in it and have no unique root parameter.
        let touches = if dim == 2 { 4 } else { 8 };
        assert_eq!(report.crossings.len(), touches + 4);
        let plane_x = Real::from(origin_x + step_x);
        let mut endpoints = 0;
        for crossing in &report.crossings {
            if crossing.axis == hypersdf::SdfDualGridEdgeAxis::X {
                endpoints += 1;
                assert!(crossing.exact_hermite_ready());
                assert_eq!(crossing.point.as_ref().unwrap().x, plane_x);
                assert_eq!(
                    crossing.root_t,
                    Some(Real::from(1 - crossing.lower_grid_index[0]))
                );
            } else {
                assert_eq!(crossing.lower_grid_index[0], 1);
                assert_eq!(
                    crossing.root_evidence,
                    hypersdf::SdfDualEdgeRootEvidence::CoincidentZeroEdge
                );
                assert!(crossing.root_t.is_none() && crossing.point.is_none());
            }
        }
        assert_eq!(endpoints, touches);
    }

    let sampled = SdfDualContouringReport::from_signed_grid_samples(report.grid_samples.clone());
    assert!(sampled.is_self_consistent());
    assert!(!sampled.is_validation_ready());
    assert!(
        sampled
            .blockers
            .contains(&SdfDualContouringBlocker::LossyPrimitiveSamples)
    );
});
