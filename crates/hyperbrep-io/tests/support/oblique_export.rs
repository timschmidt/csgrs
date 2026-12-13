//! An oblique Boolean result preserves typed exchange blockers and recovery.
use hyperbrep::{Matrix4, OperationContext, WorkBudget, boolean};
use hyperbrep_io::step::{StepBody, StepWriteOptions, write_advanced};
/// Shared native operands and exact exchange assertions for this fixture.
#[allow(dead_code)]
#[path = "../../../hyperbrep/tests/support/oblique.rs"]
mod oblique;
/// Validate a refused coordinate against its model-bound source vertex.
#[path = "vertex_refusal.rs"]
mod vertex_refusal;

/// STEP reimport and exact cylinder recovery assertions.
#[allow(dead_code)]
#[path = "analytic_export.rs"]
mod analytic;

/// Replay the oblique torus intersection and difference in the original and
/// reflected 1/1000-scale frames. Locate the unencodable vertex before reusing
/// the same write context for a rational cylinder.
pub fn failures_and_recovery() {
    let context = OperationContext::strict(WorkBudget {
        refinements: 10_000,
        promotions: 1000,
    });
    let options = StepWriteOptions::new("oblique.step", "2026-10-16T00:00:00");
    for map in [
        Matrix4::identity(),
        oblique::similarity(&oblique::q(1, 1000), true),
    ] {
        let (half, band) = oblique::torus_band_operands(&map);
        for result in [
            boolean::intersection(&half, &band).unwrap(),
            boolean::difference(&half, &band).unwrap(),
        ] {
            assert_eq!(result.len(), 1);
            let json = result.model().to_json().unwrap();
            let replay =
                hyperbrep::RawModel::from_json(&json, &hyperbrep::ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap();
            let error = write_advanced(
                &[StepBody {
                    solid: replay.solids().next().unwrap(),
                    name: "oblique result",
                }],
                &options,
                &context,
            )
            .result
            .unwrap()
            .unwrap_err();
            vertex_refusal::check(&error, replay.solids().next().unwrap());
        }
    }
    analytic::check_cylinder_recovery(&options, &context);
}
