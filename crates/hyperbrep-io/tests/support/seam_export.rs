//! Complete torus and cone exchange on the original seam-cut fixtures.
use hyperbrep::{OperationContext, WorkBudget, boolean};
use hyperbrep_io::step::StepWriteOptions;
/// Shared native operands and exact exchange assertions for this fixture.
#[allow(dead_code)]
#[path = "torus_exchange.rs"]
mod torus;
use torus::seam;

/// Export each axial or longitudinal intersection. Test both sides of its seam
/// after STEP import, native replay and edge subdivision, then exchange a cylinder.
pub fn exchange_and_recovery() {
    let context = OperationContext::strict(WorkBudget {
        refinements: 10_000,
        promotions: 1000,
    });
    let options = StepWriteOptions::new("seams.step", "2026-10-16T00:00:00");
    for kind in 0..3 {
        let (source, cutter, volume, area) = seam::fixture(kind);
        let half = boolean::intersection(&source, &cutter).unwrap();
        assert_eq!(half.len(), 1);
        torus::round_trip(
            half.bodies().next().unwrap(),
            &options,
            &volume,
            &area,
            &seam::samples(kind, false),
        );
        seam::reload(half.model());
    }
    torus::analytic::check_cylinder_recovery(&options, &context);
}
