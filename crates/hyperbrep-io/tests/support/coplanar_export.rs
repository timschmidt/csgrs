//! Repeated torus and cone Booleans retain their exact exchange contracts.
use hyperbrep::{OperationContext, Real, WorkBudget, boolean};
use hyperbrep_io::step::StepWriteOptions;
/// Shared native operands and exact exchange assertions for this fixture.
#[allow(dead_code)]
#[path = "torus_exchange.rs"]
mod torus;
use torus::seam;

/// Recut each half with its original cutter and reconstruct the source by union.
/// Check the recut side and exact filled-set equality of the reconstructed STEP solid.
pub fn exchange_and_recovery() {
    let context = OperationContext::strict(WorkBudget {
        refinements: 10_000,
        promotions: 1000,
    });
    let options = StepWriteOptions::new("coplanar.step", "2026-10-16T00:00:00");
    for kind in 0..3 {
        let (source, cutter, volume, area) = seam::fixture(kind);
        let half = boolean::intersection(&source, &cutter).unwrap();
        let other = boolean::difference(&source, &cutter).unwrap();
        for (reconstructed, result) in [
            (false, boolean::intersection(&half, &cutter).unwrap()),
            (true, boolean::union(&half, &other).unwrap()),
        ] {
            assert_eq!(result.len(), 1);
            let replay = seam::reload(result.model());
            let (expected_volume, expected_area) = if !reconstructed {
                (volume.clone(), area.clone())
            } else if kind == 2 {
                (
                    Real::from(78) * Real::pi(),
                    (Real::from(29) + Real::from(21) * Real::from(5).sqrt().unwrap()) * Real::pi(),
                )
            } else {
                let full = Real::from(40) * Real::pi() * Real::pi();
                (full.clone(), full)
            };
            let samples = if !reconstructed {
                seam::samples(kind, false)
            } else {
                Vec::new()
            };
            let (exchanged, _) = torus::round_trip(
                replay.solids().next().unwrap(),
                &options,
                &expected_volume,
                &expected_area,
                &samples,
            );
            if reconstructed {
                assert!(boolean::difference(&exchanged, &source).unwrap().is_empty());
                assert!(boolean::difference(&source, &exchanged).unwrap().is_empty());
            }
        }
    }
    torus::analytic::check_cylinder_recovery(&options, &context);
}
