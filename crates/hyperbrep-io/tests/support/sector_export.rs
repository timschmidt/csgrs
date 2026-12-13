//! Torus and cone sectors complete exchange; irrational torus bands stay typed.
use hyperbrep::{Matrix4, OperationContext, WorkBudget, boolean};
use hyperbrep_io::step::{StepBody, StepWriteOptions, write_advanced};
/// Shared native operands and exact exchange assertions for this fixture.
#[allow(dead_code)]
#[path = "torus_exchange.rs"]
mod torus;
/// Validate a refused coordinate against its model-bound source vertex.
#[path = "vertex_refusal.rs"]
mod vertex_refusal;
use torus::{seam, sectors};

/// Exchange intersection and difference for five sector fixtures. Four pairs
/// round-trip with exact probes. The irrational torus band must locate an
/// unencodable vertex. Reuse the write context for a cylinder afterwards.
pub fn failures_and_recovery() {
    let context = OperationContext::strict(WorkBudget {
        refinements: 10_000,
        promotions: 1000,
    });
    let options = StepWriteOptions::new("sectors.step", "2026-10-16T00:00:00");
    for kind in 0..5 {
        let (half, cutter, _, _) = sectors::fixture(kind);
        for (name, result) in [
            (
                "sector-intersection",
                boolean::intersection(&half, &cutter).unwrap(),
            ),
            (
                "sector-difference",
                boolean::difference(&half, &cutter).unwrap(),
            ),
        ] {
            assert_eq!(result.len(), 1);
            let replay = seam::reload(result.model());
            if kind != 3 {
                let difference = name == "sector-difference";
                let (volume, area) = sectors::expected(kind, difference);
                let samples = sectors::samples(kind, usize::from(difference), &Matrix4::identity());
                torus::round_trip(
                    replay.solids().next().unwrap(),
                    &options,
                    &volume,
                    &area,
                    &samples,
                );
                continue;
            }
            let error = write_advanced(
                &[StepBody {
                    solid: replay.solids().next().unwrap(),
                    name,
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
    torus::analytic::check_cylinder_recovery(&options, &context);
}
