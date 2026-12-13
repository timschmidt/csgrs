//! Exact STEP refusal for extruded parabolic regions clipped at algebraic vertices.

/// Resolve a refused coordinate in the selected solid.
#[path = "vertex_refusal.rs"]
mod vertex_refusal;

use hyperbrep::{Model, OperationContext, Real, WorkBudget, builder};
use hyperbrep_io::step::{StepBody, StepWriteOptions, write_advanced};
use hypercurve::CurveRegion2;

/// Construct difference or XOR, optionally transform or reverse it, and return its analytic area.
type ProfileSource = fn(bool, bool, bool) -> (CurveRegion2, Real);

/// Test difference and XOR with and without the reflected affine map. Compare total
/// extruded volume to three times the analytic area on the original and replayed
/// models. STEP must locate an unencodable vertex before returning an artifact.
pub fn selected_profile_step_vertices_remain_explicitly_unencodable(
    profile: ProfileSource,
    replay: fn(&Model) -> Model,
) {
    let context = OperationContext::strict(WorkBudget {
        refinements: 100_000,
        promotions: 10_000,
    });
    let options = StepWriteOptions::new("selected.step", "2026-10-18T00:00:00");
    for xor in [false, true] {
        for affine in [false, true] {
            let (region, area) = profile(xor, affine, false);
            let original = builder::extrude_curve_region(&region, 0.into(), 3.into()).unwrap();
            for model in [original.model().clone(), replay(original.model())] {
                let volume: Real = model.solids().map(|solid| solid.volume().unwrap()).sum();
                assert_eq!(
                    hyperlimit::compare_reals(
                        &volume,
                        &(&area * Real::from(3)),
                        hyperbrep::STRICT_PREDICATES
                    )
                    .value(),
                    Some(std::cmp::Ordering::Equal)
                );
                let bodies = model
                    .solids()
                    .map(|solid| StepBody {
                        solid,
                        name: "selected exact profile",
                    })
                    .collect::<Vec<_>>();
                let error = write_advanced(&bodies, &options, &context)
                    .result
                    .unwrap()
                    .unwrap_err();
                vertex_refusal::check(&error, bodies[0].solid);
                // A refused export leaves the native definition replayable.
                assert_eq!(replay(&model).to_json().unwrap(), model.to_json().unwrap());
            }
        }
    }
}
