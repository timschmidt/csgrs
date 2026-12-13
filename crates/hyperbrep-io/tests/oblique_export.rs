//! STEP refusal and recovery after oblique torus-band Booleans.

/// Oblique native operands and assertions on the STEP writer.
#[path = "support/oblique_export.rs"]
mod support;

/// Check original and reflected small-scale results after archive admission, then export a cylinder.
#[test]
fn oblique_results_keep_surface_blockers_and_context_recovery() {
    support::failures_and_recovery();
}
