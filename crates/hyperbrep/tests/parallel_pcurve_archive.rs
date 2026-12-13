//! Native archive replay of signed Bézier parallels and their selected trims.

#[path = "support/parallel_pcurve_archive.rs"]
mod acceptance;

/// Compare the replayed arch with exact interior points across extended ranges and both traversal directions.
#[test]
fn nonlinear_parallel_pcurve_replays_exactly() {
    acceptance::nonlinear_parallel_pcurve_replays_exactly();
}

/// Replay cubic, weighted, zero-weight-control and zero-distance sources and compare selected interior points.
#[test]
fn polynomial_and_rational_parallel_sources_replay() {
    acceptance::polynomial_and_rational_parallel_sources_replay();
}

/// Reuse an affine image of a cubic root as a split parameter in both directions after reload.
#[test]
fn selected_parallel_ranges_survive_replay_and_subdivision() {
    acceptance::selected_parallel_ranges_survive_replay_and_subdivision();
}

/// Verify the two admitted spans still share their selected cusp after decoding.
#[test]
fn parallel_cusp_endpoints_remain_selected_on_replay() {
    acceptance::parallel_cusp_endpoints_remain_selected_on_replay();
}

/// Rebuild filled caps and classify points on either side of the parallel after reflection and reversal.
#[test]
fn replayed_parallel_pcurves_reenter_planar_modeling() {
    acceptance::replayed_parallel_pcurves_reenter_planar_modeling();
}

/// Reject invalid ranges, a collapsed source, a newly interior cusp, a missing selector and a rational pole.
#[test]
fn parallel_archives_reject_forged_definitions() {
    acceptance::parallel_archives_reject_forged_definitions();
}

/// Verify source charges, malformed-coordinate precedence, zero-work replay and retry of the selected cusp.
#[test]
fn parallel_archive_limits_and_exhaustion_recover() {
    acceptance::parallel_archive_limits_and_exhaustion_recover();
}

/// Retain the native constructor diagnostic for an unprojectable endpoint in all three record forms.
#[test]
fn rational_source_endpoint_diagnostics() {
    acceptance::rational_source_endpoint_diagnostics();
}
