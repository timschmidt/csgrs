//! Check scalar dispatch during conservative cover of a rational box.

#![cfg(feature = "dispatch-trace")]

use hyperreal::{Rational, Real};
use hypervoxel::{
    ExactBox, GridFrame, LengthUnit, MaterialRegionId, VoxelizationPolicy, voxelize_exact_box,
};

/// Embed a signed numerator over a nonzero denominator as an exact fixture coordinate.
fn q(numerator: i64, denominator: u64) -> Real {
    Rational::fraction(numerator, denominator)
        .expect("nonzero denominator")
        .into()
}

/// Third-unit grid pitches must exercise rational reductions and certify the cover.
#[test]
fn exact_rational_voxelization_does_not_request_approximation() {
    hyperreal::dispatch_trace::reset();
    let _recording = hyperreal::dispatch_trace::recording_scope();

    let frame = GridFrame::new(
        [q(0, 1), q(0, 1), q(0, 1)],
        [q(1, 3), q(1, 3), q(1, 3)],
        2,
        LengthUnit::Unitless,
    )
    .unwrap();
    let solid = ExactBox::new([q(1, 3), q(1, 3), q(1, 3)], [q(2, 3), q(2, 3), q(2, 3)]);
    let (_, report) = voxelize_exact_box(
        frame,
        &solid,
        MaterialRegionId(1),
        VoxelizationPolicy::conservative_cover(),
    )
    .unwrap();
    assert!(report.exact_topology_ready());

    let correlation = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert!(correlation.dispatch_events > 0);
    assert!(correlation.rational_reductions > 0);
    assert_eq!(correlation.approximation_events, 0);
    assert_eq!(correlation.unknown_fact_events, 0);
}
