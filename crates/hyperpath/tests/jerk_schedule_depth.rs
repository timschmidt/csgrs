//! Long-chain regression for the lifetime of the exact phase-length expression.

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    FeedPathElement, JerkRampPhaseProposal, JerkRampSpanProposal, LinePathSegment,
    certify_multi_phase_jerk_ramp_feed_schedule,
};
use hyperreal::Real;

/// Each phase travels one unit in one second. The original left-associated
/// length residual passed solver replay but overflowed the stack on drop.
#[test]
fn release_a_complete_long_jerk_schedule() {
    let count = 32_768;
    let policy = PredicatePolicy::STRICT;
    let point = |x: usize| Point2::new(Real::from(x as i64), Real::zero());
    let route = [FeedPathElement::Line(
        LinePathSegment::new(point(0), point(count), policy).unwrap(),
    )];
    let phase = JerkRampPhaseProposal {
        path_length: Real::one(),
        ramp: JerkRampSpanProposal {
            start_feed: Real::one(),
            end_feed: Real::one(),
            start_acceleration: Real::zero(),
            end_acceleration: Real::zero(),
            traversal_time: Real::one(),
        },
    };
    let report = certify_multi_phase_jerk_ramp_feed_schedule(
        &route,
        &[vec![phase; count]],
        1.into(),
        1.into(),
        1.into(),
        policy,
    )
    .unwrap();
    assert!(report.all_satisfied());
    assert_eq!(report.elements.len(), 1);
    let element = &report.elements[0];
    assert_eq!(element.phases.len(), count);
    assert_eq!(element.continuity.len(), count - 1);
    assert_eq!(element.length_certification.certified_satisfied_rows, 1);
    assert_eq!(
        element.length_certification.rows[0].signed_residual,
        Some(Real::zero())
    );
}
