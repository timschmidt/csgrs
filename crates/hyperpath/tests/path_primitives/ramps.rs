//! Check a constant-jerk ramp against one measured route element.

use super::*;

/// Unit acceleration from rest for ten time units covers 50 and reaches feed ten. Retain
/// the original proposal in the successful report.
#[test]
fn jerk_ramp_feed_schedule_certifies_constant_acceleration_span() {
    let line = strict_segment!(p(0, 0), p(50, 0));
    let route = vec![FeedPathElement::Line(line)];
    let proposal = JerkRampSpanProposal {
        start_feed: Real::zero(),
        end_feed: r(10),
        start_acceleration: r(1),
        end_acceleration: r(1),
        traversal_time: r(10),
    };
    let report = certify_jerk_ramp_feed_schedule(
        &route,
        std::slice::from_ref(&proposal),
        r(12),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.spans.len(), 1);
    assert_eq!(report.spans[0].path_length, r(50));
    assert_eq!(report.spans[0].proposal, proposal);
    assert!(report.all_satisfied());
    assert_eq!(report.first_unsatisfied_span(), None);
}

/// Vary distance, terminal speed and jerk independently. The final ramp changes
/// acceleration by four in three time units against a unit jerk cap.
#[test]
fn jerk_ramp_feed_schedule_reports_distance_velocity_and_jerk_violations() {
    let route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(51, 0),))];
    let distance_mismatch = JerkRampSpanProposal {
        start_feed: Real::zero(),
        end_feed: r(10),
        start_acceleration: r(1),
        end_acceleration: r(1),
        traversal_time: r(10),
    };
    let distance_report = certify_jerk_ramp_feed_schedule(
        &route,
        &[distance_mismatch],
        r(12),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        distance_report.spans[0]
            .certification
            .has_certified_violation()
    );
    assert_eq!(distance_report.first_unsatisfied_span(), Some(0));

    let velocity_mismatch_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(50, 0),))];
    let velocity_mismatch = JerkRampSpanProposal {
        start_feed: Real::zero(),
        end_feed: r(9),
        start_acceleration: r(1),
        end_acceleration: r(1),
        traversal_time: r(10),
    };
    let velocity_report = certify_jerk_ramp_feed_schedule(
        &velocity_mismatch_route,
        &[velocity_mismatch],
        r(12),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        velocity_report.spans[0]
            .certification
            .has_certified_violation()
    );

    let jerk_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(6, 0),))];
    let jerk_mismatch = JerkRampSpanProposal {
        start_feed: r(3),
        end_feed: r(3),
        start_acceleration: r(-2),
        end_acceleration: r(2),
        traversal_time: r(3),
    };
    let jerk_report = certify_jerk_ramp_feed_schedule(
        &jerk_route,
        &[jerk_mismatch],
        r(4),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(jerk_report.spans[0].certification.has_certified_violation());
    for (report, failed, excess) in [
        (distance_report, 6, 6),
        (velocity_report, 5, -2),
        (jerk_report, 4, 7),
    ] {
        let rows = &report.spans[0].certification.rows;
        assert_eq!(rows[failed].signed_residual, Some(r(excess)));
        for (index, row) in rows.iter().enumerate() {
            if index == failed {
                assert!(row.status.is_certified_violation());
            } else {
                assert!(row.status.is_certified_satisfied());
            }
        }
    }
}

/// Reject an empty route, a missing ramp, negative feed, zero duration and zero feed or
/// jerk ceilings before replaying the proposal.
#[test]
fn jerk_ramp_feed_schedule_rejects_shape_and_invalid_inputs() {
    let line = strict_segment!(p(0, 0), p(10, 0));
    let route = vec![FeedPathElement::Line(line)];
    let valid = JerkRampSpanProposal {
        start_feed: Real::zero(),
        end_feed: r(10),
        start_acceleration: r(1),
        end_acceleration: r(1),
        traversal_time: r(10),
    };
    assert_eq!(
        certify_jerk_ramp_feed_schedule(&[], &[], r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_jerk_ramp_feed_schedule(&route, &[], r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::ScheduleShapeMismatch
    );
    let negative_feed = JerkRampSpanProposal {
        start_feed: r(-1),
        ..valid.clone()
    };
    assert_eq!(
        certify_jerk_ramp_feed_schedule(
            &route,
            &[negative_feed],
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    let zero_time = JerkRampSpanProposal {
        traversal_time: Real::zero(),
        ..valid.clone()
    };
    assert_eq!(
        certify_jerk_ramp_feed_schedule(
            &route,
            &[zero_time],
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroTime
    );
    assert_eq!(
        certify_jerk_ramp_feed_schedule(
            &route,
            std::slice::from_ref(&valid),
            Real::zero(),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroFeedRate
    );
    assert_eq!(
        certify_jerk_ramp_feed_schedule(
            &route,
            &[valid],
            r(1),
            r(1),
            Real::zero(),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroJerk
    );
}
