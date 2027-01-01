//! Distinguish phase kinematics, within-element continuity and total distance.

use super::*;

/// Two ramps cover 100/3 and 500/3 units, meeting at feed ten and acceleration two.
/// Check the total and the internal continuity row.
#[test]
fn multi_phase_jerk_ramp_schedule_certifies_length_sum_and_continuity() {
    let route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(200, 0),))];
    let phases = vec![vec![
        JerkRampPhaseProposal {
            path_length: rq(100, 3),
            ramp: JerkRampSpanProposal {
                start_feed: Real::zero(),
                end_feed: r(10),
                start_acceleration: Real::zero(),
                end_acceleration: r(2),
                traversal_time: r(10),
            },
        },
        JerkRampPhaseProposal {
            path_length: rq(500, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(10),
                end_feed: r(20),
                start_acceleration: r(2),
                end_acceleration: Real::zero(),
                traversal_time: r(10),
            },
        },
    ]];
    let report = certify_multi_phase_jerk_ramp_feed_schedule(
        &route,
        &phases,
        r(20),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.elements.len(), 1);
    assert_eq!(report.elements[0].route_length, r(200));
    assert_eq!(report.elements[0].phases.len(), 2);
    assert_eq!(report.elements[0].continuity.len(), 1);
    assert!(report.all_satisfied());
    assert_eq!(report.first_unsatisfied_element(), None);
    assert_eq!(report.elements[0].first_unsatisfied_phase(), None);
}

/// Locate a wrong total length, a one-unit feed jump and an inconsistent second ramp in
/// their respective reports.
#[test]
fn multi_phase_jerk_ramp_schedule_reports_sum_continuity_and_phase_violations() {
    let base = vec![
        JerkRampPhaseProposal {
            path_length: rq(100, 3),
            ramp: JerkRampSpanProposal {
                start_feed: Real::zero(),
                end_feed: r(10),
                start_acceleration: Real::zero(),
                end_acceleration: r(2),
                traversal_time: r(10),
            },
        },
        JerkRampPhaseProposal {
            path_length: rq(500, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(10),
                end_feed: r(20),
                start_acceleration: r(2),
                end_acceleration: Real::zero(),
                traversal_time: r(10),
            },
        },
    ];
    let length_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(201, 0),))];
    let length_report = certify_multi_phase_jerk_ramp_feed_schedule(
        &length_route,
        std::slice::from_ref(&base),
        r(20),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        length_report.elements[0]
            .length_certification
            .has_certified_violation()
    );
    assert_eq!(length_report.first_unsatisfied_element(), Some(0));
    let short = &length_report.elements[0];
    assert_eq!(
        short.length_certification.rows[0].signed_residual,
        Some(r(-1))
    );
    assert_eq!(short.first_unsatisfied_phase(), None);
    assert!(short.continuity[0].all_satisfied());

    let continuity_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(210, 0),))];
    let continuity_phases = vec![vec![
        base[0].clone(),
        JerkRampPhaseProposal {
            path_length: rq(530, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(11),
                end_feed: r(21),
                start_acceleration: r(2),
                end_acceleration: Real::zero(),
                traversal_time: r(10),
            },
        },
    ]];
    let continuity_report = certify_multi_phase_jerk_ramp_feed_schedule(
        &continuity_route,
        &continuity_phases,
        r(25),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(continuity_report.elements[0].continuity[0].has_certified_violation());
    let jump = &continuity_report.elements[0];
    assert!(jump.length_certification.all_satisfied());
    assert_eq!(jump.continuity[0].rows[0].signed_residual, Some(r(-1)));
    assert_eq!(jump.continuity[0].rows[1].signed_residual, Some(r(0)));

    let phase_violation = vec![vec![
        base[0].clone(),
        JerkRampPhaseProposal {
            path_length: rq(500, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(10),
                end_feed: r(30),
                start_acceleration: r(2),
                end_acceleration: Real::zero(),
                traversal_time: r(10),
            },
        },
    ]];
    let phase_report = certify_multi_phase_jerk_ramp_feed_schedule(
        &[FeedPathElement::Line(strict_segment!(p(0, 0), p(200, 0),))],
        &phase_violation,
        r(30),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        phase_report.elements[0].phases[1]
            .certification
            .has_certified_violation()
    );
    assert_eq!(phase_report.elements[0].first_unsatisfied_phase(), Some(1));
    let element = &phase_report.elements[0];
    assert!(element.phases[0].certification.all_satisfied());
    assert_eq!(
        element.phases[1].certification.rows[5].signed_residual,
        Some(r(20))
    );
}

/// Distinguish an empty route and an empty phase list from a phase of zero path length.
#[test]
fn multi_phase_jerk_ramp_schedule_rejects_shape_and_invalid_phase_inputs() {
    let route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(1, 0),))];
    let valid_phase = JerkRampPhaseProposal {
        path_length: r(1),
        ramp: JerkRampSpanProposal {
            start_feed: Real::zero(),
            end_feed: r(1),
            start_acceleration: r(1),
            end_acceleration: r(1),
            traversal_time: r(1),
        },
    };
    assert_eq!(
        certify_multi_phase_jerk_ramp_feed_schedule(
            &[],
            &[],
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_multi_phase_jerk_ramp_feed_schedule(
            &route,
            &[vec![]],
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ScheduleShapeMismatch
    );
    let bad_length = JerkRampPhaseProposal {
        path_length: Real::zero(),
        ..valid_phase.clone()
    };
    assert_eq!(
        certify_multi_phase_jerk_ramp_feed_schedule(
            &route,
            &[vec![bad_length]],
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}
