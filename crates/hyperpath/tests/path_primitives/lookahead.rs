//! Check forward reachability, reverse braking and replay of the selected node speeds.

use super::*;

/// Replay a stopped entry and exit with feed four at both right-angle corners. All three
/// span transitions and both corner limits must certify.
#[test]
fn lookahead_feed_schedule_certifies_local_corner_and_span_speed_nodes() {
    let line0 = strict_segment!(p(0, 0), p(10, 0));
    let line1 = strict_segment!(p(10, 0), p(10, 20));
    let line2 = strict_segment!(p(10, 20), p(30, 20));
    let route = vec![
        FeedPathElement::Line(line0.clone()),
        FeedPathElement::Line(line1.clone()),
        FeedPathElement::Line(line2.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&line0),
        TangentSpan::from_line_segment(&line1),
        TangentSpan::from_line_segment(&line2),
    ];
    let schedule = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![r(4), r(4)],
        corner_radii: vec![r(4), r(4)],
        exit_feed: Real::zero(),
    };
    let report = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &schedule,
        r(5),
        r(4),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.corners.joins.len(), 2);
    assert_eq!(report.spans.len(), 3);
    assert_eq!(
        report.corners.joins[0].class,
        CornerLookaheadJoinClass::RadiusLimitedCorner
    );
    assert_eq!(report.spans[0].path_length, r(10));
    assert_eq!(report.spans[0].start_feed, Real::zero());
    assert_eq!(report.spans[0].end_feed, r(4));
    assert!(report.all_satisfied());
    assert_eq!(report.first_unsatisfied_span(), None);
}

/// From rest the first two reachable speeds are √2 and √202. Braking to rest over the
/// last unit reduces the second to √2.
#[test]
fn lookahead_planner_propagates_exact_forward_and_reverse_reachability() {
    let line0 = strict_segment!(p(0, 0), p(1, 0));
    let line1 = strict_segment!(p(1, 0), p(1, 100));
    let line2 = strict_segment!(p(1, 100), p(2, 100));
    let route = vec![
        FeedPathElement::Line(line0.clone()),
        FeedPathElement::Line(line1.clone()),
        FeedPathElement::Line(line2.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&line0),
        TangentSpan::from_line_segment(&line1),
        TangentSpan::from_line_segment(&line2),
    ];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(100), r(100)],
        corner_radii: vec![r(10_000), r(10_000)],
        maximum_exit_feed: Real::zero(),
    };

    let planned = plan_lookahead_feed_schedule(
        &route,
        &spans,
        &limits,
        r(100),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let sqrt_two = r(2).sqrt().unwrap();
    let sqrt_two_hundred_two = r(202).sqrt().unwrap();

    assert_eq!(
        planned.effective_node_feed_limits,
        vec![Real::zero(), r(100), r(100), Real::zero()]
    );
    assert_eq!(
        planned.forward_node_feeds,
        vec![
            Real::zero(),
            sqrt_two.clone(),
            sqrt_two_hundred_two,
            Real::zero(),
        ]
    );
    assert_eq!(planned.schedule.entry_feed, Real::zero());
    assert_eq!(
        planned.schedule.corner_feeds,
        vec![sqrt_two.clone(), sqrt_two]
    );
    assert_eq!(planned.schedule.exit_feed, Real::zero());
    assert_eq!(planned.caller_limit_certifications.len(), 4);
    assert!(planned.all_satisfied());
    assert_eq!(planned.certification.first_unsatisfied_span(), None);
}

/// A straight join can pass at five despite zero radius. A reversal forces zero, and the
/// caller can also require a stop at the straight join.
#[test]
fn lookahead_planner_distinguishes_g1_caller_stops_and_reversals() {
    let line0 = strict_segment!(p(0, 0), p(5, 0));
    let line1 = strict_segment!(p(5, 0), p(10, 0));
    let line2 = strict_segment!(p(10, 0), p(5, 0));
    let route = vec![
        FeedPathElement::Line(line0.clone()),
        FeedPathElement::Line(line1.clone()),
        FeedPathElement::Line(line2.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&line0),
        TangentSpan::from_line_segment(&line1),
        TangentSpan::from_line_segment(&line2),
    ];
    let moving_limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(5), r(5)],
        corner_radii: vec![Real::zero(), r(100)],
        maximum_exit_feed: Real::zero(),
    };

    let moving = plan_lookahead_feed_schedule(
        &route,
        &spans,
        &moving_limits,
        r(10),
        r(10),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(moving.schedule.corner_feeds, vec![r(5), Real::zero()]);
    assert_eq!(
        moving.certification.corners.joins[0].class,
        CornerLookaheadJoinClass::StraightThrough
    );
    assert_eq!(
        moving.certification.corners.joins[1].class,
        CornerLookaheadJoinClass::ReversalStop
    );
    assert!(moving.all_satisfied());

    let stopped_limits = LookaheadFeedPlanningLimits {
        maximum_corner_feeds: vec![Real::zero(), Real::zero()],
        ..moving_limits
    };
    let stopped = plan_lookahead_feed_schedule(
        &route,
        &spans,
        &stopped_limits,
        r(10),
        r(10),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        stopped.schedule.corner_feeds,
        vec![Real::zero(), Real::zero()]
    );
    assert!(stopped.all_satisfied());
}

/// Reject an extra corner on a single span and a negative entry ceiling before
/// constructing a speed proposal.
#[test]
fn lookahead_planner_rejects_invalid_policy_before_proposal() {
    let line = strict_segment!(p(0, 0), p(1, 0));
    let route = vec![FeedPathElement::Line(line.clone())];
    let spans = vec![TangentSpan::from_line_segment(&line)];
    let shape_mismatch = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![Real::zero()],
        corner_radii: vec![],
        maximum_exit_feed: Real::zero(),
    };
    assert_eq!(
        plan_lookahead_feed_schedule(
            &route,
            &spans,
            &shape_mismatch,
            r(1),
            r(1),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::ScheduleShapeMismatch
    );

    let negative_entry = LookaheadFeedPlanningLimits {
        maximum_entry_feed: r(-1),
        maximum_corner_feeds: vec![],
        corner_radii: vec![],
        maximum_exit_feed: Real::zero(),
    };
    assert_eq!(
        plan_lookahead_feed_schedule(
            &route,
            &spans,
            &negative_entry,
            r(1),
            r(1),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
}

/// A permitted corner speed can exceed what the incoming unit span can reach. Check a
/// separate violation of the radius constraint.
#[test]
fn lookahead_feed_schedule_reports_corner_and_transition_violations() {
    let line0 = strict_segment!(p(0, 0), p(1, 0));
    let line1 = strict_segment!(p(1, 0), p(1, 1));
    let route = vec![
        FeedPathElement::Line(line0.clone()),
        FeedPathElement::Line(line1.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&line0),
        TangentSpan::from_line_segment(&line1),
    ];
    let transition_violation = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![r(10)],
        corner_radii: vec![r(100)],
        exit_feed: r(10),
    };
    let transition_report = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &transition_violation,
        r(20),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(transition_report.corners.all_satisfied());
    assert!(
        transition_report.spans[0]
            .certification
            .has_certified_violation()
    );
    assert_eq!(transition_report.first_unsatisfied_span(), Some(0));
    assert_eq!(
        transition_report.spans[0].certification.rows[2].signed_residual,
        Some(r(98))
    );
    assert!(transition_report.spans[1].certification.all_satisfied());

    let corner_violation = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![r(5)],
        corner_radii: vec![r(1)],
        exit_feed: Real::zero(),
    };
    let corner_report = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &corner_violation,
        r(20),
        r(4),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        corner_report.corners.joins[0]
            .certification
            .has_certified_violation()
    );
    assert_eq!(
        corner_report.corners.joins[0].certification.rows[1].signed_residual,
        Some(r(21))
    );
    assert_eq!(
        corner_report.spans[0].certification.rows[2].signed_residual,
        Some(r(17))
    );
    assert_eq!(
        corner_report.spans[1].certification.rows[3].signed_residual,
        Some(r(17))
    );

    // Remove both speed changes while retaining the same turn at speed five.
    let constant = LookaheadFeedSchedule {
        entry_feed: r(5),
        exit_feed: r(5),
        ..corner_violation
    };
    let isolated = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &constant,
        r(20),
        r(4),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(isolated.first_unsatisfied_span(), None);
    assert_eq!(isolated.corners.first_unsatisfied_join(), Some(0));
    assert_eq!(
        isolated.corners.joins[0].certification.rows[1].signed_residual,
        Some(r(21))
    );
    assert!(!isolated.all_satisfied());
}

/// The schedule permits zero radius at a right-angle corner only with zero feed there.
#[test]
fn lookahead_zero_radius_represents_an_unblended_exact_stop() {
    let line0 = strict_segment!(p(0, 0), p(1, 0));
    let line1 = strict_segment!(p(1, 0), p(1, 1));
    let route = vec![
        FeedPathElement::Line(line0.clone()),
        FeedPathElement::Line(line1.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&line0),
        TangentSpan::from_line_segment(&line1),
    ];
    let stopped = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![Real::zero()],
        corner_radii: vec![Real::zero()],
        exit_feed: Real::zero(),
    };
    let stopped_report = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &stopped,
        r(10),
        r(10),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        stopped_report.corners.joins[0].class,
        CornerLookaheadJoinClass::RadiusLimitedCorner
    );
    assert!(stopped_report.all_satisfied());

    let moving = LookaheadFeedSchedule {
        corner_feeds: vec![r(1)],
        ..stopped
    };
    let moving_report = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &moving,
        r(10),
        r(10),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        moving_report.corners.joins[0]
            .certification
            .has_certified_violation()
    );
}

/// For a single line check missing geometry, surplus corner data, a negative entry and
/// zero process limits before replay.
#[test]
fn lookahead_feed_schedule_rejects_shape_and_invalid_process_inputs() {
    let line = strict_segment!(p(0, 0), p(10, 0));
    let route = vec![FeedPathElement::Line(line.clone())];
    let spans = vec![TangentSpan::from_line_segment(&line)];
    let valid_schedule = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![],
        corner_radii: vec![],
        exit_feed: Real::zero(),
    };

    assert_eq!(
        certify_lookahead_feed_schedule(
            &[],
            &[],
            &valid_schedule,
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    let wrong_shape = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![r(1)],
        corner_radii: vec![],
        exit_feed: Real::zero(),
    };
    assert_eq!(
        certify_lookahead_feed_schedule(
            &route,
            &spans,
            &wrong_shape,
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ScheduleShapeMismatch
    );
    let negative_entry = LookaheadFeedSchedule {
        entry_feed: r(-1),
        corner_feeds: vec![],
        corner_radii: vec![],
        exit_feed: Real::zero(),
    };
    assert_eq!(
        certify_lookahead_feed_schedule(
            &route,
            &spans,
            &negative_entry,
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    assert_eq!(
        certify_lookahead_feed_schedule(
            &route,
            &spans,
            &valid_schedule,
            Real::zero(),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroFeedRate
    );
    assert_eq!(
        certify_lookahead_feed_schedule(
            &route,
            &spans,
            &valid_schedule,
            r(1),
            Real::zero(),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroAcceleration
    );
}
