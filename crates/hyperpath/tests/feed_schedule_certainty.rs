//! Regression witnesses for scalar decisions retained by feed planning and replay.
use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    FeedPathElement, LinePathSegment, LinePathSegmentError, LookaheadFeedPlanningLimits,
    LookaheadFeedSchedule, RouteCertificationError, SegmentParameterOrder, TangentSpan,
    certify_acceleration_limited_feed_time, certify_acceleration_limited_feed_time_for_path,
    certify_constant_feed_time, certify_constant_feed_time_for_path,
    certify_corner_lookahead_limits, certify_lookahead_feed_schedule,
    certify_symmetric_jerk_limited_feed_time, certify_symmetric_jerk_limited_feed_time_for_path,
    plan_jerk_feasible_lookahead_schedule, plan_lookahead_feed_schedule,
};
use hyperreal::Real;

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Constructs a directed unit interval on the x axis.
fn unit_line(start: i64) -> LinePathSegment {
    LinePathSegment::new(
        Point2::new(start.into(), Real::zero()),
        Point2::new((start + 1).into(), Real::zero()),
        PredicatePolicy::STRICT,
    )
    .unwrap()
}

/// Cached endpoint bounds and axis facts must remain usable by a subsequent strict observer.
#[test]
fn unproved_coordinate_ties_cannot_enter_segment_facts_or_parameter_order() {
    let h = hidden_positive();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let start = Point2::new(0.into(), h.clone());
        let end = Point2::new(1.into(), 0.into());
        for (a, b) in [(start.clone(), end.clone()), (end, start)] {
            assert_eq!(
                LinePathSegment::new(a, b, policy).unwrap_err(),
                LinePathSegmentError::PredicateUnresolved
            );
        }
        let origin = Point2::new(0.into(), 0.into());
        let tiny = Point2::new(h.clone(), 0.into());
        assert_eq!(
            unit_line(0).compare_points_along(&tiny, &origin, policy),
            SegmentParameterOrder::Unknown
        );
    }
}

/// A zero-length segment has no inverse point parameter.
#[test]
fn a_collapsed_segment_has_no_parameter_order_even_at_its_image() {
    let origin = Point2::new(0.into(), 0.into());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let collapsed = LinePathSegment::new(origin.clone(), origin.clone(), policy).unwrap();
        assert_eq!(
            collapsed.compare_points_along(&origin, &origin, policy),
            SegmentParameterOrder::Unknown
        );
    }
}

/// Replays the same uncertified time sign through all three profile families and both route representations.
#[test]
fn traversal_time_requires_a_certified_nonnegative_sign() {
    let lines = [unit_line(0)];
    let path = [FeedPathElement::Line(lines[0].clone())];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let time = -hidden_positive();
        let expected = RouteCertificationError::PredicateUnresolved;
        assert_eq!(
            certify_constant_feed_time(&lines, 1.into(), time.clone(), policy).unwrap_err(),
            expected
        );
        assert_eq!(
            certify_constant_feed_time_for_path(&path, 1.into(), time.clone(), policy).unwrap_err(),
            expected
        );
        assert_eq!(
            certify_acceleration_limited_feed_time(
                &lines,
                1.into(),
                1.into(),
                time.clone(),
                policy
            )
            .unwrap_err(),
            expected
        );
        assert_eq!(
            certify_acceleration_limited_feed_time_for_path(
                &path,
                1.into(),
                1.into(),
                time.clone(),
                policy
            )
            .unwrap_err(),
            expected
        );
        assert_eq!(
            certify_symmetric_jerk_limited_feed_time(
                &lines,
                1.into(),
                1.into(),
                1.into(),
                time.clone(),
                policy
            )
            .unwrap_err(),
            expected
        );
        assert_eq!(
            certify_symmetric_jerk_limited_feed_time_for_path(
                &path,
                1.into(),
                1.into(),
                1.into(),
                time,
                policy
            )
            .unwrap_err(),
            expected
        );
    }
}

/// A positive cruise distance below the terminal approximation scale cannot select the boundary equation.
#[test]
fn profile_classification_requires_proof_at_the_triangular_trapezoidal_boundary() {
    let lines = [unit_line(0)];
    let path = [FeedPathElement::Line(lines[0].clone())];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for acceleration in [
            Real::one() + hidden_positive(),
            Real::one() - hidden_positive(),
        ] {
            let expected = RouteCertificationError::UnknownFeedProfile;
            assert_eq!(
                certify_acceleration_limited_feed_time(
                    &lines,
                    1.into(),
                    acceleration.clone(),
                    2.into(),
                    policy
                )
                .unwrap_err(),
                expected
            );
            assert_eq!(
                certify_acceleration_limited_feed_time_for_path(
                    &path,
                    1.into(),
                    acceleration,
                    2.into(),
                    policy
                )
                .unwrap_err(),
                expected
            );
        }
    }
}

/// A straight join's cap and squared-speed constraints alone cannot exclude a tiny negative speed.
#[test]
fn a_negative_join_feed_cannot_certify_as_an_approximate_stop() {
    let lines = [unit_line(0), unit_line(1)];
    let spans = lines.each_ref().map(TangentSpan::from_line_segment);
    let route = lines.map(FeedPathElement::Line);
    let negative = -hidden_positive();
    let schedule = LookaheadFeedSchedule {
        entry_feed: 0.into(),
        corner_feeds: vec![negative.clone()],
        corner_radii: vec![1.into()],
        exit_feed: 0.into(),
    };
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: 0.into(),
        maximum_corner_feeds: vec![negative.clone()],
        corner_radii: vec![1.into()],
        maximum_exit_feed: 0.into(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let expected = RouteCertificationError::PredicateUnresolved;
        assert_eq!(
            certify_corner_lookahead_limits(
                &spans,
                negative.clone(),
                1.into(),
                1.into(),
                1.into(),
                policy
            )
            .unwrap_err(),
            expected
        );
        assert_eq!(
            certify_lookahead_feed_schedule(&route, &spans, &schedule, 1.into(), 1.into(), policy)
                .unwrap_err(),
            expected
        );
        assert_eq!(
            plan_lookahead_feed_schedule(&route, &spans, &limits, 1.into(), 1.into(), policy)
                .unwrap_err(),
            expected
        );
        assert_eq!(
            plan_jerk_feasible_lookahead_schedule(
                &route,
                &spans,
                &limits,
                1.into(),
                1.into(),
                1.into(),
                0,
                policy
            )
            .unwrap_err(),
            expected
        );
    }
}

/// A later deceleration cap can mask a wrong initial minimum in the final schedule.
#[test]
fn the_effective_node_cap_requires_a_certified_minimum() {
    let lines = [unit_line(0)];
    let spans = lines.each_ref().map(TangentSpan::from_line_segment);
    let route = lines.map(FeedPathElement::Line);
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::one() + hidden_positive(),
        maximum_corner_feeds: vec![],
        corner_radii: vec![],
        maximum_exit_feed: 0.into(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let accel = (Real::one() / Real::from(8)).unwrap();
        assert_eq!(
            plan_lookahead_feed_schedule(&route, &spans, &limits, 1.into(), accel, policy)
                .unwrap_err(),
            RouteCertificationError::PredicateUnresolved
        );
    }
}

/// Exact rational accelerations on either side of the profile switch retain
/// their distinct equations even at a separation smaller than 2⁻⁵¹².
#[test]
fn certified_subprecision_profiles_replay_their_own_traversal_times() {
    use hyperpath::AccelerationLimitedFeedProfileClass::{Boundary, Trapezoidal, Triangular};
    let route = [unit_line(0)];
    let path = [FeedPathElement::Line(route[0].clone())];
    let delta = Real::from(2).powi_i64(-600).unwrap();
    let root = Real::one() - &delta;
    let triangular_acceleration = &root * &root;
    let cruise_acceleration = Real::one() + &delta;
    for (acceleration, time, class) in [
        (
            triangular_acceleration,
            (Real::from(2) / root).unwrap(),
            Triangular,
        ),
        (Real::one(), Real::from(2), Boundary),
        (
            cruise_acceleration.clone(),
            Real::one() + (Real::one() / cruise_acceleration).unwrap(),
            Trapezoidal,
        ),
    ] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for report in [
                certify_acceleration_limited_feed_time(
                    &route,
                    1.into(),
                    acceleration.clone(),
                    time.clone(),
                    policy,
                ),
                certify_acceleration_limited_feed_time_for_path(
                    &path,
                    1.into(),
                    acceleration.clone(),
                    time.clone(),
                    policy,
                ),
            ] {
                let report = report.unwrap();
                assert_eq!(report.profile, class);
                assert!(report.certification.all_satisfied());
            }
        }
    }
}

/// A certified small positive feed gets a full monotonic transition; a stop
/// at both ends leaves a positive-length element for a rest-to-rest planner.
#[test]
fn tiny_constant_motion_and_two_stops_have_distinct_transition_evidence() {
    let lines = [unit_line(0)];
    let spans = lines.each_ref().map(TangentSpan::from_line_segment);
    let route = lines.map(FeedPathElement::Line);
    for feed in [Real::zero(), Real::from(2).powi_i64(-600).unwrap()] {
        let limits = LookaheadFeedPlanningLimits {
            maximum_entry_feed: feed.clone(),
            maximum_corner_feeds: vec![],
            corner_radii: vec![],
            maximum_exit_feed: feed.clone(),
        };
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let plan = plan_jerk_feasible_lookahead_schedule(
                &route,
                &spans,
                &limits,
                1.into(),
                1.into(),
                1.into(),
                0,
                policy,
            )
            .unwrap();
            assert!(plan.all_satisfied());
            assert_eq!(plan.schedule.entry_feed, feed);
            assert_eq!(plan.schedule.exit_feed, feed);
            assert_eq!(plan.span_transitions.len(), 1);
            if feed.definitely_zero() {
                assert!(plan.positive_node_components.is_empty());
                assert!(plan.span_transitions[0].is_none());
            } else {
                let [component] = plan.positive_node_components.as_slice() else {
                    panic!("one moving component")
                };
                assert_eq!(
                    (
                        component.first_node_index,
                        component.last_node_index,
                        component.uniform_halvings
                    ),
                    (0, 1, 0)
                );
                let transition = plan.span_transitions[0].as_ref().unwrap();
                assert!(transition.all_satisfied());
                let [first, second] = transition.phases.as_slice() else {
                    panic!("two equal-duration phases")
                };
                for phase in [first, second] {
                    assert_eq!(
                        &phase.ramp.traversal_time * &feed * Real::from(2),
                        Real::one()
                    );
                    assert_eq!(phase.path_length.clone() * Real::from(2), Real::one());
                }
            }
        }
    }
}

/// Each span can maintain unit feed, yet the reversal between them requires a stop.
#[test]
fn a_missing_reversal_cannot_turn_a_join_violation_into_success() {
    let out = unit_line(0);
    let back = LinePathSegment::new(
        out.end().clone(),
        out.start().clone(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let lines = [out, back];
    let spans = lines.each_ref().map(TangentSpan::from_line_segment);
    let route = lines.map(FeedPathElement::Line);
    let schedule = LookaheadFeedSchedule {
        entry_feed: 1.into(),
        corner_feeds: vec![1.into()],
        corner_radii: vec![1.into()],
        exit_feed: 1.into(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut report =
            certify_lookahead_feed_schedule(&route, &spans, &schedule, 2.into(), 2.into(), policy)
                .unwrap();
        assert_eq!(report.first_unsatisfied_span(), None);
        assert_eq!(report.corners.first_unsatisfied_join(), Some(0));
        assert!(!report.all_satisfied());
        report.corners.joins.clear();
        assert!(!report.all_satisfied());
    }
}

/// Positive endpoint components cover the outer spans only. The middle span has two stops.
#[test]
fn jerk_lookahead_accounts_for_each_node_and_moving_span() {
    let lines = [unit_line(0), unit_line(1), unit_line(2)];
    let spans = lines.each_ref().map(TangentSpan::from_line_segment);
    let route = lines.map(FeedPathElement::Line);
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: 1.into(),
        maximum_corner_feeds: vec![0.into(), 0.into()],
        corner_radii: vec![1.into(), 1.into()],
        maximum_exit_feed: 1.into(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut plan = plan_jerk_feasible_lookahead_schedule(
            &route,
            &spans,
            &limits,
            2.into(),
            4.into(),
            4.into(),
            0,
            policy,
        )
        .unwrap();
        assert!(plan.all_satisfied());
        assert!(matches!(
            plan.span_transitions.as_slice(),
            [Some(_), None, Some(_)]
        ));
        let first = plan.span_transitions[0].take();
        assert!(!plan.all_satisfied());
        plan.span_transitions[1] = first;
        assert!(!plan.all_satisfied());
        plan.span_transitions.swap(0, 1);
        assert!(plan.all_satisfied());
        let mut invalid = plan.clone();
        invalid.positive_node_components[1].last_node_index = u64::MAX;
        assert!(!invalid.all_satisfied());
        let mut missing = plan.clone();
        missing.acceleration_plan.forward_node_feeds.pop();
        assert!(!missing.all_satisfied());
        plan.caller_limit_certifications.pop();
        assert!(!plan.all_satisfied());
    }
}

/// The last join reverses. Removing its failed stop row must not turn
/// the straight prefix into a certificate for the chain.
#[test]
fn corner_replay_cannot_discard_the_last_join() {
    let reversal = LinePathSegment::new(
        Point2::new(2.into(), 0.into()),
        Point2::new(1.into(), 0.into()),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let spans = [unit_line(0), unit_line(1), reversal]
        .each_ref()
        .map(TangentSpan::from_line_segment);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut report =
            certify_corner_lookahead_limits(&spans, 1.into(), 2.into(), 2.into(), 1.into(), policy)
                .unwrap();
        assert_eq!(report.first_unsatisfied_join(), Some(1));
        assert!(
            report
                .joins
                .pop()
                .unwrap()
                .certification
                .has_certified_violation()
        );
        assert!(!report.all_satisfied());
        assert_eq!(report.first_unsatisfied_join(), Some(1));
    }
}

/// Neither cap near two can limit a reversal or a radius-one corner at unit acceleration.
#[test]
fn a_geometric_limit_can_settle_an_undecided_pair_of_speed_caps() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (x, y, expected) in [(0, 0, 0), (1, 1, 1)] {
            let lines = [
                unit_line(0),
                LinePathSegment::new(
                    Point2::new(1.into(), 0.into()),
                    Point2::new(x.into(), y.into()),
                    policy,
                )
                .unwrap(),
            ];
            let spans = lines.each_ref().map(TangentSpan::from_line_segment);
            let route = lines.map(FeedPathElement::Line);
            let limits = LookaheadFeedPlanningLimits {
                maximum_entry_feed: 0.into(),
                maximum_corner_feeds: vec![Real::from(2) + hidden_positive()],
                corner_radii: vec![1.into()],
                maximum_exit_feed: 0.into(),
            };
            let plan =
                plan_lookahead_feed_schedule(&route, &spans, &limits, 2.into(), 1.into(), policy)
                    .unwrap();
            assert_eq!(plan.effective_node_feed_limits[1], Real::from(expected));
            assert_eq!(plan.schedule.corner_feeds, [Real::from(expected)]);
            assert!(plan.all_satisfied());
        }
    }
}

/// Removing an entire suffix must leave evidence of both missing reports.
#[test]
fn a_schedule_with_matching_prefix_lengths_is_still_incomplete() {
    let lines = [unit_line(0), unit_line(1)];
    let spans = lines.each_ref().map(TangentSpan::from_line_segment);
    let route = lines.map(FeedPathElement::Line);
    let schedule = LookaheadFeedSchedule {
        entry_feed: 1.into(),
        corner_feeds: vec![1.into()],
        corner_radii: vec![0.into()],
        exit_feed: 3.into(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut report =
            certify_lookahead_feed_schedule(&route, &spans, &schedule, 2.into(), 2.into(), policy)
                .unwrap();
        assert_eq!(report.first_unsatisfied_span(), Some(1));
        report.spans.pop();
        report.corners.joins.pop();
        assert!(!report.all_satisfied());
        assert_eq!(report.first_unsatisfied_span(), Some(1));
        assert_eq!(report.corners.first_unsatisfied_join(), Some(0));
    }
}

/// Fail one reservation on the current thread without affecting parallel replay.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// A refused corner or span report must not expose a partial schedule.
#[test]
fn a_refused_lookahead_report_is_retryable() {
    use hyperpath::{CornerLookaheadJoinReport, LookaheadSpanTransitionReport};
    use std::alloc::Layout;

    let lines = (0..17).map(unit_line).collect::<Vec<_>>();
    let spans = lines
        .iter()
        .map(TangentSpan::from_line_segment)
        .collect::<Vec<_>>();
    let route = lines
        .into_iter()
        .map(FeedPathElement::Line)
        .collect::<Vec<_>>();
    let schedule = LookaheadFeedSchedule {
        entry_feed: 1.into(),
        corner_feeds: vec![1.into(); 16],
        corner_radii: vec![0.into(); 16],
        exit_feed: 1.into(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let build = || {
            certify_lookahead_feed_schedule(&route, &spans, &schedule, 2.into(), 2.into(), policy)
        };
        for (elements, layout) in [
            (16, Layout::array::<CornerLookaheadJoinReport>(16).unwrap()),
            (
                17,
                Layout::array::<LookaheadSpanTransitionReport>(17).unwrap(),
            ),
        ] {
            assert_eq!(
                test_allocation::refuse(Some(layout), 0, build).unwrap_err(),
                RouteCertificationError::StorageUnavailable {
                    elements,
                    element_bytes: layout.size() / elements,
                }
            );
            assert!(build().unwrap().all_satisfied());
        }
    }
}

/// The moving component covers both spans. Losing either its whole range or
/// the final transition and the matching positive endpoint must fail replay.
#[test]
fn transition_removal_cannot_be_hidden_by_editing_the_component_list() {
    let lines = [unit_line(0), unit_line(1)];
    let spans = lines.each_ref().map(TangentSpan::from_line_segment);
    let route = lines.map(FeedPathElement::Line);
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: 1.into(),
        maximum_corner_feeds: vec![1.into()],
        corner_radii: vec![0.into()],
        maximum_exit_feed: 1.into(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut plan = plan_jerk_feasible_lookahead_schedule(
            &route,
            &spans,
            &limits,
            2.into(),
            4.into(),
            4.into(),
            0,
            policy,
        )
        .unwrap();
        assert!(plan.all_satisfied());
        assert_eq!(plan.positive_node_components.len(), 1);
        assert!(plan.span_transitions.iter().all(Option::is_some));
        let mut erased = plan.clone();
        erased.positive_node_components.clear();
        erased.span_transitions.fill(None);
        assert!(!erased.all_satisfied());
        plan.positive_node_components[0].last_node_index = 0;
        plan.span_transitions[1] = None;
        assert!(!plan.all_satisfied());
    }
}

/// Refusing the transition table is a storage failure even if refinement
/// succeeds on its final allowed attempt. A retry can reuse the same inputs.
#[test]
fn jerk_transition_storage_is_independent_of_the_halving_budget() {
    use hyperpath::PlannedMonotonicJerkTransition;
    use std::alloc::Layout;
    let lines = (0..17).map(unit_line).collect::<Vec<_>>();
    let spans = lines
        .iter()
        .map(TangentSpan::from_line_segment)
        .collect::<Vec<_>>();
    let route = lines
        .into_iter()
        .map(FeedPathElement::Line)
        .collect::<Vec<_>>();
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: 1.into(),
        maximum_corner_feeds: vec![0.into(); 16],
        corner_radii: vec![0.into(); 16],
        maximum_exit_feed: 0.into(),
    };
    let layout = Layout::array::<Option<PlannedMonotonicJerkTransition>>(route.len()).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let build = |budget| {
            plan_jerk_feasible_lookahead_schedule(
                &route,
                &spans,
                &limits,
                2.into(),
                2.into(),
                (Real::one() / Real::from(2)).unwrap(),
                budget,
                policy,
            )
        };
        assert_eq!(
            build(0).unwrap_err(),
            RouteCertificationError::JerkRefinementBudgetExceeded
        );
        assert_eq!(
            test_allocation::refuse(Some(layout), 0, || build(1)).unwrap_err(),
            RouteCertificationError::StorageUnavailable {
                elements: route.len(),
                element_bytes: layout.size() / route.len(),
            }
        );
        let retry = build(1).unwrap();
        assert!(retry.all_satisfied());
        assert_eq!(retry.positive_node_components[0].uniform_halvings, 1);
        assert_eq!(retry.span_transitions.len(), route.len());
        assert!(retry.span_transitions[0].is_some());
        assert!(retry.span_transitions[1..].iter().all(Option::is_none));
    }
}

/// Stop on the first proved violation even after an undecided feed.
/// A zero acceleration settles rejection without checking time.
#[cfg(feature = "dispatch-trace")]
#[test]
fn timing_checks_only_the_signs_needed_to_reject_the_request() {
    use hyperreal::dispatch_trace;
    let lines = [unit_line(0)];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (feed, expected, checks) in [
            ((-1).into(), RouteCertificationError::NegativeFeedRate, 1),
            (
                hidden_positive(),
                RouteCertificationError::ZeroAcceleration,
                2,
            ),
        ] {
            dispatch_trace::reset();
            let error = dispatch_trace::with_recording(|| {
                certify_acceleration_limited_feed_time(&lines, feed, 0.into(), (-1).into(), policy)
            })
            .unwrap_err();
            let trace = dispatch_trace::take_trace();
            assert_eq!(error, expected);
            assert_eq!(
                trace.operation_count("hyperlimit", "resolve_real_sign_direct"),
                checks
            );
            assert_eq!(trace.correlation_summary().approximation_events, 0);
        }
    }
}

/// An undecided feed cannot make a negative time, zero acceleration or
/// negative jerk admissible. The axial and mixed metrics must agree.
#[test]
fn independent_time_and_process_errors_survive_a_missing_feed_sign() {
    use RouteCertificationError::{NegativeJerk, NegativeTime, ZeroAcceleration};
    let lines = [unit_line(0)];
    let route = [FeedPathElement::Line(lines[0].clone())];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let feed = hidden_positive();
        let errors = [
            certify_constant_feed_time(&lines, feed.clone(), (-1).into(), policy).unwrap_err(),
            certify_constant_feed_time_for_path(&route, feed.clone(), (-1).into(), policy)
                .unwrap_err(),
            certify_acceleration_limited_feed_time(
                &lines,
                feed.clone(),
                0.into(),
                (-1).into(),
                policy,
            )
            .unwrap_err(),
            certify_acceleration_limited_feed_time_for_path(
                &route,
                feed.clone(),
                0.into(),
                (-1).into(),
                policy,
            )
            .unwrap_err(),
            certify_symmetric_jerk_limited_feed_time(
                &lines,
                feed.clone(),
                1.into(),
                (-1).into(),
                1.into(),
                policy,
            )
            .unwrap_err(),
            certify_symmetric_jerk_limited_feed_time_for_path(
                &route,
                feed,
                1.into(),
                (-1).into(),
                1.into(),
                policy,
            )
            .unwrap_err(),
        ];
        assert_eq!(
            errors,
            [
                NegativeTime,
                NegativeTime,
                ZeroAcceleration,
                ZeroAcceleration,
                NegativeJerk,
                NegativeJerk
            ]
        );
    }
}

/// An invalid radius rejects both planning and replay even when an earlier
/// feed cannot be ordered. A negative entry also rules out jerk refinement.
#[test]
fn independent_corner_errors_survive_missing_speed_or_jerk_signs() {
    use RouteCertificationError::{NegativeCornerRadius, NegativeFeedRate, ZeroCornerRadius};
    let lines = [unit_line(0), unit_line(1)];
    let spans = lines.each_ref().map(TangentSpan::from_line_segment);
    let route = lines.map(FeedPathElement::Line);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let schedule = LookaheadFeedSchedule {
            entry_feed: hidden_positive(),
            exit_feed: 0.into(),
            corner_feeds: vec![1.into()],
            corner_radii: vec![(-1).into()],
        };
        let mut limits = LookaheadFeedPlanningLimits {
            maximum_entry_feed: schedule.entry_feed.clone(),
            maximum_exit_feed: 0.into(),
            maximum_corner_feeds: schedule.corner_feeds.clone(),
            corner_radii: schedule.corner_radii.clone(),
        };
        let corner = certify_corner_lookahead_limits(
            &spans,
            hidden_positive(),
            1.into(),
            1.into(),
            0.into(),
            policy,
        )
        .unwrap_err();
        let replay =
            certify_lookahead_feed_schedule(&route, &spans, &schedule, 1.into(), 1.into(), policy)
                .unwrap_err();
        let plan =
            plan_lookahead_feed_schedule(&route, &spans, &limits, 1.into(), 1.into(), policy)
                .unwrap_err();
        limits.maximum_entry_feed = (-1).into();
        let jerk = plan_jerk_feasible_lookahead_schedule(
            &route,
            &spans,
            &limits,
            1.into(),
            1.into(),
            hidden_positive(),
            0,
            policy,
        )
        .unwrap_err();
        assert_eq!(
            [corner, replay, plan, jerk],
            [
                ZeroCornerRadius,
                NegativeCornerRadius,
                NegativeCornerRadius,
                NegativeFeedRate
            ]
        );
    }
}

/// Check the remaining proposals and later elements after an uncertain
/// endpoint or assigned length. No solver row can repair a zero duration.
#[test]
fn independent_ramp_errors_survive_missing_signs_across_elements() {
    use RouteCertificationError::{NegativeFeedRate, PredicateUnresolved, ZeroTime};
    use hyperpath::{
        JerkRampPhaseProposal, JerkRampSpanProposal, certify_jerk_ramp_feed_schedule,
        certify_multi_phase_jerk_ramp_feed_schedule, plan_monotonic_jerk_transition,
    };
    let route = [
        FeedPathElement::Line(unit_line(0)),
        FeedPathElement::Line(unit_line(1)),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ramp = JerkRampSpanProposal {
            start_feed: 1.into(),
            end_feed: 1.into(),
            start_acceleration: 0.into(),
            end_acceleration: 0.into(),
            traversal_time: 1.into(),
        };
        let hidden = JerkRampSpanProposal {
            start_feed: hidden_positive(),
            ..ramp.clone()
        };
        let invalid = JerkRampSpanProposal {
            traversal_time: 0.into(),
            ..ramp.clone()
        };
        let check = |proposals: &[JerkRampSpanProposal], cap| {
            certify_jerk_ramp_feed_schedule(&route, proposals, cap, 1.into(), 1.into(), policy)
                .unwrap_err()
        };
        let unresolved = check(&[hidden.clone(), ramp.clone()], 1.into());
        let after_feed = check(&[hidden, invalid.clone()], 1.into());
        let after_cap = check(&[ramp.clone(), invalid.clone()], hidden_positive());
        let phases = [
            vec![JerkRampPhaseProposal {
                path_length: hidden_positive(),
                ramp,
            }],
            vec![JerkRampPhaseProposal {
                path_length: 1.into(),
                ramp: invalid,
            }],
        ];
        let after_length = certify_multi_phase_jerk_ramp_feed_schedule(
            &route,
            &phases,
            1.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap_err();
        let transition = plan_monotonic_jerk_transition(
            &route[0],
            hidden_positive(),
            (-1).into(),
            1.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap_err();
        assert_eq!(
            [unresolved, after_feed, after_cap, after_length, transition],
            [
                PredicateUnresolved,
                ZeroTime,
                ZeroTime,
                ZeroTime,
                NegativeFeedRate
            ]
        );
    }
}
