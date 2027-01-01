//! Check exact halving counts for positive runs separated by stops.

use super::*;

/// Three halvings lower the one positive G1 node from eight to one, allowing both
/// adjacent unit spans to certify under unit jerk.
#[test]
fn jerk_feasible_lookahead_refines_one_g1_component_exactly() {
    let first = strict_segment!(p(0, 0), p(1, 0));
    let second = strict_segment!(p(1, 0), p(2, 0));
    let route = vec![
        FeedPathElement::Line(first.clone()),
        FeedPathElement::Line(second.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&first),
        TangentSpan::from_line_segment(&second),
    ];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(8)],
        corner_radii: vec![Real::zero()],
        maximum_exit_feed: Real::zero(),
    };

    let planned = plan_jerk_feasible_lookahead_schedule(
        &route,
        &spans,
        &limits,
        r(8),
        r(64),
        r(1),
        3,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(planned.acceleration_plan.schedule.corner_feeds, vec![r(8)]);
    assert_eq!(planned.schedule.corner_feeds, vec![r(1)]);
    assert_eq!(planned.positive_node_components.len(), 1);
    assert_eq!(planned.positive_node_components[0].first_node_index, 1);
    assert_eq!(planned.positive_node_components[0].last_node_index, 1);
    assert_eq!(planned.positive_node_components[0].uniform_halvings, 3);
    assert_eq!(planned.span_transitions.len(), 2);
    assert!(planned.span_transitions.iter().all(Option::is_some));
    assert!(planned.all_satisfied());
}

/// An unblended corner remains stopped. Neither span has a positive boundary, so the
/// plan supplies no monotonic transitions and leaves rest-to-rest travel open.
#[test]
fn jerk_feasible_lookahead_preserves_exact_corner_stops() {
    let first = strict_segment!(p(0, 0), p(1, 0));
    let second = strict_segment!(p(1, 0), p(1, 1));
    let route = vec![
        FeedPathElement::Line(first.clone()),
        FeedPathElement::Line(second.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&first),
        TangentSpan::from_line_segment(&second),
    ];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(8)],
        corner_radii: vec![Real::zero()],
        maximum_exit_feed: Real::zero(),
    };

    let planned = plan_jerk_feasible_lookahead_schedule(
        &route,
        &spans,
        &limits,
        r(8),
        r(64),
        r(1),
        3,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(planned.acceleration_plan.schedule.corner_feeds, vec![r(0)]);
    assert_eq!(planned.schedule.corner_feeds, vec![r(0)]);
    assert!(planned.positive_node_components.is_empty());
    assert!(planned.span_transitions.iter().all(Option::is_none));
    assert!(planned.all_satisfied());
}

/// Equal positive limits of eight on a unit span need no refinement. Require a retained
/// transition even with a zero halving budget.
#[test]
fn jerk_feasible_lookahead_keeps_constant_positive_feed_without_refinement() {
    let line = strict_segment!(p(0, 0), p(1, 0));
    let route = vec![FeedPathElement::Line(line.clone())];
    let spans = vec![TangentSpan::from_line_segment(&line)];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: r(8),
        maximum_corner_feeds: vec![],
        corner_radii: vec![],
        maximum_exit_feed: r(8),
    };

    let planned = plan_jerk_feasible_lookahead_schedule(
        &route,
        &spans,
        &limits,
        r(8),
        r(1),
        r(1),
        0,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(planned.schedule.entry_feed, r(8));
    assert_eq!(planned.schedule.exit_feed, r(8));
    assert_eq!(planned.positive_node_components.len(), 1);
    assert_eq!(planned.positive_node_components[0].first_node_index, 0);
    assert_eq!(planned.positive_node_components[0].last_node_index, 1);
    assert_eq!(planned.positive_node_components[0].uniform_halvings, 0);
    assert!(planned.span_transitions[0].is_some());
    assert!(planned.all_satisfied());
}

/// A stopped corner separates two straight joins. Their respective feeds of eight and
/// four reach one after three and two independent halvings.
#[test]
fn jerk_feasible_lookahead_refines_stop_separated_components_independently() {
    let first = strict_segment!(p(0, 0), p(1, 0));
    let second = strict_segment!(p(1, 0), p(2, 0));
    let third = strict_segment!(p(2, 0), p(2, 1));
    let fourth = strict_segment!(p(2, 1), p(2, 2));
    let route = vec![
        FeedPathElement::Line(first.clone()),
        FeedPathElement::Line(second.clone()),
        FeedPathElement::Line(third.clone()),
        FeedPathElement::Line(fourth.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&first),
        TangentSpan::from_line_segment(&second),
        TangentSpan::from_line_segment(&third),
        TangentSpan::from_line_segment(&fourth),
    ];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(8), r(8), r(4)],
        corner_radii: vec![Real::zero(); 3],
        maximum_exit_feed: Real::zero(),
    };

    let planned = plan_jerk_feasible_lookahead_schedule(
        &route,
        &spans,
        &limits,
        r(8),
        r(64),
        r(1),
        3,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        planned.acceleration_plan.schedule.corner_feeds,
        vec![r(8), r(0), r(4)]
    );
    assert_eq!(planned.schedule.corner_feeds, vec![r(1), r(0), r(1)]);
    assert_eq!(planned.positive_node_components.len(), 2);
    assert_eq!(planned.positive_node_components[0].uniform_halvings, 3);
    assert_eq!(planned.positive_node_components[1].uniform_halvings, 2);
    for (run, index) in planned.positive_node_components.iter().zip([1, 3]) {
        assert_eq!((run.first_node_index, run.last_node_index), (index, index));
    }
    assert_eq!(planned.span_transitions.len(), 4);
    for (span, feeds) in planned
        .span_transitions
        .iter()
        .zip([0, 1, 0, 1, 0].windows(2))
    {
        let phases = &span.as_ref().unwrap().phases;
        assert_eq!(phases[0].ramp.start_feed, r(feeds[0]));
        assert_eq!(phases[1].ramp.end_feed, r(feeds[1]));
    }
    assert!(planned.span_transitions.iter().all(Option::is_some));
    assert!(planned.all_satisfied());
}

/// Two halvings cannot certify the unit spans around a node initially at eight. Return
/// the refinement budget error without publishing a plan.
#[test]
fn jerk_feasible_lookahead_fails_closed_at_refinement_bound() {
    let first = strict_segment!(p(0, 0), p(1, 0));
    let second = strict_segment!(p(1, 0), p(2, 0));
    let route = vec![
        FeedPathElement::Line(first.clone()),
        FeedPathElement::Line(second.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&first),
        TangentSpan::from_line_segment(&second),
    ];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(8)],
        corner_radii: vec![Real::zero()],
        maximum_exit_feed: Real::zero(),
    };

    assert_eq!(
        plan_jerk_feasible_lookahead_schedule(
            &route,
            &spans,
            &limits,
            r(8),
            r(64),
            r(1),
            2,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::JerkRefinementBudgetExceeded
    );
    let retry = plan_jerk_feasible_lookahead_schedule(
        &route,
        &spans,
        &limits,
        r(8),
        r(64),
        r(1),
        3,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(retry.all_satisfied());
    assert_eq!(retry.positive_node_components[0].uniform_halvings, 3);
    assert_eq!(retry.schedule.corner_feeds, vec![r(1)]);
}
