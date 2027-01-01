//! Check the two-phase monotonic construction in both speed directions.

use super::*;

/// Changing feed from two to four over twelve units requires two equal-time phases.
/// Reversing the speed change swaps their distances and negates the peak acceleration.
#[test]
fn monotonic_jerk_planner_certifies_acceleration_and_deceleration() {
    let element = FeedPathElement::Line(strict_segment!(p(0, 0), p(12, 0)));
    let accelerating = plan_monotonic_jerk_transition(
        &element,
        r(2),
        r(4),
        r(4),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(accelerating.phases.len(), 2);
    assert_eq!(accelerating.phases[0].path_length, rq(14, 3));
    assert_eq!(accelerating.phases[1].path_length, rq(22, 3));
    assert_eq!(accelerating.phases[0].ramp.start_feed, r(2));
    assert_eq!(accelerating.phases[0].ramp.end_feed, r(3));
    assert_eq!(accelerating.phases[0].ramp.start_acceleration, r(0));
    assert_eq!(accelerating.phases[0].ramp.end_acceleration, r(1));
    assert_eq!(accelerating.phases[0].ramp.traversal_time, r(2));
    assert_eq!(accelerating.phases[1].ramp.end_feed, r(4));
    assert_eq!(accelerating.phases[1].ramp.end_acceleration, r(0));
    assert!(accelerating.all_satisfied());

    let decelerating = plan_monotonic_jerk_transition(
        &element,
        r(4),
        r(2),
        r(4),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(decelerating.phases[0].path_length, rq(22, 3));
    assert_eq!(decelerating.phases[1].path_length, rq(14, 3));
    assert_eq!(decelerating.phases[0].ramp.end_acceleration, r(-1));
    assert_eq!(decelerating.phases[1].ramp.start_acceleration, r(-1));
    assert!(decelerating.all_satisfied());
    for plan in [accelerating, decelerating] {
        assert_eq!(plan.certification.route_length, r(12));
        assert_eq!(plan.phases[1].ramp.traversal_time, r(2));
        assert_eq!(plan.construction_certification.rows.len(), 7);
        for (row, expected) in plan
            .construction_certification
            .rows
            .iter()
            .zip([0, 0, 0, 0, 0, -2, -2])
        {
            assert_eq!(row.signed_residual, Some(r(expected)));
        }
    }
}

/// Equal positive boundary feeds divide the ten-unit span into two constant-speed phases
/// lasting 5/2 each.
#[test]
fn monotonic_jerk_planner_keeps_equal_positive_feed_constant() {
    let element = FeedPathElement::Line(strict_segment!(p(0, 0), p(10, 0)));
    let planned = plan_monotonic_jerk_transition(
        &element,
        r(2),
        r(2),
        r(2),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(planned.phases.len(), 2);
    assert!(planned.phases.iter().all(|phase| {
        phase.path_length == r(5)
            && phase.ramp.start_feed == r(2)
            && phase.ramp.end_feed == r(2)
            && phase.ramp.start_acceleration == r(0)
            && phase.ramp.end_acceleration == r(0)
            && phase.ramp.traversal_time == rq(5, 2)
    }));
    assert!(planned.all_satisfied());
}

/// A point span, two zero boundary feeds, an uncertifiable rapid transition and a
/// negative initial feed have separate outcomes.
#[test]
fn monotonic_jerk_planner_rejects_stationary_or_uncertified_transitions() {
    let element = FeedPathElement::Line(strict_segment!(p(0, 0), p(1, 0)));
    let degenerate = FeedPathElement::Line(strict_segment!(p(0, 0), p(0, 0)));
    assert_eq!(
        plan_monotonic_jerk_transition(
            &degenerate,
            r(1),
            r(1),
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
    assert_eq!(
        plan_monotonic_jerk_transition(
            &element,
            Real::zero(),
            Real::zero(),
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::ZeroBoundaryFeeds
    );
    assert_eq!(
        plan_monotonic_jerk_transition(
            &element,
            Real::zero(),
            r(10),
            r(10),
            r(50),
            r(1_000),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::JerkProposalUncertified
    );
    assert_eq!(
        plan_monotonic_jerk_transition(
            &element,
            r(-1),
            r(1),
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
}
