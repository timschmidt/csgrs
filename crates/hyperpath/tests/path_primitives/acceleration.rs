//! Check rest-to-rest profile selection and exact travel times on lines and arcs.

use super::*;

/// Check triangular timing for distance nine and trapezoidal timing for distance 100.
/// Shortening the latter by one time unit violates replay.
#[test]
fn acceleration_limited_feed_time_replays_triangular_and_trapezoidal_profiles() {
    let triangular_route = vec![strict_segment!(p(0, 0), p(9, 0))];
    let triangular = certify_acceleration_limited_feed_time(
        &triangular_route,
        r(10),
        r(4),
        r(3),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(triangular.path_length, r(9));
    assert_eq!(triangular.max_feed_rate, r(10));
    assert_eq!(triangular.acceleration, r(4));
    assert_eq!(triangular.target_time, r(3));
    assert_eq!(
        triangular.profile,
        AccelerationLimitedFeedProfileClass::Triangular
    );
    assert!(triangular.certification.all_satisfied());

    let trapezoid_route = vec![
        strict_segment!(p(0, 0), p(75, 0)),
        strict_segment!(p(75, 0), p(75, 25)),
    ];
    let trapezoid = certify_acceleration_limited_feed_time(
        &trapezoid_route,
        r(10),
        r(5),
        r(12),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(trapezoid.path_length, r(100));
    assert_eq!(
        trapezoid.profile,
        AccelerationLimitedFeedProfileClass::Trapezoidal
    );
    assert!(trapezoid.certification.all_satisfied());

    let wrong = certify_acceleration_limited_feed_time(
        &trapezoid_route,
        r(10),
        r(5),
        r(11),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(wrong.certification.has_certified_violation());
    assert_eq!(wrong.certification.rows.len(), 1);
    assert_eq!(wrong.certification.rows[0].signed_residual, Some(r(-50)));
}

/// Exact half turns add four and ten units respectively to the linear contributions.
/// Check the triangular time and the jerk profile's two peaks.
#[test]
fn mixed_path_acceleration_and_jerk_feed_replay_accept_curves() {
    let radius = (r(4) / Real::pi()).unwrap();
    let half_arc = strict_new!(ExplicitCircularArc;
        p(0, 0),
        radius.clone(),
        Point2::new(radius.clone(), r(0)),
        Point2::new(-radius, r(0)),
        ArcDirection::Ccw,
    )
    .unwrap();
    let acceleration_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(5, 0))),
        FeedPathElement::ExplicitArc(half_arc),
    ];
    let triangular = certify_acceleration_limited_feed_time_for_path(
        &acceleration_route,
        r(10),
        r(4),
        r(3),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(triangular.path_length, r(9));
    assert_eq!(
        triangular.profile,
        AccelerationLimitedFeedProfileClass::Triangular
    );
    assert!(triangular.certification.all_satisfied());

    let jerk_radius = (r(10) / Real::pi()).unwrap();
    let jerk_arc = strict_new!(ExplicitCircularArc;
        p(0, 0),
        jerk_radius.clone(),
        Point2::new(jerk_radius.clone(), r(0)),
        Point2::new(-jerk_radius, r(0)),
        ArcDirection::Ccw,
    )
    .unwrap();
    let jerk_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(98, 0))),
        FeedPathElement::ExplicitArc(jerk_arc),
    ];
    let jerk = certify_symmetric_jerk_limited_feed_time_for_path(
        &jerk_route,
        r(18),
        r(6),
        r(2),
        r(12),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(jerk.path_length, r(108));
    assert_eq!(jerk.peak_feed_rate, r(18));
    assert_eq!(jerk.peak_acceleration, r(6));
    assert!(jerk.certification.all_satisfied());
}

/// At distance 25 and acceleration four the peak just reaches ten. Check the boundary
/// class and the separate input and geometry errors.
#[test]
fn acceleration_limited_feed_time_handles_boundary_and_rejects_invalid_inputs() {
    let route = vec![strict_segment!(p(0, 0), p(25, 0))];
    let boundary =
        certify_acceleration_limited_feed_time(&route, r(10), r(4), r(5), PredicatePolicy::STRICT)
            .unwrap();
    assert_eq!(
        boundary.profile,
        AccelerationLimitedFeedProfileClass::Boundary
    );
    assert!(boundary.certification.all_satisfied());

    let diagonal = vec![strict_segment!(p(0, 0), p(3, 4))];
    assert_eq!(
        certify_acceleration_limited_feed_time(&[], r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_acceleration_limited_feed_time(&route, r(-1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    assert_eq!(
        certify_acceleration_limited_feed_time(
            &route,
            r(1),
            Real::zero(),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroAcceleration
    );
    assert_eq!(
        certify_acceleration_limited_feed_time(&route, r(1), r(-1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::NegativeAcceleration
    );
    assert_eq!(
        certify_acceleration_limited_feed_time(&route, r(1), r(1), r(-1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::NegativeTime
    );
    assert_eq!(
        certify_acceleration_limited_feed_time(
            &diagonal,
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}
