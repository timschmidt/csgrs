//! Check the four equal jerk phases against distance and peak limits.

use super::*;

/// With unit jerk and four equal intervals of length two, peak feed is four and peak
/// acceleration is two. Reject a shorter duration and tighter peak limits.
#[test]
fn symmetric_jerk_limited_feed_time_replays_cubic_s_curve_profile() {
    let route = vec![strict_segment!(p(0, 0), p(16, 0))];
    let report: JerkLimitedFeedTimeReport = certify_symmetric_jerk_limited_feed_time(
        &route,
        r(16),
        r(4),
        r(1),
        r(8),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.path_length, r(16));
    assert_eq!(report.max_feed_rate, r(16));
    assert_eq!(report.max_acceleration, r(4));
    assert_eq!(report.jerk, r(1));
    assert_eq!(report.target_time, r(8));
    assert_eq!(report.peak_feed_rate, r(4));
    assert_eq!(report.peak_acceleration, r(2));
    assert!(report.certification.all_satisfied());

    let wrong_time = certify_symmetric_jerk_limited_feed_time(
        &route,
        r(16),
        r(4),
        r(1),
        r(7),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(wrong_time.certification.has_certified_violation());
    assert_eq!(wrong_time.certification.certified_violation_rows, 1);
    assert_eq!(
        wrong_time.certification.rows[0].signed_residual,
        Some(r(-169))
    );

    let too_slow_for_limits = certify_symmetric_jerk_limited_feed_time(
        &route,
        r(3),
        r(1),
        r(1),
        r(8),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(too_slow_for_limits.peak_feed_rate, r(4));
    assert_eq!(too_slow_for_limits.peak_acceleration, r(2));
    assert!(too_slow_for_limits.certification.has_certified_violation());
    assert_eq!(
        too_slow_for_limits.certification.certified_violation_rows,
        2
    );
    assert_eq!(
        too_slow_for_limits.certification.rows[0].signed_residual,
        Some(r(0))
    );
}

/// Check the axial jerk model's diagnostics for an empty route, nonpositive limits,
/// negative duration and a diagonal span.
#[test]
fn symmetric_jerk_limited_feed_time_rejects_invalid_inputs() {
    let route = vec![strict_segment!(p(0, 0), p(32, 0))];
    let diagonal = vec![strict_segment!(p(0, 0), p(3, 4))];

    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &[],
            r(16),
            r(4),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(-1),
            r(4),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            Real::zero(),
            r(4),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroFeedRate
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(16),
            r(-1),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeAcceleration
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(16),
            Real::zero(),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroAcceleration
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(16),
            r(4),
            r(-1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeJerk
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(16),
            r(4),
            Real::zero(),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroJerk
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(16),
            r(4),
            r(1),
            r(-1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeTime
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &diagonal,
            r(16),
            r(4),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}

/// At duration eight and unit jerk, the peak feed and acceleration are
/// four and two. Tighten each cap independently and check the normalized
/// excesses in units of sixteen times speed and four times acceleration.
#[test]
fn jerk_peak_limits_report_separate_signed_excesses() {
    let route = [strict_segment!(p(0, 0), p(16, 0))];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (feed, accel, expected) in [(4, 2, [0, 0, 0]), (3, 3, [0, 16, -4]), (5, 1, [0, -16, 4])]
        {
            let report = certify_symmetric_jerk_limited_feed_time(
                &route,
                r(feed),
                r(accel),
                r(1),
                r(8),
                policy,
            )
            .unwrap()
            .certification;
            assert_eq!(report.rows.len(), 3);
            for (i, excess) in expected.into_iter().enumerate() {
                let row = &report.rows[i];
                assert_eq!(row.constraint_index, i);
                assert_eq!(row.signed_residual, Some(r(excess)));
                assert_eq!(row.status.is_certified_violation(), excess > 0);
                assert_eq!(row.status.is_certified_satisfied(), excess <= 0);
            }
        }
    }
}
