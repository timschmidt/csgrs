//! Check constant speed against axial, diagonal and circular path lengths.

use super::*;

/// The two legs total 15. At feed five, time three satisfies the distance equation and
/// time four violates it.
#[test]
fn constant_feed_time_replays_exact_axis_length() {
    let route = vec![
        strict_segment!(p(0, 0), p(10, 0)),
        strict_segment!(p(10, 0), p(10, 5)),
    ];
    let report = certify_constant_feed_time(&route, r(5), r(3), PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.path_length, r(15));
    assert_eq!(report.feed_rate, r(5));
    assert_eq!(report.target_time, r(3));
    assert!(report.certification.all_satisfied());

    let wrong = certify_constant_feed_time(&route, r(5), r(4), PredicatePolicy::STRICT).unwrap();
    assert!(wrong.certification.has_certified_violation());
    assert_eq!(wrong.certification.rows.len(), 1);
    assert_eq!(wrong.certification.rows[0].signed_residual, Some(r(-5)));
}

/// A semicircle of radius 10/π contributes ten units to a five-unit line. Check the time
/// for their combined lengths independently of connectivity.
#[test]
fn mixed_path_constant_feed_replays_exact_arc_length() {
    let radius = (r(10) / Real::pi()).unwrap();
    let arc = strict_new!(ExplicitCircularArc;
        p(0, 0),
        radius.clone(),
        Point2::new(radius.clone(), r(0)),
        Point2::new(-radius, r(0)),
        ArcDirection::Ccw,
    )
    .unwrap();
    let route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(5, 0))),
        FeedPathElement::ExplicitArc(arc),
    ];
    let report =
        certify_constant_feed_time_for_path(&route, r(5), r(3), PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.path_length, r(15));
    assert_eq!(report.feed_rate, r(5));
    assert!(report.certification.all_satisfied());
}

/// The axial model distinguishes an empty route, negative and zero feed, negative time
/// and unsupported diagonal geometry.
#[test]
fn constant_feed_time_rejects_invalid_inputs() {
    let route = vec![strict_segment!(p(0, 0), p(10, 0))];
    let diagonal = vec![strict_segment!(p(0, 0), p(3, 4))];

    assert_eq!(
        certify_constant_feed_time(&[], r(1), r(1), PredicatePolicy::STRICT).unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_constant_feed_time(&route, r(-1), r(1), PredicatePolicy::STRICT).unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    assert_eq!(
        certify_constant_feed_time(&route, Real::zero(), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::ZeroFeedRate
    );
    assert_eq!(
        certify_constant_feed_time(&route, r(1), r(-1), PredicatePolicy::STRICT).unwrap_err(),
        RouteCertificationError::NegativeTime
    );
    assert_eq!(
        certify_constant_feed_time(&diagonal, r(1), r(5), PredicatePolicy::STRICT).unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}

/// The mixed path model measures a (3, 4) displacement as five and certifies five time
/// units at unit feed.
#[test]
fn mixed_path_feed_replay_accepts_exact_diagonal_line_elements() {
    let diagonal = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(3, 4),))];
    let report =
        certify_constant_feed_time_for_path(&diagonal, r(1), r(5), PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(report.path_length, r(5));
    assert!(report.certification.all_satisfied());
}
