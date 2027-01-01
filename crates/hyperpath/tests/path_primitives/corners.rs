//! Check straight joins, radius limits and reversal stops independently of span travel.

use super::*;

/// A radius-two turn at acceleration two permits speed two. Straight travel can reach
/// the feed cap while reversal requires a stop.
#[test]
fn corner_lookahead_limits_certify_corners_g1_and_reversals() {
    let corner_spans = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(10, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(10, 0), p(10, 10))),
    ];
    let corner = certify_corner_lookahead_limits(
        &corner_spans,
        r(2),
        r(5),
        r(2),
        r(2),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(corner.joins.len(), 1);
    assert_eq!(
        corner.joins[0].class,
        CornerLookaheadJoinClass::RadiusLimitedCorner
    );
    assert_eq!(corner.joins[0].tangent_join.class, TangentJoinClass::Corner);
    assert!(corner.all_satisfied());
    assert_eq!(corner.first_unsatisfied_join(), None);

    let too_fast = certify_corner_lookahead_limits(
        &corner_spans,
        r(3),
        r(5),
        r(2),
        r(2),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(too_fast.joins[0].certification.has_certified_violation());
    assert_eq!(too_fast.first_unsatisfied_join(), Some(0));
    let rows = &too_fast.joins[0].certification.rows;
    assert_eq!(rows[0].signed_residual, Some(r(-2)));
    assert_eq!(rows[1].signed_residual, Some(r(5)));

    let g1_spans = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(5, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(5, 0), p(10, 0))),
    ];
    let g1 =
        certify_corner_lookahead_limits(&g1_spans, r(5), r(5), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap();
    assert_eq!(g1.joins[0].class, CornerLookaheadJoinClass::StraightThrough);
    assert_eq!(
        g1.joins[0].tangent_join.class,
        TangentJoinClass::G1Continuous
    );
    assert!(g1.all_satisfied());

    let reversal_spans = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(5, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(5, 0), p(0, 0))),
    ];
    let stopped = certify_corner_lookahead_limits(
        &reversal_spans,
        Real::zero(),
        r(5),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        stopped.joins[0].class,
        CornerLookaheadJoinClass::ReversalStop
    );
    assert_eq!(
        stopped.joins[0].tangent_join.class,
        TangentJoinClass::ReversedTangent
    );
    assert!(stopped.all_satisfied());
    assert_eq!(
        stopped.joins[0].certification.rows[1].signed_residual,
        Some(r(0))
    );

    let rolling_reversal = certify_corner_lookahead_limits(
        &reversal_spans,
        r(1),
        r(5),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        rolling_reversal.joins[0].certification.rows[1].signed_residual,
        Some(r(1))
    );
    assert!(
        rolling_reversal.joins[0]
            .certification
            .has_certified_violation()
    );
}

/// Check empty input, feed and acceleration signs, the positive-radius requirement of
/// the corner-only model and an endpoint mismatch.
#[test]
fn corner_lookahead_limits_reject_invalid_inputs_and_uncertified_joins() {
    let spans = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(10, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(10, 0), p(10, 10))),
    ];
    assert_eq!(
        certify_corner_lookahead_limits(&[], r(1), r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_corner_lookahead_limits(&spans, r(-1), r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    assert_eq!(
        certify_corner_lookahead_limits(
            &spans,
            r(1),
            Real::zero(),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroFeedRate
    );
    assert_eq!(
        certify_corner_lookahead_limits(
            &spans,
            r(1),
            r(1),
            Real::zero(),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroAcceleration
    );
    assert_eq!(
        certify_corner_lookahead_limits(
            &spans,
            r(1),
            r(1),
            r(1),
            Real::zero(),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroCornerRadius
    );
    assert_eq!(
        certify_corner_lookahead_limits(&spans, r(1), r(1), r(1), r(-1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::NegativeCornerRadius
    );

    let mismatch = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(10, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(11, 0), p(11, 10))),
    ];
    assert_eq!(
        certify_corner_lookahead_limits(&mismatch, r(1), r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}
