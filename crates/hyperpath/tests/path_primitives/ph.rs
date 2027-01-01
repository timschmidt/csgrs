//! Check Pythagorean hodographs through integration, inverse-length replay, smoothing and feed.

use super::*;

/// Integrate the square of (1 − t) + it. The cubic ends at (0, 1/3) with total length 2/3.
/// At t = 1/2 certify length 1/3 and disprove 1/2. Multiplying the
/// length error by six gives a signed residual of one.
#[test]
fn cubic_ph_retains_exact_length_endpoint_and_inverse_length() {
    let curve =
        strict_new!(CubicPythagoreanHodograph; p(0, 0), r(1), Real::zero(), Real::zero(), r(1))
            .unwrap();

    assert_eq!(curve.start(), &p(0, 0));
    assert_eq!(curve.end(), &Point2::new(Real::zero(), rq(1, 3)));
    assert_eq!(curve.exact_length(), rq(2, 3));
    assert_eq!(
        curve
            .partial_length(BezierParameter::new(1, 2).unwrap())
            .unwrap(),
        rq(1, 3)
    );

    let inverse = certify_cubic_ph_inverse_length(
        &curve,
        rq(1, 3),
        BezierParameter::new(1, 2).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(inverse.all_satisfied());
    assert_eq!(inverse.target_length, rq(1, 3));
    assert_eq!(inverse.certification.rows.len(), 1);
    assert_eq!(inverse.certification.rows[0].signed_residual, Some(r(0)));
    assert_eq!(inverse.parameter, BezierParameter::new(1, 2).unwrap());

    let wrong = certify_cubic_ph_inverse_length(
        &curve,
        rq(1, 2),
        BezierParameter::new(1, 2).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(wrong.certification.has_certified_violation());
    assert_eq!(wrong.certification.rows.len(), 1);
    assert_eq!(wrong.certification.rows[0].signed_residual, Some(r(1)));
}

/// Reject an identically zero hodograph. On a valid constant-speed curve reject a negative
/// length before certifying the proposed parameter.
#[test]
fn cubic_ph_rejects_degenerate_and_negative_inverse_length_inputs() {
    assert_eq!(
        strict_new!(CubicPythagoreanHodograph;
            p(0, 0),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
        )
        .unwrap_err(),
        PhCurveError::DegenerateHodograph
    );

    let curve =
        strict_new!(CubicPythagoreanHodograph; p(0, 0), r(2), Real::zero(), r(2), Real::zero())
            .unwrap();
    assert_eq!(curve.exact_length(), r(4));
    assert_eq!(
        certify_cubic_ph_inverse_length(
            &curve,
            r(-1),
            BezierParameter::new(0, 1).unwrap(),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        PhCurveError::NegativeLength
    );
}

/// Append a vertical segment of length 1/3 at the native cubic endpoint. The two exact
/// lengths yield one time unit at unit feed.
#[test]
fn mixed_path_feed_replay_accepts_native_cubic_ph_length() {
    let ph =
        strict_new!(CubicPythagoreanHodograph; p(0, 0), r(1), Real::zero(), Real::zero(), r(1))
            .unwrap();
    let route = vec![
        FeedPathElement::CubicPh(ph),
        FeedPathElement::Line(strict_segment!(
            Point2::new(Real::zero(), rq(1, 3)),
            Point2::new(Real::zero(), rq(2, 3)),
        )),
    ];

    let report =
        certify_constant_feed_time_for_path(&route, r(1), r(1), PredicatePolicy::STRICT).unwrap();
    assert_eq!(report.path_length, r(1));
    assert!(report.certification.all_satisfied());
}

/// The generator 1 + t has speed (1 + t)². Check the endpoint and integral 7/3, then
/// accept 19/24 and reject one as the half-parameter length. The latter
/// leaves the signed residual 60(1 − 19/24) = 25/2.
#[test]
fn quintic_ph_retains_exact_length_endpoint_and_inverse_length() {
    let curve = strict_new!(QuinticPythagoreanHodograph;
        p(0, 0),
        r(1),
        r(1),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();

    assert_eq!(curve.start(), &p(0, 0));
    assert_eq!(curve.end(), &Point2::new(rq(7, 3), Real::zero()));
    assert_eq!(curve.exact_length(), rq(7, 3));
    assert_eq!(
        curve
            .partial_length(BezierParameter::new(1, 2).unwrap())
            .unwrap(),
        rq(19, 24)
    );

    let inverse = certify_quintic_ph_inverse_length(
        &curve,
        rq(19, 24),
        BezierParameter::new(1, 2).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(inverse.all_satisfied());
    assert_eq!(inverse.target_length, rq(19, 24));
    assert_eq!(inverse.certification.rows.len(), 1);
    assert_eq!(inverse.certification.rows[0].signed_residual, Some(r(0)));

    assert_eq!(inverse.parameter, BezierParameter::new(1, 2).unwrap());
    let wrong = certify_quintic_ph_inverse_length(
        &curve,
        r(1),
        BezierParameter::new(1, 2).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(wrong.certification.has_certified_violation());
    assert_eq!(wrong.certification.rows.len(), 1);
    assert_eq!(wrong.certification.rows[0].signed_residual, Some(rq(25, 2)));
}

/// A constant unit generator ends at (1, 0). Positive multiples of its two endpoint
/// derivatives preserve the selected tangent directions.
#[test]
fn quintic_ph_g1_smoothing_certifies_endpoint_and_tangent_branch() {
    let curve = strict_new!(QuinticPythagoreanHodograph;
        p(0, 0),
        r(1),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();

    assert_eq!(curve.start_derivative(), p(1, 0));
    assert_eq!(curve.end_derivative(), p(1, 0));

    let report = certify_quintic_ph_g1_smoothing(
        &curve,
        p(0, 0),
        p(3, 0),
        p(1, 0),
        p(5, 0),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(report.all_satisfied());
    assert_eq!(report.curve_start_derivative, p(1, 0));
    assert_eq!(report.curve_end_derivative, p(1, 0));
}

/// Bridge two horizontal spans using the incoming end and outgoing start as the smoothing
/// constraints. Check both retained points.
#[test]
fn quintic_ph_g1_smoothing_between_spans_uses_retained_join_endpoints() {
    let incoming = TangentSpan::from_line_segment(&strict_segment!(p(-2, 0), p(0, 0)));
    let outgoing = TangentSpan::from_line_segment(&strict_segment!(p(1, 0), p(3, 0)));
    let curve = strict_new!(QuinticPythagoreanHodograph;
        p(0, 0),
        r(1),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();

    let report = certify_quintic_ph_g1_smoothing_between(
        &curve,
        &incoming,
        &outgoing,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert!(report.all_satisfied());
    assert_eq!(report.start, p(0, 0));
    assert_eq!(report.end, p(1, 0));
}

/// Endpoint mismatch and reversed direction each produce a proved violation. A zero
/// tangent prevents construction of the replay problem.
#[test]
fn quintic_ph_g1_smoothing_rejects_wrong_endpoint_or_reversed_branch() {
    let curve = strict_new!(QuinticPythagoreanHodograph;
        p(0, 0),
        r(1),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();

    let endpoint_mismatch = certify_quintic_ph_g1_smoothing(
        &curve,
        p(0, 0),
        p(1, 0),
        p(2, 0),
        p(1, 0),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(endpoint_mismatch.certification.has_certified_violation());

    let reversed = certify_quintic_ph_g1_smoothing(
        &curve,
        p(0, 0),
        p(1, 0),
        p(1, 0),
        p(-1, 0),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(reversed.certification.has_certified_violation());

    assert_eq!(
        certify_quintic_ph_g1_smoothing(
            &curve,
            p(0, 0),
            p(0, 0),
            p(1, 0),
            p(1, 0),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        PhCurveError::DegenerateTangent
    );
}

/// Continue the length-7/3 PH span to x = 3 with a straight segment. Check the summed
/// length and unit-feed time certificate.
#[test]
fn mixed_path_feed_replay_accepts_native_quintic_ph_length() {
    let ph = strict_new!(QuinticPythagoreanHodograph;
        p(0, 0),
        r(1),
        r(1),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();
    let route = vec![
        FeedPathElement::QuinticPh(ph),
        FeedPathElement::Line(strict_segment!(
            Point2::new(rq(7, 3), Real::zero()),
            Point2::new(r(3), Real::zero()),
        )),
    ];

    let report =
        certify_constant_feed_time_for_path(&route, r(1), r(3), PredicatePolicy::STRICT).unwrap();
    assert_eq!(report.path_length, r(3));
    assert!(report.certification.all_satisfied());
}

/// Squaring (1 + t²) + i(t + t²) gives velocity (1 + t² − 2t³,
/// 2t + 2t² + 2t³ + 2t⁴). Integrate both coordinates and the speed
/// 1 + 3t² + 2t³ + 2t⁴ independently. Keep the original parameter
/// pair through replay and use the curve again as a G1 bridge.
#[test]
fn quintic_ph_replays_quartic_speed_and_distinct_endpoint_directions() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let curve =
            QuinticPythagoreanHodograph::new(p(0, 0), r(1), r(0), r(1), r(0), r(1), r(1), policy)
                .unwrap();
        let end = pq(5, 6, 77, 30);
        assert_eq!(curve.end(), &end);
        assert_eq!(
            curve.speed_polynomial_coefficients(),
            [1, 0, 3, 2, 2].map(r)
        );
        assert_eq!(curve.exact_length(), rq(29, 10));
        let half = BezierParameter::new(2, 4).unwrap();
        let length = rq(107, 160);
        assert_eq!(curve.partial_length(half).unwrap(), length);
        for error in [-1, 0, 1] {
            let target = length.clone() + rq(error, 60);
            let replay =
                certify_quintic_ph_inverse_length(&curve, target.clone(), half, policy).unwrap();
            assert_eq!(replay.target_length, target);
            assert_eq!(replay.parameter, half);
            assert_eq!(replay.certification.rows.len(), 1);
            assert_eq!(replay.certification.rows[0].signed_residual, Some(r(error)));
            assert_eq!(replay.all_satisfied(), error == 0);
            assert_eq!(replay.certification.has_certified_violation(), error != 0);
        }
        let incoming = TangentSpan::from_line_segment(&strict_segment!(p(-2, 0), p(0, 0)));
        let outgoing = TangentSpan::from_line_segment(&strict_segment!(end, pq(5, 6, 167, 30)));
        let bridge =
            certify_quintic_ph_g1_smoothing_between(&curve, &incoming, &outgoing, policy).unwrap();
        assert!(bridge.all_satisfied());
        assert_eq!(bridge.start_tangent, p(2, 0));
        assert_eq!(bridge.end_tangent, p(0, 3));
        assert_eq!(bridge.curve_start_derivative, p(1, 0));
        assert_eq!(bridge.curve_end_derivative, p(0, 8));
    }
}
