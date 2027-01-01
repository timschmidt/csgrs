//! Check axial translations and signed normals at selected Bézier parameters.

use super::*;

/// A distance of three moves the eastward segment to y = 3 on the left and y = −3 on the
/// right, preserving endpoint order.
#[test]
fn axis_aligned_line_offset_preserves_exact_distance() {
    let segment = strict_segment!(p(0, 0), p(10, 0));

    let left =
        offset_axis_aligned_segment(&segment, r(3), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap();
    let right =
        offset_axis_aligned_segment(&segment, r(3), OffsetSide::Right, PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(left.segment.start(), &p(0, 3));
    assert_eq!(left.segment.end(), &p(10, 3));
    assert_eq!(right.segment.start(), &p(0, -3));
    assert_eq!(right.segment.end(), &p(10, -3));
    assert_eq!(left.distance, r(3));
}

/// A left offset moves a westward segment south and a northward segment west. Check both
/// translated endpoints.
#[test]
fn axis_aligned_line_offset_respects_reversed_and_vertical_direction() {
    let reversed = strict_segment!(p(10, 0), p(0, 0));
    let vertical = strict_segment!(p(0, 0), p(0, 10));

    let reversed_left =
        offset_axis_aligned_segment(&reversed, r(2), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap();
    let vertical_left =
        offset_axis_aligned_segment(&vertical, r(2), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(reversed_left.segment.start(), &p(10, -2));
    assert_eq!(reversed_left.segment.end(), &p(0, -2));
    assert_eq!(vertical_left.segment.start(), &p(-2, 0));
    assert_eq!(vertical_left.segment.end(), &p(-2, 10));
}

/// A diagonal falls outside the axial domain, a point has no direction for nonzero
/// offset, and a negative distance fails validation.
#[test]
fn line_offset_rejects_invalid_candidates() {
    let diagonal = strict_segment!(p(0, 0), p(1, 1));
    let degenerate = strict_segment!(p(0, 0), p(0, 0));
    let horizontal = strict_segment!(p(0, 0), p(1, 0));

    assert_eq!(
        offset_axis_aligned_segment(&diagonal, r(1), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap_err(),
        LineOffsetError::NotAxisAligned
    );
    assert_eq!(
        offset_axis_aligned_segment(&degenerate, r(1), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap_err(),
        LineOffsetError::DegenerateSegment
    );
    assert_eq!(
        offset_axis_aligned_segment(
            &horizontal,
            r(-1),
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        LineOffsetError::NegativeDistance
    );
}

/// At the midpoint of two elevated lines check the signed, unnormalized normals and the
/// exact left and right offset points.
#[test]
fn bezier_offset_samples_retain_exact_normal_facts() {
    let quadratic = QuadraticBezier::new(p(0, 0), p(5, 0), p(10, 0));
    let sample = offset_quadratic_bezier_sample(
        &quadratic,
        BezierParameter::new(1, 2).unwrap(),
        r(3),
        OffsetSide::Left,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(sample.point, p(5, 0));
    assert_eq!(sample.tangent, p(10, 0));
    assert_eq!(sample.normal, p(0, 10));
    assert_eq!(sample.speed_squared, r(100));
    assert_eq!(sample.offset_distance_squared, r(9));
    assert_eq!(sample.offset_point, Ok(p(5, 3)));

    let cubic = CubicBezier::new(p(0, 0), p(3, 0), p(6, 0), p(9, 0));
    let cubic_sample = offset_cubic_bezier_sample(
        &cubic,
        BezierParameter::new(1, 2).unwrap(),
        r(2),
        OffsetSide::Right,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let nine_halves = Real::new(Rational::fraction(9, 2).unwrap());
    assert_eq!(cubic_sample.point, Point2::new(nine_halves.clone(), r(0)));
    assert_eq!(cubic_sample.normal, p(0, -9));
    assert_eq!(
        cubic_sample.offset_point,
        Ok(Point2::new(nine_halves, r(-2)))
    );
}

/// A constant quadratic has no tangent for a positive offset. A regular quartic still
/// rejects a negative distance.
#[test]
fn bezier_offset_samples_reject_invalid_inputs() {
    let degenerate = QuadraticBezier::new(p(1, 1), p(1, 1), p(1, 1));
    assert_eq!(
        offset_quadratic_bezier_sample(
            &degenerate,
            BezierParameter::new(1, 2).unwrap(),
            r(1),
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        BezierOffsetError::DegenerateTangent
    );

    let line = HigherOrderBezier::quartic(p(0, 0), p(1, 0), p(2, 0), p(3, 0), p(4, 0));
    assert_eq!(
        offset_higher_order_bezier_sample(
            &line,
            BezierParameter::new(1, 2).unwrap(),
            r(-1),
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        BezierOffsetError::NegativeDistance
    );
}

/// The curved quadratic has midpoint (2, 2) and derivative (6, 8).
/// A five-unit offset therefore adds or subtracts the vector (-4, 3).
#[test]
fn curved_midpoint_normal_uses_both_derivative_components() {
    let curve = QuadraticBezier::new(p(0, 0), p(1, 0), p(6, 8));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (side, normal, target) in [
            (OffsetSide::Left, p(-8, 6), p(-2, 5)),
            (OffsetSide::Right, p(8, -6), p(6, -1)),
        ] {
            let sample = offset_quadratic_bezier_sample(
                &curve,
                BezierParameter::new(1, 2).unwrap(),
                r(5),
                side,
                policy,
            )
            .unwrap();
            assert_eq!(sample.point, p(2, 2));
            assert_eq!(sample.tangent, p(6, 8));
            assert_eq!(sample.normal, normal);
            assert_eq!(sample.speed_squared, r(100));
            assert_eq!(sample.offset_distance_squared, r(25));
            assert_eq!(sample.offset_point, Ok(target));
        }
    }
}
