//! Check affine axis limits and their separate feed, acceleration and jerk bottlenecks.

use super::*;

/// Two spans and two axes give independent ceilings of 10, 9 and 50/3. Check the
/// limiting rows and replay a feed of 11 against the first axis.
#[test]
fn affine_axis_projection_selects_and_replays_distinct_exact_bottlenecks() {
    let projections = vec![
        AffineSpanAxisProjection {
            absolute_axis_derivatives: vec![rq(3, 5), rq(4, 5)],
        },
        AffineSpanAxisProjection {
            absolute_axis_derivatives: vec![Real::zero(), Real::one()],
        },
    ];
    let axis_limits = vec![
        AxisMotionLimits {
            maximum_velocity: r(6),
            maximum_acceleration: r(8),
            maximum_jerk: r(10),
        },
        AxisMotionLimits {
            maximum_velocity: r(12),
            maximum_acceleration: r(9),
            maximum_jerk: r(21),
        },
    ];

    let planned =
        plan_axis_projected_motion_limits(&projections, &axis_limits, PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(planned.maximum_path_feed, r(10));
    assert_eq!(planned.maximum_path_acceleration, r(9));
    assert_eq!(planned.maximum_path_jerk, rq(50, 3));
    assert_eq!(planned.feed_bottleneck.span_index, 0);
    assert_eq!(planned.feed_bottleneck.axis_index, 0);
    assert_eq!(planned.acceleration_bottleneck.span_index, 1);
    assert_eq!(planned.acceleration_bottleneck.axis_index, 1);
    assert_eq!(planned.jerk_bottleneck.span_index, 0);
    assert_eq!(planned.jerk_bottleneck.axis_index, 0);
    assert_eq!(planned.certification.rows.len(), 4);
    assert!(
        planned
            .certification
            .rows
            .iter()
            .all(|row| row.certification.rows.len() == 3)
    );
    assert_eq!(planned.bottleneck_certification.rows.len(), 3);
    // Each signed row is the axis demand minus its own limit.
    for (pair, (span, axis, residuals)) in planned.certification.rows.iter().zip([
        (0, 0, [r(0), rq(-13, 5), r(0)]),
        (0, 1, [r(-4), rq(-9, 5), rq(-23, 3)]),
        (1, 0, [r(-6), r(-8), r(-10)]),
        (1, 1, [r(-2), r(0), rq(-13, 3)]),
    ]) {
        assert_eq!((pair.span_index, pair.axis_index), (span, axis));
        for (row, residual) in pair.certification.rows.iter().zip(residuals) {
            assert_eq!(row.signed_residual, Some(residual));
        }
    }
    assert!(planned.all_satisfied());

    let unsafe_candidate = certify_axis_projected_motion_limits(
        &projections,
        &axis_limits,
        r(11),
        r(9),
        r(16),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(!unsafe_candidate.all_satisfied());
    assert_eq!(
        unsafe_candidate.rows[0].certification.rows[0].signed_residual,
        Some(rq(3, 5))
    );
    assert!(
        unsafe_candidate.rows[0]
            .certification
            .has_certified_violation()
    );
}

/// Reject absent and misshapen projections, negative absolute derivatives and a span
/// with no active axis.
#[test]
fn affine_axis_projection_rejects_empty_mismatched_negative_and_stationary_inputs() {
    let axes = vec![
        AxisMotionLimits {
            maximum_velocity: r(1),
            maximum_acceleration: r(2),
            maximum_jerk: r(3),
        },
        AxisMotionLimits {
            maximum_velocity: r(4),
            maximum_acceleration: r(5),
            maximum_jerk: r(6),
        },
    ];
    assert_eq!(
        plan_axis_projected_motion_limits(&[], &axes, PredicatePolicy::STRICT).unwrap_err(),
        RouteCertificationError::EmptyAxisProjection
    );
    assert_eq!(
        plan_axis_projected_motion_limits(
            &[AffineSpanAxisProjection {
                absolute_axis_derivatives: vec![r(1)],
            }],
            &axes,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::AxisProjectionShapeMismatch
    );
    assert_eq!(
        plan_axis_projected_motion_limits(
            &[AffineSpanAxisProjection {
                absolute_axis_derivatives: vec![r(-1), r(1)],
            }],
            &axes,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::NegativeAxisProjection
    );
    assert_eq!(
        plan_axis_projected_motion_limits(
            &[AffineSpanAxisProjection {
                absolute_axis_derivatives: vec![Real::zero(), Real::zero()],
            }],
            &axes,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::DegenerateAxisProjection
    );
}
