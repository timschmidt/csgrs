//! Exact axis projection must justify its input signs and its deterministic bottleneck.
use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, Sign, classify_real_sign};
use hyperpath::{
    AffineSpanAxisProjection, AxisMotionLimits, RouteCertificationError,
    certify_axis_projected_motion_limits, plan_axis_projected_motion_limits,
};
use hyperreal::Real;

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Uses unit velocity, acceleration and jerk caps for every fixture axis.
fn limits() -> AxisMotionLimits {
    AxisMotionLimits {
        maximum_velocity: Real::one(),
        maximum_acceleration: Real::one(),
        maximum_jerk: Real::one(),
    }
}

/// Wraps dense absolute derivatives in one affine span.
fn span(components: Vec<Real>) -> [AffineSpanAxisProjection; 1] {
    [AffineSpanAxisProjection {
        absolute_axis_derivatives: components,
    }]
}

/// Requires a certified derivative sign even when another axis proves that the span moves.
#[test]
fn an_unproved_zero_cannot_validate_an_absolute_axis_derivative() {
    // The signed addition formula leaves exactly -2^-2048. A second, moving
    // axis keeps the span nondegenerate even when the invalid axis is skipped.
    let negative = -hidden_positive();
    assert!(matches!(
        classify_real_sign(&negative, PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: Sign::Zero,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    let spans = span(vec![Real::one(), negative]);
    let axes = [limits(), limits()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let replay = certify_axis_projected_motion_limits(
            &spans,
            &axes,
            Real::one(),
            Real::one(),
            Real::one(),
            policy,
        );
        assert_eq!(
            replay.unwrap_err(),
            RouteCertificationError::PredicateUnresolved
        );
        let plan = plan_axis_projected_motion_limits(&spans, &axes, policy);
        assert_eq!(
            plan.unwrap_err(),
            RouteCertificationError::PredicateUnresolved
        );
    }
}

/// Distinguishes a tiny unresolved positive cap from a proved zero at both public entry points.
#[test]
fn an_unresolved_positive_limit_is_distinct_from_an_exact_zero() {
    let tiny = hidden_positive();
    let spans = span(vec![Real::one()]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (value, expected) in [
            (tiny.clone(), RouteCertificationError::PredicateUnresolved),
            (Real::zero(), RouteCertificationError::ZeroFeedRate),
        ] {
            let mut axis = limits();
            axis.maximum_velocity = value.clone();
            assert_eq!(
                plan_axis_projected_motion_limits(&spans, &[axis], policy).unwrap_err(),
                expected
            );
            assert_eq!(
                certify_axis_projected_motion_limits(
                    &spans,
                    &[limits()],
                    value,
                    Real::one(),
                    Real::one(),
                    policy
                )
                .unwrap_err(),
                expected
            );
        }
    }
}

/// Requires proof of an equal limit before retaining the first row in a tie.
#[test]
fn an_unresolved_order_cannot_establish_a_bottleneck_tie() {
    let mut axis = limits();
    axis.maximum_velocity = Real::one() + hidden_positive();
    let spans = span(vec![Real::one(), Real::one()]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let result = plan_axis_projected_motion_limits(&spans, &[axis.clone(), limits()], policy);
        assert_eq!(
            result.unwrap_err(),
            RouteCertificationError::PredicateUnresolved
        );
        let tie = plan_axis_projected_motion_limits(&spans, &[limits(), limits()], policy).unwrap();
        assert!(tie.all_satisfied());
        assert_eq!(
            (
                tie.feed_bottleneck.span_index,
                tie.feed_bottleneck.axis_index
            ),
            (0, 0)
        );
    }
}

#[cfg(feature = "dispatch-trace")]
/// Checks rational dispatch counts and skips the stationary first axis when selecting a bottleneck.
#[test]
fn rational_projection_preserves_exact_decision_counts() {
    use hyperreal::dispatch_trace;
    let axes = [limits(), limits(), limits()];
    let spans = span(vec![Real::zero(), Real::one(), Real::one()]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        dispatch_trace::reset();
        let plan = dispatch_trace::with_recording(|| {
            plan_axis_projected_motion_limits(&spans, &axes, policy)
        })
        .unwrap();
        assert_eq!(
            (
                plan.feed_bottleneck.span_index,
                plan.feed_bottleneck.axis_index
            ),
            (0, 1)
        );
        assert!(plan.all_satisfied());
        let trace = dispatch_trace::take_trace();
        let counts = trace
            .dispatch
            .iter()
            .filter(|row| row.layer == "hyperlimit")
            .map(|row| (row.operation, row.path, row.count))
            .collect::<Vec<_>>();
        assert_eq!(
            counts,
            [
                ("compare_reals", "exact-rational", 3),
                ("resolve_real_sign_direct", "structural-real-facts", 30),
            ]
        );
    }
}

/// Dropping the only over-limit pair leaves three passing rows in an incomplete grid.
#[test]
fn axis_verdict_requires_a_dense_grid_and_addressable_bottlenecks() {
    let axes = [limits(), limits()];
    let spans = [0, 2].map(|y| {
        let [row] = span(vec![Real::one(), y.into()]);
        row
    });
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut report = certify_axis_projected_motion_limits(
            &spans,
            &axes,
            1.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap();
        assert!(!report.all_satisfied());
        let last = report.rows.pop().unwrap();
        assert_eq!((last.span_index, last.axis_index), (1, 1));
        assert!(last.certification.has_certified_violation());
        assert!(
            report
                .rows
                .iter()
                .all(|row| row.certification.all_satisfied())
        );
        assert!(!report.all_satisfied());

        let mut plan = plan_axis_projected_motion_limits(&spans, &axes, policy).unwrap();
        assert!(plan.all_satisfied());
        plan.certification.rows.swap(0, 1);
        assert!(!plan.all_satisfied());
        plan.certification.rows.swap(0, 1);
        plan.jerk_bottleneck.axis_index = 2;
        assert!(!plan.all_satisfied());
    }
}

/// The first two rows differ by a hidden positive amount. The next span
/// puts both strictly above the minimum for all three limits.
#[test]
fn a_later_span_can_resolve_the_projection_without_ordering_weaker_limits() {
    let high = Real::one() + hidden_positive();
    let axes = [
        AxisMotionLimits {
            maximum_velocity: high.clone(),
            maximum_acceleration: high.clone(),
            maximum_jerk: high,
        },
        limits(),
    ];
    let spans = [
        AffineSpanAxisProjection {
            absolute_axis_derivatives: vec![1.into(), 1.into()],
        },
        AffineSpanAxisProjection {
            absolute_axis_derivatives: vec![0.into(), 2.into()],
        },
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let half = (Real::one() / Real::from(2)).unwrap();
        let replay = certify_axis_projected_motion_limits(
            &spans,
            &axes,
            half.clone(),
            half.clone(),
            half.clone(),
            policy,
        )
        .unwrap();
        assert!(replay.all_satisfied());
        let plan = plan_axis_projected_motion_limits(&spans, &axes, policy).unwrap();
        assert_eq!(plan.maximum_path_feed, half);
        assert_eq!(plan.maximum_path_acceleration, half);
        assert_eq!(plan.maximum_path_jerk, half);
        for row in [
            plan.feed_bottleneck,
            plan.acceleration_bottleneck,
            plan.jerk_bottleneck,
        ] {
            assert_eq!((row.span_index, row.axis_index), (1, 1));
        }
        assert!(plan.all_satisfied());
        assert_eq!(plan.certification.rows.len(), 4);
        assert_eq!(plan.bottleneck_certification.certified_satisfied_rows, 3);
    }
}

/// A missing sign proof cannot hide a negative derivative or a span of proved zeros.
#[test]
fn axis_domain_checks_continue_after_an_unknown_sign() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (bad, expected) in [
            (
                vec![hidden_positive(), (-1).into()],
                RouteCertificationError::NegativeAxisProjection,
            ),
            (
                vec![0.into(), 0.into()],
                RouteCertificationError::DegenerateAxisProjection,
            ),
            (
                vec![1.into()],
                RouteCertificationError::AxisProjectionShapeMismatch,
            ),
        ] {
            let axes = [
                AxisMotionLimits {
                    maximum_velocity: hidden_positive(),
                    ..limits()
                },
                limits(),
            ];
            let spans = span(bad);
            assert_eq!(
                plan_axis_projected_motion_limits(&spans, &axes, policy).unwrap_err(),
                expected
            );
            assert_eq!(
                certify_axis_projected_motion_limits(
                    &spans,
                    &axes,
                    1.into(),
                    1.into(),
                    1.into(),
                    policy,
                )
                .unwrap_err(),
                expected
            );
        }
    }
}

/// Reject an invalid proposal even if an earlier positive input is unresolved.
#[test]
fn axis_candidate_checks_reject_a_later_zero_jerk() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let result = certify_axis_projected_motion_limits(
            &span(vec![1.into()]),
            &[limits()],
            hidden_positive(),
            1.into(),
            0.into(),
            policy,
        );
        assert_eq!(result.unwrap_err(), RouteCertificationError::ZeroJerk);
    }
}

/// A prefix can look like a complete grid even after losing every violating row.
#[test]
fn axis_replay_cannot_discard_a_whole_span() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let spans = [1, 2].map(|d| AffineSpanAxisProjection {
            absolute_axis_derivatives: vec![d.into()],
        });
        let mut report = certify_axis_projected_motion_limits(
            &spans,
            &[limits()],
            1.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap();
        assert!(!report.all_satisfied());
        assert_eq!(
            report
                .rows
                .pop()
                .unwrap()
                .certification
                .certified_violation_rows,
            3
        );
        assert!(report.rows[0].certification.all_satisfied());
        assert!(!report.all_satisfied());
    }
}

/// Reuse the thread-local allocator to fail a selected layout only once.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// The complete projection grid must fit before any individual row is emitted.
#[test]
fn a_refused_axis_grid_is_a_typed_error_and_retry_succeeds() {
    use hyperpath::AxisProjectionRowReport;
    use std::alloc::Layout;

    let axes = vec![limits(); 17];
    let spans = span(vec![Real::one(); axes.len()]);
    let layout = Layout::array::<AxisProjectionRowReport>(axes.len()).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let build = || plan_axis_projected_motion_limits(&spans, &axes, policy);
        assert_eq!(
            test_allocation::refuse(Some(layout), 0, build).unwrap_err(),
            RouteCertificationError::StorageUnavailable {
                elements: axes.len(),
                element_bytes: size_of::<AxisProjectionRowReport>(),
            }
        );
        let retry = build().unwrap();
        assert_eq!(retry.certification.rows.len(), axes.len());
        assert!(retry.all_satisfied());
    }
}

/// An axis of undecided sign is neither a proved stop nor evidence of motion.
/// A resolved minimum in one dimension does not discharge another's tie.
#[test]
fn projection_requires_every_sign_and_each_first_minimum() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let spans = span(vec![0.into(), hidden_positive()]);
        assert_eq!(
            plan_axis_projected_motion_limits(&spans, &[limits(), limits()], policy).unwrap_err(),
            RouteCertificationError::PredicateUnresolved
        );
        let high = Real::one() + hidden_positive();
        let axes = [
            limits(),
            AxisMotionLimits {
                maximum_velocity: high.clone(),
                maximum_jerk: high,
                ..limits()
            },
            AxisMotionLimits {
                maximum_velocity: (Real::one() / Real::from(2)).unwrap(),
                maximum_jerk: 2.into(),
                ..limits()
            },
        ];
        let spans = span(vec![Real::one(); 3]);
        assert_eq!(
            plan_axis_projected_motion_limits(&spans, &axes, policy).unwrap_err(),
            RouteCertificationError::PredicateUnresolved
        );
    }
}
