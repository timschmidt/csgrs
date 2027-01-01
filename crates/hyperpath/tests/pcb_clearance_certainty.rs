//! Exact PCB dimensions, contours, and clearance reports at unresolved decision boundaries.

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    BoardContourError, CardinalRotation, ClearanceStatus, LinePathSegment, NetId, PcbBoardOutline,
    PcbCardinalRectPad, PcbConvexBoardOutline, PcbOrthogonalBoardOutline, PcbRectPad,
    PcbRoundedRectPad, PcbTrace, SweptLineSegment, TraceLayer, check_rect_pad_board_clearance,
    check_trace_clearance, check_trace_orthogonal_board_clearance,
};
use hyperreal::Real;

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Exercise the permissive policy first to expose reuse of a cached approximate decision.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT];

/// Construct an integer point for the exact reference fixtures.
fn point(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Retain the horizontal segment from x = 0 to x = 2.
fn horizontal(y: i64) -> LinePathSegment {
    LinePathSegment::new(point(0, y), point(2, y), PredicatePolicy::STRICT).unwrap()
}

/// A negative width hidden below the terminal precision cannot become a stored sweep fact.
#[test]
fn swept_width_requires_proof() {
    let width = -hidden_positive();
    for policy in POLICIES {
        assert_eq!(
            SweptLineSegment::new(horizontal(0), width.clone(), policy).unwrap_err(),
            hyperpath::DimensionError::Unresolved {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided
            }
        );
        assert_eq!(
            SweptLineSegment::new(horizontal(0), Real::zero(), policy)
                .unwrap()
                .facts()
                .width_nonnegative,
            Some(true)
        );
    }
}

/// Test both local axes of rectangular footprints, including the quarter-turn case.
#[test]
fn pad_extents_require_proof() {
    let tiny = hidden_positive();
    for policy in POLICIES {
        for (w, h) in [(-tiny.clone(), Real::one()), (Real::one(), -tiny.clone())] {
            assert!(
                PcbRectPad::new(
                    NetId(1),
                    TraceLayer(0),
                    point(0, 0),
                    w.clone(),
                    h.clone(),
                    policy
                )
                .is_err()
            );
            assert!(
                PcbCardinalRectPad::new(
                    NetId(1),
                    TraceLayer(0),
                    point(0, 0),
                    w.clone(),
                    h.clone(),
                    CardinalRotation::Deg90,
                    policy
                )
                .is_err()
            );
            assert!(
                PcbRoundedRectPad::new(
                    NetId(1),
                    TraceLayer(0),
                    point(0, 0),
                    w,
                    h,
                    Real::zero(),
                    policy
                )
                .is_err()
            );
        }
    }
}

/// An exactly maximal corner radius fits, but a radius larger by 2⁻²⁰⁴⁸ does not.
#[test]
fn rounded_corner_must_fit_both_extents() {
    let large = Real::one() + hidden_positive();
    for policy in POLICIES {
        for (w, h) in [(2, 4), (4, 2)] {
            let pad = |r| {
                PcbRoundedRectPad::new(
                    NetId(1),
                    TraceLayer(0),
                    point(0, 0),
                    Real::from(w),
                    Real::from(h),
                    r,
                    policy,
                )
            };
            assert!(pad(large.clone()).is_err());
            assert!(pad(Real::one()).is_ok());
        }
    }
}

/// Rectangular bounds can coincide, but a reversed interval cannot pass as a singleton.
#[test]
fn board_bounds_require_certified_order() {
    let tiny = hidden_positive();
    for policy in POLICIES {
        assert!(
            PcbBoardOutline::new(Point2::new(tiny.clone(), Real::zero()), point(0, 2), policy)
                .is_err()
        );
        assert!(PcbBoardOutline::new(point(0, 0), point(0, 2), policy).is_ok());
    }
}

/// The positive displacement is smaller than the terminal resolution.
/// Swapping the bounds changes the true order but leaves both comparisons
/// unresolved. A unit displacement proves a reversal on the same axis.
#[test]
fn board_order_explains_each_blocked_axis() {
    use hyperlimit::{Escalation, RefinementNeed};
    use hyperpath::{Axis, BoardBoundsError};
    let tiny = hidden_positive();
    for policy in POLICIES {
        for (axis, name, near, reversed) in [
            (
                Axis::X,
                "x",
                Point2::new(tiny.clone(), Real::zero()),
                point(1, 0),
            ),
            (
                Axis::Y,
                "y",
                Point2::new(Real::zero(), tiny.clone()),
                point(0, 1),
            ),
        ] {
            let fail = |min, max| PcbBoardOutline::new(min, max, policy).unwrap_err();
            let invalid = fail(reversed, point(0, 0));
            assert_eq!(invalid, BoardBoundsError::Reversed(axis));
            assert_eq!(
                invalid.to_string(),
                format!("board outline {name} bounds must be ordered")
            );
            for error in [fail(near.clone(), point(0, 0)), fail(point(0, 0), near)] {
                assert_eq!(
                    error,
                    BoardBoundsError::Unresolved {
                        axis,
                        needed: RefinementNeed::RealRefinement,
                        stage: Escalation::Undecided,
                    }
                );
                assert_eq!(
                    error.to_string(),
                    format!("board outline {name} bound order is unresolved")
                );
            }
        }
        // Failure on x takes precedence even when the y interval is reversed.
        assert!(matches!(
            PcbBoardOutline::new(Point2::new(tiny.clone(), Real::one()), point(0, 0), policy),
            Err(BoardBoundsError::Unresolved { axis: Axis::X, .. })
        ));
    }
}

/// A trace of zero width on a collapsed board exactly meets a zero
/// clearance requirement. A positive clearance fails at the same edge.
#[test]
fn board_zero_extents_retain_closed_trace_clearance() {
    use hyperpath::check_trace_board_clearance;
    for policy in POLICIES {
        for max in [point(0, 2), point(2, 0), point(0, 0)] {
            let board = PcbBoardOutline::new(point(0, 0), max.clone(), policy).unwrap();
            let trace = board_test_trace(point(0, 0), max, policy);
            for (rule, expected) in [
                (Real::zero(), ClearanceStatus::CertifiedClear),
                (Real::one(), ClearanceStatus::ClearanceViolation),
            ] {
                let report = check_trace_board_clearance(&trace, &board, &rule, policy);
                assert_eq!(report.status, expected);
                assert_eq!(report.axis_gap, Some(Real::zero()));
            }
        }
    }
}

/// Only the horizontal rejection can skip the second rational comparison.
#[cfg(feature = "dispatch-trace")]
#[test]
fn board_bounds_stop_at_the_first_failed_comparison() {
    use hyperreal::dispatch_trace;
    for policy in POLICIES {
        for (min, count) in [(point(1, 1), 1), (point(0, 1), 2), (point(0, 0), 2)] {
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                PcbBoardOutline::new(min.clone(), point(0, 0), policy)
            });
            assert_eq!(result.is_ok(), min == point(0, 0));
            let trace = dispatch_trace::take_trace();
            let calls = trace
                .dispatch
                .iter()
                .filter(|row| row.layer == "hyperlimit")
                .map(|row| (row.operation, row.path, row.count))
                .collect::<Vec<_>>();
            assert_eq!(calls, [("compare_reals", "exact-rational", count)]);
        }
    }
}

/// Uniform local turns do not imply simplicity for the star inscribed in this convex pentagon.
#[test]
fn strictly_convex_outline_rejects_crossed_star() {
    let hull = [
        point(0, 0),
        point(4, 0),
        point(5, 3),
        point(2, 5),
        point(-1, 3),
    ];
    for policy in POLICIES {
        assert!(PcbConvexBoardOutline::new(hull.to_vec(), policy).is_ok());
        for order in [[0, 2, 4, 1, 3], [3, 1, 4, 2, 0]] {
            assert_eq!(
                PcbConvexBoardOutline::new(order.map(|i| hull[i].clone()).to_vec(), policy)
                    .unwrap_err(),
                BoardContourError::SelfIntersecting
            );
        }
    }
}

/// Parallel unit-width traces at center distance three have exactly two units of clearance.
#[test]
fn trace_pair_clearance_preserves_threshold_uncertainty() {
    let trace = |net, y| {
        PcbTrace::new(
            NetId(net),
            TraceLayer(0),
            SweptLineSegment::new(horizontal(y), Real::one(), PredicatePolicy::STRICT).unwrap(),
            PredicatePolicy::STRICT,
        )
    };
    let a = trace(0, 0);
    let b = trace(1, 3);
    let threshold = Real::from(2) + hidden_positive();
    for policy in POLICIES {
        for (clearance, status) in [
            (threshold.clone(), ClearanceStatus::Unknown),
            (Real::from(2), ClearanceStatus::CertifiedClear),
            (Real::from(3), ClearanceStatus::ClearanceViolation),
        ] {
            assert_eq!(
                check_trace_clearance(&a, &b, &clearance, policy).status,
                status
            );
        }
    }
}

/// A right edge closer than the left by 2⁻²⁰⁴⁸ must not be skipped during minimization.
#[test]
fn clearance_does_not_publish_an_unproved_minimum() {
    let right = Real::from(3) - hidden_positive();
    for policy in POLICIES {
        let corners = vec![
            point(-3, -5),
            Point2::new(right.clone(), Real::from(-5)),
            Point2::new(right.clone(), Real::from(5)),
            point(-3, 5),
        ];
        let board = PcbBoardOutline::new(corners[0].clone(), corners[2].clone(), policy).unwrap();
        let pad = PcbRectPad::new(
            NetId(1),
            TraceLayer(0),
            point(0, 0),
            Real::zero(),
            Real::zero(),
            policy,
        )
        .unwrap();
        let report = check_rect_pad_board_clearance(&pad, &board, &Real::one(), policy);
        assert_eq!(report.status, ClearanceStatus::CertifiedClear);
        assert!(report.copper_gap.is_none());
        let contour = PcbOrthogonalBoardOutline::new(corners, policy).unwrap();
        let segment = LinePathSegment::new(point(0, -1), point(0, 1), policy).unwrap();
        let trace = PcbTrace::new(
            NetId(2),
            TraceLayer(0),
            SweptLineSegment::new(segment, Real::zero(), policy).unwrap(),
            policy,
        );
        assert_eq!(
            check_trace_orthogonal_board_clearance(&trace, &contour, &Real::one(), policy).status,
            ClearanceStatus::CertifiedClear
        );
        assert_eq!(
            check_trace_orthogonal_board_clearance(&trace, &contour, &Real::from(3), policy).status,
            ClearanceStatus::Unknown
        );
    }
}

/// Specialty pads and curved boards also retain unqualified dimensions and contour facts.
#[test]
fn specialty_shapes_require_certified_construction() {
    use hyperpath::{
        PcbCircularBoardOutline, PcbConvexPad, PcbObroundBoardOutline, PcbObroundPad,
        PcbOrientedRectPad, PcbOrthogonalPad,
    };
    let tiny = hidden_positive();
    for policy in POLICIES {
        for (input, expected) in [
            (
                -tiny.clone(),
                hyperpath::DimensionError::Unresolved {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided,
                },
            ),
            (-Real::one(), hyperpath::DimensionError::Negative),
        ] {
            assert_eq!(
                PcbCircularBoardOutline::new(point(0, 0), input.clone(), policy).unwrap_err(),
                expected
            );
            assert_eq!(
                PcbObroundBoardOutline::new(horizontal(0), input.clone(), policy).unwrap_err(),
                expected
            );
            assert_eq!(
                PcbObroundPad::new(NetId(1), TraceLayer(0), horizontal(0), input, policy)
                    .unwrap_err(),
                expected
            );
        }
        let almost_unit = Point2::new(Real::one() + tiny.clone(), Real::zero());
        assert!(
            PcbOrientedRectPad::new(
                NetId(1),
                TraceLayer(0),
                point(0, 0),
                Real::one(),
                Real::one(),
                almost_unit,
                policy
            )
            .is_err()
        );
        let star = vec![
            point(0, 0),
            point(5, 3),
            point(-1, 3),
            point(4, 0),
            point(2, 5),
        ];
        assert_eq!(
            PcbConvexPad::new(NetId(1), TraceLayer(0), star, policy).unwrap_err(),
            BoardContourError::SelfIntersecting
        );
        let thin = vec![
            point(0, 0),
            Point2::new(tiny.clone(), Real::zero()),
            Point2::new(tiny.clone(), Real::one()),
            point(0, 1),
        ];
        assert_eq!(
            PcbOrthogonalPad::new(NetId(1), TraceLayer(0), thin.clone(), policy).unwrap_err(),
            BoardContourError::UnknownOrientation
        );
        assert_eq!(
            PcbOrthogonalBoardOutline::new(thin, policy).unwrap_err(),
            BoardContourError::UnknownOrientation
        );
    }
}

/// A source rule more restrictive by 2⁻²⁰⁴⁸ must survive selection across nets.
#[test]
fn specctra_audit_requires_proof_before_selecting_a_pair_rule() {
    use hyperpath::{
        SpecctraRouteRuleAuditError, SpecctraRouteRuleRecord, SpecctraTraceRecord,
        audit_specctra_trace_rule_clearances,
    };
    let traces = [0, 3].map(|y| SpecctraTraceRecord {
        net: NetId(y as u32),
        layer: TraceLayer(0),
        start: point(0, y),
        end: point(2, y),
        width: Real::one(),
    });
    let tiny = hidden_positive();
    let rules = [
        SpecctraRouteRuleRecord {
            net: Some(NetId(0)),
            layer: None,
            width: Real::one(),
            clearance: Real::from(2),
        },
        SpecctraRouteRuleRecord {
            net: Some(NetId(3)),
            layer: None,
            width: Real::one(),
            clearance: Real::from(2) + tiny,
        },
    ];
    for policy in POLICIES {
        assert_eq!(
            audit_specctra_trace_rule_clearances(&traces, &rules, policy).unwrap_err(),
            SpecctraRouteRuleAuditError::PairOrderUnresolved {
                first_index: 0,
                second_index: 1,
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided
            }
        );
    }
}

/// Selecting one width rule still requires independent proof at the final width threshold.
#[test]
fn specctra_width_distinguishes_uncertainty_from_an_invalid_rule() {
    use hyperpath::{
        SpecctraRouteRuleAuditError, SpecctraRouteRuleRecord, SpecctraRouteRuleWidthStatus,
        SpecctraTraceRecord, audit_specctra_route_rule_widths,
    };
    let trace = SpecctraTraceRecord {
        net: NetId(0),
        layer: TraceLayer(0),
        start: point(0, 0),
        end: point(2, 0),
        width: Real::one(),
    };
    let tiny = hidden_positive();
    let rule = SpecctraRouteRuleRecord {
        net: None,
        layer: None,
        width: Real::one() + tiny.clone(),
        clearance: Real::one(),
    };
    for policy in POLICIES {
        let audit = |r: &SpecctraRouteRuleRecord| {
            audit_specctra_route_rule_widths(
                std::slice::from_ref(&trace),
                &[],
                std::slice::from_ref(r),
                policy,
            )
        };
        let report = audit(&rule).unwrap();
        assert_eq!(
            report.items()[0].width_status,
            SpecctraRouteRuleWidthStatus::Unknown {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided
            }
        );
        assert!(!report.all_widths_certified());
        for (clearance, err) in [
            (
                -tiny.clone(),
                SpecctraRouteRuleAuditError::RuleSignUnresolved {
                    rule_index: 0,
                    field: hyperpath::SpecctraRuleField::Clearance,
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided,
                },
            ),
            (
                Real::from(-1),
                SpecctraRouteRuleAuditError::NegativeRuleValue {
                    rule_index: 0,
                    field: hyperpath::SpecctraRuleField::Clearance,
                },
            ),
        ] {
            assert_eq!(
                audit(&SpecctraRouteRuleRecord {
                    clearance,
                    ..rule.clone()
                })
                .unwrap_err(),
                err
            );
        }
    }
}

/// A diagonal segment's bounding box can contain a pad far from the centerline.
#[test]
fn diagonal_trace_uses_the_segment_for_rectangular_pad_spacing() {
    use hyperpath::{check_trace_rect_pad_clearance, check_trace_rounded_rect_pad_clearance};
    for policy in POLICIES {
        for (start, end) in [(point(0, 0), point(10, 10)), (point(10, 10), point(0, 0))] {
            let line = LinePathSegment::new(start, end, policy).unwrap();
            let trace = PcbTrace::new(
                NetId(1),
                TraceLayer(0),
                SweptLineSegment::new(line, Real::from(2), policy).unwrap(),
                policy,
            );
            let pad = |center| {
                PcbRectPad::new(
                    NetId(2),
                    TraceLayer(0),
                    center,
                    Real::from(2),
                    Real::from(2),
                    policy,
                )
                .unwrap()
            };
            let square = pad(point(2, 8));
            // The nearest corner is (3,7), at squared distance 8 from y=x.
            for (rule, status) in [
                (1, ClearanceStatus::CertifiedClear),
                (2, ClearanceStatus::ClearanceViolation),
            ] {
                assert_eq!(
                    check_trace_rect_pad_clearance(&trace, &square, &Real::from(rule), policy)
                        .status,
                    status
                );
            }
            // Radius one shrinks the square to a point at (2,8) before the disk sweep.
            // Its squared center distance is 18, with two units of combined radii.
            let disk = PcbRoundedRectPad::new(
                NetId(2),
                TraceLayer(0),
                point(2, 8),
                Real::from(2),
                Real::from(2),
                Real::one(),
                policy,
            )
            .unwrap();
            for (rule, status) in [
                (2, ClearanceStatus::CertifiedClear),
                (3, ClearanceStatus::ClearanceViolation),
            ] {
                assert_eq!(
                    check_trace_rounded_rect_pad_clearance(
                        &trace,
                        &disk,
                        &Real::from(rule),
                        policy
                    )
                    .status,
                    status
                );
            }
            assert_eq!(
                check_trace_rect_pad_clearance(&trace, &pad(point(5, 5)), &Real::zero(), policy)
                    .status,
                ClearanceStatus::NoShortViolation
            );
        }
    }
}

/// Construct a zero-width trace so board containment depends only on its endpoints.
fn board_test_trace(start: Point2, end: Point2, policy: PredicatePolicy) -> PcbTrace {
    let segment = LinePathSegment::new(start, end, policy).unwrap();
    PcbTrace::new(
        NetId(1),
        TraceLayer(0),
        SweptLineSegment::new(segment, Real::zero(), policy).unwrap(),
        policy,
    )
}

/// Nearly equidistant endpoints can both satisfy or both violate the radial limit.
/// At the intervening threshold the displacement is too small for certification.
#[test]
fn circle_clearance_survives_unresolved_endpoint_order() {
    use hyperpath::{PcbCircularBoardOutline, check_trace_circular_board_clearance};
    for policy in POLICIES {
        let board = PcbCircularBoardOutline::new(point(0, 0), Real::from(3), policy).unwrap();
        let near = Point2::new(Real::from(2) + hidden_positive(), Real::zero());
        for (a, b) in [(point(-2, 0), near.clone()), (near, point(-2, 0))] {
            let trace = board_test_trace(a, b, policy);
            for (clearance, expected) in [
                (0, ClearanceStatus::CertifiedClear),
                (1, ClearanceStatus::Unknown),
                (2, ClearanceStatus::ClearanceViolation),
                (4, ClearanceStatus::ClearanceViolation),
            ] {
                let report = check_trace_circular_board_clearance(
                    &trace,
                    &board,
                    &Real::from(clearance),
                    policy,
                );
                assert_eq!(report.status, expected, "clearance {clearance}");
                assert!(report.centerline_intersection.is_none() && report.axis_gap.is_none());
            }
        }
    }
}

/// One trace endpoint is indistinguishable from a side contact. A second endpoint
/// outside the capsule proves a violation in either traversal direction.
#[test]
fn capsule_clearance_retains_an_independent_endpoint_violation() {
    use hyperpath::{PcbObroundBoardOutline, check_trace_obround_board_clearance};
    for policy in POLICIES {
        let board = PcbObroundBoardOutline::new(horizontal(0), Real::from(4), policy).unwrap();
        let near = Point2::new(Real::one(), Real::from(2) + hidden_positive());
        for (end, expected) in [
            (point(2, 3), ClearanceStatus::ClearanceViolation),
            (point(2, 0), ClearanceStatus::Unknown),
        ] {
            for (a, b) in [(near.clone(), end.clone()), (end, near.clone())] {
                let trace = board_test_trace(a, b, policy);
                let report =
                    check_trace_obround_board_clearance(&trace, &board, &Real::zero(), policy);
                assert_eq!(report.status, expected);
                assert!(report.centerline_intersection.is_none() && report.axis_gap.is_none());
            }
        }
    }
}

/// The pad's left margin is too close to one to decide. Its bottom edge is
/// independently outside the board and supplies the signed violation witness.
#[test]
fn rectangular_clearance_retains_a_later_violating_margin() {
    for policy in POLICIES {
        let board = PcbBoardOutline::new(point(0, 0), point(10, 10), policy).unwrap();
        for (y, expected, gap) in [
            (
                -2,
                ClearanceStatus::ClearanceViolation,
                Some(Real::from(-2)),
            ),
            (5, ClearanceStatus::Unknown, None),
        ] {
            let pad = PcbRectPad::new(
                NetId(1),
                TraceLayer(0),
                Point2::new(Real::one() + hidden_positive(), Real::from(y)),
                Real::zero(),
                Real::zero(),
                policy,
            )
            .unwrap();
            let report = check_rect_pad_board_clearance(&pad, &board, &Real::one(), policy);
            assert_eq!((report.status, report.copper_gap), (expected, gap));
        }
    }
}

/// A vertical trace starts within 2⁻²⁰⁴⁸ of the square's bottom edge. Test the
/// convex and orthogonal boundary rules with a second endpoint on each side.
#[test]
fn polygon_board_clearance_tests_both_endpoints_after_an_uncertain_side() {
    use hyperpath::check_trace_convex_board_clearance;
    for policy in POLICIES {
        let vertices = vec![point(0, 0), point(10, 0), point(10, 10), point(0, 10)];
        let convex = PcbConvexBoardOutline::new(vertices.clone(), policy).unwrap();
        let orthogonal = PcbOrthogonalBoardOutline::new(vertices, policy).unwrap();
        let near = Point2::new(Real::one(), hidden_positive());
        for (end, expected) in [
            (point(1, -2), ClearanceStatus::ClearanceViolation),
            (point(1, 5), ClearanceStatus::Unknown),
        ] {
            for (a, b) in [(near.clone(), end.clone()), (end, near.clone())] {
                let trace = board_test_trace(a, b, policy);
                let statuses = [
                    check_trace_convex_board_clearance(&trace, &convex, &Real::zero(), policy)
                        .status,
                    check_trace_orthogonal_board_clearance(
                        &trace,
                        &orthogonal,
                        &Real::zero(),
                        policy,
                    )
                    .status,
                ];
                assert_eq!(statuses.each_ref(), [&expected; 2]);
            }
        }
    }
}

/// Every positive-length overlap with an orthogonal board edge fails the boundary
/// rule, including the entire edge in either direction. A single contact is allowed.
#[test]
fn orthogonal_board_full_edge_overlap_matches_partial_overlap() {
    for policy in POLICIES {
        let board = PcbOrthogonalBoardOutline::new(
            vec![point(0, 0), point(10, 0), point(10, 10), point(0, 10)],
            policy,
        )
        .unwrap();
        for (start, end, expected) in [
            (
                point(0, 0),
                point(10, 0),
                ClearanceStatus::ClearanceViolation,
            ),
            (
                point(0, 0),
                point(7, 0),
                ClearanceStatus::ClearanceViolation,
            ),
            (point(4, 0), point(4, 3), ClearanceStatus::CertifiedClear),
        ] {
            for (a, b) in [(start.clone(), end.clone()), (end, start)] {
                let trace = board_test_trace(a, b, policy);
                assert_eq!(
                    check_trace_orthogonal_board_clearance(&trace, &board, &Real::zero(), policy,)
                        .status,
                    expected
                );
            }
        }
    }
}

/// A trace can join two boundary points across the exterior of a concave notch
/// without a proper crossing or an overlapping edge. An interior chord can also
/// touch the boundary at both ends.
#[test]
fn orthogonal_board_distinguishes_exterior_and_interior_chords() {
    for policy in POLICIES {
        let board = PcbOrthogonalBoardOutline::new(
            vec![
                point(0, 0),
                point(10, 0),
                point(10, 8),
                point(7, 8),
                point(7, 3),
                point(3, 3),
                point(3, 8),
                point(0, 8),
            ],
            policy,
        )
        .unwrap();
        for (start, end, expected) in [
            (
                point(3, 8),
                point(7, 8),
                ClearanceStatus::ClearanceViolation,
            ),
            (
                point(3, 5),
                point(7, 5),
                ClearanceStatus::ClearanceViolation,
            ),
            (point(0, 5), point(3, 5), ClearanceStatus::CertifiedClear),
        ] {
            for (a, b) in [(start.clone(), end.clone()), (end, start)] {
                let trace = board_test_trace(a, b, policy);
                assert_eq!(
                    check_trace_orthogonal_board_clearance(&trace, &board, &Real::zero(), policy)
                        .status,
                    expected
                );
            }
        }
    }
}

/// Subdividing two vertical walls at the crossing height turns proper pairwise
/// crossings into endpoint touches on the walls. Both trace ends and the midpoint
/// still lie in material, while the interval across the notch is exterior.
#[test]
fn orthogonal_board_subdivided_walls_preserve_transverse_crossings() {
    for policy in POLICIES {
        for rotate in [false, true] {
            let p = |x: i64, y: i64| if rotate { point(-y, x) } else { point(x, y) };
            let mut vertices = vec![
                p(0, 0),
                p(20, 0),
                p(20, 8),
                p(7, 8),
                p(7, 5),
                p(7, 3),
                p(3, 3),
                p(3, 5),
                p(3, 8),
                p(0, 8),
            ];
            for _ in 0..2 {
                let board = PcbOrthogonalBoardOutline::new(vertices.clone(), policy).unwrap();
                for (a, b) in [(p(1, 5), p(19, 5)), (p(19, 5), p(1, 5))] {
                    let trace = board_test_trace(a, b, policy);
                    assert_eq!(
                        check_trace_orthogonal_board_clearance(
                            &trace,
                            &board,
                            &Real::zero(),
                            policy
                        )
                        .status,
                        ClearanceStatus::ClearanceViolation
                    );
                }
                vertices.reverse();
            }
        }
    }
}

/// Compare horizontal and vertical chords against closed intervals of a U-shaped
/// board. On a boundary line, positive overlap with an edge is forbidden. Every
/// other chord must fit in a single interval of material at its fixed coordinate.
#[test]
fn orthogonal_board_chords_match_exact_material_intervals() {
    let policy = PredicatePolicy::STRICT;
    let board = PcbOrthogonalBoardOutline::new(
        vec![
            point(0, 0),
            point(20, 0),
            point(20, 8),
            point(7, 8),
            point(7, 5),
            point(7, 3),
            point(3, 3),
            point(3, 5),
            point(3, 8),
            point(0, 8),
        ],
        policy,
    )
    .unwrap();
    let positions = [-1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 13, 19, 20, 21];
    for vertical in [false, true] {
        for &fixed in &positions {
            for (index, &lo) in positions.iter().enumerate() {
                for &hi in &positions[index + 1..] {
                    let allowed = if vertical {
                        match fixed {
                            1..=2 | 8..=19 => lo >= 0 && hi <= 8,
                            3..=7 => lo >= 0 && hi <= 3,
                            _ => false,
                        }
                    } else {
                        match fixed {
                            1..=2 => lo >= 0 && hi <= 20,
                            3..=7 => (lo >= 0 && hi <= 3) || (lo >= 7 && hi <= 20),
                            _ => false,
                        }
                    };
                    let p = |t| {
                        if vertical {
                            point(fixed, t)
                        } else {
                            point(t, fixed)
                        }
                    };
                    let trace = board_test_trace(p(lo), p(hi), policy);
                    let expected = if allowed {
                        ClearanceStatus::CertifiedClear
                    } else {
                        ClearanceStatus::ClearanceViolation
                    };
                    assert_eq!(
                        check_trace_orthogonal_board_clearance(
                            &trace,
                            &board,
                            &Real::zero(),
                            policy
                        )
                        .status,
                        expected,
                        "vertical {vertical}, line {fixed}, interval [{lo}, {hi}]"
                    );
                }
            }
        }
    }
}

/// A zero extension leaves the whole source as the proposed route. Even
/// isolated endpoint contact and tangency must block that proposal.
#[test]
fn zero_detours_check_the_retained_segment_against_closed_keepouts() {
    use hyperpath::{
        MeanderError, MeanderKeepout, MeanderObstacle, OffsetSide,
        classify_meander_placement_slots_with_keepouts, keepout_aware_detour_meander,
        obstacle_aware_detour_meander,
    };
    let side = OffsetSide::Left;
    let source = horizontal(0);
    let obstacle = MeanderObstacle {
        min: point(2, 0),
        max: point(3, 1),
    };
    for policy in POLICIES {
        assert_eq!(
            obstacle_aware_detour_meander(
                &source,
                Real::zero(),
                2,
                side,
                vec![obstacle.clone()],
                policy
            )
            .unwrap_err(),
            MeanderError::ObstacleConflict
        );
        for keepout in [
            MeanderKeepout::Rectangular(obstacle.clone()),
            MeanderKeepout::Circular {
                center: point(1, 1),
                radius: Real::one(),
            },
            MeanderKeepout::OrthogonalPolygon {
                vertices: vec![point(1, 0), point(3, 0), point(3, 1), point(1, 1)],
            },
            MeanderKeepout::OrthogonalPolygon {
                vertices: vec![point(-1, -1), point(-1, 1), point(3, 1), point(3, -1)],
            },
        ] {
            let slots = classify_meander_placement_slots_with_keepouts(
                &source,
                Real::zero(),
                1,
                side,
                vec![keepout.clone()],
                policy,
            )
            .unwrap()
            .slots;
            assert!(slots[0].preferred_blocked && slots[0].opposite_blocked);
            assert_eq!(slots[0].selected_side, None);
            assert_eq!(keepout_aware_detour_meander(
                &source, Real::zero(), 1, side, vec![keepout], policy,
            ).unwrap_err(), MeanderError::ObstacleConflict);
        }
    }
}

/// A point needs no normal at zero extension. Its length is zero and
/// membership on the boundary of any closed keepout still blocks it.
#[test]
fn zero_detours_check_a_stationary_source() {
    use hyperpath::{
        MeanderError, MeanderKeepout, MeanderObstacle, OffsetSide, keepout_aware_detour_meander,
    };
    for policy in POLICIES {
        let source = LinePathSegment::new(point(1, 0), point(1, 0), policy).unwrap();
        let route = |keepout| {
            keepout_aware_detour_meander(
                &source,
                Real::zero(),
                1,
                OffsetSide::Left,
                vec![keepout],
                policy,
            )
        };
        for obstacle in [
            MeanderKeepout::Rectangular(MeanderObstacle {
                min: point(1, 0),
                max: point(1, 0),
            }),
            MeanderKeepout::Circular {
                center: point(0, 0),
                radius: Real::one(),
            },
            MeanderKeepout::OrthogonalPolygon {
                vertices: vec![point(0, 0), point(2, 0), point(2, 2), point(0, 2)],
            },
        ] {
            assert_eq!(route(obstacle).unwrap_err(), MeanderError::ObstacleConflict);
        }
        let clear = route(MeanderKeepout::Circular {
            center: point(0, 0),
            radius: Real::zero(),
        })
        .unwrap();
        assert!(clear.selected_sides.is_empty());
        assert_eq!(clear.meander.segments, [source]);
        assert_eq!(
            clear.meander.exact_axis_length(policy).unwrap(),
            Real::zero()
        );
    }
}

/// With no displacement the source needs no normal. A diagonal can miss
/// obstacles in its bounding box or touch a collapsed one at a single point.
#[test]
fn zero_detours_keep_diagonal_geometry_and_test_the_actual_segment() {
    use hyperpath::{
        MeanderError, MeanderKeepout, MeanderObstacle, OffsetSide, keepout_aware_detour_meander,
        obstacle_aware_detour_meander,
    };
    let side = OffsetSide::Right;
    let source = LinePathSegment::new(point(4, 4), point(0, 0), PredicatePolicy::STRICT).unwrap();
    let missed = MeanderObstacle {
        min: point(0, 3),
        max: point(1, 4),
    };
    let hit = MeanderObstacle {
        min: point(2, 2),
        max: point(2, 2),
    };
    for policy in POLICIES {
        let clear = obstacle_aware_detour_meander(
            &source,
            Real::zero(),
            1,
            side,
            vec![missed.clone()],
            policy,
        )
        .unwrap();
        assert_eq!(
            clear.meander.segments.as_slice(),
            std::slice::from_ref(&source)
        );
        assert!(clear.selected_sides.is_empty());
        let rectangle = MeanderKeepout::Rectangular(missed.clone());
        let disc = MeanderKeepout::Circular {
            center: point(0, 4),
            radius: Real::one(),
        };
        let notch = MeanderKeepout::OrthogonalPolygon {
            vertices: vec![
                point(0, 2),
                point(1, 2),
                point(1, 5),
                point(3, 5),
                point(3, 6),
                point(0, 6),
            ],
        };
        for keepouts in [vec![], vec![rectangle, disc, notch]] {
            let clear = keepout_aware_detour_meander(
                &source,
                Real::zero(),
                u64::MAX,
                side,
                keepouts.clone(),
                policy,
            )
            .unwrap();
            assert_eq!(
                clear.meander.segments.as_slice(),
                std::slice::from_ref(&source)
            );
            assert!(clear.selected_sides.is_empty());
            assert_eq!(clear.keepouts, keepouts);
        }
        for keepout in [
            MeanderKeepout::Rectangular(hit.clone()),
            MeanderKeepout::Circular {
                center: point(1, 1),
                radius: Real::zero(),
            },
            MeanderKeepout::OrthogonalPolygon {
                vertices: vec![point(0, 2), point(2, 2), point(2, 3), point(0, 3)],
            },
        ] {
            assert_eq!(keepout_aware_detour_meander(
                &source, Real::zero(), 1, side, vec![keepout], policy,
            ).unwrap_err(), MeanderError::ObstacleConflict);
        }
    }
}

/// Unresolved rectangle order is distinct from reversed bounds. A valid
/// point obstacle can still have unresolved incidence with a retained route.
#[test]
fn keepout_refusals_separate_unordered_input_from_unknown_decisions() {
    use hyperpath::{MeanderError, MeanderObstacle, OffsetSide, obstacle_aware_detour_meander};
    let source = horizontal(0);
    for policy in POLICIES {
        let run = |min, max| {
            obstacle_aware_detour_meander(
                &source,
                Real::zero(),
                1,
                OffsetSide::Left,
                vec![MeanderObstacle { min, max }],
                policy,
            )
            .unwrap_err()
        };
        let tiny = Point2::new(Real::one(), hidden_positive());
        assert_eq!(
            run(tiny.clone(), point(0, 0)),
            MeanderError::InvalidObstacleBounds
        );
        assert_eq!(
            run(point(1, 0), tiny.clone()),
            MeanderError::ObstacleDecisionUnknown
        );
        assert_eq!(
            run(tiny.clone(), tiny),
            MeanderError::ObstacleDecisionUnknown
        );
    }
}

/// The horizontal edges have width π − e. Reconstructing that displacement
/// can lack structural zero information even after comparing the endpoints.
fn symbolic_footprint() -> Vec<Point2> {
    vec![
        Point2::new(Real::e(), 1.into()),
        Point2::new(Real::pi(), 1.into()),
        Point2::new(Real::pi(), 2.into()),
        Point2::new(Real::e(), 2.into()),
    ]
}

/// The rectangle's lower edge lies on the preferred run from (0,1)
/// to (4,1). Its reverse winding represents the same closed keepout.
#[test]
fn symbolic_orthogonal_keepout_blocks_boundary_run() {
    use hyperpath::{MeanderKeepout, OffsetSide, keepout_aware_detour_meander};
    for policy in POLICIES {
        let source = LinePathSegment::new(point(0, 0), point(4, 0), policy).unwrap();
        let mut vertices = symbolic_footprint();
        for _ in 0..2 {
            let route = keepout_aware_detour_meander(
                &source,
                2.into(),
                1,
                OffsetSide::Left,
                vec![MeanderKeepout::OrthogonalPolygon {
                    vertices: vertices.clone(),
                }],
                policy,
            )
            .unwrap();
            assert_eq!(route.selected_sides, [OffsetSide::Right]);
            assert_eq!(
                route.meander.exact_axis_length(policy).unwrap(),
                Real::from(6)
            );
            vertices.reverse();
        }
    }
}

/// Reuse the same symbolic loop as a pad. Distinct endpoints must not
/// become a degenerate edge solely because a structural proof is absent.
#[test]
fn symbolic_orthogonal_pad_keeps_ordered_endpoints() {
    use hyperpath::{PcbOrthogonalPad, check_trace_orthogonal_pad_clearance};
    for policy in POLICIES {
        let vertices = symbolic_footprint();
        let pad = PcbOrthogonalPad::new(NetId(2), TraceLayer(0), vertices.clone(), policy).unwrap();
        assert_eq!(pad.vertices(), vertices);
        let trace = board_test_trace(point(0, 1), point(4, 1), policy);
        assert_eq!(
            check_trace_orthogonal_pad_clearance(&trace, &pad, &Real::zero(), policy).status,
            ClearanceStatus::NoShortViolation
        );
    }
}

/// Both boards have radius three. With the remaining radius unresolved
/// near zero, a unit displacement still proves failure. A zero displacement
/// cannot certify clearance from the square alone.
#[test]
fn radial_limits_retain_violations_when_the_sign_is_unknown() {
    use hyperpath::{
        PcbCircularBoardOutline, PcbCircularPad, PcbObroundBoardOutline,
        check_circular_pad_circular_board_clearance, check_circular_pad_obround_board_clearance,
        check_trace_circular_board_clearance, check_trace_obround_board_clearance,
    };
    for policy in POLICIES {
        let disk = PcbCircularBoardOutline::new(point(0, 0), Real::from(3), policy).unwrap();
        let capsule = PcbObroundBoardOutline::new(horizontal(0), Real::from(6), policy).unwrap();
        for rule in [
            Real::from(3) + hidden_positive(),
            Real::from(3) - hidden_positive(),
        ] {
            for (y, expected) in [
                (1, ClearanceStatus::ClearanceViolation),
                (0, ClearanceStatus::Unknown),
            ] {
                let pad =
                    PcbCircularPad::new(NetId(1), TraceLayer(0), point(0, y), Real::zero(), policy)
                        .unwrap();
                let trace = board_test_trace(point(0, 0), point(0, y), policy);
                for status in [
                    check_trace_circular_board_clearance(&trace, &disk, &rule, policy).status,
                    check_trace_obround_board_clearance(&trace, &capsule, &rule, policy).status,
                    check_circular_pad_circular_board_clearance(&pad, &disk, &rule, policy).status,
                    check_circular_pad_obround_board_clearance(&pad, &capsule, &rule, policy)
                        .status,
                ] {
                    assert_eq!(status, expected);
                }
            }
        }
    }
}

/// Projection onto the spine is undecided within 2^-2048 of its endpoint.
/// An endpoint disk still contains the point with y=1. The entire supporting
/// strip excludes y=3, even if the nearest cap cannot be chosen.
#[test]
fn capsule_limits_survive_unresolved_projection() {
    use hyperpath::{
        PcbCircularPad, PcbObroundBoardOutline, check_circular_pad_obround_board_clearance,
        check_trace_obround_board_clearance,
    };
    for policy in POLICIES {
        for (a, b) in [(point(0, 0), point(2, 0)), (point(2, 0), point(0, 0))] {
            let spine = LinePathSegment::new(a, b, policy).unwrap();
            let board = PcbObroundBoardOutline::new(spine, 8.into(), policy).unwrap();
            for x in [hidden_positive(), -hidden_positive()] {
                for (y, expected) in [
                    (1, ClearanceStatus::CertifiedClear),
                    (3, ClearanceStatus::ClearanceViolation),
                ] {
                    let p = Point2::new(x.clone(), Real::from(y));
                    let pad =
                        PcbCircularPad::new(NetId(1), TraceLayer(0), p.clone(), 2.into(), policy)
                            .unwrap();
                    assert_eq!(
                        check_circular_pad_obround_board_clearance(
                            &pad,
                            &board,
                            &Real::one(),
                            policy
                        )
                        .status,
                        expected
                    );
                    for (start, end) in [(p.clone(), point(1, 0)), (point(1, 0), p)] {
                        let trace = board_test_trace(start, end, policy);
                        assert_eq!(
                            check_trace_obround_board_clearance(
                                &trace,
                                &board,
                                &Real::from(2),
                                policy
                            )
                            .status,
                            expected
                        );
                    }
                }
            }
        }
    }
}

/// At the start of the (3,4) spine the normal (4,-3) has length five.
/// A subterminal shift along x hides the projection sign. Both endpoints
/// are outside radius four and the line itself stays more than four away.
/// For radius six the first cap suffices in either traversal.
#[test]
fn oblique_capsule_uses_independent_bounds() {
    use hyperpath::{
        PcbCircularPad, PcbObroundBoardOutline, check_circular_pad_obround_board_clearance,
    };
    for policy in POLICIES {
        let center = Point2::new(Real::from(4) + hidden_positive(), Real::from(-3));
        let pad =
            PcbCircularPad::new(NetId(2), TraceLayer(1), center, Real::zero(), policy).unwrap();
        for (a, b) in [(point(0, 0), point(3, 4)), (point(3, 4), point(0, 0))] {
            let spine = LinePathSegment::new(a, b, policy).unwrap();
            for (diameter, status) in [
                (8, ClearanceStatus::ClearanceViolation),
                (12, ClearanceStatus::CertifiedClear),
            ] {
                let board =
                    PcbObroundBoardOutline::new(spine.clone(), diameter.into(), policy).unwrap();
                let report =
                    check_circular_pad_obround_board_clearance(&pad, &board, &Real::zero(), policy);
                assert_eq!(report.status, status);
                assert!(report.copper_gap.is_none());
            }
        }
    }
}

/// The first point lies above the endpoint of a tiny horizontal spine.
/// The projection and squared strip comparison cannot settle containment.
/// A second case retains the collinear point beyond a tiny diagonal spine.
#[test]
fn short_spine_box_can_prove_exclusion() {
    use hyperpath::{PcbObroundBoardOutline, check_trace_obround_board_clearance};
    for policy in POLICIES {
        let h = Real::from(2).powi_i64(-350).unwrap();
        let y = Real::from(4) + hidden_positive();
        let area = &h * &y;
        let bound = Real::from(4) * (&h * &h);
        assert!(
            hyperlimit::compare_reals(
                &(Real::from(4) * (&area * &area)),
                &bound,
                PredicatePolicy::STRICT
            )
            .value()
            .is_none()
        );
        let diagonal = h.clone() + hidden_positive();
        for (end, probe) in [
            (
                Point2::new(h, Real::zero()),
                Point2::new(hidden_positive(), y),
            ),
            (Point2::new(diagonal.clone(), diagonal), point(4, 4)),
        ] {
            let spine = LinePathSegment::new(point(0, 0), end, policy).unwrap();
            let board = PcbObroundBoardOutline::new(spine, 2.into(), policy).unwrap();
            let trace = board_test_trace(probe.clone(), probe, policy);
            let report = check_trace_obround_board_clearance(&trace, &board, &Real::zero(), policy);
            assert_eq!(report.status, ClearanceStatus::ClearanceViolation);
        }
    }
}

/// At strip equality the nearest perpendicular foot might fall beyond
/// the spine. The displacement to the cap is strictly greater than two,
/// but too small to resolve. Never turn the strip test into acceptance.
#[test]
fn strip_equality_does_not_admit_an_unproved_cap() {
    use hyperpath::{
        PcbCircularPad, PcbObroundBoardOutline, check_circular_pad_obround_board_clearance,
    };
    for policy in POLICIES {
        let center = Point2::new(-hidden_positive(), Real::from(2));
        let pad =
            PcbCircularPad::new(NetId(2), TraceLayer(1), center, Real::zero(), policy).unwrap();
        let board = PcbObroundBoardOutline::new(horizontal(0), 4.into(), policy).unwrap();
        assert_eq!(
            check_circular_pad_obround_board_clearance(&pad, &board, &Real::zero(), policy).status,
            ClearanceStatus::Unknown
        );
    }
}

/// Check that a decided interior projection does not evaluate fallback
/// bounds. Negative eroded diameter rejects before any projection work.
#[cfg(feature = "dispatch-trace")]
#[test]
fn capsule_dispatch_stops_at_a_decisive_comparison() {
    use hyperpath::{
        PcbCircularPad, PcbObroundBoardOutline, check_circular_pad_obround_board_clearance,
    };
    use hyperreal::dispatch_trace;
    for policy in POLICIES {
        let board = PcbObroundBoardOutline::new(horizontal(0), 4.into(), policy).unwrap();
        let pad =
            PcbCircularPad::new(NetId(2), TraceLayer(1), point(1, 1), 2.into(), policy).unwrap();
        for (rule, comparisons, status) in [
            (0, 5, ClearanceStatus::CertifiedClear),
            (2, 1, ClearanceStatus::ClearanceViolation),
        ] {
            dispatch_trace::reset();
            let report = dispatch_trace::with_recording(|| {
                check_circular_pad_obround_board_clearance(&pad, &board, &Real::from(rule), policy)
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(report.status, status);
            assert_eq!(
                trace.operation_count("hyperlimit", "compare_reals"),
                comparisons
            );
            assert_eq!(trace.correlation_summary().approximation_events, 0);
        }
    }
}
