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
            "swept path width sign is unresolved"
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
        assert!(PcbCircularBoardOutline::new(point(0, 0), -tiny.clone(), policy).is_err());
        assert!(PcbObroundBoardOutline::new(horizontal(0), -tiny.clone(), policy).is_err());
        assert!(
            PcbObroundPad::new(
                NetId(1),
                TraceLayer(0),
                horizontal(0),
                -tiny.clone(),
                policy
            )
            .is_err()
        );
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
            SpecctraRouteRuleAuditError::UnknownRuleOrdering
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
            report.items[0].width_status,
            SpecctraRouteRuleWidthStatus::Unknown
        );
        assert!(!report.all_widths_certified());
        for (clearance, err) in [
            (
                -tiny.clone(),
                SpecctraRouteRuleAuditError::UnknownRuleOrdering,
            ),
            (
                Real::from(-1),
                SpecctraRouteRuleAuditError::NegativeRuleValue,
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
