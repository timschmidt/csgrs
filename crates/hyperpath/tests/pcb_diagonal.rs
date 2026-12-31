//! Closed disk spacing and orthogonal board containment for nonaxial straight traces.

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    ClearanceStatus::{
        CertifiedClear, ClearanceViolation, NoShortViolation, NotApplicable, Unknown,
    },
    LinePathSegment, NetId, PcbCircularPad, PcbOrthogonalBoardOutline, PcbTrace, PcbViaStack,
    SweptLineSegment, TraceLayer, check_trace_orthogonal_board_clearance,
    check_trace_pad_clearance, check_trace_via_clearance, check_trace_via_drill_clearance,
};

#[path = "support/routing_inputs.rs"]
pub mod routing_inputs;
use routing_inputs::{p, r, rq};

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Run permissive first to expose any approximate result cached for strict reuse.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT];

/// Sweep the closed centerline on the middle layer of the via fixtures.
fn trace(start: Point2, end: Point2, width: i64, policy: PredicatePolicy) -> PcbTrace {
    let line = LinePathSegment::new(start, end, policy).unwrap();
    PcbTrace::new(
        NetId(1),
        TraceLayer(1),
        SweptLineSegment::new(line, r(width), policy).unwrap(),
        policy,
    )
}

/// The foot of (2,11) is (6,8), five units away. The other two centers
/// lie on the extended line, five units beyond the respective end caps.
#[test]
fn disk_spacing_clamps_the_projection_and_counts_tangency_as_contact() {
    for policy in POLICIES {
        for (a, b) in [(p(0, 0), p(12, 16)), (p(12, 16), p(0, 0))] {
            let trace = trace(a, b, 2, policy);
            for center in [p(2, 11), p(-3, -4), p(15, 20)] {
                let check = |diameter, rule| {
                    let pad = PcbCircularPad::new(
                        NetId(2),
                        TraceLayer(1),
                        center.clone(),
                        r(diameter),
                        policy,
                    )
                    .unwrap();
                    let report = check_trace_pad_clearance(&trace, &pad, &rule, policy);
                    assert!(report.axis_gap.is_none() && report.centerline_intersection.is_none());
                    report.status
                };
                assert_eq!(check(4, r(2)), CertifiedClear);
                assert_eq!(check(4, rq(5, 2)), ClearanceViolation);
                assert_eq!(
                    check(4, r(2) + r(2).powi_i64(-600).unwrap()),
                    ClearanceViolation
                );
                assert_eq!(check(4, r(2) + hidden_positive()), Unknown);
                assert_eq!(check(8, r(0)), NoShortViolation);
                assert_eq!(check(9, r(1)), NoShortViolation);
            }
        }
    }
}

/// The land and drill leave gaps two and three at the same interior foot.
/// A land without a drill cannot certify a hole rule on a participating layer.
#[test]
fn via_rules_select_the_retained_disk_and_layer() {
    for policy in POLICIES {
        let trace = trace(p(0, 0), p(12, 16), 2, policy);
        for (net, last, applicable) in [(2, 2, true), (1, 2, false), (2, 0, false)] {
            let via = PcbViaStack::with_drill(
                NetId(net),
                TraceLayer(0),
                TraceLayer(last),
                p(2, 11),
                r(4),
                r(2),
                policy,
            )
            .unwrap();
            for (rule, land, hole) in [
                (2, CertifiedClear, CertifiedClear),
                (3, ClearanceViolation, CertifiedClear),
                (4, ClearanceViolation, ClearanceViolation),
            ] {
                assert_eq!(
                    check_trace_via_clearance(&trace, &via, &r(rule), policy).status,
                    if applicable { land } else { NotApplicable }
                );
                assert_eq!(
                    check_trace_via_drill_clearance(&trace, &via, &r(rule), policy).status,
                    if applicable { hole } else { NotApplicable }
                );
            }
        }
        let via = PcbViaStack::new(
            NetId(2),
            TraceLayer(0),
            TraceLayer(1),
            p(2, 11),
            r(4),
            policy,
        )
        .unwrap();
        assert_eq!(
            check_trace_via_drill_clearance(&trace, &via, &r(0), policy).status,
            Unknown
        );
    }
}

/// The board removes the upper left quadrant relative to (2,11).
/// Its reflex corner projects five units from the sloping centerline.
/// Chords between notch walls lie outside even when both ends touch.
#[test]
fn board_tests_the_open_chord_and_the_nearest_reflex_corner() {
    for policy in POLICIES {
        let mut vertices = vec![
            p(-10, -10),
            p(24, -10),
            p(24, 28),
            p(2, 28),
            p(2, 11),
            p(-10, 11),
        ];
        for _ in 0..2 {
            let board = PcbOrthogonalBoardOutline::new(vertices.clone(), policy).unwrap();
            for (a, b, width, rule, expected) in [
                (p(0, 0), p(12, 16), 2, r(4), CertifiedClear),
                (p(0, 0), p(12, 16), 2, rq(9, 2), ClearanceViolation),
                (p(0, 0), p(12, 16), 2, r(4) + hidden_positive(), Unknown),
                (p(-10, 0), p(24, 16), 0, r(0), CertifiedClear),
                (p(-10, 0), p(24, 16), 0, r(1), ClearanceViolation),
                (p(-3, 11), p(2, 17), 0, r(0), ClearanceViolation),
                (p(-3, 10), p(4, 17), 0, r(0), ClearanceViolation),
                (p(-2, 7), p(6, 15), 0, r(0), ClearanceViolation),
                (p(2, 11), p(6, 15), 0, r(0), CertifiedClear),
            ] {
                for (start, end) in [(a.clone(), b.clone()), (b, a)] {
                    let trace = trace(start, end, width, policy);
                    let report =
                        check_trace_orthogonal_board_clearance(&trace, &board, &rule, policy);
                    assert_eq!(report.status, expected, "{trace:?}, {rule:?}");
                    assert!(report.axis_gap.is_none() && report.centerline_intersection.is_none());
                }
            }
            vertices.reverse();
        }
    }
}

/// Pin the axial gap and diagonal projection costs for both shapes.
/// The four board edges each need four certified orientation signs.
#[cfg(feature = "dispatch-trace")]
#[test]
fn certified_spacing_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in POLICIES {
        let pad = PcbCircularPad::new(NetId(2), TraceLayer(1), p(2, 11), r(4), policy).unwrap();
        let board = PcbOrthogonalBoardOutline::new(
            vec![p(-10, -10), p(24, -10), p(24, 28), p(-10, 28)],
            policy,
        )
        .unwrap();
        for (end, pad_count, board_count) in [(p(12, 0), 7, 142), (p(12, 16), 5, 128)] {
            let trace = trace(p(0, 0), end, 2, policy);
            for disk in [true, false] {
                dispatch_trace::reset();
                let report = dispatch_trace::with_recording(|| {
                    if disk {
                        check_trace_pad_clearance(&trace, &pad, &r(2), policy)
                    } else {
                        check_trace_orthogonal_board_clearance(&trace, &board, &r(2), policy)
                    }
                });
                assert_eq!(report.status, CertifiedClear);
                let recorded = dispatch_trace::take_trace();
                assert_eq!(
                    recorded.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    if disk { pad_count } else { board_count }
                );
                assert_eq!(
                    recorded.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                    if disk { 0 } else { 16 }
                );
                assert_eq!(
                    recorded.path_count("hyperlimit", "approximate_real_sign", "decided"),
                    0
                );
            }
        }
    }
}
