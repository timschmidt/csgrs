//! Copper contact, board containment and drilled via policy.

use super::{Cases, p, pq, r, rq};
use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    CardinalRotation, ClearanceStatus, NetId, PcbBoardOutline, PcbCardinalRectPad,
    PcbCircularBoardOutline, PcbCircularPad, PcbConvexBoardOutline, PcbConvexPad,
    PcbObroundBoardOutline, PcbObroundPad, PcbOrientedRectPad, PcbOrthogonalBoardOutline,
    PcbOrthogonalPad, PcbRectPad, PcbRoundedRectPad, PcbTrace, PcbViaStack, SweptLineSegment,
    TraceLayer, ViaAnnularRingReport, ViaAspectRatioReport, ViaFabricationAcceptance,
    ViaFabricationPolicy, ViaLayerTransitionClass, certify_via_fabrication_policy,
    check_cardinal_rect_pad_board_clearance, check_circular_pad_board_clearance,
    check_circular_pad_circular_board_clearance, check_circular_pad_obround_board_clearance,
    check_convex_pad_board_clearance, check_obround_pad_board_clearance,
    check_oriented_rect_pad_board_clearance, check_orthogonal_pad_board_clearance,
    check_rect_pad_board_clearance, check_rounded_rect_pad_board_clearance,
    check_trace_board_clearance, check_trace_cardinal_rect_pad_clearance,
    check_trace_circular_board_clearance, check_trace_clearance,
    check_trace_convex_board_clearance, check_trace_convex_pad_clearance,
    check_trace_obround_board_clearance, check_trace_obround_pad_clearance,
    check_trace_oriented_rect_pad_clearance, check_trace_orthogonal_board_clearance,
    check_trace_orthogonal_pad_clearance, check_trace_pad_clearance,
    check_trace_rect_pad_clearance, check_trace_rounded_rect_pad_clearance,
    check_trace_via_clearance, check_trace_via_drill_clearance, check_via_drill_board_clearance,
};

/// Retain a plated drill with strict checks on the land and drill diameters.
macro_rules! strict_drilled_via {
    ($($argument:expr),+ $(,)?) => {
        PcbViaStack::with_drill(
            $($argument,)*
            hyperlimit::PredicatePolicy::STRICT,
        )
    };
}

/// Sweep the fixture segment by radius one on layer zero.
fn trace(net: u32, start: Point2, end: Point2) -> PcbTrace {
    strict_new!(PcbTrace;
        NetId(net),
        TraceLayer(0),
        strict_new!(SweptLineSegment; strict_segment!(start, end), r(2)).unwrap(),
    )
}

/// Check both shorted and clear copper under strict predicates. A report
/// can be valid even when the fabrication rules reject the via.
/// Circular and obround board checks use the same oblique trace.
/// Their status certifies fit without materializing a radial gap.
pub(super) fn register(c: &mut impl Cases) {
    let first = trace(1, p(0, 0), p(1000, 0));
    let second = trace(2, p(0, 6), p(1000, 6));
    c.case(
        "axis_aligned_trace_clearance_exact",
        || check_trace_clearance(&first, &second, &r(3), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );

    let crossing = trace(2, p(500, -100), p(500, 100));
    c.case(
        "trace_no_short_exact_segment_predicate",
        || check_trace_clearance(&first, &crossing, &r(1), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::NoShortViolation),
    );

    let pad = strict_new!(PcbCircularPad; NetId(2), TraceLayer(0), p(500, 6), r(2)).unwrap();
    c.case(
        "trace_pad_clearance_exact",
        || check_trace_pad_clearance(&first, &pad, &r(3), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );

    let via =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(0), TraceLayer(2), p(500, 6), r(2)).unwrap();
    c.case(
        "trace_via_clearance_exact",
        || check_trace_via_clearance(&first, &via, &r(3), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
    c.fallible(
        "via_layer_transition_classification",
        || via.classify_layer_transition(4),
        |report| assert_eq!(report.class, ViaLayerTransitionClass::BlindVia),
    );

    let overlapping_via =
        strict_new!(PcbViaStack; NetId(3), TraceLayer(1), TraceLayer(3), p(520, 6), r(2)).unwrap();
    c.case(
        "via_layer_span_relation",
        || via.classify_layer_span_with(&overlapping_via),
        |report| assert_eq!(report.shared_layers, 2),
    );

    let drilled_via = strict_drilled_via!(
        NetId(2),
        TraceLayer(0),
        TraceLayer(2),
        p(500, 6),
        r(10),
        r(2),
    )
    .unwrap();
    c.case(
        "trace_via_drill_clearance_exact",
        || check_trace_via_drill_clearance(&first, &drilled_via, &r(3), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
    c.case(
        "via_drill_policy_classification",
        || drilled_via.classify_drill_policy(&r(3), PredicatePolicy::STRICT),
        |report| assert_eq!(report.annular_ring, Some(ViaAnnularRingReport::Certified)),
    );

    let via_fabrication_policy = ViaFabricationPolicy::through_only(4, r(24), r(3), r(6));
    // Layers 0..=2 on four layers give a blind via. Thickness 24
    // also exceeds the permitted six drill diameters.
    c.fallible(
        "via_fabrication_policy_rejected_blind_via",
        || {
            certify_via_fabrication_policy(
                &drilled_via,
                &via_fabrication_policy,
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(
                report.transition_policy.transition.class,
                ViaLayerTransitionClass::BlindVia
            );
            assert!(!report.transition_policy.allowed);
            assert_eq!(report.aspect_ratio, ViaAspectRatioReport::Violation);
            assert_eq!(report.acceptance, ViaFabricationAcceptance::Rejected)
        },
    );
    // The same plated drill spans all three layers here. The
    // thickness meets the aspect ratio limit exactly.
    let through_policy = ViaFabricationPolicy::through_only(3, r(12), r(3), r(6));
    c.fallible(
        "via_fabrication_policy_accepted_through_via",
        || certify_via_fabrication_policy(&drilled_via, &through_policy, PredicatePolicy::STRICT),
        |report| {
            assert_eq!(
                report.transition_policy.transition.class,
                ViaLayerTransitionClass::ThroughVia
            );
            assert_eq!(report.aspect_ratio, ViaAspectRatioReport::Certified);
            assert_eq!(report.acceptance, ViaFabricationAcceptance::Accepted)
        },
    );

    let rect = strict_new!(PcbRectPad; NetId(2), TraceLayer(0), p(500, 6), r(10), r(2)).unwrap();
    c.case(
        "trace_rect_pad_clearance_exact",
        || check_trace_rect_pad_clearance(&first, &rect, &r(3), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );

    let cardinal_rect = strict_new!(PcbCardinalRectPad;
        NetId(2),
        TraceLayer(0),
        p(500, 6),
        r(10),
        r(2),
        CardinalRotation::Deg90,
    )
    .unwrap();
    c.case(
        "trace_cardinal_rect_pad_clearance_exact",
        || {
            check_trace_cardinal_rect_pad_clearance(
                &first,
                &cardinal_rect,
                &r(3),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::NoShortViolation),
    );

    let rounded_rect =
        strict_new!(PcbRoundedRectPad; NetId(2), TraceLayer(0), p(500, 8), r(10), r(4), r(2))
            .unwrap();
    c.case(
        "trace_rounded_rect_pad_clearance_exact",
        || {
            check_trace_rounded_rect_pad_clearance(
                &first,
                &rounded_rect,
                &r(3),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );

    let oriented_rect = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(500, 6),
        r(10),
        r(4),
        Point2::new(rq(3, 5), rq(4, 5)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let oriented_trace = strict_new!(PcbTrace;
        NetId(1),
        TraceLayer(0),
        strict_new!(SweptLineSegment;
            strict_segment!(pq(2442, 5, 11, 5), pq(2502, 5, 91, 5)),
            r(2),
        )
        .unwrap(),
    );
    c.case(
        "trace_oriented_rect_pad_clearance_exact",
        || {
            check_trace_oriented_rect_pad_clearance(
                &oriented_trace,
                &oriented_rect,
                &r(3),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );

    let obround_pad = strict_new!(PcbObroundPad;
        NetId(2),
        TraceLayer(0),
        strict_segment!(p(480, 0), p(520, 30)),
        r(8),
    )
    .unwrap();
    c.case(
        "trace_obround_pad_clearance_exact",
        || {
            check_trace_obround_pad_clearance(
                &oriented_trace,
                &obround_pad,
                &r(3),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::NoShortViolation),
    );

    let convex_pad = strict_new!(PcbConvexPad;
        NetId(2),
        TraceLayer(0),
        vec![p(500, 12), p(516, 0), p(500, -12), p(484, 0)],
    )
    .unwrap();
    c.case(
        "trace_convex_pad_clearance_exact",
        || {
            check_trace_convex_pad_clearance(
                &oriented_trace,
                &convex_pad,
                &r(3),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::NoShortViolation),
    );

    let orthogonal_pad = strict_new!(PcbOrthogonalPad;
        NetId(2),
        TraceLayer(0),
        vec![
            p(480, -20),
            p(520, -20),
            p(520, 0),
            p(500, 0),
            p(500, 20),
            p(480, 20),
        ],
    )
    .unwrap();
    c.case(
        "trace_orthogonal_pad_clearance_exact",
        || {
            check_trace_orthogonal_pad_clearance(
                &oriented_trace,
                &orthogonal_pad,
                &r(3),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::NoShortViolation),
    );

    let board = strict_new!(PcbBoardOutline; p(-100, -100), p(1100, 100)).unwrap();
    c.case(
        "trace_board_edge_clearance_exact",
        || check_trace_board_clearance(&first, &board, &r(25), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );

    let convex_board = strict_new!(PcbConvexBoardOutline; vec![
        p(-100, -100),
        p(1100, -100),
        p(1200, 100),
        p(-100, 100),
    ])
    .unwrap();
    c.case(
        "trace_convex_board_edge_clearance_exact",
        || {
            check_trace_convex_board_clearance(
                &first,
                &convex_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );

    let orthogonal_board = strict_new!(PcbOrthogonalBoardOutline; vec![
        p(-100, -100),
        p(1100, -100),
        p(1100, 100),
        p(700, 100),
        p(700, 40),
        p(300, 40),
        p(300, 100),
        p(-100, 100),
    ])
    .unwrap();
    c.case(
        "trace_orthogonal_board_edge_clearance_exact",
        || {
            check_trace_orthogonal_board_clearance(
                &first,
                &orthogonal_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );

    let circular_board = strict_new!(PcbCircularBoardOutline; p(500, 0), r(600)).unwrap();
    c.case(
        "trace_circular_board_edge_clearance_exact",
        || {
            check_trace_circular_board_clearance(
                &oriented_trace,
                &circular_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.status, ClearanceStatus::CertifiedClear);
            assert!(report.axis_gap.is_none());
            assert!(report.centerline_intersection.is_none());
        },
    );
    c.case(
        "via_drill_board_edge_clearance_exact",
        || check_via_drill_board_clearance(&drilled_via, &board, &r(25), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
    c.case(
        "circular_pad_board_edge_clearance_exact",
        || check_circular_pad_board_clearance(&pad, &board, &r(25), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
    c.case(
        "circular_pad_circular_board_edge_clearance_exact",
        || {
            check_circular_pad_circular_board_clearance(
                &pad,
                &circular_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.status, ClearanceStatus::CertifiedClear);
            assert!(report.copper_gap.is_none());
        },
    );

    let obround_board =
        strict_new!(PcbObroundBoardOutline; strict_segment!(p(0, 0), p(1000, 0)), r(600)).unwrap();
    c.case(
        "trace_obround_board_edge_clearance_exact",
        || {
            check_trace_obround_board_clearance(
                &oriented_trace,
                &obround_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.status, ClearanceStatus::CertifiedClear);
            assert!(report.axis_gap.is_none());
            assert!(report.centerline_intersection.is_none());
        },
    );
    c.case(
        "circular_pad_obround_board_edge_clearance_exact",
        || {
            check_circular_pad_obround_board_clearance(
                &pad,
                &obround_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.status, ClearanceStatus::CertifiedClear);
            assert!(report.copper_gap.is_none());
        },
    );
    c.case(
        "rect_pad_board_edge_clearance_exact",
        || check_rect_pad_board_clearance(&rect, &board, &r(25), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
    c.case(
        "cardinal_rect_pad_board_edge_clearance_exact",
        || {
            check_cardinal_rect_pad_board_clearance(
                &cardinal_rect,
                &board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
    c.case(
        "rounded_rect_pad_board_edge_clearance_exact",
        || {
            check_rounded_rect_pad_board_clearance(
                &rounded_rect,
                &board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
    c.case(
        "oriented_rect_pad_board_edge_clearance_exact",
        || {
            check_oriented_rect_pad_board_clearance(
                &oriented_rect,
                &board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
    c.case(
        "obround_pad_board_edge_clearance_exact",
        || check_obround_pad_board_clearance(&obround_pad, &board, &r(25), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
    c.case(
        "convex_pad_board_edge_clearance_exact",
        || check_convex_pad_board_clearance(&convex_pad, &board, &r(25), PredicatePolicy::STRICT),
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
    c.case(
        "orthogonal_pad_board_edge_clearance_exact",
        || {
            check_orthogonal_pad_board_clearance(
                &orthogonal_pad,
                &board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert_eq!(report.status, ClearanceStatus::CertifiedClear),
    );
}
