//! Check signed drill and copper margins against a rectangular board.

use super::*;

/// Compare the drill radius against the center's signed edge gap. A missing drill leaves
/// the gap absent and sets the missing-data flag.
#[test]
fn pcb_via_drill_board_clearance_certifies_edge_gap_and_missing_drill() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let centered =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(2), p(10, 5), r(8), r(2)).unwrap();
    let near_edge =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(2), p(2, 5), r(8), r(2)).unwrap();
    let no_drill =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(2), p(10, 5), r(8)).unwrap();

    assert_eq!(
        check_via_drill_board_clearance(&centered, &board, &r(3), PredicatePolicy::STRICT),
        DrillBoardClearanceReport {
            status: ClearanceStatus::CertifiedClear,
            axis_gap: Some(r(5)),
            missing_drill: false,
        }
    );
    assert_eq!(
        check_via_drill_board_clearance(&near_edge, &board, &r(2), PredicatePolicy::STRICT),
        DrillBoardClearanceReport {
            status: ClearanceStatus::ClearanceViolation,
            axis_gap: Some(r(2)),
            missing_drill: false,
        }
    );
    assert_eq!(
        check_via_drill_board_clearance(&no_drill, &board, &r(1), PredicatePolicy::STRICT),
        DrillBoardClearanceReport {
            status: ClearanceStatus::Unknown,
            axis_gap: None,
            missing_drill: true,
        }
    );
}

/// An exterior drill center reports a negative gap and a violation while retaining
/// evidence that the drill exists.
#[test]
fn pcb_via_drill_board_clearance_reports_outside_board() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let outside =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(2), p(-1, 5), r(8), r(2)).unwrap();

    let report = check_via_drill_board_clearance(&outside, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(report.axis_gap, Some(r(-1)));
    assert!(!report.missing_drill);
}

/// Subtract the pad radius from the center gap to distinguish a three-unit fit, a
/// one-unit shortfall against two and overhanging copper.
#[test]
fn pcb_circular_pad_board_clearance_certifies_edge_gap() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let centered = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(10, 5), r(4)).unwrap();
    let near_edge = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(3, 5), r(4)).unwrap();
    let outside = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(1, 5), r(4)).unwrap();

    let clear =
        check_circular_pad_board_clearance(&centered, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(3)));

    let violation =
        check_circular_pad_board_clearance(&near_edge, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(1)));

    let outside_report =
        check_circular_pad_board_clearance(&outside, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(outside_report.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(outside_report.copper_gap, Some(r(-1)));
}

/// Use both half-extents. The centered rectangle has gap four and the translated one has
/// gap one.
#[test]
fn pcb_rect_pad_board_clearance_uses_copper_edges() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let centered = strict_new!(PcbRectPad; NetId(1), TraceLayer(0), p(10, 5), r(4), r(2)).unwrap();
    let near_edge = strict_new!(PcbRectPad; NetId(1), TraceLayer(0), p(3, 5), r(4), r(2)).unwrap();

    let clear = check_rect_pad_board_clearance(&centered, &board, &r(4), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(4)));

    let violation =
        check_rect_pad_board_clearance(&near_edge, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(1)));
}

/// Rounding the corners preserves the outer extrema. Check the four-unit and one-unit
/// gaps on a rectangular board.
#[test]
fn pcb_rounded_rect_pad_board_clearance_uses_outer_copper_bounds() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let centered =
        strict_new!(PcbRoundedRectPad; NetId(1), TraceLayer(0), p(10, 5), r(4), r(2), r(1))
            .unwrap();
    let near_edge =
        strict_new!(PcbRoundedRectPad; NetId(1), TraceLayer(0), p(3, 5), r(4), r(2), r(1)).unwrap();

    let clear =
        check_rounded_rect_pad_board_clearance(&centered, &board, &r(4), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(4)));

    let violation =
        check_rounded_rect_pad_board_clearance(&near_edge, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(1)));
}

/// The end caps extend two units beyond the spine, leaving a two-unit minimum gap at the
/// vertical edges.
#[test]
fn pcb_obround_pad_board_clearance_uses_spine_extrema_plus_radius() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let pad = strict_new!(PcbObroundPad;
        NetId(1),
        TraceLayer(0),
        strict_segment!(p(4, 5), p(16, 5)),
        r(4),
    )
    .unwrap();

    let clear = check_obround_pad_board_clearance(&pad, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(2)));

    let violation = check_obround_pad_board_clearance(&pad, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(2)));
}

/// All four extreme vertices of a centered diamond lie five units from their nearest
/// board edges.
#[test]
fn pcb_convex_pad_board_clearance_uses_vertex_extrema() {
    let board = strict_new!(PcbBoardOutline; p(-10, -10), p(10, 10)).unwrap();
    let pad = strict_new!(PcbConvexPad;
        NetId(1),
        TraceLayer(0),
        vec![p(0, 5), p(5, 0), p(0, -5), p(-5, 0)],
    )
    .unwrap();

    let clear = check_convex_pad_board_clearance(&pad, &board, &r(5), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(5)));

    let violation = check_convex_pad_board_clearance(&pad, &board, &r(6), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(5)));
}

/// The lower and left extremes of the concave pad determine a one-unit gap to the board.
#[test]
fn pcb_orthogonal_pad_board_clearance_uses_vertex_extrema() {
    let board = strict_new!(PcbBoardOutline; p(-1, -1), p(10, 10)).unwrap();
    let pad = strict_new!(PcbOrthogonalPad;
        NetId(1),
        TraceLayer(0),
        vec![p(0, 0), p(6, 0), p(6, 2), p(2, 2), p(2, 6), p(0, 6)],
    )
    .unwrap();

    let clear = check_orthogonal_pad_board_clearance(&pad, &board, &r(1), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(1)));

    let violation =
        check_orthogonal_pad_board_clearance(&pad, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(1)));
}

/// The horizontal pad fits with two units to spare. A quarter turn puts its lower edge
/// outside the board.
#[test]
fn pcb_cardinal_rect_pad_board_clearance_uses_rotated_extents() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let horizontal = strict_new!(PcbCardinalRectPad;
        NetId(1),
        TraceLayer(0),
        p(10, 3),
        r(8),
        r(2),
        CardinalRotation::Deg0,
    )
    .unwrap();
    let vertical = strict_new!(PcbCardinalRectPad;
        NetId(1),
        TraceLayer(0),
        p(10, 3),
        r(8),
        r(2),
        CardinalRotation::Deg90,
    )
    .unwrap();

    let clear = check_cardinal_rect_pad_board_clearance(
        &horizontal,
        &board,
        &r(2),
        PredicatePolicy::STRICT,
    );
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(2)));
    let outside =
        check_cardinal_rect_pad_board_clearance(&vertical, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(outside.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(outside.copper_gap, Some(r(-1)));
}

/// The rotated height reaches 26/5 above the center. Check the exact remaining gap 24/5
/// on both sides of the acceptance threshold.
#[test]
fn pcb_oriented_rect_pad_board_clearance_uses_rotated_corner_extrema() {
    let board = strict_new!(PcbBoardOutline; p(-10, -10), p(10, 10)).unwrap();
    let pad = PcbOrientedRectPad::new(
        NetId(1),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        Point2::new(rq(3, 5), rq(4, 5)),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    let clear =
        check_oriented_rect_pad_board_clearance(&pad, &board, &r(4), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(rq(24, 5)));

    let violation =
        check_oriented_rect_pad_board_clearance(&pad, &board, &r(5), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(rq(24, 5)));
}

/// A center at (1, −2) fails the left edge before the lower one.
/// The drill witness measures from its center. The pad witness measures
/// from the copper edge. Neither failure promises the minimum margin.
#[test]
fn drill_and_pad_reports_retain_the_first_failing_margin_in_their_own_units() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let board = PcbBoardOutline::new(p(0, 0), p(20, 10), policy).unwrap();
        let via = PcbViaStack::with_drill(
            NetId(1),
            TraceLayer(0),
            TraceLayer(1),
            p(1, -2),
            r(8),
            r(4),
            policy,
        )
        .unwrap();
        let disk = PcbCircularPad::new(NetId(1), TraceLayer(0), p(1, -2), r(4), policy).unwrap();
        let drill = check_via_drill_board_clearance(&via, &board, &r(0), policy);
        assert_eq!(drill.status, ClearanceStatus::ClearanceViolation);
        assert_eq!(drill.axis_gap, Some(r(1)));
        assert!(!drill.missing_drill);
        let copper = check_circular_pad_board_clearance(&disk, &board, &r(0), policy);
        assert_eq!(copper.status, ClearanceStatus::ClearanceViolation);
        assert_eq!(copper.copper_gap, Some(r(-1)));
    }
}
