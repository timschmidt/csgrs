//! Check notched-pad clearance and compare exact rectangle placements on odd and even grids.

use super::routing_inputs::{p, positive, r, rq};
use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    BoardContourError, ClearanceStatus, LinePathSegment, NetId, PcbBoardOutline, PcbOrthogonalPad,
    PcbRectPad, PcbTrace, SweptLineSegment, TraceLayer, check_orthogonal_pad_board_clearance,
    check_trace_orthogonal_pad_clearance, check_trace_rect_pad_clearance,
};

/// Interpret one signed grid coordinate or endpoint ordinate.
fn signed(byte: u8) -> i64 {
    i64::from(byte as i8)
}

/// Use sixteen bytes to select an integer L-shaped pad, trace, layer,
/// net and spacing. Short inputs are ignored. Check strict decisions and
/// reject a diagonal polygon edge. Compare a second rectangular loop to
/// a centered pad with identical bounds and an independent integer gap.
/// Both test pads lie inside the board and may touch the swept trace.
pub fn check(data: &[u8]) {
    if data.len() < 16 {
        return;
    }

    let layer = TraceLayer(u16::from(data[0] % 8));
    let x = signed(data[1]);
    let y = signed(data[2]);
    let width = i64::from(data[3] % 32) + 4;
    let height = i64::from(data[4] % 32) + 4;
    let notch_w = positive(data[5], width - 1);
    let notch_h = positive(data[6], height - 1);
    let pad = PcbOrthogonalPad::new(
        NetId(2),
        layer,
        vec![
            p(x, y),
            p(x + width, y),
            p(x + width, y + notch_h),
            p(x + notch_w, y + notch_h),
            p(x + notch_w, y + height),
            p(x, y + height),
        ],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(pad.facts().exact.all_exact_rational);
    assert_eq!(
        PcbOrthogonalPad::new(
            NetId(2),
            TraceLayer(0),
            vec![p(0, 0), p(4, 2), p(4, 4), p(0, 4)],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        BoardContourError::NonOrthogonal
    );

    let trace = PcbTrace::new(
        NetId(u32::from(data[7] % 4)),
        if data[8] & 1 == 0 {
            layer
        } else {
            TraceLayer(9)
        },
        SweptLineSegment::new(
            LinePathSegment::new(
                p(signed(data[9]), signed(data[10])),
                p(signed(data[11]), signed(data[12])),
                PredicatePolicy::STRICT,
            )
            .expect("strict fuzz segment"),
            r(i64::from(data[13] % 16)),
            PredicatePolicy::STRICT,
        )
        .unwrap(),
        PredicatePolicy::STRICT,
    );
    let clearance = r(i64::from(data[14] % 16));
    let report =
        check_trace_orthogonal_pad_clearance(&trace, &pad, &clearance, PredicatePolicy::STRICT);
    assert_ne!(report.status, ClearanceStatus::Unknown);

    let board = PcbBoardOutline::new(p(-200, -200), p(200, 200), PredicatePolicy::STRICT).unwrap();
    let board_report =
        check_orthogonal_pad_board_clearance(&pad, &board, &clearance, PredicatePolicy::STRICT);
    // Even the nearest board edge is at least 200 − (127 + 35)
    // units away, which exceeds every rule value (0–15).
    assert_eq!(board_report.status, ClearanceStatus::CertifiedClear);

    let rect_pad = PcbOrthogonalPad::new(
        NetId(3),
        TraceLayer(0),
        vec![p(0, 0), p(width, 0), p(width, height), p(0, height)],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let rect = PcbRectPad::new(
        NetId(3),
        TraceLayer(0),
        Point2::new(rq(width, 2), rq(height, 2)),
        r(width),
        r(height),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let axis_trace = PcbTrace::new(
        NetId(u32::from(data[15] % 3)),
        TraceLayer(0),
        SweptLineSegment::new(
            LinePathSegment::new(
                p(-64, signed(data[10])),
                p(64, signed(data[10])),
                PredicatePolicy::STRICT,
            )
            .expect("strict fuzz segment"),
            r(2),
            PredicatePolicy::STRICT,
        )
        .unwrap(),
        PredicatePolicy::STRICT,
    );
    // The horizontal trace spans the full footprint and has radius one.
    let y = signed(data[10]);
    let gap = 0.max(-y).max(y - height);
    let expected = if gap <= 1 {
        ClearanceStatus::NoShortViolation
    } else if gap - 1 < i64::from(data[14] % 16) {
        ClearanceStatus::ClearanceViolation
    } else {
        ClearanceStatus::CertifiedClear
    };
    assert_eq!(
        check_trace_orthogonal_pad_clearance(
            &axis_trace,
            &rect_pad,
            &clearance,
            PredicatePolicy::STRICT,
        )
        .status,
        expected,
    );
    assert_eq!(
        check_trace_rect_pad_clearance(&axis_trace, &rect, &clearance, PredicatePolicy::STRICT)
            .status,
        expected,
    );
}
