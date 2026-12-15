//! Check exact rotated footprints and their axis-aligned specialization.

use super::pad_inputs::{board_status, check_participation, spacing, trace, trace_layer};
use super::routing_inputs::{p, r, rq, signed};

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    NetId, PcbBoardOutline, PcbOrientedRectPad, PcbRectPad, TraceLayer,
    check_oriented_rect_pad_board_clearance, check_rect_pad_board_clearance,
    check_trace_oriented_rect_pad_clearance, check_trace_rect_pad_clearance,
};

/// Choose a cardinal vector or a normalized Pythagorean pair.
fn unit_axis(selector: u8) -> Point2 {
    match selector % 8 {
        0 => Point2::new(r(1), r(0)),
        1 => Point2::new(r(0), r(1)),
        2 => Point2::new(r(-1), r(0)),
        3 => Point2::new(r(0), r(-1)),
        4 => Point2::new(rq(3, 5), rq(4, 5)),
        5 => Point2::new(rq(-3, 5), rq(4, 5)),
        6 => Point2::new(rq(5, 13), rq(12, 13)),
        _ => Point2::new(rq(8, 17), rq(-15, 17)),
    }
}

/// Decode the first 18 bytes, ignoring shorter inputs. Check layer and
/// net exemptions, strict clearance decisions and square board margins.
/// Use eight rational unit vectors. Check the unrotated case against
/// an ordinary rectangle and the gap to a finite horizontal segment.
pub(super) fn check(data: &[u8]) {
    if data.len() < 18 {
        return;
    }

    let width = i64::from(data[0] % 48);
    let height = i64::from(data[1] % 48);
    let center = p(signed(data[2]), signed(data[3]));
    let local_x = unit_axis(data[4]);
    let pad = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(u16::from(data[5] % 8)),
        center.clone(),
        r(width),
        r(height),
        local_x,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(pad.facts().local_x_length_squared, r(1));

    let layer = trace_layer(pad.layer(), data[6]);
    let net = data[7] % 4;
    let trace_width = i64::from(data[12] % 24);
    let probe = trace(
        net,
        layer,
        p(signed(data[8]), signed(data[9])),
        p(signed(data[10]), signed(data[11])),
        trace_width,
    );
    let required = i64::from(data[13] % 24);
    let clearance = r(required);
    let trace_report =
        check_trace_oriented_rect_pad_clearance(&probe, &pad, &clearance, PredicatePolicy::STRICT);
    check_participation(&trace_report.status, data[6], net);

    let board = PcbBoardOutline::new(p(-200, -200), p(200, 200), PredicatePolicy::STRICT).unwrap();
    let board_report =
        check_oriented_rect_pad_board_clearance(&pad, &board, &clearance, PredicatePolicy::STRICT);
    // Every corner lies within 34 units of its center (47√2/2 < 34).
    // Including the largest rule, 128 + 34 + 23 < 200.
    assert_eq!(
        board_report.status,
        hyperpath::ClearanceStatus::CertifiedClear
    );

    let axis_pad = PcbOrientedRectPad::new(
        NetId(3),
        TraceLayer(0),
        center.clone(),
        r(width),
        r(height),
        Point2::new(r(1), r(0)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let rect = PcbRectPad::new(
        NetId(3),
        TraceLayer(0),
        center,
        r(width),
        r(height),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let x0 = signed(data[15]);
    let x1 = signed(data[17]);
    let y = signed(data[16]);
    let axis_trace = trace(data[14] % 3, TraceLayer(0), p(x0, y), p(x1, y), 2);
    let x = signed(data[2]);
    let dx = (x0.min(x1) - x).max(x - x0.max(x1));
    let dy = (y - signed(data[3])).abs();
    let expected = spacing(
        (2 * dx - width).max(0),
        (2 * dy - height).max(0),
        2,
        required,
    );
    assert_eq!(
        check_trace_oriented_rect_pad_clearance(
            &axis_trace,
            &axis_pad,
            &clearance,
            PredicatePolicy::STRICT,
        )
        .status,
        expected
    );
    assert_eq!(
        check_trace_rect_pad_clearance(&axis_trace, &rect, &clearance, PredicatePolicy::STRICT)
            .status,
        expected
    );
    let fits = 2 * (x.abs() + required) + width <= 400
        && 2 * (signed(data[3]).abs() + required) + height <= 400;
    assert_eq!(
        check_oriented_rect_pad_board_clearance(
            &axis_pad,
            &board,
            &clearance,
            PredicatePolicy::STRICT,
        )
        .status,
        board_status(fits)
    );
    assert_eq!(
        check_rect_pad_board_clearance(&rect, &board, &clearance, PredicatePolicy::STRICT).status,
        board_status(fits)
    );
}
