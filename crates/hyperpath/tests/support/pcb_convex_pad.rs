//! Check diamond containment and compare two representations of a rectangle.

use super::pad_inputs::{board_status, check_participation, spacing, trace, trace_layer};
use super::routing_inputs::{p, positive, r, signed};

use hyperlimit::PredicatePolicy;
use hyperpath::{
    BoardContourError, NetId, PcbBoardOutline, PcbConvexPad, PcbRectPad, TraceLayer,
    check_convex_pad_board_clearance, check_trace_convex_pad_clearance,
    check_trace_rect_pad_clearance,
};

/// Decode the first 18 bytes, ignoring shorter inputs. Check layer and
/// net exemptions, strict clearance decisions and square board margins.
/// Reject a two-vertex polygon. For the rectangle, the horizontal
/// trace covers the full x extent so only its vertical gap matters.
pub(super) fn check(data: &[u8]) {
    if data.len() < 18 {
        return;
    }

    let center_x = signed(data[0]);
    let center_y = signed(data[1]);
    let radius = positive(data[2], 48);
    let diamond = PcbConvexPad::new(
        NetId(2),
        TraceLayer(u16::from(data[3] % 8)),
        vec![
            p(center_x, center_y + radius),
            p(center_x + radius, center_y),
            p(center_x, center_y - radius),
            p(center_x - radius, center_y),
        ],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        PcbConvexPad::new(
            NetId(2),
            TraceLayer(0),
            vec![p(0, 0), p(1, 0)],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        BoardContourError::TooFewVertices
    );

    let layer = trace_layer(diamond.layer(), data[4]);
    let net = data[5] % 4;
    let trace_width = i64::from(data[10] % 48);
    let probe = trace(
        net,
        layer,
        p(signed(data[6]), signed(data[7])),
        p(signed(data[8]), signed(data[9])),
        trace_width,
    );
    let required = i64::from(data[11] % 48);
    let clearance = r(required);
    let trace_report =
        check_trace_convex_pad_clearance(&probe, &diamond, &clearance, PredicatePolicy::STRICT);
    check_participation(&trace_report.status, data[4], net);

    let board = PcbBoardOutline::new(p(-180, -180), p(180, 180), PredicatePolicy::STRICT).unwrap();
    let board_report =
        check_convex_pad_board_clearance(&diamond, &board, &clearance, PredicatePolicy::STRICT);
    assert_eq!(
        board_report.status,
        board_status(center_x.abs().max(center_y.abs()) + radius + required <= 180)
    );

    let half_w = positive(data[12], 32);
    let half_h = positive(data[13], 32);
    let rect_center = p(signed(data[14]), signed(data[15]));
    let convex_rect = PcbConvexPad::new(
        NetId(3),
        TraceLayer(0),
        vec![
            p(signed(data[14]) - half_w, signed(data[15]) - half_h),
            p(signed(data[14]) + half_w, signed(data[15]) - half_h),
            p(signed(data[14]) + half_w, signed(data[15]) + half_h),
            p(signed(data[14]) - half_w, signed(data[15]) + half_h),
        ],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let rect = PcbRectPad::new(
        NetId(3),
        TraceLayer(0),
        rect_center,
        r(half_w * 2),
        r(half_h * 2),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let y = signed(data[17]);
    let axis_trace = trace(data[16] % 3, TraceLayer(0), p(-160, y), p(160, y), 2);
    let expected = spacing(
        0,
        2 * ((signed(data[15]) - y).abs() - half_h).max(0),
        2,
        required,
    );
    assert_eq!(
        check_trace_convex_pad_clearance(
            &axis_trace,
            &convex_rect,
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
}
