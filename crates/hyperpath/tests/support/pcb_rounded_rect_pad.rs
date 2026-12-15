//! Check rounded footprints, sharp corners and exact disk limits.

use super::pad_inputs::{board_status, check_participation, spacing, trace, trace_layer};
use super::routing_inputs::{p, r, rq, signed};

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    ClearanceStatus, NetId, PcbBoardOutline, PcbCircularPad, PcbRectPad, PcbRoundedRectPad,
    TraceLayer, check_rect_pad_board_clearance, check_rounded_rect_pad_board_clearance,
    check_trace_pad_clearance, check_trace_rect_pad_clearance,
    check_trace_rounded_rect_pad_clearance,
};

/// Decode the first 18 bytes, ignoring shorter inputs. Check layer and
/// net exemptions, strict clearance decisions and square board margins.
/// Use horizontal or vertical sweeps. Test zero radius against a sharp
/// rectangle and half the side length against a disk, including odd sides.
pub(super) fn check(data: &[u8]) {
    if data.len() < 18 {
        return;
    }

    let width = i64::from(data[0] % 64);
    let height = i64::from(data[1] % 64);
    let max_radius = width.min(height) / 2;
    let radius = i64::from(data[2]) % (max_radius + 1);
    let pad_center = p(signed(data[3]), signed(data[4]));
    let pad = PcbRoundedRectPad::new(
        NetId(2),
        TraceLayer(u16::from(data[5] % 8)),
        pad_center.clone(),
        r(width),
        r(height),
        r(radius),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    let layer = trace_layer(pad.layer(), data[6]);
    let net = data[7] % 4;
    let (x0, y0) = (signed(data[8]), signed(data[9]));
    let (x1, y1) = if data[6] & 2 == 0 {
        (signed(data[10]), y0)
    } else {
        (x0, signed(data[11]))
    };
    let trace_width = i64::from(data[12] % 32);
    let probe = trace(net, layer, p(x0, y0), p(x1, y1), trace_width);
    let required = i64::from(data[13] % 32);
    let clearance = r(required);
    let rounded_report =
        check_trace_rounded_rect_pad_clearance(&probe, &pad, &clearance, PredicatePolicy::STRICT);
    check_participation(&rounded_report.status, data[6], net);

    let board = PcbBoardOutline::new(p(-160, -160), p(160, 160), PredicatePolicy::STRICT).unwrap();
    let board_report =
        check_rounded_rect_pad_board_clearance(&pad, &board, &clearance, PredicatePolicy::STRICT);
    let fits = 2 * (signed(data[3]).abs() + required) + width <= 320
        && 2 * (signed(data[4]).abs() + required) + height <= 320;
    assert_eq!(board_report.status, board_status(fits));

    let zero_radius = PcbRoundedRectPad::new(
        NetId(2),
        pad.layer(),
        pad_center.clone(),
        r(width),
        r(height),
        r(0),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let rect = PcbRectPad::new(
        NetId(2),
        pad.layer(),
        pad_center.clone(),
        r(width),
        r(height),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let rounded_zero_report = check_trace_rounded_rect_pad_clearance(
        &probe,
        &zero_radius,
        &clearance,
        PredicatePolicy::STRICT,
    );
    let rect_report =
        check_trace_rect_pad_clearance(&probe, &rect, &clearance, PredicatePolicy::STRICT);
    assert_eq!(rounded_zero_report.status, rect_report.status);
    if data[6] & 1 == 0 && net != 2 {
        let x = signed(data[3]);
        let y = signed(data[4]);
        let dx = (x0.min(x1) - x).max(x - x0.max(x1));
        let dy = (y0.min(y1) - y).max(y - y0.max(y1));
        for (report, inset) in [(rounded_report, radius), (rounded_zero_report, 0)] {
            let gap_x = (2 * dx - width + 2 * inset).max(0);
            let gap_y = (2 * dy - height + 2 * inset).max(0);
            assert_eq!(
                report.status,
                spacing(gap_x, gap_y, trace_width + 2 * inset, required)
            );
        }
    }
    assert_eq!(
        check_rounded_rect_pad_board_clearance(
            &zero_radius,
            &board,
            &clearance,
            PredicatePolicy::STRICT
        )
        .status,
        check_rect_pad_board_clearance(&rect, &board, &clearance, PredicatePolicy::STRICT).status,
    );

    let diameter = i64::from(data[14] % 64);
    let circle_center = p(signed(data[15]), signed(data[16]));
    let circular = PcbCircularPad::new(
        NetId(3),
        TraceLayer(0),
        circle_center.clone(),
        r(diameter),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let rounded_circle = PcbRoundedRectPad::new(
        NetId(3),
        TraceLayer(0),
        circle_center,
        r(diameter),
        r(diameter),
        rq(diameter, 2),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(rounded_circle.corner_radius(), &rq(diameter, 2));
    // A full horizontal sweep misses the corner shape. Move 1/10
    // right from the (3/5, 4/5) radial direction on the circle.
    // At diameter five this gives (8/5, 2) relative to the center.
    let point = Point2::new(
        r(signed(data[15])) + rq(3 * diameter + 1, 10),
        r(signed(data[16])) + rq(4 * diameter, 10),
    );
    let corner = trace(1, TraceLayer(0), point.clone(), point, 0);
    assert_eq!(
        check_trace_rounded_rect_pad_clearance(
            &corner,
            &rounded_circle,
            &r(0),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_pad_clearance(&corner, &circular, &r(0), PredicatePolicy::STRICT).status,
        ClearanceStatus::CertifiedClear
    );

    let circle_trace = trace(data[17] % 3, TraceLayer(0), p(-200, 0), p(200, 0), 2);
    let expected = spacing(0, 2 * signed(data[16]).abs(), diameter + 2, required);
    assert_eq!(
        check_trace_rounded_rect_pad_clearance(
            &circle_trace,
            &rounded_circle,
            &clearance,
            PredicatePolicy::STRICT,
        )
        .status,
        expected
    );
    assert_eq!(
        check_trace_pad_clearance(
            &circle_trace,
            &circular,
            &clearance,
            PredicatePolicy::STRICT
        )
        .status,
        expected
    );
}
