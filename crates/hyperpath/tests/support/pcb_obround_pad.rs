//! Check capsule containment and the circular limit of a point spine.

use super::pad_inputs::{board_status, check_participation, spacing, trace, trace_layer};
use super::routing_inputs::{p, r, signed};

use hyperlimit::PredicatePolicy;
use hyperpath::{
    LinePathSegment, NetId, PcbBoardOutline, PcbCircularPad, PcbObroundPad, TraceLayer,
    check_obround_pad_board_clearance, check_trace_obround_pad_clearance,
    check_trace_pad_clearance,
};

/// Decode the first 18 bytes, ignoring shorter inputs. Check layer and
/// net exemptions, strict clearance decisions and square board margins.
/// Reject a negative diameter. For a point spine, compare a full-width
/// horizontal trace against both pad families and the center distance.
pub(super) fn check(data: &[u8]) {
    if data.len() < 18 {
        return;
    }

    let pad = PcbObroundPad::new(
        NetId(2),
        TraceLayer(u16::from(data[0] % 8)),
        LinePathSegment::new(
            p(signed(data[1]), signed(data[2])),
            p(signed(data[3]), signed(data[4])),
            PredicatePolicy::STRICT,
        )
        .expect("strict fuzz segment"),
        r(i64::from(data[5] % 64)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        PcbObroundPad::new(
            NetId(2),
            TraceLayer(0),
            LinePathSegment::new(p(0, 0), p(1, 0), PredicatePolicy::STRICT)
                .expect("strict fuzz segment"),
            r(-1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        hyperpath::DimensionError::Negative
    );

    let layer = trace_layer(pad.layer(), data[6]);
    let net = data[7] % 4;
    let trace_width = i64::from(data[12] % 48);
    let probe = trace(
        net,
        layer,
        p(signed(data[8]), signed(data[9])),
        p(signed(data[10]), signed(data[11])),
        trace_width,
    );
    let required = i64::from(data[13] % 48);
    let clearance = r(required);
    let trace_report =
        check_trace_obround_pad_clearance(&probe, &pad, &clearance, PredicatePolicy::STRICT);
    check_participation(&trace_report.status, data[6], net);

    let board = PcbBoardOutline::new(p(-180, -180), p(180, 180), PredicatePolicy::STRICT).unwrap();
    let board_report =
        check_obround_pad_board_clearance(&pad, &board, &clearance, PredicatePolicy::STRICT);
    let extent = data[1..=4].iter().map(|&b| signed(b).abs()).max().unwrap();
    assert_eq!(
        board_report.status,
        board_status(2 * (extent + required) + i64::from(data[5] % 64) <= 360)
    );

    let center = p(signed(data[14]), signed(data[15]));
    let diameter = r(i64::from(data[16] % 64));
    let degenerate = PcbObroundPad::new(
        NetId(3),
        TraceLayer(0),
        LinePathSegment::new(center.clone(), center.clone(), PredicatePolicy::STRICT)
            .expect("strict fuzz segment"),
        diameter.clone(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let circular = PcbCircularPad::new(
        NetId(3),
        TraceLayer(0),
        center,
        diameter,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let axis_trace = trace(data[17] % 3, TraceLayer(0), p(-160, 0), p(160, 0), 2);
    let expected = spacing(
        0,
        2 * signed(data[15]).abs(),
        2 + i64::from(data[16] % 64),
        required,
    );
    assert_eq!(
        check_trace_obround_pad_clearance(
            &axis_trace,
            &degenerate,
            &clearance,
            PredicatePolicy::STRICT,
        )
        .status,
        expected
    );
    assert_eq!(
        check_trace_pad_clearance(&axis_trace, &circular, &clearance, PredicatePolicy::STRICT)
            .status,
        expected
    );
}
