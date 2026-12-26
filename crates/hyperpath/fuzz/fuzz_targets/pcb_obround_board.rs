//! Decode 16 bytes into a capsule board, trace, pad and clearance. Check the public
//! statuses against an integer containment oracle, reject a negative board dimension,
//! and exercise a known roomy board. Shorter inputs return without constructing geometry.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "support/pcb_board.rs"]
mod pcb_board;
use pcb_board::{coordinates, expected_status};

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    ClearanceStatus, LinePathSegment, NetId, PcbCircularPad, PcbObroundBoardOutline, PcbTrace,
    SweptLineSegment, TraceLayer, check_circular_pad_obround_board_clearance,
    check_trace_obround_board_clearance,
};
use hyperreal::{Rational, Real};
use libfuzzer_sys::fuzz_target;

/// Lift a signed fixture integer to an exact rational length or coordinate.
fn r(value: i64) -> Real {
    Real::new(Rational::new(value))
}

/// Construct a board-space point from two exact integer coordinates.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Interpret a fuzz byte as a signed coordinate in the inclusive range −128 to 127.
fn signed(byte: u8) -> i64 {
    i64::from(i8::from_ne_bytes([byte]))
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 16 {
        return;
    }

    let board = PcbObroundBoardOutline::new(
        LinePathSegment::new(
            p(signed(data[0]), signed(data[1])),
            p(signed(data[2]), signed(data[3])),
            PredicatePolicy::STRICT,
        )
        .expect("strict fuzz segment"),
        r(i64::from(data[4] % 96)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        PcbObroundBoardOutline::new(
            LinePathSegment::new(p(0, 0), p(1, 0), PredicatePolicy::STRICT)
                .expect("strict fuzz segment"),
            r(-1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        "obround board diameter must be nonnegative"
    );

    let trace = PcbTrace::new(
        NetId(1),
        TraceLayer(0),
        SweptLineSegment::new(
            LinePathSegment::new(
                p(signed(data[5]), signed(data[6])),
                p(signed(data[7]), signed(data[8])),
                PredicatePolicy::STRICT,
            )
            .expect("strict fuzz segment"),
            r(i64::from(data[9] % 64)),
            PredicatePolicy::STRICT,
        )
        .unwrap(),
        PredicatePolicy::STRICT,
    );
    let clearance = r(i64::from(data[10] % 64));
    let trace_report =
        check_trace_obround_board_clearance(&trace, &board, &clearance, PredicatePolicy::STRICT);
    let start = coordinates(data, 0);
    let end = coordinates(data, 2);
    let diameter = i64::from(data[4] % 96);
    let eroded = diameter - 2 * i64::from(data[10] % 64);
    assert_eq!(
        trace_report.status,
        expected_status(
            start,
            end,
            [coordinates(data, 5), coordinates(data, 7)],
            eroded - i64::from(data[9] % 64)
        )
    );

    let pad = PcbCircularPad::new(
        NetId(2),
        TraceLayer(0),
        p(signed(data[11]), signed(data[12])),
        r(i64::from(data[13] % 64)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let pad_report = check_circular_pad_obround_board_clearance(
        &pad,
        &board,
        &clearance,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        pad_report.status,
        expected_status(
            start,
            end,
            [coordinates(data, 11)],
            eroded - i64::from(data[13] % 64)
        )
    );

    let roomy = PcbObroundBoardOutline::new(
        LinePathSegment::new(p(0, 0), p(100, 0), PredicatePolicy::STRICT)
            .expect("strict fuzz segment"),
        r(64),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let centered_trace = PcbTrace::new(
        NetId(3),
        TraceLayer(0),
        SweptLineSegment::new(
            LinePathSegment::new(
                p(i64::from(data[14] % 50), 0),
                p(50 + i64::from(data[15] % 50), 0),
                PredicatePolicy::STRICT,
            )
            .expect("strict fuzz segment"),
            r(8),
            PredicatePolicy::STRICT,
        )
        .unwrap(),
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        check_trace_obround_board_clearance(
            &centered_trace,
            &roomy,
            &r(0),
            PredicatePolicy::STRICT,
        )
        .status,
        ClearanceStatus::CertifiedClear,
    );
});
