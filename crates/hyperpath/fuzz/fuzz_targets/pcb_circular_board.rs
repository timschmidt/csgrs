//! Decode 15 bytes into a disk board, trace, pad and clearance. Check the public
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
    ClearanceStatus, LinePathSegment, NetId, PcbCircularBoardOutline, PcbCircularPad, PcbTrace,
    SweptLineSegment, TraceLayer, check_circular_pad_circular_board_clearance,
    check_trace_circular_board_clearance,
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
    if data.len() < 15 {
        return;
    }

    let radius = i64::from(data[0] % 96);
    let board = PcbCircularBoardOutline::new(
        p(signed(data[1]), signed(data[2])),
        r(radius),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        PcbCircularBoardOutline::new(p(0, 0), r(-1), PredicatePolicy::STRICT).unwrap_err(),
        "circular board radius must be nonnegative"
    );

    let trace = PcbTrace::new(
        NetId(1),
        TraceLayer(0),
        SweptLineSegment::new(
            LinePathSegment::new(
                p(signed(data[3]), signed(data[4])),
                p(signed(data[5]), signed(data[6])),
                PredicatePolicy::STRICT,
            )
            .expect("strict fuzz segment"),
            r(i64::from(data[7] % 64)),
            PredicatePolicy::STRICT,
        )
        .unwrap(),
        PredicatePolicy::STRICT,
    );
    let clearance = r(i64::from(data[8] % 64));
    let trace_report =
        check_trace_circular_board_clearance(&trace, &board, &clearance, PredicatePolicy::STRICT);
    let start = coordinates(data, 1);
    let end = start;
    let diameter = 2 * radius;
    let eroded = diameter - 2 * i64::from(data[8] % 64);
    assert_eq!(
        trace_report.status,
        expected_status(
            start,
            end,
            [coordinates(data, 3), coordinates(data, 5)],
            eroded - i64::from(data[7] % 64)
        )
    );

    let pad = PcbCircularPad::new(
        NetId(2),
        TraceLayer(0),
        p(signed(data[9]), signed(data[10])),
        r(i64::from(data[11] % 64)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let pad_report = check_circular_pad_circular_board_clearance(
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
            [coordinates(data, 9)],
            eroded - i64::from(data[11] % 64)
        )
    );

    let roomy_radius = i64::from(data[12] % 64) + 64;
    let roomy =
        PcbCircularBoardOutline::new(p(0, 0), r(roomy_radius), PredicatePolicy::STRICT).unwrap();
    let centered_trace = PcbTrace::new(
        NetId(3),
        TraceLayer(0),
        SweptLineSegment::new(
            LinePathSegment::new(
                p(-i64::from(data[13] % 16), 0),
                p(i64::from(data[13] % 16), 0),
                PredicatePolicy::STRICT,
            )
            .expect("strict fuzz segment"),
            r(i64::from(data[14] % 16)),
            PredicatePolicy::STRICT,
        )
        .unwrap(),
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        check_trace_circular_board_clearance(
            &centered_trace,
            &roomy,
            &r(0),
            PredicatePolicy::STRICT,
        )
        .status,
        ClearanceStatus::CertifiedClear,
    );
});
