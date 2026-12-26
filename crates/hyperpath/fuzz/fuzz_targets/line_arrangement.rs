#![no_main]
//! Interpret the first twelve bytes as three signed-coordinate segments.
//! Check source attribution on their fragments, then use the last four bytes
//! for an axis crossing with a known intersection. The fixed square must
//! have four edges and a bounded face of doubled signed area 32.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]

use hyperlimit::{PredicatePolicy, SegmentIntersection};
use hyperpath::{
    LineArrangementCellFaceClass, LineArrangementError, LinePathSegment, arrange_line_segments,
};
use hyperreal::{Rational, Real};
use libfuzzer_sys::fuzz_target;

/// Lift an integer fixture value into the exact rational scalar domain.
fn r(value: i64) -> Real {
    Real::new(Rational::new(value))
}

/// Pair two exact integer coordinates for endpoints and intersection witnesses.
fn p(x: i64, y: i64) -> hyperlimit::Point2 {
    hyperlimit::Point2::new(r(x), r(y))
}

/// Interpret the input byte as a signed eight-bit coordinate before widening.
fn signed(byte: u8) -> i64 {
    i64::from(i8::from_ne_bytes([byte]))
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 16 {
        return;
    }

    let first = LinePathSegment::new(
        p(signed(data[0]), signed(data[1])),
        p(signed(data[2]), signed(data[3])),
        PredicatePolicy::STRICT,
    )
    .expect("strict fuzz segment");
    let second = LinePathSegment::new(
        p(signed(data[4]), signed(data[5])),
        p(signed(data[6]), signed(data[7])),
        PredicatePolicy::STRICT,
    )
    .expect("strict fuzz segment");
    let third = LinePathSegment::new(
        p(signed(data[8]), signed(data[9])),
        p(signed(data[10]), signed(data[11])),
        PredicatePolicy::STRICT,
    )
    .expect("strict fuzz segment");

    let segments = [first, second, third];
    let degenerate = segments.iter().position(|line| line.start() == line.end());
    match arrange_line_segments(&segments, PredicatePolicy::STRICT) {
        Ok(report) => {
            assert_eq!(degenerate, None);
            assert_eq!(report.breakpoints.len(), 3);
            assert_eq!(report.events.len(), 3);
            for (index, points) in report.breakpoints.iter().enumerate() {
                assert!(points.len() >= 2);
                for point in points {
                    assert_eq!(point.segment, index);
                }
            }
            for fragment in &report.fragments {
                assert_ne!(fragment.segment.start(), fragment.segment.end());
                assert_eq!(fragment.source_segment, fragment.start.segment);
                assert_eq!(fragment.source_segment, fragment.end.segment);
            }
        }
        Err(LineArrangementError::DegenerateSegment { segment }) => {
            assert_eq!(Some(segment), degenerate)
        }
        Err(error) => panic!("unexpected exact arrangement error: {error:?}"),
    }

    let x = signed(data[12]);
    let y = signed(data[13]);
    let dx = i64::from(data[14] % 64) + 1;
    let dy = i64::from(data[15] % 64) + 1;
    let horizontal = LinePathSegment::new(p(x - dx, y), p(x + dx, y), PredicatePolicy::STRICT)
        .expect("strict fuzz segment");
    let vertical = LinePathSegment::new(p(x, y - dy), p(x, y + dy), PredicatePolicy::STRICT)
        .expect("strict fuzz segment");
    let report = arrange_line_segments(&[horizontal, vertical], PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.events[0].class, SegmentIntersection::Proper);
    assert_eq!(report.events[0].point.as_ref().unwrap(), &p(x, y));
    assert_eq!(report.fragments.len(), 4);
    assert!(report.cell_graph.faces.is_empty());

    let square = [
        LinePathSegment::new(p(0, 0), p(4, 0), PredicatePolicy::STRICT)
            .expect("strict fuzz segment"),
        LinePathSegment::new(p(4, 0), p(4, 4), PredicatePolicy::STRICT)
            .expect("strict fuzz segment"),
        LinePathSegment::new(p(4, 4), p(0, 4), PredicatePolicy::STRICT)
            .expect("strict fuzz segment"),
        LinePathSegment::new(p(0, 4), p(0, 0), PredicatePolicy::STRICT)
            .expect("strict fuzz segment"),
    ];
    let square_report = arrange_line_segments(&square, PredicatePolicy::STRICT).unwrap();
    assert_eq!(square_report.cell_graph.vertices.len(), 4);
    assert_eq!(square_report.cell_graph.edges.len(), 4);
    assert_eq!(square_report.cell_graph.faces.len(), 2);
    assert!(square_report.cell_graph.faces.iter().any(|face| {
        face.class == LineArrangementCellFaceClass::Bounded && face.signed_area_twice == r(32)
    }));
});
