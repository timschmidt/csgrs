#![no_main]
//! Check a full circle against an arbitrary integer segment and two axis-aligned
//! secants that meet at the disk center. The driver accepts at least twelve
//! bytes and reads the first eight for center, radius, segment and padding.
//! Verify strict incidence, source breakpoints, half-edges and the area of
//! the circle-only bounded face.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]

use hyperlimit::PredicatePolicy;
use hyperpath::{
    ArcDirection, CurveArrangementCellFaceClass, ExplicitCircularArc, LineArcArrangementEventClass,
    LineArrangementError, LinePathSegment, arrange_line_segments_with_explicit_arcs,
};
use hyperreal::{Rational, Real};
use libfuzzer_sys::fuzz_target;

/// Lift an integer length or coordinate to an exact rational scalar.
fn r(value: i64) -> Real {
    Real::new(Rational::new(value))
}

/// Construct a planar point with exact integer coordinates.
fn p(x: i64, y: i64) -> hyperlimit::Point2 {
    hyperlimit::Point2::new(r(x), r(y))
}

/// Interpret a fuzz byte as a signed eight-bit coordinate, then widen it for translation.
fn signed(byte: u8) -> i64 {
    i64::from(i8::from_ne_bytes([byte]))
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 12 {
        return;
    }

    let cx = signed(data[0]);
    let cy = signed(data[1]);
    let radius = i64::from(data[2] % 64) + 1;
    let arc = ExplicitCircularArc::new(
        p(cx, cy),
        r(radius),
        p(cx + radius, cy),
        p(cx + radius, cy),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    let coincident = data[3] == data[5] && data[4] == data[6];
    let arbitrary = LinePathSegment::new(
        p(signed(data[3]), signed(data[4])),
        p(signed(data[5]), signed(data[6])),
        PredicatePolicy::STRICT,
    )
    .expect("strict fuzz segment");
    match arrange_line_segments_with_explicit_arcs(
        &[arbitrary],
        std::slice::from_ref(&arc),
        PredicatePolicy::STRICT,
    ) {
        Ok(report) => {
            assert!(!coincident);
            assert_eq!(report.events.len(), 1);
            assert_eq!(report.line_breakpoints.len(), 1);
            assert_eq!(report.arc_breakpoints.len(), 1);
            assert!(!report.cell_graph.vertices.is_empty());
            assert_eq!(
                report.cell_graph.half_edges.len(),
                report.cell_graph.edges.len() * 2
            );
            assert!(!report.line_breakpoints[0].is_empty());
            assert!(!report.arc_breakpoints[0].is_empty());
            for point in &report.events[0].points {
                assert!(
                    report.line_breakpoints[0]
                        .iter()
                        .any(|breakpoint| &breakpoint.point == point)
                );
                assert!(
                    report.arc_breakpoints[0]
                        .iter()
                        .any(|breakpoint| &breakpoint.point == point)
                );
            }
        }
        Err(LineArrangementError::DegenerateSegment { segment }) => {
            assert!(coincident);
            assert_eq!(segment, 0);
        }
        Err(error) => panic!("unexpected exact line/arc arrangement error: {error:?}"),
    }

    let pad = i64::from(data[7] % 64) + 1;
    let horizontal = LinePathSegment::new(
        p(cx - radius - pad, cy),
        p(cx + radius + pad, cy),
        PredicatePolicy::STRICT,
    )
    .expect("strict fuzz segment");
    let vertical = LinePathSegment::new(
        p(cx, cy - radius - pad),
        p(cx, cy + radius + pad),
        PredicatePolicy::STRICT,
    )
    .expect("strict fuzz segment");
    let report = arrange_line_segments_with_explicit_arcs(
        &[horizontal, vertical],
        std::slice::from_ref(&arc),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.events.len(), 2);
    assert_eq!(report.events[0].class, LineArcArrangementEventClass::Secant);
    assert_eq!(report.events[1].class, LineArcArrangementEventClass::Secant);
    for (event, points) in report.events.iter().zip([
        [p(cx - radius, cy), p(cx + radius, cy)],
        [p(cx, cy - radius), p(cx, cy + radius)],
    ]) {
        assert_eq!(event.points.len(), 2);
        assert!(points.iter().all(|point| event.points.contains(point)));
    }
    assert_eq!(report.line_breakpoints[0].len(), 5);
    assert_eq!(report.line_breakpoints[1].len(), 5);
    assert_eq!(report.arc_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 8);
    assert_eq!(report.line_pair_events.len(), 1);
    assert_eq!(report.line_pair_events[0].point, Some(p(cx, cy)));
    assert_eq!(report.arc_fragments.len(), 4);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );

    let circle_only =
        arrange_line_segments_with_explicit_arcs(&[], &[arc], PredicatePolicy::STRICT).unwrap();
    assert_eq!(circle_only.cell_graph.vertices.len(), 1);
    assert_eq!(circle_only.cell_graph.edges.len(), 1);
    assert!(circle_only.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded
            && face.signed_area_twice == r(2) * r(radius) * r(radius) * Real::pi()
    }));
});
