#![no_main]
//! Vary exact integer translations and scales of overlapping semicircle and
//! quarter-circle sweeps, a pair of 3–4–5 circle intersections, and a full
//! turn. The first eight bytes select the strict fixtures. Check both secant
//! witnesses, the overlap split and the area of the full disk.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]

use hyperlimit::PredicatePolicy;
use hyperpath::{
    ArcDirection, CurveArrangementCellFaceClass, ExplicitArcArrangementClass, ExplicitCircularArc,
    arrange_explicit_arcs,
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
    if data.len() < 8 {
        return;
    }

    let scale = i64::from(data[0] % 32) + 1;
    let cx = signed(data[1]);
    let cy = signed(data[2]);
    let top_half = ExplicitCircularArc::new(
        p(cx, cy),
        r(5 * scale),
        p(cx + 5 * scale, cy),
        p(cx - 5 * scale, cy),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let top_left = ExplicitCircularArc::new(
        p(cx, cy),
        r(5 * scale),
        p(cx, cy + 5 * scale),
        p(cx - 5 * scale, cy),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let report = arrange_explicit_arcs(&[top_half, top_left], PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        report.events[0].class,
        ExplicitArcArrangementClass::SameCircleFirstCoversSecond
    );
    assert_eq!(report.breakpoints.len(), 2);
    assert_eq!(report.fragments.len(), 3);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );

    let left_center_x = signed(data[3]) - 3 * scale;
    let right_center_x = signed(data[3]) + 3 * scale;
    let center_y = signed(data[4]);
    let left = ExplicitCircularArc::new(
        p(left_center_x, center_y),
        r(5 * scale),
        p(left_center_x, center_y - 5 * scale),
        p(left_center_x, center_y + 5 * scale),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let right = ExplicitCircularArc::new(
        p(right_center_x, center_y),
        r(5 * scale),
        p(right_center_x, center_y + 5 * scale),
        p(right_center_x, center_y - 5 * scale),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let report = arrange_explicit_arcs(&[left, right], PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        report.events[0].class,
        ExplicitArcArrangementClass::DifferentCircleTwoPoints
    );
    assert_eq!(report.events[0].points.len(), 2);
    for y in [center_y - 4 * scale, center_y + 4 * scale] {
        assert!(report.events[0].points.contains(&p(signed(data[3]), y)));
    }
    assert_eq!(report.breakpoints[0].len(), 4);
    assert_eq!(report.breakpoints[1].len(), 4);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );

    let full = ExplicitCircularArc::new(
        p(signed(data[5]), signed(data[6])),
        r(i64::from(data[7] % 32) + 1),
        p(
            signed(data[5]) + i64::from(data[7] % 32) + 1,
            signed(data[6]),
        ),
        p(
            signed(data[5]) + i64::from(data[7] % 32) + 1,
            signed(data[6]),
        ),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let report = arrange_explicit_arcs(&[full], PredicatePolicy::STRICT).unwrap();
    assert_eq!(report.breakpoints[0].len(), 1);
    assert_eq!(report.fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 1);
    assert_eq!(report.cell_graph.edges.len(), 1);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded
            && face.signed_area_twice
                == r(2)
                    * r(i64::from(data[7] % 32) + 1)
                    * r(i64::from(data[7] % 32) + 1)
                    * Real::pi()
    }));
    assert!(report.fragments[0].arc.facts().known_full_circle);
});
