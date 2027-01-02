//! Import three to eight centered byte pairs as an open line string, then
//! repeat the first point to form a ring. Check every retained directed
//! edge against the integer input and both default and explicit nonzero
//! fill. Repeated neighbors contribute no edge. A ring needs three rows
//! after collapsing duplicates, even if the open string succeeds.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use hypercurve::{Contour2, CurveError, CurveString2, FillRule, Point2, Segment2};
use libfuzzer_sys::fuzz_target;

/// Compare edge order and endpoints with the integer walk, skipping only
/// zero steps. For a ring the caller includes the closing point.
fn check_edges(segments: &[Segment2], walk: &[Point2]) {
    let mut edges = segments.iter();
    for pair in walk.windows(2).filter(|p| p[0] != p[1]) {
        let Some(Segment2::Line(line)) = edges.next() else {
            panic!("missing directed line");
        };
        assert_eq!(line.start(), &pair[0]);
        assert_eq!(line.end(), &pair[1]);
    }
    assert!(edges.next().is_none());
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 6 {
        return;
    }
    let (mut points, mut walk): (Vec<_>, Vec<_>) = data
        .as_chunks::<2>()
        .0
        .iter()
        .take(8)
        .map(|pair| {
            let x = i32::from(pair[0]) - 128;
            let y = i32::from(pair[1]) - 128;
            (
                [f64::from(x), f64::from(y)],
                Point2::new(x.into(), y.into()),
            )
        })
        .unzip();
    let open = CurveString2::from_finite_line_string(&points);
    if walk.iter().all(|point| *point == walk[0]) {
        assert_eq!(open.unwrap_err(), CurveError::EmptyCurveString);
    } else {
        check_edges(open.unwrap().segments(), &walk);
    }

    points.push(points[0]);
    walk.push(walk[0].clone());
    let steps = walk.windows(2).filter(|p| p[0] != p[1]).count();
    for ring in [
        Contour2::from_finite_ring(&points),
        Contour2::from_finite_ring_with_fill_rule(&points, FillRule::NonZero),
    ] {
        if steps < 3 {
            assert_eq!(ring.unwrap_err(), CurveError::InsufficientVertices);
        } else {
            let contour = ring.unwrap();
            assert_eq!(contour.fill_rule(), FillRule::NonZero);
            check_edges(contour.segments(), &walk);
        }
    }
});
