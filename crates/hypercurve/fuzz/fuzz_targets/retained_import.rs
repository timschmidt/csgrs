//! Exercises finite-coordinate import with up to eight integer points.
//! Each input of at least six bytes supplies an open line string and a ring
//! closed by repeating its first point. The ring goes through both the default
//! and explicit nonzero-fill constructors. The harness accepts validation
//! errors and does not assert geometric equivalence of the results.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use hypercurve::{Contour2, CurveString2, FillRule};
use libfuzzer_sys::fuzz_target;

/// Interprets up to eight complete byte pairs as exact integer coordinates
/// in `[-128, 127]`, ignoring an unpaired trailing byte.
fn finite_points(data: &[u8]) -> Vec<[f64; 2]> {
    data.chunks(2)
        .take(8)
        .filter_map(|chunk| {
            if chunk.len() < 2 {
                return None;
            }
            Some([chunk[0] as f64 - 128.0, chunk[1] as f64 - 128.0])
        })
        .collect()
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 6 {
        return;
    }
    let mut points = finite_points(data);
    if points.len() < 2 {
        return;
    }

    let _ = CurveString2::from_finite_line_string(&points);

    if points.len() >= 3 {
        points.push(points[0]);
        let _ = Contour2::from_finite_ring(&points);
        let _ = Contour2::from_finite_ring_with_fill_rule(&points, FillRule::NonZero);
    }
});
