//! Checks the endpoint chain returned by a complete strict intersection topology
//! for two quadratic Béziers with integer controls. Each chain must begin and end
//! at its source endpoints, and consecutive pieces must meet.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

mod support;

use hypercurve::{
    Classification, Curve2, CurvePoint2, Point2, PredicatePolicy, QuadraticBezier2, Real,
};
use libfuzzer_sys::fuzz_target;

/// Maps a byte to an exact signed coordinate or coefficient between −128 and 127.
fn real_from_byte(byte: u8) -> Real {
    Real::from(byte as i32 - 128)
}

/// Builds a planar control or vertex from two byte coordinates centered at 128.
fn point(x: u8, y: u8) -> Point2 {
    Point2::new(real_from_byte(x), real_from_byte(y))
}

/// Requires strict incidence between the two point witnesses at a piece boundary.
fn coincide(first: &CurvePoint2, second: &CurvePoint2, policy: &PredicatePolicy) {
    assert_eq!(
        support::under_outcome_classification(policy, || first.coincides_with(second)),
        Classification::Decided(true)
    );
}

/// Checks the first and last source endpoints and every interior joint of
/// one piece chain. A completed topology must supply at least one piece.
fn assert_reassembles(source: &Curve2, pieces: &[Curve2], policy: &PredicatePolicy) {
    let (Some(first), Some(last)) = (pieces.first(), pieces.last()) else {
        panic!("a completed topology keeps at least one piece per curve");
    };
    coincide(&first.start(), &source.start(), policy);
    for pair in pieces.windows(2) {
        coincide(&pair[0].end(), &pair[1].start(), policy);
    }
    coincide(&last.end(), &source.end(), policy);
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 12 {
        return;
    }

    let policy = PredicatePolicy::STRICT;
    let curve = |chunk: &[u8]| {
        Curve2::try_from(QuadraticBezier2::new(
            point(chunk[0], chunk[1]),
            point(chunk[2], chunk[3]),
            point(chunk[4], chunk[5]),
        ))
        .unwrap()
    };
    let first = curve(&data[0..6]);
    let second = curve(&data[6..12]);

    if let Ok(outcome) = support::under(&policy, || first.intersection_topology(&second)) {
        let topology = outcome;
        if topology.result().is_complete() {
            assert_reassembles(&first, topology.first(), &policy);
            assert_reassembles(&second, topology.second(), &policy);
        }
    }
});
