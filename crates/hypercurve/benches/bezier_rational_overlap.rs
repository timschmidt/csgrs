//! Measures strict intersection topology of a quadratic rational Bézier and
//! its exact second half. Construction of both operands precedes timing.

/// Runs the principal operations under the benchmark's chosen predicate policy.
#[path = "../tests/support/mod.rs"]
mod support;
use std::hint::black_box;
use std::time::Instant;

use hypercurve::{
    Curve2, CurveOverlapOrientation2, Point2, PredicatePolicy, RationalBezier2, Real,
};
use support::IntoCertified;

/// Convert an integer control coordinate or weight exactly.
fn r(value: i32) -> Real {
    value.into()
}

/// Divide two integers exactly, requiring a nonzero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Construct a planar control point from exact integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Check certification, overlap orientation, closed ends and both split counts
/// on every iteration. Sum the counts so repeated answers do not cancel.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let policy = PredicatePolicy::STRICT;
    let rational_curve =
        RationalBezier2::try_new(vec![p(0, 0), p(2, 2), p(4, 0)], vec![r(1), r(1), r(1)])?;
    let rational_tail = support::under(&policy, || {
        rational_curve.subcurve_between_exact(&q(1, 2), &r(1))
    })?
    .into_certified();
    let curve = Curve2::try_from(rational_curve).unwrap();
    let tail = Curve2::try_from(rational_tail).unwrap();

    let iterations = 250_u32;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..iterations {
        let topology =
            support::under(&policy, || curve.intersection_topology(&tail))?.into_certified();
        assert!(topology.result().is_complete());
        assert_eq!(topology.result().overlaps().len(), 1);
        let overlap = &topology.result().overlaps()[0];
        assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Same);
        assert!(overlap.includes_start() && overlap.includes_end());
        assert_eq!((topology.first().len(), topology.second().len()), (2, 1));
        checksum += black_box(
            topology.first().len() + topology.second().len() + topology.result().overlaps().len(),
        );
    }
    let elapsed = started.elapsed();
    assert_eq!(checksum, 4 * iterations as usize);
    println!(
        "bezier_rational_overlap: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );
    Ok(())
}
