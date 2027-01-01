//! Check the exact coefficient path in isolation from other trace writers.
#![cfg(feature = "dispatch-trace")]

use hyperreal::{Real, dispatch_trace};
use hypersolve::{
    BivariatePolynomial as P, CurveResultantParameter as Axis,
    primitive_bivariate_fiber_component_exact as reduce,
};

/// Measure only primitive extraction, excluding construction and comparisons.
fn trace(p: &P, axis: Axis) -> (P, [u64; 4]) {
    dispatch_trace::reset();
    let report = dispatch_trace::with_recording(|| reduce(p, axis).unwrap().unwrap());
    let trace = dispatch_trace::take_trace();
    let summary = trace.correlation_summary();
    assert_eq!(summary.approximation_events, 0);
    let counts = [
        summary.dispatch_events,
        summary.predicate_events,
        trace.path_count("real", "constructor", "zero"),
        trace.path_count("real", "constructor", "one"),
    ];
    (report, counts)
}

/// Normalize −2(z−1)(1+z+y) with z on each axis. Both leading
/// terms are −2 after removing the monic content z−1.
#[test]
fn primitive_paths() {
    let row = |a: &[i32]| a.iter().copied().map(Real::from).collect::<Vec<_>>();
    let first = P::new(vec![row(&[2, 2]), row(&[0, -2]), row(&[-2])]);
    let second = P::new(vec![row(&[2, 0, -2]), row(&[2, -2])]);
    let expected = P::new(vec![row(&[1, 1]), row(&[1])]);
    for _ in 0..2 {
        let (a, left) = trace(&first, Axis::First);
        let (b, right) = trace(&second, Axis::Second);
        assert_eq!(left, [71, 8, 11, 2]);
        assert_eq!(right, [69, 8, 9, 2]);
        assert_eq!(a, expected);
        assert_eq!(b, expected);
    }
}
