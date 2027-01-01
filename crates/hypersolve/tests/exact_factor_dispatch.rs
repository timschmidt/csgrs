//! Start with a fresh small-integer cache so other proofs cannot alter
//! the cold dispatch counts. Repeat the queries with the same inputs.

#![cfg(feature = "dispatch-trace")]

#[path = "support/represented_roots.rs"]
mod support;

use hyperreal::{Real, dispatch_trace};
use hypersolve::BivariatePolynomial;
use hypersolve::exact_factor::{
    bivariate_bilinear_factor_from_roots, bivariate_exact_square_root,
    exact_rational_polynomial_root,
};
use support::ints;

/// Record only the search. Compare constructor paths, event counts and
/// predicate decisions without counting validation of the answer.
fn search<T>(run: impl FnOnce() -> T) -> (T, [u64; 4]) {
    dispatch_trace::reset();
    let result = dispatch_trace::with_recording(run);
    let trace = dispatch_trace::take_trace();
    let summary = trace.correlation_summary();
    assert_eq!(
        trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
        0
    );
    assert_eq!(summary.approximation_events, 0);
    (
        result,
        [
            summary.dispatch_events,
            summary.predicate_events,
            trace.path_count("real", "constructor", "zero"),
            trace.path_count("real", "constructor", "one"),
        ],
    )
}

/// Test a rational hit and miss, (1 + 2y + 3x)² and three samples
/// of x = 1 + y. Repeating a search must preserve the exact result.
#[test]
fn completed_dispatch() {
    let row = ints(&[-2, 3, -2, 3]);
    let miss = ints(&[-2, 0, 1]);
    let square =
        BivariatePolynomial::new(vec![ints(&[1, 4, 4]), ints(&[6, 12, 0]), ints(&[9, 0, 0])]);
    let samples = [0, 1, 2].map(Real::from);
    let roots = [1, 2, 3].map(Real::from);
    let run = || {
        let (hit, a) = search(|| exact_rational_polynomial_root(&row).unwrap());
        let (absent, b) = search(|| exact_rational_polynomial_root(&miss).unwrap());
        let (root, c) = search(|| bivariate_exact_square_root(&square).unwrap());
        let (factor, d) = search(|| {
            bivariate_bilinear_factor_from_roots(samples.each_ref(), roots.each_ref()).unwrap()
        });
        ((hit, absent, root, factor), [a, b, c, d])
    };
    let (cold, first) = run();
    let (warm, second) = run();
    assert_eq!(
        second,
        [
            [94, 0, 1, 0],
            [29, 0, 1, 0],
            [183, 17, 20, 0],
            [175, 4, 2, 3]
        ]
    );
    assert_eq!(
        first,
        [
            [115, 0, 1, 0],
            [30, 0, 1, 0],
            [189, 17, 20, 0],
            [177, 4, 2, 3]
        ]
    );
    assert_eq!(cold, warm);
    assert_eq!(cold.0, Some(support::q(2, 3)));
    assert_eq!(cold.1, None);
    assert_eq!(
        cold.2.unwrap().coefficients,
        vec![ints(&[1, 2]), ints(&[3, 0])]
    );
    assert_eq!(
        cold.3.unwrap().coefficients,
        vec![ints(&[1, 1]), ints(&[-1])]
    );
}
