//! Check exact totals, expression depth and early failure for streamed measurements.

use hyperreal::{Real, RealSign};

/// Empty input has sum zero. Distinct integer terms make a skipped or
/// duplicated block observable around the balancing threshold.
#[test]
fn arithmetic_series_crosses_the_reduction_boundary() {
    for n in [0, 1, 2, 254, 255, 256, 257, 511, 512, 513] {
        let series = (1..=n).map(|i| Ok::<_, ()>(Real::from(i)));
        assert_eq!(Real::sum_results(series), Ok(Real::from(n * (n + 1) / 2)));
    }
}

/// An error at the first term, during a homogeneous prefix or after a
/// change of basis must escape intact without requesting its successor.
#[test]
fn the_first_failure_stops_both_reducers() {
    for (n, failure) in [(3, 0), (3, 1), (512, 0), (512, 5), (512, 80), (512, 511)] {
        let mut terms = (0..n).map(|i| {
            if i == failure {
                return Err(i);
            }
            if i < 32 {
                Ok(Real::one())
            } else {
                Ok(Real::from(2 + i % 2).sqrt().unwrap())
            }
        });
        assert_eq!(Real::sum_results(&mut terms), Err(failure));
        assert_eq!(terms.len(), (n - failure - 1) as usize);
    }
}

/// Suppress both size hints. The mean of √2 and √3 lies strictly
/// between 1.55 and 1.6 by squaring the bounds 1.4, 1.42, 1.7 and 1.74.
/// Check those inequalities on the sum and measure its retained graph.
#[test]
fn unknown_length_radical_sum_has_shallow_depth() {
    let n = 16_384;
    let mut terms = (0..n).map(|i| Real::from(2 + i % 2).sqrt());
    let total = Real::sum_results(std::iter::from_fn(|| terms.next())).unwrap();
    let size = total.representation_size(4 * n as usize);
    assert!(size.complete && size.depth <= 20, "{size:?}");
    for gap in [
        &total * Real::from(20) - Real::from(31 * n),
        Real::from(8 * n) - total * Real::from(5),
    ] {
        assert_eq!(
            gap.certified_sign_until(-64).sign(),
            Some(RealSign::Positive)
        );
    }
}

/// A known short stream folds from zero. A long homogeneous stream
/// starts with its first value and uses direct rational assignment.
#[cfg(feature = "dispatch-trace")]
#[test]
fn known_lengths_keep_the_infallible_addition_counts() {
    use hyperreal::dispatch_trace;
    for n in [255, 256, 257] {
        for fallible in [false, true] {
            let terms = (0..n).map(|_| Real::one());
            dispatch_trace::reset();
            let value = dispatch_trace::with_recording(|| {
                if fallible {
                    Real::sum_results(terms.map(Ok::<_, ()>)).unwrap()
                } else {
                    terms.sum::<Real>()
                }
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(value, Real::from(n));
            let assignments = if n >= 256 { n - 1 } else { 0 };
            assert_eq!(
                trace.operation_count("real", "add"),
                if n < 256 {
                    n as u64
                } else {
                    assignments as u64
                }
            );
            assert_eq!(
                trace.path_count("real", "add", "exact-rational-assign"),
                assignments as u64
            );
        }
    }
}
