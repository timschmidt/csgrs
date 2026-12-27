//! Shared checkpoint protocol for the exact and binary64 offset tests.
//! A count is meaningful only within one fixture, representation and mode.

use std::hint::black_box;
use std::time::{Duration, Instant};

/// Read a fixture's mode, warmup count and timed iteration count. Missing
/// or non-Unicode settings use the driver defaults and one warmup. A
/// malformed count panics. Measurement also rejects zero timed iterations.
pub(super) fn settings(fixture: &str, default_mode: &str, iterations: u64) -> (String, u64, u64) {
    let read = |field: &str| std::env::var(format!("HYPERCURVE_{fixture}_BENCH_{field}"));
    let count = |field, default| read(field).map_or(default, |value| value.parse::<u64>().unwrap());
    (
        read("MODE").unwrap_or_else(|_| default_mode.into()),
        count("WARMUP", 1),
        count("ITERS", iterations),
    )
}

/// Require every call to reproduce the nonzero preflight count. Keep all
/// iterations even on a mismatch. Only timed samples contribute to the XOR
/// checksum, which can cancel for both successful and failed runs.
fn measure(
    mut operation: impl FnMut() -> usize,
    warmups: u64,
    iterations: u64,
) -> (bool, Duration, usize) {
    assert!(iterations > 0);
    let expected = operation();
    let mut complete = expected != 0;
    for _ in 0..warmups {
        complete &= black_box(operation()) == expected;
    }
    let started = Instant::now();
    let mut checksum = 0;
    for _ in 0..iterations {
        let sample = black_box(operation());
        complete &= sample == expected;
        checksum ^= sample;
    }
    (complete, started.elapsed(), checksum)
}

/// Keep the checkpoint fields common to both representations. Counts are
/// compared within a mode, never across representations or operations.
pub(super) fn report(
    name: &str,
    mode: &str,
    warmups: u64,
    iterations: u64,
    operation: impl FnMut() -> usize,
) {
    let (complete, elapsed, checksum) = measure(operation, warmups, iterations);
    println!(
        "{name} mode={mode} complete={complete} iterations={iterations} elapsed_ns={} ns_per_iter={:.3} checksum={checksum}",
        elapsed.as_nanos(),
        elapsed.as_secs_f64() * 1.0e9 / iterations as f64,
    );
}

/// Two lost results can cancel in XOR. Exercise preflight, warmup and
/// each timed slot independently, including a changed nonzero count.
#[test]
fn completion_requires_every_sample() {
    for (samples, expected, checksum) in [
        ([2, 2, 2, 2], true, 0),
        ([0, 0, 0, 0], false, 0),
        ([0, 2, 2, 2], false, 0),
        ([2, 0, 2, 2], false, 0),
        ([2, 2, 0, 2], false, 2),
        ([2, 2, 2, 0], false, 2),
        ([2, 2, 0, 0], false, 0),
        ([2, 2, 3, 3], false, 0),
    ] {
        let mut calls = samples.into_iter();
        let (complete, _, sum) = measure(|| calls.next().unwrap(), 1, 2);
        assert_eq!(calls.next(), None);
        assert_eq!((complete, sum), (expected, checksum), "{samples:?}");
    }
}
