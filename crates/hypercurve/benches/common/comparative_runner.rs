//! Measure selected comparative rows and reject incomplete runs.
//!
//! The checksum only consumes work. A zero checksum says nothing about
//! completion, since XOR cancels equal pairs and an empty set can be valid.

use std::hint::black_box;
use std::time::{Duration, Instant};

use crate::support::{IntoCertified, Outcome};

/// Require a successful, certified callback on every invocation, including
/// warm-up and calibration. Report the underlying error before printing a time.
#[track_caller]
pub(super) fn completed<T, E: std::fmt::Debug>(result: Result<Outcome<T>, E>) -> T {
    result
        .expect("exact benchmark operation failed")
        .into_certified()
}

/// Number of timed batches per row when the caller supplies no override.
const DEFAULT_SAMPLES: usize = 7;
/// Approximate duration of one calibrated batch, in milliseconds.
const DEFAULT_SAMPLE_MILLIS: u64 = 75;
/// Limit adaptive batching for fast operations. Explicit counts bypass this cap.
const MAX_CALIBRATED_ITERATIONS: u64 = 1 << 20;

/// One serial suite. Filters restrict measured rows, though shared fixture
/// construction and validation can still exercise other implementations.
pub(super) struct Runner {
    /// Positive number of batches contributing to each timing summary.
    samples: usize,
    /// Stop increasing the batch size once a calibration run takes this long.
    sample_target: Duration,
    /// Positive operations per batch when calibration is disabled.
    fixed_iterations: Option<u64>,
    /// Case-sensitive substring required in the workload name.
    group_filter: Option<String>,
    /// Exact, case-sensitive row label, independent of the workload filter.
    implementation_filter: Option<String>,
    /// Set after the first timing row is printed, even for a zero checksum.
    measured: bool,
}

impl Runner {
    /// Parse the supplied environment, run the suite and require at least one
    /// measurement. Malformed numbers and zero sample or iteration counts panic.
    pub(super) fn run(read: impl Fn(&str) -> Option<String>, suite: impl FnOnce(&mut Self)) {
        let samples = parse_env(&read, "HYPERCURVE_COMPARE_SAMPLES").unwrap_or(DEFAULT_SAMPLES);
        let sample_millis =
            parse_env(&read, "HYPERCURVE_COMPARE_SAMPLE_MS").unwrap_or(DEFAULT_SAMPLE_MILLIS);
        let fixed_iterations = parse_env(&read, "HYPERCURVE_COMPARE_ITERS");
        let group_filter = read("HYPERCURVE_COMPARE_GROUP");
        let implementation_filter = read("HYPERCURVE_COMPARE_IMPL");
        assert!(samples > 0, "HYPERCURVE_COMPARE_SAMPLES must be nonzero");
        assert!(
            fixed_iterations != Some(0),
            "HYPERCURVE_COMPARE_ITERS must be nonzero",
        );
        let mut runner = Self {
            samples,
            sample_target: Duration::from_millis(sample_millis),
            fixed_iterations,
            group_filter,
            implementation_filter,
            measured: false,
        };
        println!(
            "hypercurve comparative benchmarks: samples={}, target/sample={:?}, fixed iterations={:?}, group filter={:?}, implementation filter={:?}",
            runner.samples,
            runner.sample_target,
            runner.fixed_iterations,
            runner.group_filter,
            runner.implementation_filter,
        );
        println!(
            "timed operations exclude fixture construction; results use each crate's native numeric and topology model"
        );

        suite(&mut runner);
        assert!(
            runner.measured,
            "no comparative rows measured for group {:?} and implementation {:?}",
            runner.group_filter, runner.implementation_filter,
        );
    }

    /// Allow a shared fixture to skip its setup when no contained group matches.
    pub(super) fn group_enabled(&self, group: &str) -> bool {
        self.group_filter
            .as_ref()
            .is_none_or(|filter| group.contains(filter))
    }

    /// Warm a selected row once, then report the upper median, minimum and
    /// maximum batch means in nanoseconds per call. Only timed batches
    /// contribute to the XOR checksum. The same closure runs in all phases.
    pub(super) fn measure<F>(&mut self, group: &str, implementation: &str, mut operation: F)
    where
        F: FnMut() -> usize,
    {
        if self
            .implementation_filter
            .as_ref()
            .is_some_and(|filter| implementation != filter)
        {
            return;
        }
        if !self.group_enabled(group) {
            return;
        }
        black_box(operation());
        let iterations = self
            .fixed_iterations
            .unwrap_or_else(|| self.calibrate(&mut operation));
        let mut nanoseconds_per_iteration = Vec::with_capacity(self.samples);
        let mut checksum = 0_usize;

        for _ in 0..self.samples {
            let started = Instant::now();
            for _ in 0..iterations {
                checksum ^= black_box(operation());
            }
            let elapsed = started.elapsed();
            nanoseconds_per_iteration.push(elapsed.as_secs_f64() * 1.0e9 / iterations as f64);
        }

        nanoseconds_per_iteration.sort_by(f64::total_cmp);
        let median = nanoseconds_per_iteration[nanoseconds_per_iteration.len() / 2];
        let minimum = nanoseconds_per_iteration[0];
        let maximum = *nanoseconds_per_iteration.last().unwrap();
        println!(
            "{group:<42} {implementation:<20} median={median:>12.1} ns/iter  min={minimum:>12.1}  max={maximum:>12.1}  iterations/sample={iterations:<8} checksum={checksum}",
        );
        self.measured = true;
    }

    /// Increase batch size by factors of two to sixteen until reaching the
    /// target duration or iteration cap. There is no per-operation timeout.
    fn calibrate<F>(&self, operation: &mut F) -> u64
    where
        F: FnMut() -> usize,
    {
        let mut iterations = 1_u64;
        loop {
            let started = Instant::now();
            let mut checksum = 0_usize;
            for _ in 0..iterations {
                checksum ^= black_box(operation());
            }
            black_box(checksum);
            let elapsed = started.elapsed();
            if elapsed >= self.sample_target || iterations >= MAX_CALIBRATED_ITERATIONS {
                return iterations;
            }

            let elapsed_seconds = elapsed.as_secs_f64().max(1.0e-9);
            let multiplier = (self.sample_target.as_secs_f64() / elapsed_seconds)
                .ceil()
                .clamp(2.0, 16.0) as u64;
            iterations = iterations
                .saturating_mul(multiplier)
                .min(MAX_CALIBRATED_ITERATIONS);
        }
    }
}

/// Use the default for missing settings and identify malformed numeric overrides.
fn parse_env<T>(read: &impl Fn(&str) -> Option<String>, name: &str) -> Option<T>
where
    T: std::str::FromStr,
    T::Err: std::fmt::Display,
{
    read(name).map(|value| {
        value
            .parse()
            .unwrap_or_else(|error| panic!("invalid {name}={value:?}: {error}"))
    })
}
