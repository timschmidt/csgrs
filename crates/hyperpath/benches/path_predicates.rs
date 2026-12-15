//! Criterion workloads for exact path predicates and their consumers.
//!
//! Before timing each selected case, replay it once and check its result.
//! A successful return can still describe a rejected candidate, a partial
//! algebraic schedule or a clearance violation. Each case checks its own
//! expected outcome in the shared workload module.
//!
//! Inputs prepared outside the closure are reused. Clones, fixture literals
//! and output projections inside the closure contribute to the measurement.
//! Several evidence labels exercise the same complete arrangement. Their
//! timings cannot isolate the cost of a single field or prove a speedup.

use criterion::Criterion;

#[path = "path_predicates/mod.rs"]
mod workloads;

/// Use the ordinary Criterion timer after validating the selected operation.
impl workloads::Cases for Criterion {
    /// Validate once on the first invocation, outside the timing loop.
    /// Criterion skips the callback entirely for a filtered-out case.
    fn case<T>(&mut self, name: &'static str, run: impl Fn() -> T, check: impl FnOnce(&T)) {
        let mut verify = Some(check);
        self.bench_function(name, |b| {
            if let Some(check) = verify.take() {
                check(&run());
            }
            b.iter(&run);
        });
    }
}

/// Apply Criterion's command-line filters and emit the final group summary.
fn main() {
    let mut criterion = Criterion::default().configure_from_args();
    workloads::register(&mut criterion);
    criterion.final_summary();
}
