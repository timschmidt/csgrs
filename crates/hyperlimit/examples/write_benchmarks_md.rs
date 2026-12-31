//! Regenerate Hyperlimit's benchmark Markdown from stored Criterion files.
//!
//! Run `cargo run -p hyperlimit --example write_benchmarks_md` at the workspace root.
//! Does not execute timing workloads. Directly calls the writer, bypassing the
//! automatic benchmark callback's environment/argv skip gate. Destination is this
//! crate's benchmarks.md. CRITERION_HOME takes priority over the criterion
//! directory under CARGO_TARGET_DIR. With neither override, the writer searches
//! executable ancestors and falls back to this crate's target directory.
//! A missing results directory can yield an empty catalog of measurements.
//! Read, parse and publication failures propagate through main's I/O Result.

/// Shared implementation also compiled into the predicate and retained-fuzz benchmark binaries.
#[path = "../benches/benchmark_report.rs"]
#[allow(dead_code)]
mod benchmark_report;

/// Run trace publication regressions under the example's standard test harness.
/// The Criterion executable owns its own main and cannot run unit tests.
#[cfg(test)]
#[path = "../benches/dispatch_trace.rs"]
mod dispatch_trace;

/// Rewrite the generated report and print destination and stored-data counts.
///
/// Propagates collection/catalog/write errors. Counts are report inventory, not
/// freshly completed workloads; the writer does not honor the automatic skip gate.
fn main() -> std::io::Result<()> {
    let summary = benchmark_report::write_benchmarks_md()?;
    println!(
        "updated {} from {} Criterion rows, {} comparisons, and {} benchmark suites",
        summary.path.display(),
        summary.rows,
        summary.comparisons,
        summary.suites,
    );
    Ok(())
}
