//! Regenerate the Hypertri catalog and timing tables from stored Criterion estimates.
//! The explicit command writes the crate’s `benchmarks.md` even when the automatic
//! callback is disabled. It can publish the suite inventory with no stored timings.

/// Configuration shared with the crate’s benchmark callbacks.
#[path = "../benches/support/benchmark_report.rs"]
#[allow(dead_code)]
mod benchmark_report;

/// Update the report, print discovery counts and propagate read or publication errors.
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
