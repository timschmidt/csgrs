//! Update the generated catalog section of `benchmarks.md` from Cargo targets and stored
//! Criterion estimates. The reader looks in `CRITERION_HOME`, then under `CARGO_TARGET_DIR`,
//! or locates a results directory from the executable. An absent results directory yields
//! a catalog with no timing rows. The separate retained-fuzz score stays in its own section.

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
