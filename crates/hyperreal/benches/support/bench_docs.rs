//! Publish the authored Hyperreal catalogue during Criterion timing runs.

use perf_atlas::benchmark_report::write_binary_report;
pub use perf_atlas::benchmark_report::{BenchDoc, BenchGroupDoc};
use std::path::Path;

/// Refresh this executable’s section from stored measurements when benchmark reporting
/// is enabled. Log a read, validation, or write error and let Criterion continue.
/// Calls before measurement can display values from a previous run.
pub fn write_benchmark_docs(
    root: &Path,
    bench_binary: &'static str,
    description: &'static str,
    groups: &'static [BenchGroupDoc],
) {
    if super::benchmark_report::reports_disabled() {
        return;
    }
    if let Err(err) = write_binary_report(root, "Hyperreal", bench_binary, description, groups) {
        eprintln!(
            "failed to update {}: {err}",
            root.join("benchmarks.md").display()
        );
    }
}
