//! Hyperlattice benchmark callbacks and standalone report configuration.

use perf_atlas::benchmark_report::{ReportSummary, write_report};
use std::{io, path::Path};

/// Crate title for a newly created report.
const CRATE_TITLE: &str = "Hyperlattice";
/// Presence-based environment switch suppressing automatic benchmark report callbacks.
const SKIP_ENV: &str = "HYPERLATTICE_SKIP_BENCHMARK_REPORTS";
/// Command printed in the report, assuming execution in this crate context.
const TIMING_COMMAND: &str = "cargo bench";
/// Additional catalog rows for tools outside the standard Cargo timing targets.
const EXTRA_ROWS: &str = "| `mathbench` trace mode | diagnostic | `hyperreal-dispatch-trace` | `cargo bench --bench mathbench --features hyperreal-dispatch-trace -- --write-dispatch-trace-md` | [dispatch_trace.md](dispatch_trace.md) |\n";

/// Refresh the report after a benchmark-mode run and print any I/O error to stderr.
pub fn finish_benchmark_report(_: &mut criterion::Criterion) {
    if reports_disabled() {
        return;
    }
    match write_benchmarks_md() {
        Ok(summary) => eprintln!(
            "updated {} from {} Criterion rows, {} comparisons, and {} benchmark suites",
            summary.path.display(),
            summary.rows,
            summary.comparisons,
            summary.suites,
        ),
        Err(error) => eprintln!("failed to update benchmarks.md: {error}"),
    }
}

/// Decide whether automatic reporting is disabled from environment presence and argv.
///
/// Returns true if the skip variable exists (even empty), no exact --bench argument
/// exists, or any exact --test/--list/--help argument exists. Does not parse option
/// values, short flags, or invocation context beyond these string tests.
pub fn reports_disabled() -> bool {
    let args: Vec<_> = std::env::args().collect();
    std::env::var_os(SKIP_ENV).is_some()
        || !args.iter().any(|arg| arg == "--bench")
        || args
            .iter()
            .any(|arg| arg == "--test" || arg == "--list" || arg == "--help")
}

/// Regenerate the marked Markdown section from stored estimates without running timings.
/// The explicit command propagates read, parse and publication errors.
pub fn write_benchmarks_md() -> io::Result<ReportSummary> {
    write_report(
        Path::new(env!("CARGO_MANIFEST_DIR")),
        CRATE_TITLE,
        TIMING_COMMAND,
        EXTRA_ROWS,
    )
}

#[cfg(test)]
/// Regression checks for section replacement and this crate’s declared targets.
mod tests {
    /// Check replacing one generated payload keeps one opening marker and removes the old payload.
    ///
    /// Despite the name, does not compare repeated identical replacements or exercise
    /// missing END, multiple markers, suffix preservation, or filesystem writes.
    #[test]
    fn replacement_is_idempotent() {
        let first = perf_atlas::benchmark_report::replace_section(
            "# Benchmarks\n",
            "<!-- BEGIN COMPLETE BENCHMARK REPORT -->\none\n<!-- END COMPLETE BENCHMARK REPORT -->\n",
        ).unwrap();
        let second = perf_atlas::benchmark_report::replace_section(
            &first,
            "<!-- BEGIN COMPLETE BENCHMARK REPORT -->\ntwo\n<!-- END COMPLETE BENCHMARK REPORT -->\n",
        ).unwrap();
        assert_eq!(
            second.matches(perf_atlas::benchmark_report::BEGIN).count(),
            1
        );
        assert!(second.contains("two"));
        assert!(!second.contains("one"));
    }

    /// Check seven explicit manifest suites, two selected names, and at least one non-Criterion heuristic result.
    ///
    /// Does not assert all names, feature lists, or source classifications; does not run
    /// any suite or validate general TOML parsing.
    #[test]
    fn manifest_catalog_matches_registered_targets() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let suites = perf_atlas::benchmark_report::read_bench_suites(root).unwrap();
        assert_eq!(suites.len(), 7);
        assert!(suites.iter().any(|suite| suite.name == "complex_jacobi"));
        assert!(suites.iter().any(|suite| suite.name == "mathbench"));
        assert!(suites.iter().any(|suite| !suite.criterion));
    }
}
