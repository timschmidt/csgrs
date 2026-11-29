//! Hyperlimit benchmark callbacks and standalone report configuration.

use perf_atlas::benchmark_report::{ReportSummary, write_report};
use std::{io, path::Path};

/// Crate title for a newly created report.
const CRATE_TITLE: &str = "Hyperlimit";
/// Presence-based environment switch suppressing automatic benchmark report callbacks.
const SKIP_ENV: &str = "HYPERLIMIT_SKIP_BENCHMARK_REPORTS";
/// Command printed in the report, assuming execution in this crate context.
const TIMING_COMMAND: &str = "cargo bench --features parallel";
/// Additional catalog rows for tools outside the standard Cargo timing targets.
const EXTRA_ROWS: &str = "| `predicates` trace mode | diagnostic | `dispatch-trace` | `cargo bench --all-features --bench predicates -- --write-dispatch-trace-md` | [dispatch_trace.md](dispatch_trace.md) |\n";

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

    /// Check the manifest produces two suites with predicates first and detected as Criterion.
    ///
    /// Does not assert the second suite's name/features, inspect execution results, or
    /// validate general TOML parsing.
    #[test]
    fn manifest_catalog_matches_registered_targets() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let suites = perf_atlas::benchmark_report::read_bench_suites(root).unwrap();
        assert_eq!(suites.len(), 2);
        assert_eq!(suites[0].name, "predicates");
        assert!(suites[0].criterion);
    }
}
