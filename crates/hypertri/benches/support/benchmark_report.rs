//! Hypertri benchmark callbacks and standalone report configuration.

use perf_atlas::benchmark_report::{ReportSummary, write_report};
use std::{io, path::Path};

/// Crate title for a newly created report.
const CRATE_TITLE: &str = "Hypertri";
/// Presence of this environment variable disables automatic report updates.
const SKIP_ENV: &str = "HYPERTRI_SKIP_BENCHMARK_REPORTS";
/// Crate-specific benchmark commands reproduced in the catalog.
const TIMING_COMMAND: &str = "cargo bench --features all-algorithms,runtime-select,f64-interop";
/// Additional catalog rows for tools outside the standard Cargo timing targets.
const EXTRA_ROWS: &str = "";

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

/// Suppress automatic writes when the crate’s skip variable is present (even empty)
/// or the user arguments select a metadata or smoke invocation.
pub fn reports_disabled() -> bool {
    std::env::var_os(SKIP_ENV).is_some() || perf_atlas::benchmark_report::metadata_only_invocation()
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
    /// Replace an appended catalog and check that repeating the replacement preserves every byte.
    #[test]
    fn replacement_is_idempotent() {
        use perf_atlas::benchmark_report::{BEGIN, replace_section};
        let first = replace_section(
            "# Benchmarks\n",
            "<!-- BEGIN COMPLETE BENCHMARK REPORT -->\none\n<!-- END COMPLETE BENCHMARK REPORT -->\n",
        ).unwrap();
        let replacement = "<!-- BEGIN COMPLETE BENCHMARK REPORT -->\ntwo\n<!-- END COMPLETE BENCHMARK REPORT -->\n";
        let second = replace_section(&first, replacement).unwrap();
        assert_eq!(replace_section(&second, replacement).unwrap(), second);
        assert_eq!(second.matches(BEGIN).count(), 1);
        assert!(second.contains("two"));
        assert!(!second.contains("one"));
    }

    #[test]
    /// Check the recognized Cargo targets, required features and source classification for this crate.
    fn manifest_catalog_matches_registered_targets() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let suites = perf_atlas::benchmark_report::read_bench_suites(root).unwrap();
        assert_eq!(suites.len(), 7);
        let competitive = suites
            .iter()
            .find(|suite| suite.name == "competitive")
            .unwrap();
        assert!(competitive.criterion);
        assert_eq!(
            competitive.required_features,
            ["all-algorithms", "f64-interop"]
        );
        assert!(suites.iter().any(|suite| !suite.criterion));
    }
}
