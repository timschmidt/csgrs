//! Hyperreal benchmark callbacks and standalone report configuration.

use perf_atlas::benchmark_report::{ReportSummary, write_report};
use std::{io, path::Path};

/// Crate title for a newly created report.
const CRATE_TITLE: &str = "Hyperreal";
/// Presence of this environment variable disables the callback, including an empty value.
const SKIP_ENV: &str = "HYPERREAL_SKIP_BENCHMARK_REPORTS";
/// Printed suggested timing command; does not execute or prove coverage of feature-gated targets.
const TIMING_COMMAND: &str = "cargo bench --features simple";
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
/// Two finite smoke fixtures for marked-section replacement and this crate's current manifest.
/// They do not establish parser completeness, filesystem safety or benchmark validity.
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
    /// Read the compiled crate's current manifest and require fifteen parsed entries,
    /// two selected names and at least one non-Criterion classification. This checks a
    /// finite inventory shape, not every target/name/feature against Cargo metadata or
    /// a general TOML parser.
    fn manifest_catalog_matches_registered_targets() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let suites = perf_atlas::benchmark_report::read_bench_suites(root).unwrap();
        assert_eq!(suites.len(), 15);
        assert!(
            suites
                .iter()
                .any(|suite| suite.name == "elliptic_integrals")
        );
        assert!(suites.iter().any(|suite| suite.name == "gmp_api"));
        assert!(suites.iter().any(|suite| !suite.criterion));
    }
}
