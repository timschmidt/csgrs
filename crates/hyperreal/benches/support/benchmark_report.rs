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

/// Disable callback writes if the skip variable is present, --bench is absent, or
/// any exact --test, --list or --help argument is present. Inspect all arguments,
/// including the executable name, without parsing option values. This is a simple
/// process-mode guard, not validation that a complete timing run has finished.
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
/// Two finite smoke fixtures for marked-section replacement and this crate's current manifest.
/// They do not establish parser completeness, filesystem safety or benchmark validity.
mod tests {
    #[test]
    /// Append a marked section, replace its content once, then require one opening
    /// marker, the new text and absence of the old text. Despite the name, this does
    /// not assert byte equality after repeating the same replacement, or test duplicate
    /// markers and missing closing markers.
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
