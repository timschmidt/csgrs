//! Hypersolve benchmark callbacks and standalone report configuration.

use perf_atlas::benchmark_report::{ReportSummary, write_report};
use std::{io, path::Path};

/// Crate title for a newly created report.
const CRATE_TITLE: &str = "Hypersolve";
/// Presence of this environment variable disables automatic report updates.
const SKIP_ENV: &str = "HYPERSOLVE_SKIP_BENCHMARK_REPORTS";
/// Crate-specific benchmark commands reproduced in the catalog.
const TIMING_COMMAND: &str =
    "cargo bench\ncargo bench --bench retained_fuzz --features interval-lattice";
/// Additional catalog rows for tools outside the standard Cargo timing targets.
const EXTRA_ROWS: &str = "| `cgal_quadratic` | external exact comparison | `CGAL, GMP` | `benches/competitors/run_cgal_quadratic.sh` | [cgal_quadratic_benchmarks.md](cgal_quadratic_benchmarks.md) |\n";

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

/// Skip updates outside benchmark mode, in test/list/help modes, or when the skip variable is set.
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
    #[test]
    /// Replace an appended section and require exactly one opening marker and the newer content.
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
    /// Check the recognized Cargo targets, required features and source classification for this crate.
    fn manifest_catalog_matches_registered_targets() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let suites = perf_atlas::benchmark_report::read_bench_suites(root).unwrap();
        assert_eq!(
            suites
                .iter()
                .map(|suite| suite.name.as_str())
                .collect::<Vec<_>>(),
            [
                "algebraic_fiber",
                "certification",
                "competitive",
                "dispatch_trace",
                "expression_program",
                "representations",
                "retained_fuzz",
                "taylor_combination",
                "taylor_composition",
                "taylor_model_orders",
                "taylor_noise",
                "taylor_polynomial",
            ]
        );
        let expressions = suites
            .iter()
            .find(|suite| suite.name == "expression_program")
            .unwrap();
        assert!(expressions.criterion);
        assert_eq!(expressions.required_features, ["expression-program"]);
        for (name, feature) in [
            ("retained_fuzz", "interval-lattice"),
            ("taylor_combination", "taylor-combination"),
            ("taylor_composition", "taylor-composition"),
            ("taylor_model_orders", "taylor-model"),
            ("taylor_noise", "taylor-noise"),
            ("taylor_polynomial", "taylor-polynomial"),
        ] {
            let suite = suites.iter().find(|suite| suite.name == name).unwrap();
            assert!(suite.criterion);
            assert_eq!(suite.required_features, [feature]);
        }
        assert!(suites.iter().any(|suite| suite.name == "competitive"));
        assert!(suites.iter().any(|suite| !suite.criterion));
    }
}
