//! Regenerate Hyperreal's benchmarks.md from stored Criterion results and its manifest.
//!
//! This command performs file I/O but runs no benchmarks. The destination is the
//! crate directory compiled into CARGO_MANIFEST_DIR. Criterion input resolution
//! prefers CRITERION_HOME, then CARGO_TARGET_DIR, then executable-path discovery.
//! Perf Atlas checks the section markers and stages the updated catalogue
//! beside the destination before replacing it. Coordinate edits to other
//! sections. Read and publication errors propagate, including unsupported
//! permission copying on WASI Preview 1. The explicit command also runs
//! when automatic benchmark reports are disabled.

/// Share the benchmark-report implementation with timing targets.
/// The included module supplies Hyperreal’s report settings and delegates
/// suite discovery, input parsing and publication to Perf Atlas.
#[path = "../benches/support/benchmark_report.rs"]
#[allow(dead_code)]
mod benchmark_report;

/// Write the shared report and print its path, row count, compared-row count
/// and suite count. Propagate the writer's I/O errors to process termination; a
/// stdout failure can panic after the report has already been changed. Missing
/// Criterion data can yield zero rows without making report generation fail.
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

/// Exercise the automatic per-binary writer in a Cargo test invocation.
#[cfg(test)]
#[path = "../benches/support/bench_docs.rs"]
mod bench_docs;

/// A smoke run with no Criterion measurements must preserve the existing bytes.
/// Check a scratch catalog containing a real stored timing and trailing spaces.
#[test]
fn smoke_mode_keeps_previous_measurements() {
    use std::{fs, process};
    let path = std::env::temp_dir().join(format!("hyperreal-smoke-report-{}", process::id()));
    fs::create_dir(&path).unwrap();
    let catalog = path.join("benchmarks.md");
    let old = "<!-- BEGIN smoke -->\n| measured row | 466.96 ns |  \n<!-- END smoke -->\n";
    fs::write(&catalog, old).unwrap();
    bench_docs::write_benchmark_docs(
        &path,
        "smoke",
        "timing group",
        &[bench_docs::BenchGroupDoc {
            name: "group",
            description: "group",
            benches: &[bench_docs::BenchDoc {
                name: "row",
                description: "row",
            }],
        }],
    );
    let result = fs::read_to_string(&catalog).unwrap();
    fs::remove_dir_all(&path).unwrap();
    assert_eq!(result, old);
}
