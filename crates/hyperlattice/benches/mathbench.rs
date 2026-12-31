//! Criterion comparisons and optional untimed dispatch diagnostics for Hyperlattice.
//!
//! Textual includes share this crate's imports and private fixture/engine/report
//! helpers. The driver registers sixteen benchmark families spanning scalar,
//! complex, vector, matrix, borrowed-operator and representation workloads. Their
//! inputs and completion criteria belong to the individual rows; registration is
//! not proof of equivalent numerical contracts between comparison engines.
//!
//! Normal mode lets Criterion parse argv, initializes Symbolica, runs the family
//! registration functions, summarizes Criterion and attempts two report updates.
//! The exact --update-benchmarks-md flag takes precedence and attempts stored-data
//! updates without constructing Criterion or initializing Symbolica. Each writer
//! retains its own skip gate; the flag does not bypass those gates.
//!
//! Either --write-dispatch-trace-md or --dispatch-trace-only selects diagnostic
//! mode. In that mode --help, --list or --test returns before setup. Otherwise
//! Criterion's filter is set to the nonmatching pattern $^, while registration
//! functions and their fixture setup still run. Trace hooks execute selected
//! closures outside Criterion's measured loops. This mode still initializes
//! Symbolica and does not bound setup, allocation or scalar work. With tracing
//! disabled at compile time the driver rejects diagnostic mode before setup.
//! A trace filter selects hook names across all initialized families. Matrix
//! profiles count named Real events in their own passes. A fused kernel can
//! compute several terms without producing individual add or multiply events.
//!
//! Stored medians update the mathbench section in the working directory. The shared
//! catalog updates its own section in the crate. Explicit refresh propagates errors.
//! HYPERLATTICE_SKIP_BENCHMARK_REPORTS suppresses these Markdown updates.
//! Workload setup and Criterion output still run in benchmark mode.
//! Representation rows check the input kind outside timing. The integration
//! suite checks their formulas separately. No policy receipt is added.

use std::{cell::Cell, env, fs, hint::black_box, io, path::Path};

use criterion::{BatchSize, BenchmarkGroup, Criterion};
use hyperlattice::Rational;
use hyperlattice::{Complex, Matrix3, Matrix4, Real, SignedAxis4, Vector3, Vector4};
use symbolica::domains::float::RealLike;

/// Shared manifest/stored-result report writer used after the local mathbench writer.
///
/// Its gate requires an exact --bench argument and honors skip/test/list/help flags;
/// it targets the crate's benchmarks.md and may include stored rows from other runs.
#[path = "support/benchmark_report.rs"]
#[allow(dead_code)]
mod benchmark_report;

#[path = "../tests/support/representation_products.rs"]
mod representation_products;
#[path = "../../hyperreal/tests/support/representations.rs"]
mod representations;

include!("mathbench/engines.rs");
include!("mathbench/fixtures.rs");
include!("mathbench/comparisons.rs");
include!("mathbench/scalar_ops.rs");
include!("mathbench/complex_ops.rs");
include!("mathbench/vector_ops.rs");
include!("mathbench/matrix_ops.rs");
include!("mathbench/borrowed_ops.rs");
include!("mathbench/representation_ops.rs");
include!("mathbench/dispatch_trace.rs");
include!("mathbench/report.rs");

/// Attempt optional Symbolica licensing, then touch its workspace before workloads.
///
/// A nonempty loaded key is passed to set_license_key; its result is ignored. If
/// no key is found, is_licensed is queried, but the unlicensed branch performs no
/// license request (the hobbyist example is a comment only). There is no retry or
/// typed initialization outcome. Workspace initialization and dependency failures
/// retain Symbolica's own behavior.
///
/// Main constructs Criterion first and selects the in-process Plotters backend;
/// this ordering is intended to avoid Criterion's plotting subprocesses interfering
/// with restricted Symbolica's process/worker setup. It is not a general guarantee
/// about other callers' thread pools or child processes.
fn initialize_symbolica() {
    if let Some(key) = load_symbolica_license_key() {
        let _ = symbolica::LicenseManager::set_license_key(&key);
    } else if !symbolica::LicenseManager::is_licensed() {
        // Example fallback for users who want the bench to request a hobbyist key:
        // let _ = symbolica::LicenseManager::request_hobbyist_license("YOUR_NAME", "YOUR_EMAIL");
    }

    // In restricted mode, Symbolica builds Rayon’s global pool the first time
    // its workspace is touched. Do that here on the benchmark thread before
    // Criterion or another dependency initializes Rayon first.
    let _ = symbolica::state::Workspace::get_local();
}

/// Load a trimmed, nonempty optional key from the environment, then a local file.
///
/// Prefers Unicode SYMBOLICA_LICENSE_KEY; missing, non-Unicode or whitespace-only
/// values fall through to .symbolica-license in the process working directory.
/// File read/UTF-8 errors and empty trimmed contents become None. This helper does
/// not validate a key, request a license, print its contents or report read errors.
fn load_symbolica_license_key() -> Option<String> {
    env::var("SYMBOLICA_LICENSE_KEY")
        .ok()
        .map(|key| key.trim().to_owned())
        .filter(|key| !key.is_empty())
        .or_else(|| {
            fs::read_to_string(".symbolica-license")
                .ok()
                .map(|key| key.trim().to_owned())
                .filter(|key| !key.is_empty())
        })
}

/// Read the first trace filter from user arguments. Joined values can start
/// with a dash. A separate value must precede the next option. Require UTF-8
/// and at least one nonempty comma-separated fragment for substring matching.
fn trace_filter(args: &[std::ffi::OsString]) -> io::Result<Option<&str>> {
    let missing = || {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            "--trace-dispatch-filter requires a nonempty substring",
        )
    };
    for (index, arg) in args.iter().enumerate() {
        let bytes = if arg == "--trace-dispatch-filter" {
            args.get(index + 1)
                .map(|value| value.as_encoded_bytes())
                .filter(|value| !value.starts_with(b"-"))
                .ok_or_else(missing)?
        } else if let Some(value) = arg
            .as_encoded_bytes()
            .strip_prefix(b"--trace-dispatch-filter=")
        {
            value
        } else {
            continue;
        };
        let value = std::str::from_utf8(bytes).map_err(|_| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "--trace-dispatch-filter requires UTF-8",
            )
        })?;
        if value.split(',').all(|fragment| fragment.trim().is_empty()) {
            return Err(missing());
        }
        return Ok(Some(value));
    }
    Ok(None)
}

/// Refresh stored reports, collect selected untimed traces, or run Criterion.
/// Stored-report mode takes precedence. Metadata and smoke flags suppress
/// explicit trace runs. Invalid trace selections fail before engine setup.
/// Ordinary runs delegate argv to Criterion and log optional report errors
/// after the final summary. Explicit report commands propagate I/O failures.
fn main() -> io::Result<()> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    if args.iter().any(|arg| arg == "--update-benchmarks-md") {
        update_benchmarks_doc()?;
        return update_complete_benchmark_report();
    }

    let trace_only = args
        .iter()
        .any(|arg| arg == "--write-dispatch-trace-md" || arg == "--dispatch-trace-only");
    if trace_only {
        if args
            .iter()
            .any(|arg| arg == "--test" || arg == "--list" || arg == "--help")
        {
            return Ok(());
        }
        let filter = trace_filter(&args)?;
        if !cfg!(feature = "hyperreal-dispatch-trace") {
            return Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "dispatch traces require the hyperreal-dispatch-trace feature",
            ));
        }
        begin_dispatch_trace_run(filter);
    }

    // Restricted Symbolica aborts as a second instance when any child process
    // is spawned while it holds its instance port. Criterion probes for
    // gnuplot when it is built and spawns it for every plot, so build it
    // before initializing Symbolica and plot in process.
    let criterion = Criterion::default().plotting_backend(criterion::PlottingBackend::Plotters);
    let mut criterion = if trace_only {
        criterion.with_filter("$^")
    } else {
        criterion.configure_from_args()
    };
    initialize_symbolica();
    bench_vectors(&mut criterion);
    bench_matrix3(&mut criterion);
    bench_matrix4(&mut criterion);
    bench_scalar_trig(&mut criterion);
    bench_scalar_operations(&mut criterion);
    bench_scalar_sqrt_cases(&mut criterion);
    bench_scalar_hyperbolic_cases(&mut criterion);
    bench_scalar_hyperbolic_f64_cases(&mut criterion);
    bench_large_integer_exp(&mut criterion);
    bench_complex_operations(&mut criterion);
    bench_complex_mul_cold(&mut criterion);
    bench_vector_operations(&mut criterion);
    bench_matrix_operations(&mut criterion);
    bench_targeted_matrix_forms(&mut criterion);
    bench_borrowed_operations(&mut criterion);
    bench_real_representations(&mut criterion);
    if trace_only {
        enabled::write_report()?;
    } else {
        criterion.final_summary();
        if let Err(error) = update_benchmarks_doc() {
            eprintln!("failed to update mathbench report: {error}");
        }
        if let Err(error) = update_complete_benchmark_report() {
            eprintln!("failed to update complete benchmark report: {error}");
        }
    }
    Ok(())
}

/// Apply the shared writer's argv/environment gate and report its I/O outcome.
///
/// Success logs destination and stored-data counts, not newly measured coverage.
/// Errors propagate to the caller. The shared gate can suppress
/// this call even when --update-benchmarks-md explicitly selected stored-report mode.
fn update_complete_benchmark_report() -> io::Result<()> {
    if benchmark_report::reports_disabled() {
        return Ok(());
    }
    let summary = benchmark_report::write_benchmarks_md()?;
    eprintln!(
        "updated {} from {} Criterion rows, {} comparisons, and {} benchmark suites",
        summary.path.display(),
        summary.rows,
        summary.comparisons,
        summary.suites,
    );
    Ok(())
}
