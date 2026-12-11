//! Command-line and environment controls for automatic benchmark publication.

/// Presence of this environment variable disables automatic report updates.
const SKIP_ENV: &str = "HYPERSOLVE_SKIP_BENCHMARK_REPORTS";

/// Suppress automatic writes when the crate’s skip variable is present (even empty)
/// or the user arguments select a metadata or smoke invocation.
pub fn reports_disabled() -> bool {
    std::env::var_os(SKIP_ENV).is_some() || perf_atlas::benchmark_report::metadata_only_invocation()
}
