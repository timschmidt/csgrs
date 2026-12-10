//! Command-line and environment controls for automatic benchmark publication.

/// Presence of this environment variable disables automatic report updates.
const SKIP_ENV: &str = "HYPERSOLVE_SKIP_BENCHMARK_REPORTS";

/// Skip updates outside benchmark mode, in test/list/help modes, or when the skip variable is set.
pub fn reports_disabled() -> bool {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    std::env::var_os(SKIP_ENV).is_some()
        || !args.iter().any(|arg| arg == "--bench")
        || args
            .iter()
            .any(|arg| arg == "--test" || arg == "--list" || arg == "--help")
}
