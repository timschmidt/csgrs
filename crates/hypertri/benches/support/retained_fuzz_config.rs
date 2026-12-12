//! Publication settings shared by the timing target and its report checks.

/// Report command, crate identity and environment controls for the promotion history.
pub(crate) const CONFIG: perf_atlas::retained_fuzz::Config = perf_atlas::retained_fuzz::Config {
    crate_title: "Hypertri",
    command: "cargo bench --bench retained_fuzz --features all-algorithms,runtime-select",
    skip_env: "HYPERTRI_SKIP_BENCHMARK_REPORTS",
    case_count_env: "HYPERTRI_RETAINED_FUZZ_CASES",
};
