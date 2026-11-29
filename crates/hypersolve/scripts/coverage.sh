#!/usr/bin/env bash
set -euo pipefail

# LLVM execution coverage for this crate's selected native Cargo configurations.
# The shared reporter keeps the raw profiles for a run separate from other crates.
crate_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=../../../scripts/coverage-lines/report.sh
source "$crate_dir/../../scripts/coverage-lines/report.sh"

run_configuration "no features" no_features --no-default-features --lib --tests
run_configuration "dispatch tracing" dispatch_trace --all-features --lib --tests
HYPERSOLVE_SKIP_BENCHMARK_REPORTS=1 run_configuration "all-feature targets" all_targets --all-features --all-targets
finish_coverage "${HYPERSOLVE_MIN_PRODUCTION_LINE_COVERAGE:-85}"
