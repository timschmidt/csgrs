#!/usr/bin/env bash
set -euo pipefail

# LLVM execution coverage for this crate's selected native Cargo configurations.
# The shared reporter keeps the raw profiles for a run separate from other crates.
crate_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=../../../scripts/coverage-lines/report.sh
source "$crate_dir/../../scripts/coverage-lines/report.sh"

run_configuration "no features" no_features --no-default-features --lib --tests
run_configuration "all features" all_features --all-features --lib --tests
HYPERLATTICE_SKIP_BENCHMARK_REPORTS=1 run_configuration "all-feature targets" all_features --all-features --all-targets
finish_coverage 0
