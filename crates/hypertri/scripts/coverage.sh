#!/usr/bin/env bash
set -euo pipefail

# LLVM execution coverage for this crate's selected native Cargo configurations.
# The shared reporter keeps the raw profiles for a run separate from other crates.
crate_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=../../../scripts/coverage-lines/report.sh
source "$crate_dir/../../scripts/coverage-lines/report.sh"

# Preserve the production floor across the runtime selector and both planar executors.
run_configuration "no features" no_features --no-default-features --lib --tests
run_configuration "runtime selector without executor" runtime_only --no-default-features --features runtime-select --lib --tests
run_configuration "earcut runtime" earcut_runtime --no-default-features --features earcut,runtime-select --lib --tests
run_configuration "CDT runtime" cdt_runtime --no-default-features --features cdt,runtime-select --lib --tests
run_configuration "all features" all_features --all-features --lib --tests
run_configuration "all-feature targets" all_targets --all-features --all-targets
finish_coverage "${HYPERTRI_MIN_PRODUCTION_LINE_COVERAGE:-95}"
