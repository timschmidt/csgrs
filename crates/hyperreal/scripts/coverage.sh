#!/usr/bin/env bash
set -euo pipefail

# LLVM execution coverage for this crate's selected native Cargo configurations.
# The shared reporter keeps the raw profiles for a run separate from other crates.
crate_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=../../../scripts/coverage-lines/report.sh
source "$crate_dir/../../scripts/coverage-lines/report.sh"

# Exercise each primitive cache independently and together before enabling serde and Simple.
run_configuration "no features" no_features --no-default-features --lib --tests
for cache in f32 f64; do
    run_configuration "$cache cache" "${cache}_cache" --no-default-features --features "cached-$cache-approx" --lib --tests
done
run_configuration "both primitive caches" both_primitive_caches --no-default-features --features cached-f32-approx,cached-f64-approx --lib --tests
run_configuration "serde" serde --no-default-features --features serde --lib --tests
run_configuration "Simple expression language" simple --no-default-features --features simple --lib --tests
run_configuration "all features" all_features --all-features --lib --tests
HYPERREAL_SKIP_BENCHMARK_REPORTS=1 run_configuration "all-feature targets" all_features --all-features --all-targets
finish_coverage 0
