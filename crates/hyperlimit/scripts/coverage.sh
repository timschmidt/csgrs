#!/usr/bin/env bash
set -euo pipefail

# LLVM execution coverage for this crate's selected native Cargo configurations.
# The shared reporter keeps the raw profiles for a run separate from other crates.
crate_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=../../../scripts/coverage-lines/report.sh
source "$crate_dir/../../scripts/coverage-lines/report.sh"

# The default Cargo test selection also executes enabled doctests.
run_configuration "all features" all_features --all-features
finish_coverage 0
