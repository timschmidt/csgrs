#!/usr/bin/env bash
set -euo pipefail

# HYPERSOLVE_ALLOCATION_ITERATIONS sets a positive count per row (default 32).
# The default workload uses 22 coefficients. Setting HYPERSOLVE_INTERVAL_MIGRATION
# selects root evaluation and proof replay. Each window requires zero net change
# in requested live bytes. This excludes stack space and allocator overhead.

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
iterations="${HYPERSOLVE_ALLOCATION_ITERATIONS:-32}"

cd "${repo_dir}"
cargo run --locked --release --all-features --example allocation_profile -- "${iterations}"
