#!/usr/bin/env bash
set -euo pipefail

# First argument: positive lifecycle count (default 64). The example prints
# totals for 20 warmed recipes. Process-wide changes in requested live bytes
# include shared caches. These are neither RSS nor a bound on memory use.

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
iterations="${1:-64}"

cd "${repo_dir}"
cargo run --release --all-features --example allocation_profile -- "${iterations}"
