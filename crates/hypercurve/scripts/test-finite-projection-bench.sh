#!/bin/sh
# Zero samples must skip all four workloads, including those with scaled counts.
set -eu
cd "$(dirname "$0")/../../.."
output=$(HYPERCURVE_PROJECTION_BENCH_ITERATIONS=0 cargo test --locked -p hypercurve --bench finite_projection "$@")
test "$output" = 'curve_path_rational_projection: skipped (0 iterations)
curve_region_exact_profile_projection: skipped (0 iterations)
curve_region_boundary_paths: skipped (0 iterations)
curve_region_curve_path_projection: skipped (0 iterations)'
