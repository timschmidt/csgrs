#!/bin/sh
# Exercise the harness-free Cargo entry point. Zero samples used to divide
# a duration by zero. Measurement mode takes precedence over carrier mode.
set -eu
cd "$(dirname "$0")/../../.."
export HYPERCURVE_BEZIER_REGION_MEASURE_ONLY=1
export HYPERCURVE_BEZIER_REGION_CARRIER_ONLY=1

run_region_benchmark() {
    cargo test --locked -p hypercurve --bench bezier_region "$@"
}

output=$(HYPERCURVE_BEZIER_REGION_MEASURE_ITERATIONS=0 run_region_benchmark "$@")
test "$output" = 'curve_region_cached_signed_area: skipped (0 iterations)
bezier_subcurve_exact_signed_area: skipped (0 iterations)
bezier_subcurve_exact_area_moments: skipped (0 iterations)'

# The three timings must still run independently of the skip path. Each
# cached query must match the independently known area of the square.
unset HYPERCURVE_BEZIER_REGION_CARRIER_ONLY
output=$(HYPERCURVE_BEZIER_REGION_MEASURE_ITERATIONS=2 run_region_benchmark "$@")
test "$(printf '%s\n' "$output" | sed 's/ in .*\/iter)//')" = 'curve_region_cached_signed_area: 2 iterations, checksum=2
bezier_subcurve_exact_signed_area: 2 iterations
bezier_subcurve_exact_area_moments: 2 iterations'
