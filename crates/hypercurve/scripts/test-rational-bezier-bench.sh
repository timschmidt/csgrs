#!/bin/sh
# A typo used to return success without measuring anything. Check the real
# benchmark entry point, including the unfiltered and single-operation runs.
set -eu
cd "$(dirname "$0")/../../.."
export HYPERCURVE_BENCH_RATIONAL_ONLY=1
export HYPERCURVE_BENCH_RATIONAL_CONTROLS=4
export HYPERCURVE_BENCH_RATIONAL_ITERATIONS=1
unset HYPERCURVE_BENCH_RATIONAL_OPERATION

run_rational_benchmark() {
    cargo test --locked -p hypercurve --bench rational_bezier "$@"
}

# Ignore only the elapsed times and checksums when comparing the workloads.
measurement_names() {
    printf '%s\n' "$1" | sed -n 's/^rational_bezier_large_\(.*\)_4_controls: 1 iterations in .*checksum=.*/\1/p'
}

if output=$(HYPERCURVE_BENCH_RATIONAL_OPERATION=typo run_rational_benchmark "$@" 2>&1); then
    echo 'unknown operation succeeded' >&2
    exit 1
fi
printf '%s\n' "$output" | grep -q 'HYPERCURVE_BENCH_RATIONAL_OPERATION must be evaluation or split'
test -z "$(measurement_names "$output")"

evaluation='cold_evaluation
cached_evaluation'
output=$(run_rational_benchmark "$@")
test "$(measurement_names "$output")" = "$evaluation
exact_split"
output=$(HYPERCURVE_BENCH_RATIONAL_OPERATION=evaluation run_rational_benchmark "$@")
test "$(measurement_names "$output")" = "$evaluation"
output=$(HYPERCURVE_BENCH_RATIONAL_OPERATION=split run_rational_benchmark "$@")
test "$(measurement_names "$output")" = 'exact_split'
