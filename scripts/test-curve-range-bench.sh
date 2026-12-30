#!/usr/bin/env bash
# Exercise the benchmark executable with and without measured work.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
bench=(cargo test --locked -p hypercurve --all-features --bench interval_ranges)
for key in CURVE_RANGE_ITERATIONS CURVE_RANGE_SAMPLES; do
    if output=$(env CURVE_RANGE_ITERATIONS=1 CURVE_RANGE_SAMPLES=1 "$key=0" "${bench[@]}" 2>&1); then
        echo "accepted $key=0" >&2
        exit 1
    fi
    [[ $output == *"$key must be positive"* && $output != *"total_ns="* ]] || {
        echo "$output" >&2
        exit 1
    }
done

output=$(CURVE_RANGE_ITERATIONS=1 CURVE_RANGE_SAMPLES=1 "${bench[@]}")
for case in polynomial rational degree8; do
    for mode in independent shared; do
        grep -Ex "$case/$mode sample=0 iterations=1 total_ns=[0-9]+" <<<"$output"
    done
done
[[ $(grep -c 'total_ns=' <<<"$output") == 6 ]]
