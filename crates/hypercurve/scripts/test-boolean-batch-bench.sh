#!/usr/bin/env bash
# A count of zero used to run both warm-ups and divide by zero. Malformed
# counts silently requested the full default workload. Check the real binary.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../../.."
bench=(cargo test --locked -p hypercurve --all-features --bench curve_region_boolean_batch)
unset HYPERCURVE_CURVE_REGION_BATCH_{MODE,FIXTURE,POLICY,SHARED_FIRST}
export HYPERCURVE_CURVE_REGION_BATCH_REPORT=1
for value in 0 -1 invalid 4294967296 ''; do
    if output=$(HYPERCURVE_CURVE_REGION_BATCH_ITERATIONS=$value "${bench[@]}" 2>&1); then
        echo "accepted iteration count '$value'" >&2
        exit 1
    fi
    [[ $output == *'HYPERCURVE_CURVE_REGION_BATCH_ITERATIONS must be a positive u32'* &&
        $output != *'fragment_counts='* && $output != *'total_ns='* ]] || {
        echo "$output" >&2
        exit 1
    }
done

# The overlapping squares have rectangular union, intersection and
# difference, and two disjoint rectangular components in the XOR.
output=$(HYPERCURVE_CURVE_REGION_BATCH_ITERATIONS=1 "${bench[@]}")
grep -Fx 'independent_fragment_counts=[4, 4, 4, 8], shared_fragment_counts=[4, 4, 4, 8]' <<<"$output"
for mode in four_independent shared_all_four; do
    grep -Ex "curve_region_boolean_$mode: 1 iterations, total_ns=[0-9]+, ns_per_iter=[0-9]+, checksum=20" <<<"$output"
done
