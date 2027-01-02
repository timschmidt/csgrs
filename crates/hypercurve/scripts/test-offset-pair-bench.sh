#!/bin/sh
# Run all four exact pair fixtures. The residual cubic used to abort on
# its first unsplit cusp after the other three rows had already printed.
set -eu
cd "$(dirname "$0")/../../.."
output=$(HYPERCURVE_OFFSET_BENCH_GROUP=bezier-pair-intersection \
    cargo bench --locked -p hypercurve --bench offset "$@")
printf '%s\n' "$output"
rows=$(printf '%s\n' "$output" | sed -n \
    's/^bezier_parallel_pair_\(.*\)_contacts: \([0-9]*\) iterations in .*checksum=\([0-9]*\)$/\1 \2 \3/p')
test "$rows" = 'general_contact 100 100
partial_overlap 100 100
false_source_component 25 0
residual_algebraic_contact 3 3'
