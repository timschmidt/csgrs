#!/bin/sh
# Run the benchmark through its Cargo entry point. Zero selected iterations must
# skip the workload and exit successfully without producing a per-iteration time.
set -eu
cd "$(dirname "$0")/../../.."
output=$(HYPERCURVE_STRAIGHT_SKELETON_GROUP=concave/contour \
    HYPERCURVE_STRAIGHT_SKELETON_ITERATIONS=0 \
    cargo test --locked -p hypercurve --bench straight_skeleton "$@")
test "$(printf '%s\n' "$output" | sed -n '/^straight_skeleton\/concave/p')" = \
    'straight_skeleton/concave/contour: skipped (0 iterations)'

# A blocked run used to print checksum 2 for each of the three combs.
# Count event times plus nodes plus arcs only after certified completion.
output=$(HYPERCURVE_STRAIGHT_SKELETON_GROUP=comb_ \
    HYPERCURVE_STRAIGHT_SKELETON_ITERATIONS=1 \
    cargo test --locked -p hypercurve --bench straight_skeleton "$@")
test "$(printf '%s\n' "$output" | sed -n 's|^straight_skeleton/\(comb_[0-9]*/contour\): .*checksum=|\1 |p')" = \
    'comb_8/contour 29
comb_12/contour 41
comb_20/contour 77'
