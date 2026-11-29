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
