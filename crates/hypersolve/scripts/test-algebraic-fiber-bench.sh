#!/usr/bin/env bash
# Pass the executable from cargo build -p hypersolve --bench algebraic_fiber.
# Exercise its real entry point with temporary output and one iteration per row.
set -euo pipefail
binary="$(realpath -- "${1:?pass the algebraic_fiber benchmark executable}")"
scratch="$(mktemp -d)"
trap 'rm -rf -- "$scratch"' EXIT
cd "$scratch"
report=algebraic_fiber_benchmarks.md

unset HYPERSOLVE_SKIP_BENCHMARK_REPORTS
export HYPERSOLVE_FIBER_BENCH_ITERATIONS=1
printf 'existing timing evidence\n' > expected
cp expected "$report"
"$binary" --bench --test > output
[[ "$(wc -l < output)" -eq 9 ]]
cmp expected "$report"
HYPERSOLVE_SKIP_BENCHMARK_REPORTS=1 "$binary" --bench > output
cmp expected "$report"

if HYPERSOLVE_FIBER_BENCH_ITERATIONS=0 "$binary" --bench > output 2> error; then
    echo 'zero iterations unexpectedly succeeded' >&2
    exit 1
fi
[[ ! -s output ]]
grep -Fq 'HYPERSOLVE_FIBER_BENCH_ITERATIONS must be positive' error
cmp expected "$report"
