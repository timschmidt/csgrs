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
# The double root satisfies 4y³ = 1. Four of the eight intervals contain it.
# Check both paths and the single-root cases without pinning refinement costs.
for mode in independent batched; do
    grep -Eq "^algebraic_fiber_eight_${mode}_intervals: .*, root=4$" output
done
for name in algebraic_fiber_even_multiplicity algebraic_common_fiber_degree_drop; do
    grep -Eq "^${name}: .*, root=1; refinement=[0-9]+$" output
done
# Each normalized line has two numerator slots. The implicit quadratics
# retain five and seven coefficients, including internal zeros.
grep -Eq '^algebraic_image_policy_zero_content: .*, coefficient=2$' output
grep -Eq '^rational_quadratic_common_fiber_two_components: .*, component=4$' output
grep -Eq '^implicit_quadratic_common_fiber: .*, component=5$' output
grep -Eq '^implicit_quadratic_high_cofactor: .*, component=7$' output
grep -Eq '^rational_repeated_cubic_common_fiber_three_components: .*, component=6$' output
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

# Limit only the publishing child. The table exceeds 1 KiB, so a short
# write must preserve the previous file and leave no staging debris.
mkdir short
cp expected "short/$report"
if (cd short && trap '' XFSZ && ulimit -f 1 && "$binary" --bench > /dev/null 2> ../error); then
    echo 'short report write unexpectedly succeeded' >&2
    exit 1
fi
grep -Fq 'algebraic fiber benchmark report should be writable' error
cmp expected "short/$report"
shopt -s dotglob nullglob
files=(short/*)
[[ ${#files[@]} -eq 1 ]]
