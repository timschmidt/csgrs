#!/bin/sh
# Keep external comparison adapters out of library and default test builds.
# Check direct edges because Geo itself uses a different i_overlay version.
set -eu
cd "$(dirname "$0")/../../.."
library=$(cargo tree --locked -p hypercurve --all-features --edges normal --depth 1 --prefix none)
tests=$(cargo tree --locked -p hypercurve --edges normal,dev --depth 1 --prefix none)
if printf '%s\n' "$library" "$tests" | grep -E '^(cavalier_contours|curvo|i_overlay|nalgebra) '; then
    echo 'comparison-only dependency in Hypercurve' >&2
    exit 1
fi

# Exercise every peer on its actual workload. A successful process alone
# could miss a renamed row, and a zero checksum can be legitimate.
export HYPERCURVE_COMPARE_SAMPLES=1 HYPERCURVE_COMPARE_ITERS=1
unset HYPERCURVE_COMPARE_IMPL HYPERCURVE_COMPARE_PATHOLOGICAL_TIERS HYPERCURVE_COMPARE_SAMPLE_MS
check_rows() {
    group=$1
    shift
    output=$(HYPERCURVE_COMPARE_GROUP="$group" cargo bench --locked -p hypercurve-benchmarks --bench comparative)
    for implementation do
        printf '%s\n' "$output" | awk -v group="$group" -v name="$implementation" '
            $1 == group && $2 == name && $NF ~ /^checksum=[0-9]+$/ { count++ }
            END { if (count != 1) { print "expected one row for", group, name; exit 1 } }
        '
    done
}
check_rows polygon_boolean/star64_intersection hypercurve cavalier_contours i_overlay geo
check_rows nurbs_evaluation/rational_cubic_three_parameters hypercurve curvo
check_rows nurbs_interpolation/chord_length_collinear_degree_2 hypercurve_exact_strict_certified curvo_f64_numeric

# A missing test filter also exits successfully. Require the original
# single-iteration vertex count for each manual comparison.
check_offset() {
    fixture=$1 driver=$2 mode=$3 vertices=$4
    prefix=HYPERCURVE_${fixture}_BENCH
    output=$(env "${prefix}_MODE=$mode" "${prefix}_ITERS=1" "${prefix}_WARMUP=0" \
        cargo test --locked --release -p hypercurve-benchmarks --test manual_offsets \
        "benchmark_${driver}_offset_driver" -- --exact --ignored --nocapture)
    printf '%s\n' "$output" | grep -E " mode=$mode complete=true iterations=1 .* checksum=$vertices$"
}
for mode in cavalier cavalier_transform cavalier_transformed_offset cavalier_transform_offset; do
    check_offset MAPPED_CIRCLE correlated_circle_partition "$mode" 2
done
check_offset RATIONAL_MAPPED_CAP nonendpoint_rational_mapped_cap cavalier_f64_offset 4
check_offset PAIR_MAPPED_LENS pair_mapped_lens cavalier_f64_offset 4
check_offset NESTED_CHORD_CAP nested_chord_mapped_cap cavalier_f64_offset 4
check_offset OBLIQUE_CHORD_CAP independent_oblique_chord_cap cavalier_f64_offset 4
check_offset OBLIQUE_CHORD_CAP independent_oblique_chord_cap cavalier_f64_reoffset 4
