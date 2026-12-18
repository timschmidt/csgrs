#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_dir}"

run_matrix() {
    local expected_f32="$1"
    local expected_exact_clone="$2"
    shift 2
    # F64 views are cached in every build. Report the optional Cargo switches.
    local features=(--no-default-features "$@")
    echo "Representation configuration: ${features[*]}"
    HYPERREAL_EXPECT_F32_CACHE="${expected_f32}" \
        HYPERREAL_EXPECT_EXACT_CLONE_CACHE="${expected_exact_clone}" \
        cargo test "${features[@]}" --test real_representations \
            --test inverse_isometric_latitude --test negative_exp_tail --quiet
}

run_matrix absent absent
run_matrix present present --features cached-f32-approx
run_matrix absent present --features cached-f64-approx
run_matrix present present \
    --features cached-f32-approx,cached-f64-approx
run_matrix present present --all-features
