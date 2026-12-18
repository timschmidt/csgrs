#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

run() {
  printf '\n==> %s\n' "$*"
  "$@"
}

# libFuzzer takes a signed integer. A parsed zero removes the time limit.
seconds=${RUN_FUZZ_SECONDS:-0}
if [[ ! "$seconds" =~ ^(0|[1-9][0-9]{0,9})$ ]] || (( seconds > 2147483647 )); then
  printf 'RUN_FUZZ_SECONDS must be 0 or a positive decimal integer up to 2147483647.\n' >&2
  exit 2
fi

run cargo test --locked --test adversarial
run cargo test --locked --test adversarial_deep
run cargo test --locked --test adversarial_extrusions
run cargo test --locked --test adversarial_stress
run cargo test --locked --test adversarial_fixtures
run cargo test --locked -p hyperspatial --test adversarial --test representations --test dispatch --test inverse --test oracles --test mercator --test projection_oracles --test projection_dispatch --test isometric_dispatch --test ellipsoidal_mercator --test ellipsoidal_dispatch --test transverse_mercator --test transverse_representations --test utm --test elliptic_representations

feature_sets=(
  "curve"
  "curve stl-io dxf-io obj-io ply-io amf-io gltf-io gerber-io metaballs sdf offset"
)

for features in "${feature_sets[@]}"; do
  run cargo check --locked --no-default-features --features "$features"
done

if [[ "$seconds" != "0" ]]; then
  run cargo check --manifest-path fuzz/Cargo.toml --locked
  cargo_fuzz=(cargo fuzz)
  if cargo +nightly fuzz --help >/dev/null 2>&1; then
    cargo_fuzz=(cargo +nightly fuzz)
  elif ! command -v cargo-fuzz >/dev/null 2>&1; then
    printf 'RUN_FUZZ_SECONDS was set, but cargo-fuzz is not installed.\n' >&2
    exit 1
  fi

  fuzz_targets=(
    fuzz_mesh_bytecode
    fuzz_curve_polygon_triangulate
    fuzz_obj_import
    fuzz_svg_import
    fuzz_gerber_import
    fuzz_dxf_import
    fuzz_transform_matrix
    fuzz_export_names
    fuzz_mesh_primitive_catalog
    fuzz_curve_shape_catalog
    fuzz_sdf_tpms
    fuzz_curve_extrude_revolve_sweep
    fuzz_mesh_polyhedron_constructor
    fuzz_mesh_boolean_pair
    fuzz_mesh_hypermesh_adapter
    fuzz_curve_boolean_pair
    fuzz_metaballs_boundary
    fuzz_part_blueprint
    fuzz_curve_revolve_solid
  )

  for target in "${fuzz_targets[@]}"; do
    run "${cargo_fuzz[@]}" run "$target" -- -max_total_time="$seconds"
  done
fi
