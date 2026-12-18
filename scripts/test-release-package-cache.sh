#!/usr/bin/env bash
# Repeated package verification must consume a changed dependency's archive,
# even when its version and the compiler target directory are unchanged.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${root}/scripts/release-package-cache.sh"
cargo_command=(cargo)
if [[ -n "${1:-}" ]]; then cargo_command+=("$1"); fi
work="$(mktemp -d "${TMPDIR:-/tmp}/csgrs-package-cache-test.XXXXXX")"
base="$(release_target_directory "${root}/target")"
mkdir -p "${base}"
build="$(mktemp -d "${base}/package-cache-test.XXXXXX")"
trap 'rm -rf "${work}" "${build}"' EXIT
(
  cd "${work}"
  relative_target="$(CARGO_TARGET_DIR='build output' release_target_directory "${root}/target")"
  mkdir -p consumer
  cd consumer
  [[ "${relative_target}" == "${PWD%/consumer}/build output" ]]
)
# Match the Cargo disambiguator, not every directory beginning with a crate name.
cache="${work}/owned builds"
hash=0123456789abcdef
for profile in debug consumer/release ffi/debug; do
  path="${cache}/${profile}"
  mkdir -p "${path}/.fingerprint/hyperlattice-${hash}" \
    "${path}/.fingerprint/hyperlattice-interval-${hash}" \
    "${path}/build/hyperlattice/${hash}/fingerprint" "${path}/build/hyperlattice/notes" \
    "${path}/build/hyperlattice-interval/${hash}" \
    "${path}/build/hyperlattice-${hash}" "${path}/build/hyperlattice-notes" "${path}/deps"
  touch "${path}/deps/libhyperlattice-${hash}.rlib" "${path}/deps/hyperlattice-${hash}.d" \
    "${path}/deps/hyperlattice-notes" "${path}/deps/libhyperlattice-${hash}.txt"
done
clear_release_package_builds "${cache}" hyperlattice
failed=0
for profile in debug consumer/release ffi/debug; do
  path="${cache}/${profile}"
  for missing in "build/hyperlattice/${hash}" \
                 ".fingerprint/hyperlattice-${hash}" "build/hyperlattice-${hash}" \
                 "deps/libhyperlattice-${hash}.rlib" "deps/hyperlattice-${hash}.d"; do
    if [[ -e "${path}/${missing}" ]]; then echo "stale: ${profile}/${missing}"; failed=1; fi
  done
  for kept in "build/hyperlattice/notes" "build/hyperlattice-interval/${hash}" \
              ".fingerprint/hyperlattice-interval-${hash}" build/hyperlattice-notes \
              deps/hyperlattice-notes "deps/libhyperlattice-${hash}.txt"; do
    if [[ ! -e "${path}/${kept}" ]]; then echo "lost: ${profile}/${kept}"; failed=1; fi
  done
done

# A linked cache directory may point to a different build. Never follow it to clear files.
mkdir -p "${work}/outside" "${cache}/release"
marker="${work}/outside/libhyperlattice-${hash}.rlib"
touch "${marker}"
ln -s "${work}/outside" "${cache}/release/deps"
if clear_release_package_builds "${cache}" hyperlattice; then
  echo 'accepted a linked dependency directory'
  failed=1
fi
if [[ ! -f "${marker}" ]]; then echo 'lost: other build'; failed=1; fi
unlink "${cache}/release/deps"
mkdir -p "${cache}/ffi/release/build" "${work}/outside/${hash}"
ln -s "${work}/outside" "${cache}/ffi/release/build/hyperlattice"
first="${cache}/debug/deps/libhyperlattice-${hash}.rlib"
touch "${first}"
if clear_release_package_builds "${cache}" hyperlattice; then
  echo 'accepted a linked package directory'
  failed=1
fi
if [[ ! -f "${first}" || ! -d "${work}/outside/${hash}" ]]; then
  echo 'lost: cleanup started before checking every profile'
  failed=1
fi
if (( failed )); then exit 1; fi
echo 'package-cache ownership passed'

mkdir -p "${work}/child/src" "${work}/parent/src" "${work}/baseline-home"
cat > "${work}/Cargo.toml" <<'TOML'
[workspace]
members = ["child", "parent"]
resolver = "3"
TOML
for package in child parent; do
  cat > "${work}/${package}/Cargo.toml" <<TOML
[package]
name = "csgrs-release-cache-${package}-fixture"
version = "0.1.0"
edition = "2024"
license = "MIT"
description = "Local package-cache acceptance fixture"
repository = "https://github.com/timschmidt/csgrs"
TOML
done
cat >> "${work}/parent/Cargo.toml" <<'TOML'
[dependencies]
child = { package = "csgrs-release-cache-child-fixture", version = "0.1.0", path = "../child" }
TOML
echo 'pub fn original() -> u32 { 41 }' > "${work}/child/src/lib.rs"
echo 'pub fn value() -> u32 { child::original() }' > "${work}/parent/src/lib.rs"
package_args=(package --locked -p csgrs-release-cache-child-fixture -p csgrs-release-cache-parent-fixture)
fixture_crates=(csgrs-release-cache-child-fixture csgrs-release-cache-parent-fixture)
(
  cd "${work}"
  CARGO_HOME="${work}/baseline-home" "${cargo_command[@]}" generate-lockfile --offline
  CARGO_HOME="${work}/baseline-home" CARGO_TARGET_DIR="${build}" "${cargo_command[@]}" "${package_args[@]}"
)

# The archive must be in the directory that the stale-build control clears.
test -f "${build}/package/csgrs-release-cache-child-fixture-0.1.0.crate"

# This new symbol independently witnesses consumption of the new archive.
echo 'pub fn original() -> u32 { 41 } pub fn newly_added() -> u32 { 43 }' > "${work}/child/src/lib.rs"
echo 'pub fn value() -> u32 { child::newly_added() }' > "${work}/parent/src/lib.rs"
clear_release_package_builds "${build}" "${fixture_crates[@]}"
# Both Cargo layouts must lose the actual compiler fingerprints.
for package in "${fixture_crates[@]}"; do
  for entry in "${build}/debug/.fingerprint/${package}-"* "${build}/debug/build/${package}/"*; do
    if [[ -d "${entry}" ]]; then echo "stale package build: ${entry}" >&2; exit 1; fi
  done
done
if (
  cd "${work}"
  CARGO_HOME="${work}/baseline-home" CARGO_TARGET_DIR="${build}" "${cargo_command[@]}" "${package_args[@]}"
) > "${work}/stale.log" 2>&1; then
  echo 'negative control unexpectedly consumed the changed archive; update the Cargo cache witness' >&2
  exit 1
fi
if ! python3 - "${work}/stale.log" <<'PY'
from pathlib import Path
import sys
text = Path(sys.argv[1]).read_text()
assert 'E0425' in text and 'newly_added' in text, text
PY
then
  cat "${work}/stale.log" >&2
  exit 1
fi
echo 'negative control: cleared compiler artifacts still use stale synthetic-registry source'
clear_release_package_builds "${build}" "${fixture_crates[@]}"
CARGO_HOME="${work}/baseline-home" prepare_release_package_home "${work}/fresh-home"
(
  cd "${work}"
  CARGO_HOME="${work}/fresh-home" CARGO_TARGET_DIR="${build}" "${cargo_command[@]}" "${package_args[@]}"
)
echo 'package-cache acceptance passed'
