#!/usr/bin/env bash
# Shared cache boundaries for package verification and its acceptance test.

# Resolve the build destination before Cargo runs in an extracted package or consumer.
release_target_directory() {
  local directory="${CARGO_TARGET_DIR:-$1}"
  if [[ "${directory}" != /* ]]; then directory="${PWD}/${directory}"; fi
  printf '%s\n' "${directory}"
}

# Clear only the requested Cargo packages. Check every parent directory
# before removing anything so a linked subdirectory cannot redirect cleanup.
clear_release_package_builds() {
  local release_target="$1"
  shift
  local build_path profile directory crate_name prefix entry
  local -a profiles=() directories=()
  for build_path in "${release_target}" "${release_target}/consumer" "${release_target}/ffi"; do
    directories+=("${build_path}")
    profiles+=("${build_path}/debug" "${build_path}/release")
  done
  for profile in "${profiles[@]}"; do
    directories+=("${profile}" "${profile}"/{.fingerprint,build,deps})
    for crate_name in "$@"; do
      directories+=("${profile}/build/${crate_name}")
    done
  done
  for directory in "${directories[@]}"; do
    if [[ -L "${directory}" ]]; then
      echo "refusing to clear linked package directory: ${directory}" >&2
      return 1
    fi
  done
  for profile in "${profiles[@]}"; do
    for crate_name in "$@"; do
      # Cargo 1.100 nests fingerprints and outputs under build/name/hash.
      # Older layouts use separate name-hash directories and deps files.
      for prefix in "${profile}/.fingerprint/${crate_name}-" \
                    "${profile}/build/${crate_name}-" "${profile}/build/${crate_name}/"; do
        for entry in "${prefix}"*; do
          [[ "${entry#"${prefix}"}" =~ ^[0-9a-f]{16}$ ]] || continue
          rm -rf -- "${entry}"
        done
      done
      # Cargo normalizes hyphens to underscores in the crate's file names.
      for prefix in "${profile}/deps/"{,lib}"${crate_name//-/_}-"; do
        for entry in "${prefix}"*; do
          [[ "${entry#"${prefix}"}" =~ ^[0-9a-f]{16}(\.(d|rlib|rmeta|so|dylib|a|dll|lib|exe|pdb))?$ ]] || continue
          rm -f -- "${entry}"
        done
      done
    done
  done
}

# Create a new verification home without importing synthetic registry entries.
prepare_release_package_home() {
  local destination="$1"
  local shared_cargo_home="${CARGO_HOME:-${HOME}/.cargo}"
  local cache_kind cached
  if [[ -e "${destination}" ]]; then
    echo "package verification requires a fresh Cargo home: ${destination}" >&2
    return 1
  fi
  if [[ -d "${shared_cargo_home}" ]]; then
    shared_cargo_home="$(cd "${shared_cargo_home}" && pwd)"
  fi
  for cache_kind in index cache src; do
    mkdir -p "${destination}/registry/${cache_kind}"
    # Share public crates.io caches only. Cargo's synthetic package registry
    # uses other directory names; its same-version sources must start fresh.
    for cached in "${shared_cargo_home}/registry/${cache_kind}/"index.crates.io-* \
      "${shared_cargo_home}/registry/${cache_kind}/github.com-1ecc6299db9ec823"; do
      [[ -d "${cached}" ]] || continue
      ln -s "${cached}" "${destination}/registry/${cache_kind}/${cached##*/}"
    done
  done
}
