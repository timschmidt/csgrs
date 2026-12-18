#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

run() {
  printf '\n==> %s\n' "$*"
  "$@"
}

run bash scripts/adversarial-medium.sh

if command -v cargo-fuzz >/dev/null 2>&1; then
  RUN_FUZZ_SECONDS="${RUN_FUZZ_SECONDS:-30}" run bash scripts/adversarial.sh
elif [[ "${RUN_FUZZ_SECONDS:-0}" != "0" ]]; then
  printf 'RUN_FUZZ_SECONDS was set, but cargo-fuzz is not installed.\n' >&2
  exit 1
else
  printf '\n==> skipping cargo-fuzz campaigns because cargo-fuzz is not installed\n'
fi

# A rustup proxy can be present even when the component is unavailable.
if cargo miri --version >/dev/null 2>&1; then
  run cargo miri test --locked --lib
elif cargo +nightly miri --version >/dev/null 2>&1; then
  run cargo +nightly miri test --locked --lib
else
  printf '\n==> skipping Miri because neither selected nor nightly toolchain provides it\n'
fi

if [[ "${RUN_SANITIZERS:-0}" != "0" ]]; then
  # Cargo prefers encoded flags when present. Keep caller flags in their original channel.
  if [[ -n "${CARGO_ENCODED_RUSTFLAGS:-}" ]]; then
    export CARGO_ENCODED_RUSTFLAGS="$CARGO_ENCODED_RUSTFLAGS"$'\x1f''-Zsanitizer=address'
  else
    unset CARGO_ENCODED_RUSTFLAGS
    export RUSTFLAGS="${RUSTFLAGS:+$RUSTFLAGS }-Zsanitizer=address"
  fi
  run cargo +nightly test --locked --tests --target x86_64-unknown-linux-gnu
fi
