#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

run() {
  printf '\n==> %s\n' "$*"
  "$@"
}

run cargo test --locked --test adversarial
run cargo test --locked --test adversarial_deep
run cargo test --locked --test adversarial_extrusions
run cargo test --locked --test adversarial_stress
run cargo test --locked --test adversarial_fixtures
run cargo test --locked --doc
