#!/usr/bin/env bash
# Exercise Cargo's target-directory resolution from both crate working directories.
set -euo pipefail

runner="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/bench-reports.sh"
scratch="$(mktemp -d)"
trap 'rm -rf -- "$scratch"' EXIT
root="$scratch/workspace"
mkdir -p "$root/scripts" "$scratch/bin"
cp "$runner" "$root/scripts/"
cat > "$root/Cargo.toml" <<'TOML'
[workspace]
members = ["crates/hyperreal", "crates/hypertri"]
resolver = "2"
TOML
for crate in hyperreal hypertri; do
  mkdir -p "$root/crates/$crate/src"
  cat > "$root/crates/$crate/Cargo.toml" <<TOML
[package]
name = "$crate"
version = "0.1.0"
edition = "2021"
TOML
  touch "$root/crates/$crate/src/lib.rs"
done

# Query the real Cargo resolver at each bench invocation without running timings.
export BENCH_TEST_CARGO
BENCH_TEST_CARGO="$(command -v cargo)"
cat > "$scratch/bin/cargo" <<'SH'
#!/usr/bin/env bash
set -euo pipefail
[[ "$1" == bench ]]
actual="$("$BENCH_TEST_CARGO" metadata --offline --no-deps --format-version 1 | jq -r .target_directory)"
if [[ "$actual" != "$BENCH_TEST_TARGET" || "$CRITERION_HOME" != "$BENCH_TEST_TARGET/criterion-${PWD##*/}" ]]; then
  echo "unexpected build or report destination in $PWD: $actual, $CRITERION_HOME" >&2
  exit 1
fi
echo "${PWD##*/}" >> "$BENCH_TEST_CALLS"
SH
chmod +x "$scratch/bin/cargo"
export PATH="$scratch/bin:$PATH" BENCH_TEST_CALLS="$scratch/calls"
for target in 'relative build' "$scratch/absolute build"; do
  export CARGO_TARGET_DIR="$target" BENCH_TEST_TARGET="$target"
  if [[ "$target" != /* ]]; then
    BENCH_TEST_TARGET="$root/$target"
  fi
  : > "$BENCH_TEST_CALLS"
  bash "$root/scripts/bench-reports.sh" hyperreal hypertri
  for crate in hyperreal hypertri; do
    grep -qx "$crate" "$BENCH_TEST_CALLS"
  done
done
