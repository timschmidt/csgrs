#!/usr/bin/env bash
# Exercise the shared reporter with real Cargo depfiles and LLVM objects.
set -euo pipefail

tool=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
crate_dir="$scratch/work tree/fixture"
mkdir -p "$crate_dir/src/nested" "$crate_dir/tests"
cat > "$crate_dir/Cargo.toml" <<'TOML'
[workspace]

[package]
name = "fixture"
version = "0.0.0"
edition = "2021"
TOML
cat > "$crate_dir/src/lib.rs" <<'RS'
//! Fixture with a missed library function after a unit-test module.
#![deny(missing_docs)]
/// Covered by the ordinary integration harness.
pub fn before() -> u32 { 1 }
/// Exercise a test-only module inside an otherwise eligible file.
#[cfg(test)]
mod checks {
    /// Counts only as a test definition.
    #[test] fn inside() { assert_eq!(super::before(), 1); }
}
/// The gate must retain this uncalled definition.
pub fn after() -> u32 { 2 }
RS
# Keep the BOM as literal bytes without adding it to this shell script.
printf '\357\273\277#[doc = "This test hit is excluded."] #[test] fn check_part() {}\n' > "$crate_dir/src/part.rs"
cat >> "$crate_dir/src/part.rs" <<'RS'
/// LLVM records the spelling in the path attribute for this missed function.
pub fn missed() -> u32 { 3 }
RS
# Multiple requested sources do not guarantee a filename heading in LLVM text.
touch "$crate_dir/src/unmapped.rs"
cat > "$crate_dir/tests/uses_library.rs" <<'RS'
//! Link the ordinary library and execute its first function.
/// Leave the second function unexecuted.
#[test] fn covered() { assert_eq!(fixture::before(), 1); }
RS
cat > "$crate_dir/tests/empty.rs" <<'RS'
//! Empty harness without instrumented functions.
RS
cargo generate-lockfile --manifest-path "$crate_dir/Cargo.toml"
cache_dir="$scratch/shared cache"
export CARGO_TARGET_DIR=$cache_dir
# Each run owns its profile-cleanup trap in the subshell. Separate invocations
# must preserve unrelated files and propagate both build and gate failures.
run() (
    # shellcheck source=../report.sh
    source "$tool/report.sh"
    run_configuration fixture fixture --lib --tests "${@:2}"
    finish_coverage "$1"
)
mkdir -p "$cache_dir"
touch "$cache_dir/foreign.profraw"
run 50 > "$scratch/success"
report_root="$cache_dir/coverage-reports/fixture"
test -s "$report_root/html/index.html"
test -s "$report_root/coverage.txt"
grep -Eq '^TOTAL +2 +1 +1 +50.00%$' "$scratch/success"

# Bash disables errexit throughout functions invoked in conditional position.
# Invoke each expected failure in a fresh shell execution context instead.
set +e
( set -e; run 51 ) > "$scratch/gate" 2>&1
gate_status=$?
( set -e; run 0 --features missing_feature ) > "$scratch/build" 2>&1
build_status=$?
set -e
test "$gate_status" -ne 0
grep -Fq 'below required' "$scratch/gate"
test "$build_status" -ne 0
grep -Fq 'missing_feature' "$scratch/build"
cat >> "$crate_dir/src/lib.rs" <<'RS'
/// Load the missed function through a noncanonical source spelling.
#[path = "nested/../part.rs"] pub mod part;
RS
run 33 > "$scratch/aliased"
grep -Eq '^src/part.rs +1 +0 +1 +0.00%$' "$scratch/aliased"
grep -Eq '^TOTAL +3 +1 +2 +33.33%$' "$scratch/aliased"
grep -Fq 'pub fn missed' "$report_root/coverage.txt"
# Dep-info and LLVM may both retain the logical crate root.
mv "$crate_dir/src/lib.rs" "$crate_dir/src/root.rs"
ln -s root.rs "$crate_dir/src/lib.rs"
run 33 > "$scratch/symlink"
grep -Eq '^src/root.rs +2 +1 +1 +50.00%$' "$scratch/symlink"
grep -Eq '^TOTAL +3 +1 +2 +33.33%$' "$scratch/symlink"
# A compiler error must survive cleanup of the JSON artifact stream. A
# Cargo argument error alone never reaches the compiler.
cat >> "$crate_dir/src/lib.rs" <<'RS'
#[cfg(test)]
compile_error!("intentional coverage fixture compilation failure");
RS
set +e
( set -e; run 0 ) > "$scratch/compiler" 2>&1
compiler_status=$?
set -e
test "$compiler_status" -ne 0
grep -Fq 'error: intentional coverage fixture compilation failure' "$scratch/compiler" || {
    cat "$scratch/compiler" >&2
    exit 1
}
test -f "$cache_dir/foreign.profraw"
test -z "$(find "$report_root" -maxdepth 1 -name '.profiles.*' -print -quit)"
