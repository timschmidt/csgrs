#!/usr/bin/env bash
# Exercise the report driver in an isolated crate with a compiler stand-in.
# This fixture checks file ownership and publication, without timing a solver.
set -euo pipefail
driver="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/run_cgal_quadratic.sh"
scratch="$(mktemp -d)"
trap 'rm -rf -- "$scratch"' EXIT
competitors="$scratch/crate/benches/competitors"
export TMPDIR="$scratch/tmp"
export CXX="$scratch/compiler"
mkdir -p "$competitors" "$TMPDIR"
cp "$driver" "$competitors/"
cat > "$CXX" <<'COMPILER'
#!/usr/bin/env bash
set -euo pipefail
while [[ "$1" != -o ]]; do shift; done
binary="$2"
cat > "$binary" <<'PROBE'
#!/usr/bin/env bash
echo 'competitor_exact_quadratic_roots/cgal cgal=fixture median_ns=13 p05_ns=12 p95_ns=15 checksum=1020000'
PROBE
chmod +x "$binary"
exit "${COMPILER_STATUS:-0}"
COMPILER
chmod +x "$CXX"
report="$scratch/crate/cgal_quadratic_benchmarks.md"
printf 'prior result\n' > "$report"
if COMPILER_STATUS=1 bash "$competitors/run_cgal_quadratic.sh" >/dev/null; then
    echo 'failed compilation unexpectedly published a result' >&2
    exit 1
fi
[[ "$(cat "$report")" == 'prior result' ]]
[[ -z "$(ls -A "$TMPDIR")" ]]
bash "$competitors/run_cgal_quadratic.sh" >/dev/null
tail -n 1 "$report" > "$scratch/row"
diff - "$scratch/row" <<'EXPECTED'
| `competitor_exact_quadratic_roots/cgal` | `fixture` | 13 ns | 12 ns | 15 ns | 1020000 |
EXPECTED
[[ -z "$(ls -A "$TMPDIR")" ]]
