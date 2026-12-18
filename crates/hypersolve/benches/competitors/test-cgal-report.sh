#!/usr/bin/env bash
# Exercise the report driver in an isolated crate with a compiler stand-in.
# This fixture checks file ownership and publication, without timing a solver.
set -euo pipefail
driver="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/run_cgal_quadratic.sh"
scratch="$(mktemp -d)"
trap 'rm -rf -- "$scratch"' EXIT
competitors="$scratch/crate/benches/competitors"
export TMPDIR="$scratch/tmp"
valid='competitor_exact_quadratic_roots/cgal cgal=fixture median_ns=13 p05_ns=12 p95_ns=15 checksum=1020000'
export RESULT="$valid"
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
printf '%s\n' "$RESULT"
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
failures=0
for bad in \
    "${valid/competitor_exact_quadratic_roots/wrong}" \
    "${valid/fixture/invalid|version}" \
    "${valid/13/NaN}" "${valid/13/1e999}" "${valid/12/-1}" "${valid/12/0}" \
    "${valid/12/14}" "${valid/15/11}" "${valid/1020000/1000000}" \
    "$valid median_ns=14" "$valid extra=1" "$valid"$'\n'"$valid"; do
    printf 'prior result\n' > "$report"
    if RESULT="$bad" bash "$competitors/run_cgal_quadratic.sh" >/dev/null 2>&1 ||
       [[ "$(cat "$report")" != 'prior result' ]]; then
        printf 'invalid result accepted or published: %s\n' "$bad" >&2
        ((failures+=1))
    fi
    [[ -z "$(ls -A "$TMPDIR")" ]]
    ! compgen -G "$scratch/crate/.cgal-quadratic-report.*" >/dev/null || exit 1
done
((failures == 0))
bash "$competitors/run_cgal_quadratic.sh" >/dev/null
tail -n 1 "$report" > "$scratch/row"
diff - "$scratch/row" <<'EXPECTED'
| `competitor_exact_quadratic_roots/cgal` | `fixture` | 13 ns | 12 ns | 15 ns | 1020000 |
EXPECTED
[[ -z "$(ls -A "$TMPDIR")" ]]
