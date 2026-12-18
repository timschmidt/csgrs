#!/usr/bin/env bash
set -euo pipefail

compiler="${CXX:-g++}"
competitor_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repository_root="$(cd -- "$competitor_dir/../.." && pwd)"
report_path="$repository_root/cgal_quadratic_benchmarks.md"

# Each invocation owns its binary, even when reports share a destination.
build_dir="$(mktemp -d "${TMPDIR:-/tmp}/hypersolve-cgal-quadratic.XXXXXXXX")"
binary="$build_dir/quadratic"
temporary_report=""
cleanup() {
  rm -rf -- "$build_dir"
  if [[ -n "$temporary_report" ]]; then
    rm -f -- "$temporary_report"
  fi
}
trap cleanup EXIT

"${compiler}" \
  -O3 \
  -DNDEBUG \
  -std=c++17 \
  "$competitor_dir/cgal_quadratic.cpp" \
  -o "${binary}" \
  -lmpfr \
  -lgmpxx \
  -lgmp

# Accept only the single record produced by the fixed 51 x 10,000 solves.
# Preserve the printed precision in Markdown and reject partial or extra rows.
"${binary}" > "$build_dir/result"
python3 - "$build_dir/result" > "$build_dir/row" <<'PY'
import math
from pathlib import Path
import re
import sys

number = r"([0-9]+(?:\.[0-9]+)?(?:e[+-]?[0-9]+)?)"
row = re.fullmatch(
    r"(competitor_exact_quadratic_roots/cgal) cgal=([A-Za-z0-9._+-]+) "
    rf"median_ns={number} p05_ns={number} p95_ns={number} checksum=(1020000)\n",
    Path(sys.argv[1]).read_bytes().decode("ascii"),
)
if not row:
    sys.exit("invalid CGAL quadratic benchmark record or root count")
name, version, median, low, high, checksum = row.groups()
if not 0 < float(low) <= float(median) <= float(high) < math.inf:
    sys.exit("expected finite positive p05 <= median <= p95")
print(f"| `{name}` | `{version}` | {median} ns | {low} ns | {high} ns | {checksum} |")
PY
cat "$build_dir/result"

temporary_report="$(mktemp "$repository_root/.cgal-quadratic-report.XXXXXX")"
{
  cat <<'HEADER'
# Hypersolve CGAL Exact Quadratic Comparison

Generated automatically by `benches/competitors/run_cgal_quadratic.sh`. The harness constructs both exact irrational roots of `x^2 - 2` with CGAL/Gmpq.

| Benchmark | CGAL | Median | p05 | p95 | Checksum |
| --- | --- | ---: | ---: | ---: | ---: |
HEADER
  cat "$build_dir/row"
} > "$temporary_report"
mv -- "$temporary_report" "$report_path"
temporary_report=""
printf 'updated %s\n' "$report_path"
