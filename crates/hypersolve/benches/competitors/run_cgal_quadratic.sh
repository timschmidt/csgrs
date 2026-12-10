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
  -lgmpxx \
  -lgmp

result="$("${binary}")"
printf '%s\n' "$result"

benchmark_id="${result%% *}"
cgal_version=""
median_ns=""
p05_ns=""
p95_ns=""
checksum=""
for field in $result; do
  case "$field" in
    cgal=*) cgal_version="${field#cgal=}" ;;
    median_ns=*) median_ns="${field#median_ns=}" ;;
    p05_ns=*) p05_ns="${field#p05_ns=}" ;;
    p95_ns=*) p95_ns="${field#p95_ns=}" ;;
    checksum=*) checksum="${field#checksum=}" ;;
  esac
done

if [[ -z "$cgal_version" || -z "$median_ns" || -z "$p05_ns" || -z "$p95_ns" || -z "$checksum" ]]; then
  echo "failed to parse CGAL benchmark output" >&2
  exit 1
fi

temporary_report="$(mktemp "$repository_root/.cgal-quadratic-report.XXXXXX")"
{
  cat <<'HEADER'
# Hypersolve CGAL Exact Quadratic Comparison

Generated automatically by `benches/competitors/run_cgal_quadratic.sh`. The harness constructs both exact irrational roots of `x^2 - 2` with CGAL/Gmpq.

| Benchmark | CGAL | Median | p05 | p95 | Checksum |
| --- | --- | ---: | ---: | ---: | ---: |
HEADER
  printf "| \`%s\` | \`%s\` | %s ns | %s ns | %s ns | %s |\n" \
    "$benchmark_id" "$cgal_version" "$median_ns" "$p05_ns" "$p95_ns" "$checksum"
} > "$temporary_report"
mv -- "$temporary_report" "$report_path"
temporary_report=""
printf 'updated %s\n' "$report_path"
