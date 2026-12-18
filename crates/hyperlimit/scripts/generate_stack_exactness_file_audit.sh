#!/usr/bin/env bash
# Build a fresh pending checklist on stdout. The historical review stays separate.
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
exec python3 -B "$root/scripts/stack_exactness_audit.py"
