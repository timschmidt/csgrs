#!/usr/bin/env python3
"""Check private Rustdoc JSON for Criterion suites with a benches() entry point.

Pass one or more benchmark inventories, e.g. borrowed_ops.json and
grid_frame.json. Use the benchmark configuration and include private and
hidden items so both the runner and the shared catalogue exports are visible.
"""

import argparse
import json
from pathlib import Path

from check_rustdoc_items import diagnostics, item_coverage


def check(report):
    """Require both entry points and direct prose on the emitted non-derived items."""
    coverage = item_coverage(report, set())
    index = report["index"]
    root = index[str(report["root"])]
    functions = {
        item["name"]
        for key in root["inner"]["module"]["items"]
        if "function" in (item := index[str(key)])["inner"]
    }
    for name in sorted({"benches", "main"} - functions):
        yield f"missing root function {name}"
    coverage["missing"] = [
        row for row in coverage["missing"] if row["role"] != "derived trait member"
    ]
    yield from diagnostics(coverage)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventories", type=Path, nargs="+")
    args = parser.parse_args()
    errors = [
        f"{path}: {error}"
        for path in args.inventories
        for error in check(json.loads(path.read_bytes()))
    ]
    if errors:
        raise SystemExit("\n".join(errors))
