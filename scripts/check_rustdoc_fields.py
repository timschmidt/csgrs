#!/usr/bin/env python3
"""Check local field documentation in a private-items rustdoc JSON inventory.

Both named and tuple fields, including enum payloads, have the struct_field
item kind. Optional --source paths are exact span filenames from this inventory.
The check covers emitted items in the supplied build configuration. It does
not establish prose quality, macro or configuration completeness, or file review.
"""

import argparse
import json
from pathlib import Path
import sys


def field_coverage(report, sources):
    """Count selected local fields and return diagnostics for missing docs or source files."""
    if report["includes_private"] is not True:
        raise ValueError("build this inventory with --document-private-items")
    index = report["index"]
    local_crate = index[str(report["root"])]["crate_id"]
    seen = set()
    missing = []
    count = 0
    for item in index.values():
        if item["crate_id"] != local_crate:
            continue
        span = item.get("span") or {}
        source = span.get("filename")
        if sources and source not in sources:
            continue
        seen.add(source)
        if "struct_field" not in item["inner"]:
            continue
        count += 1
        if not (item["docs"] or "").strip():
            line = span["begin"][0] if span else "?"
            missing.append(f"{source or '<unknown>'}:{line}: undocumented field {item['name']}")
    missing.extend(f"source absent from local inventory: {path}" for path in sources - seen)
    return count, sorted(missing)


def main():
    """Read one compiler report and return failure for uncovered fields or invalid input."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("--source", action="append", default=[], metavar="PATH")
    args = parser.parse_args()
    try:
        with args.inventory.open(encoding="utf-8") as stream:
            count, diagnostics = field_coverage(json.load(stream), set(args.source))
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.exit(2, f"Invalid rustdoc inventory: {error}\n")
    for diagnostic in diagnostics:
        print(diagnostic, file=sys.stderr)
    print(f"Checked {count} local fields")
    return int(bool(diagnostics))


if __name__ == "__main__":
    sys.exit(main())
