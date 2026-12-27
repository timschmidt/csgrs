#!/usr/bin/env python3
"""Check local field documentation in a private-items rustdoc JSON inventory.

Both named and tuple fields, including enum payloads, have the struct_field
item kind. Optional --source paths are exact span filenames from this inventory.
Build with --document-hidden-items as well as --document-private-items.
Stripped or unresolved local payload references invalidate the inventory
before source selection. The check covers emitted items in the supplied
build configuration. It does not establish prose quality, macro or
configuration completeness, or file review.
"""

import argparse
import json
from pathlib import Path
import sys

from check_rustdoc_items import diagnostics, item_coverage


def field_coverage(report, sources):
    """Count selected local fields and return diagnostics for missing docs or source files."""
    coverage = item_coverage(report, sources, fields_only=True)
    count = sum(row["total"] for row in coverage["groups"])
    return count, sorted(diagnostics(coverage, fields_only=True))


def main():
    """Read one compiler report and return failure for uncovered fields or invalid input."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("--source", action="append", default=[], metavar="PATH")
    args = parser.parse_args()
    try:
        with args.inventory.open(encoding="utf-8") as stream:
            count, diagnostics = field_coverage(json.load(stream), set(args.source))
    except (OSError, LookupError, TypeError, ValueError, AttributeError) as error:
        parser.exit(2, f"Invalid rustdoc inventory: {error}\n")
    for diagnostic in diagnostics:
        print(diagnostic, file=sys.stderr)
    print(f"Checked {count} local fields")
    return int(bool(diagnostics))


if __name__ == "__main__":
    sys.exit(main())
