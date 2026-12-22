#!/usr/bin/env python3
"""Compare a private Hypermesh Rustdoc inventory with matching public HTML."""

import argparse
import json
from pathlib import Path

from check_rustdoc_html import export_errors
from check_rustdoc_items import diagnostics, item_coverage
from check_rustdoc_links import check_crate


def check(report, pages):
    """Check authored declarations, inlined introductions and local link destinations.

    Public modules such as bvh keep their own pages. Rustdoc inlines items
    from private modules and some dependencies into the crate root instead.
    The separate rendered-member check covers compiler-generated methods.
    """
    coverage = item_coverage(report, set())
    if coverage["crate"] != "hypermesh":
        raise ValueError("expected the Hypermesh library inventory")
    coverage["missing"] = [
        row for row in coverage["missing"] if row["role"] != "derived trait member"
    ]
    yield from diagnostics(coverage)
    yield from export_errors(report, pages, allow_links=True)
    _, link_errors = check_crate(pages)
    yield from link_errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("html", type=Path)
    args = parser.parse_args()
    failures = list(check(json.loads(args.inventory.read_text()), args.html))
    if failures:
        raise SystemExit("\n".join(failures))
