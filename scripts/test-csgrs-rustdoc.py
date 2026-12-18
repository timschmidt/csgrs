#!/usr/bin/env python3
"""Check one csgrs private Rustdoc JSON inventory and matching public HTML build."""

import argparse
import json
from pathlib import Path
import re

from check_rustdoc_html import check_introduction
from check_rustdoc_items import diagnostics, item_coverage


def check(report, html):
    """Require local prose, real repository guide references and distinct parts introductions."""
    coverage = item_coverage(report, set())
    if coverage["crate"] != "csgrs":
        raise ValueError("expected csgrs library JSON")
    # Generated members have a separate rendered-page audit.
    coverage["missing"] = [
        row for row in coverage["missing"] if row["role"] != "derived trait member"
    ]
    yield from diagnostics(coverage)
    for row in coverage["unnamed_reexports"]:
        if not row["documented"]:
            yield f"{row['source']}:{row['line']}: undocumented export of {row['target_path']}"

    index = report["index"]
    root = index[str(report["root"])]
    repo = Path(__file__).resolve().parents[1]
    for item in index.values():
        if item["crate_id"] != root["crate_id"]:
            continue
        # Inline guide filenames escape Rustdoc's broken-link lint.
        for guide in re.findall(r"`([\w./-]+\.md)`", item["docs"] or ""):
            if not (repo / guide).is_file():
                yield f"{item['name']}: missing repository guide {guide}"

    parts = next(index[str(key)] for key in root["inner"]["module"]["items"]
                 if index[str(key)]["name"] == "parts")
    checked = 0
    for key in parts["inner"]["module"]["items"]:
        item = index[str(key)]
        binding = item["inner"].get("use")
        if not binding or binding["is_glob"] or item["visibility"] != "public":
            continue
        # The parts modules are private, so Rustdoc inlines these exports.
        target = index[str(binding["id"])]
        kind = next(iter(target["inner"]))
        prefix = "fn" if kind == "function" else kind
        page = html / "parts" / f"{prefix}.{binding['name']}.html"
        if error := check_introduction(page):
            yield error
        checked += 1
    if not checked:
        yield "no inlined parts pages checked"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("html", type=Path)
    args = parser.parse_args()
    failures = list(check(json.loads(args.inventory.read_text()), args.html))
    if failures:
        raise SystemExit("\n".join(failures))
