#!/usr/bin/env python3
"""Check Hyperreal's private JSON and inlined public introductions from the same build."""

import argparse
import json
import re
from pathlib import Path

from check_rustdoc_html import Introduction
from check_rustdoc_items import diagnostics, item_coverage


def check(report, pages):
    """Check authored prose and keep nested export notes out of the public summaries."""
    coverage = item_coverage(report, set())
    if coverage["crate"] != "hyperreal":
        raise ValueError("expected the Hyperreal library inventory")
    coverage["missing"] = [
        row for row in coverage["missing"] if row["role"] != "derived trait member"
    ]
    yield from diagnostics(coverage)
    for row in coverage["unnamed_reexports"]:
        if not row["documented"]:
            yield f"{row['source']}:{row['line']}: undocumented {row['role']} export"

    index = report["index"]
    root = index[str(report["root"])]
    # The exponent selector passes through an intermediate use and a glob.
    # Rustdoc previously repeated the intermediate sentence at all three levels.
    forwarding = [
        item["docs"] for item in index.values()
        if isinstance(item["inner"], dict)
        and item["inner"].get("use", {}).get("source") == "scientific::ScientificCase"
        and item["crate_id"] == root["crate_id"]
    ]
    if len(forwarding) != 1 or not forwarding[0]:
        yield "missing scientific format forwarding documentation"
    else:
        page = pages / "enum.ScientificCase.html"
        body = re.search(r'<details [^>]*\btop-doc\b[^>]*>(.*?)</details>', page.read_text(), re.S)
        if not body or body[1].count(forwarding[0].strip()) != 1:
            yield f"{page}: expected the intermediate format description exactly once"

    checked = 0
    for key in root["inner"]["module"]["items"]:
        item = index[str(key)]
        binding = item["inner"].get("use")
        if not binding or item["visibility"] != "public" or binding["is_glob"]:
            continue
        name = binding["name"]
        target = index[str(binding["id"])]
        kind = next(iter(target["inner"]))
        prefix = "fn" if kind == "function" else kind
        page = pages / f"{prefix}.{name}.html"
        # Root introductions are plain sentences. A missing paragraph break
        # lets Rustdoc append intermediate glob prose and the definition.
        summary = (item["docs"] or "").strip().split("\n\n", 1)[0]
        intro = Introduction()
        intro.feed(page.read_text())
        intro.close()
        if not summary or summary.split() != "".join(intro.text).split():
            yield f"{page}: expected only the root export summary in the first paragraph"
        checked += 1
    if not checked:
        yield "no public re-export introductions checked"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("html", type=Path)
    args = parser.parse_args()
    errors = list(check(json.loads(args.inventory.read_text()), args.html))
    if errors:
        raise SystemExit("\n".join(errors))
