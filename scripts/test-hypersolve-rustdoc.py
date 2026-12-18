#!/usr/bin/env python3
"""Check Hypersolve private JSON against public Rustdoc HTML from the same build."""

import argparse
import json
from pathlib import Path
import re

from check_rustdoc_html import check_introduction, export_errors, item_filename
from check_rustdoc_items import diagnostics, item_coverage


def linked_exports(report, pages, items, modules):
    """Match each root link to the public import path, including renamed sketch modules."""
    listing = (pages / "index.html").read_text()
    links = dict(re.findall(
        r'<dt id="reexport\.(\w+)"><code>pub use [^<]*<a [^>]*href="([^"]+)"', listing
    ))
    if not links:
        yield f"{pages}: no root re-export links found"
    for item in items:
        binding = item["inner"].get("use")
        if not binding or binding["is_glob"] or item["visibility"] != "public":
            continue
        # Public paths can pass through an inlined alias of a private definition.
        # The compiler's defining path would lead to a nonexistent public page.
        *parts, target = binding["source"].split("::")
        if not parts or parts[0] not in modules:
            continue
        name = binding["name"]
        kind = report["paths"][str(binding["id"])]["kind"]
        if kind == "module":
            path = Path(*parts, target, "index.html")
        else:
            path = Path(*parts, item_filename(kind, target))
        if links.pop(name, None) != path.as_posix():
            yield f"{name}: expected root re-export link to {path}"
        page = pages / path
        if not page.is_file():
            yield f"{name}: missing {page}"
        elif error := check_introduction(page):
            yield error
    for name in links:
        yield f"{name}: unexpected root re-export link"


def check(report, pages):
    """Require binding docs and separate first paragraphs for each inlined summary."""
    coverage = item_coverage(report, set())
    if coverage["crate"] != "hypersolve":
        raise ValueError("expected the Hypersolve library inventory")
    coverage["missing"] = [
        row for row in coverage["missing"] if row["role"] != "derived trait member"
    ]
    yield from diagnostics(coverage)
    for row in coverage["unnamed_reexports"]:
        if not row["documented"]:
            yield f"{row['source']}:{row['line']}: undocumented {row['role']} export"

    index = report["index"]
    root = index[str(report["root"])]
    items = [index[str(key)] for key in root["inner"]["module"]["items"]]
    modules = {
        item["name"]: item for item in items
        if item["visibility"] == "public" and "module" in item["inner"]
    }
    yield from linked_exports(report, pages, items, modules)
    yield from export_errors(report, pages, allow_links=True)
    for name, module in modules.items():
        members = (index[str(key)] for key in module["inner"]["module"]["items"])
        if any("use" in row["inner"] and row["visibility"] == "public" for row in members):
            yield from export_errors(report, pages / name, module)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("html", type=Path)
    args = parser.parse_args()
    errors = list(check(json.loads(args.inventory.read_text()), args.html))
    if errors:
        raise SystemExit("\n".join(errors))
