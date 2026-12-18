#!/usr/bin/env python3
"""Compare private HyperDRC Rustdoc JSON with the matching public checks directory."""

import argparse
import json
from pathlib import Path

from check_rustdoc_html import export_errors
from check_rustdoc_items import diagnostics, item_coverage


def check(report, pages):
    """Require local descriptions and preserve the public checks of private modules."""
    coverage = item_coverage(report, set())
    if coverage["crate"] != "hyperdrc":
        raise ValueError("expected the HyperDRC library inventory")
    coverage["missing"] = [
        row for row in coverage["missing"] if row["role"] != "derived trait member"
    ]
    yield from diagnostics(coverage)

    index = report["index"]

    def members(module):
        """Resolve the module's own children, including private modules and use items."""
        return (index[str(key)] for key in module["inner"]["module"]["items"])

    root = index[str(report["root"])]
    checks, = (m for m in members(root) if m["name"] == "checks")
    sources = {"artifacts", "constraints", "excellon"}
    exports = {}
    for item in members(checks):
        binding = item["inner"].get("use")
        if not binding or item["visibility"] != "public":
            continue
        if binding["is_glob"]:
            name = binding["source"]
            if not (pages / name / "index.html").is_file():
                yield f"missing public module for checks::{name}::*"
        else:
            exports[binding["name"]] = binding["id"]

    for module in members(checks):
        if module["name"] not in sources or "module" not in module["inner"]:
            continue
        sources.remove(module["name"])
        for item in members(module):
            if item["visibility"] != "public":
                continue
            # stackup_readiness is itself an import. Match the function's ID.
            target = item["inner"].get("use", item)
            name = target["name"]
            if target["id"] is None or exports.get(name) != target["id"]:
                yield f"missing named export of {module['name']}::{name} in checks"
    for name in sorted(sources):
        yield f"missing checks source module {name}"
    yield from export_errors(report, pages, checks)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("checks", type=Path, help="public hyperdrc/checks directory")
    args = parser.parse_args()
    errors = list(check(json.loads(args.inventory.read_text()), args.checks))
    if errors:
        raise SystemExit("\n".join(errors))
