#!/usr/bin/env python3
"""Check finding encapsulation and public exports against private HyperDRC Rustdoc JSON."""

import argparse
import json
from pathlib import Path

from check_rustdoc_html import export_errors
from check_rustdoc_items import diagnostics, item_coverage


def native_check_errors(index, modules):
    """Check the public bindings, including aliases of private implementation modules."""
    expected = {
        "board": {"chassis_stitching_readiness": 3},
        "drill": {"drill_to_copper_clearance": 5},
        "layer": {
            "board_outline_self_intersection_readiness": 2,
            "board_outline_notch_readiness": 2,
            "board_outline_duplicate_readiness": 2,
            "board_outline_nesting_readiness": 2,
            "board_outline_cutout_clearance": 6,
            "paste_overhang_from_features": 6,
            "solder_mask_expansion_from_features": 6,
        },
    }
    for module in modules:
        name = module["name"]
        if name not in expected or "module" not in module["inner"]:
            continue
        required = expected.pop(name)
        bindings = {}
        for key in module["inner"]["module"]["items"]:
            item = index[str(key)]
            if item["visibility"] == "public":
                binding = item["inner"].get("use", item)
                bindings[binding["name"]] = index.get(str(binding["id"]), {})
        for function, arity in required.items():
            if function + "_with_grid" in bindings:
                yield f"redundant grid argument on {name}::{function}_with_grid"
            target = bindings.get(function, {}).get("inner", {}).get("function")
            if not target or len(target["sig"]["inputs"]) != arity:
                yield f"expected {arity} native inputs for {name}::{function}"
    for name in sorted(expected):
        yield f"missing native checks module {name}"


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
    # Direct writes can detach findings from summaries, coverage or waiver IDs.
    for module_name, type_name in (
        ("report", "Report"),
        ("report", "Violation"),
        ("readiness", "FindingSink"),
    ):
        module, = (m for m in members(root) if m["name"] == module_name)
        owner, = (m for m in members(module) if m["name"] == type_name)
        for key in owner["inner"]["struct"]["kind"]["plain"]["fields"]:
            field = index[str(key)]
            if field["visibility"] == "public":
                yield f"externally writable finding field {type_name}::{field['name']}"

    checks, = (m for m in members(root) if m["name"] == "checks")
    yield from native_check_errors(index, members(checks))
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
