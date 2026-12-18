#!/usr/bin/env python3
"""Check the HTML directory containing HyperBREP's Rustdoc index.

Grouped exports through private modules can repeat introductory text even
when the JSON inventory contains just one copy of each source paragraph.
"""

import argparse
import json
from pathlib import Path

from check_rustdoc_html import check_introduction, item_filename
from check_rustdoc_items import diagnostics, item_coverage


def check(root):
    """Require the nested geometry and limit exports and check every root struct and enum."""
    required = {
        "AffineCurveGeometry", "ArchiveLimitExceeded", "ArchiveLimits", "ArchiveResource",
        "Axis", "CircularArcGeometry", "ConeBranch", "ConeGeometry", "ConicalRevolution",
        "ConicalRevolutionChart", "CurveCurveIntersection", "CurveCurveOverlap",
        "CurveCurvePoint", "CylinderGeometry", "GeometricPoint3", "GeometricVector3",
        "NurbsCurveGeometry", "PlanarCurveGeometry", "RationalBezierCurveGeometry",
        "RotationCurveGeometry", "TensorCurveGeometry", "TorusGeometry", "TranslationCurveGeometry",
    }
    errors = []
    for pattern in ("struct.*.html", "enum.*.html"):
        for page in sorted(root.glob(pattern)):
            required.discard(page.stem.split(".", 1)[1])
            if error := check_introduction(page):
                errors.append(error)
    errors.extend(f"missing root page for {name}" for name in sorted(required))
    return errors


def check_bindings(report, pages):
    """Verify ownership forwarding by target ID and compare the public introductions."""
    coverage = item_coverage(report, set())
    if coverage["crate"] != "hyperbrep":
        raise ValueError("expected the HyperBREP library inventory")
    coverage["missing"] = [
        row for row in coverage["missing"] if row["role"] != "derived trait member"
    ]
    yield from diagnostics(coverage)
    index = report["index"]

    def members(module):
        """Resolve direct declarations and imports without traversing impls."""
        return (index[str(key)] for key in module["inner"]["module"]["items"])

    root = index[str(report["root"])]
    owner, = (item for item in members(root) if item["name"] == "ownership")
    # The ownership module forwards public items from four private submodules.
    # A new generated key or reference must remain reachable at the crate root.
    expected = {}
    for item in members(owner):
        if item["visibility"] != "public":
            continue
        binding = item["inner"].get("use")
        if binding and binding["is_glob"]:
            for child in members(index[str(binding["id"])]):
                if child["visibility"] == "public":
                    expected[child["name"]] = child["id"]
        else:
            target = binding or item
            expected[target["name"]] = target["id"]

    for item in members(root):
        binding = item["inner"].get("use")
        if not binding or binding["is_glob"] or item["visibility"] != "public":
            continue
        name = binding["name"]
        if name in expected and expected[name] == binding["id"]:
            del expected[name]
        if not binding["source"].startswith(("ownership::", "topology::")):
            continue
        kind = report["paths"][str(binding["id"])]["kind"]
        if kind == "module":
            continue
        if error := check_introduction(pages / item_filename(kind, name), item["docs"] or ""):
            yield error
    for name in sorted(expected):
        yield f"missing named root export of ownership::{name}"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("html", type=Path)
    parser.add_argument("--inventory", type=Path, help="matching private Rustdoc JSON")
    args = parser.parse_args()
    failures = check(args.html)
    if args.inventory:
        failures.extend(check_bindings(json.loads(args.inventory.read_text()), args.html))
    if failures:
        raise SystemExit("\n".join(failures))
