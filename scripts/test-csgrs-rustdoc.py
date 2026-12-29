#!/usr/bin/env python3
"""Check one csgrs private Rustdoc JSON inventory and matching public HTML build."""

import argparse
import json
from pathlib import Path
import re

from check_rustdoc_html import export_errors
from check_rustdoc_items import diagnostics, item_coverage
from document_rustdoc_generated import binding_version, documented_bindings, field_titles, field_type


def curve_exports(report, pages, curve, native):
    """Keep each public native definition available by its own name and summary."""
    index = report["index"]
    definitions = {
        key: index[str(key)]["name"] for key in native["inner"]["module"]["items"]
        if index[str(key)]["visibility"] == "public"
    }
    # The native modeling surface takes exact inputs and a single explicit
    # context. A display count here used to reject valid nets without sampling.
    expected = {
        "bezier_path": (["&[[Real; 2]]", "GeometryContext"], "CurvePath2"),
        "bezier_region": (["&[[Real; 2]]", "GeometryContext"], "CurveRegion2"),
        "bspline_path": (["&[[Real; 2]]", "usize", "GeometryContext"], "CurvePath2"),
    }
    titles = field_titles(report)
    for target, name in definitions.items():
        if name not in expected:
            continue
        inputs, carrier = expected[name]
        sig = index[str(target)]["inner"]["function"]["sig"]
        if [field_type(ty, titles, []) for _, ty in sig["inputs"]] != inputs:
            yield f"{name}: expected {inputs}"
        output = f"Result<GeometryOutcome<{carrier}>, ValidationError>"
        if not sig["output"] or field_type(sig["output"], titles, []) != output:
            yield f"{name}: expected {output}"
    for name in expected.keys() - set(definitions.values()):
        yield f"missing control-net constructor {name}"
    seen = set()
    summaries = set()
    for key in curve["inner"]["module"]["items"]:
        item = index[str(key)]
        binding = item["inner"].get("use")
        if not binding or item["visibility"] != "public":
            continue
        if binding["name"].endswith("_with_context") and binding["name"].removesuffix("_with_context") in expected:
            yield f"{binding['name']}: duplicate control-net constructor"
        target = binding["id"]
        if target not in definitions or binding["name"] != definitions[target]:
            continue
        seen.add(target)
        summary = (item["docs"] or "").strip().split("\n\n", 1)[0]
        if summary in summaries:
            yield f"{binding['name']}: repeated curve export summary"
        summaries.add(summary)
    for target in sorted(definitions.keys() - seen):
        yield f"missing named curve export for {definitions[target]}"
    yield from export_errors(report, pages, curve)


def check(report, html):
    """Require local prose, real repository guide references and distinct export introductions."""
    coverage = item_coverage(report, set())
    if coverage["crate"] != "csgrs":
        raise ValueError("expected csgrs library JSON")
    # Generated members have a separate rendered-page audit.
    coverage["missing"] = [
        row for row in coverage["missing"] if row["role"] != "derived trait member"
    ]
    yield from diagnostics(coverage)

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

    # Some root and adapter bindings link to their original public pages.
    yield from export_errors(report, html, allow_links=True)
    modules = {
        tuple(path["path"][1:]): index[key] for key, path in report["paths"].items()
        if path["crate_id"] == root["crate_id"] and path["kind"] == "module"
    }
    if ("wasm",) in modules:
        try:
            binding_version()
            # Exhaust the inventory to check the complete set of owners and members.
            list(documented_bindings(report))
        except ValueError as error:
            yield str(error)
    if ("curve",) in modules:
        yield from curve_exports(
            report, html / "curve", modules[("curve",)], modules[("curve", "native")]
        )
    for name in ("parts", "adapter"):
        yield from export_errors(report, html / name, modules[(name,)], allow_links=name == "adapter")
    for names in (("solid",), ("io", "svg")):
        module = modules.get(names)
        if module and any(
            "use" in index[str(key)]["inner"] and index[str(key)]["visibility"] == "public"
            for key in module["inner"]["module"]["items"]
        ):
            yield from export_errors(report, html.joinpath(*names), module)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("html", type=Path)
    args = parser.parse_args()
    failures = list(check(json.loads(args.inventory.read_text()), args.html))
    if failures:
        raise SystemExit("\n".join(failures))
