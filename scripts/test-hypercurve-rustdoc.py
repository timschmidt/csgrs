#!/usr/bin/env python3
"""Check Hypercurve notation and documentation on private test fixtures."""

import argparse
import json
from pathlib import Path

from check_rustdoc_html import Introduction
from check_rustdoc_items import diagnostics, item_coverage


def check_diameter_projection(root):
    """A minus at the start of a wrapped line can become a Markdown list marker."""
    page = root / "bezier_offset" / "fn.rational_overlap_parameter_for_exact_cusp.html"
    intro = Introduction()
    intro.feed(page.read_text())
    intro.close()
    rendered = "".join(intro.text)
    if "(1-2t)/((1-t)^2+t^2)" not in "".join(rendered.split()):
        raise SystemExit(f"{page} lost the normalized diameter formula in {rendered!r}")


def check_helper_intervals(report):
    """Require literal intervals on the two helpers omitted from ordinary library docs."""
    items = report["index"].values()
    for source, name, intervals in [
        ("bezier_region/tests/chord_winding.rs", "square", ("[1,3]", "[0,2]")),
        ("bezier_offset/conversion_tests.rs", "finite_circle_component_inverse_charts",
         ("[2,3]", "[−2,−1]")),
    ]:
        matches = [item for item in items if item["crate_id"] == 0 and item["name"] == name
                   and "function" in item["inner"] and item["span"]
                   and Path(item["span"]["filename"]).as_posix().endswith("/" + source)]
        if len(matches) != 1:
            raise SystemExit(f"expected one {source}::{name} in private cfg(test) JSON")
        docs = matches[0]["docs"] or ""
        for interval in intervals:
            if f"`{interval}`" not in docs:
                raise SystemExit(f"{source}::{name} must mark {interval} as inline code")


def check_fixture_docs(report):
    """Check authored items in both fixture files, including modules and tuple fields.

    Rustdoc omits registered test functions here. Their descriptions and the
    compiler-generated trait members are reviewed in separate inventories.
    """
    sources = set()
    items = report["index"].values()
    for suffix in ("bezier_region/tests.rs", "bezier_offset/conversion_tests.rs"):
        paths = {item["span"]["filename"] for item in items
                 if item["crate_id"] == 0 and item["span"] and "module" in item["inner"]
                 and Path(item["span"]["filename"]).as_posix().endswith("/" + suffix)}
        if len(paths) != 1:
            raise SystemExit(f"expected one local fixture module in {suffix}")
        sources.update(paths)
    coverage = item_coverage(report, sources)
    coverage["missing"] = [row for row in coverage["missing"]
                           if row["role"] != "derived trait member"]
    failures = list(diagnostics(coverage))
    if failures:
        raise SystemExit("\n".join(failures))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifact", type=Path, help="Hypercurve HTML directory or private test JSON")
    parser.add_argument("--test-helpers", action="store_true", help="check JSON built with --cfg test")
    args = parser.parse_args()
    if args.test_helpers:
        report = json.loads(args.artifact.read_text())
        check_helper_intervals(report)
        check_fixture_docs(report)
    else:
        check_diameter_projection(args.artifact)
