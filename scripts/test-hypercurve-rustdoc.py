#!/usr/bin/env python3
"""Check Hypercurve notation, curve dispatch documentation and private test fixtures."""

import argparse
from collections import Counter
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


def check_reviewed_sources(report):
    """Require authored items in reviewed sources, including modules and tuple fields.

    A missing description shared by both library and test builds is invisible
    to the test-only comparison. Check these files directly in the test build.
    Rustdoc omits registered test functions here. Their descriptions and the
    compiler-generated trait members are reviewed in separate inventories.
    """
    sources = set()
    items = report["index"].values()
    for suffix in (
        "bezier_region/tests.rs",
        "bezier_offset/conversion_tests.rs",
        "curve.rs",
        "curve_corner_cuts.rs",
        "curve_evaluation.rs",
        "curve_fillet.rs",
        "curve_fillet_centers.rs",
        "curve_vector.rs",
        "rational_bezier_general/circle_incidence_tests.rs",
    ):
        paths = {item["span"]["filename"] for item in items
                 if item["crate_id"] == 0 and item["span"] and "module" in item["inner"]
                 and Path(item["span"]["filename"]).as_posix().endswith("/" + suffix)}
        if len(paths) != 1:
            raise SystemExit(f"expected one local module source for {suffix}")
        sources.update(paths)
    coverage = item_coverage(report, sources)
    coverage["missing"] = [row for row in coverage["missing"]
                           if row["role"] != "derived trait member"]
    failures = list(diagnostics(coverage))
    if failures:
        raise SystemExit("\n".join(failures))


def check_test_only_docs(report, library):
    """Compare private builds of the same revision and features, differing only by cfg(test).

    A module can mix library and test helpers. Match by compiler location and
    item identity, preserving multiplicity when a macro shares a source span.
    Registered tests and derived members have separate inventories.
    """
    def gaps(artifact):
        coverage = item_coverage(artifact, set())
        if coverage["crate"] != "hypercurve":
            raise SystemExit("expected private Hypercurve JSON")
        return [row for row in coverage["missing"] if row["role"] != "derived trait member"]

    def identity(row):
        return tuple(row[key] for key in ("source", "line", "role", "visibility", "kind", "name"))

    if report["format_version"] != library["format_version"]:
        raise SystemExit("Rustdoc formats differ between test and library builds")
    if any(item["crate_id"] == 0 and item["name"] == "test_support" and "module" in item["inner"]
           for item in library["index"].values()):
        raise SystemExit("build the library baseline without cfg(test)")
    baseline = Counter(map(identity, gaps(library)))
    missing = []
    for row in gaps(report):
        key = identity(row)
        if baseline[key]:
            baseline[key] -= 1
        else:
            missing.append(row)
    if missing:
        raise SystemExit("\n".join(diagnostics({"missing": missing, "absent_sources": []})))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifact", type=Path, help="Hypercurve HTML directory or private test JSON")
    parser.add_argument("--test-helpers", action="store_true", help="check JSON built with --cfg test")
    parser.add_argument("--library", type=Path,
                        help="also check all test-only helpers against matching private library JSON")
    args = parser.parse_args()
    if args.library and not args.test_helpers:
        parser.error("--library requires --test-helpers")
    if args.test_helpers:
        report = json.loads(args.artifact.read_text())
        check_helper_intervals(report)
        check_reviewed_sources(report)
        if args.library:
            check_test_only_docs(report, json.loads(args.library.read_text()))
    else:
        check_diameter_projection(args.artifact)
