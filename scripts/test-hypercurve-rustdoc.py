#!/usr/bin/env python3
"""Check mathematical notation in private Hypercurve HTML or test-helper JSON."""

import argparse
import json
from pathlib import Path

from check_rustdoc_html import Introduction


def check_diameter_projection(root):
    """A minus at the start of a wrapped line can become a Markdown list marker."""
    page = root / "bezier_offset" / "fn.rational_overlap_parameter_for_exact_cusp.html"
    intro = Introduction()
    intro.feed(page.read_text())
    intro.close()
    rendered = "".join(intro.text)
    if "(1-2t)/((1-t)^2+t^2)" not in "".join(rendered.split()):
        raise SystemExit(f"{page} lost the normalized diameter formula in {rendered!r}")


def check_helper_intervals(inventory):
    """Require literal intervals on the two helpers omitted from ordinary library docs."""
    items = json.loads(inventory.read_text())["index"].values()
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


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifact", type=Path, help="Hypercurve HTML directory or private test JSON")
    parser.add_argument("--test-helpers", action="store_true", help="check JSON built with --cfg test")
    args = parser.parse_args()
    if args.test_helpers:
        check_helper_intervals(args.artifact)
    else:
        check_diameter_projection(args.artifact)
