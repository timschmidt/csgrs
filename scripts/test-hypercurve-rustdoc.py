#!/usr/bin/env python3
"""Check mathematical notation in a private Hypercurve HTML build."""

import argparse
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


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("html", type=Path, help="directory containing Hypercurve's index.html")
    check_diameter_projection(parser.parse_args().html)
