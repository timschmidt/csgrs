#!/usr/bin/env python3
"""Check the HTML directory containing HyperBREP's Rustdoc index.

Grouped exports through private modules can repeat introductory text even
when the JSON inventory contains just one copy of each source paragraph.
"""

import argparse
from pathlib import Path

from check_rustdoc_html import check_introduction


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


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("html", type=Path)
    failures = check(parser.parse_args().html)
    if failures:
        raise SystemExit("\n".join(failures))
