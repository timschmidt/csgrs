#!/usr/bin/env python3
"""Check Hypercurve notation, curve dispatch documentation and private test fixtures."""

import argparse
from collections import Counter
import json
from pathlib import Path

from check_rustdoc_html import Introduction, check_introduction, export_errors, item_filename
from check_rustdoc_items import diagnostics, item_coverage
from check_rustdoc_tests import test_coverage


REVIEWED_EXPORTS = {
    "BoundaryIntersectionBlocker2", "BoundaryIntersectionContact2",
    "BoundaryIntersectionOverlap2", "BoundaryIntersectionResult2",
    "CurveFillet2", "CurveFilletContact2", "CurveParallelFidelity2",
    "CurveIntersectionOverlap2", "CurveIntersectionResult2", "CurveScalarChart2",
    "CurvePathIntersectionResult2",
    "CurveParameter2", "CurveParameterRange2",
    "CurveParallelFidelityMetric2", "CurveParallelFidelityTransform2",
    "CurvePoint2", "CurvePointAffineForm2", "CurvePointDefinition2",
    "CurveRegion2", "CurveRegionBoundaryLoop2", "CurveRegionLoopRole",
    "CurveRegionNativeContourView2", "CurveRegionProfile2",
    "CurvePointRationalForm2", "PolynomialCurveBranch2", "PolynomialCurveSet2",
}


def check_spline_cancellation(root):
    """Check the scalar diagnostic in public exports and private defining modules.

    Without dependency pages Rustdoc can leave literal link brackets around
    an external variant even with warnings denied.
    """
    errors = []
    diagnostic = "<code>hyperreal::Problem::Cancelled</code>"
    for module, filename in (
        ("curve", "struct.Curve2.html"),
        ("error", "enum.ExactCurveError.html"),
        ("nurbs", "struct.NurbsCurve2.html"),
        ("polynomial_spline", "struct.PolynomialSplineCurve2.html"),
    ):
        page = root / filename
        if not page.exists():
            page = root / module / filename
        html = page.read_text()
        if diagnostic not in html or f"[{diagnostic}]" in html:
            errors.append(f"{page} lacks a rendered scalar cancellation diagnostic")
    if errors:
        raise SystemExit("\n".join(errors))


def check_root_introductions(root):
    """Catch repeated summaries on pages inlined through multiple use declarations."""
    required = REVIEWED_EXPORTS.copy()
    errors = []
    for kind in ("struct", "enum", "trait", "fn", "type", "constant", "union"):
        for page in sorted(root.glob(f"{kind}.*.html")):
            required.discard(page.stem.split(".", 1)[1])
            if error := check_introduction(page):
                errors.append(error)
    errors.extend(f"missing root page for {name}" for name in sorted(required))
    if errors:
        raise SystemExit("\n".join(errors))


def check_export_docs(report):
    """Require the root binding's own summary even if its target has documentation."""
    index = report["index"]
    required = REVIEWED_EXPORTS.copy()
    for key in index[str(report["root"])]["inner"]["module"]["items"]:
        item = index[str(key)]
        binding = item["inner"].get("use")
        if binding and item["visibility"] == "public" and (item["docs"] or "").strip():
            required.discard(binding["name"])
    if required:
        raise SystemExit(f"missing documented root exports: {sorted(required)}")


def check_offset_introductions(report, pages):
    """Keep internal glob notes and defining prose out of the exported search summaries."""
    required = {
        "BezierParallelApproximationCurve2", "BezierParallelSingularityAnalysis2",
        "BezierParallelVerificationOptions", "Blend2dCubicQuadraticReduction2",
        "Blend2dQuadraticOffsetCandidate2", "CertifiedBezierParallelApproximation2",
        "CertifiedBezierParallelPath2", "CertifiedBezierParallelSpan2", "CertifiedCurvePathParallel2",
        "CertifiedPythagoreanHodographOffset2", "LevienCubicOffsetCandidate2",
    }
    index = report["index"]
    errors = []
    for key in index[str(report["root"])]["inner"]["module"]["items"]:
        item = index[str(key)]
        binding = item["inner"].get("use")
        if not binding or item["visibility"] != "public" or binding["name"] not in required:
            continue
        name = binding["name"]
        required.remove(name)
        kind = report["paths"][str(binding["id"])]["kind"]
        if error := check_introduction(pages / item_filename(kind, name), item["docs"] or ""):
            errors.append(error)
    errors.extend(f"missing offset export {name}" for name in sorted(required))
    if errors:
        raise SystemExit("\n".join(errors))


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


def check_authored_docs(report):
    """Require named declarations and exports, tuple fields and handwritten trait members.

    Run separately on each private inventory so a gap shared by both builds
    or exclusive to the library cannot disappear in the test-only comparison.
    Glob and underscore exports also require prose. Derived members and registered
    tests have separate inventories.
    """
    coverage = item_coverage(report, set())
    if coverage["crate"] != "hypercurve":
        raise SystemExit("expected private Hypercurve JSON")
    coverage["missing"] = [row for row in coverage["missing"]
                           if row["role"] != "derived trait member"]
    failures = list(diagnostics(coverage))
    if failures:
        raise SystemExit("\n".join(failures))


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
        "facts.rs", "region.rs",
        "selected_query_scalar.rs", "selected_scalar.rs",
        "curve_point/rational.rs", "curve_point/rational/arithmetic.rs",
        "bezier_algebraic_image/budget_tests.rs",
        "polynomial_curve_tests.rs",
        "bezier_offset/cusp_semicircle/differentials.rs",
        "bezier_offset/cusp_semicircle.rs",
        "bezier_offset/cusp_semicircle/centers.rs",
        "bezier_offset/cusp_semicircle/chord_kernel.rs",
        "bezier_offset/cusp_semicircle/rational_kernel.rs",
        "bezier_offset/cusp_semicircle/incident_point.rs",
        "bezier_offset/cusp_semicircle/rational_frame.rs",
        "bbox.rs", "storage.rs",
        "bezier_offset/k06_selected_field_bench.rs",
        "bezier_offset/rational_form.rs",
        "bezier_offset/rational_form/grid_tests.rs",
        "bezier_offset/algebraic_chord.rs",
        "bezier_offset/algebraic_chord/selected_points.rs",
        "bezier_offset/affine_form.rs",
        "bezier_offset/algebraic_chord/endpoint_transform.rs",
        "bezier_offset/algebraic_chord/endpoint_tests.rs",
        "bezier_offset/algebraic_chord/points.rs",
        "direction.rs",
        "curve_point.rs",
        "curve_point/endpoint.rs",
        "curve_point/rational_image.rs",
        "bezier_offset/conversion_tests/lazy_endpoint.rs",
        "bezier_offset/algebraic_chord/support.rs",
        "bezier_offset/algebraic_chord/point_replay.rs",
        "bezier_offset/algebraic_chord/support_tests.rs",
        "bezier_offset/algebraic_chord/support_tests/interior.rs",
        "offset.rs",
        "bezier_offset/conversion_tests/support_restriction.rs",
        "bezier_offset/conversion_tests/chord_pair_replay.rs",
        "bezier_offset/algebraic_chord/point_replay/tests.rs",
        "curve_scalar_chart.rs",
        "curve_support.rs",
        "bezier_offset/conversion_tests/normal_replay.rs",
        "bezier_offset/recursive_identity.rs",
        "curve_point/affine.rs",
        "bezier_offset/conversion_tests/affine_recipes.rs",
        "bezier_offset/conversion_tests/parallel_point.rs",
        "bezier_offset/conversion_tests/displacement_replay.rs",
        "bezier_offset/conversion_tests/arc_ray_replay.rs",
        "bezier_offset/conversion_tests/cusp_contact.rs",
        "bezier_offset/conversion_tests/independent_sources.rs",
        "bezier_offset/conversion_tests/cusp_center.rs",
        "bezier_offset/conversion_tests/frame_storage.rs",
        "bezier_offset/cusp_semicircle/frames.rs",
        "bezier_offset/conversion_tests/circle_residual.rs",
        "bezier_retained_measure.rs",
        "curve_support/bounds_tests.rs",
        "endpoint_image_tests.rs",
        "bezier_algebraic_image.rs",
        "bezier_algebraic_image/quotient.rs",
        "bezier_algebraic_image/projection_tests.rs",
        "bezier_algebraic_image/quotient_tests.rs",
        "curve_point/definition.rs",
        "polynomial_point.rs",
        "polynomial_point/joint.rs",
        "polynomial_point/known_fiber.rs",
        "polynomial_point/selected_fiber.rs",
        "polynomial_point/selected_root.rs",
        "polynomial_point/storage_tests.rs",
        "selected_field.rs",
        "bezier_fit.rs",
        "bezier.rs",
        "bezier_topology.rs",
        "point.rs",
        "bezier_fit/tests.rs",
        "bezier_region.rs",
        "bezier_region/tests.rs",
        "bezier_split.rs",
        "point/equality_tests.rs",
        "bezier/evaluation_tests.rs",
        "bezier_metric.rs", "bezier_metric/storage_tests.rs",
        "bezier_power.rs",
        "bezier_moment.rs", "bezier_moment/cache.rs", "bezier_moment/system.rs",
        "bezier_moment/storage_tests.rs",
        "bezier_moment/prefix.rs", "bezier_moment/prefix/tests.rs",
        "bezier_offset/conversion_tests.rs",
        "bezier_offset/conversion_tests/chord_tangents.rs",
        "bezier_offset/conversion_tests/collinear_replay.rs",
        "bezier_offset/conversion_tests/side_replay.rs",
        "bezier_offset/recursive_field.rs",
        "bezier_offset/parallel/point.rs",
        "bezier_offset/conversion_tests/recursive_bounds.rs",
        "bezier_offset/algebraic_chord/chord_kernel.rs",
        "bezier_offset/algebraic_chord/rational_kernel.rs",
        "bezier_offset/cusp_semicircle/fragment.rs",
        "bezier_offset/parallel.rs",
        "bezier_offset/parallel_construction.rs",
        "bezier_offset/parallel_construction/cusp.rs",
        "bezier_offset/parallel_construction/tests.rs",
        "bezier_offset/parallel/pythagorean_hodograph.rs",
        "bezier_offset/approximation.rs",
        "bezier_offset.rs",
        "curve.rs",
        "curve_corner_chain.rs",
        "curve_corner_cuts.rs",
        "curve_evaluation.rs",
        "curve_fillet.rs",
        "curve_fillet_centers.rs",
        "curve_region_boolean.rs",
        "curve_region_boolean/regularization.rs",
        "curve_region_boolean/certified_successor_tests.rs",
        "curve_region_boolean/line_run_tests.rs",
        "curve_region_boolean/sector_tests.rs",
        "curve_region_boolean/winding.rs",
        "region_pipeline_tests.rs",
        "curve_region_boolean/certified_successor_tests/chord_shortcuts.rs",
        "curve_region_boolean/pair_kernels.rs",
        "curve_intersection/parameter_work_tests.rs", "bezier_split/work_tests.rs",
        "polynomial_curve_pair.rs", "polynomial_curve_pair_charts.rs",
        "polynomial_curve_rational.rs", "polynomial_curve_section.rs",
        "polynomial_curve_rational_overlap.rs",
        "curve_point_components.rs",
        "curve_point_components/storage_tests.rs",
        "curve_rational_location.rs",
        "curve_rational_map_location.rs",
        "curve_subdivision.rs",
        "curve_subdivision/tests.rs",
        "curve_support_intersection.rs",
        "curve_vector.rs",
        "native_region_tests.rs",
        "nurbs.rs",
        "nurbs/api_tests.rs",
        "polynomial_curve.rs",
        "polynomial_curve_differential.rs",
        "polynomial_curve_mapped_chord.rs",
        "polynomial_curve_mapped_chord_tests.rs",
        "polynomial_curve_selected_chord.rs",
        "polynomial_spline.rs",
        "polynomial_spline/api_tests.rs",
        "rational_map.rs",
        "rational_map/tests.rs",
        "rational_bezier_general/circle_incidence_tests.rs",
        "spline_periodic.rs",
    ):
        paths = {item["span"]["filename"] for item in items
                 if item["crate_id"] == 0 and item["span"] and "module" in item["inner"]
                 and Path(item["span"]["filename"]).match("src/" + suffix)}
        if len(paths) != 1:
            raise SystemExit(f"expected one local module source for {suffix}")
        sources.update(paths)
    coverage = item_coverage(report, sources)
    coverage["missing"] = [row for row in coverage["missing"]
                           if row["role"] != "derived trait member"]
    failures = list(diagnostics(coverage))
    if failures:
        raise SystemExit("\n".join(failures))


def check_registered_tests(expanded):
    """Require documentation for every registration in the supplied expansion.

    Also require the known source files below to contribute tests so an
    incomplete expansion cannot silently pass for those modules.
    """
    sources = {
        "bbox.rs", "storage.rs",
        "curve_intersection/parameter_work_tests.rs", "bezier_split/work_tests.rs",
        "polynomial_curve_pair.rs", "polynomial_curve_pair_charts.rs",
        "polynomial_curve_rational.rs", "polynomial_curve_section.rs",
        "curve_evaluation.rs", "curve_vector.rs", "selected_query_scalar.rs",
        "curve_point_components/storage_tests.rs", "curve_rational_location.rs",
        "bezier_algebraic_image/budget_tests.rs", "polynomial_curve_tests.rs",
        "bezier_offset/k06_selected_field_bench.rs",
        "bezier_offset/rational_form.rs",
        "bezier_offset/rational_form/grid_tests.rs",
        "bezier_offset/algebraic_chord.rs",
        "bezier_offset/algebraic_chord/selected_points.rs",
        "bezier_offset/algebraic_chord/endpoint_tests.rs",
        "bezier_offset/algebraic_chord/support_tests.rs",
        "bezier_offset/algebraic_chord/support_tests/interior.rs",
        "offset.rs",
        "curve_point.rs",
        "curve_point/rational_image.rs", "curve_point/rational.rs",
        "bezier_offset/conversion_tests/lazy_endpoint.rs",
        "bezier_offset/conversion_tests/support_restriction.rs",
        "bezier_offset/conversion_tests/chord_pair_replay.rs",
        "bezier_offset/algebraic_chord/point_replay/tests.rs",
        "curve_scalar_chart.rs",
        "curve_support.rs",
        "bezier_offset/conversion_tests/normal_replay.rs",
        "bezier_offset/conversion_tests/affine_recipes.rs",
        "bezier_offset/conversion_tests/parallel_point.rs",
        "bezier_offset/conversion_tests/displacement_replay.rs",
        "bezier_offset/conversion_tests/arc_ray_replay.rs",
        "bezier_offset/conversion_tests/cusp_contact.rs",
        "bezier_offset/conversion_tests/independent_sources.rs",
        "bezier_offset/conversion_tests/cusp_center.rs",
        "bezier_offset/conversion_tests/frame_storage.rs",
        "bezier_offset/cusp_semicircle/frames.rs",
        "bezier_offset/conversion_tests/circle_residual.rs",
        "bezier_retained_measure.rs",
        "curve_support/bounds_tests.rs",
        "endpoint_image_tests.rs",
        "bezier_algebraic_image.rs",
        "bezier_algebraic_image/projection_tests.rs",
        "bezier_algebraic_image/quotient_tests.rs",
        "curve_point/definition.rs",
        "polynomial_point.rs",
        "polynomial_point/joint.rs",
        "polynomial_point/known_fiber.rs",
        "polynomial_point/selected_fiber.rs",
        "polynomial_point/selected_root.rs",
        "polynomial_point/storage_tests.rs",
        "selected_field.rs",
        "facts.rs",
        "lib.rs", "bezier_fit/tests.rs", "bezier_region.rs", "bezier_region/tests.rs",
        "bezier_split.rs",
        "point/equality_tests.rs",
        "bezier/evaluation_tests.rs",
        "bezier_metric.rs", "bezier_metric/storage_tests.rs",
        "bezier_power.rs",
        "bezier_moment.rs", "bezier_moment/cache.rs", "bezier_moment/storage_tests.rs",
        "bezier_moment/prefix/tests.rs",
        "bezier_offset/conversion_tests.rs",
        "bezier_offset/conversion_tests/chord_tangents.rs",
        "bezier_offset/conversion_tests/collinear_replay.rs",
        "bezier_offset/conversion_tests/side_replay.rs",
        "bezier_offset/conversion_tests/recursive_bounds.rs",
        "bezier_offset/conversion_tests/chord_contact_replay.rs",
        "bezier_offset/parallel_construction/tests.rs",
        "bezier_offset/parallel/pythagorean_hodograph.rs",
        "curve_corner_chain.rs",
        "curve.rs", "curve_corner_cuts.rs", "curve_fillet.rs",
        "curve_region_boolean/certified_successor_tests.rs",
        "curve_region_boolean/line_run_tests.rs",
        "curve_region_boolean/sector_tests.rs",
        "curve_region_boolean/winding.rs",
        "region_pipeline_tests.rs",
        "curve_region_boolean/certified_successor_tests/chord_shortcuts.rs",
        "curve_region_boolean/pair_kernels.rs", "curve_subdivision/tests.rs",
        "curve_support_intersection.rs",
        "native_region_tests.rs", "nurbs/api_tests.rs", "polynomial_curve.rs",
        "polynomial_curve_mapped_chord_tests.rs", "polynomial_curve_selected_chord.rs",
        "polynomial_spline/api_tests.rs", "rational_map/tests.rs", "spline_periodic.rs",
    }
    seen = set()
    errors = []
    for name, source, line, documented in test_coverage(expanded):
        path = Path(source).as_posix().rsplit("crates/hypercurve/src/", 1)[-1]
        if path in sources:
            seen.add(path)
        if not documented:
            errors.append(f"{source}:{line}: missing test documentation for {name}")
    errors.extend(f"missing test source {path}" for path in sorted(sources - seen))
    if errors:
        raise SystemExit("\n".join(errors))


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
    parser.add_argument("artifact", type=Path,
                        help="Hypercurve HTML built with --document-private-items, "
                             "or private test JSON with --test-helpers")
    parser.add_argument("--test-helpers", action="store_true", help="check JSON built with --cfg test")
    parser.add_argument("--library", type=Path,
                        help="also check all test-only helpers against matching private library JSON")
    parser.add_argument("--expansion", type=Path,
                        help="also check registered tests in a matching libtest expansion")
    parser.add_argument("--public-html", type=Path,
                        help="check root export introductions and spline cancellation diagnostics")
    args = parser.parse_args()
    if args.public_html and (not args.library or not args.test_helpers):
        parser.error("--public-html requires --library and --test-helpers")
    if args.library and not args.test_helpers:
        parser.error("--library requires --test-helpers")
    library = json.loads(args.library.read_text()) if args.library else None
    if args.public_html:
        check_offset_introductions(library, args.public_html)
        # Rustdoc concatenates a re-export's summary and its target's prose
        # unless the binding ends its own paragraph. Check every enabled page.
        errors = list(export_errors(library, args.public_html))
        if errors:
            raise SystemExit("\n".join(errors))
        check_spline_cancellation(args.public_html)
    if args.expansion:
        if not args.test_helpers:
            parser.error("--expansion requires --test-helpers")
        check_registered_tests(args.expansion.read_text(encoding="utf-8"))
    if args.test_helpers:
        report = json.loads(args.artifact.read_text())
        check_helper_intervals(report)
        check_authored_docs(report)
        check_reviewed_sources(report)
        check_export_docs(report)
        if library is not None:
            check_authored_docs(library)
            check_test_only_docs(report, library)
            check_export_docs(library)
    else:
        check_diameter_projection(args.artifact)
        check_root_introductions(args.artifact)
        check_spline_cancellation(args.artifact)
