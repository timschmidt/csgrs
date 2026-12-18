"""Resource chart regressions for callback failures that also stopped sampling."""
from pathlib import Path
import tempfile
import unittest

import render


class CeilingOutcome(unittest.TestCase):
    """Exercise the same measure projection and chart builders used by the CLI."""

    def test_ceiling_outcomes_survive_measure_projection(self):
        """Current records carry a Boolean. Older records may carry only a reason."""
        cases = [
            ({"succeeded": False}, None, True, "error, memory-ceiling"),
            ({"succeeded": True}, None, False, "ok, memory-ceiling"),
            ({}, "legacy failure", True, "error, memory-ceiling"),
            ({}, None, False, "outcome unrecorded"),
        ]
        for fields, reason, failed, label in cases:
            with self.subTest(fields=fields, reason=reason):
                raw = [1, 10, 10, 10, 1, "memory-ceiling", reason, {"peak": 2048, **fields}]
                series = {"kind": "case", "points": [raw]}
                doc = {"operations": [{"name": "call", "magnitude": "n", "series": [series],
                                       "fuzz": [series], "grids": []}]}
                op = render.project(doc, lambda r: r["peak"])["operations"][0]
                points = op["series"][0]["points"]
                kinds = [entry[0] for entry in render.anomalies(points)]
                self.assertEqual(kinds, ["error", "ceiling"] if failed else ["ceiling"])
                for chart in [render.line_chart(op, op["series"], "n", {"case": 0}),
                              render.fuzz_chart(op, op["fuzz"][0], "n"), render.table(op)]:
                    self.assertIn(label, chart)
                self.assertEqual(raw[5], "memory-ceiling")


    def test_initial_ceiling_is_independent_of_callback_status(self):
        """Keep legacy results unknown and distinguish empty errors from success notes."""
        for status, reason, failed, label in [
            ("error-ceiling", None, True, "error, time ceiling"),
            ("ok-ceiling", "qualified", False, "ok, time ceiling: qualified"),
            ("ceiling", None, False, "time ceiling (outcome unrecorded)"),
        ]:
            with self.subTest(status=status):
                point = [1, 10, 10, 10, 1, status, reason, None]
                series = dict(kind="s", points=[point])
                op = dict(name="call", magnitude="n", series=[series], fuzz=[series], grids=[])
                for chart in (render.line_chart(op, [series], "n", {"s": 0}),
                              render.fuzz_chart(op, series, "n"), render.table(op)):
                    self.assertIn(label, chart)
                kinds = [row[0] for row in render.anomalies([point])]
                self.assertEqual(kinds, ["error", "ceiling"] if failed else ["ceiling"])
                projected = render.project(dict(operations=[op]), lambda r: r["peak"])
                row = projected["operations"][0]["series"][0]["points"][0]
                self.assertIsNone(row[1])
                self.assertEqual(render.failed(row), failed)
                self.assertIn(label, render.table(projected["operations"][0]))

    def test_warmup_only_report_lists_all_stops_without_resource_values(self):
        """A stopped warm-up has no heap sample, including in fuzz-only or grid-only panels."""
        grid = dict(kind="pair", a_label="x", b_label="y", a=[3, 4], b=[5],
                    ns=[[8, 10]], errors=[[False, True]], resources=[[None, None]],
                    time_ceilings=[[0, 1, "grid <failure>"]])
        series = dict(kind="s", points=[[1, 20, 20, 20, 1, "error-ceiling", "sweep error", None]])
        fuzz = dict(kind="f", points=[[2, 30, 30, 30, 1, "ok-ceiling", "fuzz note", None]])
        op = dict(name="call", magnitude="n", series=[series], fuzz=[fuzz], grids=[grid])
        doc = dict(crate="test", settings=dict(peak_ceiling_bytes=10), operations=[op])
        for chart in (render.heatmap(op, grid), render.table(op)):
            self.assertIn("error, time ceiling: grid &lt;failure&gt;", chart)
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory)
            render.render_resources(out, [doc])
            self.assertEqual(list(out.iterdir()), [out / "index.html"])
            page = (out / "index.html").read_text()
            for label in ["error, time ceiling: grid &lt;failure&gt;", "error, time ceiling: sweep error",
                          "ok, time ceiling: fuzz note"]:
                self.assertIn(label, page)

    def test_success_evidence_survives_rendering(self):
        """A completed approximate decision carries its receipt in charts and the series table."""
        point = [1, 20, 20, 20, 1, "ok", "local predicates: Approximate512Consumed", None]
        series = {"kind": "policy", "points": [point]}
        op = {"name": "union", "magnitude": "n", "series": [series], "fuzz": [series], "grids": []}
        self.assertFalse(render.failed(point))
        for chart in [render.line_chart(op, [series], "n", {"policy": 0}),
                      render.fuzz_chart(op, series, "n"), render.table(op)]:
            self.assertIn(point[6], chart)

    def test_grid_ceiling_labels_use_peak_and_recorded_outcome(self):
        """Keep historical ceiling cells ambiguous and leave a cell exactly at the limit ordinary."""
        cells = [[{"peak": 1025, "succeeded": False}, {"peak": 1025, "succeeded": True},
                  {"peak": 1025}, {"peak": 1024, "succeeded": True}, None]]
        grid = {"kind": "g", "a": [1, 2, 3, 4, 5], "b": [1], "a_label": "x", "b_label": "y",
                "errors": [[True, False, False, False, False]], "resources": cells}
        doc = {"settings": {"peak_ceiling_bytes": 1024}, "operations": [
            {"name": "test", "series": [], "fuzz": [], "grids": [grid]}]}
        op = render.project(doc, lambda r: r["peak"])["operations"][0]
        projected = op["grids"][0]
        self.assertEqual(projected["stops"], [["error, memory-ceiling", "ok, memory-ceiling",
                                              "memory-ceiling (outcome unrecorded)", "", ""]])
        for report in [render.heatmap(op, projected), render.table(op)]:
            for label in projected["stops"][0][:3]:
                self.assertIn(label, report)


if __name__ == "__main__":
    unittest.main()
