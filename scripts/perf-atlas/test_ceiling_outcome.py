"""Resource chart regressions for callback failures that also stopped sampling."""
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
