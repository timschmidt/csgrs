"""Keep directed selection tied to the inputs and evidence of the current run."""

import contextlib
import gzip
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import directed


class DirectedReportTests(unittest.TestCase):
    """Exercise the real report writer with controlled probe responses."""

    def run_campaign(self, output, response, workload="normal_offset"):
        """Run one generation with an existing corpus and return report and raw rows."""
        probe = output / "configured target" / "release/examples/e1_probe"
        probe.parent.mkdir(parents=True)
        probe.write_bytes(b"fixture")
        artifact = self.artifact(probe)
        build = "\n".join(map(json.dumps, [artifact, {"reason": "build-finished", "success": True}]))

        def run(command, **kwargs):
            if command[0] == "cargo":
                self.assertIn("--message-format=json-render-diagnostics", command)
                return subprocess.CompletedProcess(command, 0, build)
            self.assertEqual(Path(command[0]), probe)
            self.assertEqual(command[2], workload)
            return subprocess.CompletedProcess(command, 0, response(command[1]), "")

        (output / "corpus").mkdir()
        (output / "corpus" / "ffffffffffff").write_bytes(bytes([255]) * 6)
        args = ["directed.py", "--output", str(output), "--candidates", "2", "--generations", "1",
                "--workload", workload]
        with patch.object(sys, "argv", args), patch.object(directed, "run_text", return_value="fixture"), \
             patch.object(directed.platform, "processor", return_value="fixture"), \
             patch.object(directed.platform, "platform", return_value="fixture"), \
             patch.object(directed.subprocess, "run", run), contextlib.redirect_stdout(io.StringIO()):
            result = directed.main()
        with gzip.open(output / "observations.jsonl.gz", "rt") as stream:
            rows = [json.loads(line) for line in stream]
        return result, json.loads((output / "report.json").read_text()), rows

    @staticmethod
    def artifact(probe):
        """Model a warm build of the requested example outside the default target tree."""
        return {"reason": "compiler-artifact", "profile": {"test": False}, "fresh": True,
                "manifest_path": str(directed.CRATE / "Cargo.toml"),
                "target": {"kind": ["example"], "name": "e1_probe"}, "executable": str(probe)}

    def test_incomplete_or_unrelated_build_cannot_select_a_probe(self):
        """Require exactly one non-test example from this package and a successful build."""
        artifact = self.artifact(Path(sys.executable))
        end = {"reason": "build-finished", "success": True}
        for rows in ([artifact], [artifact, dict(end, success=False)], [end, artifact],
                     [artifact, artifact, end], [dict(artifact, profile={"test": True}), end],
                     [dict(artifact, manifest_path="foreign/Cargo.toml"), end],
                     [dict(artifact, target={"kind": ["bin"], "name": "e1_probe"}), end],
                     [dict(artifact, target={"kind": ["example"], "name": "other"}), end],
                     [dict(artifact, executable=None), end]):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                directed.probe_executable("\n".join(map(json.dumps, rows)))

    @staticmethod
    def completed(case):
        """A successful six-byte case with one counted dispatch event."""
        return {"workload": "normal_offset", "status": "certified_completion", "case": case,
                "families": ["One", "Pi"],
                "evaluation_ns": 1, "steps": 1, "receipt_depth": 1, "dispatch_count": 1,
                "dispatch": [{"layer": "scalar", "operation": "sign", "path": "exact", "count": 1}]}

    def test_report_keeps_only_current_selections(self):
        """An old corpus entry is preserved on disk and excluded from current selections."""
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)
            code, report, rows = self.run_campaign(output, lambda case: json.dumps(self.completed(case)))
            self.assertEqual(code, 0)
            self.assertEqual(len(rows), 44)
            self.assertTrue(report["executable"].endswith("configured target/release/examples/e1_probe"))
            self.assertIn("scripts/release-consumer-artifacts.py", report["source_sha256"])
            self.assertIn("crates/hyperlimit/src/predicate.rs", report["source_sha256"])
            self.assertIn("crates/hyperlimit/Cargo.toml", report["source_sha256"])
            selected = {row["case"] for row in report["selections"]}
            self.assertEqual(len(selected), 22)
            self.assertEqual(report["selected_corpus"], sorted(selected))
            self.assertEqual((output / "corpus/ffffffffffff").read_bytes(), bytes([255]) * 6)

    def test_initial_population_can_warm_display_before_mutation(self):
        """The default seed must reach both settings of the advertised warming bit."""
        for workload, bit in [("normal_offset", 1), ("parameter_encodings", 2)]:
            with self.subTest(workload=workload), tempfile.TemporaryDirectory() as temp:
                def response(case):
                    return json.dumps(dict(self.completed(case), workload=workload))

                code, report, rows = self.run_campaign(Path(temp), response, workload)
                self.assertEqual(code, 0)
                self.assertIn(f"byte 5 bit {bit}", report["cache"])
                self.assertEqual({(bytes.fromhex(r["case"])[5] >> bit) & 1 for r in rows}, {0, 1})

    def test_other_workload_cannot_win_with_the_requested_case(self):
        """Preserve mismatched probe output even when the key and scores look valid."""
        def response(case):
            return json.dumps(dict(self.completed(case), workload="elliptic"))

        with tempfile.TemporaryDirectory() as temp:
            code, report, rows = self.run_campaign(Path(temp), response)
            self.assertEqual(code, 1)
            self.assertEqual(len(rows), 44)
            self.assertEqual(report["failures"], rows)
            self.assertEqual(report["selected_corpus"], [])
            for row in rows:
                self.assertEqual(row["status"], "invalid_probe_output")
                self.assertEqual(row["workload"], "normal_offset")
                self.assertEqual(row["stdout"], response(row["case"]))

    def test_terminal_status_and_scores_match_the_probe_contract(self):
        """Only the matching terminal and consistent numeric observation can inform selection."""
        case = "000702020100"
        native_error = {"workload": "normal_offset", "case": case, "status": "native_error", "error": "Cancelled"}
        for payload, code, expected in [
            (native_error, 2, "native_error"),
            (dict(native_error, workload="elliptic"), 2, "invalid_probe_output"),
            (dict(self.completed(case), workload="elliptic"), 0, "invalid_probe_output"),
            ({"case": case, "status": "native_error", "error": "Cancelled"}, 2, "invalid_probe_output"),
            ({k: v for k, v in self.completed(case).items() if k != "workload"}, 0, "invalid_probe_output"),
            (native_error, 0, "invalid_probe_output"),
            (self.completed(case), 2, "invalid_probe_output"),
            (dict(self.completed(case), dispatch_count=2), 0, "invalid_probe_output"),
            (dict(self.completed(case), dispatch=[{"count": 1}]), 0, "invalid_probe_output"),
            (dict(self.completed(case), receipt_depth=0), 0, "invalid_probe_output"),
        ]:
            with self.subTest(payload=payload, code=code):
                process = subprocess.CompletedProcess([], code, json.dumps(payload), "")
                self.assertEqual(directed.probe_observation(process, case, "normal_offset")["status"], expected)

    def test_nonfinite_wall_time_is_rejected_before_build(self):
        """The CLI requires a finite positive wall limit for each probe."""
        for limit in ("nan", "inf", "-inf"):
            with self.subTest(limit=limit), patch.object(sys, "argv", ["directed.py", "--timeout="+limit]), \
                 patch.object(directed.subprocess, "run") as build, contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as rejected:
                    directed.main()
                self.assertEqual(rejected.exception.code, 2)
                build.assert_not_called()

    def test_wrong_case_and_malformed_scores_are_retained_as_failures(self):
        """A mismatched echo or unusable score cannot become a winning case."""
        responses = [
            json.dumps(self.completed("ffffffffffff")),
            "[]", "{}",
            json.dumps(dict(self.completed("unused"), steps=True)),
        ]
        def response(case):
            return responses[int(case[:2], 16) % len(responses)].replace("unused", case)

        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)
            code, report, rows = self.run_campaign(output, response)
            self.assertEqual(code, 1)
            self.assertEqual(len(report["failures"]), 44)
            self.assertEqual(rows, report["failures"])
            self.assertEqual(report["selected_corpus"], [])
            for row in rows:
                self.assertEqual(row["status"], "invalid_probe_output")
                self.assertEqual(row["stdout"], response(row["case"]))
                data = (output / ("failure-" + row["case"])).read_bytes()
                self.assertEqual(data.hex(), row["case"])


if __name__ == "__main__":
    unittest.main()
