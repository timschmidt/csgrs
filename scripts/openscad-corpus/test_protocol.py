"""Independent negative controls for the experimental process protocol."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location("native_collector", HERE / "native.py")
NATIVE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(NATIVE)


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=HERE, prefix="protocol-test-")
        self.folder = Path(self.temp.name)
        self.source = self.folder / "source.scad"
        self.source.write_text("cube(1);")
        self.reference = self.folder / "model.svg"
        self.receipt = self.folder / "receipt.json"

    def tearDown(self):
        self.temp.cleanup()

    def classify(self):
        """Check the current receipt against its source and adopted reference."""
        return NATIVE.classify(self.receipt, self.source, self.reference)

    def envelope(self, comparison):
        comparison.setdefault("dimension", 2)
        self.reference = self.folder / ("model.obj" if comparison["dimension"] == 3 else "model.svg")
        self.receipt.write_text(json.dumps({"protocol_version": 1, "policy": "STRICT", "curve_principal_certainty": "Certified",
            "source": str(self.source), "result": {"status": "native_and_reference_observed",
            "native": {"parts": [], "failures": [], "diagnostics": ["operation was ignored"]}, "comparison": comparison}}))

    def test_missing_receipt_is_failure(self):
        self.assertEqual(self.classify()["status"], "native_receipt_missing")

    def test_invalid_json_is_failure(self):
        self.receipt.write_text("{broken")
        self.assertEqual(self.classify()["status"], "native_receipt_invalid")

    def test_conflicting_json_cannot_certify_a_comparison(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": True})
        valid = self.receipt.read_text()
        for field, earlier in (("policy", '"APPROXIMATE_512"'),
                               ("curve_principal_certainty", '"Approximate512Consumed"'),
                               ("failures", '[{"kind": "unsupported"}]'),
                               ("continuation_identity_empty", "false"),
                               ("status", '"failed"')):
            with self.subTest(field=field):
                key = json.dumps(field) + ":"
                self.receipt.write_text(valid.replace(key, f"{key} {earlier}, {key}"))
                self.assertEqual(self.classify()["status"], "native_receipt_invalid")

    def test_nonfinite_json_cannot_certify_a_comparison(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": True})
        valid = self.receipt.read_text()
        for token in ("NaN", "Infinity", "-Infinity", "1e9999"):
            with self.subTest(token=token):
                self.receipt.write_text('{"elapsed": ' + token + ', ' + valid[1:])
                self.assertEqual(self.classify()["status"], "native_receipt_invalid")

    def test_wrong_source_is_failure(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": True})
        result = NATIVE.classify(self.receipt, self.folder / "other.scad", self.reference)
        self.assertEqual(result["status"], "native_receipt_invalid")

    def test_missing_continuation_is_failure(self):
        self.envelope({"status": "represented_sets_equal"})
        self.assertEqual(self.classify()["status"], "native_continuation_identity_failed")

    def test_false_continuation_is_failure(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": False})
        self.assertEqual(self.classify()["status"], "native_continuation_identity_failed")

    def test_warning_does_not_become_source_conformance(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": True})
        result = self.classify()
        self.assertEqual(result["status"], "represented_sets_equal")
        self.assertTrue(result["native_diagnostics_present"])
        self.assertTrue(result["source_conformance"].startswith("unestablished"))

    def test_missing_certainty_is_not_exact_agreement(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": True})
        value = json.loads(self.receipt.read_text())
        del value["curve_principal_certainty"]
        self.receipt.write_text(json.dumps(value))
        self.assertEqual(self.classify()["status"], "native_receipt_invalid")

    def test_boolean_protocol_version_is_invalid(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": True})
        value = json.loads(self.receipt.read_text())
        value["protocol_version"] = True
        self.receipt.write_text(json.dumps(value))
        self.assertEqual(self.classify()["status"], "native_receipt_invalid")

    def test_partial_native_failure_is_not_empty_agreement(self):
        self.receipt.write_text(json.dumps({"protocol_version": 1, "policy": "STRICT",
            "source": str(self.source), "result": {"status": "native_failed", "native": {
            "parts": [{"dimension": 3}], "failures": [{"kind": "unsupported"}], "diagnostics": []},
            "comparison": None}}))
        result = self.classify()
        self.assertEqual(result["status"], "native_failed")
        self.assertEqual(len(result["receipt"]["result"]["native"]["parts"]), 1)
        self.assertEqual(len(result["receipt"]["result"]["native"]["failures"]), 1)

    def test_missing_mesh_certainty_is_not_inferred(self):
        self.envelope({"status": "represented_sets_equal", "dimension": 3, "continuation_identity_empty": True})
        self.assertEqual(self.classify()["status"], "native_receipt_invalid")

    def test_failed_scene_cannot_claim_set_equality(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": True})
        original = json.loads(self.receipt.read_text())
        for status in ("failed", "native_failed", "native_mixed_dimensions",
                       "native_observed_without_reference", "unknown"):
            with self.subTest(status=status):
                original["result"]["status"] = status
                self.receipt.write_text(json.dumps(original))
                self.assertEqual(self.classify()["status"], "native_receipt_invalid")

    def test_comparison_requires_a_consistent_resolution_record(self):
        self.envelope({"status": "represented_sets_different", "continuation_identity_empty": True})
        original = json.loads(self.receipt.read_text())
        for native in (None, {}, {"failures": [{"part": 1}], "parts": []},
                       {"failures": [], "parts": [{"part": 1, "dimension": 3}]},
                       {"failures": [], "parts": [{"part": 1, "dimension": 2.0}]}):
            with self.subTest(native=native):
                if native is None:
                    original["result"].pop("native")
                else:
                    original["result"]["native"] = native
                self.receipt.write_text(json.dumps(original))
                self.assertEqual(self.classify()["status"], "native_receipt_invalid")

    def test_mesh_union_needs_its_own_certainty(self):
        self.envelope({"status": "represented_sets_equal", "dimension": 3,
                       "continuation_identity_empty": True, "principal_certainty": "Certified",
                       "continuation_certainty": "Certified", "continuation_identity_certainty": "Certified",
                       "reference_import_certainty": "Certified"})
        original = json.loads(self.receipt.read_text())
        native = original["result"]["native"]
        native.update(parts=[{"part": 1, "dimension": 3}], failures=[])
        for certainty in (None, "Approximate512Consumed", "Certified"):
            with self.subTest(certainty=certainty):
                if certainty is not None:
                    native["scene_principal_certainty"] = certainty
                self.receipt.write_text(json.dumps(original))
                status = "represented_sets_equal" if certainty == "Certified" else "native_receipt_invalid"
                self.assertEqual(self.classify()["status"], status)

    def test_part_order_and_certainty_cannot_contradict_a_planar_claim(self):
        """The worker emits consecutive part numbers and consumes only strict decisions."""
        for status in ("represented_sets_equal", "represented_sets_different"):
            self.envelope({"status": status, "continuation_identity_empty": True})
            value = json.loads(self.receipt.read_text())
            result = value["result"]
            native = result["native"]
            native["parts"] = [{"part": 1, "dimension": 2, "empty": False},
                               {"part": 2, "dimension": 2, "empty": True}]
            self.receipt.write_text(json.dumps(value))
            self.assertEqual(self.classify()["status"], status)
            for index in (True, 1.0, 0, 2, None):
                with self.subTest(status=status, first=index):
                    native["parts"][0]["part"] = index
                    self.receipt.write_text(json.dumps(value))
                    self.assertEqual(self.classify()["status"], "native_receipt_invalid")
            native["parts"][0]["part"] = 1
            for key in ("scene_principal_certainty", "principal_certainty",
                        "continuation_certainty", "continuation_identity_certainty"):
                with self.subTest(status=status, key=key):
                    record = native if key == "scene_principal_certainty" else result["comparison"]
                    record[key] = "Approximate512Consumed"
                    self.receipt.write_text(json.dumps(value))
                    self.assertEqual(self.classify()["status"], "native_receipt_invalid")
                    del record[key]

    def test_dimensionless_empty_scene_has_no_mesh_union(self):
        self.envelope({"status": "represented_sets_different", "dimension": 3,
                       "continuation_identity_empty": True, "principal_certainty": "Certified",
                       "continuation_certainty": "Certified", "continuation_identity_certainty": "Certified",
                       "reference_import_certainty": "Certified"})
        self.assertEqual(self.classify()["status"], "represented_sets_different")

    def test_agreement_requires_a_matching_reference(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": True})
        for reference in (None, self.folder / "model.obj", self.folder / "model.unknown"):
            with self.subTest(reference=reference):
                self.assertEqual(NATIVE.classify(self.receipt, self.source, reference)["status"],
                                 "native_receipt_invalid")

    def test_obj_import_certainty_is_required_only_for_obj(self):
        self.envelope({"status": "represented_sets_equal", "dimension": 3,
                       "continuation_identity_empty": True, "principal_certainty": "Certified",
                       "continuation_certainty": "Certified", "continuation_identity_certainty": "Certified"})
        value = json.loads(self.receipt.read_text())
        value["result"]["native"].update(parts=[{"part": 1, "dimension": 3}], scene_principal_certainty="Certified")
        self.receipt.write_text(json.dumps(value))
        self.assertEqual(self.classify()["status"],
                         "native_receipt_invalid")
        self.assertEqual(NATIVE.classify(self.receipt, self.source, self.folder / "model.empty")["status"],
                         "represented_sets_equal")

    def test_incomplete_reference_campaign_cannot_feed_native(self):
        item = {"path": self.source.name, "sha256": NATIVE.digest(self.source)}
        row = dict(item, status="reference_reported_empty", source_unchanged=True,
                   attempts=[dict(exit_code=1, external_containment_reached=False, output=None)])
        report = json.dumps({"count": 1, "cancelled": False, "rows": [row]})
        self.receipt.write_text(report)
        self.assertEqual(NATIVE.reference_outcomes(self.receipt, [item]),
                         {item["path"]: dict(row, audited_status=row["status"])})
        for invalid in (
                report.replace('"count": 1', '"count": 2'),
                report.replace('"count": 1', '"count": true'),
                report.replace('"cancelled": false', '"cancelled": true'),
                report.replace('"rows":', '"rows": [], "rows":'),
                report.replace('"status":', '"status": "reference_process_failed", "status":'),
                report.replace(item["path"], "other.scad"),
                report.replace(item["sha256"], "wrong")):
            with self.subTest(report=invalid):
                self.receipt.write_text(invalid)
                with self.assertRaises(ValueError):
                    NATIVE.reference_outcomes(self.receipt, [item])
        other = dict(item, path="other.scad")
        self.receipt.write_text(json.dumps({"count": 2, "cancelled": False, "rows": [row, row]}))
        with self.assertRaises(ValueError):
            NATIVE.reference_outcomes(self.receipt, [item, other])

    def test_missing_timer_stops_before_launch(self):
        with patch.dict("os.environ", {"PATH": str(self.folder)}):
            with self.assertRaisesRegex(FileNotFoundError, "GNU time"):
                NATIVE.COLLECTOR.process_command(["unused"])

    def fake(self, body):
        worker = self.folder / "fake-worker"
        worker.write_text("#!/usr/bin/python3\n" + body)
        worker.chmod(0o700)
        return worker

    def reference_case(self, body, name):
        collector = NATIVE.COLLECTOR
        previous = collector.MANIFEST, collector.OUT, collector.BACKEND
        try:
            collector.MANIFEST = {"root": str(self.folder)}
            collector.OUT = self.folder / name
            collector.BACKEND = self.fake(body)
            return collector.case({"path": self.source.name,
                                   "sha256": collector.digest(self.source)})
        finally:
            collector.MANIFEST, collector.OUT, collector.BACKEND = previous

    def test_reference_crash_overrides_obj_empty_marker(self):
        result = self.reference_case(
            'import os, signal\nprint("Current top level object is empty.", flush=True)\n'
            'os.kill(os.getpid(), signal.SIGKILL)\n', "obj-crash")
        self.assertEqual(result["status"], "reference_process_failed")
        self.assertEqual(len(result["attempts"]), 1)
        self.assertEqual(result["attempts"][0]["exit_code"], 137)
        self.assertEqual(self.replay_reference(result), result["status"])
        result["status"] = "reference_reported_empty"
        with self.assertRaises(ValueError):
            self.replay_reference(result)

    def replay_reference(self, row):
        """Feed the persisted producer row through the native campaign admission path."""
        item = {"path": self.source.name, "sha256": NATIVE.digest(self.source)}
        self.receipt.write_text(json.dumps({"count": 1, "cancelled": False, "rows": [row]}))
        return NATIVE.reference_outcomes(self.receipt, [item])[item["path"]]["audited_status"]

    def test_completed_obj_takes_precedence_over_diagnostic_text(self):
        """A completed OBJ ends collection and cannot later become an empty reference."""
        row = self.reference_case(
            'import sys\nfrom pathlib import Path\n'
            'print("Current top level object is not a 3D object.")\n'
            'Path(sys.argv[sys.argv.index("-o") + 1]).write_text("v 0 0 0")\n', "obj")
        self.assertEqual(self.replay_reference(row), "reference_emitted_model")
        self.assertEqual(row["dimension"], 3)
        attempt, = row["attempts"]
        for changed in (dict(external_containment_reached=True), dict(exit_code=137),
                        dict(output=False), dict(output=""), dict(exit_code=1)):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                self.replay_reference(dict(row, attempts=[dict(attempt, **changed)]))
        del row["dimension"], row["reference"]
        row["status"] = "reference_reported_empty"
        with self.assertRaises(ValueError):
            self.replay_reference(row)

    def test_only_a_completed_final_export_supplies_the_reference(self):
        """The SVG branch requires a normal OBJ attempt and a successful SVG export."""
        result = self.reference_case(
            'import sys\nfrom pathlib import Path\n'
            'output = Path(sys.argv[sys.argv.index("-o") + 1])\n'
            'if output.suffix == ".obj":\n'
            '    print("Current top level object is not a 3D object.")\n'
            '    raise SystemExit(1)\n'
            'output.write_text("<svg/>")\n', "export")
        self.assertEqual(self.replay_reference(result), "reference_emitted_model")
        obj, svg = result["attempts"]
        for invalid in (dict(source_unchanged=False), dict(attempts=[]), dict(dimension=3),
                        dict(reference="other.svg"), dict(status="reference_reported_empty"),
                        dict(attempts=[dict(obj, exit_code=137), svg]),
                        dict(attempts=[obj, dict(svg, external_containment_reached=True)]),
                        dict(attempts=[obj, dict(svg, exit_code=False)]),
                        dict(attempts=[obj, dict(svg, exit_code=1)])):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                self.replay_reference(dict(result, **invalid))

    def test_reference_crash_overrides_svg_empty_marker(self):
        result = self.reference_case(
            'import os, signal, sys\nfrom pathlib import Path\n'
            'if Path(sys.argv[sys.argv.index("-o") + 1]).suffix == ".obj":\n'
            '    print("Current top level object is not a 3D object.", flush=True)\n'
            '    raise SystemExit(1)\n'
            'print("Current top level object is empty.", flush=True)\n'
            'os.kill(os.getpid(), signal.SIGKILL)\n', "svg-crash")
        self.assertEqual(result["status"], "reference_process_failed")
        self.assertEqual([x["exit_code"] for x in result["attempts"]], [1, 137])

    def test_reference_crash_does_not_retry_dimension_marker(self):
        result = self.reference_case(
            'import os, signal\n'
            'print("Current top level object is not a 3D object.", flush=True)\n'
            'os.kill(os.getpid(), signal.SIGKILL)\n', "dimension-crash")
        self.assertEqual(result["status"], "reference_process_failed")
        self.assertEqual(len(result["attempts"]), 1)

    def test_reference_normal_empty_markers_still_work(self):
        for stage in ["obj", "svg"]:
            for code in [0, 1]:
                with self.subTest(stage=stage, exit_code=code):
                    body = 'import sys\nfrom pathlib import Path\n'
                    if stage == "svg":
                        body += (
                            'if Path(sys.argv[sys.argv.index("-o") + 1]).suffix == ".obj":\n'
                            '    print("Current top level object is not a 3D object.")\n'
                            '    raise SystemExit(1)\n')
                    body += ('print("Current top level object is empty.")\n'
                             f'raise SystemExit({code})\n')
                    result = self.reference_case(body, f"normal-{stage}-{code}")
                    self.assertEqual(result["status"], "reference_reported_empty")
                    self.assertEqual(len(result["attempts"]), 1 if stage == "obj" else 2)
                    self.assertEqual(self.replay_reference(result), result["status"])

    def test_native_address_space_limit_is_enforced_before_evaluation(self):
        self.check_address_space_limit(reference=False)

    def test_reference_address_space_limit_is_enforced_before_evaluation(self):
        self.check_address_space_limit(reference=True)

    def check_address_space_limit(self, reference):
        collector = NATIVE.COLLECTOR
        previous_limit = getattr(collector, "ADDRESS_SPACE_BYTES", None)
        previous_backend = collector.BACKEND
        limit = 96 * 1024 * 1024
        body = """import json, resource, sys
from pathlib import Path
observed = {"limit": resource.getrlimit(resource.RLIMIT_AS)}
try:
    data = bytearray(128 * 1024 * 1024)
    observed["allocation_denied"] = False
except MemoryError:
    observed["allocation_denied"] = True
Path(__file__).with_name("limit.json").write_text(json.dumps(observed))
raise SystemExit(23)
"""
        worker = self.fake(body)
        try:
            collector.ADDRESS_SPACE_BYTES = limit
            if reference:
                collector.BACKEND = worker
                result, _ = collector.attempt(self.source, self.folder, "obj", 30)
            else:
                result = NATIVE.invoke(self.source, None, self.folder, worker=worker)
            observed = json.loads((self.folder / "limit.json").read_text())
            self.assertEqual(observed["limit"], [limit, limit])
            self.assertTrue(observed["allocation_denied"])
            self.assertEqual(result["exit_code"], 23)
            self.assertEqual(result["external_address_space_bytes"], limit)
            if not reference:
                self.assertEqual(result["status"], "native_process_failed")
        finally:
            collector.ADDRESS_SPACE_BYTES = previous_limit
            collector.BACKEND = previous_backend

    def test_nonzero_exit_overrides_even_valid_receipt(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": True})
        result = NATIVE.invoke(self.source, None, self.folder, worker=self.fake("raise SystemExit(17)\n"))
        self.assertEqual(result["status"], "native_process_failed")
        self.assertEqual(result["exit_code"], 17)

    def test_timeout_overrides_even_valid_receipt(self):
        self.envelope({"status": "represented_sets_equal", "continuation_identity_empty": True})
        result = NATIVE.invoke(self.source, None, self.folder, seconds=0.1,
                              worker=self.fake("import time\ntime.sleep(30)\n"))
        self.assertEqual(result["status"], "native_external_containment")
        self.assertTrue(result["external_containment_reached"])

    def test_no_receipt_after_clean_exit_is_failure(self):
        result = NATIVE.invoke(self.source, None, self.folder, worker=self.fake("pass\n"))
        self.assertEqual(result["status"], "native_receipt_missing")


if __name__ == "__main__":
    unittest.main(verbosity=2)
