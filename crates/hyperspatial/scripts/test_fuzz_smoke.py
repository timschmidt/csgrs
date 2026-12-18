"""Reject successful libFuzzer exits that never leave seed initialization."""
import contextlib
import hashlib
import importlib.util
import io
import json
import re
from pathlib import Path
import subprocess
import sys
import tempfile
import tomllib
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location("fuzz_smoke", Path(__file__).with_name("fuzz-smoke.py"))
fuzz_smoke = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fuzz_smoke)


class MutationEvidenceTests(unittest.TestCase):
    def test_actual_seed_only_epsilon_run_is_rejected(self):
        log = "#310\tINITED cov: 10006 ft: 33292 corp: 182/1092b\n#310\tDONE cov: 10006 ft: 33292 corp: 182/1092b\nDone 310 runs in 1912 second(s)\n"
        self.assertEqual(fuzz_smoke.mutation_evidence(log), {
            "initialized_runs": 310, "completed_runs": 310, "mutated": False,
        })

    def test_completed_mutation_is_recorded(self):
        log = "#261\tINITED cov: 9253 ft: 30656\n#512\tNEW cov: 9261 ft: 31999\n#746\tDONE cov: 9261 ft: 31999\nDone 746 runs in 1804 second(s)\n"
        self.assertEqual(fuzz_smoke.mutation_evidence(log), {
            "initialized_runs": 261, "completed_runs": 746, "mutated": True,
        })

    def test_incomplete_fixed_input_and_out_of_order_logs_are_rejected(self):
        for log in ["", "Executed fixed input in 12084 ms", "#16 pulse cov: 100", "#18 INITED cov: 100", "#42 DONE cov: 100", "#19 DONE\n#18 INITED", "#42 INITED\n#41 DONE"]:
            with self.subTest(log=log):
                self.assertFalse(fuzz_smoke.mutation_evidence(log)["mutated"])

    def test_single_complete_run_with_matching_totals_required(self):
        """A second campaign or incomplete terminal cannot establish progress."""
        start = "#1\tINITED cov: 10\n"
        end = "#2\tDONE   cov: 12\n"
        summary = "Done 2 runs in 1 second(s)\n"
        for log in (start + end, start + end + "Done 1 runs in 1 second(s)\n",
                    start + start + end + summary, start + end + end + summary,
                    start + end + summary * 2, start + summary + end,
                    (start + end + summary) * 2, "#1\nINITED\n" + end + summary,
                    "#0 INITED\n" + end + summary, end + start + end + summary):
            with self.subTest(log=log):
                self.assertFalse(fuzz_smoke.mutation_evidence(log)["mutated"])


class CampaignTests(unittest.TestCase):
    """Use real seed preparation and report writing with a controlled fuzzer."""

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.output = Path(temp.name)
        self.selected = self.output / "selected"
        self.selected.mkdir()

    def campaign(self, *options, seed=20261018, exit_code=0, all_targets=False):
        """Supply a single successful transcript, varying exit status and actual seed."""
        def run(command, **kwargs):
            kwargs["stdout"].write(f"INFO: Seed: {seed}\n#12 INITED\n#13 DONE\n"
                                   "Done 13 runs in 0 second(s)\n")
            return subprocess.CompletedProcess(command, exit_code)

        args = ["fuzz-smoke.py", "--output", str(self.output)]
        if not all_targets:
            args.extend(["--targets", "normal_offset"])
        args.extend(options)
        with patch.object(sys, "argv", args), patch.object(subprocess, "run", run), \
             patch.object(subprocess, "check_output", return_value="fixture"), \
             contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return fuzz_smoke.main()

    def test_guide_matches_clean_campaign(self):
        """Check the documented default budgets and distinct initial files before mutation."""
        package = fuzz_smoke.CRATE / "fuzz"
        targets = tomllib.loads((package / "Cargo.toml").read_text())["bin"]
        self.assertCountEqual(fuzz_smoke.TARGETS, [target["name"] for target in targets])
        guide = (package / "README.md").read_text()
        rows = re.findall(r"^\| `(\w+)` \| (\d+) \| (\d+) \| (`--[a-z-]+-corpus`|—) \|$", guide, re.M)
        self.assertCountEqual([row[0] for row in rows], fuzz_smoke.TARGETS)
        self.assertEqual(self.campaign(all_targets=True), 0)
        report = json.loads((self.output / "report.json").read_text())
        campaigns = {row["target"]: row for row in report["campaigns"]}
        for target, count, seconds, option in rows:
            with self.subTest(target=target):
                self.assertEqual(len(campaigns[target]["input_corpus"]), int(count))
                self.assertEqual(report["campaign_seconds"][target], int(seconds))
                prefix = fuzz_smoke.DIRECTED.get(target)
                expected = f"`--{prefix.replace('_', '-')}-corpus`" if prefix else "—"
                self.assertEqual(option, expected)

    def test_directed_cases_and_source_hashes_are_replayable(self):
        """Include the predicate dependency, manifests and the actual directed bytes."""
        data = bytes.fromhex("abcdef123456")
        (self.selected / "picked").write_bytes(data)
        self.assertEqual(self.campaign("--selected-corpus", str(self.selected)), 0)
        report = json.loads((self.output / "report.json").read_text())
        self.assertEqual(report["campaigns"][0]["input_corpus"][data.hex()], data.hex())
        for path in ("Cargo.toml", "crates/hyperspatial/fuzz/Cargo.toml",
                     "crates/hyperlimit/Cargo.toml", "crates/hyperlimit/src/predicate.rs"):
            with self.subTest(path=path):
                digest = hashlib.sha256((fuzz_smoke.ROOT / path).read_bytes()).hexdigest()
                self.assertEqual(report["source_sha256"].get(path), digest)

    def test_directed_inputs_must_reach_the_six_byte_target_intact(self):
        """An empty selection, skipped short input or truncated long one loses evidence."""
        for length in (None, 5, 7):
            if length is not None:
                (self.selected / "picked").write_bytes(bytes(length))
            with self.subTest(length=length):
                with self.assertRaises(SystemExit) as error:
                    self.campaign("--selected-corpus", str(self.selected))
                self.assertEqual(error.exception.code, 2)

    def test_invalid_arguments_cannot_overwrite_logs_or_wrap_native_flags(self):
        """Keep each campaign unique and numeric flags within their driver types."""
        for options in (("normal_offset",), ("--targets", "normal_offset"),
                        ("--seconds", str(2**31)), ("--seed", "-1"), ("--seed", str(2**32))):
            with self.subTest(options=options):
                with self.assertRaises(SystemExit) as error:
                    self.campaign(*options)
                self.assertEqual(error.exception.code, 2)

    def test_seed_and_status_must_agree_with_report(self):
        """Zero requests a generated seed, while an explicit seed must match."""
        self.assertEqual(self.campaign(exit_code=1), 1)
        self.assertEqual(self.campaign(seed=42), 1)
        self.assertEqual(self.campaign("--seed", "0", seed=42), 0)
        report = json.loads((self.output / "report.json").read_text())
        self.assertEqual(report["campaigns"][0]["actual_seed"], 42)


if __name__ == "__main__":
    unittest.main()
