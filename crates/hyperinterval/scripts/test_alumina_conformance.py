"""Exercise the Alumina Q30 runner without requiring an external firmware tree."""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


RUNNER = Path(__file__).with_name("alumina_conformance.py").resolve()
CASES = ("q30_boundary_cartesian_matrix_matches", "q30_extreme_ratio_matrix_matches",
         "q30_deterministic_random_matrix_matches")
CLOCK = ("fractional_edges_require_the_outward_radius", "inverse_bounds_are_tight_for_points_and_spans",
         "inverse_bounds_respect_the_time_domain", "drift_intersection_rounds_both_inverse_edges_outward")


def tests(names):
    """Model the cost binary's empty harness and the differential test executable."""
    return (f"running {len(names)} tests\n"
            + "".join(f"test {name} ... ok\n" for name in names)
            + f"test result: ok. {len(names)} passed; 0 failed; 0 ignored; "
              "0 measured; 0 filtered out; finished in 0.01s\n")


def samples():
    """Generate the fixed five-operation, alternating paired CSV schedule."""
    rows = ["operation,sample,backend,elapsed_ns,completed_operations,checksum"]
    # Pin the observed release CSV separately from the runner's ratio oracle.
    for operation, checksum in [
        ("add", 7782270735778562048),
        ("subtract", 5476370556255158272),
        ("multiply", 1008825010376130560),
        ("divide", 768649520060809216),
        ("square", 648526042922745856),
    ]:
        for sample in range(30):
            for slot in range(2):
                backend = ("legacy", "shared")[(sample + slot) % 2]
                rows.append(f"{operation},{sample},{backend},1000,65536,{checksum}")
    return rows


class Client(unittest.TestCase):
    """Only complete paired evidence may produce a successful result."""

    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="q30 ")
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.firmware = self.root / "firmware-\U0001f4d0"
        crate = self.firmware / "crates/alumina-foc"
        crate.mkdir(parents=True)
        (crate / "Cargo.toml").touch()
        for args in (["init", "-q"], ["add", "."], ["-c", "user.name=Test",
                     "-c", "user.email=test@localhost", "commit", "-qm", "fixture"]):
            subprocess.run(["git", *args], cwd=self.firmware, check=True)
        cargo = self.root / "cargo"
        cargo.write_text('#!/bin/sh\ncat "$FIXTURE/$2"\n')
        cargo.chmod(0o755)

    def invoke(self, label, names=CASES, rows=None, *, clock=False, extra=""):
        """Substitute zero-exit Cargo commands and inspect the actual report on disk."""
        (self.root / "test").write_text(tests([]) + extra + tests(names))
        (self.root / "run").write_text("\n".join(samples() if rows is None else rows) + "\n")
        output = self.root / label
        run = subprocess.run(
            [sys.executable, RUNNER, "--firmware", self.firmware, "--output", output, "--bench",
             *(["--clock"] if clock else [])],
            env=dict(os.environ, FIXTURE=str(self.root), PATH=str(self.root) + os.pathsep + os.environ["PATH"]),
            capture_output=True, text=True,
        )
        return run, output

    def test_reports(self):
        """Distinguish missing comparisons from complete runs and preserve the test command."""
        for label, names in [("complete", CASES), ("empty", []), ("short", CASES[1:]),
                             ("duplicate", CASES[:2] + CASES[:1])]:
            with self.subTest(label=label):
                run, output = self.invoke(label, names)
                self.assertEqual(run.returncode == 0, label == "complete", run.stderr)
                result = json.loads((output / "result.json").read_text())
                self.assertEqual(result["exit"], run.returncode)
                self.assertIn("test", result.get("test_command", []))
                self.assertEqual((output / "samples.csv").exists(), label == "complete")

    def test_clock(self):
        """Require independent, complete clock and Q30 runs before allowing sampling."""
        import tomllib

        for name in ("alumina-clock", "alumina-protocol"):
            crate = self.firmware / "crates" / name
            (crate / "src").mkdir(parents=True)
            (crate / "Cargo.toml").touch()
        source = self.firmware / "crates/alumina-clock/src/lib.rs"
        source.write_bytes(b"// local change\n")
        for label, names, extra in [
            ("complete", CASES, tests(CLOCK)), ("missing", CASES, ""),
            ("duplicated", CASES, tests(CASES)), ("short", CASES, tests(CLOCK[:-1])),
            ("no-q30", [], tests(CLOCK)), ("unexpected", CASES, tests(CLOCK) * 2),
        ]:
            with self.subTest(label=label):
                run, output = self.invoke(label, names, clock=True, extra=extra)
                self.assertEqual(run.returncode, int(label != "complete"), run.stderr)
                result = json.loads((output / "result.json").read_text())
                self.assertEqual(result["firmware_clock_sha256"], hashlib.sha256(source.read_bytes()).hexdigest())
                self.assertEqual((output / "samples.csv").exists(), label == "complete")
                manifest = tomllib.loads((output / "Cargo.toml").read_text())
                self.assertEqual([test["name"] for test in manifest["test"]], ["q30", "clock"])
                for name in ("alumina-clock", "alumina-protocol"):
                    self.assertEqual(manifest["dev-dependencies"][name]["path"],
                                     str(self.firmware / "crates" / name))

    def test_manifest_unicode(self):
        """Supplementary Unicode characters need a literal TOML path or a full scalar escape."""
        import tomllib

        _, output = self.invoke("unicode")
        source = (output / "Cargo.toml").read_text()
        manifest = tomllib.loads(source)
        self.assertNotIn("dev-dependencies", manifest)
        self.assertEqual(manifest["dependencies"]["alumina-foc"]["path"],
                         str(self.firmware / "crates/alumina-foc"))

    def test_partial_cost(self):
        """Reject damaged ordering, workload size, elapsed time and checksum evidence."""
        rows = samples()
        for label, data in [
            ("header", rows[1:]), ("truncated", rows[:-1]), ("extra", rows + rows[-1:]),
            ("order", [rows[0], rows[2], rows[1], *rows[3:]]),
            ("time", rows[:-1] + [rows[-1].replace("1000", "nan")]),
            ("calls", rows[:-1] + [rows[-1].replace("65536", "1")]),
            ("checksum", rows[:-1] + [rows[-1][:-1] + "1"]),
            ("uniform", [rows[0]] + [row.rsplit(",", 1)[0] + ",0" for row in rows[1:]]),
        ]:
            with self.subTest(label=label):
                run, output = self.invoke(label, rows=data)
                self.assertNotEqual(run.returncode, 0)
                self.assertEqual(json.loads((output / "result.json").read_text())["exit"], run.returncode)

    def test_existing_log(self):
        """A missing manifest cannot make earlier evidence disposable."""
        log = self.root / "used/test.log"
        log.parent.mkdir()
        log.write_text("previous")
        run, _ = self.invoke("used")
        self.assertEqual(run.returncode, 2)
        self.assertEqual(log.read_text(), "previous")


if __name__ == "__main__":
    unittest.main()
