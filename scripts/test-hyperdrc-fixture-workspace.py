#!/usr/bin/env python3
"""Check workspace ownership in the HyperDRC tests and benchmarks."""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


def executable(name: str, *target: str) -> Path:
    """Ask Cargo for the executable so the test honors custom target directories."""
    build = subprocess.run(
        [
            "cargo", *target, "--locked", "-p", "hyperdrc",
            "--message-format=json",
        ],
        cwd=Path(__file__).resolve().parents[1],
        capture_output=True,
        text=True,
        check=True,
    )
    for line in build.stdout.splitlines():
        event = json.loads(line)
        if (event.get("target", {}).get("name") == name and event.get("executable")
                and "bin" not in event["target"]["kind"]):
            return Path(event["executable"])
    raise AssertionError("Cargo did not report the requested executable")


def run_benchmark(name: str, root: Path, prepare: str = "") -> subprocess.CompletedProcess:
    """Prepare the temporary root before exec so setup and benchmark share a PID on POSIX."""
    program = executable(name, "build", "--bench", name)
    return subprocess.run(
        [
            sys.executable,
            "-c",
            "import os, sys\n" + prepare + "\nos.execv(sys.argv[1], sys.argv[1:])",
            str(program),
        ],
        cwd=root,
        env=dict(os.environ, TMPDIR=str(root), TMP=str(root), TEMP=str(root), PATH=""),
        capture_output=True,
        text=True,
    )


@unittest.skipUnless(os.name == "posix", "exec must preserve the process ID")
class TestWorkspace(unittest.TestCase):
    """Exercise old fixture names in a fresh temporary root for each harness."""

    @classmethod
    def setUpClass(cls):
        """Build the real test executables, including the report writers."""
        cls.programs = {
            name: executable(name, "test", "--no-run", "--release", "--all-features", *args)
            for name, args in (
                ("hyperdrc", ["--lib"]),
                ("kicad_pad_sources", ["--test", "kicad_pad_sources"]),
                ("kicad_track_failures", ["--test", "kicad_track_failures"]),
            )
        }

    def test_existing_paths_survive(self):
        """Selected tests must neither reuse an existing file nor clear a directory."""
        cases = [
            ("hyperdrc", "app::tests::complex_fixture_corruption_fails_and_valid_extraction_retains_contents",
             "hyperdrc-complex-project-fixture-corruption-{pid}/keep"),
            ("hyperdrc", "io::tests::gerber_directory_discovery_is_sorted_and_records_origin",
             "hyperdrc-io-dir-{pid}/keep"),
            ("hyperdrc", "kicad::tests::parses_basic_kicad_board_features",
             "hyperdrc-basic.kicad_pcb"),
            ("hyperdrc", "config::tests::rejects_malformed_config_json",
             "hyperdrc-bad-config-{pid}.json"),
            ("hyperdrc", "sqlite_report::tests::writes_queryable_sqlite_report",
             "hyperdrc-report-{pid}.sqlite"),
            ("hyperdrc", "arrow_report::tests::writes_readable_arrow_report",
             "hyperdrc-report-{pid}.arrow"),
            ("hyperdrc", "parquet_report::tests::writes_readable_parquet_report",
             "hyperdrc-report-{pid}.parquet"),
            ("kicad_track_failures", "valid_source_controls_preserve_metadata_and_known_membership",
             "hyperdrc-track-failure-{pid}-0.kicad_pcb"),
            ("kicad_pad_sources", "decimal_circle_diameter_is_halved_after_exact_parsing",
             "hyperdrc-pad-source-{pid}-0.kicad_pcb"),
            ("kicad_track_failures", "cli_preserves_source_diagnostic_and_cannot_allow_a_failed_load",
             "hyperdrc-track-cli-{pid}.kicad_pcb"),
        ]
        for name, test, marker in cases:
            with self.subTest(test=test), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                child = subprocess.run(
                    [sys.executable, "-c", """
import os, sys
from pathlib import Path
path = Path(sys.argv[1].format(pid=os.getpid()))
path.parent.mkdir(exist_ok=True)
path.write_bytes(b"untouched")
print(path, flush=True)
os.execv(sys.argv[2], sys.argv[2:])
""", marker, str(self.programs[name]), "--exact", test],
                    cwd=root, env=dict(os.environ, TMPDIR=directory, TEMP=directory, TMP=directory),
                    capture_output=True, text=True,
                )
                self.assertEqual(child.returncode, 0, child.stdout + child.stderr)
                self.assertIn("1 passed; 0 failed", child.stdout)
                path = root / child.stdout.splitlines()[0]
                self.assertTrue(path.is_file(), f"test removed {path}")
                self.assertEqual(path.read_bytes(), b"untouched")
                self.assertEqual(set(root.rglob("*")), {path, path.parent} - {root})

    def test_failed_extraction_leaves_no_workspace(self):
        """Force the smoke tests to unwind before their normal cleanup."""
        for suite in ("gerber_package", "kicad_board"):
            test = f"zz_complex_project_performance_tests::{suite}_completes_smoke_check_suite"
            with self.subTest(test=test), tempfile.TemporaryDirectory() as directory:
                child = subprocess.run(
                    [str(self.programs["hyperdrc"]), "--exact", test, "--nocapture"],
                    cwd=directory, capture_output=True, text=True,
                    env=dict(os.environ, PATH="", TMPDIR=directory, TMP=directory, TEMP=directory,
                             HYPERDRC_REQUIRE_COMPLEX_FIXTURES="1"),
                )
                self.assertNotEqual(child.returncode, 0)
                self.assertRegex(child.stderr, "cannot run unzip|required complex project fixture is missing")
                self.assertEqual(list(Path(directory).iterdir()), [])


class ParserWorkspace(unittest.TestCase):
    """Check ownership and cleanup of the synthetic KiCad board."""

    @unittest.skipUnless(os.name == "posix", "exec must preserve the process ID")
    def test_existing_board_survives(self):
        """A benchmark must leave an unrelated file at the former PID path untouched."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            child = run_benchmark("parser_geometry_smoke", root, """
from pathlib import Path
old = Path(f"hyperdrc-bench-kicad-graphics-{os.getpid()}.kicad_pcb")
old.write_text("untouched")
print(old, flush=True)
""")
            self.assertEqual(child.returncode, 0, child.stderr)
            self.assertIn("kicad_footprint_graphics_load_1k ms=", child.stdout)
            self.assertIn("parser_geometry_smoke total_ms=", child.stdout)
            marker = root / child.stdout.splitlines()[0]
            self.assertEqual(list(root.iterdir()), [marker])
            self.assertEqual(marker.read_text(), "untouched")


class FixtureWorkspace(unittest.TestCase):
    """Force unzip lookup to fail inside an isolated temporary root."""

    def run_without_unzip(self, root: Path, prepare: str = "") -> None:
        """Require the benchmark to report the missing tool."""
        child = run_benchmark("fixture_smoke", root, prepare)
        self.assertNotEqual(child.returncode, 0)
        self.assertIn("fixture_smoke: failed to run unzip", child.stderr)

    def test_unwind_removes_extraction_directory(self):
        """A failed extraction must leave no package or workspace behind."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.run_without_unzip(root)
            self.assertEqual(list(root.iterdir()), [])

    @unittest.skipUnless(os.name == "posix", "exec must preserve the process ID")
    def test_existing_directory_survives(self):
        """A PID match does not grant ownership of an existing directory."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.run_without_unzip(root, """
from pathlib import Path
old = Path(f"hyperdrc-fixture-smoke-{os.getpid()}")
old.mkdir()
(old / "keep").write_text("untouched")
""")
            entries = list(root.iterdir())
            self.assertEqual(len(entries), 1)
            marker = entries[0] / "keep"
            self.assertTrue(marker.is_file(), "the benchmark removed a pre-existing marker")
            self.assertEqual(marker.read_text(), "untouched")


if __name__ == "__main__":
    unittest.main()
