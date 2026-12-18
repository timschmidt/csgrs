#!/usr/bin/env python3
"""Check workspace ownership in the HyperDRC fixture and parser benchmarks."""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


def benchmark(name: str) -> Path:
    """Ask Cargo for the executable so the test honors custom target directories."""
    build = subprocess.run(
        [
            "cargo", "build", "--locked", "-p", "hyperdrc", "--bench", name,
            "--message-format=json",
        ],
        cwd=Path(__file__).resolve().parents[1],
        capture_output=True,
        text=True,
        check=True,
    )
    for line in build.stdout.splitlines():
        event = json.loads(line)
        if event.get("target", {}).get("name") == name and event.get("executable"):
            return Path(event["executable"])
    raise AssertionError("Cargo did not report the requested benchmark executable")


def run_benchmark(name: str, root: Path, prepare: str = "") -> subprocess.CompletedProcess:
    """Prepare the temporary root before exec so setup and benchmark share a PID on POSIX."""
    executable = benchmark(name)
    return subprocess.run(
        [
            sys.executable,
            "-c",
            "import os, sys\n" + prepare + "\nos.execv(sys.argv[1], sys.argv[1:])",
            str(executable),
        ],
        cwd=root,
        env=dict(os.environ, TMPDIR=str(root), TMP=str(root), TEMP=str(root), PATH=""),
        capture_output=True,
        text=True,
    )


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
