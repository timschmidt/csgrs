"""Check the cross-stack command plan without running a removal campaign."""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
GATE = ROOT / "crates/hypercurve/scripts/prepared-removal-all-hyper-gate.sh"
WORKSPACES = (ROOT, ROOT / "crates/hypervoxel")


class PreparedGate(unittest.TestCase):
    """Exercise the real gate with a recording Cargo and isolated evidence."""

    def setUp(self):
        """Keep Git real and make the benchmark driver observable and fallible."""
        temp = tempfile.TemporaryDirectory(prefix="prepared gate ")
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.artifacts = self.root / "logs"
        self.report = self.root / "immediate"
        self.report.write_text("test fixture only\n")
        self.commands = self.root / "commands"
        self.commands.touch()
        cargo = self.root / "cargo"
        cargo.write_text(
            '#!/bin/bash\n'
            'printf "%s\t%s\n" "$PWD" "$*" >> "$COMMANDS"\n'
            'echo "recorded $*"\n'
            'if [[ "$1" == "$FAIL_PHASE" ]]; then exit 42; fi\n'
        )
        cargo.chmod(0o755)

    def invoke(self, *options, fail=""):
        """Use an unrelated working directory and preserve both output streams."""
        env = dict(os.environ, COMMANDS=str(self.commands), FAIL_PHASE=fail,
                   PATH=str(self.root) + os.pathsep + os.environ["PATH"])
        return subprocess.run(
            ["bash", GATE, "--immediate-evidence", self.report, "--artifacts",
             self.artifacts, *options], cwd=self.root, env=env, text=True, capture_output=True,
        )

    def test_workspace_coverage(self):
        """Every top-level Hyper package must belong to a scheduled workspace."""
        manifests = set()
        for root in WORKSPACES:
            metadata = json.loads(subprocess.check_output(
                ["cargo", "metadata", "--locked", "--offline", "--no-deps", "--all-features",
                 "--format-version", "1"], cwd=root,
            ))
            self.assertEqual(Path(metadata["workspace_root"]), root)
            manifests.update(Path(p["manifest_path"]) for p in metadata["packages"])
        self.assertFalse(set(ROOT.glob("crates/hyper*/Cargo.toml")) - manifests)

    def test_phase_order_and_logs(self):
        """Order both workspaces' tests before benchmarks and record the report hash."""
        for options, phases in [
            ([], ["test", "bench"]),
            (["--correctness-only"], ["test"]),
            (["--performance-only"], ["bench"]),
        ]:
            with self.subTest(options=options):
                self.artifacts = self.root / f"logs-{len(phases)}-{phases[0]}"
                self.commands.write_text("")
                result = self.invoke(*options)
                self.assertEqual(result.returncode, 0, result.stderr)
                expected = [
                    f"{root}\t{phase} --locked --workspace --all-features"
                    + (" --all-targets" if phase == "test" else "")
                    for phase in phases for root in WORKSPACES
                ]
                self.assertEqual(self.commands.read_text().splitlines(), expected)
                logs = list(self.artifacts.glob("*.log"))
                self.assertEqual(len(logs), len(expected))
                for path in logs:
                    self.assertIn("recorded ", path.read_text())
                source = (self.artifacts / "source-state.txt").read_text()
                self.assertIn(hashlib.sha256(self.report.read_bytes()).hexdigest(), source)
                self.assertTrue((self.artifacts / "source-state-after.txt").read_text())

    def test_contradictory_phases(self):
        """A zero-command campaign must never report successful completion."""
        result = self.invoke("--correctness-only", "--performance-only")
        self.assertEqual(result.returncode, 2)
        self.assertFalse(self.commands.read_text())

    def test_protect_evidence(self):
        """Reject an empty or missing input and avoid overwriting an input alias."""
        self.report.unlink()
        self.assertEqual(self.invoke().returncode, 2)
        self.report.touch()
        self.assertEqual(self.invoke().returncode, 2)
        self.report.write_text("preserve me")
        self.artifacts.mkdir()
        (self.artifacts / "source-state.txt").hardlink_to(self.report)
        self.assertEqual(self.invoke().returncode, 2)
        self.assertEqual(self.report.read_text(), "preserve me")
        self.assertFalse(self.commands.read_text())

    def test_failure_stops_pipeline(self):
        """Do not benchmark after a failed correctness command piped through tee."""
        result = self.invoke(fail="test")
        self.assertEqual(result.returncode, 42)
        self.assertEqual(len(self.commands.read_text().splitlines()), 1)
        self.assertNotIn("completed", result.stdout)


if __name__ == "__main__":
    unittest.main()
