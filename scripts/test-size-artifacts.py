"""Exercise native size scripts with an older binary outside Cargo's active target."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class SizeArtifacts(unittest.TestCase):
    """Cargo uses target/TRIPLE/PROFILE when the host is an explicit target."""

    def test_library_outputs(self):
        """Require the shared and static outputs of the same completed build."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            manifest = str(root / "Cargo.toml")
            paths = [str(root / ("libexample." + ext)) for ext in ("so", "a")]
            for path in paths:
                Path(path).touch()
            artifact = {"reason": "compiler-artifact", "manifest_path": manifest,
                        "filenames": paths, "profile": {"test": False}}
            done = {"reason": "build-finished", "success": True}

            def verify(*messages):
                """Supply a complete or deliberately damaged Cargo stream."""
                return subprocess.run(
                    [sys.executable, ROOT / "scripts/release-consumer-artifacts.py",
                     "--expect-files", manifest, *paths],
                    input="\n".join(map(json.dumps, messages)), text=True, capture_output=True,
                )

            self.assertEqual(verify(artifact, done).returncode, 0)
            for records in [
                [artifact], [artifact, dict(done, success=False)], [done, artifact],
                [artifact, done, done], [artifact, artifact, done],
                [dict(artifact, profile={"test": True}), done],
                [dict(artifact, filenames=paths[:1]), done],
                [dict(artifact, manifest_path="elsewhere"), done],
            ]:
                with self.subTest(records=records):
                    self.assertNotEqual(verify(*records).returncode, 0)
            Path(paths[1]).unlink()
            self.assertNotEqual(verify(artifact, done).returncode, 0)

    def test_reused_target(self):
        """A successful redirected build cannot authorize reading the previous path."""
        host = next(line.split()[1] for line in subprocess.check_output(
            ["rustc", "-vV"], text=True).splitlines() if line.startswith("host: "))
        with tempfile.TemporaryDirectory(prefix="size report ") as directory:
            root = Path(directory)
            tools = root / "scripts"
            tools.mkdir()
            shutil.copy(ROOT / "scripts/release-consumer-artifacts.py", tools)
            # Stop at the first size report. The actual Cargo build must succeed.
            stat = tools / "stat"
            stat.write_text("#!/bin/sh\nexit 87\n")
            stat.chmod(0o755)
            for prefix, variable, binary, mode in [
                ("crates/hypertri", "HYPERTRI", "hypertri-size-harness", "core"),
                ("crates/hypermesh", "HYPERMESH", "hypermesh-size-harness", "default"),
                ("", "CSGRS", "primitive", "primitive"),
            ]:
                with self.subTest(mode=mode):
                    relative = Path(prefix) / "benchmarks/size-harness"
                    harness = root / relative
                    (harness / "src").mkdir(parents=True)
                    shutil.copy(ROOT / relative / "measure.sh", harness)
                    (harness / "src/main.rs").write_text("fn main() {}\n")
                    (harness / "Cargo.toml").write_text(
                        f'[package]\nname="{binary}"\nversion="1.0.0"\nedition="2024"\n[workspace]\n'
                    )
                    target = root / variable
                    output = target if prefix else target / "harness"
                    stale = output / "release" / binary
                    stale.parent.mkdir(parents=True)
                    stale.write_text("old")
                    env = dict(os.environ, CARGO_NET_OFFLINE="true", CARGO_BUILD_TARGET=host,
                               PATH=str(tools) + os.pathsep + os.environ["PATH"])
                    env[variable + "_SIZE_TARGET_DIR"] = str(target)
                    subprocess.run(["cargo", "generate-lockfile"], cwd=harness, env=env, check=True)
                    command = ["bash", harness / "measure.sh", mode]
                    blocked = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True)
                    self.assertTrue((output / host / "release" / binary).is_file(), blocked.stderr)
                    self.assertNotEqual(blocked.returncode, 0)
                    self.assertNotIn("native/", blocked.stdout)
                    self.assertIn("missing Cargo output", blocked.stderr)
                    # Remove the old fixture before asking Cargo to fill its original path.
                    stale.unlink()
                    del env["CARGO_BUILD_TARGET"]
                    for _ in range(2):
                        valid = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True)
                        self.assertEqual(valid.returncode, 87, valid.stderr)
                        self.assertIn("native/release/", valid.stdout)


if __name__ == "__main__":
    unittest.main()
