#!/usr/bin/env python3
"""Run the repository example smoke check against small, real Cargo fixtures."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


RUNNER = Path(__file__).resolve().with_name("run-examples.sh")


class ExampleArtifacts(unittest.TestCase):
    """Check discovery, executable selection and output isolation through the shell entry point."""

    def test_renamed_and_nested_targets_with_relative_build_directory(self):
        """A required feature, renamed example and nested target all reach their scratch cwd."""
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "examples").mkdir()
            (root / "tools").mkdir()
            (root / "src").mkdir()
            (root / "src/lib.rs").touch()
            (root / "Cargo.toml").write_text('''[package]
name = "csgrs"
version = "0.1.0"
edition = "2024"
autoexamples = false

[features]
fixture = []

[[example]]
name = "renamed"
path = "examples/source.rs"
required-features = ["fixture"]

[[example]]
name = "perf_atlas"
path = "tools/atlas.rs"

[[example]]
name = "library"
path = "tools/library.rs"
crate-type = ["rlib"]
''')
            (root / "examples/source.rs").write_text(
                'fn main() { assert!(cfg!(feature = "fixture")); std::fs::write("generated", "ok").unwrap(); }')
            (root / "tools/library.rs").write_text("pub fn example() {}")
            atlas = root / "tools/atlas.rs"
            atlas.write_text('''fn main() {
    let path = std::env::args().skip_while(|v| v != "--out").nth(1).unwrap();
    std::fs::write(path, r#"{"format":"perf-atlas/1","crate":"csgrs","operations":[]}"#).unwrap();
}''')
            env = dict(os.environ, CARGO_TARGET_DIR="relative build", CARGO_NET_OFFLINE="true")
            subprocess.run(["git", "init", "-q"], cwd=root, check=True)
            subprocess.run(["cargo", "generate-lockfile"], cwd=root, env=env, check=True)
            def run():
                """Run the actual shell script from the fixture checkout."""
                return subprocess.run([RUNNER], cwd=root, env=env, text=True, capture_output=True)
            result = run()
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("renamed: pass", result.stdout)
            self.assertIn("perf_atlas: pass", result.stdout)
            self.assertNotIn("library: pass", result.stdout)
            self.assertFalse((root / "generated").exists())
            atlas.write_text("fn main() {}")
            result = run()
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("perf_atlas: fail", result.stdout)


if __name__ == "__main__":
    unittest.main()
