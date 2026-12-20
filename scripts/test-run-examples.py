#!/usr/bin/env python3
"""Run the repository example smoke check against small, real Cargo fixtures."""
import os
from pathlib import Path
import subprocess
import tempfile
import tomllib
import unittest


RUNNER = Path(__file__).resolve().with_name("run-examples.sh")


class ExampleArtifacts(unittest.TestCase):
    """Check discovery, executable selection and output isolation through the shell entry point."""

    def test_readme_renderer_declares_both_fonts(self):
        """Building without default features still needs both text renderers."""
        manifest = RUNNER.parents[1] / "Cargo.toml"
        examples = tomllib.loads(manifest.read_text())["example"]
        renderer, = (item for item in examples if item["name"] == "readme_renders")
        self.assertLessEqual({"truetype-text", "hershey-text"}, set(renderer["required-features"]))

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
name = "assembly_manual"
path = "tools/outputs.rs"

[[example]]
name = "readme_renders"
path = "tools/renders.rs"

[[example]]
name = "library"
path = "tools/library.rs"
crate-type = ["rlib"]
''')
            (root / "examples/source.rs").write_text(
                'fn main() { assert!(cfg!(feature = "fixture")); std::fs::write("generated", "ok").unwrap(); }')
            (root / "tools/library.rs").write_text("pub fn example() {}")
            manual = root / "tools/outputs.rs"
            manual.write_text('''fn main() {
    let dir = std::path::PathBuf::from(std::env::var_os("ASSEMBLY_MANUAL_OUTPUT_DIR").unwrap());
    assert!(dir.starts_with(std::env::current_dir().unwrap()));
    std::fs::create_dir_all(&dir).unwrap();
    for file in ["0-assembled.svg", "0-exploded.svg", "manual.md"] {
        std::fs::write(dir.join(file), "fixture").unwrap();
    }
}''')
            (root / "tools/renders.rs").write_text('''fn main() {
    let dir = std::path::PathBuf::from(std::env::var_os("README_RENDER_OUTPUT_DIR").unwrap());
    assert!(dir.starts_with(std::env::current_dir().unwrap()));
}''')
            atlas = root / "tools/atlas.rs"
            atlas.write_text('''fn main() {
    let path = std::env::args().skip_while(|v| v != "--out").nth(1).unwrap();
    std::fs::write(path, r#"{"format":"perf-atlas/1","crate":"csgrs","operations":[]}"#).unwrap();
}''')
            env = dict(os.environ, CARGO_TARGET_DIR="relative build", CARGO_NET_OFFLINE="true",
                       ASSEMBLY_MANUAL_OUTPUT_DIR=str(root), README_RENDER_OUTPUT_DIR=str(root))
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
            manual.write_text("fn main() {}")
            atlas.write_text("fn main() {}")
            result = run()
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("perf_atlas: fail", result.stdout)
            self.assertIn("assembly_manual: fail", result.stdout)


if __name__ == "__main__":
    unittest.main()
