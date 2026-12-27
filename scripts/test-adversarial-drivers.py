#!/usr/bin/env python3
"""Check fuzz harness documentation and exercise geometry runners with a recording Cargo."""

import json
import os
import re
from pathlib import Path
import shutil
import subprocess
import tempfile
import tomllib
import unittest

from check_fuzz_driver import DRIVER, driver_docs


ROOT = Path(__file__).resolve().parents[1]
"""Checkout supplying the scripts and the root geometry target manifest."""


class FuzzDocumentation(unittest.TestCase):
    """Catch missing callback docs before building the standalone workspaces."""

    def test_driver_headers(self):
        """Distinguish implicit keep, typed decoding and explicit corpus decisions."""
        for header, signature in [
            ("|data: &[u8]| {}", "(data: &[u8]) -> ()"),
            ("|arg: (u8, bool)| check(arg)", "(arg: (u8, bool)) -> ()"),
            ("|bytes: &[u8]| -> Corpus { Corpus::Reject }", "(bytes: &[u8]) -> Corpus"),
        ]:
            docs = driver_docs("fixture", f"libfuzzer_sys::fuzz_target!({header});")
            self.assertEqual(docs.splitlines()[-1], f"`fn __libfuzzer_sys_run{signature}`")
        for header in ["init: prepare(), |data: &[u8]| {}", "|arg: Input| -> Other {}"]:
            with self.assertRaisesRegex(ValueError, "unreviewed"):
                driver_docs("fixture", f"fuzz_target!({header});")

    def test_driver_signatures(self):
        """Bind the shared contract and per-target signature to every declared binary."""
        for manifest in [ROOT / "fuzz/Cargo.toml", *ROOT.glob("crates/*/fuzz/Cargo.toml")]:
            for target in tomllib.loads(manifest.read_text())["bin"]:
                source = manifest.parent / target["path"]
                with self.subTest(source=source):
                    text = source.read_text()
                    docs = driver_docs(source, text)
                    relative = Path(os.path.relpath(DRIVER, source.parent)).as_posix()
                    self.assertIn(f'doc = include_str!("{relative}")', text)
                    signature = docs.splitlines()[-1]
                    self.assertIn(f'doc = "\\n\\n{signature}"', text)


class GeometryDrivers(unittest.TestCase):
    """Inspect the selected targets, bounds and optional toolchains without starting campaigns."""

    def setUp(self):
        """Supply a deterministic PATH including a rustup-style Miri proxy."""
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.tools = Path(temp.name)
        for command in ("dirname", "bash", "python3"):
            (self.tools / command).symlink_to(shutil.which(command))
        cargo = self.tools / "cargo"
        cargo.write_text("""#!/usr/bin/env python3
import json, os, sys
args = sys.argv[1:]
with open(os.environ["CALLS"], "a") as log:
    print(json.dumps([args, os.getenv("RUSTFLAGS"), os.getenv("CARGO_ENCODED_RUSTFLAGS")]), file=log)
if "miri" in args:
    active = "nightly" if "+nightly" in args else "default"
    sys.exit(0 if os.getenv("MIRI") == active else 1)
if "fuzz" in args and "run" in args and os.getenv("FAIL_TARGET") in args:
    sys.exit(9)
""")
        cargo.chmod(0o755)
        (self.tools / "cargo-miri").symlink_to(cargo)
        (self.tools / "cargo-fuzz").symlink_to(cargo)

    def invoke(self, script="adversarial", **settings):
        """Capture each argument vector and both Cargo flag channels from an unrelated cwd."""
        calls = self.tools / "calls"
        calls.write_text("")
        result = subprocess.run(["bash", ROOT / "scripts" / (script + ".sh")],
                                cwd=self.tools, text=True, capture_output=True,
                                env={"PATH": str(self.tools), "CALLS": str(calls), **settings})
        return result, [json.loads(line) for line in calls.read_text().splitlines()]

    def test_root_targets(self):
        """Every declared executable runs exactly once with the requested per-target limit."""
        manifest = tomllib.loads((ROOT / "fuzz/Cargo.toml").read_text())
        result, calls = self.invoke(RUN_FUZZ_SECONDS="7")
        self.assertEqual(result.returncode, 0, result.stderr)
        runs = [args for args, _, _ in calls if "run" in args]
        self.assertCountEqual([args[-3] for args in runs], [item["name"] for item in manifest["bin"]])
        for args in runs:
            self.assertEqual(args[-2:], ["--", "-max_total_time=7"])

    def test_root_target_groups(self):
        """The user guide lists each runnable target once in its target groups."""
        manifest = tomllib.loads((ROOT / "fuzz/Cargo.toml").read_text())
        guide = (ROOT / "fuzz/README.md").read_text()
        groups = guide.split("## Target groups\n", 1)[1].split("\n## ", 1)[0]
        self.assertCountEqual(re.findall(r"`(fuzz_[^`]+)`", groups),
                              [item["name"] for item in manifest["bin"]])

    def check_guide_runs(self, directory):
        """Resolve root-level run examples against the guide's own fuzz package."""
        manifest = tomllib.loads((ROOT / directory / "Cargo.toml").read_text())
        targets = {item["name"] for item in manifest["bin"]}
        guide = (ROOT / directory / "README.md").read_text()
        commands = re.findall(r"^[ \t]*cargo (?:\+nightly )?fuzz run (.+)$", guide, re.MULTILINE)
        self.assertTrue(commands, directory)
        examples = set()
        for command in commands:
            target, *options = command.split(" -- ", 1)[0].split()
            examples.add(target)
            with self.subTest(directory=directory, target=target):
                self.assertIn(target, targets)
                self.assertEqual(options, ["--fuzz-dir", str(directory)])
        return guide, targets, examples

    def test_nested_guide_commands(self):
        """Both Cargo and cargo-fuzz should target the package named by each guide."""
        for crate in ("hyperdynamics", "hyperevolution", "hypergraphics", "hyperpack", "hyperparts",
                      "hyperphysics", "hypersdf"):
            directory = Path("crates") / crate / "fuzz"
            guide, targets, examples = self.check_guide_runs(directory)
            with self.subTest(directory=directory):
                manifests = re.findall(r"^cargo check .*?--manifest-path (\S+) --bins$",
                                       guide, re.MULTILINE)
                self.assertEqual(manifests, [str(directory / "Cargo.toml")])
                if crate == "hyperdynamics":
                    # Include the run indented under the linker flags.
                    self.assertEqual(examples, targets)
                if crate == "hyperparts":
                    # This standalone package ignores its generated lockfile.
                    self.assertNotRegex(guide, r"(?m)^cargo check .*--locked\b")

    def test_hypervoxel_targets(self):
        """Require both adapter examples and the complete inventory of HyperVoxel binaries."""
        guide, targets, examples = self.check_guide_runs(Path("crates/hypervoxel/fuzz"))
        required = {"grid_address", "triangle_solid_voxelization", "hypermesh_adapter", "voxelis_adapter"}
        self.assertTrue(required <= examples, required - examples)
        inventory = guide.split("## Targets\n", 1)[1].split("\n## ", 1)[0]
        self.assertCountEqual(re.findall(r"^- `(\w+)`", inventory, re.MULTILINE), targets)

    def test_disabled_and_invalid_duration(self):
        """Zero disables optional runs and invalid limits must never launch one."""
        result, calls = self.invoke(RUN_FUZZ_SECONDS="0")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(any("fuzz" in args for args, _, _ in calls))
        for limit in ("00", "-1", "2.5", "bad", "2147483648", "18446744073709551617"):
            with self.subTest(limit=limit):
                result, calls = self.invoke(RUN_FUZZ_SECONDS=limit)
                self.assertNotEqual(result.returncode, 0)
                self.assertFalse(any("run" in args for args, _, _ in calls))

    def test_missing_driver(self):
        """The long preset may skip an unavailable tool unless the user requested a run."""
        (self.tools / "cargo-fuzz").unlink()
        default, _ = self.invoke("adversarial-long", MIRI="default")
        self.assertEqual(default.returncode, 0, default.stderr)
        requested, _ = self.invoke("adversarial-long", MIRI="default", RUN_FUZZ_SECONDS="3")
        self.assertNotEqual(requested.returncode, 0)

    def test_failed_target(self):
        """A failing geometry target stops the campaign with its original status."""
        result, calls = self.invoke(RUN_FUZZ_SECONDS="2", FAIL_TARGET="fuzz_mesh_bytecode")
        self.assertEqual(result.returncode, 9)
        self.assertEqual(sum("run" in args for args, _, _ in calls), 1)

    def test_optional_miri(self):
        """A proxy alone cannot run Miri, and a working nightly toolchain is usable."""
        for active in ("absent", "nightly", "default"):
            with self.subTest(active=active):
                result, calls = self.invoke("adversarial-long", MIRI=active, RUN_FUZZ_SECONDS="0")
                self.assertEqual(result.returncode, 0, result.stderr)
                runs = [args for args, _, _ in calls if "miri" in args and "test" in args]
                self.assertEqual(len(runs), int(active != "absent"))
                if runs:
                    self.assertEqual("+nightly" in runs[0], active == "nightly")
                self.assertTrue(any("--doc" in args for args, _, _ in calls))

    def test_address_instrumentation(self):
        """Explicit target selection alone does not enable AddressSanitizer."""
        for channel in ("RUSTFLAGS", "CARGO_ENCODED_RUSTFLAGS"):
            with self.subTest(channel=channel):
                result, calls = self.invoke("adversarial-long", MIRI="default", RUN_FUZZ_SECONDS="0",
                                            RUN_SANITIZERS="1", **{channel: "-Cdebuginfo=1"})
                self.assertEqual(result.returncode, 0, result.stderr)
                (args, flags, encoded), = [call for call in calls if "--tests" in call[0]]
                effective = encoded.split("\x1f") if encoded is not None else flags.split()
                self.assertIn("-Cdebuginfo=1", effective)
                self.assertIn("-Zsanitizer=address", effective)
                self.assertIn("+nightly", args)
                self.assertIn("x86_64-unknown-linux-gnu", args)


if __name__ == "__main__":
    unittest.main()
