#!/usr/bin/env python3
"""Check benchmark target selection, runner arguments and reported fixture identities."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import tomllib
import unittest


ROOT = Path(__file__).resolve().parents[1]
"""Workspace containing the real target manifest and benchmark driver."""


class KernelSelection(unittest.TestCase):
    """Keep the benchmark selectable with its declared minimum and each driver mode."""

    def test_declared_minimum_compiles(self):
        """Compile the actual target with only the features Cargo advertises for it."""
        manifest = tomllib.loads((ROOT / "Cargo.toml").read_text())
        target = next(row for row in manifest["bench"] if row["name"] == "kernel_comparison")
        subprocess.run([
            "cargo", "check", "--locked", "-p", "csgrs", "--bench", target["name"],
            "--no-default-features", "--features", ",".join(target["required-features"]),
        ], cwd=ROOT, check=True)

    def test_driver_selects_target_in_all_temperature_modes(self):
        """Run both shell branches and inspect Cargo argv without starting native workloads."""
        manifest = tomllib.loads((ROOT / "Cargo.toml").read_text())
        required = next(set(row["required-features"]) for row in manifest["bench"]
                        if row["name"] == "kernel_comparison")
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            commands = root / "bin"
            bench = root / "benchmarks"
            native = root / "target/native-benchmarks"
            for directory in (commands, bench, native):
                directory.mkdir(parents=True)
            shutil.copy(ROOT / "benchmarks/run.sh", bench)
            (bench / "summarize.py").touch()
            (commands / "cargo").write_text(
                "#!/usr/bin/env python3\nimport json, os, sys\n"
                "with open(os.environ['CALL_LOG'], 'a') as log:\n"
                "    print(json.dumps([os.environ['CSGRS_BENCH_TEMPERATURE'], sys.argv[1:]]), file=log)\n"
            )
            (commands / "cargo").chmod(0o755)
            for executable in (commands / "cmake", native / "csgrs_bench_cgal",
                               native / "csgrs_bench_occt"):
                executable.symlink_to(shutil.which("true"))
            log = root / "calls"
            env = dict(os.environ, PATH=f"{commands}{os.pathsep}{os.environ['PATH']}",
                       CALL_LOG=str(log), SOLIDEAN_BENCH="", CSGRS_BENCH_TEMPERATURE="warm")
            for mode, temperatures in [(["--csgrs-only"], ["warm"]),
                                       (["--cold-warm"], ["warm", "cold"])]:
                with self.subTest(mode=mode):
                    log.write_text("")
                    subprocess.run(["bash", str(bench / "run.sh"), "--quick", *mode,
                                    "--output", str(root / "out")], env=env, check=True)
                    calls = [json.loads(line) for line in log.read_text().splitlines()]
                    kernel = [(temp, args) for temp, args in calls
                              if args[:3] == ["bench", "--bench", "kernel_comparison"]]
                    self.assertEqual([temp for temp, _ in kernel], temperatures)
                    for _, args in kernel:
                        enabled = set(manifest["features"]["default"]) if "--no-default-features" not in args else set()
                        for flag, value in zip(args, args[1:]):
                            if flag == "--features":
                                enabled.update(value.replace(",", " ").split())
                        self.assertFalse(required - enabled, f"missing {required - enabled} in {args}")


class ArrangementProbe(unittest.TestCase):
    """Exercise fixture identity through the example's command-line entry point."""

    def test_custom_symbolic_depth_survives_reporting(self):
        """The generic symbolic generator label loses the requested depth of two."""
        selector = "deep_symbolic_translated_boxes_2"
        run = subprocess.run(
            ["cargo", "run", "--quiet", "--locked", "-p", "hypermesh",
             "--example", "competitive_arrangement_probe", "--", selector,
             "intersection", "strict", "1"],
            cwd=ROOT, check=True, capture_output=True, text=True,
        )
        fields = dict(field.split("=", 1) for field in run.stdout.splitlines()[0].split())
        self.assertEqual(fields["fixture"], selector)
        self.assertEqual(fields["certainty"], "Certified")
        self.assertEqual((fields["vertices"], fields["triangles"]), ("8", "[12]"))


if __name__ == "__main__":
    unittest.main()
