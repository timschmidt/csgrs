#!/usr/bin/env python3
"""Check native oracle isolation and paired benchmark evidence in temporary directories."""

import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


class OracleArchive(unittest.TestCase):
    """Exercise the real build script and archiver without a CORE checkout."""

    def test_reused_output_drops_allocation_hooks(self):
        """A shorter source list must replace the entire previous archive."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for folder in ("inc", "ext", "cpp"):
                (root / folder).mkdir()
            # Stand in for C++ compilation with the name of each input file.
            compiler = root / "compiler"
            compiler.write_text(
                "#!/usr/bin/env python3\n"
                "from pathlib import Path\n"
                "import sys\n"
                "args = sys.argv\n"
                "Path(args[args.index('-o')+1]).write_text(Path(args[args.index('-c')+1]).name)\n"
            )
            compiler.chmod(0o755)
            script = Path(__file__).resolve().parents[1] / "crates/comparisons/build.rs"
            build = root / "build"
            subprocess.run(["rustc", "--edition=2024", script, "-o", build], check=True)
            env = dict(os.environ, CXX=compiler, AR="ar", CARGO_MANIFEST_DIR=root,
                       EXACTCORE_ROOT=root, OUT_DIR=root)
            archive = root / "libexactcore_oracle.a"
            env["CARGO_FEATURE_MEMORY_PROFILE"] = "1"
            subprocess.run([build], env=env, check=True, capture_output=True)
            profiled = archive.read_bytes()
            self.assertIn(b"exactcore_memory.cpp", profiled)
            del env["CARGO_FEATURE_MEMORY_PROFILE"]
            # Simulate an interrupted write. Keep the last successful result
            # intact and retry without trusting any partially written file.
            interrupted = root / "interrupted"
            interrupted.write_text('#!/bin/sh\nprintf partial > "$2"\nexit 1\n')
            interrupted.chmod(0o755)
            failed = subprocess.run([build], env=dict(env, AR=interrupted), capture_output=True)
            self.assertNotEqual(failed.returncode, 0)
            self.assertEqual(archive.read_bytes(), profiled)
            subprocess.run([build], env=env, check=True, capture_output=True)
            ordinary = archive.read_bytes()
            self.assertIn(b"exactcore_oracle.cpp", ordinary)
            self.assertIn(b"exactcore_bench.cpp", ordinary)
            self.assertNotIn(b"exactcore_memory.cpp", ordinary)


class ComparisonEvidence(unittest.TestCase):
    """Exercise publication and rejection through the same CLI as a benchmark run."""

    def setUp(self):
        """Keep all prior artifacts, links and stub executables local to one test."""
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.binary = self.root / "probe"
        self.cache = "mesh_construction iterations=1 polygons=528 elapsed_us=3"
        self.curve = "arc: 2 iterations in 1µs (500ns/iter), checksum=7"

    def invoke(self, kind, output, body, *options):
        """Run both sides with one stub so invalid but identical evidence is tested."""
        self.binary.write_text("#!/usr/bin/env python3\n" + body + "\n")
        self.binary.chmod(0o755)
        script = Path(__file__).with_name(f"compare-{kind}-probe.py")
        args = ["arc", output, "--pairs", "1"] if kind == "criterion" else [
            output, "--samples", "1", "--warmup", "0"]
        if kind == "cache":
            args += ["--iterations", "1"]
        return subprocess.run([sys.executable, script, self.binary, self.binary, *args, *options],
                              capture_output=True, text=True)

    def test_cache_output_and_sidecar(self):
        """Reject overlapping names, input files, prior results and dangling links."""
        body = f"print({self.cache!r})"
        for name in ("same.json", "old.csv", "saved.csv", "link.csv", "probe"):
            with self.subTest(name=name):
                case = self.root / name
                case.mkdir()
                self.binary = case / "probe"
                target = case / name
                (case / "old.csv").write_text("old")
                (case / "saved.json").write_text("saved")
                link = case / "link.json"
                link.symlink_to("missing")
                result = self.invoke("cache", target, body)
                self.assertEqual((case / "old.csv").read_text(), "old")
                self.assertEqual((case / "saved.json").read_text(), "saved")
                self.assertFalse((case / "missing").exists())
                self.assertTrue(self.binary.read_text().startswith("#!"))
                self.assertNotEqual(result.returncode, 0)
                if name not in ("old.csv", "probe"):
                    self.assertFalse(target.exists())

    def test_cache_row(self):
        """Reject duplicated, truncated, unanchored and below-resolution timings."""
        for i, row in enumerate((self.cache + "\n" + self.cache, self.cache + "x",
                                 "skip " + self.cache, self.cache[:-1] + "0",
                                 self.cache.replace("528", "527"))):
            with self.subTest(row=row):
                path = self.root / f"{i}.csv"
                self.assertNotEqual(self.invoke("cache", path, f"print({row!r})").returncode, 0)
                self.assertFalse(path.exists())

    def test_changed_executable(self):
        """Reject a binary that rewrites itself after emitting a valid measurement."""
        path = self.root / "data.csv"
        body = (f"print({self.cache!r})\n"
                "with open(__file__, 'a') as script: script.write('# changed\\n')")
        result = self.invoke("cache", path, body)
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(path.with_suffix(".json").exists())

    def test_cache_pairs(self):
        """Allow unrelated pipeline rows and exclude the warmup without resetting order."""
        path = self.root / "data.csv"
        result = self.invoke("cache", path, f"print('other'); print({self.cache!r})",
                             "--samples", "2", "--warmup", "1")
        self.assertEqual(result.returncode, 0, result.stderr)
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual([r["implementation"] for r in rows], ["after", "before", "before", "after"])
        self.assertEqual(json.loads(path.with_suffix(".json").read_text())["median_ns_per_operation"],
                         {"before": 3000, "after": 3000})

    def test_curve_prior_run(self):
        """A failed retry must leave earlier samples, raw bytes and manifest intact."""
        out = self.root / "curve"
        out.mkdir()
        first = self.invoke("curve-budget", out, f"print({self.curve!r}, end='\\r\\n')")
        self.assertEqual(first.returncode, 0, first.stderr)
        saved = {p: p.read_bytes() for p in out.iterdir()}
        manifest = json.loads(saved[out / "manifest.json"])
        for entry in manifest["raw_logs"]:
            with self.subTest(entry=entry["log"]):
                self.assertEqual(saved[out / entry["log"]], (self.curve + "\r\n").encode())
            self.assertEqual(hashlib.sha256(saved[out / entry["log"]]).hexdigest(), entry["sha256"])
        retry = self.invoke("curve-budget", out, "print('invalid')")
        self.assertNotEqual(retry.returncode, 0)
        self.assertEqual(saved, {p: p.read_bytes() for p in out.iterdir()})

    def test_curve_invalid_measurements(self):
        """Reject zero work, invalid elapsed durations and double-counted workloads."""
        for i, line in enumerate((self.curve.replace("2 iterations", "0 iterations"),
                                  self.curve.replace("1µs", "0s"),
                                  self.curve.replace("1µs", "9" * 400 + "s"),
                                  self.curve + "\n" + self.curve)):
            with self.subTest(i=i):
                out = self.root / str(i)
                result = self.invoke("curve-budget", out, f"print({line!r})")
                self.assertNotEqual(result.returncode, 0)
                self.assertFalse((out / "manifest.json").exists())
                self.assertFalse((out / "samples.csv").exists())

    def criterion(self, out, edit):
        """Model a group overriding the CLI sample size with ten observations."""
        return self.invoke("criterion", out, """
import json, os
from pathlib import Path
home = Path(os.environ["CRITERION_HOME"])
for group in ["one", "two"]:
    directory = home / group / "new"
    directory.mkdir(parents=True)
    files = {"benchmark": {"full_id": group},
             "sample": {"iters": [2] * 10, "times": [7] * 10},
             "estimates": {"mean": {"point_estimate": 3.5}}}
    """ + edit + """
    for name, data in files.items():
        (directory / (name + ".json")).write_text(json.dumps(data))
""")

    def test_criterion_group_override(self):
        """Preserve valid group-specific sample sizes and retained measurements."""
        out = self.root / "ok"
        result = self.criterion(out, "pass")
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads((out / "manifest.json").read_text())
        self.assertEqual(len(report["measurements"]), 4)
        self.assertEqual(report["median_ns_per_operation"]["one"]["after"], 3.5)

    def test_criterion_invalid_evidence(self):
        """A summary needs distinct identities and means supported by complete samples."""
        edits = [
            'files["benchmark"]["full_id"] = "one"',
            'files["benchmark"]["full_id"] = " "',
            'if group == "one": del files["benchmark"]',
            'del files["sample"]',
            'files["sample"]["iters"].pop()',
            'files["sample"]["times"][0] = 0',
            'files["sample"]["iters"][0] = 0.5',
            'if "after" in home.parent.name: files["sample"] = {"iters": [2]*11, "times": [7]*11}',
        ]
        for value in ("True", "-1", "float('nan')", "float('inf')", "3.6"):
            edits.append(f'files["estimates"]["mean"]["point_estimate"] = {value}')
        for i, edit in enumerate(edits):
            with self.subTest(edit=edit):
                out = self.root / str(i)
                result = self.criterion(out, edit)
                self.assertNotEqual(result.returncode, 0)
                self.assertFalse((out / "manifest.json").exists())


if __name__ == "__main__":
    unittest.main()
