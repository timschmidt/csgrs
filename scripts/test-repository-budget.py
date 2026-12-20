#!/usr/bin/env python3
"""Check staged repository size and fixture retention with isolated Git indexes."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest


CHECK = Path(__file__).with_name("check-repository-budget.sh").resolve()
"""The executable used by CI, run against each isolated Git index."""
MAX_FILE = 4 * 1024 * 1024
"""Largest ordinary staged blob allowed by the retention contract."""
BOARD = "crates/hyperdrc/docs/HVP109A.zip"
"""Only this exact board fixture is exempt from the per-file limit."""


class RepositoryBudget(unittest.TestCase):
    """Exercise the checked-in budget and fixture rules in disposable repositories."""

    def setUp(self):
        """Keep all synthetic objects, paths and repository state in a temporary directory."""
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
        self.git("init", "--quiet")

    def git(self, *args, data=b""):
        """Require successful fixture construction independently of the budget check."""
        return subprocess.run(
            ["git", *args], cwd=self.root, env=self.env, input=data,
            stdout=subprocess.PIPE, check=True,
        ).stdout.decode().strip()

    def stage(self, size, *paths):
        """Charge every path independently even when the object store deduplicates data."""
        oid = self.git("hash-object", "-w", "--stdin", data=bytes(size))
        entries = b"".join(f"100644 {oid}\t{name}\0".encode() for name in paths)
        self.git("update-index", "-z", "--index-info", data=entries)
        return oid

    def check(self, status=0):
        """Require an unambiguous success or failure with the expected exit code."""
        result = subprocess.run(
            ["bash", str(CHECK)], cwd=self.root, env=self.env, text=True,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        )
        if status is None:
            self.assertNotEqual(result.returncode, 0, result.stdout)
        else:
            self.assertEqual(result.returncode, status, result.stdout)
        self.assertEqual("repository budget:" in result.stdout, status == 0, result.stdout)
        return result.stdout

    def test_fixture_checkout_preserves_bytes(self):
        """A Windows-style checkout must leave saved seeds and exchange inputs intact."""
        for name in (".gitattributes", ".gitignore", "crates/hyperreal/fuzz/.gitignore",
                     "crates/hyperbrep-io/tests/fixtures/.gitattributes"):
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes((CHECK.parent.parent / name).read_bytes())
        fixtures = [
            "crates/hypermesh/fuzz/seeds/boolean_box_oracle/edge_touching_boxes",
            "crates/hyperpath/fuzz/seeds/schedule_equivalence/interior_stop",
            "crates/hyperreal/fuzz/corpus/string_parsing/decimal",
            "crates/hyperreal/fuzz/corpus/real_elementary/fractional_eighth_root_precision",
            "crates/hyperbrep-io/tests/fixtures/occt-advanced-box.step",
            "crates/hyperbrep/tests/fixtures/cone-circle-point-query.json",
            "crates/hyperbrep/src/geometry/interval_ranges/trace-cold-prepare.txt",
            "crates/hypermesh/benchmarks/corpus/exact/overlapping-boxes-left.off",
            "tests/fixtures/selected_circle_source.svg",
        ]
        # A printable 32-byte corpus input is eligible for Git's text detection.
        data = b"A" * 31 + b"\n"
        oid = self.git("hash-object", "-w", "--stdin", data=data)
        entries = b"".join(f"100644 {oid}\t{name}\0".encode() for name in fixtures)
        self.git("update-index", "-z", "--index-info", data=entries)
        self.git("-c", "core.autocrlf=true", "checkout-index", "--all")
        for name in fixtures:
            with self.subTest(path=name):
                self.assertEqual((self.root / name).read_bytes(), data)
        self.assertEqual(self.git("ls-files", "-ci", "--exclude-per-directory=.gitignore"), "")

    def test_empty_and_unusual_paths(self):
        """An empty index counts zero paths. Newlines and spaces remain part of names."""
        self.assertIn("0 files, 0 bytes", self.check())
        self.stage(7, "two words", "two\nlines", "trailing ")
        self.assertIn("3 files, 21 bytes", self.check())

    def test_unavailable_staged_object(self):
        """Losing an indexed blob cannot produce a successful partial inventory."""
        oid = self.stage(12, "present")
        self.git("update-index", "--add", "--cacheinfo", f"100644,{'1' * len(oid)},absent")
        self.check(None)

    def test_evidence_roots(self):
        """Reject nested records in both fixed and per-crate archived directories."""
        self.stage(1, "docs/evidence.md", "crates/a/docs/evidence-guide/readme")
        self.check()
        for root in ["crates/a/docs/evidence", "docs/evidence", "benchmarks/baselines",
                     "crates/comparisons/audits", "crates/comparisons/integration",
                     "crates/hyperspatial/verification", "crates/hyperreal/benchmarks/checkpoints"]:
            with self.subTest(root=root):
                self.git("read-tree", "--empty")
                path = root + "/nested/sample.log"
                self.stage(1, path)
                self.assertIn(path, self.check(1))

    def test_exact_allowance(self):
        """Only the board archive at its exact path can exceed four MiB."""
        self.stage(MAX_FILE + 1, BOARD)
        self.check()
        self.stage(MAX_FILE + 1, BOARD + " ")
        self.assertIn(BOARD + "  has", self.check(1))

    def test_aggregate_limit(self):
        """The inclusive total counts repeated blobs and the exempt board's bytes."""
        self.stage(MAX_FILE, *(f"part-{i}" for i in range(64)))
        self.assertIn("64 files, 268435456 bytes", self.check())
        self.stage(1, BOARD)
        self.assertIn("tracked files total 268435457 bytes", self.check(1))


if __name__ == "__main__":
    unittest.main()
