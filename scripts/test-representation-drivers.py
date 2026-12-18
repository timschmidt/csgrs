#!/usr/bin/env python3
"""Check representation driver labels and the published finite Serde inventory."""

import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest


CRATES = Path(__file__).resolve().parents[1] / "crates"


class RepresentationDrivers(unittest.TestCase):
    """Compare the reported scope with the actual harness inputs."""

    def test_cache_labels_and_expectations(self):
        """Report feature switches, since even the minimal build retains F64 views."""
        script = CRATES / "hyperreal/scripts/representation_coverage.sh"
        with tempfile.TemporaryDirectory() as directory:
            cargo = Path(directory) / "cargo"
            cargo.write_text(
                '#!/bin/sh\n'
                'printf "%s %s %s\\n" "$HYPERREAL_EXPECT_F32_CACHE" '
                '"$HYPERREAL_EXPECT_EXACT_CLONE_CACHE" "$*"\n'
            )
            cargo.chmod(0o755)
            env = dict(os.environ, PATH=directory + os.pathsep + os.environ["PATH"])
            lines = subprocess.check_output(["bash", script], cwd=directory, env=env,
                                            text=True).splitlines()
        configs = [
            ("", "absent absent"),
            ("--features cached-f32-approx", "present present"),
            ("--features cached-f64-approx", "absent present"),
            ("--features cached-f32-approx,cached-f64-approx", "present present"),
            ("--all-features", "present present"),
        ]
        self.assertEqual(len(lines), 2 * len(configs))
        for i, (flags, expected) in enumerate(configs):
            with self.subTest(flags=flags):
                features = f"--no-default-features {flags}".strip()
                self.assertEqual(lines[2 * i], f"Representation configuration: {features}")
                self.assertEqual(
                    lines[2 * i + 1],
                    f"{expected} test {features} --test real_representations "
                    "--test inverse_isometric_latitude --test negative_exp_tail --quiet",
                )

    def test_published_node_and_constant_counts(self):
        """Both Serde tests check ordered tag arrays against actual variant diagnostics."""
        counts = []
        for crate in ("hyperreal", "hyperlimit"):
            test = (CRATES / crate / "tests/real_representations.rs").read_text()
            counts.append(tuple(re.findall(
                r"const (?:NODE|SHARED_CONSTANT)_NAMES: \[&str; ([0-9]+)\]", test
            )))
        self.assertEqual(counts[0], counts[1])
        nodes, constants = counts[0]
        for name in ("README.md", "PERFORMANCE.md"):
            with self.subTest(name=name):
                guide = " ".join((CRATES / "hyperlimit" / name).read_text().split())
                self.assertIsNotNone(re.search(rf"\b{nodes} private (?:computable|`Computable::Approximation`) node", guide))
                self.assertIsNotNone(re.search(rf"\b{constants} shared[ -]constant", guide))
        table = (CRATES / "hyperreal/COVERAGE.md").read_text()
        self.assertIn(f"Private `Computable::Approximation` node | {nodes} |", table)
        self.assertIn(f"Private shared constant | {constants} |", table)


if __name__ == "__main__":
    unittest.main()
