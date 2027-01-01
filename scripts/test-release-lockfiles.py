#!/usr/bin/env python3
"""Keep yanked pin-project-lite releases out of the checked-in Cargo graphs.

Cargo accepts an existing yanked pin under --locked. Read the lockfiles
directly so target-specific edges and standalone clients are covered even
when their external path dependencies are absent.
"""

import os
from pathlib import Path
import subprocess
import tomllib
import unittest


ROOT = Path(__file__).resolve().parents[1]
CRATES_IO = "registry+https://github.com/rust-lang/crates.io-index"
# Known yanks in the crates.io index through 0.2.19. The index still
# admits 0.2.5 and 0.2.6. This regression needs no network or registry cache.
YANKED = (
    {f"0.1.{patch}" for patch in range(12)}
    | {f"0.2.{patch}" for patch in range(5)}
    | {f"0.2.{patch}" for patch in range(7, 19)}
)


class ReleaseLockfiles(unittest.TestCase):
    """Check every matching registry record, including parallel versions."""

    def test_pin_project_lite(self):
        """Reject a reintroduced pin and identify its owning lockfile."""
        listing = subprocess.check_output(
            ["git", "ls-files", "-z", "--", ":(glob)**/Cargo.lock"], cwd=ROOT
        )
        paths = os.fsdecode(listing).split("\0")
        self.assertIn("Cargo.lock", paths)
        for path in filter(None, paths):
            with self.subTest(path=path), (ROOT / path).open("rb") as lock:
                for package in tomllib.load(lock)["package"]:
                    if package["name"] == "pin-project-lite" and package.get("source") == CRATES_IO:
                        self.assertNotIn(package["version"], YANKED, "yanked pin-project-lite")


if __name__ == "__main__":
    unittest.main()
