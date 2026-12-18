"""Guard the repository's explicit path lists for host libraries and WASI drivers.

Read the double-quoted block lists used in hyper*.yml. This checks the
paths selected for push and pull_request, independently of branch filters.
Use Cargo's activated normal and build dependencies, including transitive
ones. The workspace checks development targets separately.
"""

import json
from pathlib import Path
import re
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[1]


def required_paths(crate):
    """Find the workspace libraries enabled by this crate's all-feature build."""
    tree = subprocess.check_output([
        "cargo", "tree", "--locked", "--color", "never", "--all-features",
        "--package", crate, "--edges", "normal,build", "--depth", "workspace",
        "--prefix", "none",
    ], cwd=ROOT, text=True)
    paths = set()
    for line in tree.splitlines():
        _, _, path = line.removesuffix(" (*)").split(" ", 2)
        directory = Path(path.removeprefix("(").removesuffix(")")).relative_to(ROOT)
        paths.add(f"{directory.as_posix()}/**")
    if not paths:
        raise ValueError(f"empty dependency tree for {crate}")
    return paths


def event_paths(source, event):
    """Extract one positive path list, rejecting exclusions or unexpected syntax."""
    section, = re.findall(rf"^  {event}:\n((?:    .*\n)+)", source, re.MULTILINE)
    entries, = re.findall(r"^    paths:\n((?:      .*\n)+)", section, re.MULTILINE)
    paths = set()
    for line in entries.splitlines():
        path = json.loads(line.removeprefix("      - "))
        if path.startswith("!"):
            raise ValueError(f"cannot establish coverage with an exclusion: {path}")
        paths.add(path)
    return paths


class WorkflowPaths(unittest.TestCase):
    """Require both event filters to cover each enabled local library."""

    def test_library_changes_trigger_validation(self):
        """A runner file alone does not cover changes to its enclosing library."""
        workflows = sorted((ROOT / ".github/workflows").glob("hyper*.yml"))
        self.assertTrue(workflows)
        for workflow in workflows:
            required = required_paths(workflow.stem)
            source = workflow.read_text()
            if "hyperinterval/conformance/wasi-" in source:
                required.update({"crates/hyperinterval/**", "scripts/check_rustdoc_tests.py"})
            for event in ("push", "pull_request"):
                with self.subTest(workflow=workflow.name, event=event):
                    selected = event_paths(source, event)
                    self.assertFalse(required - selected, sorted(required - selected))


if __name__ == "__main__":
    unittest.main()
