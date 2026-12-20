#!/usr/bin/env python3
"""Render private HyperBREP builders and run the STEP README from its crate directory.

Rustdoc traverses the complete geometry graph for Grid and Staged auto traits.
The library's recursion limit does not apply to integration tests or benchmarks.
Run from the workspace root with the native toolchain.
"""

import json
import re
from pathlib import Path
import subprocess
import tempfile


# Each root must render its own copy, including indirect uses of the cylinder fixture.
ROOTS = [
    ("test", "periodic_cylinder", "fixture"),
    ("bench", "periodic_cylinder", "fixture"),
    ("test", "analytic_similarity", "similarity/periodic"),
    ("bench", "analytic_similarity", "acceptance/periodic"),
    ("test", "ownership", None),
]


def dependency_flags(command, externs, suffix, features_from=None):
    """Collect Cargo's native search paths and the requested metadata or linked libraries."""
    output = subprocess.check_output([*command, "--message-format=json-render-diagnostics"], text=True)
    flags = []
    directories = set()
    for line in output.splitlines():
        row = json.loads(line)
        if row["reason"] != "compiler-artifact":
            continue
        name = row["target"]["name"]
        if name == features_from and "lib" in row["target"]["kind"]:
            for feature in row["features"]:
                flags.extend(["--cfg", f'feature="{feature}"'])
        for filename in row["filenames"]:
            path = Path(filename)
            directories.add(path.parent)
            if path.suffix == suffix and name in externs:
                flags.extend(["--extern", f"{name}={path}"])
    for directory in sorted(directories):
        flags.extend(["-L", f"dependency={directory}"])
    return flags


def check():
    """Require the staged model or the cylinder grid and chart constructor in each output."""
    flags = dependency_flags(
        ["cargo", "check", "--release", "--locked", "--all-features", "-p", "hyperbrep",
         *(arg for kind, name, _ in ROOTS for arg in (f"--{kind}", name))],
        {"hyperbrep", "hypercurve", "hyperlimit", "hyperreal", "serde_json"},
        ".rmeta", features_from="hyperbrep",
    )
    for kind, target, module in ROOTS:
        cfg = ["--cfg", "test"] if kind == "test" else []
        folder = "tests" if kind == "test" else "benches"
        source = Path("crates/hyperbrep") / folder / f"{target}.rs"
        with tempfile.TemporaryDirectory() as out:
            subprocess.run([
                "rustdoc", "--edition=2024", "--crate-type=bin", "--document-private-items",
                "-Dwarnings", *cfg, *flags, "-o", out, source,
            ], check=True)
            pages = ("struct.Grid.html", "fn.build_in_charts.html") if module else ("struct.Staged.html",)
            for name in pages:
                if not (Path(out) / target / (module or "") / name).is_file():
                    raise SystemExit(f"{source} did not render {name}")


def check_exchange_readme():
    """Exercise fixture paths with the Markdown file as the source instead of src/lib.rs."""
    flags = dependency_flags(
        ["cargo", "build", "--locked", "-p", "hyperbrep-io", "--lib"],
        {"hyperbrep_io", "hyperbrep", "hyperreal"}, ".rlib",
    )
    result = subprocess.run(
        ["rustdoc", "--edition=2024", "--test", *flags, "README.md"],
        cwd="crates/hyperbrep-io", stdout=subprocess.PIPE, text=True,
    )
    print(result.stdout, end="")
    result.check_returncode()
    passed = re.findall(r"test result: ok\. (\d+) passed; 0 failed; 0 ignored;", result.stdout)
    if sum(map(int, passed)) < 4:
        raise SystemExit("expected the four runnable HyperBRep IO README examples")


if __name__ == "__main__":
    check()
    check_exchange_readme()
