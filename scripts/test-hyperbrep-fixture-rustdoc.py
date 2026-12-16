#!/usr/bin/env python3
"""Render the private periodic cylinder fixture in both native crate roots.

Rustdoc traverses the complete geometry graph to determine Grid's auto traits.
The library's recursion limit does not apply to integration tests or benchmarks.
Run from the workspace root with the native toolchain.
"""

import json
from pathlib import Path
import subprocess
import tempfile


def dependency_flags():
    """Use the exact metadata paths Cargo selected, including split build directories."""
    output = subprocess.check_output([
        "cargo", "check", "--release", "--locked", "--all-features", "-p", "hyperbrep",
        "--test", "periodic_cylinder", "--bench", "periodic_cylinder", "--message-format=json",
    ], text=True)
    flags = []
    directories = set()
    for line in output.splitlines():
        row = json.loads(line)
        if row["reason"] != "compiler-artifact":
            continue
        name = row["target"]["name"]
        for filename in row["filenames"]:
            path = Path(filename)
            directories.add(path.parent)
            if path.suffix == ".rmeta" and name in {"hyperbrep", "hypercurve", "hyperreal", "serde_json"}:
                flags.extend(["--extern", f"{name}={path}"])
    for directory in sorted(directories):
        flags.extend(["-L", f"dependency={directory}"])
    return flags


def check():
    """Require the shared builder and its chart constructor in each independent output."""
    flags = dependency_flags()
    for folder, cfg in [("tests", ["--cfg", "test"]), ("benches", [])]:
        source = Path("crates/hyperbrep") / folder / "periodic_cylinder.rs"
        with tempfile.TemporaryDirectory() as out:
            subprocess.run([
                "rustdoc", "--edition=2024", "--crate-type=bin", "--document-private-items",
                "-Dwarnings", *cfg, *flags, "-o", out, source,
            ], check=True)
            for name in ("struct.Grid.html", "fn.build_in_charts.html"):
                if not (Path(out) / source.stem / "fixture" / name).is_file():
                    raise SystemExit(f"{source} did not render {name}")


if __name__ == "__main__":
    check()
