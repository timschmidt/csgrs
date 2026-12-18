"""Run the Linux C, C++ and Python regression programs against one Cargo build."""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FFI = ROOT / "crates/csgrs-ffi"


def build_library():
    """Use Cargo's reported shared object, including on warm and relocated builds."""
    output = subprocess.check_output(
        ["cargo", "build", "--locked", "--release", "--lib", "-p", "csgrs-ffi",
         "--message-format=json-render-diagnostics"], cwd=ROOT)
    libraries = []
    for line in output.splitlines():
        message = json.loads(line)
        if (message["reason"] == "compiler-artifact"
                and message["manifest_path"] == str(FFI / "Cargo.toml")
                and "cdylib" in message["target"]["crate_types"]
                and not message["profile"]["test"]):
            libraries.extend(Path(name) for name in message["filenames"] if name.endswith(".so"))
    if len(libraries) != 1 or not libraries[0].is_file():
        raise SystemExit(f"expected one Linux csgrs-ffi shared library, got {libraries}")
    return libraries[0]


def main():
    """Run each case in a separate process with assertions enabled and temporary outputs."""
    directory = ROOT / "tests/ffi"
    compilers = {".c": ["cc", "-std=c11"], ".cpp": ["c++", "-std=c++17"]}
    sources = []
    for suffix in (*compilers, ".py"):
        cases = sorted(directory.glob(f"*{suffix}"))
        if not cases:
            raise SystemExit(f"no {suffix} regression programs in {directory}")
        sources.extend(cases)
    library = build_library()
    print(f"Testing {library}", flush=True)
    with tempfile.TemporaryDirectory(prefix="csgrs-ffi-") as work:
        for source in sources:
            print(source.name, flush=True)
            if source.suffix == ".py":
                subprocess.run([sys.executable, "-IB", source], cwd=work, check=True,
                               env=dict(os.environ, CSGRS_LIBRARY=str(library)))
            else:
                exe = Path(work) / "consumer"
                subprocess.run([*compilers[source.suffix], "-Wall", "-Wextra", "-Werror",
                                "-UNDEBUG", "-I", FFI / "include", "-I", ROOT / "bindings/cpp",
                                source, library, "-lm", "-o", exe], cwd=work, check=True)
                subprocess.run([exe], cwd=work, check=True)
    print(f"Passed {len(sources)} FFI regression programs")


if __name__ == "__main__":
    main()
