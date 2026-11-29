"""Build and run the root csgrs example binaries in disposable scratch space."""
from collections import deque
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


# Record a known failure here only with its tracked reason and removal target.
KNOWN_FAILURES = set()


def build_examples(root):
    """Resolve the root example targets and verify Cargo produced each requested binary."""
    metadata = json.loads(subprocess.check_output(
        ["cargo", "metadata", "--locked", "--no-deps", "--format-version", "1"], cwd=root))
    package = next(p for p in metadata["packages"] if p["name"] == "csgrs")
    examples = [t for t in package["targets"] if "example" in t["kind"]]
    features = sorted({feature for t in examples for feature in t.get("required-features", [])})
    expected = {t["name"] for t in examples if "bin" in t["crate_types"]}
    command = ["cargo", "build", "--locked", "-p", "csgrs", "--examples", "--features", ",".join(features),
               "--message-format=json-render-diagnostics"]
    binaries = {}
    with subprocess.Popen(command, cwd=root, stdout=subprocess.PIPE) as build:
        for line in build.stdout:
            artifact = json.loads(line)
            if artifact["reason"] == "compiler-artifact" and artifact["package_id"] == package["id"]:
                target = artifact["target"]
                if "example" in target["kind"] and artifact["executable"]:
                    binaries[target["name"]] = artifact["executable"]
        if build.wait():
            sys.exit(build.returncode)
    if binaries.keys() != expected:
        sys.exit(f"Cargo example targets differ from built executables: {expected ^ binaries.keys()}")
    return binaries


def run_example(name, executable, scratch, log):
    """Run the Cargo-reported artifact and verify the atlas startup probe emitted its report."""
    args = [executable]
    report = scratch / "perf_atlas.json"
    if name == "perf_atlas":
        args += ["--quick", "--filter", "no operation has this name", "--out", report]
    manual = scratch / "assembly_manual"
    env = os.environ | {"ASSEMBLY_MANUAL_OUTPUT_DIR": str(manual),
                        "README_RENDER_OUTPUT_DIR": str(scratch / "docs")}
    try:
        result = subprocess.run(args, cwd=scratch, env=env, stdout=log, stderr=subprocess.STDOUT)
    except OSError as error:
        print(error, file=log)
        return False
    if result.returncode:
        return False
    if name == "assembly_manual":
        for filename in ("0-assembled.svg", "0-exploded.svg", "manual.md"):
            if not (manual / filename).is_file():
                print(f"assembly manual did not write {filename} in scratch", file=log)
                return False
    if name == "perf_atlas":
        try:
            doc = json.loads(report.read_bytes())
            if (doc["format"], doc["crate"], doc["operations"]) != ("perf-atlas/1", "csgrs", []):
                raise ValueError("expected an empty csgrs perf-atlas/1 report")
        except (OSError, ValueError, KeyError, TypeError) as error:
            print(error, file=log)
            return False
    return True


def main():
    """Compare all executable outcomes with the tracked expectations and show failed logs."""
    root = subprocess.check_output(["git", "rev-parse", "--show-toplevel"], text=True).rstrip("\n")
    binaries = build_examples(root)
    ok = True
    with tempfile.TemporaryDirectory() as folder:
        scratch = Path(folder)
        for name, executable in sorted(binaries.items()):
            with (scratch / f"{name}.log").open("w+", errors="replace") as log:
                passed = run_example(name, executable, scratch, log)
                expected = name not in KNOWN_FAILURES
                print(f"{name}: {'pass' if passed else 'fail'} (expected {'pass' if expected else 'fail'})")
                if passed != expected:
                    ok = False
                    log.seek(0)
                    sys.stdout.writelines(deque(log, maxlen=20))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
