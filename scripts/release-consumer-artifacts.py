"""Check size outputs or select release smoke executables from Cargo's build messages."""

import json
import os
from pathlib import Path
import sys


def artifacts(messages, manifest):
    """Yield non-test outputs from one manifest. Exhaust to check build completion."""
    finished = False
    for message in messages:
        if message["reason"] == "build-finished":
            if finished or message.get("success") is not True:
                raise ValueError("expected a single successful Cargo build")
            finished = True
            continue
        if (message["reason"] == "compiler-artifact"
                and message["manifest_path"] == str(manifest)
                and message["profile"]["test"] is False):
            if finished:
                raise ValueError("artifact after build completion")
            yield message
    if not finished:
        raise ValueError("missing Cargo build completion")


def check_outputs(messages, manifest, expected):
    """Require each exact output path once before measuring or copying any file."""
    paths = [Path(p).resolve() for p in expected]
    if not paths or len(set(paths)) != len(paths):
        raise ValueError("expected a nonempty list of distinct Cargo outputs")
    seen = set()
    for message in artifacts(messages, manifest):
        for name in message["filenames"]:
            path = Path(name).resolve()
            if path in paths:
                if path in seen:
                    raise ValueError(f"duplicate Cargo output: {path}")
                seen.add(path)
    for path in paths:
        if path not in seen or not path.is_file():
            raise ValueError(f"missing Cargo output: {path} (check build.target and target directory)")


def executables(messages, manifest, names, *, kind="bin"):
    """Select non-test executables of the requested kind in order after a successful build.

    Warm builds can reuse an executable. Only Cargo's artifact records for
    this manifest establish which binaries belong to the current invocation.
    Reject incomplete or ambiguous selections before emitting any paths.
    """
    if not names or len(set(names)) != len(names):
        raise ValueError("expected a nonempty list of distinct executable names")
    paths = {}
    for message in artifacts(messages, manifest):
        if kind not in message["target"]["kind"]:
            continue
        name = message["target"]["name"]
        if name in names and message["executable"]:
            if name in paths:
                raise ValueError(f"multiple executable artifacts for {name}")
            path = message["executable"]
            if not isinstance(path, str) or "\0" in path:
                raise ValueError(f"invalid executable path for {name}")
            if path in paths.values():
                raise ValueError(f"shared executable path for {name}")
            paths[name] = path
    missing = [name for name in names if name not in paths]
    if missing:
        raise ValueError(f"missing executable artifacts: {', '.join(missing)}")
    return [paths[name] for name in names]


if __name__ == "__main__":
    try:
        stream = map(json.loads, sys.stdin)
        if sys.argv[1] == "--expect-files":
            check_outputs(stream, Path(sys.argv[2]).resolve(), sys.argv[3:])
            sys.exit(0)
        paths = executables(stream, Path(sys.argv[1]).resolve(), sys.argv[2:])
    except ValueError as error:
        sys.exit(str(error))
    for path in paths:
        sys.stdout.buffer.write(os.fsencode(path) + b"\0")
