"""Select the required release smoke executables from Cargo's build messages."""

import json
import os
from pathlib import Path
import sys


def executables(messages, manifest, names):
    """Return distinct non-test binaries in request order after a successful Cargo build.

    Warm builds can reuse an executable. Only Cargo's artifact records for
    this manifest establish which binaries belong to the current invocation.
    Reject incomplete or ambiguous selections before emitting any paths.
    """
    if not names or len(set(names)) != len(names):
        raise ValueError("expected a nonempty list of distinct executable names")
    paths = {}
    finished = False
    for message in messages:
        if message["reason"] == "build-finished":
            if finished or message.get("success") is not True:
                raise ValueError("expected a single successful Cargo build")
            finished = True
            continue
        if (message["reason"] != "compiler-artifact"
                or message["manifest_path"] != str(manifest)
                or "bin" not in message["target"]["kind"]
                or message["profile"]["test"] is not False):
            continue
        name = message["target"]["name"]
        if name in names and message["executable"]:
            if finished:
                raise ValueError(f"executable artifact after build completion: {name}")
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
    if not finished:
        raise ValueError("missing Cargo build completion")
    return [paths[name] for name in names]


if __name__ == "__main__":
    try:
        paths = executables(map(json.loads, sys.stdin), Path(sys.argv[1]).resolve(), sys.argv[2:])
    except ValueError as error:
        sys.exit(str(error))
    for path in paths:
        sys.stdout.buffer.write(os.fsencode(path) + b"\0")
