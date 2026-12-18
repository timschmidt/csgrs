"""Shared execution and artifact conventions for paired benchmark probes."""

import hashlib
import json
import os
import platform
import subprocess


def affinity():
    """Pin both children to the same permitted core where the OS supports it."""
    if not (hasattr(os, "sched_getaffinity") and hasattr(os, "sched_setaffinity")):
        return None, None
    cpu = min(os.sched_getaffinity(0))

    def pin():
        """Apply affinity in the child just before replacing its process image."""
        os.sched_setaffinity(0, {cpu})

    return cpu, pin


def fingerprints(programs):
    """Identify the bytes at each resolved executable path at the time of reading."""
    result = {}
    for name, program in programs.items():
        data = program.read_bytes()
        result[name] = {"sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data)}
    return result


def execution_metadata(programs, initial, cpu):
    """Reject a changed executable at publication and describe the local host toolchain."""
    if fingerprints(programs) != initial:
        raise RuntimeError("benchmark executable changed during measurement")
    return {
        "cpu_affinity": cpu,
        "host": {"system": platform.system(), "release": platform.release(), "machine": platform.machine()},
        "rustc": subprocess.check_output(["rustc", "--version"], text=True).strip(),
        "executables": initial,
    }


def save_report(path, metadata):
    """Encode finite JSON before exclusively creating the report's completion record."""
    content = json.dumps(metadata, indent=2, allow_nan=False)
    with path.open("x", encoding="utf-8") as stream:
        stream.write(content + "\n")
