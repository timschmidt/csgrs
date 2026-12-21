#!/usr/bin/env python3
"""Build attributable successive-operation probes and retain interrupted runs.

Build: successive-operations.py build --output /tmp/probe-build
Run:   successive-operations.py run --binary /tmp/probe-build/successive_operations \
           --output /tmp/probe-run --timeout 300 -- '4-gon drills'

The build embeds its source snapshot and the actual rustc invocation. Run can
use a copied binary from any working directory; it never attributes that binary
to the current checkout. Evidence directories must be new and outside the repo.
This native Unix driver uses Python 3.11+ and Cargo/rustc, without extra packages.
A completed process may still report failed geometry outcomes; inspect the counts.
Hashes identify the selected bytes and metadata, not a signed attestation or a
hermetic build. Unexpected driver errors can leave an incomplete evidence folder.
"""

import argparse
import collections
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import signal
import subprocess
import sys
import time
import uuid


# Repository root inferred from this script location, not the run working directory.
ROOT = Path(__file__).resolve().parents[1]
# Environment key pointing the compiler wrapper to its retained build-input JSON.
BUILD_INPUT = "CSGRS_SUCCESSIVE_BUILD_INPUT"
# Environment key whose value the Rust benchmark embeds as attribution text.
BUILD_INFO = "CSGRS_SUCCESSIVE_BUILD_INFO"


def digest_file(path):
    """Return a streaming SHA-256 of file bytes; open/read errors propagate."""
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def save_json(path, value):
    """Replace a JSON record after flushing/fsyncing its staging file and parent directory.

    Keys are sorted for stable output. The fixed .tmp sibling is not isolated
    against concurrent writers; failures propagate and may retain staging data.
    Requires an existing parent directory and native Unix directory descriptors.
    """
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("w") as stream:
        json.dump(value, stream, indent=2, sort_keys=True)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)
    descriptor = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def git(*args):
    """Run Git against the script's repository root and return bytes, failing on nonzero exit."""
    return subprocess.check_output(["git", "-C", str(ROOT), *args])


def source_snapshot():
    """Hash tracked paths plus selected untracked build-input paths and capture the HEAD diff.

    File rows record path, executable/file/symlink/deleted kind and digest; symlink
    targets are hashed as link text, not followed content. The tree digest hashes
    those rows. Returns snapshot metadata, rows and binary dirty-patch bytes.
    This is not a hermetic dependency/environment snapshot or a synchronized
    filesystem transaction; unsupported entry kinds and read/Git errors fail.
    """
    tracked = git("ls-files", "-z").split(b"\0")
    # Include new build inputs without reading unrelated personal files.
    untracked = git(
        "ls-files", "-z", "--others", "--exclude-standard", "--", "src", "crates",
        "tests", "benchmarks", "scripts", ".cargo", "Cargo.*", "build.rs", "rust-toolchain*",
    ).split(b"\0")
    rows = []
    for encoded in sorted(set(tracked + untracked) - {b""}):
        relative = os.fsdecode(encoded)
        path = ROOT / relative
        if path.is_symlink():
            content = os.fsencode(os.readlink(path))
            digest, mode = hashlib.sha256(content).hexdigest(), "symlink"
        elif path.is_file():
            digest = digest_file(path)
            mode = "executable" if path.stat().st_mode & 0o111 else "file"
        elif not path.exists():
            digest, mode = None, "deleted"
        else:
            raise RuntimeError(f"unsupported source entry: {relative}")
        rows.append([relative, mode, digest])
    encoded_rows = json.dumps(rows, ensure_ascii=True, separators=(",", ":")).encode()
    patch = git("diff", "--binary", "--no-ext-diff", "HEAD")
    return {
        "revision": git("rev-parse", "HEAD").decode().strip(),
        "tree_sha256": hashlib.sha256(encoded_rows).hexdigest(),
        "dirty_patch_sha256": hashlib.sha256(patch).hexdigest(),
        "lock_sha256": digest_file(ROOT / "Cargo.lock"),
        "files": len(rows),
        "untracked_inputs": [os.fsdecode(path) for path in sorted(set(untracked) - {b""})],
    }, rows, patch


def new_output(path):
    """Resolve and create a new evidence directory outside ROOT; existing paths fail.

    Resolving symlinks precedes the repository containment check. Parents may be
    created; subsequent task failure does not remove this retained directory.
    """
    path = path.resolve()
    if path.is_relative_to(ROOT):
        raise ValueError("evidence output must be outside the source repository")
    path.mkdir(parents=True, exist_ok=False)
    return path


def rustc_wrapper(arguments):
    """Embed compiler attribution only for the successive_operations crate, then exec rustc.

    Records the actual command/version/cwd and supplies the benchmark's BUILD_INFO.
    Other Cargo compiler probes pass through unchanged. Nested compiler wrappers
    are rejected for the target crate. Malformed argv, missing metadata or failed
    writes/exec propagate; this helper does not invoke a second Cargo process.
    """
    environment = os.environ.copy()
    if "--crate-name" in arguments:
        index = arguments.index("--crate-name")
        if arguments[index + 1] == "successive_operations":
            if not Path(arguments[0]).name.startswith("rustc"):
                raise RuntimeError("nested compiler wrappers are not supported by this probe driver")
            source = Path(environment[BUILD_INPUT])
            info = json.loads(source.read_text())
            info["compiler"] = {
                "command": arguments,
                "version": subprocess.check_output([arguments[0], "-Vv"], text=True),
                "cwd": str(Path.cwd()),
            }
            environment[BUILD_INFO] = json.dumps(info, sort_keys=True, separators=(",", ":"))
            save_json(source.parent / "compiler.json", info)
    os.execvpe(arguments[0], arguments, environment)


def build(args):
    """Build and copy an attributed benchmark, retaining source/compiler/artifact records.

    Creates a fresh external directory, snapshots selected sources, preserves the
    dirty patch/untracked inputs, and invokes Cargo without executing the bench.
    Replaces RUSTC_WRAPPER and rejects a workspace wrapper. A unique build stamp
    requests recompilation; the wrapper embeds the observed compiler invocation.
    Requires the selected snapshot metadata to match again after compilation,
    then hashes the copied executable. Errors leave partial evidence for review.
    This does not archive every external dependency or guarantee a hermetic build.
    """
    output = new_output(args.output)
    snapshot, rows, patch = source_snapshot()
    save_json(output / "source-files.json", rows)
    (output / "dirty.patch").write_bytes(patch)
    for relative in snapshot["untracked_inputs"]:
        source_path = ROOT / relative
        destination = output / "untracked" / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        if source_path.is_symlink():
            destination.symlink_to(os.readlink(source_path))
        else:
            shutil.copy2(source_path, destination)
    command = [
        "cargo", "bench", "--locked", "--bench", "successive_operations", "--no-run",
        "--message-format=json", "--profile", args.profile, "--features", args.features,
    ]
    if not args.default_features:
        command.append("--no-default-features")
    if args.target:
        command += ["--target", args.target]
    info = {
        "schema": 1, "build_id": uuid.uuid4().hex, "source": snapshot,
        "cargo_command": command, "source_directory": str(ROOT),
        "build_environment": {
            key: value for key, value in os.environ.items()
            if key in {"RUSTFLAGS", "CARGO_ENCODED_RUSTFLAGS", "RUSTC", "SOURCE_DATE_EPOCH"}
            or key.startswith(("CARGO_PROFILE_", "CARGO_TARGET_"))
        },
    }
    source = output / "build-input.json"
    save_json(source, info)
    environment = os.environ.copy()
    if environment.get("RUSTC_WORKSPACE_WRAPPER"):
        raise ValueError("remove RUSTC_WORKSPACE_WRAPPER for this attributed build")
    environment["RUSTC_WRAPPER"] = str(Path(__file__).resolve())
    environment[BUILD_INPUT] = str(source)
    # An invocation-specific stamp makes Cargo rebuild this benchmark. The
    # wrapper replaces it with the complete actual compiler record before rustc.
    environment[BUILD_INFO] = info["build_id"]
    with (output / "cargo.jsonl").open("w") as stdout, (output / "cargo.log").open("w") as stderr:
        result = subprocess.run(command, cwd=ROOT, env=environment, stdout=stdout, stderr=stderr)
    if result.returncode:
        raise RuntimeError(f"Cargo failed ({result.returncode}); see {output / 'cargo.log'}")
    if source_snapshot()[0] != snapshot:
        raise RuntimeError("source changed during the build; this build is not admitted")
    artifacts = [json.loads(line) for line in (output / "cargo.jsonl").read_text().splitlines()]
    binary = next(
        Path(item["executable"]) for item in artifacts
        if item.get("executable") and item.get("target", {}).get("name") == "successive_operations"
    )
    retained = output / "successive_operations"
    shutil.copy2(binary, retained)
    info = json.loads((output / "compiler.json").read_text())
    save_json(output / "build.json", {
        "build": info, "binary_sha256": digest_file(retained),
        "cargo_records_sha256": digest_file(output / "cargo.jsonl"),
        "source_verified_after_build": True,
    })
    print(retained)


# The raw TSV header in benchmarks/rust/successive_operations.rs fixes the
# meaning of each position. The historical manifold column records edge pairing.
RAW_COLUMNS = (
    "chain step outcome manifold triangles vertices rational symbolic max_denominator_bits "
    "max_graph_nodes max_graph_depth step_ns validation_ns drop_ns allocated_bytes "
    "peak_growth_bytes live_bytes_at_start allocator_calls"
).split()
# Failed steps use ValidationErrorKind::as_str and end the current chain.
FAILURES = {
    "invalid_input", "unsupported", "undecided", "resource_exhausted",
    "resource_unavailable", "unbounded", "geometry_failure",
}


def check_row(columns, next_step, untouched):
    """Check the current raw step format and advance only a valid chain prefix.

    Steps start at one. An absent validation time covers untouched runs and
    returned failures. An empty validated mesh also has no edge-pairing answer.
    Counts and timings are unsigned decimal text, not independently measured here.
    """
    if len(columns) != len(RAW_COLUMNS):
        raise ValueError("wrong column count")
    name, step, outcome, paired = columns[:4]
    expected = next_step.get(name, 1)
    if not name or expected is None or step != str(expected):
        raise ValueError("missing chain or unexpected step")
    if outcome not in FAILURES and outcome not in ("certified", "approximate"):
        raise ValueError("unknown outcome")
    for field, value in zip(RAW_COLUMNS[4:], columns[4:]):
        if field == "validation_ns" and value == "-":
            continue
        if not (value.isascii() and value.isdecimal()):
            raise ValueError(f"invalid {field}")
    failed = outcome in FAILURES
    unvalidated = columns[RAW_COLUMNS.index("validation_ns")] == "-"
    if unvalidated != (untouched or failed):
        raise ValueError("validation time disagrees with run mode or outcome")
    if unvalidated or columns[4] == "0":
        if paired != "-":
            raise ValueError("unexpected edge validation")
    elif paired not in ("yes", "no"):
        raise ValueError("missing edge validation")
    if failed and columns[4:11] != ["0"] * 7:
        raise ValueError("failed step has result measurements")
    next_step[name] = None if failed else expected + 1


def check_header(number, line, build):
    """Bind the four journal header lines to this executable and the expected column order.

    Rust writes arguments with Debug escaping. Only the list framing is checked
    here. The driver's manifest separately records the actual process arguments.
    """
    if number == 1 and line != "# successive_operations raw rows":
        raise ValueError("wrong journal header")
    if number == 2:
        tag, _, payload = line.partition("\t")
        if tag != "# build" or json.loads(payload) != build:
            raise ValueError("build record mismatch")
    if number == 3 and not (line.startswith("# arguments\t[") and line.endswith("]")):
        raise ValueError("missing arguments")
    if number == 4 and line.split("\t") != RAW_COLUMNS:
        raise ValueError("wrong column header")


def journal_summary(path, build, arguments):
    """Count the valid journal prefix, retaining it even after a torn UTF-8 write.

    Require the queried build record, known header, ordered steps, failure
    diagnostics and a final completion marker. A row written just before an
    interrupted diagnostic still counts. Report the first format error without
    replacing the child's termination status. Missing files have no marker.
    """
    counts = collections.Counter()
    next_step = {}
    failure = None
    completed = False
    summary = {}
    untouched = "--untouched" in arguments
    if path.exists():
        with path.open("rb") as stream:
            try:
                for number, raw in enumerate(stream, 1):
                    if completed:
                        raise ValueError("data after completion marker")
                    if not raw.endswith(b"\n"):
                        raise ValueError("partial line")
                    line = raw[:-1].decode("utf-8")
                    if number <= 4:
                        check_header(number, line, build)
                    elif failure is not None:
                        if not line.startswith(failure) or not line.endswith('"') or line == failure:
                            raise ValueError("missing or mismatched failure detail")
                        failure = None
                    elif line == "# completed":
                        completed = True
                    else:
                        columns = line.split("\t")
                        check_row(columns, next_step, untouched)
                        name, step, outcome = columns[:3]
                        counts[outcome] += 1
                        if outcome in FAILURES:
                            failure = f'# failure\t"{name}"\t{step}\t"'
            except (ValueError, RecursionError) as problem:
                summary["journal_error"] = f"line {number}: {problem}"
                completed = False
    summary.update(rows=counts.total(), outcomes=dict(counts), completion_marker=completed)
    return summary


def stop_process(process, signum):
    """Signal the child's process group, ignoring an already absent process.

    Other permission/system errors propagate; this function does not wait for exit.
    """
    try:
        os.killpg(process.pid, signum)
    except ProcessLookupError:
        pass


def run(args):
    """Run a copied attributed binary, retain raw evidence and report process termination.

    Queries --build-info with a 30-second limit, requiring a compiler field but
    not authenticating its contents. Writes an initial incomplete manifest, then
    starts the probe in a new process session. Timeout/KeyboardInterrupt sends
    SIGTERM and escalates to SIGKILL after five seconds. Ordinary child failure
    retains its process status and complete journal rows.

    Exit zero additionally needs a well-formed journal and at least one row; it does
    not require every outcome to be certified. Rehashes the executable after the
    run and marks changes. Unexpected errors can leave the initial manifest; this
    function has no general finally-based cleanup around every possible failure.
    Returns the driver exit code separately from the retained child return code.
    """
    output = new_output(args.output)
    binary = args.binary.resolve()
    binary_hash = digest_file(binary)
    info = json.loads(subprocess.check_output([str(binary), "--build-info"], text=True, timeout=30))
    if not info.get("compiler"):
        raise ValueError("binary has no attributed build; build it with this driver first")
    arguments = args.arguments
    if arguments[:1] == ["--"]:
        arguments = arguments[1:]
    manifest = {
        "schema": 1, "run_id": uuid.uuid4().hex, "status": "incomplete",
        "build": info, "binary": str(binary), "binary_sha256": binary_hash,
        "driver_sha256": digest_file(__file__),
        "arguments": arguments, "cwd": str(Path.cwd()),
        "started_unix_ns": time.time_ns(), "timeout_seconds": args.timeout,
        "host": {
            "platform": platform.platform(), "machine": platform.machine(),
            "cpu_count": os.cpu_count(),
            "affinity": sorted(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else None,
        },
    }
    save_json(output / "run.json", manifest)
    environment = os.environ.copy()
    environment["SUCCESSIVE_OPERATIONS_RAW"] = str(output / "rows.tsv")
    with (output / "stdout.log").open("w") as stdout, (output / "stderr.log").open("w") as stderr:
        process = subprocess.Popen(
            [str(binary), *arguments], env=environment, stdout=stdout, stderr=stderr,
            stdin=subprocess.DEVNULL, start_new_session=True,
        )
        try:
            manifest["pid"] = process.pid
            save_json(output / "run.json", manifest)
            code = process.wait(timeout=args.timeout)
            manifest["status"] = "completed" if code == 0 else "interrupted" if code < 0 else "failed"
        except (subprocess.TimeoutExpired, KeyboardInterrupt) as error:
            manifest["status"] = "timeout" if isinstance(error, subprocess.TimeoutExpired) else "interrupted"
            stop_process(process, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                stop_process(process, signal.SIGKILL)
                process.wait()
            code = 124 if manifest["status"] == "timeout" else 130
    manifest.update(journal_summary(output / "rows.tsv", info, arguments))
    manifest.update(ended_unix_ns=time.time_ns(), exit_code=code, process_returncode=process.returncode)
    if code == 0 and (not manifest["completion_marker"] or not manifest["rows"]):
        manifest["status"] = "incomplete"
        code = 1
    if digest_file(binary) != binary_hash:
        manifest["status"] = "binary_changed"
        code = 1
    manifest["driver_exit_code"] = code
    if (output / "rows.tsv").exists():
        manifest["rows_sha256"] = digest_file(output / "rows.tsv")
    save_json(output / "run.json", manifest)
    print(json.dumps({key: manifest[key] for key in ("status", "rows", "outcomes")}, sort_keys=True))
    return code


def main():
    """Dispatch compiler-wrapper calls or parse the native-Unix build/run CLI.

    Wrapper dispatch is selected by BUILD_INPUT unless argv begins with build/run.
    Run mode converts SIGTERM to KeyboardInterrupt for the controlled stop path;
    a missing timeout leaves the child wait unbounded. Geometry is never run by
    the build subcommand. Returns the selected subcommand's exit value.
    """
    # Cargo's compiler probes and compilations use this file as an executable,
    # while the user's CLI always starts with build or run.
    if os.environ.get(BUILD_INPUT) and sys.argv[1:2] not in (["build"], ["run"]):
        rustc_wrapper(sys.argv[1:])
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    builder = commands.add_parser("build")
    builder.add_argument("--output", type=Path, required=True)
    builder.add_argument("--features", default="curve,stl-io,obj-io")
    builder.add_argument("--default-features", action="store_true")
    builder.add_argument("--profile", default="release")
    builder.add_argument("--target")
    runner = commands.add_parser("run")
    runner.add_argument("--binary", type=Path, required=True)
    runner.add_argument("--output", type=Path, required=True)
    runner.add_argument("--timeout", type=float)
    runner.add_argument("arguments", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if os.name != "posix":
        parser.error("this driver requires a native Unix host")
    if args.command == "run":
        def interrupted(_signum, _frame):
            """Route driver SIGTERM into the run loop's interruption cleanup."""
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, interrupted)
    return build(args) if args.command == "build" else run(args)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        sys.exit(str(error))
