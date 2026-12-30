#!/usr/bin/env python3
"""Index tracked files and locate explicit references in the Rustdoc audit ledger.

This is a file-scope report, not a Rust parser or a coverage certificate. It does
not infer semantic review, documentation completeness, macro expansion, Cargo
membership or enabled configurations. Run it in a quiescent worktree: file and
Git observations are checked for changes but do not form an atomic snapshot.
Schema 2 compares explicit whole-file digests with the observed bytes at each
path. Ordinary mentions, table entries and examples have no version weight.

JSON goes to stdout. Exit 1 means some tracked content was unavailable, changed
during observation, conflicted, or an unexpanded gitlink. Exit 0 means only that
the file inventory was read successfully. Untracked and ignored files are outside
the selected index; tracked tests, benches, nested manifests and non-Rust files
are all included. Symlinks are hashed as link targets, never followed as files.
"""

import argparse
import codecs
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import subprocess
import sys


CHUNK_BYTES = 1024 * 1024
"""Maximum read buffer for content hashing and incremental UTF-8 validation."""


def git(root, *arguments):
    """Run a read-only Git query with structured arguments, returning raw bytes."""
    return subprocess.run(
        ["git", "-C", os.fspath(root), *arguments],
        check=True, capture_output=True,
    ).stdout


def index_entries(listing):
    """Group NUL-delimited staged entries without splitting tabs/newlines in paths.

    Preserve every conflict stage and opaque object id. An unexpected index-record
    shape fails explicitly rather than producing an incomplete apparent inventory.
    """
    entries = {}
    if not listing:
        return entries
    if not listing.endswith(b"\0"):
        raise ValueError("unterminated Git index record")
    for record in listing[:-1].split(b"\0"):
        header, path = record.split(b"\t", 1)
        mode, object_id, stage = header.decode("ascii").split()
        stage = int(stage)
        if stage not in range(4) or mode not in {"100644", "100755", "120000", "160000"}:
            raise ValueError("unexpected Git index mode or conflict stage")
        name = os.fsdecode(path)
        if Path(name).is_absolute() or any(part in {"", ".", ".."} for part in name.split("/")):
            raise ValueError("Git index path is not repository-relative")
        rows = entries.setdefault(name, [])
        if any(stage == 0 or row["stage"] in {0, stage} for row in rows):
            raise ValueError(f"inconsistent Git index stages for {name}")
        rows.append({"mode": mode, "object_id": object_id, "stage": stage})
    return entries


def ledger_references(text, paths, source):
    """Locate literal paths and explicit whole-file digests in one UTF-8 ledger.

    Only the reserved column-zero bullet outside top-level backtick or tilde
    fences records a version. This is a line convention, not a Markdown parser.
    Keep ordinary backtick references even in examples. Grouped, relative or
    unquoted names are not guessed. Reject malformed records even for old paths.
    """
    references = {path: [] for path in paths}
    fence = None
    for line_number, line in enumerate(text.splitlines(), 1):
        whole = None
        delimiter = re.match(r"^ {0,3}(`{3,}|~{3,})(.*)$", line)
        if delimiter:
            if fence is None:
                fence = delimiter[1]
            elif delimiter[1].startswith(fence) and not delimiter[2].strip():
                fence = None
        elif fence is None and line.startswith("- Whole-file SHA-256"):
            whole = re.fullmatch(r"- Whole-file SHA-256 `([^`]+)` `([0-9a-f]{64})`", line)
            if whole is None:
                raise ValueError(f"{source}:{line_number}: invalid whole-file record")
        first_cell = re.match(r"^\|\s*`([^`]+)`", line)
        for name in sorted(set(re.findall(r"`([^`]+)`", line)) & paths):
            if whole and whole[1] == name:
                location = {"line": line_number, "kind": "whole_file", "sha256": whole[2]}
            else:
                kind = "table_entry" if first_cell and first_cell[1] == name else "mention"
                location = {"line": line_number, "kind": kind}
            references[name].append(location)
    return references


def whole_file_version(record, stable):
    """Compare a stable regular file with all recorded versions at this path.

    A match says nothing about the quality of the read, callers or configurations.
    Never compare link text, failed observations or records from a moving ledger.
    """
    if not stable or record["state"] != "present" or record["kind"] != "regular":
        return "unavailable"
    versions = {ref["sha256"] for ref in record["ledger_references"] if ref["kind"] == "whole_file"}
    if not versions:
        return "unrecorded"
    return "same_bytes" if record["sha256"] in versions else "different_bytes"


def file_content(path):
    """Stream a regular file's SHA-256, byte size and optional UTF-8 line count.

    NUL-containing or invalid UTF-8 content has no text line count. Incremental
    decoding preserves multibyte characters split across read boundaries. The
    caller checks filesystem identity/stability and owns any read failure.
    """
    digest = hashlib.sha256()
    decoder = codecs.getincrementaldecoder("utf-8")()
    size = newlines = 0
    text = True
    last = b""
    with path.open("rb") as stream:
        while chunk := stream.read(CHUNK_BYTES):
            digest.update(chunk)
            size += len(chunk)
            newlines += chunk.count(b"\n")
            last = chunk[-1:]
            if b"\0" in chunk:
                text = False
            if text:
                try:
                    decoder.decode(chunk)
                except UnicodeDecodeError:
                    text = False
    if text:
        try:
            decoder.decode(b"", final=True)
        except UnicodeDecodeError:
            text = False
    return {
        "sha256": digest.hexdigest(),
        "bytes": size,
        "utf8_lines": newlines + int(bool(last) and last != b"\n") if text else None,
    }


def file_record(root, relative, entries):
    """Observe one indexed path, retaining missing/conflicted/unsafe states explicitly.

    Gitlinks need a separate repository inventory. A redirected parent directory
    cannot supply bytes for the indexed path, even inside the checkout.
    Type changes and observable stat changes invalidate this observation.
    Concurrent filesystem mutations can still race the checks.
    """
    record = {"path": relative, "index_entries": entries, "rust_source": relative.endswith(".rs")}
    if any(entry["stage"] != 0 for entry in entries):
        return record | {"state": "unmerged"}
    if entries[0]["mode"] == "160000":
        return record | {"state": "gitlink_unexpanded"}
    path = root / relative
    try:
        parent = path.parent.resolve()
        if not parent.is_relative_to(root):
            return record | {"state": "parent_outside_repository"}
        if parent != path.parent:
            return record | {"state": "parent_redirected"}
        before = path.lstat()
        expected_link = entries[0]["mode"] == "120000"
        if stat.S_ISLNK(before.st_mode) and expected_link:
            target = os.fsencode(os.readlink(path))
            content = {"sha256": hashlib.sha256(target).hexdigest(), "bytes": len(target),
                       "utf8_lines": None}
            kind = "symlink"
        elif stat.S_ISREG(before.st_mode) and not expected_link:
            content = file_content(path)
            kind = "regular"
        else:
            return record | {"state": "type_changed"}
        after = path.lstat()
        fields = ("st_dev", "st_ino", "st_size", "st_mtime_ns", "st_ctime_ns")
        stable = all(getattr(before, field) == getattr(after, field) for field in fields)
        return record | content | {
            "kind": kind,
            "permissions": format(stat.S_IMODE(before.st_mode), "04o"),
            "state": "present" if stable else "changed_during_read",
        }
    except FileNotFoundError:
        return record | {"state": "missing"}
    except OSError as error:
        return record | {"state": "unreadable", "error": str(error)}


def read_ledgers(root, ledger, entries):
    """Read the chosen primary ledger and indexed sibling volumes in path order.

    A custom primary may be untracked. Require regular files and unredirected
    parents for every source, including the primary when named by absolute path.
    """
    names = [ledger]
    for name in sorted(entries):
        path = Path(name)
        if (path.parent == ledger.parent and path.name.startswith(ledger.stem + ".part-")
                and path.suffix == ledger.suffix):
            names.append(path)
    sources = {}
    for path in names:
        name = os.fspath(path)
        if any(row["stage"] != 0 or row["mode"] not in {"100644", "100755"}
               for row in entries.get(name, ())):
            raise ValueError(f"expected one regular audit volume in the index at {name}")
        source = root / path
        if source.parent.resolve() != source.parent or not stat.S_ISREG(source.lstat().st_mode):
            raise ValueError(f"expected a regular audit volume at {name}")
        sources[name] = source.read_bytes()
    return sources


def scan(root, ledger):
    """Inventory the index and worktree bytes, attaching locators rather than conclusions."""
    root = Path(os.fsdecode(git(root, "rev-parse", "--show-toplevel")).removesuffix("\n")).resolve()
    head = git(root, "rev-parse", "--verify", "HEAD").decode("ascii").strip()
    listing = git(root, "ls-files", "--stage", "-z")
    entries = index_entries(listing)
    ledger = root / ledger
    if ledger.is_relative_to(root):
        ledger = ledger.relative_to(root)
    primary = os.fspath(ledger)
    sources = read_ledgers(root, ledger, entries)
    hashes = {name: hashlib.sha256(data).hexdigest() for name, data in sources.items()}
    paths = set(entries)
    references = ledger_references(sources[primary].decode("utf-8"), paths, primary)
    for name, data in sources.items():
        if name == primary:
            continue
        for path, locations in ledger_references(data.decode("utf-8"), paths, name).items():
            references[path].extend(location | {"ledger": name} for location in locations)
    files = [file_record(root, path, entries[path]) | {"ledger_references": references[path]}
             for path in sorted(entries)]
    git_stable = (
        listing == git(root, "ls-files", "--stage", "-z")
        and head == git(root, "rev-parse", "--verify", "HEAD").decode("ascii").strip()
    )
    states = Counter(record["state"] for record in files)
    ledger_stable = sources == read_ledgers(root, ledger, entries) and all(
        record["state"] == "present" and record["sha256"] == hashes[record["path"]]
        for record in files if record["path"] in hashes
    )
    for record in files:
        record["whole_file_version"] = whole_file_version(record, git_stable and ledger_stable)
    versions = Counter(record["whole_file_version"] for record in files)
    rust_versions = Counter(record["whole_file_version"] for record in files if record["rust_source"])
    primary_hash = hashes.pop(primary)
    return {
        "schema": 2,
        "head": head,
        "index_sha256": hashlib.sha256(listing).hexdigest(),
        "ledger": primary,
        "ledger_sha256": primary_hash,
        "ledger_volumes": hashes,
        "ledger_observation_unchanged": ledger_stable,
        "metadata_scan_complete": git_stable and ledger_stable and all(
            record["state"] == "present" for record in files
        ),
        "git_observations_unchanged": git_stable,
        "semantic_review_coverage": "not inferred",
        "rustdoc_item_coverage": "not measured",
        "cargo_configurations": "not resolved",
        "summary": {
            "tracked_paths": len(files),
            "rust_paths": sum(record["rust_source"] for record in files),
            "paths_with_exact_ledger_reference": sum(bool(record["ledger_references"]) for record in files),
            "whole_file_versions": dict(sorted(versions.items())),
            "rust_whole_file_versions": dict(sorted(rust_versions.items())),
            "states": dict(sorted(states.items())),
        },
        "cargo_manifest_paths": [path for path in sorted(entries) if Path(path).name == "Cargo.toml"],
        "files": files,
    }


def main(argv=None):
    """Write the complete JSON report, failing on invocation or metadata-scan errors."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument("--ledger", type=Path, default=Path("docs/research/rustdoc-audit.md"))
    arguments = parser.parse_args(argv)
    try:
        report = scan(arguments.root, arguments.ledger)
    except (OSError, UnicodeError, ValueError, subprocess.CalledProcessError) as error:
        parser.error(str(error))
    json.dump(report, sys.stdout, indent=2, sort_keys=True)
    sys.stdout.write("\n")
    return 0 if report["metadata_scan_complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
