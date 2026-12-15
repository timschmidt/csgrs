#!/usr/bin/env python3
"""Index tracked files and locate explicit references in the Rustdoc audit ledger.

This is a file-scope report, not a Rust parser or a coverage certificate. It does
not infer semantic review, documentation completeness, macro expansion, Cargo
membership or enabled configurations. Run it in a quiescent worktree: file and
Git observations are checked for changes but do not form an atomic snapshot.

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
    for record in listing.split(b"\0"):
        if not record:
            continue
        header, path = record.split(b"\t", 1)
        mode, object_id, stage = header.decode("ascii").split()
        stage = int(stage)
        if stage not in range(4) or mode not in {"100644", "100755", "120000", "160000"}:
            raise ValueError("unexpected Git index mode or conflict stage")
        name = os.fsdecode(path)
        if not name or Path(name).is_absolute() or ".." in Path(name).parts:
            raise ValueError("Git index path is not repository-relative")
        entries.setdefault(name, []).append(
            {"mode": mode, "object_id": object_id, "stage": stage}
        )
    return entries


def ledger_references(text, paths):
    """Locate exact backtick paths and first-cell table paths, without review credit.

    Prose, partial reads and historical reviews can all mention a file. Grouped,
    relative or unquoted paths are deliberately not guessed; a missing reference
    therefore does not prove that nobody reviewed the file.
    """
    references = {path: [] for path in paths}
    for line_number, line in enumerate(text.splitlines(), 1):
        first_cell = re.match(r"^\|\s*`([^`]+)`", line)
        for name in sorted(set(re.findall(r"`([^`]+)`", line)) & paths):
            references[name].append({
                "line": line_number,
                "kind": "table_entry" if first_cell and first_cell[1] == name else "mention",
            })
    return references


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


def read_ledger_volume(root, path):
    """Read a supplemental ledger without accepting a redirected file or parent."""
    source = root / path
    if source.parent.resolve() != source.parent or not stat.S_ISREG(source.lstat().st_mode):
        raise ValueError(f"expected a regular audit volume at {path}")
    return source.read_bytes()


def ledger_volumes(root, ledger, entries):
    """Select indexed sibling volumes named like audit.part-1.md for audit.md."""
    main = root / ledger
    volumes = {}
    for name in sorted(entries):
        path = Path(name)
        if ((root / path).parent != main.parent
                or not path.name.startswith(main.stem + ".part-")
                or path.suffix != main.suffix):
            continue
        if any(row["stage"] != 0 or row["mode"] not in {"100644", "100755"}
               for row in entries[name]):
            raise ValueError(f"expected one regular audit volume in the index at {name}")
        volumes[name] = read_ledger_volume(root, path)
    return volumes


def scan(root, ledger):
    """Inventory the index and worktree bytes, attaching locators rather than conclusions."""
    root = Path(os.fsdecode(git(root, "rev-parse", "--show-toplevel")).removesuffix("\n")).resolve()
    head = git(root, "rev-parse", "--verify", "HEAD").decode("ascii").strip()
    listing = git(root, "ls-files", "--stage", "-z")
    entries = index_entries(listing)
    ledger_bytes = (root / ledger).read_bytes()
    references = ledger_references(ledger_bytes.decode("utf-8"), set(entries))
    volumes = ledger_volumes(root, ledger, entries)
    for name, data in volumes.items():
        for path, locations in ledger_references(data.decode("utf-8"), set(entries)).items():
            references[path].extend(location | {"ledger": name} for location in locations)
    files = [file_record(root, path, entries[path]) | {"ledger_references": references[path]}
             for path in sorted(entries)]
    git_stable = (
        listing == git(root, "ls-files", "--stage", "-z")
        and head == git(root, "rev-parse", "--verify", "HEAD").decode("ascii").strip()
    )
    states = Counter(record["state"] for record in files)
    ledger_stable = (ledger_bytes == (root / ledger).read_bytes()
                     and volumes == ledger_volumes(root, ledger, entries))
    return {
        "schema": 1,
        "head": head,
        "index_sha256": hashlib.sha256(listing).hexdigest(),
        "ledger": os.fspath(ledger),
        "ledger_sha256": hashlib.sha256(ledger_bytes).hexdigest(),
        "ledger_volumes": {name: hashlib.sha256(data).hexdigest() for name, data in volumes.items()},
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
