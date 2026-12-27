#!/usr/bin/env python3
"""Pair Cargo's private HTML pages with the Rustdoc JSON used for member notes.

Set RUSTDOC to this executable for one fresh nightly cargo doc build.
RUSTDOC_INVENTORIES must name a separate, empty inventory directory.
Both passes use the same rustdoc on PATH, sources, configuration and
dependencies. Keep those inputs fixed until Cargo finishes. The digest
detects accidental mixing of outputs. It cannot authenticate their producer.
"""

import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile


INVENTORY_META = "csgrs-rustdoc-json-sha256"


def inventory_header(digest):
    """Identify the exact bytes of the private inventory in each rendered page."""
    return f'<meta name="{INVENTORY_META}" content="{digest}">'


def build(args, destination):
    """Run both renderers for one Cargo library target, publishing JSON last.

    Keep intermediate files outside the HTML tree so annotated copies never
    pick up the inventory. Refuse stale outputs even if the prior run failed
    between rendering HTML and publishing the corresponding JSON.
    """
    crate = args[args.index("--crate-name") + 1]
    output = args.index("-o") + 1
    html = Path(args[output]).resolve()
    if destination.resolve().is_relative_to(html):
        raise ValueError("keep private inventories outside the HTML tree")
    if "--document-private-items" not in args:
        raise ValueError("use cargo doc --document-private-items")
    inventory = destination / f"{crate}.json"
    if inventory.exists() or (html / crate / "index.html").exists():
        raise ValueError(f"{crate} needs fresh HTML and inventory directories")
    with tempfile.TemporaryDirectory(dir=destination) as folder:
        options = args.copy()
        options[output] = folder
        subprocess.run(["rustdoc", *options, "-Zunstable-options", "--output-format=json"], check=True)
        report = Path(folder) / inventory.name
        with report.open("rb") as stream:
            digest = hashlib.file_digest(stream, "sha256").hexdigest()
        header = Path(folder) / "inventory.html"
        header.write_text(inventory_header(digest), encoding="ascii")
        subprocess.run(["rustdoc", *args, "--html-in-header", header], check=True)
        report.rename(inventory)


if __name__ == "__main__":
    try:
        if "--crate-name" not in sys.argv[1:]:
            # Cargo also asks the configured documentation tool for version information.
            sys.exit(subprocess.call(["rustdoc", *sys.argv[1:]]))
        build(sys.argv[1:], Path(os.environ["RUSTDOC_INVENTORIES"]))
    except (OSError, ValueError, KeyError, IndexError, subprocess.CalledProcessError) as error:
        sys.exit(f"cannot pair Rustdoc outputs ({error})")
