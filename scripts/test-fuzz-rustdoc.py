#!/usr/bin/env python3
"""Check all explicit binaries in one fuzz manifest against private Rustdoc outputs.

Build HTML and JSON separately with cargo doc --bins --all-features --no-deps
--document-private-items. For a package with a library, build its HTML first
with --lib in the same output directory so links from binaries resolve.
For JSON also set RUSTDOCFLAGS to
"-Zunstable-options --output-format=json --document-hidden-items" on nightly.
Pass Cargo.toml and the two fresh doc directories in JSON, HTML order. Keep
workspaces separate because several binaries share names and relative paths.

Compare the current harnesses' //! prose and rendered first paragraphs. Count
derived members without direct prose separately. The inventories cannot see
every callback nested inside libfuzzer_sys anonymous constants.
"""

import argparse
import json
from pathlib import Path
import tomllib

from check_rustdoc_html import check_introduction
from check_rustdoc_items import diagnostics, item_coverage


def check_binary(directory, target, inventories, pages):
    """Bind the crate to its source and inspect every emitted local item."""
    name = target["name"].replace("-", "_")
    path = target["path"]
    source = directory / path
    report = json.loads((inventories / f"{name}.json").read_bytes())
    coverage = item_coverage(report, set(), require_root=path)
    root = report["index"][str(report["root"])]
    if coverage["crate"] != name:
        raise ValueError(f"{source} does not match the Rustdoc crate name")
    # The harnesses use line docs, sometimes after #![no_main].
    docs = "\n".join(line[3:].removeprefix(" ") for line in source.read_text().splitlines()
                     if line.startswith("//!"))
    if not docs.strip() or root["docs"] != docs:
        raise ValueError(f"{source} does not match the crate documentation")
    if error := check_introduction(pages / name / "index.html", docs.split("\n\n", 1)[0]):
        raise ValueError(error)
    missing = coverage["missing"]
    coverage["missing"] = [row for row in missing if row["role"] != "derived trait member"]
    if errors := list(diagnostics(coverage)):
        raise ValueError(f"{source}\n" + "\n".join(errors))
    return len(missing)


def main():
    """Fail on an absent, mismatched or undocumented target in this package."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("inventories", type=Path)
    parser.add_argument("pages", type=Path)
    args = parser.parse_args()
    try:
        targets = tomllib.loads(args.manifest.read_text())["bin"]
        if not targets:
            parser.error("expected explicit fuzz targets")
        gaps = sum(check_binary(args.manifest.parent, target, args.inventories, args.pages)
                   for target in targets)
    except (OSError, ValueError, LookupError, TypeError) as error:
        parser.error(str(error))
    print(f"{args.manifest}: {len(targets)} binaries, {gaps} derived members without direct docs")


if __name__ == "__main__":
    main()
