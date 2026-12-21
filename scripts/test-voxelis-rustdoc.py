#!/usr/bin/env python3
"""Check the VTM flag reference against matching private JSON and rendered Rustdoc.

Pass the public and private voxelis directories for the same VTM build. The
reference lives on Flags itself. These checks award no direct attachment credit.
"""

import argparse
from collections import Counter
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import tomllib

from check_rustdoc_html import check_introduction
from check_rustdoc_items import automatically_derived


def generated_members(report):
    """Resolve the private storage projection and qualified names missing direct docs."""
    if not report["includes_private"]:
        raise ValueError("expected a private inventory")
    paths = report["paths"]
    index = report["index"]
    root = index[str(report["root"])]
    if root["name"] != "voxelis":
        raise ValueError("expected the Voxelis library inventory")
    owner, = (key for key, path in paths.items() if path["crate_id"] == root["crate_id"]
              and path["path"] == ["voxelis", "io", "flags", "Flags"])
    record = index[owner]["inner"]["struct"]
    field, = record["kind"]["tuple"]
    storage = index[str(field)]
    projection = storage["inner"]["struct_field"]["qualified_path"]
    if (storage["name"] != "0" or storage["visibility"] == "public"
            or projection["name"] != "Internal"
            or str(projection["self_type"]["resolved_path"]["id"]) != owner
            or paths[str(projection["trait"]["id"])]["path"] != ["bitflags", "traits", "PublicFlags"]):
        raise ValueError("review changed Flags storage")
    expected = {"Flags.0": "structfield.0"}
    kinds = {"assoc_type": "associatedtype", "assoc_const": "associatedconstant", "function": "method"}
    for key in record["impls"]:
        block = index[str(key)]
        impl = block["inner"]["impl"]
        if (block["crate_id"] != root["crate_id"] or not impl["trait"]
                or impl["blanket_impl"] is not None or automatically_derived(block)):
            continue
        trait = paths[str(impl["trait"]["id"])]["path"][-1]
        for member in impl["items"]:
            item = index[str(member)]
            if (item["docs"] or "").strip():
                continue
            kind, = item["inner"]
            name = item["name"]
            label = f"{trait}::{name}"
            if label in expected:
                raise ValueError(f"ambiguous member {label}")
            expected[label] = f"{kinds[kind]}.{name}"
    return expected


class FlagPage(HTMLParser):
    """Match each reference row to its enclosing implementation on the same page."""

    def __init__(self):
        """Keep the type description separate from the navigation and inherited prose."""
        super().__init__()
        self.ids = Counter()
        self.owners = {}
        self.rows = {}
        self.details = []
        self.cells = None

    def handle_starttag(self, tag, attrs):
        """Track trait ownership across nested Rustdoc toggles and read table links."""
        attrs = dict(attrs)
        anchor = attrs.get("id")
        if anchor:
            self.ids[anchor] += 1
        if tag == "details":
            self.details.append("top-doc" if "top-doc" in attrs.get("class", "").split() else None)
        if tag == "section" and self.details:
            if "impl" in attrs.get("class", "").split():
                self.details[-1] = anchor
            elif "trait-impl" in attrs.get("class", "").split():
                self.owners[anchor] = next((x for x in reversed(self.details) if x), None)
        if "top-doc" in self.details and tag == "tr":
            self.cells = []
            self.links = []
        if self.cells is not None:
            if tag == "td":
                self.cells.append("")
            elif tag == "a" and len(self.cells) == 1:
                self.links.append(attrs.get("href"))

    def handle_data(self, data):
        """Retain visible labels and descriptions across code and link markup."""
        if self.cells:
            self.cells[-1] += data

    def handle_endtag(self, tag):
        """Require one description per label and reject duplicates before indexing."""
        if tag == "details":
            self.details.pop()
        if tag == "tr" and self.cells is not None:
            if self.cells:
                label, description = map(str.strip, self.cells)
                if not description or label in self.rows:
                    raise ValueError(f"missing or repeated explanation for {label}")
                self.rows[label] = self.links
            self.cells = None


def check_page(page, expected, *, private):
    """Resolve numbered overloads by trait, independently of Rustdoc's display order."""
    if error := check_introduction(page):
        raise ValueError(error)
    parser = FlagPage()
    parser.feed(page.read_text(encoding="utf-8"))
    parser.close()
    if parser.rows.keys() != expected.keys():
        raise ValueError(f"{page} unmatched reference rows {sorted(parser.rows.keys() ^ expected.keys())}")
    if parser.ids["structfield.0"] != int(private):
        raise ValueError(f"{page} unexpected tuple field visibility")
    for label, links in parser.rows.items():
        if label == "Flags.0":
            if links:
                raise ValueError("the private field has no shared public target")
            continue
        trait, name = label.split("::")
        owner = f"impl-{trait}-for-Flags"
        signatures = [key for key, parent in parser.owners.items() if parent == owner
                      and re.fullmatch(re.escape(expected[label]) + r"(?:-\d+)?", key)]
        if len(signatures) != 1 or parser.ids[signatures[0]] != 1 or parser.ids[owner] != 1:
            raise ValueError(f"{page} missing or ambiguous signature for {label}")
        # The compiler assigns different suffixes to fmt and Output between releases.
        target = owner if name in ("fmt", "Output") else signatures[0]
        if links != ["#" + target]:
            raise ValueError(f"{page} {label} links to {links} instead of #{target}")


def main():
    """Check both visibility modes and the documentation feature selection."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("public", type=Path)
    parser.add_argument("private", type=Path)
    args = parser.parse_args()
    manifest = Path(__file__).resolve().parents[1] / "crates/hypervoxel/voxelis/Cargo.toml"
    package = tomllib.loads(manifest.read_text())["package"]
    if package.get("metadata", {}).get("docs", {}).get("rs", {}).get("all-features") is not True:
        raise ValueError("Voxelis docs.rs build must include the feature-gated API")
    expected = generated_members(json.loads(args.inventory.read_bytes()))
    for folder, private in [(args.public, False), (args.private, True)]:
        check_page(folder / "io/flags/struct.Flags.html", expected, private=private)
    print(f"Verified {len(expected)} Flags explanations in public and private Rustdoc")


if __name__ == "__main__":
    main()
