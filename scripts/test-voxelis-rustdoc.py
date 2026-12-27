#!/usr/bin/env python3
"""Check the VTM flag reference against matching private JSON and rendered Rustdoc.

Supply paired private JSON and HTML plus public HTML from the same VTM build.
Check the type-level guide separately from direct docs at each local signature.
"""

import argparse
from collections import Counter
import hashlib
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import tomllib

from check_rustdoc_html import check_introduction
from check_rustdoc_items import automatically_derived
from document_rustdoc_generated import check_inventory


GUIDE = {
    "Flags.0", "Flags::Bits", "Flags::bits", "Flags::from_bits_retain", "Flags::FLAGS",
    "IntoIterator::Item", "IntoIterator::IntoIter", "IntoIterator::into_iter",
    "BitAnd::Output", "BitOr::Output", "BitXor::Output", "Not::Output", "Sub::Output",
    "Binary::fmt", "Octal::fmt", "LowerHex::fmt", "UpperHex::fmt",
}


def direct_docs(item, label):
    """Require attached prose. The flag descriptions use plain text and inline code."""
    docs = (item["docs"] or "").replace("`", "").strip()
    if not docs:
        raise ValueError(f"missing direct documentation for {label}")
    return " ".join(docs.split())


def flag_members(report):
    """Collect the private word and all locally defined, non-derived members."""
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
    if (storage["name"] != "0" or storage["visibility"] == "public"
            or storage["inner"]["struct_field"] != {"primitive": "u16"}):
        raise ValueError("review changed Flags storage")
    expected = {"Flags.0": ("structfield.0", direct_docs(storage, "Flags.0"))}
    kinds = {"assoc_type": "associatedtype", "assoc_const": "associatedconstant", "function": "method"}
    for key in record["impls"]:
        block = index[str(key)]
        impl = block["inner"]["impl"]
        if (block["crate_id"] != root["crate_id"]
                or impl["blanket_impl"] is not None or automatically_derived(block)):
            continue
        trait = paths[str(impl["trait"]["id"])]["path"][-1] if impl["trait"] else "inherent"
        for member in impl["items"]:
            item = index[str(member)]
            kind, = item["inner"]
            name = item["name"]
            label = f"{trait}::{name}"
            if label in expected:
                raise ValueError(f"ambiguous member {label}")
            expected[label] = (f"{kinds[kind]}.{name}", direct_docs(item, label))
    if missing := GUIDE - expected.keys():
        raise ValueError(f"missing Flags members {sorted(missing)}")
    return expected


class FlagPage(HTMLParser):
    """Match each reference row to its enclosing implementation on the same page."""

    def __init__(self):
        """Keep the type description separate from the navigation and inherited prose."""
        super().__init__()
        self.ids = Counter()
        self.owners = {}
        self.prose = {}
        self.pending = None
        self.reading = None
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
            elif anchor and ("trait-impl" in attrs.get("class", "").split()
                             or "impl-Flags" in self.details):
                self.owners[anchor] = next((x for x in reversed(self.details) if x), None)
                self.pending = anchor
        if anchor == "structfield.0":
            self.pending = anchor
        if tag == "div" and self.pending and "docblock" in attrs.get("class", "").split():
            self.reading, self.pending = self.pending, None
            self.prose[self.reading] = []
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
        if self.reading:
            self.prose[self.reading].append(data)
        if self.cells:
            self.cells[-1] += data

    def handle_endtag(self, tag):
        """Require one description per label and reject duplicates before indexing."""
        if tag == "details":
            self.details.pop()
            self.pending = None
        if tag == "div":
            self.reading = None
        if tag == "tr" and self.cells is not None:
            if self.cells:
                label, description = map(str.strip, self.cells)
                if not description or label in self.rows:
                    raise ValueError(f"missing or repeated explanation for {label}")
                self.rows[label] = self.links
            self.cells = None


def check_page(page, expected, *, private, guide=GUIDE):
    """Resolve numbered overloads by trait, independently of Rustdoc's display order."""
    if error := check_introduction(page):
        raise ValueError(error)
    parser = FlagPage()
    parser.feed(page.read_text(encoding="utf-8"))
    parser.close()
    if parser.rows.keys() != guide:
        raise ValueError(f"{page} unmatched reference rows {sorted(parser.rows.keys() ^ guide)}")
    if parser.ids["structfield.0"] != int(private):
        raise ValueError(f"{page} unexpected tuple field visibility")
    for label, (stem, docs) in expected.items():
        if label == "Flags.0":
            if parser.rows[label]:
                raise ValueError("the private field has no shared public target")
            if not private:
                continue
            anchor = stem
        else:
            trait, name = label.split("::")
            if trait in ("Extend", "FromIterator"):
                trait += "%3CFlags%3E"
            owner = "impl-Flags" if trait == "inherent" else f"impl-{trait}-for-Flags"
            signatures = [key for key, parent in parser.owners.items() if parent == owner
                          and re.fullmatch(re.escape(stem) + r"(?:-\d+)?", key)]
            if len(signatures) != 1 or parser.ids[signatures[0]] != 1 or parser.ids[owner] != 1:
                raise ValueError(f"{page} missing or ambiguous signature for {label}")
            anchor, = signatures
            # Compiler versions assign different suffixes to fmt and Output.
            target = owner if name in ("fmt", "Output") else anchor
            if label in guide and parser.rows[label] != ["#" + target]:
                raise ValueError(f"{page} {label} must link to #{target}")
        rendered = " ".join("".join(parser.prose.get(anchor, [])).split())
        if rendered != docs:
            raise ValueError(f"{page} missing or mismatched direct prose for {label}")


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
    raw = args.inventory.read_bytes()
    check_inventory(args.private / "io/flags/struct.Flags.html", hashlib.sha256(raw).hexdigest())
    expected = flag_members(json.loads(raw))
    for folder, private in [(args.public, False), (args.private, True)]:
        check_page(folder / "io/flags/struct.Flags.html", expected, private=private)
    print(f"Verified {len(GUIDE)} guide entries and {len(expected)} direct Flags descriptions "
          "across public and private Rustdoc")


if __name__ == "__main__":
    main()
