#!/usr/bin/env python3
"""Check a private Hyperpath HTML and JSON build from one configuration.

Pass hyperpath.json and the directory containing the crate HTML index.
Compiler-derived members are counted separately in the audit ledger.
"""

import argparse
from html.parser import HTMLParser
import json
from pathlib import Path

from check_rustdoc_items import item_coverage


class Introduction(HTMLParser):
    """Collect the visible text of an item's first Rustdoc paragraph."""

    def __init__(self):
        """Wait for the item's documentation before collecting paragraph text."""
        super().__init__()
        self.in_docs = False
        self.in_paragraph = False
        self.done = False
        self.text = []

    def handle_starttag(self, tag, attrs):
        """Ignore navigation and declarations before the first documentation block."""
        if tag == "div" and "docblock" in dict(attrs).get("class", "").split():
            self.in_docs = True
        if self.in_docs and not self.done and tag == "p":
            self.in_paragraph = True

    def handle_data(self, data):
        """Include text inside links and inline code in reading order."""
        if self.in_paragraph:
            self.text.append(data)

    def handle_endtag(self, tag):
        """Ignore fields and methods following the item introduction."""
        if self.in_paragraph and tag == "p":
            self.in_paragraph = False
            self.done = True


def check(inventory, root):
    """Require authored prose and reject duplicated intros on inlined exports."""
    report = json.loads(inventory.read_text())
    coverage = item_coverage(report, set())
    if coverage["crate"] != "hyperpath":
        raise ValueError("expected the Hyperpath library inventory")
    errors = [
        f"{row['source']}:{row['line']} missing {row['role']} docs for {row['name']}"
        for row in coverage["missing"]
        if row["role"] != "derived trait member"
    ]
    index = (root / "index.html").read_text()
    # The root links to public modules. Their own exports from private
    # modules are inlined, so only the latter can duplicate a summary.
    checked = 0
    crate_id = report["index"][str(report["root"])]["crate_id"]
    for item in report["index"].values():
        if item["crate_id"] != crate_id or not isinstance(item["inner"], dict):
            continue
        binding = item["inner"].get("use")
        if not binding or item["visibility"] != "public" or binding["is_glob"]:
            continue
        name = binding["name"]
        module = Path(item["span"]["filename"]).stem
        if module == "lib":
            if f'id="reexport.{name}"' not in index:
                errors.append(f"missing root re-export of {name}")
            continue
        target = report["index"][str(binding["id"])]
        kind = next(iter(target["inner"]))
        prefix = "fn" if kind == "function" else kind
        page = root / module / f"{prefix}.{name}.html"
        intro = Introduction()
        intro.feed(page.read_text())
        intro.close()
        lines = [line.strip() for line in "".join(intro.text).splitlines() if line.strip()]
        if not lines:
            errors.append(f"{page} has no introduction")
        elif any(lines[:n] == lines[n : 2 * n] for n in range(1, len(lines) // 2 + 1)):
            errors.append(f"{page} repeats its introduction")
        checked += 1
    if not checked:
        errors.append("no inlined exports checked")
    return errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("html", type=Path)
    args = parser.parse_args()
    failures = check(args.inventory, args.html)
    if failures:
        raise SystemExit("\n".join(failures))
