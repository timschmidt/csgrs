#!/usr/bin/env python3
"""Check a private Hyperpath HTML and JSON build from one configuration.

Pass hyperpath.json and the directory containing the crate HTML index.
Compiler-derived members are counted separately in the audit ledger.
"""

import argparse
import json
from pathlib import Path

from check_rustdoc_html import check_introduction
from check_rustdoc_items import item_coverage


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
        if error := check_introduction(page):
            errors.append(error)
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
