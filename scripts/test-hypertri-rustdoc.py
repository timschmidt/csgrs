#!/usr/bin/env python3
"""Check Hypertri's public Rustdoc against private JSON from the same features."""

import argparse
import json
from pathlib import Path
import re

from check_rustdoc_html import check_introduction, export_errors, item_filename


def check(report, pages):
    """Verify every named public binding and the page reached through each local link."""
    index = report["index"]
    root = index[str(report["root"])]
    if root["name"] != "hypertri":
        raise ValueError("expected the Hypertri library inventory")
    modules = {
        item["name"]: item for key in root["inner"]["module"]["items"]
        if (item := index[str(key)])["visibility"] == "public" and "module" in item["inner"]
    }
    for folder, module in [("", root), *modules.items()]:
        directory = pages / folder
        listing = (directory / "index.html").read_text()
        links = re.findall(
            r'<dt id="reexport\.(\w+)"><code>pub use [^<]*<a [^>]*href="([^"]+)"', listing
        )
        inlined = 0
        for key in module["inner"]["module"]["items"]:
            item = index[str(key)]
            binding = item["inner"].get("use")
            if not binding or item["visibility"] != "public":
                continue
            name = binding["name"]
            if binding["is_glob"] or not (item["docs"] or "").strip():
                yield f"{directory}: expected a documented named binding for {name}"
                continue
            target = report["paths"][str(binding["id"])]
            # Foreign definitions can be inlined at both the root and types/.
            # A local definition in a public module has its own canonical page.
            if target["crate_id"] == root["crate_id"] and target["path"][1] in modules:
                _, *parts, original = target["path"]
                path = Path(*parts, item_filename(target["kind"], original))
                if (name, path.as_posix()) not in links:
                    yield f"{name}: expected link to {path}"
                    continue
                links.remove((name, path.as_posix()))
                if error := check_introduction(pages / path):
                    yield error
            else:
                inlined += 1
                if f'id="reexport.{name}"' in listing:
                    yield f"{directory}: expected an inlined page for {name}"
        if inlined:
            yield from export_errors(report, directory, module, allow_links=True)
        for name, href in links:
            yield f"{directory}: unexpected re-export {name} to {href}"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("html", type=Path)
    args = parser.parse_args()
    errors = list(check(json.loads(args.inventory.read_text()), args.html))
    if errors:
        raise SystemExit("\n".join(errors))
