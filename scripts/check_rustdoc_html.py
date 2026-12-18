"""Check rendered Rustdoc introductions on inlined re-export pages."""

import argparse
from html.parser import HTMLParser
import json
from pathlib import Path
import re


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
        """Only the item's own description can supply its introduction."""
        if tag == "details" and "top-doc" in dict(attrs).get("class", "").split():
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
        if tag == "details":
            self.in_docs = False


def check_introduction(page, summary=None):
    """Check for missing or repeated introductions and optionally match an export summary."""
    intro = Introduction()
    intro.feed(page.read_text())
    intro.close()
    lines = [line.strip() for line in "".join(intro.text).splitlines() if line.strip()]
    if not lines:
        return f"{page} has no introduction"
    elif any(lines[:n] == lines[n : 2 * n] for n in range(1, len(lines) // 2 + 1)):
        return f"{page} repeats its introduction"
    if summary is not None:
        # Rustdoc applies smart punctuation to prose and renders inline code.
        summary = re.sub(r"\[(`[^`]+`)\]", r"\1", summary)
        expected = summary.replace("`", "").replace("’", "'").split()
        actual = "".join(intro.text).replace("’", "'").split()
        if not expected or expected != actual:
            return f"{page}: expected only the export summary in the first paragraph"
    return None


def item_filename(kind, name):
    """Map the compiler's item kind to its Rustdoc page prefix."""
    prefix = {"function": "fn", "type_alias": "type"}.get(kind, kind)
    return f"{prefix}.{name}.html"


def export_errors(report, pages, module=None, *, allow_links=False):
    """Check named exports with plain or inline-code summaries in one inlined module.

    Rustdoc joins docs from a chain of imports to the defining prose. A
    paragraph boundary keeps that material out of the public one-line summary.
    Module links and wildcard exports have no single item page to compare.
    """
    index = report["index"]
    scope = module if module is not None else index[str(report["root"])]
    listing = (pages / "index.html").read_text() if allow_links else ""
    checked = 0
    for key in scope["inner"]["module"]["items"]:
        item = index[str(key)]
        binding = item["inner"].get("use")
        if not binding or item["visibility"] != "public" or binding["is_glob"]:
            continue
        name = binding["name"]
        kind = report["paths"][str(binding["id"])]["kind"]
        if kind == "module" or f'id="reexport.{name}"' in listing:
            continue
        page = pages / item_filename(kind, name)
        summary = (item["docs"] or "").strip().split("\n\n", 1)[0]
        if error := check_introduction(page, summary):
            yield error
        checked += 1
    if not checked:
        yield f"{pages}: no inlined exports checked"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path, help="private Rustdoc JSON")
    parser.add_argument("html", type=Path, help="matching public crate directory")
    parser.add_argument(
        "--module", action="append", help="module path relative to the crate, e.g. step or io::svg"
    )
    args = parser.parse_args()
    report = json.loads(args.inventory.read_text())
    root = report["index"][str(report["root"])]
    errors = []
    for name in args.module or [""]:
        parts = name.split("::") if name else []
        module = root
        for part in parts:
            children = (report["index"][str(key)] for key in module["inner"]["module"]["items"])
            module = next(
                (item for item in children if item["name"] == part and "module" in item["inner"]),
                None,
            )
            if module is None:
                parser.error(f"missing module {name}")
        errors.extend(export_errors(report, args.html.joinpath(*parts), module))
    if errors:
        raise SystemExit("\n".join(errors))
