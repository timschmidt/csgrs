#!/usr/bin/env python3
"""Check derived methods in matching private Rustdoc JSON and HTML builds.

Pass the JSON file and its crate's HTML directory. Check the defining type
page, including private modules, for each automatically derived method.
For From<Local> on an external type, check the local argument's page
and require both type paths in the enclosing implementation header.
Match the source location and the external trait link before counting
rendered prose. This does not change the direct-doc counts in check_rustdoc_items.py
or assess whether the type explains the semantics of the derived operation.
Exit 1 for missing documentation and 2 for an unusable inventory.
"""

import argparse
from collections import Counter, defaultdict
from html.parser import HTMLParser
import json
from pathlib import Path
import sys


class MethodDocs(HTMLParser):
    """Collect trait links and prose within individual Rustdoc method toggles."""

    def __init__(self):
        """Start outside any method and keep repeated links distinct."""
        super().__init__()
        self.methods = Counter()
        self.depth = 0
        self.impl_depth = 0
        self.heading = False
        self.types = []

    def handle_starttag(self, tag, attrs):
        """Bind the signature link and docblock to the same method."""
        attrs = dict(attrs)
        classes = attrs.get("class", "").split()
        if tag == "details":
            if self.impl_depth:
                self.impl_depth += 1
            elif "implementors-toggle" in classes:
                self.impl_depth = 1
            if self.depth:
                self.depth += 1
            elif "method-toggle" in classes:
                self.depth = 1
                self.link = self.source = None
                self.signature = False
                self.block = 0
                self.text = []
        if self.impl_depth == 1:
            if tag == "section" and "impl" in classes:
                self.heading = True
                self.types = []
            if self.heading and tag == "a" and "title" in attrs:
                title = attrs["title"]
                if title.startswith(("struct ", "enum ", "union ")):
                    self.types.append(title)
        if self.depth != 1:
            return
        if tag == "section" and "trait-impl" in classes and "method" in classes:
            self.signature = True
        if self.signature and tag == "a":
            if "fn" in classes:
                self.link = attrs.get("href")
            if "src" in classes:
                self.source = attrs.get("href")
        if tag == "div" and (self.block or "docblock" in classes):
            self.block += 1

    def handle_data(self, data):
        """A navigation link by itself supplies no description."""
        if self.depth == 1 and self.block and data.strip() not in ("", "Read more"):
            self.text.append(data)

    def handle_endtag(self, tag):
        """Only complete methods with nonempty documentation count."""
        if tag == "section":
            self.heading = False
        if tag == "details" and self.impl_depth:
            self.impl_depth -= 1
            if not self.impl_depth:
                self.types = []
        if tag == "section" and self.depth == 1:
            self.signature = False
        if tag == "div" and self.depth == 1 and self.block:
            self.block -= 1
        if tag == "details" and self.depth:
            self.depth -= 1
            if not self.depth and self.link and self.source and self.text and not self.block:
                self.methods[self.source, self.link, tuple(self.types)] += 1


def derived_methods(report):
    """Resolve local derived functions through impl, trait and type IDs."""
    if report["includes_private"] is not True:
        raise ValueError("build with --document-private-items")
    index = report["index"]
    root = index[str(report["root"])]
    source_root = Path(root["span"]["filename"]).parent
    pages = defaultdict(Counter)
    for item in index.values():
        if item["crate_id"] != root["crate_id"] or "automatically_derived" not in item["attrs"]:
            continue
        if "impl" not in item["inner"]:
            continue
        impl = item["inner"]["impl"]
        for key in impl["items"]:
            member = index[str(key)]
            if "function" not in member["inner"]:
                continue
            owner = report["paths"][str(impl["for"]["resolved_path"]["id"])]
            trait = report["paths"][str(impl["trait"]["id"])]
            types = ()
            if owner["crate_id"] != root["crate_id"] and trait["path"] == ["core", "convert", "From"]:
                # Rustdoc places the foreign impl alongside the local argument.
                argument, = impl["trait"]["args"]["angle_bracketed"]["args"]
                local = report["paths"][str(argument["type"]["resolved_path"]["id"])]
                types = tuple(t["kind"] + " " + "::".join(t["path"]) for t in (local, owner))
                owner = local
            if owner["crate_id"] != root["crate_id"] or trait["kind"] != "trait":
                raise ValueError(f"unresolved type or trait for method {key}")
            crate, *modules, name = owner["path"]
            if crate != root["name"]:
                raise ValueError(f"unexpected owner path for method {key}")
            page = Path(*modules, f"{owner['kind']}.{name}.html")
            span = member["span"]
            file = Path(span["filename"]).relative_to(source_root).as_posix()
            start, end = span["begin"][0], span["end"][0]
            lines = str(start) if start == end else f"{start}-{end}"
            source = f"/src/{crate}/{file}.html#{lines}"
            pages[page][source, "::".join(trait["path"]), member["name"], types] += 1
    if not pages:
        raise ValueError("no automatically derived methods in this build")
    return pages


def check_pages(pages, directory):
    """Check each defining page once, requiring a distinct link per method."""
    errors = []
    for page, expected in sorted(pages.items()):
        path = directory / page
        if not path.is_file():
            errors.append(f"{page} missing owner page")
            continue
        parser = MethodDocs()
        parser.feed(path.read_text(encoding="utf-8"))
        parser.close()
        for (source, trait, method, types), count in sorted(expected.items()):
            *modules, name = trait.split("::")
            target = "/".join([*modules, f"trait.{name}.html"])
            suffixes = tuple(f"/{target}#{kind}.{method}" for kind in ("tymethod", "method"))
            found = sum(n for (location, link, header), n in parser.methods.items()
                        if location.endswith(source) and link.endswith(suffixes)
                        and (not types or types == header))
            if found != count:
                errors.append(f"{page} {trait}::{method} at {source} expected {count} documented, found {found}")
    return errors


def main():
    """Report missing pages and descriptions separately from input errors."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    try:
        pages = derived_methods(json.loads(args.inventory.read_text(encoding="utf-8")))
        errors = check_pages(pages, args.directory)
    except (OSError, KeyError, TypeError, ValueError) as error:
        print(f"cannot check derived methods ({error})", file=sys.stderr)
        return 2
    for error in errors:
        print(error)
    total = sum(methods.total() for methods in pages.values())
    print(f"checked {total} derived methods on {len(pages)} defining pages, {len(errors)} errors")
    return int(bool(errors))


if __name__ == "__main__":
    sys.exit(main())
