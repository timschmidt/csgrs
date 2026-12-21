#!/usr/bin/env python3
"""Check static file links in one or more freshly rendered Rustdoc crate directories.

Check same-crate HTML destinations, unexpanded Rust module paths and relative
repository files that Markdown would resolve inside the HTML tree. Match links
to files on the project's main branch against the selected checkout. External
sites, generated JavaScript, general fragment resolution and link text are outside
this check. A passing check does not establish that a link has the right meaning.
"""

import argparse
from collections import Counter
from html.parser import HTMLParser
from pathlib import Path
import posixpath
import re
import sys
from urllib.parse import unquote, urlsplit


REPOSITORY = Path(__file__).resolve().parents[1]
BLOB = "https://github.com/timschmidt/csgrs/blob/main/"


class PageLinks(HTMLParser):
    """Collect distinct hrefs on anchors, excluding comments and escaped examples."""

    def __init__(self):
        """Keep only the current page's destinations."""
        super().__init__()
        self.links = set()

    def handle_starttag(self, tag, attrs):
        """A named anchor without an href is a destination only."""
        if tag == "a" and (href := dict(attrs).get("href")):
            self.links.add(href)


def destination_error(source, href, pages, repository, siblings):
    """Resolve URL paths relative to the current page before testing crate membership."""
    url = urlsplit(href)
    if href.startswith(BLOB):
        path = unquote(url.path.removeprefix(urlsplit(BLOB).path))
        if ".." in path.split("/") or path.startswith("/") or not (repository / path).is_file():
            return f"missing repository file {path}"
        return None
    if url.scheme or url.netloc or not url.path or url.path.startswith("/"):
        return None
    path = unquote(url.path)
    target = posixpath.normpath(posixpath.join(posixpath.dirname(source), path))
    if path in {"self", "super", "crate"} or path.endswith((".md", ".rs", ".step")):
        return f"unresolved Rustdoc destination {path}"
    if not target.endswith(".html"):
        return None
    crate, _, local = target.partition("/")
    if crate == source.split("/", 1)[0]:
        if target not in pages:
            return f"missing local page {target}"
    elif crate in siblings and not (siblings[crate] / local).is_file():
        return f"missing sibling page {target} ({href})"
    return None


def check_crate(directory, repository=REPOSITORY, *, check_siblings=False):
    """Check every HTML page including private definitions, redirects and inlined copies."""
    if not (directory / "index.html").is_file():
        raise ValueError(f"{directory} is missing a crate index")
    pages = {file.relative_to(directory.parent).as_posix(): file
             for file in directory.rglob("*.html")}
    siblings = {}
    if check_siblings:
        siblings = {index.parent.name: index.parent for index in directory.parent.glob("*/index.html")}
    errors = []
    for source, page in sorted(pages.items()):
        parser = PageLinks()
        parser.feed(page.read_text(encoding="utf-8"))
        parser.close()
        for href in sorted(parser.links):
            if error := destination_error(source, href, pages, repository, siblings):
                errors.append(f"{source}: {error}")
    return len(pages), errors


class IntervalLinks(HTMLParser):
    """Locate Rustdoc's misdirected implementation links on the inlined trait page."""

    def __init__(self):
        """Retain exact start tags so unrelated HTML stays byte-for-byte intact."""
        super().__init__()
        self.ids = Counter()
        self.edits = Counter()

    def handle_starttag(self, tag, attrs):
        """Match only member links into the nonexistent foreign type for mod backend."""
        attrs = dict(attrs)
        if identifier := attrs.get("id"):
            self.ids[identifier] += 1
        href = attrs.get("href", "")
        if tag == "a" and re.fullmatch(
            r"\.\./hyperlattice_interval/foreigntype\.backend\.html#(?:tymethod|associatedtype)\.\w+",
            href,
        ):
            self.edits[self.get_starttag_text(), href] += 1


def repair_interval_links(directory):
    """Restore Rustdoc's public fragment targets only when each resolves exactly once."""
    page = directory / "trait.IntervalArithmetic.html"
    if directory.name != "hyperlattice" or not page.is_file():
        return 0
    if page.is_symlink() or not (directory / "index.html").is_file():
        raise ValueError(f"{page}: expected a rendered crate and regular trait page")
    if (directory.parent / "hyperlattice_interval/foreigntype.backend.html").exists():
        return 0
    html = page.read_bytes().decode()
    parser = IntervalLinks()
    parser.feed(html)
    parser.close()
    for (tag, href), count in parser.edits.items():
        fragment = href.split("#")[1]
        attr = f'href="{href}"'
        if parser.ids[fragment] != 1 or html.count(tag) != count or tag.count(attr) != 1:
            raise ValueError(f"{page}: cannot uniquely resolve {href}")
        html = html.replace(tag, tag.replace(attr, f'href="#{fragment}"'))
    if parser.edits:
        page.write_bytes(html.encode())
    return parser.edits.total()


def main():
    """Distinguish broken destinations from unusable inputs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--siblings", action="store_true",
                        help="also check HTML links to sibling directories with a crate index")
    parser.add_argument("--repair-interval-links", action="store_true",
                        help="rewrite known broken Hyperlattice trait links in place before checking")
    parser.add_argument("directory", type=Path, nargs="+", help="crate directory containing index.html")
    args = parser.parse_args()
    failed = False
    for directory in args.directory:
        try:
            if args.repair_interval_links:
                changed = repair_interval_links(directory)
                print(f"{directory.name}: repaired {changed} interval links")
            pages, errors = check_crate(directory, check_siblings=args.siblings)
        except (OSError, ValueError) as error:
            parser.exit(2, f"{error}\n")
        for error in errors:
            print(error)
        print(f"{directory.name}: {pages} pages, {len(errors)} link errors", flush=True)
        failed |= bool(errors)
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
