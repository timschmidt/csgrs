#!/usr/bin/env python3
"""Check derived methods and associated types against private Rustdoc JSON.

Pass the JSON file and its crate's HTML directory. Check the defining type
page, including private modules, for each automatically derived method
and associated type. A link inside a type expression cannot document the
associated type being defined.
With --exports private also check local re-exports. With --exports
public check the public HTML instead. Follow named types, local module
aliases and module globs through the rendered listings. Count each
inlined copy separately. Foreign exports are outside this inventory.
For From<Local> on an external type, check the local argument's page
and require both type paths in the enclosing implementation header.
For wasm-bindgen's two hidden descriptor traits, a fragment must refer
to a unique fully qualified guide entry linking back to that exact method.
Require the expected number of matching trait signatures, each with a unique
section ID and prose. The source location, member name and trait link
identify it even when its body has no prose. This keeps hidden compiler
methods visible as gaps and detects duplicate signatures with a single
description.
Reject local Eq field assertions absent from the inventory, including
owners with no expected methods. With --exports this includes leftover
nominal pages in the crate directory. Use a fresh HTML tree.
This does not change the direct-doc counts in check_rustdoc_items.py
or assess whether the type explains the semantics of the derived operation.
Exit 1 for missing pages, mismatched listings, headings, signature
counts, invalid section IDs or missing prose.
Exit 2 for an unusable inventory, including distinct source paths
that map to the same rendered filename within a member kind.
"""

import argparse
from collections import Counter, defaultdict
from functools import cache
from html.parser import HTMLParser
import json
import os
from pathlib import Path
import re
import sys

from check_rustdoc_html import item_filename
from check_rustdoc_items import automatically_derived


EQ_CHECKS = frozenset({
    ("core::cmp::Eq", "assert_receiver_is_total_eq"),
    ("core::cmp::Eq", "assert_fields_are_eq"),
})
"""Compiler field checks emitted by the older and current Eq derives."""

DESCRIBE = "wasm_bindgen::describe::WasmDescribe"
DESCRIPTORS = {(DESCRIBE, "describe"), (DESCRIBE + "Vector", "describe_vector")}
"""Hidden binding traits for which Rustdoc can emit a fragment without a trait URL."""

TYPE_KINDS = ("struct", "enum", "union")
"""Nominal owners with a dedicated Rustdoc page and type heading."""


class MemberDocs(HTMLParser):
    """Collect linked trait signatures and prose, including bare sections."""

    def __init__(self, *, associated_types):
        """Rustdoc wraps associated types in generic toggles and functions in method toggles."""
        super().__init__()
        self.section_class = "associatedtype" if associated_types else "method"
        self.name_class = "associatedtype" if associated_types else "fn"
        self.toggle = "toggle" if associated_types else "method-toggle"
        self.members = []
        self.ids = Counter()
        self.guide_links = {}
        self.guide = None
        self.in_name = False
        self.signature = False
        self.depth = 0
        self.impl_depth = 0
        self.heading = False
        self.types = []
        self.in_title = False
        self.title_kind = None
        self.titles = []

    def handle_starttag(self, tag, attrs):
        """Bind the defining link and docblock to the same trait member."""
        attrs = dict(attrs)
        classes = attrs.get("class", "").split()
        if "id" in attrs:
            self.ids[attrs["id"]] += 1
        if tag == "a" and attrs.get("id", "").startswith("tymethod."):
            self.guide = attrs["id"]
            self.guide_href = attrs.get("href")
            self.guide_text = []
        if tag == "h1":
            self.in_title = True
        if self.in_title and tag == "span" and attrs.get("class") in TYPE_KINDS:
            self.title_kind = attrs["class"]
            self.title_text = []
        if tag == "details":
            if self.impl_depth:
                self.impl_depth += 1
            elif "implementors-toggle" in classes:
                self.impl_depth = 1
            if self.depth:
                self.depth += 1
            elif self.toggle in classes and "implementors-toggle" not in classes:
                self.depth = 1
                self.link = self.source = None
                self.signature = False
                self.in_summary = False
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
        if self.depth > 1:
            return
        if self.depth and tag == "summary":
            self.in_summary = True
        if tag == "section" and "trait-impl" in classes and self.section_class in classes:
            # Rustdoc can omit the entire toggle for a member without prose.
            self.signature = not self.depth or self.in_summary
            self.saw_name = False
            self.label = []
            self.anchor = attrs.get("id")
            self.link = self.source = None
        if self.signature and tag == "a":
            if self.name_class in classes and not self.saw_name:
                # A missing href on the definition cannot be repaired by a
                # later link, e.g. the right-hand side of type Abi = T::Abi.
                self.saw_name = True
                self.in_name = True
                self.link = attrs.get("href")
            if "src" in classes:
                self.source = attrs.get("href")
        if self.depth and not self.in_summary and tag == "div" and (self.block or "docblock" in classes):
            self.block += 1

    def handle_data(self, data):
        """Accumulate the whole description so nested markup cannot split a navigation label."""
        if self.guide:
            self.guide_text.append(data)
        if self.title_kind:
            self.title_text.append(data)
        if self.in_name:
            self.label.append(data)
        if self.depth == 1 and self.block:
            self.text.append(data)

    def handle_endtag(self, tag):
        """Record each matched signature separately from its description."""
        if tag == "h1":
            self.in_title = False
        if tag == "span" and self.title_kind:
            self.titles.append(item_filename(self.title_kind, "".join(self.title_text)))
            self.title_kind = None
        if tag == "a" and self.guide:
            self.guide_links[self.guide] = (self.guide_href, "".join(self.guide_text))
            self.guide = None
        if tag == "a":
            self.in_name = False
        if tag == "summary" and self.depth == 1:
            self.in_summary = False
        if tag == "section":
            self.heading = False
        if tag == "details" and self.impl_depth:
            self.impl_depth -= 1
            if not self.impl_depth:
                self.types = []
        if tag == "section" and self.depth <= 1:
            if not self.depth and self.signature and self.link and self.source:
                self.record(False)
            self.signature = False
        if tag == "div" and self.depth == 1 and self.block:
            self.block -= 1
        if tag == "details" and self.depth:
            self.depth -= 1
            if not self.depth and self.link and self.source:
                text = " ".join("".join(self.text).split())
                documented = not self.block and text not in ("", "Read more")
                self.record(documented)

    def record(self, documented):
        """Keep the anchor, defining label and description on the same signature."""
        self.members.append((self.source, self.link, tuple(self.types),
                             "".join(self.label), self.anchor, documented))

    def valid_anchor(self, anchor, name):
        """Require one target on this page, allowing Rustdoc's numbered name collisions."""
        base = f"{self.section_class}.{name}"
        return (anchor is not None and self.ids[anchor] == 1
                and re.fullmatch(re.escape(base) + r"(?:-[1-9][0-9]*)?", anchor) is not None)

    def matches(self, source, trait, method, types):
        """Yield the page anchor and prose flag for each matching signature."""
        anchors = ("associatedtype",) if self.section_class == "associatedtype" else ("tymethod", "method")
        *modules, name = trait.split("::")
        target = "/".join([*modules, f"trait.{name}.html"])
        suffixes = tuple(f"/{target}#{kind}.{method}" for kind in anchors)
        for location, link, header, label, anchor, prose in self.members:
            if not location.endswith(source):
                continue
            if not link.endswith(suffixes):
                # Public Rustdoc omits the hidden trait path. Resolve the
                # actual target and require the same fully qualified identity
                # as a trait URL plus a unique return link to this signature.
                target = f"tymethod.{method}"
                if not ((trait, method) in DESCRIPTORS and link == "#" + target
                        and anchor == f"method.{method}"
                        and self.ids[target] == self.ids[anchor] == 1
                        and self.guide_links.get(target) == ("#" + anchor, trait + "::" + method)):
                    continue
            if label == method and (not types or types == header):
                yield anchor, prose

    def unexpected_eq(self, page, crate, expected):
        """Find local compiler checks omitted by a stale or ordinary inventory.

        A fieldless derive can inherit the default method. Its source belongs to
        core, so the trait link alone does not identify a local definition.
        """
        root = f"/src/{crate}/"
        known = {(source, method) for source, trait, method, _ in expected
                 if (trait, method) in EQ_CHECKS}
        for source, link, *_ in self.members:
            method = link.rsplit(".", 1)[-1]
            if (("core::cmp::Eq", method) in EQ_CHECKS
                    and link.endswith("/core/cmp/trait.Eq.html#method." + method)
                    and root in source
                    and not any(method == name and source.endswith(path) for path, name in known)):
                yield f"{page} unexpected local Eq::{method} at {source}"

    @classmethod
    def read(cls, path, *, associated_types):
        """Parse one defining page for a single kind of member."""
        parser = cls(associated_types=associated_types)
        parser.feed(path.read_text(encoding="utf-8"))
        parser.close()
        return parser


def derived_definitions(report, kind):
    """Yield the rendered identity, owner ID and compiler item of each derivation."""
    if report["includes_private"] is not True:
        raise ValueError("build with --document-private-items")
    index = report["index"]
    root = index[str(report["root"])]
    source_root = Path(root["span"]["filename"]).parent
    sources = {}
    for item in index.values():
        if item["crate_id"] != root["crate_id"] or not automatically_derived(item):
            continue
        if "impl" not in item["inner"]:
            continue
        impl = item["inner"]["impl"]
        for key in impl["items"]:
            member = index[str(key)]
            if kind not in member["inner"]:
                continue
            owner_id = str(impl["for"]["resolved_path"]["id"])
            owner = report["paths"][owner_id]
            trait = report["paths"][str(impl["trait"]["id"])]
            types = ()
            if owner["crate_id"] != root["crate_id"] and trait["path"] == ["core", "convert", "From"]:
                # Rustdoc places the foreign impl alongside the local argument.
                argument, = impl["trait"]["args"]["angle_bracketed"]["args"]
                owner_id = str(argument["type"]["resolved_path"]["id"])
                local = report["paths"][owner_id]
                types = tuple(t["kind"] + " " + "::".join(t["path"]) for t in (local, owner))
                owner = local
            if owner["crate_id"] != root["crate_id"] or trait["kind"] != "trait":
                raise ValueError(f"unresolved type or trait for member {key}")
            crate, *modules, name = owner["path"]
            if crate != root["name"]:
                raise ValueError(f"unexpected owner path for member {key}")
            page = Path(*modules, f"{owner['kind']}.{name}.html")
            span = member["span"]
            # Rustdoc keeps #[path] spellings in JSON. Its source links cancel
            # parent steps and discard those above the crate's source directory.
            relative = Path(span["filename"]).relative_to(source_root)
            path = Path(os.path.normpath(relative))
            file = "/".join(part for part in path.parts if part != "..")
            if not file or sources.setdefault(file, path) != path:
                raise ValueError(f"ambiguous source path for {file!r}")
            start, end = span["begin"][0], span["end"][0]
            lines = str(start) if start == end else f"{start}-{end}"
            source = f"/src/{crate}/{file}.html#{lines}"
            key = (source, "::".join(trait["path"]), member["name"], types)
            yield page, key, owner_id, member


def derived_members(report, kind):
    """Group one Rustdoc member kind by owner page, source, trait and name."""
    pages = defaultdict(Counter)
    for page, key, _, _ in derived_definitions(report, kind):
        pages[page][key] += 1
    return pages


def derived_methods(report):
    """Return the nonempty function inventory used by method-only audits."""
    pages = derived_members(report, "function")
    if not pages:
        raise ValueError("no automatically derived methods in this build")
    return pages


class TypeListing(HTMLParser):
    """Distinguish inline type pages from links under a module's Re-exports."""

    def __init__(self):
        """Keep repeated entries so duplicates cannot mask omissions."""
        super().__init__()
        self.pages = defaultdict(list)
        self.links = defaultdict(list)
        self.globs = defaultdict(list)
        self.in_term = False
        self.kind = None

    def handle_starttag(self, tag, attrs):
        """Collect type and module links from listing terms, excluding summaries."""
        attrs = dict(attrs)
        if tag == "dt":
            self.in_term = True
            self.term = []
            self.module_links = []
            self.alias = attrs.get("id", "").removeprefix("reexport.")
        if self.in_term and tag == "a" and attrs.get("class") in (*TYPE_KINDS, "mod"):
            if self.alias:
                self.links[self.alias].append(attrs.get("href"))
            else:
                self.kind = attrs["class"]
                self.href = attrs.get("href")
                self.label = []

    def handle_data(self, data):
        """Join names and glob sources across Rustdoc's word breaks."""
        if self.in_term:
            self.term.append(data)
        if self.kind:
            self.label.append(data)

    def handle_endtag(self, tag):
        """Keep the destination paired with its label even for sibling aliases."""
        if tag == "a" and self.kind:
            name = "".join(self.label)
            if self.kind == "mod":
                self.module_links.append((name, self.href))
            else:
                self.pages[item_filename(self.kind, name)].append(self.href)
            self.kind = None
        if tag == "dt":
            for name, href in self.module_links:
                text = "".join(self.term).strip()
                if text.startswith("pub use ") and text.endswith("::*;"):
                    self.globs[text.removeprefix("pub use ").removesuffix("::*;")].append(href)
                else:
                    self.pages[name + "/index.html"].append(href)
            self.in_term = False


def export_targets(report, directory, mode, owners):
    """Map each rendered local type to its definition using compiler IDs.

    Require one link from the parent for each defining or inlined page,
    including each module on the way to a type. Module indexes decide
    whether a use is inlined. A linked re-export must resolve to a listed
    page for that same ID, possibly another alias.
    Never infer visibility from files left by a previous documentation run.
    """
    index = report["index"]
    root = index[str(report["root"])]
    pages = {}
    modules = {}
    links = []
    errors = []

    @cache
    def listing(folder):
        """Read each module page only when needed, including inlined globs."""
        parsed = TypeListing()
        parsed.feed((directory / folder / "index.html").read_text(encoding="utf-8"))
        parsed.close()
        return parsed

    def entries(folder, module_id, public_only, ancestors):
        """Expand only inlined globs. Explicit names take precedence over imports."""
        if module_id in ancestors:
            raise ValueError(f"cyclic module export {module_id}")
        ancestors = ancestors | {module_id}
        direct = {}
        globs = []
        for key in index[module_id]["inner"]["module"]["items"]:
            item = index[str(key)]
            if public_only and item["visibility"] != "public":
                continue
            inner = item["inner"]
            binding = inner.get("use") if isinstance(inner, dict) else None
            if binding and (item["visibility"] != "public" or binding["name"] == "_"):
                continue
            owner = str(binding["id"] if binding else key)
            module = "module" in index.get(owner, {}).get("inner", {})
            if module and index[owner]["crate_id"] != root["crate_id"]:
                continue
            if not module and owner not in owners:
                continue
            if binding and binding["is_glob"]:
                if module:
                    globs.append(binding)
                continue
            name = binding["name"] if binding else item["name"]
            if name in direct:
                raise ValueError(f"repeated export {name} in module {module_id}")
            direct[name] = (owner, module, bool(binding))
        yield from direct.items()
        imported = {}
        for binding in globs:
            source = binding["source"]
            target = str(binding["id"])
            if source in listing(folder).globs:
                links.append((folder, source + "::*", target, listing(folder).globs[source], True))
                continue
            for name, (owner, module, _) in entries(folder, target, True, ancestors):
                if name in direct:
                    continue
                if name in imported and imported[name][0] != owner:
                    raise ValueError(f"ambiguous glob export {name} in module {module_id}")
                imported[name] = (owner, module, True)
        yield from imported.items()

    pending = [(Path(), str(report["root"]), mode == "public", frozenset())]
    while pending:
        folder, module_id, public_only, ancestors = pending.pop()
        if folder / "index.html" in modules:
            raise ValueError(f"repeated module page {folder}")
        modules[folder / "index.html"] = module_id
        for name, (owner, module, exported) in entries(folder, module_id, public_only, ancestors):
            file = name + "/index.html" if module else item_filename(report["paths"][owner]["kind"], name)
            page = folder / file
            if exported and name in listing(folder).links:
                links.append((folder, name, owner, listing(folder).links[name], module))
                if listing(folder).pages[file]:
                    errors.append(f"{page} both linked and inlined")
                continue
            if listing(folder).pages[file] != [file]:
                errors.append(f"{page} expected one matching module link")
            if module:
                pending.append((folder / name, owner, public_only or exported, ancestors | {module_id}))
            else:
                pages[page] = owner

    for folder, name, owner, targets, module in links:
        page = folder / name
        if len(targets) != 1 or not targets[0]:
            errors.append(f"{page} expected one re-export link")
            continue
        target = Path(os.path.normpath(folder / targets[0]))
        if (modules if module else pages).get(target) != owner:
            errors.append(f"{page} re-export does not resolve to {owners.get(owner, owner)} via {target}")

    return pages, errors


def export_pages(report, directory, mode, methods, types):
    """Select derived member inventories by their rendered paths in this view."""
    root = report["index"][str(report["root"])]
    owners = {}
    for key, info in report["paths"].items():
        if info["crate_id"] != root["crate_id"] or info["kind"] not in TYPE_KINDS:
            continue
        _, *modules, name = info["path"]
        page = Path(*modules, item_filename(info["kind"], name))
        if page in methods or page in types:
            owners[key] = page

    pages, errors = export_targets(report, directory, mode, owners)

    def selected(groups):
        """Preserve the defining member's original source span for each copy."""
        result = dict(groups) if mode == "private" else {}
        for page, owner in pages.items():
            original = owners[owner]
            if original in groups:
                result[page] = groups[original]
        return result

    return selected(methods), selected(types), errors


def unlisted_eq_errors(report, directory, pages, *, exports):
    """Check the reverse direction when an owner has no expected method page.

    A different compiler may omit the local Eq assertion entirely. Inspect
    defining paths from JSON, or every nominal page in a fresh export tree.
    Rustdoc also links to default methods from core, so a trait URL alone
    only selects candidates for the same source check used on listed pages.
    """
    root = report["index"][str(report["root"])]
    if exports:
        candidates = (path for path in directory.rglob("*.html")
                      if path.name.partition(".")[0] in TYPE_KINDS)
    else:
        candidates = (directory.joinpath(*info["path"][1:-1], item_filename(info["kind"], info["path"][-1]))
                      for info in report["paths"].values()
                      if info["crate_id"] == root["crate_id"] and info["kind"] in TYPE_KINDS)
    tree = directory.resolve()
    for path in sorted(candidates):
        page = path.relative_to(directory)
        if page in pages or not path.is_file():
            continue
        if not path.resolve().is_relative_to(tree):
            raise ValueError(f"owner outside documentation tree {page}")
        html = path.read_bytes()
        if b"trait.Eq.html#method." not in html:
            continue
        parser = MemberDocs(associated_types=False)
        parser.feed(html.decode("utf-8"))
        parser.close()
        yield from parser.unexpected_eq(page, root["name"], ())


def check_pages(pages, directory, *, associated_types=False, check_titles=False):
    """Check the local section ID separately from the defining link and prose."""
    errors = []
    for page, expected in sorted(pages.items()):
        path = directory / page
        if not path.is_file():
            errors.append(f"{page} missing owner page")
            continue
        parser = MemberDocs.read(path, associated_types=associated_types)
        if check_titles and parser.titles != [page.name]:
            errors.append(f"{page} missing or mismatched type heading")
        if not associated_types:
            for crate in {source.split("/")[2] for source, *_ in expected}:
                errors.extend(parser.unexpected_eq(page, crate, expected))
        for (source, trait, method, types), count in sorted(expected.items()):
            matches = list(parser.matches(source, trait, method, types))
            signatures = len(matches)
            documented = sum(prose for _, prose in matches)
            if signatures == count and any(not parser.valid_anchor(anchor, method) for anchor, _ in matches):
                errors.append(f"{page} {trait}::{method} at {source} expected a unique matching section ID")
            if signatures != count or documented != count:
                noun = "signature" if signatures == 1 else "signatures"
                errors.append(
                    f"{page} {trait}::{method} at {source} expected {count} documented, "
                    f"found {documented} ({signatures} matching {noun} by source and trait, "
                    f"{signatures - documented} without prose)"
                )
    return errors


def main():
    """Report missing pages and descriptions separately from input errors."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--exports", choices=("private", "public"),
                        help="Check local type exports, including module copies, in this HTML view.")
    args = parser.parse_args()
    try:
        report = json.loads(args.inventory.read_text(encoding="utf-8"))
        pages = derived_members(report, "function")
        types = derived_members(report, "assoc_type")
        listing_errors = []
        if args.exports:
            pages, types, listing_errors = export_pages(report, args.directory, args.exports, pages, types)
        errors = check_pages(pages, args.directory, check_titles=bool(args.exports))
        errors.extend(unlisted_eq_errors(report, args.directory, pages, exports=args.exports))
        if not pages and not types and not listing_errors and not errors:
            raise ValueError("no automatically derived methods or associated types in this view")
        type_errors = check_pages(types, args.directory, associated_types=True,
                                  check_titles=bool(args.exports))
    except (OSError, KeyError, TypeError, ValueError) as error:
        print(f"cannot check derived methods ({error})", file=sys.stderr)
        return 2
    view = args.exports or "defining"
    for label, groups, failures in (
        ("methods", pages, errors),
        ("associated types", types, type_errors),
    ):
        if not groups and not failures:
            continue
        for error in failures:
            print(error)
        total = sum(entries.total() for entries in groups.values())
        noun = "error" if len(failures) == 1 else "errors"
        print(f"checked {total} derived {label} on {len(groups)} {view} pages, "
              f"{len(failures)} {noun}")
    for error in listing_errors:
        print(error)
    if listing_errors:
        print(f"{len(listing_errors)} additional errors in {view} module listings")
    return int(bool(listing_errors or errors or type_errors))


if __name__ == "__main__":
    sys.exit(main())
