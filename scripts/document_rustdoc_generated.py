#!/usr/bin/env python3
"""Write a Markdown companion for compiler field checks and csgrs array bindings.

Supply the Rustdoc HTML root and matching private JSON files. Render stdout
with rustdoc in the HTML root so each entry links to its actual signature.
Use --exports to include the corresponding inlined copies in the private view.
Optionally publish a separate HTML copy with the same notes at each signature,
or verify those pages against the originals without writing a second copy.
Use --verify-index to check the rendered HTML companion beside the
crate directories in the original or verified copy.
The input pages stay unchanged. Supplementary notes supply no coverage to
check_rustdoc_derived.py. Run that checker separately for all raw gaps.
Use a fresh HTML tree. Local Eq assertions on unlisted defining pages or,
with --exports, extra owner copies indicate mismatched inputs.
"""

import argparse
from collections import Counter, defaultdict
from html import escape
from html.parser import HTMLParser
from itertools import groupby, zip_longest
import json
from pathlib import Path
import re
import shutil
import sys
import tempfile
import tomllib
from urllib.parse import quote

from check_rustdoc_derived import (
    DESCRIBE, DESCRIPTORS, EQ_CHECKS, MemberDocs, derived_definitions, export_targets, unlisted_eq_errors,
)


VECTOR = "wasm_bindgen::convert::traits::Vector"
MEMBERS = {
    *DESCRIPTORS,
    (VECTOR + "IntoWasmAbi", "vector_into_abi"),
    (VECTOR + "FromWasmAbi", "vector_from_abi"),
    (VECTOR + "IntoWasmAbi", "Abi"),
    (VECTOR + "FromWasmAbi", "Abi"),
}


def fields(index, shape):
    """Read the positional or named fields of one struct or enum variant."""
    if shape in ("unit", "plain"):
        return []
    if "tuple" in shape:
        ids = shape["tuple"]
    else:
        record = shape["plain"] if "plain" in shape else shape["struct"]
        if record["has_stripped_fields"]:
            raise ValueError("incomplete fields")
        ids = record["fields"]
    result = []
    for key in ids:
        item = index.get(str(key))
        if not item or "struct_field" not in item["inner"] or not item.get("name"):
            raise ValueError(f"invalid field reference {key}")
        result.append(item["name"])
    return result


def eq_fields(index, owner):
    """List the fields subject to the compile-time Eq bound, including payloads."""
    body = owner["inner"]
    if "struct" in body:
        return fields(index, body["struct"]["kind"])
    data = body["enum"]
    if data["has_stripped_variants"]:
        raise ValueError("incomplete variants")
    result = []
    for key in data["variants"]:
        variant = index[str(key)]
        for field in fields(index, variant["inner"]["variant"]["kind"]):
            result.append(variant["name"] + "." + field)
    return result


def check_eq_assertion(title, member):
    """Require the hidden, safe fn(&self) method emitted by the reviewed derives."""
    method = member["inner"]["function"]
    receiver = {"borrowed_ref": {"lifetime": None, "is_mutable": False, "type": {"generic": "Self"}}}
    if (not isinstance(method, dict)
            or not any(attr in ("#[doc(hidden)]", {"other": "#[doc(hidden)]"}) for attr in member["attrs"])
            or method.get("has_body") is not True
            or method.get("generics") != {"params": [], "where_predicates": []}
            or method.get("header") != {"abi": "Rust", "is_const": False, "is_unsafe": False, "is_async": False}
            or method.get("sig") != {"inputs": [["self", receiver]], "output": None, "is_c_variadic": False}):
        raise ValueError(f"{title} changed Eq field assertion")


def tuple_arity(payload):
    """Count top-level types in Rustdoc's tuple payload, excluding nested commas."""
    closing = {"(": ")", "[": "]", "<": ">", "{": "}"}
    stack = []
    count = 0
    start = 0
    for i, char in enumerate(payload):
        if char in closing:
            stack.append(closing[char])
        elif char == ">" and i and payload[i - 1] == "-":
            continue
        elif char in ")]>}":
            if not stack or stack.pop() != char:
                raise ValueError("unbalanced tuple field type")
        elif char == "," and not stack:
            if not payload[start:i].strip():
                raise ValueError("empty tuple field type")
            start = i + 1
            count += 1
    if stack:
        raise ValueError("incomplete tuple field type")
    return count + bool(payload[start:].strip())


def check_field_anchors(title, names, variants, parser):
    """Check the complete field list even if a rename preserved the derive line.

    Verify empty variants even when the same enum has payloads elsewhere.
    Rustdoc omits all field anchors for a tuple variant without field prose.
    Check the positional field count against the heading in both cases.
    """
    expected_variants = Counter("variant." + name for name in variants)
    actual_variants = {k: n for k, n in parser.ids.items() if re.fullmatch(r"variant\.[^.]+", k)}
    if actual_variants != expected_variants or any(n != 1 for n in expected_variants.values()):
        raise ValueError(f"{title} variant anchors disagree with the inventory")
    expected = Counter(
        "variant." + name.replace(".", ".field.") if "." in name else "structfield." + name
        for name in names
    )
    actual = {key: count for key, count in parser.ids.items()
              if key.startswith("structfield.") or re.fullmatch(r"variant\.[^.]+\.field\.[^.]+", key)}
    for variant, heading in parser.variants.items():
        prefix = f"variant.{variant}.field."
        anchors = {key for key in actual if key.startswith(prefix)}
        if heading.startswith(variant + "("):
            if not heading.endswith(")") or parser.ids["variant." + variant] != 1:
                raise ValueError(f"{title} ambiguous tuple field list for {variant}")
            arity = tuple_arity(heading[len(variant) + 1:-1])
            positions = {prefix + str(slot) for slot in range(arity)}
            if anchors and anchors != positions:
                raise ValueError(f"{title} tuple field anchors disagree with the heading for {variant}")
            if not anchors:
                actual.update(dict.fromkeys(positions, 1))
        elif any(key[len(prefix):].isdigit() for key in anchors):
            raise ValueError(f"{title} positional fields require a tuple heading for {variant}")
    if any(count != 1 for count in expected.values()) or actual != expected:
        raise ValueError(f"{title} field anchors disagree with the inventory")


class NoteLocations(MemberDocs):
    """Remember where Rustdoc ends each trait signature, before any prose."""

    def __init__(self, *, associated_types):
        """Collect positions separately for methods and associated types."""
        super().__init__(associated_types=associated_types)
        self.locations = {}
        self.variants = {}
        self.variant = None
        self.payload = None

    def handle_starttag(self, tag, attrs):
        """Follow a variant's heading independently of the links in its types."""
        super().handle_starttag(tag, attrs)
        if tag == "aside" and "generated-member-note" in dict(attrs).get("class", "").split():
            raise ValueError("owner page already annotated")
        if tag == "section":
            anchor = dict(attrs).get("id", "")
            if anchor.startswith("variant."):
                self.variant = anchor.removeprefix("variant.")
        elif self.variant and tag == "h3":
            self.payload = []

    def handle_data(self, data):
        """Collect decoded Rust types, including text split by links."""
        super().handle_data(data)
        if self.payload is not None:
            self.payload.append(data)

    def handle_endtag(self, tag):
        """A toggle wraps the signature in a summary. Other sections stand alone."""
        if tag == "h3" and self.payload is not None:
            self.variants[self.variant] = "".join(self.payload).strip()
            self.payload = None
        if tag == "section":
            self.variant = None
        if tag == "section" and self.signature and self.anchor:
            closing = "</section></summary>" if self.depth else "</section>"
            self.locations[self.anchor] = (*self.getpos(), closing)
        super().handle_endtag(tag)


def inline_note(anchor, note, compiler_check):
    """Render the companion's code spans and mark its provenance outside docblocks."""
    if compiler_check:
        context = ("The compiler checks field types at compile time. This hidden method returns unit "
                   "without comparing values or proving geometric equivalence. "
                   "Numbers denote tuple positions.")
    else:
        context = ("Internal wasm-bindgen 0.2.126 hook. Array conversion allocates "
                   "storage proportional to the element count and supplies no geometry validation.")
    body = re.sub(r"`([^`]+)`", r"<code>\1</code>", escape(note))
    return (f'<aside class="generated-member-note" data-member="{escape(anchor)}">'
            f'<p><strong>Supplementary documentation</strong></p><p>{body} {context}</p></aside>')


def annotated_page(original, page, notes):
    """Insert notes from the last signature back to preserve the original offsets."""
    lines = (original / page).read_text(encoding="utf-8").split("\n")
    for (line, column, closing), note in sorted(notes, reverse=True):
        text = lines[line - 1]
        if not text.startswith(closing, column):
            raise ValueError(f"unexpected signature markup in {page}")
        offset = column + len(closing)
        lines[line - 1] = text[:offset] + note + text[offset:]
    return "\n".join(lines)


def annotated_pages(root, destination, annotations):
    """Pair each output path with the expected page, processing one owner at a time."""
    for page, notes in annotations.items():
        path = destination / page
        if not path.resolve().is_relative_to(destination.resolve()):
            raise ValueError(f"owner outside annotated tree {page}")
        yield path, annotated_page(root, page, notes)


def publish_copy(root, destination, annotations):
    """Stage a separate HTML tree and publish it only after all insertions succeed."""
    if destination.resolve().is_relative_to(root.resolve()):
        raise ValueError("the annotated output must be outside the input tree")
    if destination.exists() or destination.is_symlink():
        raise FileExistsError(destination)
    with tempfile.TemporaryDirectory(dir=destination.parent) as work:
        copy = Path(work) / "html"
        shutil.copytree(root, copy, symlinks=True)
        for path, text in annotated_pages(root, copy, annotations):
            path.write_text(text, encoding="utf-8")
        copy.rename(destination)


def boxed_slice_element(paths, ty):
    """Resolve the element of Box<[T]> by definition, independent of re-export spelling."""
    box = ty["resolved_path"]
    args = box["args"]["angle_bracketed"]
    if paths[str(box["id"])]["path"] != ["alloc", "boxed", "Box"] or args["constraints"]:
        raise ValueError("expected an owned array")
    argument, = args["args"]
    return str(argument["type"]["slice"]["resolved_path"]["id"])


def check_binding(paths, trait, name, body, *, owner=None):
    """Check each descriptor and both directions of the owned-array conversion."""
    if name != "Abi":
        function = body["function"]
        header = function["header"]
        inbound = name == "vector_from_abi"
        if header["is_unsafe"] != inbound:
            raise ValueError(f"changed binding safety for {name}")
        try:
            sig = function["sig"]
            valid = header["abi"] == "Rust" and not header["is_async"] and not sig["is_c_variadic"]
            if name in ("describe", "describe_vector"):
                valid = valid and sig["inputs"] == [] and sig["output"] is None
            else:
                (_, source), = sig["inputs"]
                array, abi = (sig["output"], source) if inbound else (source, sig["output"])
                projection = abi["qualified_path"]
                valid = (
                    valid and boxed_slice_element(paths, array) == owner
                    and projection["name"] == "Abi"
                    and projection["self_type"] == {"generic": "Self"}
                    and paths[str(projection["trait"]["id"])]["path"] == trait.split("::")
                )
        except (KeyError, TypeError, ValueError):
            valid = False
        if not valid:
            raise ValueError(f"unexpected binding signature for {trait}::{name}")
        return
    conversion = "FromWasmAbi" if trait == VECTOR + "FromWasmAbi" else "IntoWasmAbi"
    try:
        projection = body["assoc_type"]["type"]["qualified_path"]
        value = boxed_slice_element(paths, projection["self_type"])
        valid = (
            projection["name"] == "Abi"
            and paths[value]["path"] == ["wasm_bindgen", "JsValue"]
            and paths[str(projection["trait"]["id"])]["path"]
            == ["wasm_bindgen", "convert", "traits", conversion]
        )
    except (KeyError, TypeError, ValueError):
        valid = False
    if not valid:
        raise ValueError(f"unexpected vector representation for {trait}")


def binding_note(kind, trait, name):
    """Explain one generated member of the pinned wasm-bindgen class or numeric enum."""
    if kind not in ("struct", "enum"):
        raise ValueError(f"unexpected binding kind {kind}")
    numeric = kind == "enum"
    if name == "describe":
        if numeric:
            return "Records the enum name and the unused discriminant reserved for absence."
        return "Records the exported class name as a Rust struct for the binding generator."
    if name == "describe_vector":
        if numeric:
            return "Describes a vector of JavaScript values carrying numeric tags."
        return "Describes a vector of JavaScript references bearing the exported class name."
    if name == "Abi":
        if trait == VECTOR + "FromWasmAbi":
            return "Uses the inbound representation of `Box<[JsValue]>` from `FromWasmAbi`. The glue transfers ownership once."
        return "Uses the outbound representation of `Box<[JsValue]>` from `IntoWasmAbi` to transfer the converted values."
    if name == "vector_into_abi":
        if numeric:
            return "Consumes the boxed slice in order, converting each discriminant to a JavaScript number."
        return "Moves the elements of the boxed slice into JavaScript wrappers in order, preserving native data."
    if name != "vector_from_abi":
        raise ValueError(f"unexpected binding member {name}")
    safety = "Unsafe. Supply a live, owned array from the matching glue exactly once. "
    if numeric:
        return safety + ("Casts numbers to the underlying integer before matching tags. "
                         "Fractions can truncate to a valid tag. A non-number or unmatched tag throws.")
    return safety + ("Each wrapper must have the expected class and no conflicting borrow. "
                     "A throw can occur after earlier elements have already moved.")


def documented_bindings(report):
    """Yield each reviewed signature with direct Rustdoc and require the full export set."""
    owners = defaultdict(Counter)
    for kind in ("function", "assoc_type"):
        for page, key, owner, item in derived_definitions(report, kind):
            trait, name = key[1:3]
            if (trait, name) not in MEMBERS:
                continue
            check_binding(report["paths"], trait, name, item["inner"], owner=owner)
            docs = (item["docs"] or "").strip()
            if not docs or (name == "vector_from_abi" and "# Safety\n" not in docs):
                raise ValueError(f"{page} missing direct documentation for {trait}::{name}")
            owners[owner][trait, name] += 1
            yield kind, page, key
    if len(owners) != 16 or any(members != Counter(MEMBERS) for members in owners.values()):
        raise ValueError("review the changed set of binding exports")


def binding_version():
    """Require the reviewed binding versions and return the locked generator checksum."""
    lock = Path(__file__).resolve().parents[1] / "Cargo.lock"
    packages = tomllib.loads(lock.read_text(encoding="utf-8"))["package"]
    for name in ("wasm-bindgen", "wasm-bindgen-macro-support", "wasm-bindgen-shared"):
        if [p["version"] for p in packages if p["name"] == name] != ["0.2.126"]:
            raise ValueError(f"review generated member documentation for {name}")
    return next(p["checksum"] for p in packages if p["name"] == "wasm-bindgen-macro-support")


def crate_notes(report, root, annotations, *, exports):
    """Bind each supported definition to one unique, source-matched section."""
    index = report["index"]
    crate = index[str(report["root"])]["name"]
    if not (root / crate).resolve().is_relative_to(root.resolve()):
        raise ValueError(f"crate outside documentation tree {crate}")
    rows = defaultdict(dict)
    for kind in ("function", "assoc_type"):
        pages = defaultdict(list)
        for page, key, owner, member in derived_definitions(report, kind):
            pair = key[1:3]
            if pair in EQ_CHECKS or (crate == "csgrs" and pair in MEMBERS):
                pages[page].append((key, owner, member))
        if exports and pages:
            owners = {owner: page for page, entries in pages.items() for _, owner, _ in entries}
            copies, errors = export_targets(report, root / crate, "private", owners)
            if errors:
                raise ValueError(f"{crate} invalid export listing: {errors[0]}")
            for page, owner in copies.items():
                pages[page] = pages[owners[owner]]
        if kind == "function":
            for error in unlisted_eq_errors(report, root / crate, pages, exports=exports):
                raise ValueError(error)
        for page, entries in pages.items():
            path = root / crate / page
            if not path.resolve().is_relative_to(root.resolve()):
                raise ValueError(f"owner outside documentation tree {page}")
            parser = NoteLocations.read(path, associated_types=kind == "assoc_type")
            if exports and parser.titles != [page.name]:
                raise ValueError(f"{page} missing or mismatched type heading")
            for key, owner, member in entries:
                source, trait, name, _ = key
                matches = list(parser.matches(*key))
                if len(matches) != 1:
                    raise ValueError(f"{page} {trait}::{name} has {len(matches)} signatures at {source}")
                anchor, _ = matches[0]
                if not parser.valid_anchor(anchor, name):
                    raise ValueError(f"{page} expected a unique matching section ID for {trait}::{name}")
                info = report["paths"][owner]
                title = "::".join([crate, *page.parent.parts, page.stem.split(".", 1)[1]])
                if (trait, name) in rows[title]:
                    raise ValueError(f"{title} duplicate {trait}::{name}")
                if (trait, name) in EQ_CHECKS:
                    check_eq_assertion(title, member)
                    names = eq_fields(index, index[owner])
                    variants = index[owner]["inner"].get("enum", {}).get("variants", [])
                    check_field_anchors(title, names, (index[str(v)]["name"] for v in variants), parser)
                    if names:
                        note = "Requires `Eq` for the types of " + ", ".join(f"`{n}`" for n in names) + "."
                    else:
                        note = "This type has no fields. The derived method has an empty body."
                else:
                    if info["path"][1] != "wasm":
                        raise ValueError(f"{title} outside the reviewed bindings")
                    check_binding(report["paths"], trait, name, member["inner"], owner=owner)
                    note = binding_note(info["kind"], trait, name)
                if annotations is not None:
                    annotations[Path(crate) / page].append((
                        parser.locations[anchor], inline_note(anchor, note, (trait, name) in EQ_CHECKS)
                    ))
                url = quote(f"{crate}/{page.as_posix()}") + "#" + quote(anchor)
                rows[title][trait, name] = (url, note)
            if kind == "function":
                for error in parser.unexpected_eq(page, crate, (key for key, _, _ in entries)):
                    raise ValueError(error)
    for title, entries in rows.items():
        bindings = set(entries) - EQ_CHECKS
        if bindings and bindings != MEMBERS:
            raise ValueError(f"{title} incomplete binding family")
    return rows


class RenderedIndex(HTMLParser):
    """Read the companion's headings, paragraphs and linked list entries in order.

    Only the generated Markdown subset is supported. Ignore Rustdoc's table
    of contents and heading numbers so a navigation link cannot stand in for
    an entry. Keep code spans and member destinations with their own labels.
    """

    def __init__(self):
        """Track the current body block and all member links outside navigation."""
        super().__init__()
        self.navigation = False
        self.block = None
        self.link = None
        self.lines = []
        self.targets = Counter()

    def handle_starttag(self, tag, attrs):
        """Distinguish local section navigation from links to owner pages."""
        if tag == "base":
            raise ValueError("index must resolve member links relative to its own directory")
        if tag == "nav":
            self.navigation = True
        if self.navigation:
            return
        if tag in ("h1", "h2", "p", "li"):
            if self.block:
                raise ValueError("nested index entries")
            self.block = tag
            self.text = []
            self.title = tag == "h1" and dict(attrs).get("class") == "title"
        elif tag == "code" and self.block:
            self.text.append("`")
        elif tag == "a":
            links = [value for key, value in attrs if key == "href"]
            if len(links) != 1 or not links[0]:
                raise ValueError("missing or ambiguous index link")
            href = links[0]
            if self.block in ("h1", "h2") and href.startswith("#"):
                return
            if self.block != "li" or self.link is not None:
                raise ValueError("unexpected index link")
            self.link = href
            self.targets[href] += 1
            self.text.append("[")

    def handle_data(self, data):
        """Retain decoded text, including types containing angle brackets."""
        if self.block and not self.navigation:
            self.text.append(data)

    def handle_endtag(self, tag):
        """Recover one Markdown line for each complete body block."""
        if tag == "nav":
            self.navigation = False
        if self.navigation or not self.block:
            return
        if tag == "a" and self.link is not None:
            self.text.append(f"]({self.link})")
            self.link = None
        elif tag == "code":
            self.text.append("`")
        elif tag == self.block:
            text = "".join(self.text)
            if self.title:
                text = "% " + text
            elif tag in ("h1", "h2"):
                text = "#" * int(tag[1]) + " " + re.sub(r"^§[0-9.]+ ", "", text)
            elif tag == "li":
                text = "- " + text
            self.lines.append(text)
            self.block = None


def verify_rendered_index(path, lines, rows):
    """Require one link to each checked signature and the complete generated text."""
    parser = RenderedIndex()
    parser.feed(path.read_text(encoding="utf-8"))
    parser.close()
    if parser.block or parser.navigation or parser.link:
        raise ValueError(f"{path} incomplete index")
    targets = Counter(url for entries in rows.values() for url, _ in entries.values())
    if parser.targets != targets or any(count != 1 for count in targets.values()):
        raise ValueError(f"{path} index links differ from the checked signatures")
    for number, (actual, expected) in enumerate(zip_longest(parser.lines, filter(None, lines)), 1):
        if actual != expected:
            raise ValueError(f"{path} index block {number} expected {expected!r}, found {actual!r}")


def reference(inventories, root, *, annotated_root=None, verify_annotated_root=None,
              verify_index=None, exports=False):
    """Build a deterministic standalone Rustdoc page without crediting raw prose."""
    if annotated_root is not None and verify_annotated_root is not None:
        raise ValueError("choose either publication or verification")
    if verify_index is not None:
        if annotated_root is not None:
            raise ValueError("verify the index after publishing the annotated copy")
        tree = (verify_annotated_root or root).resolve()
        if verify_index.parent.resolve() != tree or verify_index.resolve().parent != tree:
            raise ValueError("the index must be beside the checked crate directories")
    annotations = None if annotated_root is None and verify_annotated_root is None else defaultdict(list)
    rows = {}
    seen = set()
    for file in inventories:
        report = json.loads(file.read_bytes())
        crate = report["index"][str(report["root"])]["name"]
        if crate in seen:
            raise ValueError(f"duplicate crate {crate}")
        seen.add(crate)
        rows.update(crate_notes(report, root, annotations, exports=exports))
        del report
    if not rows:
        raise ValueError("no matching generated members")
    lines = ["% Generated Rust members", "",
             "Each link opens the defining signature in the supplied Rustdoc build. "
             "These supplementary notes are separate from the prose on those pages.", ""]
    checks = sorted((title, pair) for title, entries in rows.items() for pair in entries if pair in EQ_CHECKS)
    if checks:
        lines.extend(["# Compiler checks for derived equality", "",
                      "Rust generates hidden methods on `Eq` implementations to check field "
                      "types at compile time. Each method returns unit and never compares "
                      "two values. The check covers payloads of every variant. It cannot prove "
                      "the laws of a handwritten `PartialEq` or establish geometric equivalence. "
                      "The field names below refer to the linked owner. Numbers are tuple positions.", ""])
        for crate, owners in groupby(checks, key=lambda row: row[0].split("::")[0]):
            lines.extend([f"## `{crate}`", ""])
            for title, pair in owners:
                url, note = rows[title][pair]
                lines.append(f"- [`{title}::{pair[1]}`]({url}) — {note}")
            lines.append("")
    exports = [title for title in sorted(rows) if MEMBERS.issubset(rows[title])]
    if exports:
        binding_version()
        lines.extend(["", "# WebAssembly descriptors and array ownership", "",
                      "These internal hooks follow wasm-bindgen 0.2.126. Descriptor hooks "
                      "emit type information for the generator. Both array directions allocate "
                      "storage proportional to the element count. Conversion adds no geometry "
                      "validation or certainty receipt.", ""])
        for title in exports:
            lines.extend([f"## `{title}`", ""])
            for trait, name in sorted(MEMBERS):
                url, note = rows[title][trait, name]
                lines.append(f"- [`{trait.split('::')[-1]}::{name}`]({url}) — {note}")
            lines.append("")
    if annotated_root is not None:
        publish_copy(root, annotated_root, annotations)
    if verify_annotated_root is not None:
        for path, text in annotated_pages(root, verify_annotated_root, annotations):
            if path.read_text(encoding="utf-8") != text:
                raise ValueError(f"{path} differs from the expected annotated page")
    if verify_index is not None:
        verify_rendered_index(verify_index, lines, rows)
    return "\n".join(lines)


def main():
    """Emit only a complete reference. Report unusable inputs on stderr."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("inventories", type=Path, nargs="+")
    parser.add_argument("--exports", action="store_true",
                        help="Also check and document inlined copies in the private HTML tree.")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--annotated-root", type=Path, metavar="NEW_DIRECTORY",
                      help="Copy the HTML tree and add labelled notes beside generated members.")
    mode.add_argument("--verify-annotated-root", type=Path, metavar="DIRECTORY",
                      help="Check existing annotated owner pages against the original build.")
    parser.add_argument("--verify-index", type=Path, metavar="HTML",
                        help="Check the rendered member index at the root of the tree being verified.")
    args = parser.parse_args()
    try:
        print(reference(args.inventories, args.root, annotated_root=args.annotated_root,
                        verify_annotated_root=args.verify_annotated_root,
                        verify_index=args.verify_index, exports=args.exports))
    except (OSError, KeyError, IndexError, TypeError, ValueError) as error:
        print(f"cannot document generated members ({error})", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
