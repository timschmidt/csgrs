#!/usr/bin/env python3
"""Write a Markdown companion for compiler field checks and csgrs array bindings.

Supply the Rustdoc HTML root and matching private JSON files. Render stdout
with rustdoc in the HTML root so each entry links to its actual signature.
The companion never edits the crate pages or supplies coverage to the raw
documentation checker. Use check_rustdoc_derived.py separately for all gaps.
"""

import argparse
from collections import defaultdict
from itertools import groupby
import json
from pathlib import Path
import sys
import tomllib
from urllib.parse import quote

from check_rustdoc_derived import MemberDocs, derived_definitions


EQ = ("core::cmp::Eq", "assert_fields_are_eq")
DESCRIBE = "wasm_bindgen::describe::WasmDescribe"
VECTOR = "wasm_bindgen::convert::traits::Vector"
MEMBERS = {
    (DESCRIBE, "describe"),
    (DESCRIBE + "Vector", "describe_vector"),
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


def check_binding(paths, trait, name, body):
    """Reject changes to conversion safety or the boxed JavaScript value ABI."""
    if name != "Abi":
        if body["function"]["header"]["is_unsafe"] != (name == "vector_from_abi"):
            raise ValueError(f"changed binding safety for {name}")
        return
    conversion = "FromWasmAbi" if trait == VECTOR + "FromWasmAbi" else "IntoWasmAbi"
    try:
        projection = body["assoc_type"]["type"]["qualified_path"]
        box = projection["self_type"]["resolved_path"]
        argument, = box["args"]["angle_bracketed"]["args"]
        value = argument["type"]["slice"]["resolved_path"]
        valid = (
            projection["name"] == "Abi"
            and paths[str(box["id"])]["path"] == ["alloc", "boxed", "Box"]
            and paths[str(value["id"])]["path"] == ["wasm_bindgen", "JsValue"]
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


def binding_version():
    """Require review before using the conversion notes for a new generator."""
    lock = Path(__file__).resolve().parents[1] / "Cargo.lock"
    packages = tomllib.loads(lock.read_text(encoding="utf-8"))["package"]
    for name in ("wasm-bindgen", "wasm-bindgen-macro-support"):
        if [p["version"] for p in packages if p["name"] == name] != ["0.2.126"]:
            raise ValueError(f"review generated member documentation for {name}")


def crate_notes(report, root):
    """Bind each supported definition to one unique, source-matched section."""
    index = report["index"]
    crate = index[str(report["root"])]["name"]
    rows = defaultdict(dict)
    for kind in ("function", "assoc_type"):
        pages = defaultdict(list)
        for page, key, owner, member in derived_definitions(report, kind):
            pair = key[1:3]
            if pair == EQ or (crate == "csgrs" and pair in MEMBERS):
                pages[page].append((key, owner, member))
        for page, entries in pages.items():
            path = root / crate / page
            if not path.resolve().is_relative_to(root.resolve()):
                raise ValueError(f"owner outside documentation tree {page}")
            parser = MemberDocs.read(path, associated_types=kind == "assoc_type")
            for key, owner, member in entries:
                source, trait, name, _ = key
                matches = list(parser.matches(*key))
                if len(matches) != 1:
                    raise ValueError(f"{page} {trait}::{name} has {len(matches)} signatures at {source}")
                anchor, _ = matches[0]
                if not anchor or parser.ids[anchor] != 1:
                    raise ValueError(f"{page} missing or ambiguous section for {trait}::{name}")
                info = report["paths"][owner]
                title = "::".join(info["path"])
                if (trait, name) in rows[title]:
                    raise ValueError(f"{title} duplicate {trait}::{name}")
                if (trait, name) == EQ:
                    if {"other": "#[doc(hidden)]"} not in member["attrs"]:
                        raise ValueError(f"{title} changed Eq field assertion")
                    names = eq_fields(index, index[owner])
                    if not names:
                        raise ValueError(f"{title} field assertion without fields")
                    note = "Requires `Eq` for the types of " + ", ".join(f"`{n}`" for n in names) + "."
                else:
                    if info["path"][1] != "wasm":
                        raise ValueError(f"{title} outside the reviewed bindings")
                    check_binding(report["paths"], trait, name, member["inner"])
                    note = binding_note(info["kind"], trait, name)
                url = quote(f"{crate}/{page.as_posix()}") + "#" + quote(anchor)
                rows[title][trait, name] = (url, note)
    for title, entries in rows.items():
        bindings = set(entries) - {EQ}
        if bindings and bindings != MEMBERS:
            raise ValueError(f"{title} incomplete binding family")
    return rows


def reference(inventories, root):
    """Build a deterministic standalone Rustdoc page without crediting raw prose."""
    rows = {}
    seen = set()
    for file in inventories:
        report = json.loads(file.read_bytes())
        crate = report["index"][str(report["root"])]["name"]
        if crate in seen:
            raise ValueError(f"duplicate crate {crate}")
        seen.add(crate)
        rows.update(crate_notes(report, root))
        del report
    if not rows:
        raise ValueError("no matching generated members")
    lines = ["% Generated Rust members", "",
             "Each link opens the defining signature in the supplied Rustdoc build. "
             "These supplementary notes are separate from the prose on those pages.", ""]
    checks = [title for title in sorted(rows) if EQ in rows[title]]
    if checks:
        lines.extend(["# Compiler checks for derived equality", "",
                      "Rust generates the hidden, unstable `Eq::assert_fields_are_eq` method "
                      "to check field types at compile time. It returns unit and never compares "
                      "two values. The check covers payloads of every variant. It cannot prove "
                      "the laws of a handwritten `PartialEq` or establish geometric equivalence. "
                      "The field names below refer to the linked owner. Numbers are tuple positions.", ""])
        for crate, owners in groupby(checks, key=lambda title: title.split("::")[0]):
            lines.extend([f"## `{crate}`", ""])
            for title in owners:
                url, note = rows[title][EQ]
                lines.append(f"- [`{title}::assert_fields_are_eq`]({url}) — {note}")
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
    return "\n".join(lines)


def main():
    """Emit only a complete reference. Report unusable inputs on stderr."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("inventories", type=Path, nargs="+")
    args = parser.parse_args()
    try:
        print(reference(args.inventories, args.root))
    except (OSError, KeyError, IndexError, TypeError, ValueError) as error:
        print(f"cannot document generated members ({error})", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
