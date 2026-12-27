#!/usr/bin/env python3
"""Inventory documentation on local items and re-exports emitted by one private Rustdoc build.

Use --require-root to check the exact compiler path of the crate root, even
when a test and an example share a name and compile the same module.
Repeat --source to select exact compiler span paths. Use --require-source-tree
on a configuration expected to cover every Rust file beneath the crate root.
This checks file presence without excluding generated or unlocated items.
Before selecting spans, reject stripped or unresolved field and variant
references on local owners. Build with --document-hidden-items too. Rustdoc
can omit entire hidden declarations without leaving a detectable marker.
--json groups counts by source,
kind, declared visibility and role. It lists missing docs and identifies the
crate and Rustdoc format. Exit 1 for missing docs or absent source selectors,
2 for an invalid inventory. Named re-exports use the binding name from the use
payload. The JSON also traces each emitted glob or underscore re-export to
its compiler target when available. Undocumented glob and underscore bindings
also fail the check. They appear in unnamed_reexports, separate from the
named-item totals and missing list. Anonymous totals include these uses and impls. A
trait member or re-export can inherit prose. This tool measures documentation
attached to each emitted item.
"""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import sys


def automatically_derived(item):
    """Match the compiler marker in Rust 1.88 text or current structured attributes."""
    return any(attr in ("automatically_derived", "#[automatically_derived]") for attr in item["attrs"])


def source_tree_paths(root, directory):
    """Map each Rust file to the compiler's crate-root directory, preserving subpaths."""
    span = root.get("span")
    if not span or not span.get("filename"):
        raise ValueError("cannot locate crate root in compiler spans")
    entry = Path(span["filename"])
    if not (directory / entry.name).is_file():
        raise ValueError(f"expected crate root {entry.name} in {directory}")

    def fail(error):
        """An unreadable subtree cannot count as an empty directory."""
        raise error

    for folder, _, names in os.walk(directory, onerror=fail):
        relative = Path(folder).relative_to(directory)
        for name in names:
            if name.endswith(".rs"):
                yield (entry.parent / relative / name).as_posix()


def payload_members(index, owner):
    """Resolve one local type's direct fields or variants in declaration order.

    A private build may still strip hidden members. Named records carry
    a flag, while tuples retain null slots. Require the indicated local
    declarations even when the owner and its members have different spans.
    """
    name = owner.get("name") or "<unnamed>"
    expected = "struct_field"
    positional = False
    match owner["inner"]:
        case {"struct": {"kind": "unit"}} | {"variant": {"kind": "plain"}}:
            return []
        case {"enum": data}:
            if data["has_stripped_variants"] is not False:
                raise ValueError(f"{name}: incomplete variants, rebuild with --document-hidden-items")
            ids = data["variants"]
            expected = "variant"
        case {"struct": {"kind": {"tuple": ids}}} | {"variant": {"kind": {"tuple": ids}}}:
            positional = True
        case ({"struct": {"kind": {"plain": record}}}
              | {"variant": {"kind": {"struct": record}}}
              | {"union": record}):
            if record["has_stripped_fields"] is not False:
                raise ValueError(f"{name}: incomplete fields, rebuild with --document-hidden-items")
            ids = record["fields"]
        case _:
            raise ValueError(f"{name}: unknown payload shape")

    if not isinstance(ids, list):
        raise ValueError(f"{name}: invalid {expected} list")
    members = []
    seen = set()
    for key in ids:
        if key is None:
            raise ValueError(f"{name}: incomplete fields, rebuild with --document-hidden-items")
        key = str(key)
        item = index.get(key)
        if (not item or item["crate_id"] != owner["crate_id"] or not isinstance(item["inner"], dict)
                or expected not in item["inner"] or not item.get("name") or key in seen):
            raise ValueError(f"{name}: invalid {expected} reference {key}")
        if positional and item["name"] != str(len(members)):
            raise ValueError(f"{name}: invalid tuple field position for {key}")
        seen.add(key)
        members.append(item)
    return members


def item_coverage(report, sources, *, fields_only=False, source_tree=None, require_root=None):
    """Check the root before filtering spans and attribute trait members via impl item IDs."""
    if report["includes_private"] is not True:
        raise ValueError("build this inventory with --document-private-items")
    index = report["index"]
    root = index[str(report["root"])]
    if "module" not in root["inner"]:
        raise ValueError("inventory root must be a module")
    root_source = (root.get("span") or {}).get("filename")
    if require_root is not None and (not root_source or root_source != require_root):
        raise ValueError(f"expected crate root {require_root!r}, found {root_source!r}")
    if source_tree is not None and sources:
        raise ValueError("source-tree checks require the complete inventory")
    required = sources if source_tree is None else set(source_tree_paths(root, source_tree))
    local = {key: item for key, item in index.items() if item["crate_id"] == root["crate_id"]}
    trait_members = {}
    if not fields_only:
        for item in local.values():
            inner = item["inner"]
            implementation = inner.get("impl") if isinstance(inner, dict) else None
            if implementation is None or implementation["trait"] is None:
                continue
            role = ("derived trait member" if automatically_derived(item)
                    else "trait implementation member")
            for member in implementation["items"]:
                trait_members[str(member)] = role

    seen = set()
    totals = Counter()
    documented = Counter()
    anonymous = Counter()
    unnamed_reexports = []
    missing = []
    for key, item in local.items():
        inner = item["inner"]
        if isinstance(inner, str):
            kind = inner  # Unit variants such as extern_type have no JSON payload.
        else:
            kind, = inner
        if kind in ("struct", "enum", "variant", "union"):
            payload_members(index, item)
        span = item.get("span")
        source = span.get("filename") if span else None
        if sources and source not in sources:
            continue
        if source is not None:
            seen.add(source)
        if fields_only and kind != "struct_field":
            continue
        source_label = source or "<unknown>"
        role = trait_members.get(key, "declaration")
        visibility = item.get("visibility", "unspecified") if fields_only else item["visibility"]
        name = item["name"]
        if kind == "use" and visibility != "default":
            binding = inner["use"]
            if not binding["is_glob"] and binding["name"] != "_":
                name = binding["name"]
                role = "named re-export"
            else:
                target_id = str(binding["id"])
                path = report.get("paths", {}).get(target_id, {})
                unnamed_reexports.append({
                    "source": source_label, "line": span["begin"][0] if span else None,
                    "visibility": visibility, "role": "glob" if binding["is_glob"] else "underscore",
                    "target_path": binding["source"], "target_id": binding["id"],
                    "target_kind": path.get("kind"), "resolved_path": path.get("path"),
                    "target_in_index": target_id in index, "documented": bool((item["docs"] or "").strip()),
                })
        if name is None and kind != "struct_field":
            anonymous[source_label, kind] += 1
            continue
        if isinstance(visibility, dict):
            visibility, = visibility
        group = (source_label, kind, visibility, role)
        totals[group] += 1
        docs = item["docs"]
        if docs is not None and not isinstance(docs, str):
            raise ValueError(f"invalid docs for item {key}")
        if docs and docs.strip():
            documented[group] += 1
        else:
            line = span["begin"][0] if span else None
            row = {"source": source_label, "line": line, "kind": kind,
                   "visibility": visibility, "role": role, "name": name}
            if role == "named re-export":
                target = index.get(str(binding["id"]))
                row["target_path"] = binding["source"]
                row["target_has_docs"] = None if target is None else bool((target["docs"] or "").strip())
            missing.append(row)

    return {
        "crate": root["name"],
        "root_source": root_source,
        "rustdoc_format": report.get("format_version"),
        "groups": [{"source": source, "kind": kind, "visibility": visibility, "role": role, "total": total,
                    "documented": documented[source, kind, visibility, role]}
                   for (source, kind, visibility, role), total in sorted(totals.items())],
        "anonymous": [{"source": source, "kind": kind, "total": total}
                      for (source, kind), total in sorted(anonymous.items())],
        "unnamed_reexports": sorted(unnamed_reexports, key=lambda row: (
            row["source"], row["line"] or 0, row["target_path"], row["role"])),
        "missing": sorted(missing, key=lambda row: (row["source"], row["line"] or 0,
                                                    row["kind"], row["name"] or "", row["role"])),
        "absent_sources": sorted(required - seen),
    }


def diagnostics(coverage, *, fields_only=False):
    """Render selected documentation gaps with source locations and missing path selectors."""
    for row in coverage["missing"]:
        if row["role"] == "named re-export":
            target = {True: "has docs", False: "has no attached docs", None: "absent from index"}
            yield (f"{row['source']}:{row['line'] or '?'}: no attached docs on re-export {row['name']}, "
                   f"target {row['target_path']} {target[row['target_has_docs']]}")
            continue
        kind = "field" if fields_only else row["kind"]
        role = "" if row["role"] == "declaration" else f" ({row['role']})"
        yield f"{row['source']}:{row['line'] or '?'}: undocumented {kind} {row['name']}{role}"
    for row in coverage.get("unnamed_reexports", []):
        if not row["documented"]:
            yield (f"{row['source']}:{row['line'] or '?'}: undocumented {row['role']} "
                   f"re-export of {row['target_path']}")
    for path in coverage["absent_sources"]:
        yield f"source absent from local inventory: {path}"


def main():
    """Read one compiler artifact, print its coverage and distinguish gaps from unreadable input."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("--require-root", metavar="PATH",
                        help="reject a different or missing crate-root span before selecting items")
    scope = parser.add_mutually_exclusive_group()
    scope.add_argument("--source", action="append", default=[], metavar="PATH")
    scope.add_argument("--require-source-tree", type=Path, metavar="DIR",
                       help="require a local span for each .rs file under DIR containing the crate root")
    parser.add_argument("--json", action="store_true", help="write a machine-readable inventory")
    args = parser.parse_args()
    try:
        with args.inventory.open(encoding="utf-8") as stream:
            coverage = item_coverage(json.load(stream), set(args.source),
                                     source_tree=args.require_source_tree, require_root=args.require_root)
    except (OSError, LookupError, TypeError, ValueError, AttributeError) as error:
        parser.exit(2, f"Invalid rustdoc inventory: {error}\n")
    errors = diagnostics(coverage)
    if args.json:
        print(json.dumps(coverage, indent=2, ensure_ascii=False))
        return int(any(errors))
    failed = False
    for message in errors:
        failed = True
        print(message, file=sys.stderr)
    count = sum(row["total"] for row in coverage["groups"])
    print(f"{count - len(coverage['missing'])}/{count} documented local items; "
          f"{sum(row['total'] for row in coverage['anonymous'])} anonymous records")
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
