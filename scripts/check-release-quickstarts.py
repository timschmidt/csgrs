#!/usr/bin/env python3
"""Check introductions and simple declarations in extracted release examples.

The consumer build checks Rust syntax and executes the programs. This
source check covers crate introductions and the standalone fn and type
declarations used by these examples, including local aliases. It does
not inventory arbitrary Rust syntax, fields or macro-generated items.
"""

from pathlib import Path
import re
import sys

from check_rustdoc_tests import ATTRIBUTE


DECLARATION = re.compile(r"(?m)^[ \t]*(?:pub\s+)?(?:fn|type)\s+(\w+)\b")


def missing(source):
    """Report missing crate prose and declarations without attached outer prose."""
    if not re.search(r"(?m)^[ \t]*(?://![ \t]*\S|/\*!\s*[^\s*]|#!\[doc\s*=\s*\"[^\s\"])", source):
        yield "crate"
    attributes = list(ATTRIBUTE.finditer(source))
    for declaration in DECLARATION.finditer(source):
        start = declaration.start()
        documented = False
        for attribute in reversed(attributes):
            if attribute.end() > start:
                continue
            if source[attribute.end():start].strip():
                break
            if any((attribute[key] or "").strip() for key in ("line", "block", "text", "raw")):
                documented = True
                break
            start = attribute.start()
        if not documented:
            yield declaration[1]


if __name__ == "__main__":
    if not sys.argv[1:]:
        sys.exit("expected extracted Rust quick starts")
    failures = []
    for name in sys.argv[1:]:
        path = Path(name)
        for item in missing(path.read_text(encoding="utf-8")):
            failures.append(f"{path.name} lacks documentation for {item}")
    if failures:
        sys.exit("\n".join(failures))
    print(f"Checked introductions and simple declarations in {len(sys.argv) - 1} quick starts")
