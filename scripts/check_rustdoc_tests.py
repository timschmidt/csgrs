#!/usr/bin/env python3
"""Check function docs on rustc --test -Zunpretty=expanded output.

Use one libtest expansion per file. Optionally supply the same test
executable's unfiltered --list output to verify module-qualified names.
Rustdoc JSON under cfg(test) omits
the harness functions. Check the compiler's descriptor and entry point
formats before attributing prose to a function. Exit 1 for missing prose
and 2 for an empty, incomplete or unrecognized inventory.
"""

import argparse
from collections import Counter
import json
from pathlib import Path
import re
import sys


# Only parse the attributes between a descriptor and its function. In
# particular, doc(hidden) on the compiler-generated static is irrelevant.
ATTRIBUTE = re.compile(
    r'\s*(?:'
    r'///(?!/)(?P<line>[^\n]*)'
    r'|/\*\*(?!\*)(?P<block>.*?)\*/'
    r'|#\[\s*doc\s*=\s*(?:"(?P<text>(?:[^"\\]|\\.)*)"'
    r'|r(?P<hash>#*)"(?P<raw>.*?)"(?P=hash))\s*\]'
    r'|#\[(?:[^\]"]|"(?:[^"\\]|\\.)*")*\])', re.S,
)


def function_documented(tail, name):
    """Read contiguous outer attributes, including multiline panic messages."""
    pos = 0
    documented = False
    while match := ATTRIBUTE.match(tail, pos):
        if match["text"] is not None:
            prose = json.loads('"' + match["text"] + '"', strict=False)
        else:
            prose = match["line"] or match["block"] or match["raw"] or ""
        documented |= bool(prose.strip())
        pos = match.end()
    header = re.match(r"\s*(?:pub(?:\([^)]+\))?\s+)?fn\s+(\w+)\s*\(\s*\)", tail[pos:])
    if not header or header[1] != name.rsplit("::", 1)[-1]:
        raise ValueError(f"unrecognized function following descriptor for {name}")
    return documented


def libtest_names(listing):
    """Count qualified names in a complete nonempty test-only libtest listing."""
    lines = listing.splitlines()
    summary = lines and re.fullmatch(r"(\d+) tests?, 0 benchmarks", lines[-1])
    if not summary or len(lines) < 3 or lines[-2] != "":
        raise ValueError("expected a complete libtest --list report without benchmarks")
    names = Counter()
    for line in lines[:-2]:
        name, _, kind = line.rpartition(": ")
        if not name or kind != "test":
            raise ValueError(f"invalid libtest entry: {line!r}")
        names[name] += 1
    if sum(names.values()) != int(summary[1]):
        raise ValueError("libtest --list count disagrees with its entries")
    return names


def check_test_list(rows, listing):
    """Compare qualified names and multiplicities with a complete test-only libtest listing."""
    names = libtest_names(listing)
    expanded = Counter(row[0] for row in rows)
    if names != expanded:
        raise ValueError(f"libtest names disagree: missing from expansion {dict(names - expanded)}, "
                         f"unexpected in expansion {dict(expanded - names)}")


def test_coverage(expanded, *, test_list=None):
    """Return qualified names, source locations and presence of nonblank docs."""
    harness = re.search(r"test::test_main_(?:static|env_args)\(&\[(.*?)\]\)\s*}\s*\Z",
                        expanded, re.S)
    if not harness:
        raise ValueError("expected a complete libtest expansion")
    entries = Counter(entry.strip() for entry in harness[1].split(","))
    blocks = re.split(r'(?m)^\s*name: test::StaticTestName\("', expanded[:harness.start()])
    rows = []
    for block in blocks[1:]:
        name = block.partition('"')[0]
        call = re.search(r'test::assert_test_result\(\s*(\w+)\(\)\)\),\s*};', block)
        if not call or call[1] != name.rsplit("::", 1)[-1]:
            raise ValueError(f"invalid test descriptor for {name}")
        source = re.search(r'source_file: "([^"]+)",\s*start_line: (\d+)usize', block[:call.start()])
        if not source:
            raise ValueError(f"missing test location for {name}")
        rows.append((name, source[1], int(source[2]), function_documented(block[call.end():], name)))
    if not rows or entries != Counter("&" + row[0].rsplit("::", 1)[-1] for row in rows):
        raise ValueError("test descriptors disagree with the libtest entry point")
    if test_list is not None:
        check_test_list(rows, test_list)
    return rows


def main():
    """Report missing tests by qualified name and compiler source location."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("expansion", type=Path)
    parser.add_argument("--test-list", type=Path, help="stdout from the matching test binary --list")
    args = parser.parse_args()
    try:
        listing = args.test_list.read_text(encoding="utf-8") if args.test_list else None
        rows = test_coverage(args.expansion.read_text(encoding="utf-8"), test_list=listing)
    except (OSError, ValueError) as error:
        print(error, file=sys.stderr)
        return 2
    missing = [row for row in rows if not row[3]]
    for name, source, line, _ in sorted(missing):
        print(f"{source}:{line}: missing test documentation for {name}")
    print(f"{len(rows) - len(missing)}/{len(rows)} documented tests")
    return int(bool(missing))


if __name__ == "__main__":
    sys.exit(main())
